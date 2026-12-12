"""
================================================================================
  FOLKRACE PI 4: ULTRA-LIGHTWEIGHT APPEND-ONLY BINARY FLIGHT LOGGER (.flog)
================================================================================
  Replaces heavy 60 Hz JSON/SQLite live flight recording on the Raspberry Pi 4
  with a power-kill-safe, fixed-frame binary append-only log:
    - File header: magic, format version, frame size, session timestamp,
      meta JSON length, CRC16-CCITT, and UTF-8 metadata JSON (session_id,
      git_commit, vehicle_config.json, best_planner_genome.json, planner_config).
    - Fixed 167-byte binary frame (format v2; v1 = 161 bytes, still readable): 2-byte
      sync word (0xFA 0xCE), raw 60 Hz ToF + chassis telemetry + Pi 4 planner outputs
      + the three raw slip_ratio inputs, ending with CRC16-CCITT.
    - Non-blocking Core 1 ingestion into a bounded queue; Core 2/3 background
      writer appends ~15 frames every ~250 ms with flush() + periodic os.fsync()
      every ~500 ms so sudden power loss loses at most ~0.25-0.5 s with zero
      file corruption.
================================================================================
"""

import os
import sys
import time
import json
import math
import struct
import shutil
import datetime
import binascii
import threading
import subprocess
import queue
from typing import Any, Dict, Iterator, List, Optional, Sequence, Tuple

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
DEFAULT_DATA_DIR = os.path.join(BASE_DIR, "data", "recordings")

FLOG_MAGIC = b"FLOG"
FLOG_VERSION = 2          # version written by this logger
FLOG_SUPPORTED_VERSIONS = (1, 2)
FRAME_SYNC = b"\xFA\xCE"

# Header prefix: magic(4s), version(H), frame_size(H), session_start_ts(d), meta_len(I), header_crc16(H)
HEADER_PREFIX_FMT = "<4sHHdIH"
HEADER_PREFIX_STRUCT = struct.Struct(HEADER_PREFIX_FMT)
HEADER_PREFIX_NO_CRC_STRUCT = struct.Struct("<4sHHdI")
HEADER_PREFIX_SIZE = HEADER_PREFIX_STRUCT.size  # 22 bytes

# Fixed frame (v1 = 161 bytes; v2 = v1 + slip terms = 167 bytes):
#   sync(2s)
#   step_counter(I), ts_offset_100us(I), sim_time(f), dt(f)
#   tof_mm(16H), tof_target0_status(16B)
#   v_est(f), steer_actual_deg(f), yaw_deg(f), pitch_deg(f), roll_deg(f), gyro_z(f), accel_fwd(f), accel_lat(f)
#   rpms_cmd(4h), rpms_act(4h)
#   servo_pulse_us(H), slip_state_id(B), slip_ratio_x1000(h), flags(H)
#   v_cmd(f), v_tgt(f), steer_cmd_deg(f)
#   mode_id(B), recovery_state_id(B), winner_id(B), shield_chosen_id(b), osqp_iters(B), osqp_iters_alt(B)
#   step_ms_x100(H), plan_ms_x100(H), map_ms_x100(H), scout_ms_x100(H)
#   pose_x(f), pose_y(f), pose_yaw(f)
#   [v2 only] slip_diff_err_mrad_s(h), slip_axle_disc_mm_s(h), slip_accel_mismatch_cm_s2(h); INT16_MIN = n/a
#   crc16(H)
FRAME_FORMAT_V1 = "<2sIIff16H16B8f4h4hHBhH3f3Bb2B4H3fH"
FRAME_FORMAT = "<2sIIff16H16B8f4h4hHBhH3f3Bb2B4H3f3hH"
FRAME_STRUCT_V1 = struct.Struct(FRAME_FORMAT_V1)
FRAME_STRUCT = struct.Struct(FRAME_FORMAT)
FRAME_BODY_STRUCT = struct.Struct(FRAME_FORMAT[:-1])
FRAME_SIZE_V1 = FRAME_STRUCT_V1.size  # 161 bytes
FRAME_SIZE = FRAME_STRUCT.size        # 167 bytes (current)
FRAME_SIZE_BY_VERSION = {1: FRAME_SIZE_V1, 2: FRAME_SIZE}
SLIP_TERM_NA = -32768                  # int16 sentinel: terms not reported (older ESP32 firmware)


class FlogFlag:
    """16-bit flags packed into each binary .flog frame."""
    OVERRIDE_ACTIVE = 1 << 0
    FAKE_DATA = 1 << 1
    IMU_ONLINE = 1 << 2
    STM32_FRONT = 1 << 3
    STM32_REAR = 1 << 4
    MCU_MAIN_CONNECTED = 1 << 5
    MCU_TOF_CONNECTED = 1 << 6
    TOF_FRONT_OK = 1 << 7
    HAS_IMU_YAW = 1 << 8
    PLANNER_RUNNING = 1 << 9
    BRAIN_STEPPED = 1 << 10
    IS_WRONG_WAY = 1 << 11
    IS_ON_RAMP = 1 << 12
    SHIELD_ACTIVE = 1 << 13
    SHIELD_REVERSE = 1 << 14
    RUN_MODE_ENABLED = 1 << 15


MODE_TO_ID: Dict[str, int] = {
    "STOPPED": 0,
    "STANDBY": 1,
    "BRAKING": 2,
    "OFFLINE": 3,
    "IDLE": 4,
    "WARMUP": 5,
    "PAUSED": 6,
    "DRIVE": 7,
    "SL_MPC": 8,
    "RAMP_SL_MPC": 9,
    "SHIELD_K2 LEFT": 10,
    "SHIELD_K2 RIGHT": 11,
    "SHIELD_K1 LEFT": 12,
    "SHIELD_K1 RIGHT": 13,
    "SHIELD_REVERSE": 14,
    "SHIELD_ACTIVE": 15,
    "RAMP_SHIELD_K2 LEFT": 16,
    "RAMP_SHIELD_K2 RIGHT": 17,
    "RAMP_SHIELD_K1 LEFT": 18,
    "RAMP_SHIELD_K1 RIGHT": 19,
    "RAMP_SHIELD_REVERSE": 20,
    "RAMP_SHIELD_ACTIVE": 21,
    "PIVOT_REVERSE": 22,
    "DECEL_CENTER": 23,
    "PIVOT_180_FORWARD": 24,
    "PIVOT_180_REVERSE": 25,
    "ESCAPE_WIGGLE_ESCAPE": 26,
    "RAMP_PIVOT_REVERSE": 27,
    "RAMP_DECEL_CENTER": 28,
    "RAMP_PIVOT_180_FORWARD": 29,
    "RAMP_PIVOT_180_REVERSE": 30,
    "RAMP_ESCAPE_WIGGLE_ESCAPE": 31,
    "UNKNOWN": 255,
}
ID_TO_MODE: Dict[int, str] = {v: k for k, v in MODE_TO_ID.items()}

RECOVERY_TO_ID: Dict[str, int] = {
    "DRIVE": 0,
    "PIVOT_REVERSE": 1,
    "DECEL_AND_CENTER": 2,
    "CORRECTIVE_180": 3,
    "WIGGLE_ESCAPE": 4,
    "STANDBY": 5,
    "UNKNOWN": 255,
}
ID_TO_RECOVERY: Dict[int, str] = {v: k for k, v in RECOVERY_TO_ID.items()}

SLIP_TO_ID: Dict[str, int] = {
    "NORMAL": 0,
    "UNDERSTEER": 1,
    "OVERSTEER": 2,
    "SPIN": 3,
    "OFFLINE": 4,
    "UNKNOWN": 255,
}
ID_TO_SLIP: Dict[int, str] = {v: k for k, v in SLIP_TO_ID.items()}

SHIELD_CHOSEN_NAMES: Dict[int, Optional[str]] = {
    -1: None,
    0: "k2_left",
    1: "k2_right",
    2: "k1_left",
    3: "k1_right",
    4: "reverse",
}


def crc16_ccitt(data: bytes) -> int:
    """Computes CRC16-CCITT (init 0xFFFF) using C-native binascii.crc_hqx."""
    return binascii.crc_hqx(data, 0xFFFF)


def encode_mode_id(mode: Optional[str]) -> int:
    if not mode:
        return MODE_TO_ID["UNKNOWN"]
    return MODE_TO_ID.get(str(mode).upper(), MODE_TO_ID["UNKNOWN"])


def decode_mode_id(mode_id: int) -> str:
    return ID_TO_MODE.get(int(mode_id), "UNKNOWN")


def encode_recovery_state_id(state: Optional[str]) -> int:
    if not state:
        return RECOVERY_TO_ID["DRIVE"]
    s = str(state).upper()
    if "." in s:
        s = s.rsplit(".", 1)[-1]
    return RECOVERY_TO_ID.get(s, RECOVERY_TO_ID["UNKNOWN"])


def decode_recovery_state_id(state_id: int) -> str:
    return ID_TO_RECOVERY.get(int(state_id), "UNKNOWN")


def encode_slip_state_id(slip: Optional[str]) -> int:
    if not slip:
        return SLIP_TO_ID["NORMAL"]
    return SLIP_TO_ID.get(str(slip).upper(), SLIP_TO_ID["UNKNOWN"])


def decode_slip_state_id(slip_id: int) -> str:
    return ID_TO_SLIP.get(int(slip_id), "UNKNOWN")


def _clamp_int(val: float, lo: int, hi: int) -> int:
    iv = int(round(val))
    if iv < lo:
        return lo
    if iv > hi:
        return hi
    return iv


def _safe_float(val: Any, default: float = 0.0) -> float:
    if val is None:
        return default
    try:
        f = float(val)
        return f if math.isfinite(f) else default
    except (TypeError, ValueError):
        return default


def _collect_flog_metadata(session_id: str, created_at: str, target_hz: float = 60.0) -> Dict[str, Any]:
    """Collects git commit, vehicle_config.json, best_planner_genome.json, and planner_config once at init."""
    git_commit = ""
    repo_candidates = [os.path.abspath(os.path.join(BASE_DIR, "..")), BASE_DIR]
    for repo_dir in repo_candidates:
        if os.path.exists(os.path.join(repo_dir, ".git")):
            try:
                res = subprocess.run(
                    ["git", "rev-parse", "--short", "HEAD"],
                    cwd=repo_dir,
                    capture_output=True,
                    text=True,
                    timeout=0.5,
                )
                if res.returncode == 0:
                    git_commit = res.stdout.strip()
                    break
            except Exception:
                pass

    vehicle_config: Dict[str, Any] = {}
    for cfg_path in (
        os.path.join(BASE_DIR, "..", "brain", "vehicle_config.json"),
        os.path.join(BASE_DIR, "brain", "vehicle_config.json"),
    ):
        if os.path.isfile(cfg_path):
            try:
                with open(cfg_path, "r", encoding="utf-8") as f:
                    vehicle_config = json.load(f)
                break
            except Exception:
                pass

    best_genome: Dict[str, Any] = {}
    planner_consts: Dict[str, Any] = {}
    try:
        for p in (os.path.abspath(os.path.join(BASE_DIR, "..")), BASE_DIR):
            if os.path.isdir(os.path.join(p, "brain")) and p not in sys.path:
                sys.path.insert(0, p)
        import importlib
        pcfg = importlib.import_module("brain.planner_config")

        genome_path = None
        if hasattr(pcfg, "_find_best_genome_path"):
            genome_path = pcfg._find_best_genome_path()
        if not genome_path:
            for cand in (
                os.path.join(BASE_DIR, "brain", "best_planner_genome.json"),
                os.path.join(BASE_DIR, "best_planner_genome.json"),
                os.path.join(BASE_DIR, "..", "5_webots", "optimization", "ga_planner_optimizer", "best_planner_genome.json"),
            ):
                if os.path.isfile(cand):
                    genome_path = cand
                    break
        if genome_path and os.path.isfile(genome_path):
            with open(genome_path, "r", encoding="utf-8") as f:
                best_genome = json.load(f)

        for name in dir(pcfg):
            if not name.isupper() or name.startswith("_"):
                continue
            val = getattr(pcfg, name)
            if isinstance(val, (bool, int, str)):
                planner_consts[name] = val
            elif isinstance(val, float) and math.isfinite(val):
                planner_consts[name] = val
    except Exception:
        pass

    return {
        "session_id": session_id,
        "created_at": created_at,
        "git_commit": git_commit,
        "target_hz": float(target_hz),
        "vehicle_config": vehicle_config,
        "best_planner_genome": best_genome,
        "planner_config": planner_consts,
    }


def build_flog_header(
    session_start_timestamp: float,
    meta: Dict[str, Any],
    frame_size: int = FRAME_SIZE,
) -> bytes:
    """Serializes the versioned .flog file header with CRC16-CCITT."""
    meta_bytes = json.dumps(meta, separators=(",", ":")).encode("utf-8")
    prefix_no_crc = HEADER_PREFIX_NO_CRC_STRUCT.pack(
        FLOG_MAGIC,
        FLOG_VERSION,
        int(frame_size),
        float(session_start_timestamp),
        len(meta_bytes),
    )
    hcrc = crc16_ccitt(prefix_no_crc + meta_bytes)
    return prefix_no_crc + struct.pack("<H", hcrc) + meta_bytes


def parse_flog_header(raw_prefix: bytes, read_more_fn) -> Tuple[Dict[str, Any], int]:
    """Parses and CRC-verifies a .flog header from a 22-byte prefix + reader callback."""
    if len(raw_prefix) < HEADER_PREFIX_SIZE:
        raise ValueError(f"Truncated .flog header ({len(raw_prefix)} bytes)")
    magic, version, frame_size, start_ts, meta_len, expected_crc = HEADER_PREFIX_STRUCT.unpack(raw_prefix)
    if magic != FLOG_MAGIC:
        raise ValueError(f"Invalid .flog magic: {magic!r}")
    if version not in FLOG_SUPPORTED_VERSIONS:
        raise ValueError(f"Unsupported .flog version: {version}")
    if frame_size != FRAME_SIZE_BY_VERSION[version]:
        raise ValueError(
            f"Unsupported .flog frame_size: {frame_size} (expected {FRAME_SIZE_BY_VERSION[version]} for v{version})"
        )

    meta_bytes = read_more_fn(meta_len)
    if len(meta_bytes) < meta_len:
        raise ValueError(f"Truncated .flog metadata JSON ({len(meta_bytes)}/{meta_len} bytes)")

    actual_crc = crc16_ccitt(raw_prefix[:20] + meta_bytes)
    if actual_crc != expected_crc:
        raise ValueError(f"Corrupt .flog header CRC (got 0x{actual_crc:04X}, expected 0x{expected_crc:04X})")

    meta = json.loads(meta_bytes.decode("utf-8")) if meta_len > 0 else {}
    header_info = {
        "format_version": int(version),
        "frame_size": int(frame_size),
        "session_start_timestamp": float(start_ts),
        "meta_json_len": int(meta_len),
        "header_bytes": HEADER_PREFIX_SIZE + int(meta_len),
        "meta": meta,
    }
    return header_info, HEADER_PREFIX_SIZE + int(meta_len)


def pack_flog_frame(
    *,
    step_counter: int,
    ts_offset_s: float,
    sim_time: float,
    dt: float,
    tof_ranges_m: Sequence[float],
    tof_target0_status: Optional[Sequence[int]] = None,
    v_est: float = 0.0,
    steer_actual_deg: float = 0.0,
    yaw_deg: float = 0.0,
    pitch_deg: float = 0.0,
    roll_deg: float = 0.0,
    gyro_z: float = 0.0,
    accel_fwd: float = 0.0,
    accel_lat: float = 0.0,
    rpms_cmd: Optional[Sequence[float]] = None,
    rpms_act: Optional[Sequence[float]] = None,
    servo_pulse_us: int = 1510,
    slip_state_id: int = 0,
    slip_ratio: float = 0.0,
    flags: int = 0,
    v_cmd: float = 0.0,
    v_tgt: float = 0.0,
    steer_cmd_deg: float = 0.0,
    mode_id: int = 0,
    recovery_state_id: int = 0,
    winner_id: int = 0,
    shield_chosen_id: int = -1,
    osqp_iters: int = 0,
    osqp_iters_alt: int = 0,
    step_ms: float = 0.0,
    plan_ms: float = 0.0,
    map_ms: float = 0.0,
    scout_ms: float = 0.0,
    pose_x: float = 0.0,
    pose_y: float = 0.0,
    pose_yaw: float = 0.0,
    slip_diff_err: Optional[float] = None,
    slip_axle_disc: Optional[float] = None,
    slip_accel_mismatch: Optional[float] = None,
) -> bytes:
    """Packs a single 167-byte (v2) fixed binary frame with zero JSON/numpy allocations."""
    ts_ticks = _clamp_int(ts_offset_s * 10000.0, 0, 0xFFFFFFFF)

    # 16 ToF distances in mm (0 = offline/missing; valid readings clamped to 1..65535 mm)
    t0, t1, t2, t3, t4, t5, t6, t7, t8, t9, t10, t11, t12, t13, t14, t15 = (
        0 if (i >= len(tof_ranges_m) or tof_ranges_m[i] <= 0.0 or not math.isfinite(tof_ranges_m[i]))
        else _clamp_int(tof_ranges_m[i] * 1000.0, 1, 65535)
        for i in range(16)
    )

    if tof_target0_status is not None and len(tof_target0_status) >= 16:
        s0, s1, s2, s3, s4, s5, s6, s7, s8, s9, s10, s11, s12, s13, s14, s15 = (
            int(tof_target0_status[i]) & 0xFF for i in range(16)
        )
    else:
        s0 = s1 = s2 = s3 = s4 = s5 = s6 = s7 = s8 = s9 = s10 = s11 = s12 = s13 = s14 = s15 = 255

    if rpms_cmd is not None and len(rpms_cmd) >= 4:
        rc0 = _clamp_int(rpms_cmd[0], -32768, 32767)
        rc1 = _clamp_int(rpms_cmd[1], -32768, 32767)
        rc2 = _clamp_int(rpms_cmd[2], -32768, 32767)
        rc3 = _clamp_int(rpms_cmd[3], -32768, 32767)
    else:
        rc0 = rc1 = rc2 = rc3 = 0

    if rpms_act is not None and len(rpms_act) >= 4:
        ra0 = _clamp_int(rpms_act[0], -32768, 32767)
        ra1 = _clamp_int(rpms_act[1], -32768, 32767)
        ra2 = _clamp_int(rpms_act[2], -32768, 32767)
        ra3 = _clamp_int(rpms_act[3], -32768, 32767)
    else:
        ra0 = ra1 = ra2 = ra3 = 0

    body = FRAME_BODY_STRUCT.pack(
        FRAME_SYNC,
        int(step_counter) & 0xFFFFFFFF,
        ts_ticks,
        float(sim_time),
        float(dt),
        t0, t1, t2, t3, t4, t5, t6, t7, t8, t9, t10, t11, t12, t13, t14, t15,
        s0, s1, s2, s3, s4, s5, s6, s7, s8, s9, s10, s11, s12, s13, s14, s15,
        float(v_est),
        float(steer_actual_deg),
        float(yaw_deg),
        float(pitch_deg),
        float(roll_deg),
        float(gyro_z),
        float(accel_fwd),
        float(accel_lat),
        rc0, rc1, rc2, rc3,
        ra0, ra1, ra2, ra3,
        _clamp_int(servo_pulse_us, 0, 65535),
        int(slip_state_id) & 0xFF,
        _clamp_int(slip_ratio * 1000.0, -32768, 32767),
        int(flags) & 0xFFFF,
        float(v_cmd),
        float(v_tgt),
        float(steer_cmd_deg),
        int(mode_id) & 0xFF,
        int(recovery_state_id) & 0xFF,
        int(winner_id) & 0xFF,
        max(-128, min(127, int(shield_chosen_id))),
        _clamp_int(osqp_iters, 0, 255),
        _clamp_int(osqp_iters_alt, 0, 255),
        _clamp_int(step_ms * 100.0, 0, 65535),
        _clamp_int(plan_ms * 100.0, 0, 65535),
        _clamp_int(map_ms * 100.0, 0, 65535),
        _clamp_int(scout_ms * 100.0, 0, 65535),
        float(pose_x),
        float(pose_y),
        float(pose_yaw),
        SLIP_TERM_NA if slip_diff_err is None else _clamp_int(slip_diff_err * 1000.0, -32767, 32767),
        SLIP_TERM_NA if slip_axle_disc is None else _clamp_int(slip_axle_disc * 1000.0, -32767, 32767),
        SLIP_TERM_NA if slip_accel_mismatch is None else _clamp_int(slip_accel_mismatch * 100.0, -32767, 32767),
    )
    return body + struct.pack("<H", crc16_ccitt(body))


def unpack_flog_frame(
    raw: bytes, session_start_timestamp: float = 0.0, version: int = FLOG_VERSION
) -> Optional[Dict[str, Any]]:
    """Unpacks and CRC-verifies a single .flog frame (v1 161 B or v2 167 B) into a normalized dict."""
    frame_struct = FRAME_STRUCT_V1 if version == 1 else FRAME_STRUCT
    if len(raw) != frame_struct.size or raw[:2] != FRAME_SYNC:
        return None
    unpacked = frame_struct.unpack(raw)
    if crc16_ccitt(raw[:-2]) != unpacked[-1]:
        return None

    step_counter = unpacked[1]
    ts_offset_100us = unpacked[2]
    sim_time = unpacked[3]
    dt = unpacked[4]
    tof_mm = list(unpacked[5:21])
    tof_target0_status = list(unpacked[21:37])
    (
        v_est,
        steer_actual_deg,
        yaw_deg,
        pitch_deg,
        roll_deg,
        gyro_z,
        accel_fwd,
        accel_lat,
    ) = unpacked[37:45]
    rpms_cmd = [float(x) for x in unpacked[45:49]]
    rpms_act = [float(x) for x in unpacked[49:53]]
    servo_pulse_us = int(unpacked[53])
    slip_state_id = int(unpacked[54])
    slip_ratio = unpacked[55] / 1000.0
    flags = int(unpacked[56])
    v_cmd, v_tgt, steer_cmd_deg = unpacked[57:60]
    mode_id = int(unpacked[60])
    recovery_state_id = int(unpacked[61])
    winner_id = int(unpacked[62])
    shield_chosen_id = int(unpacked[63])
    osqp_iters = int(unpacked[64])
    osqp_iters_alt = int(unpacked[65])
    step_ms = unpacked[66] / 100.0
    plan_ms = unpacked[67] / 100.0
    map_ms = unpacked[68] / 100.0
    scout_ms = unpacked[69] / 100.0
    pose_x, pose_y, pose_yaw = unpacked[70:73]
    slip_terms: Dict[str, Optional[float]] = {
        "slip_diff_err": None, "slip_axle_disc": None, "slip_accel_mismatch": None,
    }
    if version >= 2:
        t_diff, t_axle, t_accel = unpacked[73:76]
        if t_diff != SLIP_TERM_NA:
            slip_terms["slip_diff_err"] = t_diff / 1000.0            # rad/s
        if t_axle != SLIP_TERM_NA:
            slip_terms["slip_axle_disc"] = t_axle / 1000.0           # m/s
        if t_accel != SLIP_TERM_NA:
            slip_terms["slip_accel_mismatch"] = t_accel / 100.0      # m/s^2

    flags_dict = {
        "override_active": bool(flags & FlogFlag.OVERRIDE_ACTIVE),
        "fake_data": bool(flags & FlogFlag.FAKE_DATA),
        "imu_online": bool(flags & FlogFlag.IMU_ONLINE),
        "stm32_front": bool(flags & FlogFlag.STM32_FRONT),
        "stm32_rear": bool(flags & FlogFlag.STM32_REAR),
        "mcu_main_connected": bool(flags & FlogFlag.MCU_MAIN_CONNECTED),
        "mcu_tof_connected": bool(flags & FlogFlag.MCU_TOF_CONNECTED),
        "tof_front_ok": bool(flags & FlogFlag.TOF_FRONT_OK),
        "has_imu_yaw": bool(flags & FlogFlag.HAS_IMU_YAW),
        "planner_running": bool(flags & FlogFlag.PLANNER_RUNNING),
        "brain_stepped": bool(flags & FlogFlag.BRAIN_STEPPED),
        "is_wrong_way": bool(flags & FlogFlag.IS_WRONG_WAY),
        "is_on_ramp": bool(flags & FlogFlag.IS_ON_RAMP),
        "shield_active": bool(flags & FlogFlag.SHIELD_ACTIVE),
        "shield_reverse": bool(flags & FlogFlag.SHIELD_REVERSE),
        "run_mode_enabled": bool(flags & FlogFlag.RUN_MODE_ENABLED),
    }

    return {
        "step_counter": int(step_counter),
        "timestamp": float(session_start_timestamp) + (ts_offset_100us / 10000.0),
        "ts_offset_s": ts_offset_100us / 10000.0,
        "sim_time": float(sim_time),
        "dt": float(dt),
        "tof_mm": tof_mm,
        "tof_ranges_raw": [round(mm / 1000.0, 3) for mm in tof_mm],
        "tof_target0_status": tof_target0_status,
        "v_est": float(v_est),
        "v_real": float(v_est),
        "steer_actual_deg": float(steer_actual_deg),
        "yaw_deg": float(yaw_deg),
        "pitch_deg": float(pitch_deg),
        "roll_deg": float(roll_deg),
        "gyro_z": float(gyro_z),
        "accel_fwd": float(accel_fwd),
        "accel_lat": float(accel_lat),
        "rpms_cmd": rpms_cmd,
        "rpms_act": rpms_act,
        "servo_pulse_us": servo_pulse_us,
        "slip_state_id": slip_state_id,
        "slip_state": decode_slip_state_id(slip_state_id),
        "slip_ratio": float(slip_ratio),
        "flags": flags,
        "flags_dict": flags_dict,
        "v_cmd": float(v_cmd),
        "v_tgt": float(v_tgt),
        "steer_cmd_deg": float(steer_cmd_deg),
        "mode_id": mode_id,
        "mode": decode_mode_id(mode_id),
        "recovery_state_id": recovery_state_id,
        "recovery_state": decode_recovery_state_id(recovery_state_id),
        "winner_id": winner_id,
        "shield_chosen_id": shield_chosen_id,
        "shield_chosen": SHIELD_CHOSEN_NAMES.get(shield_chosen_id),
        "osqp_iters": osqp_iters,
        "osqp_iters_alt": osqp_iters_alt,
        "step_ms": float(step_ms),
        "plan_ms": float(plan_ms),
        "map_ms": float(map_ms),
        "scout_ms": float(scout_ms),
        "pose": [float(pose_x), float(pose_y), float(pose_yaw)],
        **slip_terms,
    }


class BinaryFlightLogger:
    """
    Power-kill-safe append-only binary flight logger (.flog).
    Core 1 pushes packed fixed-size frames non-blockingly; Core 2/3 writer
    flushes every ~250 ms (~15 frames) and os.fsync()s every ~500 ms.
    """

    def __init__(
        self,
        output_dir: str = DEFAULT_DATA_DIR,
        session_name: Optional[str] = None,
        target_hz: float = 60.0,
        flush_interval_s: float = 0.25,
        batch_frames: int = 15,
        fsync_interval_s: float = 0.50,
        queue_maxsize: int = 600,
        min_free_space_bytes: int = 5 * 1024 * 1024 * 1024,
        max_dir_bytes: int = 10 * 1024 * 1024 * 1024,
    ):
        self.output_dir = output_dir
        os.makedirs(self.output_dir, exist_ok=True)
        self.target_hz = float(target_hz)
        self.flush_interval_s = float(flush_interval_s)
        self.batch_frames = max(1, int(batch_frames))
        self.fsync_interval_s = float(fsync_interval_s)
        self.min_free_space_bytes = int(min_free_space_bytes)
        self.max_dir_bytes = int(max_dir_bytes)

        self.session_name = session_name
        self._rotate_seq = 0
        now_dt = datetime.datetime.now()
        timestamp_str = now_dt.strftime("%Y%m%d_%H%M%S")
        self.session_id = f"{session_name}_{timestamp_str}" if session_name else f"session_{timestamp_str}"
        self.created_at = now_dt.isoformat()
        self.session_start_timestamp = time.time()
        self.flog_path = os.path.join(self.output_dir, f"{self.session_id}.flog")

        self.meta = _collect_flog_metadata(self.session_id, self.created_at, target_hz=self.target_hz)
        self.header_bytes = build_flog_header(self.session_start_timestamp, self.meta)

        self.queue: queue.Queue = queue.Queue(maxsize=max(32, int(queue_maxsize)))
        self.running = False
        self.worker_thread: Optional[threading.Thread] = None
        self._fp: Optional[Any] = None

        self.total_frames_recorded = 0
        self.total_bytes_written = 0
        self.dropped_frames = 0

        self._cleanup_old_session_files()

    def start(self) -> None:
        if self.running:
            return
        self._fp = open(self.flog_path, "wb")
        self._fp.write(self.header_bytes)
        self._fp.flush()
        os.fsync(self._fp.fileno())
        self.total_bytes_written = len(self.header_bytes)

        self.running = True
        self.worker_thread = threading.Thread(target=self._writer_loop, name="FlogWriter", daemon=True)
        self.worker_thread.start()
        print(f"[FlogLogger] Recording 60 Hz binary flight log to: {self.flog_path}")

    def stop(self) -> None:
        if not self.running and self._fp is None:
            return
        self.running = False
        if self.worker_thread is not None:
            self.worker_thread.join(timeout=3.0)
            self.worker_thread = None
        if self._fp is not None:
            try:
                remaining = bytearray()
                cnt = 0
                while True:
                    try:
                        chunk = self.queue.get_nowait()
                        if isinstance(chunk, tuple) and len(chunk) >= 4 and chunk[0] == "__ROTATE__":
                            continue
                        remaining.extend(chunk)
                        cnt += 1
                    except queue.Empty:
                        break
                if remaining:
                    self._fp.write(remaining)
                    self.total_frames_recorded += cnt
                    self.total_bytes_written += len(remaining)
                self._fp.flush()
                os.fsync(self._fp.fileno())
            except Exception as e:
                print(f"[FlogLogger] Flush error on stop: {e}")
            finally:
                try:
                    self._fp.close()
                except Exception:
                    pass
                self._fp = None
        print(f"[FlogLogger] Stopped. Frames: {self.total_frames_recorded}, Dropped: {self.dropped_frames}")

    def rotate_session(self) -> str:
        """
        Non-blocking session rotation for Core 1:
        Creates a new .flog session ID + header and enqueues an atomic file switch
        handled by the Core 2/3 writer thread (flush + fsync + close old, open new).
        """
        now_dt = datetime.datetime.now()
        timestamp_str = now_dt.strftime("%Y%m%d_%H%M%S")
        base_id = f"{self.session_name}_{timestamp_str}" if self.session_name else f"session_{timestamp_str}"
        if base_id == self.session_id or os.path.exists(os.path.join(self.output_dir, f"{base_id}.flog")):
            self._rotate_seq += 1
            new_session_id = f"{base_id}_{self._rotate_seq:02d}"
        else:
            new_session_id = base_id

        new_created_at = now_dt.isoformat()
        new_start_ts = time.time()
        new_flog_path = os.path.join(self.output_dir, f"{new_session_id}.flog")
        new_meta = dict(self.meta)
        new_meta["session_id"] = new_session_id
        new_meta["created_at"] = new_created_at
        new_header = build_flog_header(new_start_ts, new_meta)

        self.session_id = new_session_id
        self.created_at = new_created_at
        self.session_start_timestamp = new_start_ts
        self.flog_path = new_flog_path
        self.meta = new_meta
        self.header_bytes = new_header
        self.total_frames_recorded = 0
        self.dropped_frames = 0
        self.total_bytes_written = len(new_header)

        if self.running:
            sentinel = ("__ROTATE__", new_session_id, new_flog_path, new_header)
            try:
                self.queue.put_nowait(sentinel)
            except queue.Full:
                try:
                    self.queue.get_nowait()
                except queue.Empty:
                    pass
                try:
                    self.queue.put_nowait(sentinel)
                except queue.Full:
                    pass
        print(f"[FlogLogger] Rotating to new flight log session: {new_flog_path}")
        return new_session_id

    def record_frame_bytes(self, frame_bytes: bytes) -> bool:
        """Strictly non-blocking ingestion of a pre-packed frame (see pack_flog_frame)."""
        if not self.running:
            return False
        try:
            self.queue.put_nowait(frame_bytes)
            return True
        except queue.Full:
            self.dropped_frames += 1
            return False

    def _writer_loop(self) -> None:
        try:
            from core_manager import set_core_affinity
            set_core_affinity({2, 3}, "FlogWriter")
        except Exception:
            pass

        buf = bytearray()
        buf_frames = 0
        last_flush = time.monotonic()
        last_fsync = last_flush
        dirty_since_fsync = False
        disk_check_counter = 0

        def _handle_rotate(new_path: str, new_hdr: bytes) -> None:
            nonlocal buf, buf_frames, last_flush, last_fsync, dirty_since_fsync
            if self._fp is not None:
                try:
                    if buf:
                        self._fp.write(buf)
                        buf.clear()
                        buf_frames = 0
                    self._fp.flush()
                    os.fsync(self._fp.fileno())
                except Exception as e:
                    print(f"[FlogLogger] Flush error on rotate: {e}")
                finally:
                    try:
                        self._fp.close()
                    except Exception:
                        pass
                    self._fp = None
            try:
                self._fp = open(new_path, "wb")
                self._fp.write(new_hdr)
                self._fp.flush()
                os.fsync(self._fp.fileno())
                dirty_since_fsync = False
                last_flush = time.monotonic()
                last_fsync = last_flush
            except Exception as e:
                print(f"[FlogLogger] Failed opening rotated log {new_path}: {e}")
                self._fp = None

        while self.running or not self.queue.empty():
            rotated = False
            try:
                item = self.queue.get(timeout=0.05)
                if isinstance(item, tuple) and len(item) >= 4 and item[0] == "__ROTATE__":
                    _handle_rotate(item[2], item[3])
                    rotated = True
                else:
                    buf.extend(item)
                    buf_frames += 1
                    while buf_frames < self.batch_frames:
                        try:
                            item = self.queue.get_nowait()
                            if isinstance(item, tuple) and len(item) >= 4 and item[0] == "__ROTATE__":
                                _handle_rotate(item[2], item[3])
                                rotated = True
                                break
                            buf.extend(item)
                            buf_frames += 1
                        except queue.Empty:
                            break
            except queue.Empty:
                pass
            if rotated:
                continue

            now = time.monotonic()
            should_flush = (buf_frames >= self.batch_frames) or (buf_frames > 0 and (now - last_flush) >= self.flush_interval_s)
            if should_flush and self._fp is not None:
                try:
                    self._fp.write(buf)
                    self._fp.flush()
                    self.total_frames_recorded += buf_frames
                    self.total_bytes_written += len(buf)
                    dirty_since_fsync = True
                    disk_check_counter += buf_frames
                except Exception as e:
                    print(f"[FlogLogger] Write error: {e}")
                buf.clear()
                buf_frames = 0
                last_flush = now

            if dirty_since_fsync and (now - last_fsync) >= self.fsync_interval_s and self._fp is not None:
                try:
                    os.fsync(self._fp.fileno())
                    dirty_since_fsync = False
                    last_fsync = now
                except Exception:
                    pass

            if disk_check_counter >= 1800:
                disk_check_counter = 0
                self._check_disk_space()

        if buf_frames > 0 and self._fp is not None:
            try:
                self._fp.write(buf)
                self._fp.flush()
                self.total_frames_recorded += buf_frames
                self.total_bytes_written += len(buf)
            except Exception as e:
                print(f"[FlogLogger] Final flush error: {e}")

    def _cleanup_old_session_files(self) -> None:
        """Deletes oldest .flog/.db files if recording folder exceeds max_dir_bytes."""
        try:
            if not os.path.exists(self.output_dir):
                return
            files = []
            total_size = 0
            for f in os.listdir(self.output_dir):
                if f.endswith((".flog", ".db")):
                    p = os.path.join(self.output_dir, f)
                    try:
                        sz = os.path.getsize(p)
                        mtime = os.path.getmtime(p)
                        files.append((mtime, sz, p))
                        total_size += sz
                    except Exception:
                        pass
            if total_size > self.max_dir_bytes:
                files.sort(key=lambda x: x[0])
                for _, sz, p in files:
                    if total_size <= self.max_dir_bytes * 0.8:
                        break
                    try:
                        os.remove(p)
                        for ext in ("-wal", "-shm"):
                            if os.path.exists(p + ext):
                                os.remove(p + ext)
                        total_size -= sz
                        print(f"[FlogLogger] Auto-deleted old log: {os.path.basename(p)}")
                    except Exception:
                        pass
        except Exception:
            pass

    def _check_disk_space(self) -> None:
        try:
            _, _, free = shutil.disk_usage(self.output_dir)
            if free < self.min_free_space_bytes:
                print(f"[FlogLogger WARNING] Low SD storage! Free: {free / (1024**3):.2f} GB")
        except Exception:
            pass


class FlogReader:
    """Truncation-safe sequential reader for .flog recordings."""

    def __init__(self, flog_path: str):
        self.flog_path = flog_path
        if not os.path.isfile(flog_path):
            raise FileNotFoundError(f".flog file not found: {flog_path}")

        self.truncated_tail_bytes = 0
        self.corrupt_skips = 0
        self.valid_frames = 0

        with open(self.flog_path, "rb") as fp:
            raw_prefix = fp.read(HEADER_PREFIX_SIZE)
            self.header, self.data_offset = parse_flog_header(raw_prefix, fp.read)

        self.session_start_timestamp = self.header["session_start_timestamp"]
        self.meta = self.header["meta"]
        self.version = int(self.header["format_version"])
        self.frame_size = int(self.header["frame_size"])

    def iter_frames(self) -> Iterator[Dict[str, Any]]:
        """Yields decoded frames, stopping cleanly on mid-frame EOF truncation."""
        self.truncated_tail_bytes = 0
        self.corrupt_skips = 0
        self.valid_frames = 0

        with open(self.flog_path, "rb") as fp:
            fp.seek(self.data_offset)
            buf = bytearray()
            while True:
                if len(buf) < self.frame_size:
                    chunk = fp.read(max(65536, self.frame_size - len(buf)))
                    if chunk:
                        buf.extend(chunk)
                if len(buf) < self.frame_size:
                    self.truncated_tail_bytes = len(buf)
                    break

                if buf[:2] != FRAME_SYNC:
                    idx = buf.find(FRAME_SYNC, 1)
                    if idx == -1:
                        self.corrupt_skips += max(0, len(buf) - 1)
                        buf = buf[-1:]
                        continue
                    self.corrupt_skips += idx
                    del buf[:idx]
                    continue

                raw_frame = bytes(buf[:self.frame_size])
                decoded = unpack_flog_frame(raw_frame, self.session_start_timestamp, self.version)
                if decoded is None:
                    # False sync or bit error inside frame: advance past sync and resync
                    self.corrupt_skips += 2
                    del buf[:2]
                    continue

                del buf[:self.frame_size]
                self.valid_frames += 1
                yield decoded


def read_flog_file(flog_path: str) -> Tuple[Dict[str, Any], List[Dict[str, Any]], Dict[str, int]]:
    """Reads all valid frames from a .flog file and returns (header, frames, stats)."""
    reader = FlogReader(flog_path)
    frames = list(reader.iter_frames())
    stats = {
        "valid_frames": reader.valid_frames,
        "truncated_tail_bytes": reader.truncated_tail_bytes,
        "corrupt_skips": reader.corrupt_skips,
    }
    return reader.header, frames, stats


def get_flog_frame_count(flog_path: str) -> int:
    """Fast O(1) frame count estimate from header length and file size."""
    try:
        file_size = os.path.getsize(flog_path)
        if file_size < HEADER_PREFIX_SIZE:
            return 0
        with open(flog_path, "rb") as fp:
            raw_prefix = fp.read(HEADER_PREFIX_SIZE)
        if len(raw_prefix) < HEADER_PREFIX_SIZE:
            return 0
        magic, version, frame_size, _, meta_len, _ = HEADER_PREFIX_STRUCT.unpack(raw_prefix)
        if magic != FLOG_MAGIC or version not in FLOG_SUPPORTED_VERSIONS or frame_size <= 0:
            return 0
        payload_bytes = file_size - (HEADER_PREFIX_SIZE + meta_len)
        return max(0, payload_bytes // frame_size)
    except Exception:
        return 0
