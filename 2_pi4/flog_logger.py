"""
================================================================================
  FOLKRACE PI 4: ULTRA-LIGHTWEIGHT APPEND-ONLY BINARY FLIGHT LOGGER (.flog)
================================================================================
  Replaces heavy 60 Hz JSON/SQLite live flight recording on the Raspberry Pi 4
  with a power-kill-safe, fixed-frame binary append-only log:
    - File header: magic, format version, frame size, session timestamp,
      meta JSON length, CRC16-CCITT, and UTF-8 metadata JSON (session_id,
      git_commit, upload snapshot, vehicle_config.json, best_planner_genome.json, planner_config).
    - Fixed-size binary frame (FRAME_SIZE; older format versions are still readable):
      2-byte sync word (0xFA 0xCE), raw ToF + chassis telemetry + Pi 4 planner outputs
      + the three raw slip_ratio inputs + both ToF targets per zone + STM32 / ToF / ESP32 status
      + other robots, learned walls and known track, ending with CRC16-CCITT.
    - Event records (ESP32 messages, link and failsafe events) are the same size as a frame,
      with their own sync word (0xFA 0xCF), and sit between the frames.
    - Non-blocking Core 1 ingestion into a bounded queue; Core 2/3 background
      writer appends ~15 frames every ~250 ms with flush() + periodic os.fsync()
      every ~500 ms so sudden power loss loses at most ~0.25-0.5 s with zero
      file corruption.
================================================================================
"""

import os
import sys
import glob
import hashlib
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
FLOG_VERSION = 4          # version written by this logger
FLOG_SUPPORTED_VERSIONS = (1, 2, 3, 4)
FRAME_SYNC = b"\xFA\xCE"
EVENT_SYNC = b"\xFA\xCF"  # text event record (v3+)
MCU400_SYNC = b"\xFA\xD0" # 400 Hz MCU tick batch record (v4+)

# Header prefix: magic(4s), version(H), frame_size(H), session_start_ts(d), meta_len(I), header_crc16(H)
HEADER_PREFIX_FMT = "<4sHHdIH"
HEADER_PREFIX_STRUCT = struct.Struct(HEADER_PREFIX_FMT)
HEADER_PREFIX_NO_CRC_STRUCT = struct.Struct("<4sHHdI")
HEADER_PREFIX_SIZE = HEADER_PREFIX_STRUCT.size  # 22 bytes

# Fixed frame (each version appends to the one before it):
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
#   [v2+] slip_diff_err_mrad_s(h), slip_axle_disc_mm_s(h), slip_accel_mismatch_cm_s2(h); INT16_MIN = n/a
#   [v3+] tof_target0_mm(16H), tof_target1_mm(16H), tof_target1_status(16B)
#   [v3+] stm32_front_status(h), stm32_rear_status(h); -1 = axle offline or not reported
#   [v3+] status_bits(H): see FlogStatus
#   [v3+] chassis_age_ms(H), tof_age_ms(4H, sensors 1-4): age of the data this frame's step used; 65535 = n/a
#   [v3+] pi_temp_c_x10(h), pi_throttled(I): Raspberry Pi firmware throttle flags; INT16_MIN / all ones = n/a
#   [v4+] race block, RACE_STRUCT (brain/race_telemetry.py; scaled in _pack_race):
#         race_bits(H): see FlogRace; moving_ms(H), braked_ms(H); wall_laps(B), flow_conf_pct(B)
#         map: fit_pct(B), strikes(B), searches(B), place(H), places(H), x_mm(h), y_mm(h), yaw_x1e4(h), wheel_scale_x1e4(H)
#         followed robot on the map: gap_cm(h), side_cm(h), speed_cm_s(h), unseen_ms(H)
#         gap target: x_mm(h), y_mm(h), width_mm(H)
#         opponents: count(B), then FLOG_MAX_OPPONENTS times (nearest first)
#         x_mm(h), y_mm(h), dist_mm(H), closing_cm_s(h), speed_cm_s(h), id(H), age_x10(B), bits(B): see FlogOpponent
#   crc16(H)
FRAME_FORMAT_V1 = "<2sIIff16H16B8f4h4hHBhH3f3Bb2B4H3fH"
FRAME_FORMAT_V2 = "<2sIIff16H16B8f4h4hHBhH3f3Bb2B4H3f3hH"
FRAME_FORMAT_V3 = "<2sIIff16H16B8f4h4hHBhH3f3Bb2B4H3f3h16H16H16BhhHH4HhIH"
FLOG_MAX_OPPONENTS = 3
RACE_FORMAT = "<HHHBBBBBHHhhhHhhhHhhHB" + "hhHhhHBB" * FLOG_MAX_OPPONENTS
FRAME_FORMAT = FRAME_FORMAT_V3[:-1] + RACE_FORMAT[1:] + "H"
FRAME_STRUCT_V1 = struct.Struct(FRAME_FORMAT_V1)
FRAME_STRUCT_V2 = struct.Struct(FRAME_FORMAT_V2)
FRAME_STRUCT_V3 = struct.Struct(FRAME_FORMAT_V3)
FRAME_STRUCT = struct.Struct(FRAME_FORMAT)
FRAME_STRUCT_BY_VERSION = {1: FRAME_STRUCT_V1, 2: FRAME_STRUCT_V2, 3: FRAME_STRUCT_V3, 4: FRAME_STRUCT}
FRAME_BODY_STRUCT = struct.Struct(FRAME_FORMAT_V3[:-1])  # everything before the race block
RACE_STRUCT = struct.Struct(RACE_FORMAT)
FRAME_SIZE_V1 = FRAME_STRUCT_V1.size
FRAME_SIZE_V2 = FRAME_STRUCT_V2.size
FRAME_SIZE_V3 = FRAME_STRUCT_V3.size
FRAME_SIZE = FRAME_STRUCT.size        # current version
FRAME_SIZE_BY_VERSION = {v: s.size for v, s in FRAME_STRUCT_BY_VERSION.items()}
SLIP_TERM_NA = -32768                  # int16 sentinel: terms not reported (older ESP32 firmware)
STM32_STATUS_NA = -1                   # int16 sentinel: no status byte for this axle
AGE_NA = 65535                         # ms sentinel: no data received yet
PI_TEMP_NA = -32768
PI_THROTTLED_NA = 0xFFFFFFFF
PI_HEALTH_PERIOD_S = 1.0               # how often the writer thread reads temperature and throttle flags

# Event record: sync, ts_offset_100us, step_counter, text length, zero-padded text, crc16
EVENT_HEAD_STRUCT = struct.Struct("<2sIIH")
EVENT_TEXT_MAX = FRAME_SIZE - EVENT_HEAD_STRUCT.size - 2

# 400 Hz MCU tick batch record (same fixed FRAME_SIZE as frames & events):
#   sync(2), ts_offset_100us(I), step_counter(I), count(B),
#   count * 28B Mcu400HzSample (<I11hBB), zero-pad to FRAME_SIZE-2, crc16(H).
#   349 - 11 - 2 = 336 bytes payload = exactly 12 samples per record (zero padding waste).
MCU400_HEAD_STRUCT = struct.Struct("<2sIIB")
MCU400_SAMPLE_STRUCT = struct.Struct("<I11hBB")
MCU400_SAMPLE_SIZE = MCU400_SAMPLE_STRUCT.size  # 28 bytes
MCU400_MAX_PER_RECORD = (FRAME_SIZE - MCU400_HEAD_STRUCT.size - 2) // MCU400_SAMPLE_SIZE  # 12


class FlogStatus:
    """status_bits of a v3+ frame."""
    TOF_SENSOR_1 = 1 << 0    # ESP32_ToF sensor online, one bit per sensor id
    TOF_SENSOR_2 = 1 << 1
    TOF_SENSOR_3 = 1 << 2
    TOF_SENSOR_4 = 1 << 3
    TOF_FRONT_STALE = 1 << 4
    ESTOP_LATCHED = 1 << 5   # ESP32_Main
    DRIVE_STOPPED = 1 << 6   # ESP32_Main


class FlogRace:
    """race_bits of a v4+ frame."""
    HAS_RACE = 1 << 0         # the brain ran in this frame: the race block says something
    BRAKING_FOR_ROBOT = 1 << 1
    PATH_SCOUT = 1 << 2
    FLOW_LOCKED = 1 << 3
    WALLS_LOCATED = 1 << 4    # learned walls: own place in them known ...
    WALLS_TRUSTED = 1 << 5    # ... and in use
    LAP_ROBOT = 1 << 6
    MAP = 1 << 7              # the robot drives with a map
    MAP_LOCATED = 1 << 8
    MAP_GOOD = 1 << 9
    MAP_TRUE_PLACE = 1 << 10  # Webots only
    LINE_SHIFT = 11           # 3 bits: index into LINE_STATES


LINE_STATES = ("", "GUIDES", "DRIVES", "BLOCKED", "SHIELD")


class FlogOpponent:
    """bits of one opponent in a v4+ frame."""
    ONCOMING = 1 << 0
    SURE = 1 << 1
    FOLLOWED = 1 << 2


class FlogFlag:
    """16-bit flags packed into each binary .flog frame."""
    OVERRIDE_ACTIVE = 1 << 0     # manual override; v1/v2 files stored "ESP32 is obeying commands" here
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
    "KNOWN_LINE": 32,
    "RAMP_KNOWN_LINE": 33,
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
    "OFFLINE": 6,        # planner running but a link is down (failsafe)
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


BUILD_INFO_NAME = "build_info.json"  # written next to the Pi scripts by every upload


def file_digest(path: str) -> Optional[str]:
    """Short content hash of a file, None if it cannot be read."""
    try:
        with open(path, "rb") as f:
            return hashlib.sha1(f.read()).hexdigest()[:12]
    except OSError:
        return None


def _collect_build_info(base_dir: str = BASE_DIR) -> Dict[str, Any]:
    """
    Which code is running: the upload's git snapshot id, the uploaded files that no longer
    match it (edited on the Pi, or copied by hand) and hashes of the compiled libraries.
    """
    build: Dict[str, Any] = {}
    try:
        with open(os.path.join(base_dir, BUILD_INFO_NAME), "r", encoding="utf-8") as f:
            build = dict(json.load(f))
        files = build.pop("files", {})
        build["mismatched"] = sorted(
            rel for rel, digest in files.items() if file_digest(os.path.join(base_dir, rel)) != digest
        )
    except (OSError, ValueError):
        pass
    native: Dict[str, str] = {}
    for lib in sorted(glob.glob(os.path.join(base_dir, "brain", "*.so"))):
        native[os.path.basename(lib)] = file_digest(lib) or ""
    if native:
        build["native"] = native
    return build


def _collect_flog_metadata(session_id: str, created_at: str, target_hz: float = 60.0) -> Dict[str, Any]:
    """Collects the build info, vehicle_config.json, best_planner_genome.json, and planner_config once at init."""
    build = _collect_build_info()
    if build.get("mismatched"):
        print(f"[FlogLogger] Files differ from upload {build.get('snapshot')}: {', '.join(build['mismatched'])}")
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
        "git_commit": git_commit or str(build.get("head") or ""),
        "build": build,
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


def _age_ms(age_s: Optional[float]) -> int:
    return AGE_NA if age_s is None else _clamp_int(age_s * 1000.0, 0, AGE_NA - 1)


def _pack_race(
    race: Optional[Dict[str, Any]],
    opponents: Optional[Sequence[Dict[str, Any]]],
    gap: Optional[Sequence[float]],
    flow_locked: bool,
    flow_conf: float,
) -> bytes:
    """The race block: race_state() of brain/race_telemetry.py, the opponents and the gap target."""
    def i16(value: float, scale: float) -> int:
        return _clamp_int(value * scale, -32767, 32767)

    def u16(value: float, scale: float) -> int:
        return _clamp_int(value * scale, 0, 65535)

    race = race or {}
    walls, track, robot = race.get("walls"), race.get("map"), race.get("lap_robot")
    bits = 0
    if walls is not None:  # only frames of a running brain have it
        bits |= FlogRace.HAS_RACE
        bits |= FlogRace.WALLS_LOCATED if walls["located"] else 0
        bits |= FlogRace.WALLS_TRUSTED if walls["trusted"] else 0
    if race.get("braking"):
        bits |= FlogRace.BRAKING_FOR_ROBOT
    if race.get("path_scout"):
        bits |= FlogRace.PATH_SCOUT
    if flow_locked:
        bits |= FlogRace.FLOW_LOCKED
    map_vals = (0,) * 9
    if track is not None:
        bits |= FlogRace.MAP
        bits |= FlogRace.MAP_LOCATED if track["located"] else 0
        bits |= FlogRace.MAP_GOOD if track["good"] else 0
        bits |= FlogRace.MAP_TRUE_PLACE if track["true_place"] else 0
        bits |= LINE_STATES.index(track["line"]) << FlogRace.LINE_SHIFT
        x, y, yaw = track["pose"]
        map_vals = (
            _clamp_int(track["fit"] * 100.0, 0, 255), _clamp_int(track["strikes"], 0, 255),
            _clamp_int(track["searches"], 0, 255), u16(track["place"], 1.0), u16(track["places"], 1.0),
            i16(x, 1000.0), i16(y, 1000.0), i16(math.remainder(yaw, 2.0 * math.pi), 10000.0),
            u16(track["wheel_scale"], 10000.0),
        )
    robot_vals = (0,) * 4
    if robot is not None:
        bits |= FlogRace.LAP_ROBOT
        robot_vals = (i16(robot["gap"], 100.0), i16(robot["side"], 100.0), i16(robot["speed"], 100.0),
                      u16(robot["unseen_s"], 1000.0))
    gx, gy, gw = gap if gap is not None and len(gap) >= 3 else (0.0, 0.0, 0.0)
    near = sorted(opponents or (), key=lambda o: o["dist"])[:FLOG_MAX_OPPONENTS]
    opp_vals: List[int] = []
    for o in near:
        opp_vals += (
            i16(o["x"], 1000.0), i16(o["y"], 1000.0), u16(o["dist"], 1000.0), i16(o["closing"], 100.0),
            i16(o["speed"], 100.0), int(o["id"]) & 0xFFFF, _clamp_int(o["age"] * 10.0, 0, 255),
            (FlogOpponent.ONCOMING if o["oncoming"] else 0) | (FlogOpponent.SURE if o["sure"] else 0)
            | (FlogOpponent.FOLLOWED if o["followed"] else 0),
        )
    opp_vals += (0,) * (8 * (FLOG_MAX_OPPONENTS - len(near)))
    return RACE_STRUCT.pack(
        bits, u16(race.get("moving_s", 0.0), 1000.0), u16(race.get("braked_s", 0.0), 1000.0),
        _clamp_int(walls["laps"], 0, 255) if walls else 0, _clamp_int(flow_conf * 100.0, 0, 255),
        *map_vals, *robot_vals,
        i16(gx, 1000.0), i16(gy, 1000.0), u16(gw, 1000.0), len(near), *opp_vals,
    )


def _unpack_race(vals: Sequence[int]) -> Dict[str, Any]:
    """Back to the names and units of the brain's telemetry."""
    bits = vals[0]
    ran = bool(bits & FlogRace.HAS_RACE)
    race: Dict[str, Any] = {
        "braking": bool(bits & FlogRace.BRAKING_FOR_ROBOT), "moving_s": vals[1] / 1000.0, "braked_s": vals[2] / 1000.0,
        "path_scout": bool(bits & FlogRace.PATH_SCOUT) if ran else None,
        "walls": {"located": bool(bits & FlogRace.WALLS_LOCATED), "trusted": bool(bits & FlogRace.WALLS_TRUSTED),
                  "laps": vals[3]} if ran else None,
        "lap_robot": None, "map": None,
    }
    if bits & FlogRace.MAP:
        line = (bits >> FlogRace.LINE_SHIFT) & 7
        race["map"] = {
            "located": bool(bits & FlogRace.MAP_LOCATED), "good": bool(bits & FlogRace.MAP_GOOD),
            "fit": vals[5] / 100.0, "strikes": vals[6], "searches": vals[7], "place": vals[8], "places": vals[9],
            "pose": [vals[10] / 1000.0, vals[11] / 1000.0, vals[12] / 10000.0], "wheel_scale": vals[13] / 10000.0,
            "line": LINE_STATES[line] if line < len(LINE_STATES) else "",
            "true_place": bool(bits & FlogRace.MAP_TRUE_PLACE),
        }
    if bits & FlogRace.LAP_ROBOT:
        race["lap_robot"] = {"gap": vals[14] / 100.0, "side": vals[15] / 100.0, "speed": vals[16] / 100.0,
                             "unseen_s": vals[17] / 1000.0}
    opponents = []
    for k in range(min(vals[21], FLOG_MAX_OPPONENTS)):
        x, y, dist, closing, speed, track_id, age, obits = vals[22 + 8 * k:30 + 8 * k]
        opponents.append({
            "x": x / 1000.0, "y": y / 1000.0, "dist": dist / 1000.0, "closing": closing / 100.0, "speed": speed / 100.0,
            "oncoming": bool(obits & FlogOpponent.ONCOMING), "id": track_id, "age": age / 10.0,
            "sure": bool(obits & FlogOpponent.SURE), "followed": bool(obits & FlogOpponent.FOLLOWED),
        })
    return {
        "race": race, "opponents": opponents, "gap": [vals[18] / 1000.0, vals[19] / 1000.0, vals[20] / 1000.0],
        "track_flow_locked": bool(bits & FlogRace.FLOW_LOCKED), "track_flow_conf": vals[4] / 100.0,
    }


def encode_state(obj: Any, skip_prefix: str = "") -> Dict[str, Any]:
    """An object's plain attributes and numpy arrays as JSON-safe values (header brain_state)."""
    import numpy as np

    out: Dict[str, Any] = {}
    for name, value in vars(obj).items():
        if skip_prefix and name.startswith(skip_prefix):
            continue
        if isinstance(value, np.ndarray):
            data = binascii.b2a_base64(np.ascontiguousarray(value).tobytes(), newline=False).decode("ascii")
            out[name] = {"dtype": value.dtype.str, "shape": list(value.shape), "data": data}
            continue
        if isinstance(value, np.generic):
            value = value.item()
        if value is None or isinstance(value, (bool, int, float, str)):
            out[name] = value
        elif isinstance(value, list) and all(isinstance(v, (bool, int, float)) for v in value):
            out[name] = [v.item() if isinstance(v, np.generic) else v for v in value]
    return out


def restore_state(obj: Any, state: Dict[str, Any]) -> None:
    """Puts encode_state() values back on a freshly built object."""
    import numpy as np

    for name, value in state.items():
        if not hasattr(obj, name):
            continue
        if isinstance(value, dict):
            raw = binascii.a2b_base64(value["data"])
            value = np.frombuffer(raw, dtype=value["dtype"]).reshape(value["shape"]).copy()
        setattr(obj, name, value)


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
    tof_target0_mm: Optional[Sequence[int]] = None,
    tof_target1_mm: Optional[Sequence[int]] = None,
    tof_target1_status: Optional[Sequence[int]] = None,
    stm32_front_status: Optional[int] = None,
    stm32_rear_status: Optional[int] = None,
    status_bits: int = 0,
    chassis_age_s: Optional[float] = None,
    tof_age_s: Optional[Sequence[Optional[float]]] = None,
    pi_temp_c: Optional[float] = None,
    pi_throttled: Optional[int] = None,
    race: Optional[Dict[str, Any]] = None,
    opponents: Optional[Sequence[Dict[str, Any]]] = None,
    gap: Optional[Sequence[float]] = None,
    track_flow_locked: bool = False,
    track_flow_conf: float = 0.0,
) -> bytes:
    """Packs a single fixed-size binary frame (FLOG_VERSION) with zero JSON/numpy allocations."""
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

    # Raw per-target readings behind the resolved distance (0 mm = no such target, 255 = no status)
    m0 = ([_clamp_int(tof_target0_mm[i], 0, 65535) for i in range(16)]
          if tof_target0_mm is not None and len(tof_target0_mm) >= 16 else (0,) * 16)
    m1 = ([_clamp_int(tof_target1_mm[i], 0, 65535) for i in range(16)]
          if tof_target1_mm is not None and len(tof_target1_mm) >= 16 else (0,) * 16)
    st1 = ([int(tof_target1_status[i]) & 0xFF for i in range(16)]
           if tof_target1_status is not None and len(tof_target1_status) >= 16 else (255,) * 16)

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
        *m0, *m1, *st1,
        STM32_STATUS_NA if stm32_front_status is None else int(stm32_front_status) & 0xFF,
        STM32_STATUS_NA if stm32_rear_status is None else int(stm32_rear_status) & 0xFF,
        int(status_bits) & 0xFFFF,
        _age_ms(chassis_age_s),
        *(_age_ms(tof_age_s[i] if tof_age_s is not None and i < len(tof_age_s) else None) for i in range(4)),
        PI_TEMP_NA if pi_temp_c is None else _clamp_int(pi_temp_c * 10.0, -32767, 32767),
        PI_THROTTLED_NA if pi_throttled is None else int(pi_throttled) & 0x7FFFFFFF,
    ) + _pack_race(race, opponents, gap, track_flow_locked, track_flow_conf)
    return body + struct.pack("<H", crc16_ccitt(body))


def pack_flog_event(*, step_counter: int, ts_offset_s: float, text: str) -> bytes:
    """Packs one text event into a frame-sized record (longer text is cut off)."""
    data = b" ".join(str(text).encode("ascii", "ignore").split())[:EVENT_TEXT_MAX]
    body = EVENT_HEAD_STRUCT.pack(
        EVENT_SYNC,
        _clamp_int(ts_offset_s * 10000.0, 0, 0xFFFFFFFF),
        int(step_counter) & 0xFFFFFFFF,
        len(data),
    ) + data.ljust(EVENT_TEXT_MAX, b"\x00")
    return body + struct.pack("<H", crc16_ccitt(body))


def unpack_flog_event(raw: bytes, session_start_timestamp: float = 0.0) -> Optional[Dict[str, Any]]:
    """Unpacks and CRC-verifies one event record (as long as a frame of its file's version)."""
    if len(raw) < FRAME_SIZE_V3 or raw[:2] != EVENT_SYNC:
        return None
    if crc16_ccitt(raw[:-2]) != struct.unpack_from("<H", raw, len(raw) - 2)[0]:
        return None
    _, ticks, step_counter, length = EVENT_HEAD_STRUCT.unpack_from(raw)
    head = EVENT_HEAD_STRUCT.size
    return {
        "step_counter": int(step_counter),
        "ts_offset_s": ticks / 10000.0,
        "timestamp": float(session_start_timestamp) + ticks / 10000.0,
        "text": raw[head:head + min(length, len(raw) - head - 2)].decode("ascii", "replace"),
    }


def _normalize_mcu400_sample(sample: Any) -> Tuple[int, ...]:
    """Converts a 14-int sequence or SI dict into packed Mcu400HzSample ints."""
    if isinstance(sample, dict):
        slip_id = sample.get("slip_state_id")
        if slip_id is None:
            slip_id = encode_slip_state_id(sample.get("slip_state"))
        return (
            int(sample.get("mcu_ts_us", sample.get("timestamp_us", 0))) & 0xFFFFFFFF,
            _clamp_int(float(sample.get("driver_steer_deg", 0.0)) * 10.0, -32768, 32767),
            _clamp_int(float(sample.get("steer_actual_deg", sample.get("steer_deg", 0.0))) * 10.0, -32768, 32767),
            _clamp_int(float(sample.get("delta_gyro_deg", 0.0)) * 10.0, -32768, 32767),
            _clamp_int(float(sample.get("gyro_z", 0.0)) * 1000.0, -32768, 32767),
            _clamp_int(float(sample.get("omega_ref", 0.0)) * 1000.0, -32768, 32767),
            _clamp_int(float(sample.get("v_cmd", 0.0)) * 1000.0, -32768, 32767),
            _clamp_int(float(sample.get("v_est", 0.0)) * 1000.0, -32768, 32767),
            _clamp_int(float(sample.get("fl_rpm", 0.0)), -32768, 32767),
            _clamp_int(float(sample.get("fr_rpm", 0.0)), -32768, 32767),
            _clamp_int(float(sample.get("rl_rpm", 0.0)), -32768, 32767),
            _clamp_int(float(sample.get("rr_rpm", 0.0)), -32768, 32767),
            int(slip_id) & 0xFF,
            int(sample.get("flags", 0)) & 0xFF,
        )
    return (
        int(sample[0]) & 0xFFFFFFFF,
        _clamp_int(sample[1], -32768, 32767),
        _clamp_int(sample[2], -32768, 32767),
        _clamp_int(sample[3], -32768, 32767),
        _clamp_int(sample[4], -32768, 32767),
        _clamp_int(sample[5], -32768, 32767),
        _clamp_int(sample[6], -32768, 32767),
        _clamp_int(sample[7], -32768, 32767),
        _clamp_int(sample[8], -32768, 32767),
        _clamp_int(sample[9], -32768, 32767),
        _clamp_int(sample[10], -32768, 32767),
        _clamp_int(sample[11], -32768, 32767),
        int(sample[12]) & 0xFF,
        int(sample[13]) & 0xFF,
    )


def pack_flog_mcu400_records(
    *, step_counter: int, ts_offset_s: float, samples: Sequence[Any]
) -> List[bytes]:
    """Packs any number of 400 Hz MCU samples into fixed FRAME_SIZE .flog records (up to 12/record)."""
    if not samples:
        return []
    ticks = _clamp_int(ts_offset_s * 10000.0, 0, 0xFFFFFFFF)
    step_u32 = int(step_counter) & 0xFFFFFFFF
    body_len = FRAME_SIZE - 2
    records: List[bytes] = []
    for i in range(0, len(samples), MCU400_MAX_PER_RECORD):
        chunk = samples[i : i + MCU400_MAX_PER_RECORD]
        buf = bytearray(MCU400_HEAD_STRUCT.pack(MCU400_SYNC, ticks, step_u32, len(chunk)))
        for s in chunk:
            buf.extend(MCU400_SAMPLE_STRUCT.pack(*_normalize_mcu400_sample(s)))
        if len(buf) < body_len:
            buf.extend(b"\x00" * (body_len - len(buf)))
        body = bytes(buf)
        records.append(body + struct.pack("<H", crc16_ccitt(body)))
    return records


def unpack_flog_mcu400_record(
    raw: bytes, session_start_timestamp: float = 0.0
) -> Optional[List[Dict[str, Any]]]:
    """Unpacks and CRC-verifies one 400 Hz MCU batch record (FRAME_SIZE bytes)."""
    if len(raw) != FRAME_SIZE or raw[:2] != MCU400_SYNC:
        return None
    if crc16_ccitt(raw[:-2]) != struct.unpack_from("<H", raw, len(raw) - 2)[0]:
        return None
    _, ticks, step_counter, count = MCU400_HEAD_STRUCT.unpack_from(raw)
    if not (1 <= count <= MCU400_MAX_PER_RECORD):
        return None
    ts_offset_s = ticks / 10000.0
    ts_abs = float(session_start_timestamp) + ts_offset_s
    out: List[Dict[str, Any]] = []
    offset = MCU400_HEAD_STRUCT.size
    for _ in range(count):
        (
            ts_us, drv_x10, act_x10, dg_x10, gz_mrad, oref_mrad,
            vc_mm, ve_mm, fl, fr, rl, rr, slip_id, flags,
        ) = MCU400_SAMPLE_STRUCT.unpack_from(raw, offset)
        offset += MCU400_SAMPLE_SIZE
        out.append({
            "step_counter": int(step_counter),
            "ts_offset_s": ts_offset_s,
            "timestamp": ts_abs,
            "mcu_ts_us": int(ts_us),
            "driver_steer_deg": round(drv_x10 / 10.0, 1),
            "steer_actual_deg": round(act_x10 / 10.0, 1),
            "delta_gyro_deg": round(dg_x10 / 10.0, 1),
            "gyro_z": round(gz_mrad / 1000.0, 3),
            "omega_ref": round(oref_mrad / 1000.0, 3),
            "v_cmd": round(vc_mm / 1000.0, 3),
            "v_est": round(ve_mm / 1000.0, 3),
            "fl_rpm": int(fl),
            "fr_rpm": int(fr),
            "rl_rpm": int(rl),
            "rr_rpm": int(rr),
            "slip_state_id": int(slip_id),
            "slip_state": decode_slip_state_id(slip_id),
            "flags": int(flags),
        })
    return out


def unpack_flog_frame(
    raw: bytes, session_start_timestamp: float = 0.0, version: int = FLOG_VERSION
) -> Optional[Dict[str, Any]]:
    """Unpacks and CRC-verifies a single .flog frame of any supported version into a normalized dict."""
    frame_struct = FRAME_STRUCT_BY_VERSION.get(version)
    if frame_struct is None or len(raw) != frame_struct.size or raw[:2] != FRAME_SYNC:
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

    # None (not zeros) for recordings made before v3: the values were never stored
    targets: Dict[str, Optional[List[int]]] = {
        "tof_target0_mm": None, "tof_target1_mm": None, "tof_target1_status": None,
    }
    status: Dict[str, Any] = {
        "stm32_front_status": None, "stm32_rear_status": None, "tof_sensor_online": None,
        "tof_front_stale": None, "estop_latched": None, "drive_stopped": None,
        "chassis_age_ms": None, "tof_age_ms": None, "pi_temp_c": None, "pi_throttled": None,
    }
    if version >= 3:
        targets["tof_target0_mm"] = list(unpacked[76:92])
        targets["tof_target1_mm"] = list(unpacked[92:108])
        targets["tof_target1_status"] = list(unpacked[108:124])
        front, rear, bits = unpacked[124:127]
        status["stm32_front_status"] = None if front == STM32_STATUS_NA else front
        status["stm32_rear_status"] = None if rear == STM32_STATUS_NA else rear
        status["tof_sensor_online"] = {str(i + 1): bool(bits & (1 << i)) for i in range(4)}
        status["tof_front_stale"] = bool(bits & FlogStatus.TOF_FRONT_STALE)
        status["estop_latched"] = bool(bits & FlogStatus.ESTOP_LATCHED)
        status["drive_stopped"] = bool(bits & FlogStatus.DRIVE_STOPPED)
        ages = [None if a == AGE_NA else a for a in unpacked[127:132]]
        status["chassis_age_ms"], status["tof_age_ms"] = ages[0], ages[1:]
        temp, throttled = unpacked[132:134]
        status["pi_temp_c"] = None if temp == PI_TEMP_NA else temp / 10.0
        status["pi_throttled"] = None if throttled == PI_THROTTLED_NA else throttled
    race: Dict[str, Any] = {
        "race": None, "opponents": None, "gap": None, "track_flow_locked": None, "track_flow_conf": None,
    }
    if version >= 4:
        race = _unpack_race(unpacked[134:-1])

    flags_dict = {
        # Older files set this bit throughout every autonomous run, so it says nothing there
        "override_active": version >= 3 and bool(flags & FlogFlag.OVERRIDE_ACTIVE),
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
        **targets,
        **status,
        **race,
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
        queue_maxsize: int = 1200,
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
        # Frame offsets are measured on this clock: the Pi has no RTC, so NTP can step the wall clock mid-run
        self.session_start_monotonic = time.monotonic()
        self.flog_path = os.path.join(self.output_dir, f"{self.session_id}.flog")

        self.meta = _collect_flog_metadata(self.session_id, self.created_at, target_hz=self.target_hz)
        self.header_bytes = build_flog_header(self.session_start_timestamp, self.meta)

        self.queue: queue.Queue = queue.Queue(maxsize=max(32, int(queue_maxsize)))
        self.running = False
        self.worker_thread: Optional[threading.Thread] = None
        self._fp: Optional[Any] = None
        self._pending: Optional[Tuple[str, bytes]] = None  # (path, header) of a file not created yet
        self.pi_temp_c: Optional[float] = None             # sampled by the writer thread
        self.pi_throttled: Optional[int] = None

        self.total_frames_recorded = 0
        self.total_bytes_written = 0
        self.dropped_frames = 0

        self._cleanup_old_session_files()

    def start(self) -> None:
        if self.running:
            return
        self._pending = (self.flog_path, self.header_bytes)
        self.total_bytes_written = 0
        self.running = True
        self.worker_thread = threading.Thread(target=self._writer_loop, name="FlogWriter", daemon=True)
        self.worker_thread.start()
        print(f"[FlogLogger] Ready; 60 Hz binary flight log: {self.flog_path}")

    def stop(self) -> None:
        if not self.running and self._fp is None:
            return
        self.running = False
        if self.worker_thread is not None:
            self.worker_thread.join(timeout=3.0)
            self.worker_thread = None
        try:
            buf = bytearray()
            buf_frames = 0
            while True:
                try:
                    chunk = self.queue.get_nowait()
                except queue.Empty:
                    break
                if isinstance(chunk, tuple) and chunk[0] == "__ROTATE__":
                    self._write(buf, buf_frames)
                    buf, buf_frames = bytearray(), 0
                    self._switch_file(chunk[2], chunk[3])
                    continue
                buf.extend(chunk)
                if chunk[:2] == FRAME_SYNC:
                    buf_frames += 1
            self._write(buf, buf_frames)
        except Exception as e:
            print(f"[FlogLogger] Flush error on stop: {e}")
        self._close_file()
        self._pending = None
        print(f"[FlogLogger] Stopped. Frames: {self.total_frames_recorded}, Dropped: {self.dropped_frames}")

    def _write(self, buf: bytearray, frame_count: int) -> None:
        """Appends to the current file, creating it on its first data."""
        if not buf:
            return
        if self._fp is None:
            if self._pending is None:
                return
            path, header = self._pending
            self._fp = open(path, "wb")
            self._fp.write(header)
            self._fp.flush()
            os.fsync(self._fp.fileno())
            self._pending = None
            self.total_bytes_written += len(header)
        self._fp.write(buf)
        self._fp.flush()
        self.total_frames_recorded += frame_count
        self.total_bytes_written += len(buf)

    def _close_file(self) -> None:
        if self._fp is None:
            return
        try:
            self._fp.flush()
            os.fsync(self._fp.fileno())
        except Exception as e:
            print(f"[FlogLogger] Flush error on close: {e}")
        finally:
            try:
                self._fp.close()
            except Exception:
                pass
            self._fp = None

    def _switch_file(self, path: str, header: bytes) -> None:
        self._close_file()
        self._pending = (path, header)

    def rotate_session(self, extra_meta: Optional[Dict[str, Any]] = None) -> str:
        """
        Non-blocking session rotation for Core 1:
        Creates a new .flog session ID + header and enqueues an atomic file switch
        handled by the Core 2/3 writer thread (flush + fsync + close old, open new).
        extra_meta is added to this file's header only.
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
        new_meta = {k: v for k, v in self.meta.items() if k not in ("brain_state", "track_map")}
        new_meta["session_id"] = new_session_id
        new_meta["created_at"] = new_created_at
        new_meta.update(extra_meta or {})
        new_header = build_flog_header(new_start_ts, new_meta)

        self.session_id = new_session_id
        self.created_at = new_created_at
        self.session_start_timestamp = new_start_ts
        self.session_start_monotonic = time.monotonic()
        self.flog_path = new_flog_path
        self.meta = new_meta
        self.header_bytes = new_header
        self.total_frames_recorded = 0
        self.dropped_frames = 0
        self.total_bytes_written = 0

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

    def record_mcu_400hz(
        self, step_counter: int, samples: Sequence[Any], ts_offset_s: Optional[float] = None
    ) -> int:
        """Non-blocking ingestion of batched 400 Hz MCU samples into fixed-size .flog records."""
        if not self.running or not samples:
            return 0
        t_off = (time.monotonic() - self.session_start_monotonic) if ts_offset_s is None else float(ts_offset_s)
        enqueued = 0
        for rec in pack_flog_mcu400_records(step_counter=step_counter, ts_offset_s=t_off, samples=samples):
            if self.record_frame_bytes(rec):
                enqueued += 1
        return enqueued

    def _writer_loop(self) -> None:
        try:
            from core_manager import set_core_affinity
            set_core_affinity({2, 3}, "FlogWriter")
        except Exception:
            pass

        try:
            from core_manager import read_cpu_temp_c, read_throttled_bits
        except Exception:
            read_cpu_temp_c = read_throttled_bits = None

        buf = bytearray()
        buf_records = 0
        buf_frames = 0
        last_flush = time.monotonic()
        last_fsync = last_flush
        last_health = 0.0
        dirty_since_fsync = False
        disk_check_counter = 0

        def _flush() -> None:
            nonlocal buf_records, buf_frames, last_flush, dirty_since_fsync, disk_check_counter
            try:
                self._write(buf, buf_frames)
                dirty_since_fsync = True
                disk_check_counter += buf_records
            except Exception as e:
                print(f"[FlogLogger] Write error: {e}")
            buf.clear()
            buf_records = 0
            buf_frames = 0
            last_flush = time.monotonic()

        while self.running or not self.queue.empty():
            if read_cpu_temp_c is not None and time.monotonic() - last_health >= PI_HEALTH_PERIOD_S:
                last_health = time.monotonic()
                self.pi_temp_c, self.pi_throttled = read_cpu_temp_c(), read_throttled_bits()

            try:
                item = self.queue.get(timeout=0.05)
                while True:
                    if isinstance(item, tuple) and item[0] == "__ROTATE__":
                        _flush()  # what is buffered belongs to the previous file
                        self._switch_file(item[2], item[3])
                        dirty_since_fsync = False
                        break
                    buf.extend(item)
                    buf_records += 1
                    if item[:2] == FRAME_SYNC:
                        buf_frames += 1
                    if buf_records >= self.batch_frames:
                        break
                    item = self.queue.get_nowait()
            except queue.Empty:
                pass

            now = time.monotonic()
            if (buf_records >= self.batch_frames) or (buf_records > 0 and (now - last_flush) >= self.flush_interval_s):
                _flush()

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

        if buf_records > 0:
            _flush()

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
        self.events: List[Dict[str, Any]] = []
        self.mcu_400hz: List[Dict[str, Any]] = []

        with open(self.flog_path, "rb") as fp:
            raw_prefix = fp.read(HEADER_PREFIX_SIZE)
            self.header, self.data_offset = parse_flog_header(raw_prefix, fp.read)

        self.session_start_timestamp = self.header["session_start_timestamp"]
        self.meta = self.header["meta"]
        self.version = int(self.header["format_version"])
        self.frame_size = int(self.header["frame_size"])

    def iter_frames(self) -> Iterator[Dict[str, Any]]:
        """Yields decoded frames, stopping cleanly on mid-frame EOF truncation.

        Event records are collected in self.events as they are passed, so when a frame is
        yielded the list holds everything written before it."""
        self.events = []
        self.mcu_400hz = []
        self.truncated_tail_bytes = 0
        self.corrupt_skips = 0
        self.valid_frames = 0

        if self.version >= 4:
            syncs = (FRAME_SYNC, EVENT_SYNC, MCU400_SYNC)
        elif self.version >= 3:
            syncs = (FRAME_SYNC, EVENT_SYNC)
        else:
            syncs = (FRAME_SYNC,)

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

                if bytes(buf[:2]) not in syncs:
                    idx = min((i for i in (buf.find(s, 1) for s in syncs) if i != -1), default=-1)
                    if idx == -1:
                        self.corrupt_skips += max(0, len(buf) - 1)
                        buf = buf[-1:]
                        continue
                    self.corrupt_skips += idx
                    del buf[:idx]
                    continue

                raw_frame = bytes(buf[:self.frame_size])
                if raw_frame[:2] == EVENT_SYNC:
                    event = unpack_flog_event(raw_frame, self.session_start_timestamp)
                    if event is None:
                        self.corrupt_skips += 2
                        del buf[:2]
                        continue
                    del buf[:self.frame_size]
                    self.events.append(event)
                    continue
                if raw_frame[:2] == MCU400_SYNC:
                    batch = unpack_flog_mcu400_record(raw_frame, self.session_start_timestamp)
                    if batch is None:
                        self.corrupt_skips += 2
                        del buf[:2]
                        continue
                    del buf[:self.frame_size]
                    self.mcu_400hz.extend(batch)
                    continue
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
        "events": reader.events,
        "mcu_400hz": reader.mcu_400hz,
        "mcu_400hz_count": len(reader.mcu_400hz),
    }
    return reader.header, frames, stats


_FLOG_FRAME_COUNT_CACHE: Dict[Tuple[str, int, int], int] = {}


def get_flog_frame_count(flog_path: str) -> int:
    """Counts 60 Hz FRAME_SYNC frames in a .flog file (cached by path, size, mtime)."""
    try:
        st = os.stat(flog_path)
        file_size = st.st_size
        if file_size < HEADER_PREFIX_SIZE:
            return 0
        cache_key = (os.path.abspath(flog_path), int(file_size), int(st.st_mtime_ns))
        cached = _FLOG_FRAME_COUNT_CACHE.get(cache_key)
        if cached is not None:
            return cached

        with open(flog_path, "rb") as fp:
            raw_prefix = fp.read(HEADER_PREFIX_SIZE)
            if len(raw_prefix) < HEADER_PREFIX_SIZE:
                return 0
            magic, version, frame_size, _, meta_len, _ = HEADER_PREFIX_STRUCT.unpack(raw_prefix)
            if magic != FLOG_MAGIC or version not in FLOG_SUPPORTED_VERSIONS or frame_size <= 0:
                return 0
            data_offset = HEADER_PREFIX_SIZE + meta_len
            payload_bytes = max(0, file_size - data_offset)
            if version < 3:
                count = payload_bytes // frame_size
            else:
                fp.seek(data_offset)
                chunk_bytes = frame_size * 2048
                count = 0
                while True:
                    chunk = fp.read(chunk_bytes)
                    if not chunk:
                        break
                    limit = len(chunk) - frame_size + 1
                    for off in range(0, limit, frame_size):
                        if chunk[off : off + 2] == FRAME_SYNC:
                            count += 1
                    if len(chunk) < chunk_bytes:
                        break

        if len(_FLOG_FRAME_COUNT_CACHE) >= 256:
            _FLOG_FRAME_COUNT_CACHE.clear()
        _FLOG_FRAME_COUNT_CACHE[cache_key] = count
        return count
    except Exception:
        return 0
