#!/usr/bin/env python3
"""
Automated verification & Core 1 overhead benchmark for the .flog binary logger
and laptop offline SQLite reconstructor pipeline:
  1. Binary encode/decode & CRC16-CCITT integrity
  2. Power-loss mid-frame truncation recovery & mid-stream corruption resync
  3. Full .flog -> .db reconstruction through AutonomousBrain + divergence detection
  4. tools/flight_analyzer.py end-to-end parsing of reconstructed .db
  5. mcu_uart_bridge.py ToFLatencyCompensator skip on non-debug packets
  6. debug_server.py HUD presence signaling & .flog session listing
  7. Core 1 per-frame logging overhead benchmark (< 0.25 ms mean)
"""

import os
import sys
import time
import math
import json
import shutil
import socket
import tempfile
import statistics
from pathlib import Path
from typing import Any, Dict, List

ROOT_DIR = Path(__file__).resolve().parent.parent
PI4_DIR = ROOT_DIR / "2_pi4"
TOOLS_DIR = ROOT_DIR / "tools"
BRAIN_DIR = ROOT_DIR / "brain"
SCRATCH_DIR = ROOT_DIR / "scratch" / "test_flog_pipeline"

for p in (str(ROOT_DIR), str(PI4_DIR), str(TOOLS_DIR), str(BRAIN_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)

from flog_logger import (
    FRAME_SIZE,
    FRAME_SIZE_V2,
    FRAME_SIZE_V3,
    FRAME_SYNC,
    FlogFlag,
    FlogStatus,
    pack_flog_event,
    BinaryFlightLogger,
    FlogReader,
    pack_flog_frame,
    unpack_flog_frame,
    read_flog_file,
    get_flog_frame_count,
    encode_mode_id,
    encode_recovery_state_id,
    encode_slip_state_id,
)
from debug_recorder import TelemetryLogReader, add_label
from debug_server import build_live_binary_packet, STATE as DBG_STATE, DebugHTTPRequestHandler
from mcu_uart_bridge import MCU_UART_Bridge
from mcu_telemetry_protocol import MSG_ID_TOF_TELEM
from brain.autonomous_brain import AutonomousBrain
from reconstruct_flight import reconstruct_flog_to_db
from flight_analyzer import FlightSession


def test_binary_encode_decode_crc():
    print("\n[Test 1] Binary encode/decode & CRC16 integrity...")
    assert FRAME_SIZE_V3 == 269 and FRAME_SIZE == 349, (FRAME_SIZE_V3, FRAME_SIZE)  # v3 files must stay readable
    tofs = [0.45 + 0.05 * i for i in range(16)]
    t0_st = [5] * 16
    flags = (
        FlogFlag.IMU_ONLINE
        | FlogFlag.STM32_FRONT
        | FlogFlag.STM32_REAR
        | FlogFlag.MCU_MAIN_CONNECTED
        | FlogFlag.MCU_TOF_CONNECTED
        | FlogFlag.PLANNER_RUNNING
        | FlogFlag.BRAIN_STEPPED
        | FlogFlag.IS_ON_RAMP
    )
    raw = pack_flog_frame(
        step_counter=1234,
        ts_offset_s=12.3456,
        sim_time=20.55,
        dt=1.0 / 60.0,
        tof_ranges_m=tofs,
        tof_target0_status=t0_st,
        v_est=2.34,
        steer_actual_deg=-11.5,
        yaw_deg=87.3,
        pitch_deg=9.2,
        roll_deg=-1.4,
        gyro_z=0.456,
        accel_fwd=1.25,
        accel_lat=-0.85,
        rpms_cmd=[1200, 1250, 1180, 1230],
        rpms_act=[1190, 1245, 1175, 1228],
        servo_pulse_us=1420,
        slip_state_id=encode_slip_state_id("OVERSTEER"),
        slip_ratio=0.412,
        flags=flags,
        v_cmd=2.40,
        v_tgt=2.85,
        steer_cmd_deg=-12.0,
        mode_id=encode_mode_id("RAMP_SL_MPC"),
        recovery_state_id=encode_recovery_state_id("DRIVE"),
        winner_id=1,
        shield_chosen_id=2,
        osqp_iters=14,
        osqp_iters_alt=6,
        step_ms=4.32,
        plan_ms=1.85,
        map_ms=0.22,
        scout_ms=0.19,
        pose_x=1.25,
        pose_y=3.50,
        pose_yaw=0.75,
        slip_diff_err=0.874,
        slip_axle_disc=0.336,
        slip_accel_mismatch=47.25,
        tof_target0_mm=[500 + i for i in range(16)],
        tof_target1_mm=[1800 + i for i in range(16)],
        tof_target1_status=[9] * 16,
    )
    assert len(raw) == FRAME_SIZE
    assert raw[:2] == FRAME_SYNC

    dec = unpack_flog_frame(raw, session_start_timestamp=1700000000.0)
    assert dec is not None
    assert dec["step_counter"] == 1234
    assert math.isclose(dec["timestamp"], 1700000012.3456, abs_tol=2e-4)
    assert math.isclose(dec["v_cmd"], 2.40, abs_tol=1e-4)
    assert math.isclose(dec["steer_cmd_deg"], -12.0, abs_tol=1e-4)
    assert dec["mode"] == "RAMP_SL_MPC"
    assert dec["recovery_state"] == "DRIVE"
    assert dec["slip_state"] == "OVERSTEER"
    assert math.isclose(dec["slip_ratio"], 0.412, abs_tol=1e-3)
    assert dec["shield_chosen_id"] == 2
    assert dec["shield_chosen"] == "k1_left"
    assert dec["osqp_iters"] == 14 and dec["osqp_iters_alt"] == 6
    assert math.isclose(dec["step_ms"], 4.32, abs_tol=0.01)
    assert dec["flags_dict"]["is_on_ramp"] is True
    assert dec["flags_dict"]["brain_stepped"] is True
    assert math.isclose(dec["slip_diff_err"], 0.874, abs_tol=1e-3)
    assert math.isclose(dec["slip_axle_disc"], 0.336, abs_tol=1e-3)
    assert math.isclose(dec["slip_accel_mismatch"], 47.25, abs_tol=1e-2)
    assert dec["tof_target0_mm"] == [500 + i for i in range(16)]
    assert dec["tof_target1_mm"] == [1800 + i for i in range(16)]
    assert dec["tof_target1_status"] == [9] * 16
    assert encode_recovery_state_id("OFFLINE") != encode_recovery_state_id("no such state")

    # Targets not supplied (ToF feed down) read as "no target"
    bare = unpack_flog_frame(pack_flog_frame(step_counter=1, ts_offset_s=0.0, sim_time=0.0, dt=1 / 60.0,
                                             tof_ranges_m=[0.0] * 16), 0.0)
    assert bare["tof_target0_mm"] == [0] * 16 and bare["tof_target1_status"] == [255] * 16

    # Single-bit flip must fail CRC16
    bad = bytearray(raw)
    bad[40] ^= 0x01
    assert unpack_flog_frame(bytes(bad), 1700000000.0) is None
    print("  -> PASSED")


def test_slip_terms_na_and_legacy_v1_flog(tmp_dir: Path):
    print("\n[Test 1b] Slip terms n/a sentinel, v1 (161 B) .flog backward compatibility, diag packet stream...")
    import struct
    from flog_logger import (
        FLOG_MAGIC, FRAME_SIZE_V1, HEADER_PREFIX_NO_CRC_STRUCT, crc16_ccitt, build_flog_header,
    )

    # Terms not reported (older ESP32 firmware) decode to None, not 0
    raw = pack_flog_frame(step_counter=1, ts_offset_s=0.0, sim_time=0.0, dt=1 / 60.0, tof_ranges_m=[1.0] * 16)
    dec = unpack_flog_frame(raw, 0.0)
    assert dec["slip_diff_err"] is None and dec["slip_axle_disc"] is None and dec["slip_accel_mismatch"] is None

    # Saturation: accel_mismatch beyond +-327 m/s^2 clamps instead of wrapping
    raw = pack_flog_frame(step_counter=2, ts_offset_s=0.0, sim_time=0.0, dt=1 / 60.0, tof_ranges_m=[1.0] * 16,
                          slip_accel_mismatch=900.0)
    assert unpack_flog_frame(raw, 0.0)["slip_accel_mismatch"] == 327.67

    # Build a genuine v1 file: v2 body minus the 3 slip fields, fresh CRC, v1 header
    def v1_frame(step: int) -> bytes:
        v2 = pack_flog_frame(step_counter=step, ts_offset_s=step / 60.0, sim_time=step / 60.0, dt=1 / 60.0,
                             tof_ranges_m=[1.1] * 16, v_est=1.5, v_cmd=1.5, mode_id=encode_mode_id("SL_MPC"))
        body = v2[:FRAME_SIZE_V1 - 2]
        return body + struct.pack("<H", crc16_ccitt(body))

    meta = {"session_id": "legacy_v1"}
    meta_bytes = json.dumps(meta, separators=(",", ":")).encode("utf-8")
    prefix = HEADER_PREFIX_NO_CRC_STRUCT.pack(FLOG_MAGIC, 1, FRAME_SIZE_V1, 1700000000.0, len(meta_bytes))
    header = prefix + struct.pack("<H", crc16_ccitt(prefix + meta_bytes)) + meta_bytes
    v1_path = tmp_dir / "legacy_v1.flog"
    v1_path.write_bytes(header + b"".join(v1_frame(i) for i in range(1, 11)))
    hdr, frames, stats = read_flog_file(str(v1_path))
    assert hdr["format_version"] == 1 and hdr["frame_size"] == FRAME_SIZE_V1 == 161
    assert len(frames) == 10 and stats["corrupt_skips"] == 0
    assert frames[-1]["step_counter"] == 10 and frames[0]["slip_diff_err"] is None
    assert get_flog_frame_count(str(v1_path)) == 10

    # v2 (slip terms, no per-target readings) stays readable too
    body = pack_flog_frame(step_counter=3, ts_offset_s=0.0, sim_time=0.0, dt=1 / 60.0, tof_ranges_m=[1.1] * 16,
                           slip_axle_disc=0.25)[:FRAME_SIZE_V2 - 2]
    old = unpack_flog_frame(body + struct.pack("<H", crc16_ccitt(body)), 0.0, version=2)
    assert old["slip_axle_disc"] == 0.25 and old["tof_target0_mm"] is None and old["tof_target1_status"] is None
    assert old["stm32_front_status"] is None and old["estop_latched"] is None

    # Older files set the override bit during every autonomous run: never report it from them
    body = pack_flog_frame(step_counter=4, ts_offset_s=0.0, sim_time=0.0, dt=1 / 60.0, tof_ranges_m=[1.1] * 16,
                           flags=FlogFlag.OVERRIDE_ACTIVE)
    v2_body = body[:FRAME_SIZE_V2 - 2]
    assert unpack_flog_frame(v2_body + struct.pack("<H", crc16_ccitt(v2_body)), 0.0, 2)["flags_dict"]["override_active"] is False
    assert unpack_flog_frame(body, 0.0)["flags_dict"]["override_active"] is True

    # Slip diag packet parses out of a mixed chassis+diag byte stream, and a corrupt one is skipped
    from mcu_telemetry_protocol import (
        CHASSIS_FORMAT, MCU_SYNC, MSG_ID_CHASSIS_TELEM, MSG_ID_SLIP_DIAG, SLIP_DIAG_SIZE, calc_checksum,
    )
    from mcu_uart_bridge import BinaryStreamParser

    def chassis(seq: int) -> bytes:
        vals = [MCU_SYNC, MSG_ID_CHASSIS_TELEM, struct.calcsize(CHASSIS_FORMAT) - 5, seq, 1000 * seq] + [0] * 8
        vals += [1510] + [0] * 10 + [0, 0, 0]
        body = struct.pack(CHASSIS_FORMAT[:-1], *vals)
        return body + bytes([calc_checksum(body)])

    def diag(seq: int, d: int, a: int, c: int) -> bytes:
        body = struct.pack("<2sBBIhhh", MCU_SYNC, MSG_ID_SLIP_DIAG, SLIP_DIAG_SIZE - 5, seq, d, a, c)
        return body + bytes([calc_checksum(body)])

    bad = bytearray(diag(9, 1, 2, 3)); bad[-1] ^= 0xFF
    parser = BinaryStreamParser(is_tof_port=False)
    parser.feed(chassis(7) + diag(7, 1234, 456, -31000) + bytes(bad) + chassis(8) + diag(8, 5, 6, 7))
    got = list(parser.extract_packets())
    kinds = [k for k, _ in got]
    assert kinds.count(MSG_ID_CHASSIS_TELEM) == 2 and kinds.count(MSG_ID_SLIP_DIAG) == 2, kinds
    d7 = next(p for k, p in got if k == MSG_ID_SLIP_DIAG and p["seq"] == 7)
    assert d7["slip_diff_err"] == 1.234 and d7["slip_axle_disc"] == 0.456 and d7["slip_accel_mismatch"] == -310.0
    print("  -> PASSED")


def test_slip_terms_end_to_end(tmp_dir: Path):
    print("\n[Test 1c] Slip terms: bridge merge -> .flog v2 -> reconstruction -> analyzer frame view...")
    from mcu_telemetry_protocol import decode_chassis_packet, decode_slip_diag_packet
    import mcu_telemetry_protocol as proto
    import struct

    # --- Bridge attaches terms to the planner JSON only when the diag frame is fresh enough
    bridge = MCU_UART_Bridge(main_port="none", tof_port="none")
    bridge.link_active["ESP32_Main"] = True
    bridge.last_rx_timestamp["ESP32_Main"] = time.monotonic()
    sent: List[Dict[str, Any]] = []

    class _Sock:
        def sendto(self, data, addr):
            if addr[1] == 9875:
                sent.append(json.loads(data.decode("utf-8")))

    bridge.udp_sock = _Sock()

    def chassis_pkt(seq: int) -> Dict[str, Any]:
        vals = [proto.MCU_SYNC, proto.MSG_ID_CHASSIS_TELEM, proto.CHASSIS_SIZE - 5, seq, 0] + [0] * 8
        vals += [1510] + [0] * 10 + [0, 0, 0]
        body = struct.pack(proto.CHASSIS_FORMAT[:-1], *vals)
        return decode_chassis_packet(body + bytes([proto.calc_checksum(body)]))

    def diag_pkt(seq: int) -> Dict[str, Any]:
        body = struct.pack("<2sBBIhhh", proto.MCU_SYNC, proto.MSG_ID_SLIP_DIAG, proto.SLIP_DIAG_SIZE - 5, seq, 900, 300, 5000)
        return decode_slip_diag_packet(body + bytes([proto.calc_checksum(body)]))

    keys = ("slip_diff_err", "slip_axle_disc", "slip_accel_mismatch")
    assert bridge._ingest_packet(proto.MSG_ID_CHASSIS_TELEM, chassis_pkt(100)) is True
    bridge._dispatch_telemetry(time.monotonic(), force_planner=True)
    assert not any(k in sent[-1] for k in keys), "old ESP32 firmware: terms must be absent, not zero"

    assert bridge._ingest_packet(proto.MSG_ID_SLIP_DIAG, diag_pkt(100)) is False  # never triggers dispatch
    bridge._dispatch_telemetry(time.monotonic(), force_planner=True)
    assert [sent[-1][k] for k in keys] == [0.9, 0.3, 50.0]

    bridge._ingest_packet(proto.MSG_ID_CHASSIS_TELEM, chassis_pkt(101))  # diag still one packet behind: allowed
    bridge._dispatch_telemetry(time.monotonic(), force_planner=True)
    assert sent[-1]["slip_diff_err"] == 0.9
    bridge._ingest_packet(proto.MSG_ID_CHASSIS_TELEM, chassis_pkt(105))  # diag stale by 5 packets: dropped
    bridge._dispatch_telemetry(time.monotonic(), force_planner=True)
    assert "slip_diff_err" not in sent[-1]

    # --- .flog v2 -> reconstruction -> analyzer frame view
    logger = BinaryFlightLogger(output_dir=str(tmp_dir / "slip_e2e"), session_name="slipterms", flush_interval_s=0.02)
    logger.start()
    for i in range(30):
        logger.record_frame_bytes(pack_flog_frame(
            step_counter=i + 1, ts_offset_s=i / 60.0, sim_time=i / 60.0, dt=1 / 60.0, tof_ranges_m=[1.5] * 16,
            v_est=1.5, v_cmd=1.5, mode_id=encode_mode_id("SL_MPC"),
            flags=FlogFlag.PLANNER_RUNNING | FlogFlag.BRAIN_STEPPED,
            slip_diff_err=0.5 + i * 0.01, slip_axle_disc=0.25, slip_accel_mismatch=12.0,
        ))
    logger.stop()
    db = tmp_dir / "slip_e2e.db"
    reconstruct_flog_to_db(logger.flog_path, str(db))
    sess = FlightSession(db)
    info = sess.inspect_frame(10, include_radar=False)
    assert info["imu"]["slip_axle_disc"] == 0.25 and info["imu"]["slip_accel_mismatch"] == 12.0
    assert abs(info["imu"]["slip_diff_err"] - 0.59) < 1e-3
    from flight_analyzer import format_frame_markdown
    assert "raw terms" in format_frame_markdown(info)
    out = sess.export_bundle(out_dir=str(tmp_dir / "slip_export"), formats=["csv"])
    assert "slip_diff_err" in Path(out["csv"]).read_text(encoding="utf-8").splitlines()[0]
    print("  -> PASSED")


def test_status_and_events(tmp_dir: Path):
    print("\n[Test 1d] MCU statuses and text events: packet -> bridge -> .flog -> .db -> analyzer...")
    import struct
    import mcu_telemetry_protocol as proto

    # Bit 0 (obeying commands) is not an override; bit 5 is
    def chassis(flags: int) -> Dict[str, Any]:
        vals = [proto.MCU_SYNC, proto.MSG_ID_CHASSIS_TELEM, proto.CHASSIS_SIZE - 5, 1, 0] + [0] * 8
        vals += [1510] + [0] * 10 + [0, 0, flags]
        body = struct.pack(proto.CHASSIS_FORMAT[:-1], *vals)
        return proto.decode_chassis_packet(body + bytes([proto.calc_checksum(body)]))["flags"]

    assert chassis(0x01)["override_active"] is False
    f = chassis(0x20 | 0x40 | 0x80)
    assert f["override_active"] and f["estop_latched"] and f["drive_stopped"]

    # The bridge numbers its log lines and passes the raw STM32 status on
    bridge = MCU_UART_Bridge(main_port="none", tof_port="none")
    sent: List[Dict[str, Any]] = []

    class _Sock:
        def sendto(self, data, addr):
            if addr[1] == 9875:
                sent.append(json.loads(data.decode("utf-8")))

    bridge.udp_sock = _Sock()
    bridge.link_active["ESP32_Main"] = True
    bridge.last_rx_timestamp["ESP32_Main"] = time.monotonic()
    bridge._ingest_packet("TEXT", '{"stm32_telem":1,"f_on":1,"f_st":27,"f_pr":0,"r_on":0,"r_st":0,"r_pr":0,"wmap":0}')
    bridge._ingest_packet("TEXT", "Motor fault on M1")
    bridge._bridge_event("ESP32_ToF link lost (test)")
    bridge._dispatch_telemetry(time.monotonic(), force_planner=True)
    assert sent[-1]["mcu_log_seq"] == 2 and sent[-1]["mcu_log"][-1].startswith("Bridge: ")
    assert sent[-1]["stm32_telem"]["front"]["status_raw"] == 27

    logger = BinaryFlightLogger(output_dir=str(tmp_dir / "status"), session_name="status", flush_interval_s=0.02)
    logger.start()
    for i in range(20):
        if i in (5, 12):  # the same message twice must stay two events
            logger.record_frame_bytes(pack_flog_event(step_counter=i, ts_offset_s=i / 60.0, text="Motor fault on M1"))
        logger.record_frame_bytes(pack_flog_frame(
            step_counter=i + 1, ts_offset_s=i / 60.0, sim_time=i / 60.0, dt=1 / 60.0, tof_ranges_m=[1.5] * 16,
            stm32_front_status=99 if i < 10 else 115, stm32_rear_status=None,
            status_bits=FlogStatus.TOF_SENSOR_1 | FlogStatus.TOF_SENSOR_2 | FlogStatus.ESTOP_LATCHED,
        ))
    logger.record_frame_bytes(pack_flog_event(step_counter=20, ts_offset_s=0.4, text="x" * 1000))
    logger.stop()

    _, frames, stats = read_flog_file(logger.flog_path)
    assert len(frames) == 20 and stats["corrupt_skips"] == 0
    assert [e["step_counter"] for e in stats["events"]] == [5, 12, 20]
    assert len(stats["events"][-1]["text"]) < 1000
    assert frames[0]["stm32_front_status"] == 99 and frames[0]["stm32_rear_status"] is None
    assert frames[0]["estop_latched"] and not frames[0]["drive_stopped"]
    assert frames[0]["tof_sensor_online"] == {"1": True, "2": True, "3": False, "4": False}

    db = tmp_dir / "status.db"
    reconstruct_flog_to_db(logger.flog_path, str(db))
    sess = FlightSession(db)
    assert [m["message"] for m in sess.mcu_logs].count("Motor fault on M1") == 2
    info = sess.inspect_frame(10, include_radar=False)
    assert "stm32_rear=offline" in info["mcu_status"] and "tof_offline=3,4" in info["mcu_status"]
    assert "stm32_front=ok" in info["mcu_status"] and "estop_latched" in info["mcu_status"]
    assert "stm32_front=m1_fault" in sess.inspect_frame(15, include_radar=False)["mcu_status"]
    print("  -> PASSED")


def test_code_snapshot_and_replay(tmp_dir: Path):
    print("\n[Test 1e] Upload snapshot: git ref, build info, mismatches, replay with recorded code...")
    import subprocess
    import flog_logger as fl
    from deploy_snapshot import REF_PREFIX, create_snapshot, extract_snapshot, write_build_info

    repo_tmp = tempfile.TemporaryDirectory()  # git objects are read-only: rmtree alone cannot remove them
    repo, pi = Path(repo_tmp.name), tmp_dir / "pi"
    for d in (repo / "brain", repo / "2_pi4", pi / "brain"):
        d.mkdir(parents=True)

    def git(*args: str) -> str:
        return subprocess.run(["git", "-c", "user.name=t", "-c", "user.email=t@t", *args], cwd=repo,
                              capture_output=True, text=True, check=True).stdout.strip()

    identity = {k: "t" for k in ("GIT_AUTHOR_NAME", "GIT_COMMITTER_NAME")}
    identity.update({k: "t@t" for k in ("GIT_AUTHOR_EMAIL", "GIT_COMMITTER_EMAIL")})
    saved_env = {k: os.environ.get(k) for k in identity}
    os.environ.update(identity)
    try:
        git("init", "-q")
        (repo / "brain" / "a.py").write_text("A = 1\n")
        (repo / "2_pi4" / "run.py").write_text("R = 1\n")
        git("add", "-A")
        git("commit", "-qm", "base")
        clean = create_snapshot(repo)
        assert not clean["dirty"] and git("rev-parse", "HEAD").startswith(clean["snapshot"])

        (repo / "brain" / "a.py").write_text("A = 2\n")
        (repo / "brain" / "new.py").write_text("N = 1\n")
        status_before = git("status", "--porcelain")
        uploaded = [("run.py", str(repo / "2_pi4" / "run.py")),
                    ("brain/a.py", str(repo / "brain" / "a.py")),
                    ("brain/new.py", str(repo / "brain" / "new.py"))]
        info = write_build_info(str(pi / "build_info.json"), uploaded, repo)
        assert info["dirty"] and git("status", "--porcelain") == status_before  # index and tree untouched
        assert create_snapshot(repo)["snapshot"] == info["snapshot"]  # same code, same snapshot
        assert info["snapshot"] in git("for-each-ref", "--format=%(refname)", REF_PREFIX)

        out = tmp_dir / "extracted"
        assert extract_snapshot(info["snapshot"], str(out), repo)
        assert (out / "brain" / "a.py").read_text().strip() == "A = 2" and (out / "brain" / "new.py").exists()
        assert not extract_snapshot("0" * 12, str(tmp_dir / "none"), repo)
    finally:
        for k, v in saved_env.items():
            os.environ.pop(k, None) if v is None else os.environ.__setitem__(k, v)

    for rel, local in uploaded:
        shutil.copyfile(local, pi / rel)
    build = fl._collect_build_info(str(pi))
    assert build["snapshot"] == info["snapshot"] and build["mismatched"] == []
    (pi / "brain" / "a.py").write_text("A = 3  # edited on the Pi\n")
    (pi / "run.py").unlink()
    assert fl._collect_build_info(str(pi))["mismatched"] == ["brain/a.py", "run.py"]
    assert "mismatched" not in fl._collect_build_info(str(tmp_dir / "no_upload"))
    repo_tmp.cleanup()

    def record(name: str, snapshot: str) -> str:
        real = fl._collect_build_info
        fl._collect_build_info = lambda base_dir=None: {"snapshot": snapshot, "mismatched": ["brain/a.py"]}
        try:
            logger = BinaryFlightLogger(output_dir=str(tmp_dir / name), session_name=name, flush_interval_s=0.02)
        finally:
            fl._collect_build_info = real
        logger.start()
        driving = FlogFlag.PLANNER_RUNNING | FlogFlag.MCU_MAIN_CONNECTED | FlogFlag.MCU_TOF_CONNECTED | FlogFlag.STM32_FRONT
        for i in range(30):
            stale = 10 <= i < 15  # front ToF late: braking, brain not stepped
            logger.record_frame_bytes(pack_flog_frame(
                step_counter=i + 1, ts_offset_s=i / 60.0, sim_time=i / 60.0, dt=1 / 60.0, tof_ranges_m=[1.5] * 16,
                flags=driving if stale else driving | FlogFlag.BRAIN_STEPPED,
            ))
        logger.stop()
        return logger.flog_path

    # HEAD stands in for an upload snapshot: replayed in a child process with that brain/
    recorded = reconstruct_flog_to_db(record("snap", "HEAD"), str(tmp_dir / "snap.db"))
    assert recorded["code"] == "snapshot HEAD" and recorded["total_frames"] == 30
    assert recorded["pi_files_mismatched"] == ["brain/a.py"]
    current = reconstruct_flog_to_db(record("cur", "HEAD"), str(tmp_dir / "cur.db"), current_code=True)
    assert current["code"] == "current code, not recorded snapshot HEAD"
    missing = reconstruct_flog_to_db(record("gone", "0" * 12), str(tmp_dir / "gone.db"))
    assert missing["code"].startswith("current code, not recorded") and missing["total_frames"] == 30
    print("  -> PASSED")


def test_new_file_per_start_and_health(tmp_dir: Path):
    print("\n[Test 1f] One file per Start, saved track map, data age, Pi health, status findings...")
    import flog_logger as fl
    from brain.track_flow_mapper import ImuTrackFlowMapper

    def drive(mappers, seconds: float, state: List[float]):
        """Rounded-rectangle laps: state is [distance, yaw, x, y, time]."""
        dt, v, r = 1 / 60.0, 2.0, 0.6
        sides = [3.0, math.pi * r / 2, 1.5, math.pi * r / 2] * 2
        queries = []
        for _ in range(int(seconds / dt)):
            state[0] += v * dt
            s_lap, seg = state[0] % sum(sides), 0
            while s_lap >= sides[seg]:
                s_lap -= sides[seg]
                seg += 1
            rate = v / r if seg % 2 else 0.0
            state[1] += rate * dt
            state[2] += v * dt * math.cos(state[1])
            state[3] += v * dt * math.sin(state[1])
            state[4] += dt
            yaw = math.atan2(math.sin(state[1]), math.cos(state[1]))
            queries.append([m.update(v_est=v, yaw_rad=yaw, gyro_z_rad_s=rate, x_odom=state[2], y_odom=state[3],
                                     dt=dt, sim_time_s=state[4]) for m in mappers])
        return queries

    # A learned map written to a header and restored must go on exactly like the original
    live, state = ImuTrackFlowMapper(), [0.0] * 5
    drive([live], 30.0, state)
    assert live.locked, "synthetic track did not lock"
    live.mark_manual_pause()
    replayed = ImuTrackFlowMapper()
    fl.restore_state(replayed, json.loads(json.dumps(fl.encode_state(live, skip_prefix="_rec_"))))
    assert replayed.locked and replayed.lap_bins == live.lap_bins
    for q_live, q_replay in drive([live, replayed], 8.0, state):
        assert vars(q_live) == vars(q_replay) if hasattr(q_live, "__dict__") else q_live == q_replay

    # No file until there is data; each rotation gets its own file and header
    logger = BinaryFlightLogger(output_dir=str(tmp_dir / "runs"), session_name="runs", flush_interval_s=0.02)
    logger.start()
    logger.rotate_session()
    time.sleep(0.1)
    assert not list((tmp_dir / "runs").glob("*.flog"))
    paths = []
    for run in range(2):
        logger.rotate_session({"brain_state": {"run": run}} if run else None)
        paths.append(logger.flog_path)
        for i in range(30):
            logger.record_frame_bytes(pack_flog_frame(
                step_counter=run * 100 + i + 1, ts_offset_s=i / 60.0, sim_time=i / 60.0, dt=1 / 60.0,
                tof_ranges_m=[1.5] * 16,
                flags=FlogFlag.PLANNER_RUNNING | FlogFlag.MCU_TOF_CONNECTED,
                chassis_age_s=0.004, tof_age_s=[0.012, None, 0.5, 100.0],
                pi_temp_c=81.25, pi_throttled=0x50005 if i < 10 else 0x50000,
                stm32_front_status=123 if run else 99, status_bits=FlogStatus.TOF_SENSOR_1,  # 123: fault + stall
            ))
    logger.stop()
    assert sorted(str(f) for f in (tmp_dir / "runs").glob("*.flog")) == sorted(paths)
    meta0, frames0, _ = read_flog_file(paths[0])
    meta1, frames1, _ = read_flog_file(paths[1])
    assert len(frames0) == 30 and len(frames1) == 30
    assert "brain_state" not in meta0["meta"] and meta1["meta"]["brain_state"] == {"run": 1}
    f = frames1[0]
    assert f["chassis_age_ms"] == 4 and f["tof_age_ms"] == [12, None, 500, 65534]
    assert f["pi_temp_c"] == 81.2 and f["pi_throttled"] == 0x50005

    db = tmp_dir / "runs.db"
    reconstruct_flog_to_db(paths[1], str(db))
    sess = FlightSession(db)
    found = {d["code"]: d for d in sess.run_diagnostics()}
    assert {"MOTOR_FAULT", "MOTOR_STALL_WARNING", "TOF_SENSOR_OFFLINE", "PI_UNDERVOLTAGE",
            "PI_THROTTLED", "PI_THROTTLE_SINCE_BOOT"} <= set(found), sorted(found)
    assert "ESTOP_LATCHED" not in found and "sensor 2" in found["TOF_SENSOR_OFFLINE"]["evidence"]
    line = sess.inspect_frame(1, include_radar=False)["mcu_status"]
    assert "data_age_ms chassis=4 tof=12/-/500/65534" in line and "pi=81.2C" in line
    print("  -> PASSED")


def ring_drive(path: str, seconds: float):
    """A made-up drive round the ring track of test_known_track.py with its map, behind a slower robot now and then.
    Yields what one brain step needs, and the brain's own answer is not followed."""
    import numpy as np
    from brain import known_track as kt
    from brain.robot_ahead import _ZONES
    from test_known_track import ring

    ring(path)
    world = kt.KnownTrack(path)
    rng, dt, v = np.random.default_rng(5), 1.0 / 60.0, 1.5
    x, y, yaw = world.start
    place = world._nearest_place(x, y, 0, world.n // 2)
    robot = None
    for k in range(-30, int(seconds / dt)):
        speed = v if k >= 0 else 0.0
        goal = world.mid[(place + 8) % world.n]
        turn = max(-0.06, min(0.06, kt._wrap(math.atan2(-(goal[0] - x), goal[1] - y) - yaw))) if k >= 0 else 0.0
        x, y = x - speed * dt * math.sin(yaw + 0.5 * turn), y + speed * dt * math.cos(yaw + 0.5 * turn)
        yaw = kt._wrap(yaw + turn)
        place = world._nearest_place(x, y, place, 12)
        r = np.minimum(world._view(np.array([[x, y, yaw, 1.0]]), place, kt._RAYS)[0][0] + rng.normal(0.0, 0.006, 16), 2.4)
        if k % 480 == 0 and k > 0:
            robot = float(place) + 1.1 / world.step_m  # a robot appears ahead
        if robot is not None:
            robot += 0.95 * dt / world.step_m
            at = world.mid[int(robot) % world.n]
            c, s = math.cos(yaw), math.sin(yaw)
            ox, oy = c * (at[0] - x) + s * (at[1] - y), -s * (at[0] - x) + c * (at[1] - y)
            if oy < 0.3:
                robot = None
            for z, (x0, y0, dx, dy, _) in enumerate(_ZONES):
                along, off = (ox - x0) * dx + (oy - y0) * dy, abs((ox - x0) * dy - (oy - y0) * dx)
                if along > 0.0 and off < 0.08:
                    r[z] = min(r[z], along - math.sqrt(0.08 ** 2 - off ** 2))
        yield r.tolist(), speed, turn / dt, yaw, dt


def test_robots_and_track_knowledge(tmp_dir: Path):
    print("\n[Test 1g] Other robots, learned walls and known track: brain -> .flog v4 -> .db -> analyzer, live packet...")
    import struct
    from flog_logger import FLOG_MAGIC, HEADER_PREFIX_NO_CRC_STRUCT, LINE_STATES, crc16_ccitt
    from brain.race_telemetry import empty_race_state, race_line
    from flight_analyzer import format_digest_markdown, format_frame_markdown, format_window_table

    def frame(**kw) -> bytes:
        return pack_flog_frame(step_counter=1, ts_offset_s=0.0, sim_time=0.0, dt=1 / 60.0, tof_ranges_m=[1.0] * 16, **kw)

    # Everything comes back as it went in, only the nearest three robots are kept
    robots = [{"x": -0.4 + 0.2 * i, "y": 1.5 - 0.3 * i, "dist": 1.5 - 0.3 * i, "closing": 0.5, "speed": -0.25, "oncoming": i == 1,
               "id": 70 + i, "age": 0.4, "sure": i != 2, "followed": i == 3} for i in range(4)]
    race = {
        "braking": True, "moving_s": 0.25, "braked_s": 0.4, "path_scout": True,
        "walls": {"located": True, "trusted": False, "laps": 3},
        "lap_robot": {"gap": 1.25, "side": -0.2, "speed": 1.1, "unseen_s": 0.05},
        "map": {"located": True, "good": True, "fit": 0.91, "strikes": 1, "searches": 2, "place": 140, "places": 412,
                "pose": [-3.21, 4.5, -3.1], "wheel_scale": 1.0312, "line": "GUIDES", "true_place": False},
    }
    dec = unpack_flog_frame(frame(race=race, opponents=robots, gap=[-0.12, 1.1, 0.45], track_flow_locked=True,
                                  track_flow_conf=0.87, mode_id=encode_mode_id("KNOWN_LINE")), 0.0)
    assert dec["race"] == race, dec["race"]
    assert dec["opponents"] == [{k: round(v, 3) if isinstance(v, float) else v for k, v in o.items()} for o in robots[:0:-1]]
    assert dec["gap"] == [-0.12, 1.1, 0.45] and dec["track_flow_locked"] and dec["track_flow_conf"] == 0.87
    assert dec["mode"] == "KNOWN_LINE"
    for line in LINE_STATES:
        race["map"]["line"] = line
        assert unpack_flog_frame(frame(race=race), 0.0)["race"]["map"]["line"] == line
    assert unpack_flog_frame(frame(), 0.0)["race"] == empty_race_state()
    assert "BRAKING FOR ROBOT" in race_line(robots, race) and "no map" in race_line([], empty_race_state())

    # A v3 file, text events included: readable, and the new values are unknown, not zero
    def v3(record: bytes) -> bytes:
        body = record[:FRAME_SIZE_V3 - 2]
        return body + struct.pack("<H", crc16_ccitt(body))

    prefix = HEADER_PREFIX_NO_CRC_STRUCT.pack(FLOG_MAGIC, 3, FRAME_SIZE_V3, 1700000000.0, 2)
    old = tmp_dir / "legacy_v3.flog"
    old.write_bytes(prefix + struct.pack("<H", crc16_ccitt(prefix + b"{}")) + b"{}"
                    + v3(frame()) + v3(pack_flog_event(step_counter=1, ts_offset_s=0.0, text="old event")) + v3(frame()))
    reader = FlogReader(str(old))
    frames = list(reader.iter_frames())
    assert len(frames) == 2 and [e["text"] for e in reader.events] == ["old event"]
    assert all(frames[0][k] is None for k in ("race", "opponents", "gap", "track_flow_locked"))
    assert frames[0]["tof_front_stale"] is False

    # A drive with a map and other robots. The log gets what the 60 Hz loop has: the lean telemetry
    map_path = str(tmp_dir / "ring.json")
    brain = AutonomousBrain()
    logger = BinaryFlightLogger(output_dir=str(tmp_dir / "robots"), session_name="robots", flush_interval_s=0.02)
    logger.start()
    seconds, sent, packets, drawn = 42.0, [], 0, set()
    for k, (tofs, v, gyro, yaw, dt) in enumerate(ring_drive(map_path, seconds)):
        if k == 0:
            brain.use_known_track(map_path)
        full = k % 20 == 0
        v_cmd, steer, tel = brain.step(tofs, v_est=v, steer_actual_rad=0.0, gyro_z_rad_s=gyro, dt=dt, sim_time_s=k * dt,
                                       full_telemetry=full, imu_yaw_rad=yaw)
        if full:  # what the web GUI gets
            packet = build_live_binary_packet(tel)
            meta = json.loads(packet[-struct.unpack_from("<I", packet, 228)[0]:])
            assert meta["race"] == tel["race"] and meta["race_drawing"] == tel["race_drawing"] and "track_flow" in meta
            json.dumps(tel["race_drawing"], allow_nan=False)
            drawn |= set(tel["race_drawing"])
            packets += 1
        if k * dt < seconds - 12.0:
            continue
        flow = tel.get("track_flow") or {}
        sent.append(tel)
        logger.record_frame_bytes(pack_flog_frame(
            step_counter=k + 1, ts_offset_s=k * dt, sim_time=k * dt, dt=dt, tof_ranges_m=tofs, v_est=v, yaw_deg=math.degrees(yaw),
            gyro_z=gyro, v_cmd=v_cmd, steer_cmd_deg=math.degrees(steer), mode_id=encode_mode_id(tel["mode"]),
            flags=FlogFlag.PLANNER_RUNNING | FlogFlag.BRAIN_STEPPED | FlogFlag.HAS_IMU_YAW | FlogFlag.IMU_ONLINE
            | FlogFlag.STM32_FRONT | FlogFlag.STM32_REAR | FlogFlag.MCU_MAIN_CONNECTED | FlogFlag.MCU_TOF_CONNECTED,
            race=tel["race"], opponents=tel["opponents"], gap=tel["gap"],
            track_flow_locked=tel.get("track_flow_locked", flow.get("locked", False)),
            track_flow_conf=tel.get("track_flow_conf", flow.get("conf", 0.0)),
        ))
    logger.stop()
    assert {"known_line", "known_walls", "learned_walls", "lap_robot_at"} <= drawn, drawn

    db = tmp_dir / "robots.db"
    reconstruct_flog_to_db(logger.flog_path, str(db))
    sess = FlightSession(db)
    assert len(sess.frames) == len(sent)
    assert "UNKNOWN" not in {f["mode"] for f in sess.frames}
    for f, tel in zip(sess.frames, sent):
        assert f["on_line"] == (tel["race"]["map"]["line"] in ("GUIDES", "DRIVES"))
        assert f["robot_sure"] == any(o["sure"] for o in tel["opponents"])
        assert f["walls_trusted"] == tel["race"]["walls"]["trusted"] and f["braking"] == tel["race"]["braking"]
    kpi = sess.build_digest()["kpis"]["race"]
    assert kpi["has_map"] and kpi["map_good_pct"] > 80.0 and kpi["robot_pct"] > 0.0 and kpi["learned_walls_pct"] > 0.0, kpi
    digest = format_digest_markdown(sess.build_digest())
    assert "| Other robots |" in digest and "| Track knowledge |" in digest
    near = sess.query_frames(robot_only=True, limit=3)
    info = sess.inspect_frame(near[0]["frame_id"])
    text = format_frame_markdown(info)
    assert "**Robot " in text and "**Known track**" in text and "R" in info["ascii_radar"].split("Legend")[0].split("\n", 1)[1]
    assert "m" in near[0]["robot"] and "robot" in format_window_table(sess.inspect_window(1, 5)).splitlines()[0]
    import sqlite3
    conn = sqlite3.connect(str(db))
    kinds = {row[0] for row in conn.execute("SELECT DISTINCT event_type FROM events")}
    conn.close()
    assert {"OPPONENT", "KNOWN_TRACK", "LEARNED_WALLS"} <= kinds, kinds
    out = sess.export_bundle(out_dir=str(tmp_dir / "robots_export"), formats=["csv", "npz"])
    assert "robot_dist" in Path(out["csv"]).read_text(encoding="utf-8").splitlines()[0]
    print(f"  -> PASSED ({packets} live packets, {kpi})")


def test_power_loss_truncation_and_corruption_recovery(tmp_dir: Path):
    print("\n[Test 2] Power-loss mid-frame truncation & mid-stream corruption recovery...")
    log_dir = tmp_dir / "trunc_test"
    logger = BinaryFlightLogger(
        output_dir=str(log_dir),
        session_name="powerkill",
        flush_interval_s=0.02,
        batch_frames=5,
        fsync_interval_s=0.05,
    )
    logger.start()
    for i in range(25):
        fb = pack_flog_frame(
            step_counter=i + 1,
            ts_offset_s=i / 60.0,
            sim_time=i / 60.0,
            dt=1.0 / 60.0,
            tof_ranges_m=[1.2] * 16,
            v_est=1.5,
            v_cmd=1.5,
            mode_id=encode_mode_id("SL_MPC"),
            flags=FlogFlag.PLANNER_RUNNING | FlogFlag.BRAIN_STEPPED,
        )
        assert logger.record_frame_bytes(fb)
    logger.stop()

    flog_path = Path(logger.flog_path)
    assert get_flog_frame_count(str(flog_path)) == 25

    # Simulate sudden power kill mid-way through frame #25
    trunc_path = tmp_dir / "powerkill_truncated.flog"
    raw_all = flog_path.read_bytes()
    trunc_path.write_bytes(raw_all[:-47])

    hdr, frames, stats = read_flog_file(str(trunc_path))
    assert hdr["format_version"] == 4
    assert len(frames) == 24, f"Expected 24 valid frames, got {len(frames)}"
    assert stats["truncated_tail_bytes"] == FRAME_SIZE - 47
    assert frames[-1]["step_counter"] == 24

    # Simulate mid-stream corruption in frame #10 + resync
    corrupt_path = tmp_dir / "powerkill_corrupt_mid.flog"
    reader = FlogReader(str(flog_path))
    frame10_offset = reader.data_offset + 9 * FRAME_SIZE
    corrupt_buf = bytearray(raw_all)
    corrupt_buf[frame10_offset + 25] ^= 0xFF
    corrupt_path.write_bytes(bytes(corrupt_buf))

    _, c_frames, c_stats = read_flog_file(str(corrupt_path))
    assert len(c_frames) == 24, f"Expected 24 surviving frames after mid-stream corruption, got {len(c_frames)}"
    assert c_stats["corrupt_skips"] > 0
    print("  -> PASSED")


def test_full_reconstruction_and_flight_analyzer(tmp_dir: Path):
    print("\n[Test 3 & 4] Full .flog -> .db reconstruction, divergence detection & flight_analyzer...")
    log_dir = tmp_dir / "reconstruct"
    logger = BinaryFlightLogger(
        output_dir=str(log_dir),
        session_name="replay_sim",
        flush_interval_s=0.05,
        batch_frames=15,
        fsync_interval_s=0.10,
    )
    logger.start()

    dt = 1.0 / 60.0
    brain = AutonomousBrain()
    # Warm up OSQP/ctypes caches so frame 1 does not hit cold-start wall-clock budget scaling
    brain.step([1.8] * 16, v_est=1.5, steer_actual_rad=0.0, gyro_z_rad_s=0.0, dt=dt, sim_time_s=0.0, full_telemetry=False)
    brain.reset((0.0, 0.0, 0.0))

    expected_pi_cmds: Dict[int, Dict[str, Any]] = {}
    for idx in range(60):
        sim_t = idx * dt
        # Vary ToFs and pitch: straight -> obstacle on left -> ramp -> stop
        if idx < 20:
            tofs = [1.8] * 16
            pitch_deg = 0.0
            v_est = 1.5
        elif idx < 40:
            tofs = [0.22, 0.25, 0.30, 0.40, 0.80, 1.20, 1.60, 1.80] + [1.80] * 8
            pitch_deg = 0.0
            v_est = 1.4
        elif idx < 55:
            tofs = [1.8] * 16
            pitch_deg = 10.5
            v_est = 2.0
        else:
            tofs = [1.8] * 16
            pitch_deg = 0.0
            v_est = 0.0

        brain_stepped = idx < 55
        if brain_stepped:
            v_cmd, steer_rad, b_tel = brain.step(
                tof_readings=tofs,
                v_est=v_est,
                steer_actual_rad=0.0,
                gyro_z_rad_s=0.0,
                dt=dt,
                sim_time_s=sim_t,
                full_telemetry=False,
                pitch_rad=math.radians(pitch_deg),
                roll_rad=0.0,
                imu_yaw_rad=0.0,
            )
            steer_deg = math.degrees(steer_rad)
        else:
            v_cmd = 0.0
            steer_deg = 0.0
            b_tel = {
                "mode": "STOPPED",
                "recovery_state": "STANDBY",
                "v_tgt": 0.0,
                "winner_id": 0,
                "osqp_iters": 0,
                "osqp_iters_alt": 0,
                "plan_ms": 0.0,
                "map_ms": 0.0,
                "scout_ms": 0.0,
                "is_wrong_way": False,
                "is_on_ramp": False,
                "shield": {},
            }

        # Deliberately inject 2 Pi 4 command divergences at idx 12 and 28
        if idx in (12, 28):
            v_cmd += 0.45
            steer_deg += 4.5

        shield_d = b_tel.get("shield") if isinstance(b_tel.get("shield"), dict) else {}
        flags = (
            FlogFlag.IMU_ONLINE
            | FlogFlag.STM32_FRONT
            | FlogFlag.STM32_REAR
            | FlogFlag.MCU_MAIN_CONNECTED
            | FlogFlag.MCU_TOF_CONNECTED
            | FlogFlag.TOF_FRONT_OK
            | FlogFlag.HAS_IMU_YAW
        )
        if brain_stepped:
            flags |= FlogFlag.PLANNER_RUNNING | FlogFlag.BRAIN_STEPPED | FlogFlag.RUN_MODE_ENABLED
        if b_tel.get("is_on_ramp"):
            flags |= FlogFlag.IS_ON_RAMP
        if b_tel.get("is_wrong_way"):
            flags |= FlogFlag.IS_WRONG_WAY
        if shield_d.get("active"):
            flags |= FlogFlag.SHIELD_ACTIVE
        if shield_d.get("reverse_suggested"):
            flags |= FlogFlag.SHIELD_REVERSE

        step_ms = 3.25 if brain_stepped else 0.15
        fb = pack_flog_frame(
            step_counter=idx + 1,
            ts_offset_s=sim_t,
            sim_time=sim_t,
            dt=dt,
            tof_ranges_m=tofs,
            tof_target0_status=[5] * 16,
            v_est=v_est,
            steer_actual_deg=0.0,
            yaw_deg=0.0,
            pitch_deg=pitch_deg,
            roll_deg=0.0,
            gyro_z=0.0,
            rpms_cmd=[800, 800, 800, 800],
            rpms_act=[795, 805, 798, 802],
            slip_state_id=encode_slip_state_id("NORMAL"),
            flags=flags,
            v_cmd=v_cmd,
            v_tgt=float(b_tel.get("v_tgt", v_cmd)),
            steer_cmd_deg=steer_deg,
            mode_id=encode_mode_id(b_tel.get("mode")),
            recovery_state_id=encode_recovery_state_id(b_tel.get("recovery_state")),
            winner_id=int(b_tel.get("winner_id", 0)),
            shield_chosen_id=int(shield_d.get("chosen_id")) if shield_d.get("chosen_id") is not None else -1,
            osqp_iters=int(b_tel.get("osqp_iters", 0)),
            osqp_iters_alt=int(b_tel.get("osqp_iters_alt", 0)),
            step_ms=step_ms,
            plan_ms=float(b_tel.get("plan_ms", 0.0)),
            map_ms=float(b_tel.get("map_ms", 0.0)),
            scout_ms=float(b_tel.get("scout_ms", 0.0)),
            pose_x=brain.pose_tracker.x,
            pose_y=brain.pose_tracker.y,
            pose_yaw=brain.pose_tracker.yaw,
        )
        logger.record_frame_bytes(fb)
        expected_pi_cmds[idx + 1] = {
            "v_cmd": v_cmd,
            "steer_deg": steer_deg,
            "step_ms": step_ms,
        }

    logger.stop()

    out_db = tmp_dir / "reconstructed.db"
    summary = reconstruct_flog_to_db(logger.flog_path, str(out_db), steer_div_thresh_deg=2.0)
    assert summary["total_frames"] == 60, f"Expected 60 frames, got {summary['total_frames']}"
    assert summary["diverged_frames_count"] == 2, f"Expected 2 diverged frames, got {summary['diverged_frames_count']}"

    reader = TelemetryLogReader(str(out_db))
    try:
        db_sum = reader.get_summary()
        assert db_sum["total_frames"] == 60
        assert db_sum["schema_version"] == 2

        # Check active frame reconstruction richness & Pi 4 command preservation
        f13 = reader.get_frame(13)  # idx=12 (diverged frame)
        assert f13 is not None
        assert math.isclose(f13["v_cmd"], expected_pi_cmds[13]["v_cmd"], abs_tol=1e-2)
        assert math.isclose(f13["steer_cmd_deg"], expected_pi_cmds[13]["steer_deg"], abs_tol=0.1)
        assert math.isclose(f13["step_ms"], expected_pi_cmds[13]["step_ms"], abs_tol=0.02)
        assert f13.get("grid_data"), "Reconstructed frame missing grid_data"
        assert f13.get("tof_target1_status") == [255] * 16, "Reconstructed frame missing per-target ToF fields"
        assert f13.get("hazard_data"), "Reconstructed frame missing hazard_data"
        assert len(f13.get("best_line", [])) > 0, "Reconstructed frame missing best_line"
        assert len(f13.get("candidate_lines", [])) > 0, "Reconstructed frame missing candidate_lines"
        assert isinstance(f13.get("shield"), dict) and "k1_left" in f13["shield"], "Missing shield branches"

        # Verify web replay binary packet packing works cleanly on reconstructed frame
        live_bin = build_live_binary_packet(f13)
        assert live_bin[:4] == b"FOLK" and len(live_bin) > 232
    finally:
        reader.close()

    # Verify tools/flight_analyzer.py parses the reconstructed DB cleanly
    sess = FlightSession(out_db)
    digest = sess.build_digest()
    assert digest["session"]["total_frames"] == 60
    diags = sess.run_diagnostics()
    assert isinstance(diags, list)
    episodes = sess.extract_episodes()
    assert isinstance(episodes, list)
    insp = sess.inspect_frame(25, include_radar=True)
    assert "ascii_radar" in insp

    # FlightSession must also accept the raw .flog directly (reconstructs into the cache dir)
    import flight_analyzer as fa
    orig_rec_dir = fa.RECORDINGS_DIR
    fa.RECORDINGS_DIR = tmp_dir / "analyzer_cache"
    fa._REBUILT_THIS_RUN.clear()
    try:
        flog_sess = FlightSession(logger.flog_path)
        assert flog_sess.db_path.endswith(".db")
        assert Path(flog_sess.db_path).parent == fa.RECORDINGS_DIR
        assert flog_sess.build_digest()["session"]["total_frames"] == 60
        cached = fa.resolve_db_path(logger.flog_path)
        assert str(cached) == flog_sess.db_path

        # Labels survive a forced rebuild
        add_label(str(cached), 5, 9, "keepme", note="n", author="test")
        rebuilt = fa.resolve_db_path(logger.flog_path, rebuild=True)
        assert [l["tag"] for l in FlightSession(rebuilt).labels] == ["keepme"]

        # list_recordings shows the .flog (not its cached .db) and marks it reconstructed
        recs = fa.list_recordings(directories=(Path(logger.flog_path).parent, fa.RECORDINGS_DIR))
        names = [r["name"] for r in recs]
        assert Path(logger.flog_path).name in names and Path(flog_sess.db_path).name not in names
        entry = next(r for r in recs if r["name"] == Path(logger.flog_path).name)
        assert entry["kind"] == "flog" and entry["reconstructed"] and entry["total_frames"] == 60
    finally:
        fa.RECORDINGS_DIR = orig_rec_dir
    print("  -> PASSED")


def test_uart_bridge_skips_compensator_on_planner_path():
    print("\n[Test 5] MCU_UART_Bridge skips ToFLatencyCompensator unless send_debug=True...")
    bridge = MCU_UART_Bridge(main_port="none", tof_port="none")
    calls = {"count": 0}
    orig_comp = bridge.compensator.compensate_list

    def _spy_comp(*args, **kwargs):
        calls["count"] += 1
        return orig_comp(*args, **kwargs)

    bridge.compensator.compensate_list = _spy_comp
    bridge.link_active["ESP32_ToF"] = True
    bridge.last_rx_timestamp["ESP32_ToF"] = time.monotonic()

    sent_pkts: List[int] = []

    class _DummySock:
        def sendto(self, data, addr):
            sent_pkts.append(addr[1])

    bridge.udp_sock = _DummySock()

    # Ingesting a full ToF packet must NOT invoke compensator
    ok = bridge._ingest_packet(MSG_ID_TOF_TELEM, {"distances_m": [1.0] * 16})
    assert ok is True
    assert calls["count"] == 0, f"Expected 0 compensator calls on _ingest_packet, got {calls['count']}"

    # Dispatch when send_debug=False (recent _last_debug_dispatch) must NOT invoke compensator
    now = time.monotonic()
    bridge._last_debug_dispatch = now
    bridge._dispatch_telemetry(now)
    assert calls["count"] == 0, f"Expected 0 compensator calls when send_debug=False, got {calls['count']}"
    assert sent_pkts == [9875]

    # Dispatch when send_debug=True (>0.05s elapsed) MUST invoke compensator once
    sent_pkts.clear()
    bridge._dispatch_telemetry(now + 0.06)
    assert calls["count"] == 1, f"Expected 1 compensator call when send_debug=True, got {calls['count']}"
    assert sent_pkts == [9875, 9876]
    print("  -> PASSED")


def test_debug_server_hud_presence_and_flog_sessions(tmp_dir: Path):
    print("\n[Test 6] debug_server HUD_ON/HUD_OFF signaling & .flog session listing...")
    import debug_server as ds

    sent_cmds: List[bytes] = []
    orig_send = ds.send_planner_cmd
    ds.send_planner_cmd = lambda b: sent_cmds.append(b) or True
    orig_rec_dir = DBG_STATE.recordings_dir
    orig_flog_path = DBG_STATE.flog_path
    try:
        sess_dir = tmp_dir / "srv_sessions"
        logger = BinaryFlightLogger(output_dir=str(sess_dir), session_name="srvtest")
        logger.start()
        logger.record_frame_bytes(
            pack_flog_frame(
                step_counter=1,
                ts_offset_s=0.0,
                sim_time=0.0,
                dt=1.0 / 60.0,
                tof_ranges_m=[1.5] * 16,
            )
        )
        logger.stop()

        DBG_STATE.recordings_dir = str(sess_dir)
        DBG_STATE.flog_path = logger.flog_path
        DBG_STATE.ws_clients.clear()
        DBG_STATE.last_http_live_poll = 0.0
        DBG_STATE._hud_signaled_on = False

        # No viewer -> HUD_OFF
        assert DBG_STATE.has_live_viewer() is False

        # Simulated WS client connect -> HUD_ON; disconnect -> HUD_OFF
        s1, s2 = socket.socketpair()
        try:
            DBG_STATE.register_ws_client(s1)
            assert DBG_STATE.has_ws_clients() is True
            assert sent_cmds[-1] == b"HUD_ON\n"
            DBG_STATE.unregister_ws_client(s1)
            assert DBG_STATE.has_ws_clients() is False
            assert sent_cmds[-1] == b"HUD_OFF\n"
        finally:
            s1.close()
            s2.close()

        # Verify _serve_sessions picks up .flog with exact frame count
        captured: Dict[str, Any] = {}
        handler = object.__new__(DebugHTTPRequestHandler)
        handler._send_json = lambda data, code=200: captured.update({"data": data, "code": code})
        handler._serve_sessions()
        assert len(captured["data"]) == 1
        assert captured["data"][0]["filename"].endswith(".flog")
        assert captured["data"][0]["frames"] == 1
        assert captured["data"][0]["is_current"] is True
    finally:
        ds.send_planner_cmd = orig_send
        DBG_STATE.recordings_dir = orig_rec_dir
        DBG_STATE.flog_path = orig_flog_path
    print("  -> PASSED")


def benchmark_core1_logging_overhead(tmp_dir: Path):
    print("\n[Benchmark] Measuring Core 1 per-frame pack_flog_frame + queue push overhead (5,000 frames)...")
    bench_dir = tmp_dir / "bench"
    logger = BinaryFlightLogger(
        output_dir=str(bench_dir),
        session_name="bench",
        queue_maxsize=8000,
    )
    logger.start()
    tofs = [1.23] * 16
    t0_st = [5] * 16
    rpms = [1000.0, 1000.0, 1000.0, 1000.0]

    times_us: List[float] = []
    for i in range(5000):
        t_s = time.perf_counter()
        fb = pack_flog_frame(
            step_counter=i + 1,
            ts_offset_s=i * (1.0 / 60.0),
            sim_time=i * (1.0 / 60.0),
            dt=1.0 / 60.0,
            tof_ranges_m=tofs,
            tof_target0_status=t0_st,
            v_est=2.0,
            steer_actual_deg=5.0,
            yaw_deg=45.0,
            pitch_deg=1.0,
            roll_deg=0.5,
            gyro_z=0.1,
            accel_fwd=0.2,
            accel_lat=0.1,
            rpms_cmd=rpms,
            rpms_act=rpms,
            servo_pulse_us=1510,
            slip_state_id=0,
            slip_ratio=0.01,
            flags=0x067C,
            v_cmd=2.1,
            v_tgt=2.5,
            steer_cmd_deg=5.5,
            mode_id=8,
            recovery_state_id=0,
            winner_id=0,
            shield_chosen_id=-1,
            osqp_iters=10,
            osqp_iters_alt=4,
            step_ms=2.5,
            plan_ms=1.1,
            map_ms=0.2,
            scout_ms=0.1,
            pose_x=1.0,
            pose_y=2.0,
            pose_yaw=0.5,
        )
        logger.record_frame_bytes(fb)
        times_us.append((time.perf_counter() - t_s) * 1e6)

    logger.stop()
    mean_us = statistics.mean(times_us)
    p95_us = sorted(times_us)[int(0.95 * len(times_us))]
    p99_us = sorted(times_us)[int(0.99 * len(times_us))]
    max_us = max(times_us)
    print(f"  Core 1 logging overhead: mean={mean_us:.2f} us, p95={p95_us:.2f} us, p99={p99_us:.2f} us, max={max_us:.2f} us")
    assert mean_us < 250.0, f"Core 1 logging overhead too high: {mean_us:.2f} us"
    print("  -> PASSED (sub-millisecond)")


def test_mcu_400hz_end_to_end(tmp_dir: Path):
    print("\n[Test 6] 400 Hz MCU batched wire protocol -> .flog -> .db -> FlightSession -> export -> sim_vs_real...")
    from mcu_telemetry_protocol import (
        MSG_ID_MCU_400HZ_BATCH,
        MCU_400HZ_FLAG_COUNTERSTEER,
        MCU_400HZ_FLAG_DRIVE_ACTIVE,
        MCU_400HZ_FLAG_IMU_VALID,
        encode_mcu_400hz_batch,
        decode_mcu_400hz_batch,
    )
    from mcu_uart_bridge import BinaryStreamParser
    from flog_logger import (
        MCU400_MAX_PER_RECORD,
        pack_flog_mcu400_records,
        unpack_flog_mcu400_record,
    )
    from debug_recorder import TelemetryLogReader
    from flight_analyzer import format_digest_markdown, format_frame_markdown, format_mcu_400hz_table
    import sim_vs_real

    # 1. Wire encode/decode + corruption rejection + split-read stream parser
    s_dicts = [
        {
            "mcu_ts_us": 1_000_000 + i * 2500,
            "driver_steer_deg": 10.0 + i * 0.5,
            "steer_actual_deg": 9.0 + i * 0.5,
            "delta_gyro_deg": -1.0,
            "gyro_z": 0.45,
            "omega_ref": 0.40,
            "v_cmd": 2.5,
            "v_est": 2.4,
            "fl_rpm": 1200 + i,
            "fr_rpm": 1250 + i,
            "rl_rpm": 1205 + i,
            "rr_rpm": 1255 + i,
            "slip_state": "OVERSTEER" if i == 2 else "NORMAL",
            "flags": 0x05 | MCU_400HZ_FLAG_COUNTERSTEER | MCU_400HZ_FLAG_IMU_VALID | MCU_400HZ_FLAG_DRIVE_ACTIVE,
        }
        for i in range(4)
    ]
    wire = encode_mcu_400hz_batch(s_dicts)
    dec_wire = decode_mcu_400hz_batch(wire)
    assert dec_wire is not None and dec_wire["count"] == 4 and len(dec_wire["samples"]) == 4
    # Corrupt checksum must reject
    bad_wire = wire[:-1] + bytes([wire[-1] ^ 0xFF])
    assert decode_mcu_400hz_batch(bad_wire) is None

    parser = BinaryStreamParser(is_tof_port=False)
    # Prepend false sync + feed split across reads
    stream = b"\xAA\x55\x04\x99\x01garbage" + wire[:17]
    parser.feed(stream)
    assert list(parser.extract_packets()) == []
    parser.feed(wire[17:])
    pkts = list(parser.extract_packets())
    assert len(pkts) == 1 and pkts[0][0] == MSG_ID_MCU_400HZ_BATCH and pkts[0][1]["count"] == 4

    # 2. Multi-record chunking (>12 samples -> 2 fixed FRAME_SIZE records)
    recs = pack_flog_mcu400_records(step_counter=1, ts_offset_s=0.05, samples=[dec_wire["samples"][0]] * 15)
    assert len(recs) == 2 and all(len(r) == FRAME_SIZE for r in recs)
    u0 = unpack_flog_mcu400_record(recs[0], 1000.0)
    u1 = unpack_flog_mcu400_record(recs[1], 1000.0)
    assert u0 is not None and len(u0) == MCU400_MAX_PER_RECORD
    assert u1 is not None and len(u1) == 3

    # 3. Full 60 Hz + 400 Hz synthetic session (known 50 ms steer->gyro lag, 2.5 Hz sine)
    run_dir = tmp_dir / "mcu400_run"
    logger = BinaryFlightLogger(output_dir=str(run_dir), session_name="mcu400", flush_interval_s=0.02)
    logger.start()
    lag_ticks = 20  # 20 * 2.5 ms = 50.0 ms exact lag
    n_frames = 90   # 1.5 s @ 60 Hz -> 600 ticks @ 400 Hz
    ticks_per_frame = 7  # ~420 Hz nominal or exact 2500 us timestamps
    tick_idx = 0
    driving_flags = (
        FlogFlag.PLANNER_RUNNING
        | FlogFlag.MCU_MAIN_CONNECTED
        | FlogFlag.MCU_TOF_CONNECTED
        | FlogFlag.STM32_FRONT
        | FlogFlag.STM32_REAR
        | FlogFlag.IMU_ONLINE
        | FlogFlag.TOF_FRONT_OK
    )
    for fid in range(1, n_frames + 1):
        batch_samples = []
        for _ in range(ticks_per_frame):
            t_s = tick_idx * 0.0025
            t_lag = max(0.0, (tick_idx - lag_ticks) * 0.0025)
            drv_deg = 18.0 * math.sin(2.0 * math.pi * 2.5 * t_s)
            dg_deg = -5.0 if (tick_idx % 10 == 0) else 0.5
            act_deg = drv_deg + dg_deg
            gz = 1.5 * math.sin(2.0 * math.pi * 2.5 * t_lag)
            oref = 1.4 * math.sin(2.0 * math.pi * 2.5 * t_s)
            fl_bits = MCU_400HZ_FLAG_IMU_VALID | MCU_400HZ_FLAG_DRIVE_ACTIVE
            if tick_idx % 10 == 0:
                fl_bits |= MCU_400HZ_FLAG_COUNTERSTEER | 0x03  # FL + FR ABS
            batch_samples.append({
                "mcu_ts_us": 5_000_000 + tick_idx * 2500,
                "driver_steer_deg": drv_deg,
                "steer_actual_deg": act_deg,
                "delta_gyro_deg": dg_deg,
                "gyro_z": gz,
                "omega_ref": oref,
                "v_cmd": 2.8,
                "v_est": 2.7,
                "fl_rpm": 1400,
                "fr_rpm": 1410,
                "rl_rpm": 1395,
                "rr_rpm": 1405,
                "slip_state": "OVERSTEER" if (tick_idx % 10 == 0) else "NORMAL",
                "flags": fl_bits,
            })
            tick_idx += 1
        logger.record_mcu_400hz(step_counter=fid, samples=batch_samples, ts_offset_s=fid / 60.0)
        logger.record_frame_bytes(pack_flog_frame(
            step_counter=fid,
            ts_offset_s=fid / 60.0,
            sim_time=fid / 60.0,
            dt=1.0 / 60.0,
            tof_ranges_m=[1.8] * 16,
            v_est=2.7,
            v_cmd=2.8,
            v_tgt=2.8,
            steer_cmd_deg=batch_samples[-1]["driver_steer_deg"],
            steer_actual_deg=batch_samples[-1]["steer_actual_deg"],
            gyro_z=batch_samples[-1]["gyro_z"],
            mode_id=encode_mode_id("KNOWN_LINE"),
            flags=driving_flags,
        ))
    logger.stop()

    _, frames, stats = read_flog_file(logger.flog_path)
    expected_ticks = n_frames * ticks_per_frame
    assert len(frames) == n_frames
    assert logger.total_frames_recorded == n_frames, logger.total_frames_recorded
    assert get_flog_frame_count(logger.flog_path) == n_frames, get_flog_frame_count(logger.flog_path)
    assert stats["mcu_400hz_count"] == expected_ticks, stats["mcu_400hz_count"]

    # 4. Reconstruct .flog -> .db and verify TelemetryLogReader + FlightSession + export + sim_vs_real
    db_path = tmp_dir / "mcu400.db"
    rec_sum = reconstruct_flog_to_db(logger.flog_path, str(db_path), current_code=True)
    assert rec_sum["mcu_400hz_samples"] == expected_ticks

    rdr = TelemetryLogReader(str(db_path))
    assert rdr.get_summary()["mcu_400hz_samples"] == expected_ticks
    f10_ticks = rdr.get_mcu_400hz(start_frame=10, end_frame=10)
    assert len(f10_ticks) == ticks_per_frame
    rdr.close()

    sess = FlightSession(db_path)
    assert sess.n_mcu_400hz == expected_ticks
    dig = sess.build_digest()
    m4 = dig["kpis"]["mcu_400hz"]
    assert m4 is not None
    assert m4["samples"] == expected_ticks
    assert abs(m4["effective_hz"] - 400.0) < 1.0, m4["effective_hz"]
    assert abs(m4["lag_driver_to_gyro_ms"] - 50.0) <= 5.0, m4["lag_driver_to_gyro_ms"]
    assert m4["countersteer_pct"] == 10.0, m4["countersteer_pct"]
    assert m4["abs_active_pct"]["FL"] == 10.0 and m4["abs_active_pct"]["RL"] == 0.0
    assert m4["delta_gyro_gt4_pct"] == 10.0

    md = format_digest_markdown(dig)
    assert "MCU 400 Hz" in md and "E-Diff 400 Hz" in md
    w_rows = sess.inspect_mcu_400hz(10, 11)
    assert len(w_rows) == 2 * ticks_per_frame
    assert "FLFR" in format_mcu_400hz_table(w_rows)
    fr_info = sess.inspect_frame(10, include_radar=False)
    assert len(fr_info["mcu_400hz_ticks"]) == ticks_per_frame
    assert "400 Hz MCU Ticks" in format_frame_markdown(fr_info)

    exp_out = sess.export_bundle(out_dir=tmp_dir / "exp400", formats=("csv", "npz"))
    assert Path(exp_out["mcu_400hz_csv"]).exists()
    assert Path(exp_out["mcu_400hz_npz"]).exists()

    sr = sim_vs_real.real_stats(str(db_path))
    assert sr["source"] == "mcu_400hz" and sr["frames"] == expected_ticks
    assert abs(sr["lag_ms"] - 50.0) <= 5.0, sr["lag_ms"]
    print(f"  -> PASSED ({expected_ticks} ticks @ {m4['effective_hz']} Hz, measured lag={m4['lag_driver_to_gyro_ms']} ms)")


def test_track_map_header_replay_and_estop_arming_diagnostics(tmp_dir: Path):
    print("\n[Test 10] Embedded track_map header replay & armed-state ESTOP_LATCHED diagnostics...")
    from test_known_track import ring as make_ring_map
    map_path = tmp_dir / "ring_map.json"
    make_ring_map(str(map_path))
    with open(map_path, "r", encoding="utf-8") as fp:
        map_dict = json.load(fp)

    # 1. Record a short run with embedded track_map + known_track pre-start state and verify 0 replay divergence
    brain = AutonomousBrain()
    brain.reset((0.0, 0.0, 0.0))
    brain.use_known_track(map_dict)
    kt = brain.known_track
    kt.search_while_driving = False
    # Seed localized state at start place (like wait_at_start() on Pi)
    kt.state[:3] = [kt.start[0], kt.start[1], kt.start[2]]
    kt.place = kt._nearest_place(kt.start[0], kt.start[1], 0, kt.n // 2)
    kt.i_line = kt._line_near_place()
    kt.fit = 0.99
    kt.located = True
    kt.good = True

    kt_header_state = {
        "state": kt.state.tolist(),
        "cov": kt.cov.tolist(),
        "place": int(kt.place),
        "i_line": int(kt.i_line),
        "fit": float(kt.fit),
        "located": True,
        "good": True,
        "searches": 1,
        "strikes": 0,
        "turned": 0.0,
        "at_limit": 0,
    }
    logger = BinaryFlightLogger(output_dir=str(tmp_dir / "track_map_flog"), target_hz=60.0)
    logger.start()
    logger.rotate_session({"track_map": map_dict, "brain_state": {"known_track": kt_header_state}})

    flags = (
        FlogFlag.IMU_ONLINE
        | FlogFlag.STM32_FRONT
        | FlogFlag.STM32_REAR
        | FlogFlag.MCU_MAIN_CONNECTED
        | FlogFlag.MCU_TOF_CONNECTED
        | FlogFlag.PLANNER_RUNNING
        | FlogFlag.BRAIN_STEPPED
        | FlogFlag.TOF_FRONT_OK
    )
    dt = 1.0 / 60.0
    tofs = [1.5] * 16
    for i in range(15):
        v_cur = 0.0 if i < 2 else 1.2
        v_cmd, steer_rad, _ = brain.step(
            tof_readings=tofs, v_est=v_cur, steer_actual_rad=0.0, gyro_z_rad_s=0.0,
            dt=dt, sim_time_s=i * dt, full_telemetry=False,
        )
        # Frame 0..1 pre-arming estop_latched (should NOT trigger CRITICAL ESTOP_LATCHED)
        st_bits = FlogStatus.ESTOP_LATCHED if i < 2 else 0
        logger.record_frame_bytes(pack_flog_frame(
            step_counter=i + 1, ts_offset_s=i * dt, sim_time=i * dt, dt=dt,
            tof_ranges_m=tofs, v_est=v_cur, steer_actual_deg=0.0,
            flags=flags, v_cmd=v_cmd, v_tgt=v_cmd, steer_cmd_deg=math.degrees(steer_rad),
            status_bits=st_bits,
        ))
    logger.stop()

    db_ok = tmp_dir / "track_map_ok.db"
    summary = reconstruct_flog_to_db(logger.flog_path, str(db_ok), current_code=True)
    assert summary["diverged_frames_count"] == 0, f"Expected 0 divergences with embedded track_map, got {summary}"
    diags_ok = {d["code"]: d for d in FlightSession(db_ok).run_diagnostics()}
    assert "ESTOP_LATCHED" not in diags_ok and "NEVER_ARMED" not in diags_ok, (
        f"Pre-arming estop_latched must not fire diagnostics: {diags_ok}"
    )

    # 2. Mid-run estop_latched AFTER arming MUST still flag CRITICAL ESTOP_LATCHED
    logger_mid = BinaryFlightLogger(output_dir=str(tmp_dir / "estop_mid"), target_hz=60.0)
    logger_mid.start()
    for i in range(6):
        st_bits = FlogStatus.ESTOP_LATCHED if i >= 4 else 0
        logger_mid.record_frame_bytes(pack_flog_frame(
            step_counter=i + 1, ts_offset_s=i * dt, sim_time=i * dt, dt=dt,
            tof_ranges_m=tofs, v_est=1.2 if i < 4 else 0.0, flags=flags, status_bits=st_bits,
        ))
    logger_mid.stop()
    db_mid = tmp_dir / "estop_mid.db"
    reconstruct_flog_to_db(logger_mid.flog_path, str(db_mid), current_code=True)
    diags_mid = {d["code"]: d for d in FlightSession(db_mid).run_diagnostics()}
    assert "ESTOP_LATCHED" in diags_mid and diags_mid["ESTOP_LATCHED"]["severity"] == "CRITICAL", diags_mid

    # 3. Permanently latched session (never armed) emits WARN NEVER_ARMED, not CRITICAL ESTOP_LATCHED
    logger_never = BinaryFlightLogger(output_dir=str(tmp_dir / "estop_never"), target_hz=60.0)
    logger_never.start()
    for i in range(5):
        logger_never.record_frame_bytes(pack_flog_frame(
            step_counter=i + 1, ts_offset_s=i * dt, sim_time=i * dt, dt=dt,
            tof_ranges_m=tofs, v_est=0.0, flags=flags, status_bits=FlogStatus.ESTOP_LATCHED,
        ))
    logger_never.stop()
    db_never = tmp_dir / "estop_never.db"
    reconstruct_flog_to_db(logger_never.flog_path, str(db_never), current_code=True)
    diags_never = {d["code"]: d for d in FlightSession(db_never).run_diagnostics()}
    assert "NEVER_ARMED" in diags_never and diags_never["NEVER_ARMED"]["severity"] == "WARN", diags_never
    assert "ESTOP_LATCHED" not in diags_never, diags_never
    print("  -> PASSED")


def main():
    if SCRATCH_DIR.exists():
        shutil.rmtree(SCRATCH_DIR, ignore_errors=True)
    SCRATCH_DIR.mkdir(parents=True, exist_ok=True)
    try:
        test_binary_encode_decode_crc()
        test_slip_terms_na_and_legacy_v1_flog(SCRATCH_DIR)
        test_slip_terms_end_to_end(SCRATCH_DIR)
        test_status_and_events(SCRATCH_DIR)
        test_code_snapshot_and_replay(SCRATCH_DIR)
        test_new_file_per_start_and_health(SCRATCH_DIR)
        test_robots_and_track_knowledge(SCRATCH_DIR)
        test_power_loss_truncation_and_corruption_recovery(SCRATCH_DIR)
        test_full_reconstruction_and_flight_analyzer(SCRATCH_DIR)
        test_uart_bridge_skips_compensator_on_planner_path()
        test_debug_server_hud_presence_and_flog_sessions(SCRATCH_DIR)
        test_track_map_header_replay_and_estop_arming_diagnostics(SCRATCH_DIR)
        benchmark_core1_logging_overhead(SCRATCH_DIR)
        test_mcu_400hz_end_to_end(SCRATCH_DIR)
        print("\nALL FLOG PIPELINE TESTS & BENCHMARKS PASSED!")
    finally:
        shutil.rmtree(SCRATCH_DIR, ignore_errors=True)


if __name__ == "__main__":
    main()
