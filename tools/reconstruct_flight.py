#!/usr/bin/env python3
"""
================================================================================
  FOLKRACE LAPTOP OFFLINE FLIGHT RECONSTRUCTOR (.flog -> .db)
================================================================================
  Reads an append-only binary .flog file pulled from the Raspberry Pi 4,
  gracefully stopping at the last valid CRC16-verified frame if truncated by a
  sudden power kill. Replays recorded raw sensor inputs through
  AutonomousBrain(..., full_telemetry=True) using the header's recorded
  config/genome to reconstruct full costmaps, trajectories, corridors, shield
  branches, trail, and sightlines into the exact v2 SQLite .db schema used by
  2_pi4/debug_recorder.py, tools/flight_analyzer.py, and the web replay UI.

  Preserves Pi 4's actual recorded v_cmd, steer_cmd_deg, step_ms, and flags
  intact, and reports any frames where Pi 4 commands diverged from replay.
================================================================================
"""

import os
import sys
import time
import json
import math
import zlib
import base64
import sqlite3
import argparse
from collections import deque
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

TOOLS_DIR = Path(__file__).resolve().parent
ROOT_DIR = TOOLS_DIR.parent
PI4_DIR = ROOT_DIR / "2_pi4"
BRAIN_DIR = ROOT_DIR / "brain"

for p in (str(ROOT_DIR), str(PI4_DIR), str(BRAIN_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)

from flog_logger import FlogReader  # noqa: E402
from debug_recorder import TelemetryFlightRecorder, _extract_f_tof_min  # noqa: E402
from brain.autonomous_brain import AutonomousBrain  # noqa: E402


def _encode_grid_layer(arr_u8: np.ndarray) -> str:
    """Encodes a uint8 2D grid layer matching web_debug_gui.html parseLiveBinary expectations."""
    raw_bytes = np.ascontiguousarray(arr_u8, dtype=np.uint8).tobytes()
    comp_bytes = zlib.compress(raw_bytes, level=1)
    chosen = comp_bytes if len(comp_bytes) < len(raw_bytes) else raw_bytes
    return base64.b64encode(chosen).decode("ascii")


def _new_recorder_helper() -> TelemetryFlightRecorder:
    """Creates a lightweight TelemetryFlightRecorder instance without opening a DB file."""
    helper = object.__new__(TelemetryFlightRecorder)
    helper.last_steer_deg = 0.0
    helper._prev_mode = None
    helper._prev_shield_active = 0
    helper._prev_wrong_way = 0
    helper._prev_on_ramp = 0
    helper._prev_link_state = None
    helper._seen_mcu_logs = deque(maxlen=200)
    return helper


def _create_v2_db(
    db_path: str,
    session_id: str,
    created_at: str,
    start_ts: float,
    git_commit: str,
    config_json: str,
) -> sqlite3.Connection:
    """Initializes an empty SQLite .db with the exact v2 schema from debug_recorder.py."""
    if os.path.exists(db_path):
        os.remove(db_path)
    conn = sqlite3.connect(db_path)
    cur = conn.cursor()
    cur.execute("PRAGMA journal_mode = WAL;")
    cur.execute("PRAGMA synchronous = NORMAL;")
    cur.execute("PRAGMA temp_store = MEMORY;")
    cur.execute("PRAGMA cache_size = -64000;")

    cur.execute("""
        CREATE TABLE IF NOT EXISTS session_info (
            session_id TEXT PRIMARY KEY,
            created_at TEXT,
            start_timestamp REAL,
            end_timestamp REAL,
            total_frames INTEGER,
            driving_seconds REAL,
            notes TEXT,
            schema_version INTEGER DEFAULT 2,
            git_commit TEXT DEFAULT '',
            config_json TEXT DEFAULT '{}'
        );
    """)

    cur.execute("""
        CREATE TABLE IF NOT EXISTS frames (
            frame_id INTEGER PRIMARY KEY,
            timestamp REAL,
            sim_time REAL,
            driving_time REAL,
            is_driving INTEGER,
            mode TEXT,
            v_cmd REAL,
            v_real REAL,
            steer_cmd_deg REAL,
            steer_actual_deg REAL,
            fl_rpm_cmd REAL,
            fr_rpm_cmd REAL,
            rl_rpm_cmd REAL,
            rr_rpm_cmd REAL,
            fl_rpm_act REAL,
            fr_rpm_act REAL,
            rl_rpm_act REAL,
            rr_rpm_act REAL,
            yaw_deg REAL,
            pitch_deg REAL,
            roll_deg REAL,
            gyro_z REAL,
            accel_fwd REAL,
            accel_lat REAL,
            slip_state TEXT,
            slip_ratio REAL,
            plan_ms REAL,
            map_ms REAL,
            osqp_iters INTEGER,
            f_tof_min REAL,
            anomaly_flags INTEGER,
            payload_compressed BLOB,
            v_tgt REAL,
            step_ms REAL,
            scout_ms REAL,
            servo_pulse_us INTEGER,
            status TEXT,
            shield_active INTEGER,
            is_on_ramp INTEGER,
            is_wrong_way INTEGER
        );
    """)

    cur.execute("""
        CREATE TABLE IF NOT EXISTS events (
            event_id INTEGER PRIMARY KEY AUTOINCREMENT,
            frame_id INTEGER,
            timestamp REAL,
            sim_time REAL,
            event_type TEXT,
            severity TEXT,
            label TEXT,
            details_json TEXT
        );
    """)

    cur.execute("""
        CREATE TABLE IF NOT EXISTS labels (
            label_id INTEGER PRIMARY KEY AUTOINCREMENT,
            start_frame INTEGER NOT NULL,
            end_frame INTEGER NOT NULL,
            tag TEXT NOT NULL,
            note TEXT DEFAULT '',
            author TEXT DEFAULT 'user',
            created_at TEXT NOT NULL
        );
    """)

    cur.execute("CREATE INDEX IF NOT EXISTS idx_frames_ts ON frames(timestamp);")
    cur.execute("CREATE INDEX IF NOT EXISTS idx_frames_driving ON frames(driving_time);")
    cur.execute("CREATE INDEX IF NOT EXISTS idx_frames_anomaly ON frames(anomaly_flags);")
    cur.execute("CREATE INDEX IF NOT EXISTS idx_frames_mode ON frames(mode);")
    cur.execute("CREATE INDEX IF NOT EXISTS idx_events_frame ON events(frame_id);")
    cur.execute("CREATE INDEX IF NOT EXISTS idx_events_type ON events(event_type);")
    cur.execute("CREATE INDEX IF NOT EXISTS idx_labels_range ON labels(start_frame, end_frame);")

    cur.execute(
        """
        INSERT OR REPLACE INTO session_info (
            session_id, created_at, start_timestamp, total_frames, driving_seconds,
            notes, schema_version, git_commit, config_json
        )
        VALUES (?, ?, ?, 0, 0.0, 'Reconstructed from .flog', 2, ?, ?);
        """,
        (session_id, created_at, float(start_ts), git_commit, config_json),
    )
    conn.commit()
    return conn


def _reset_brain_idle(brain: AutonomousBrain) -> None:
    """Resets internal brain state identically to path_planner_runner.py idle/link-loss path."""
    brain.rate_limited_speed = 0.0
    brain.cached_target_speed = 0.0
    brain.cached_target_steer = 0.0
    brain._vel_stall_timer = 0.0
    brain.recovery_manager.reset()
    brain.watchdog.reset(seed_pose=(0.0, 0.0, 0.0))
    brain.pose_tracker.reset()
    brain.track_flow.mark_manual_pause()


def reconstruct_flog_to_db(
    flog_path: str,
    output_db_path: Optional[str] = None,
    v_div_thresh_mps: float = 0.05,
    steer_div_thresh_deg: float = 0.5,
    batch_size: int = 250,
) -> Dict[str, Any]:
    """Replays a .flog recording through AutonomousBrain and writes a full v2 SQLite .db."""
    t0 = time.perf_counter()
    flog_path = os.path.abspath(flog_path)
    if output_db_path is None:
        output_db_path = str(Path(flog_path).with_suffix(".db"))
    else:
        output_db_path = os.path.abspath(output_db_path)

    os.makedirs(os.path.dirname(output_db_path), exist_ok=True)

    reader = FlogReader(flog_path)
    meta = reader.meta or {}
    session_id = str(meta.get("session_id") or Path(flog_path).stem)
    created_at = str(meta.get("created_at") or "")
    git_commit = str(meta.get("git_commit") or "")
    start_ts = float(reader.session_start_timestamp)

    best_genome = meta.get("best_planner_genome") if isinstance(meta.get("best_planner_genome"), dict) else {}
    recorded_genes = best_genome.get("genes") or best_genome.get("best_genome") or {}
    if not isinstance(recorded_genes, dict):
        recorded_genes = {}

    config_payload = {
        "vehicle_config": meta.get("vehicle_config") or {},
        "planner_config": meta.get("planner_config") or {},
        "best_planner_genome": best_genome,
    }
    config_json = json.dumps(config_payload)

    if recorded_genes:
        # Recordings from before the path scout existed were driven by the ray scout
        recorded_genes = dict(recorded_genes)
        recorded_genes.setdefault("use_path_scout", config_payload["planner_config"].get("USE_PATH_SCOUT", 0))
    brain = AutonomousBrain(genes=recorded_genes if recorded_genes else None)
    brain.reset((0.0, 0.0, 0.0))

    conn = _create_v2_db(output_db_path, session_id, created_at, start_ts, git_commit, config_json)
    cur = conn.cursor()
    helper = _new_recorder_helper()

    total_frames = 0
    total_driving_seconds = 0.0
    last_sim_time = 0.0
    prev_step_counter: Optional[int] = None
    last_ts = start_ts

    diverged_frames: List[Dict[str, Any]] = []
    max_v_div = 0.0
    max_steer_div = 0.0

    frame_rows: List[Tuple[Any, ...]] = []
    event_rows: List[Tuple[Any, ...]] = []

    try:
        for f in reader.iter_frames():
            frame_id = total_frames + 1
            ts = float(f["timestamp"])
            last_ts = ts
            sim_time = float(f["sim_time"])
            dt = float(f["dt"]) if f["dt"] > 0.0 else (1.0 / 60.0)
            fdict = f["flags_dict"]

            if prev_step_counter is not None and f["step_counter"] > prev_step_counter + 1:
                _reset_brain_idle(brain)
            prev_step_counter = f["step_counter"]

            if fdict["brain_stepped"]:
                imu_yaw = math.radians(f["yaw_deg"]) if fdict["has_imu_yaw"] else None
                replay_v_cmd, replay_steer_rad, brain_telem = brain.step(
                    tof_readings=f["tof_ranges_raw"],
                    v_est=f["v_est"],
                    steer_actual_rad=math.radians(f["steer_actual_deg"]),
                    gyro_z_rad_s=f["gyro_z"],
                    dt=dt,
                    sim_time_s=sim_time,
                    full_telemetry=True,
                    pitch_rad=math.radians(f["pitch_deg"]),
                    roll_rad=math.radians(f["roll_deg"]),
                    imu_yaw_rad=imu_yaw,
                    accel_fwd=f["accel_fwd"],
                    accel_lat=f["accel_lat"],
                    slip_state=f["slip_state"],
                )
                replay_steer_deg = math.degrees(replay_steer_rad)
                dv = abs(float(replay_v_cmd) - float(f["v_cmd"]))
                dsteer = abs(float(replay_steer_deg) - float(f["steer_cmd_deg"]))
                max_v_div = max(max_v_div, dv)
                max_steer_div = max(max_steer_div, dsteer)
                if dv > v_div_thresh_mps or dsteer > steer_div_thresh_deg:
                    diverged_frames.append({
                        "frame_id": frame_id,
                        "step_counter": f["step_counter"],
                        "sim_time": round(sim_time, 3),
                        "pi_v_cmd": round(float(f["v_cmd"]), 3),
                        "replay_v_cmd": round(float(replay_v_cmd), 3),
                        "pi_steer_deg": round(float(f["steer_cmd_deg"]), 2),
                        "replay_steer_deg": round(float(replay_steer_deg), 2),
                    })

                prob_u8 = np.clip(brain.costmap.prob_map * 255.0, 0.0, 255.0).astype(np.uint8)
                haz_u8 = (brain.costmap.hazard_mask > 0).astype(np.uint8)
                telem = dict(brain_telem)
                telem["grid_data"] = _encode_grid_layer(prob_u8)
                telem["hazard_data"] = _encode_grid_layer(haz_u8)
                telem["grid_shape"] = [int(s) for s in brain.costmap.shape]
                telem["grid_bounds"] = [
                    float(brain.costmap.x_min),
                    float(brain.costmap.x_max),
                    float(brain.costmap.y_min),
                    float(brain.costmap.y_max),
                ]
            else:
                _reset_brain_idle(brain)
                telem = {
                    "best_line": [],
                    "candidate_lines": [],
                    "guide_line": [],
                    "corridor_left": [],
                    "corridor_right": [],
                    "targets": [],
                    "gap": [0.0, 0.0, 0.0],
                    "trail": [],
                    "sightlines": [],
                    "shield": {},
                    "grid_shape": [int(s) for s in brain.costmap.shape],
                    "grid_bounds": [
                        float(brain.costmap.x_min),
                        float(brain.costmap.x_max),
                        float(brain.costmap.y_min),
                        float(brain.costmap.y_max),
                    ],
                }

            # Preserve Pi 4's actual recorded outputs, timing, and flags verbatim
            mode = f["mode"]
            v_cmd = float(f["v_cmd"])
            v_tgt = float(f["v_tgt"])
            v_real = float(f["v_est"])
            steer_cmd_deg = float(f["steer_cmd_deg"])
            steer_act_deg = float(f["steer_actual_deg"])

            shield_dict = telem.get("shield") if isinstance(telem.get("shield"), dict) else {}
            if not fdict["brain_stepped"]:
                shield_dict = {
                    "active": fdict["shield_active"],
                    "chosen_id": f["shield_chosen_id"],
                    "chosen_name": f["shield_chosen"],
                    "reverse_suggested": fdict["shield_reverse"],
                }
            else:
                shield_dict = dict(shield_dict)
                shield_dict["active"] = fdict["shield_active"]
                shield_dict["chosen_id"] = f["shield_chosen_id"]
                shield_dict["chosen_name"] = f["shield_chosen"]
                shield_dict["reverse_suggested"] = fdict["shield_reverse"]

            flags_payload = {
                "override_active": fdict["override_active"],
                "fake_data": fdict["fake_data"],
                "imu_online": fdict["imu_online"],
                "stm32_front": fdict["stm32_front"],
                "stm32_rear": fdict["stm32_rear"],
                "planner_running": fdict["planner_running"],
            }

            telem["time_step"] = f["step_counter"]
            telem["timestamp"] = ts
            telem["sim_time"] = round(sim_time, 3)
            telem["mode"] = mode
            telem["recovery_state"] = f["recovery_state"]
            telem["status"] = telem.get("status") or ("STOPPED" if not fdict["planner_running"] else "OK")
            telem["planner_running"] = fdict["planner_running"]
            telem["v_cmd"] = round(v_cmd, 3)
            telem["v_tgt"] = round(v_tgt, 3)
            telem["v_real"] = round(v_real, 3)
            telem["v_est"] = round(v_real, 3)
            telem["steer_cmd_deg"] = round(steer_cmd_deg, 2)
            telem["steer_deg"] = round(steer_cmd_deg, 2)
            telem["steer_actual_deg"] = round(steer_act_deg, 2)
            telem["rpms_cmd"] = f["rpms_cmd"]
            telem["rpms_act"] = f["rpms_act"]
            telem["yaw_deg"] = round(f["yaw_deg"], 2)
            telem["pitch_deg"] = round(f["pitch_deg"], 2)
            telem["roll_deg"] = round(f["roll_deg"], 2)
            telem["gyro_z"] = round(f["gyro_z"], 3)
            telem["accel_fwd"] = round(f["accel_fwd"], 3)
            telem["accel_lat"] = round(f["accel_lat"], 3)
            telem["slip_state"] = f["slip_state"]
            telem["slip_ratio"] = round(f["slip_ratio"], 3)
            for _k in ("slip_diff_err", "slip_axle_disc", "slip_accel_mismatch"):
                if f.get(_k) is not None:  # .flog v2 only
                    telem[_k] = f[_k]
            telem["servo_pulse_us"] = f["servo_pulse_us"]
            telem["winner_id"] = f["winner_id"]
            telem["osqp_iters"] = f["osqp_iters"]
            telem["osqp_iters_alt"] = f["osqp_iters_alt"]
            telem["iters_prim"] = f["osqp_iters"]
            telem["iters_alt"] = f["osqp_iters_alt"]
            telem["step_ms"] = round(f["step_ms"], 2)
            telem["plan_ms"] = round(f["plan_ms"], 2)
            telem["map_ms"] = round(f["map_ms"], 2)
            telem["scout_ms"] = round(f["scout_ms"], 2)
            telem["is_wrong_way"] = fdict["is_wrong_way"]
            telem["is_on_ramp"] = fdict["is_on_ramp"]
            telem["pose"] = f["pose"]
            telem["shield"] = shield_dict
            telem["flags"] = flags_payload
            telem["mcu_main_connected"] = fdict["mcu_main_connected"]
            telem["mcu_tof_connected"] = fdict["mcu_tof_connected"]
            telem["tof_front_ok"] = fdict["tof_front_ok"]
            telem["tof_ranges_raw"] = f["tof_ranges_raw"]
            telem["tof_ranges"] = f["tof_ranges_raw"]
            telem["tof_target0_mm"] = f["tof_mm"]
            telem["tof_target0_status"] = f["tof_target0_status"]
            f_tof_min = _extract_f_tof_min(telem)
            telem["f_tof"] = round(f_tof_min, 3)

            dt_drv = 1.0 / 60.0
            if last_sim_time > 0.0 and sim_time > last_sim_time:
                dt_drv = min(0.1, sim_time - last_sim_time)
            last_sim_time = sim_time

            is_driving = 1 if ((abs(v_cmd) > 0.05 or abs(v_real) > 0.05) and (mode not in ("WARMUP", "IDLE", "PAUSED"))) else 0
            if is_driving:
                total_driving_seconds += dt_drv

            shield_active = 1 if (shield_dict.get("active") or shield_dict.get("reverse_suggested")) else 0
            is_on_ramp = 1 if fdict["is_on_ramp"] else 0
            is_wrong_way = 1 if fdict["is_wrong_way"] else 0
            anomaly_flags = helper.detect_anomalies(telem)

            raw_bytes = json.dumps(telem, separators=(",", ":")).encode("utf-8")
            compressed_payload = zlib.compress(raw_bytes, level=1)

            fl_cmd, fr_cmd, rl_cmd, rr_cmd = (f["rpms_cmd"] + [0.0] * 4)[:4]
            fl_act, fr_act, rl_act, rr_act = (f["rpms_act"] + [0.0] * 4)[:4]

            frame_rows.append((
                frame_id, ts, sim_time, total_driving_seconds, is_driving, mode,
                v_cmd, v_real, steer_cmd_deg, steer_act_deg,
                fl_cmd, fr_cmd, rl_cmd, rr_cmd,
                fl_act, fr_act, rl_act, rr_act,
                f["yaw_deg"], f["pitch_deg"], f["roll_deg"], f["gyro_z"], f["accel_fwd"], f["accel_lat"],
                f["slip_state"], f["slip_ratio"], f["plan_ms"], f["map_ms"], f["osqp_iters"], f_tof_min,
                anomaly_flags, compressed_payload,
                v_tgt, f["step_ms"], f["scout_ms"], f["servo_pulse_us"], telem["status"],
                shield_active, is_on_ramp, is_wrong_way,
            ))
            event_rows.extend(
                helper._collect_frame_events(
                    frame_id, ts, sim_time, mode, telem, shield_dict,
                    shield_active, is_on_ramp, is_wrong_way,
                )
            )
            total_frames += 1

            if len(frame_rows) >= batch_size:
                _flush_sqlite_batch(cur, conn, frame_rows, event_rows)

        if frame_rows or event_rows:
            _flush_sqlite_batch(cur, conn, frame_rows, event_rows)

        notes = (
            f"Reconstructed from {os.path.basename(flog_path)} "
            f"(truncated_tail_bytes={reader.truncated_tail_bytes}, "
            f"diverged_frames={len(diverged_frames)})"
        )
        cur.execute(
            """
            UPDATE session_info
            SET end_timestamp = ?, total_frames = ?, driving_seconds = ?, notes = ?
            WHERE session_id = ?;
            """,
            (last_ts, total_frames, round(total_driving_seconds, 2), notes, session_id),
        )
        conn.commit()
    finally:
        conn.close()

    elapsed_s = time.perf_counter() - t0
    return {
        "flog_path": flog_path,
        "db_path": output_db_path,
        "session_id": session_id,
        "total_frames": total_frames,
        "driving_seconds": round(total_driving_seconds, 2),
        "truncated_tail_bytes": reader.truncated_tail_bytes,
        "corrupt_skips": reader.corrupt_skips,
        "diverged_frames_count": len(diverged_frames),
        "max_v_divergence_mps": round(max_v_div, 4),
        "max_steer_divergence_deg": round(max_steer_div, 3),
        "diverged_samples": diverged_frames[:20],
        "elapsed_s": round(elapsed_s, 3),
        "replay_fps": round(total_frames / max(1e-6, elapsed_s), 1),
    }


def _flush_sqlite_batch(
    cur: sqlite3.Cursor,
    conn: sqlite3.Connection,
    frame_rows: List[Tuple[Any, ...]],
    event_rows: List[Tuple[Any, ...]],
) -> None:
    if frame_rows:
        cur.executemany(
            """
            INSERT INTO frames (
                frame_id, timestamp, sim_time, driving_time, is_driving, mode,
                v_cmd, v_real, steer_cmd_deg, steer_actual_deg,
                fl_rpm_cmd, fr_rpm_cmd, rl_rpm_cmd, rr_rpm_cmd,
                fl_rpm_act, fr_rpm_act, rl_rpm_act, rr_rpm_act,
                yaw_deg, pitch_deg, roll_deg, gyro_z, accel_fwd, accel_lat,
                slip_state, slip_ratio, plan_ms, map_ms, osqp_iters, f_tof_min,
                anomaly_flags, payload_compressed,
                v_tgt, step_ms, scout_ms, servo_pulse_us, status,
                shield_active, is_on_ramp, is_wrong_way
            ) VALUES (
                ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?,
                ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?,
                ?, ?, ?, ?, ?, ?, ?, ?
            );
            """,
            frame_rows,
        )
        frame_rows.clear()
    if event_rows:
        cur.executemany(
            """
            INSERT INTO events (
                frame_id, timestamp, sim_time, event_type, severity, label, details_json
            ) VALUES (?, ?, ?, ?, ?, ?, ?);
            """,
            event_rows,
        )
        event_rows.clear()
    conn.commit()


def main() -> None:
    parser = argparse.ArgumentParser(description="Reconstruct full v2 SQLite .db from a Pi 4 .flog recording")
    parser.add_argument("flog_path", help="Path to input .flog file")
    parser.add_argument("--out", "-o", default=None, help="Output .db path (default: <flog_stem>.db)")
    parser.add_argument("--v-thresh", type=float, default=0.05, help="Velocity divergence threshold (m/s)")
    parser.add_argument("--steer-thresh", type=float, default=0.5, help="Steering divergence threshold (deg)")
    parser.add_argument("--json", action="store_true", help="Print JSON summary")
    args = parser.parse_args()

    summary = reconstruct_flog_to_db(
        args.flog_path,
        output_db_path=args.out,
        v_div_thresh_mps=args.v_thresh,
        steer_div_thresh_deg=args.steer_thresh,
    )

    if args.json:
        print(json.dumps(summary, indent=2))
        return

    print(f"Reconstructed {summary['total_frames']} frames in {summary['elapsed_s']:.2f}s ({summary['replay_fps']:.1f} fps)")
    print(f"  Output DB           : {summary['db_path']}")
    print(f"  Truncated tail bytes: {summary['truncated_tail_bytes']} (corrupt skips: {summary['corrupt_skips']})")
    print(
        f"  Command divergences : {summary['diverged_frames_count']} "
        f"(max dv={summary['max_v_divergence_mps']:.3f} m/s, max dsteer={summary['max_steer_divergence_deg']:.2f} deg)"
    )
    if summary["diverged_samples"]:
        print("  First diverged frames:", summary["diverged_samples"][:5])


if __name__ == "__main__":
    main()
