"""
================================================================================
  FOLKRACE AI FLIGHT DEBUGGING & ANALYSIS ENGINE
================================================================================
  Offline telemetry ingestion, diagnostic auditing, incident episode clustering,
  ASCII top-down ToF/MPC radar rendering, A/B run comparison, and ML/AI export.

  Backward-compatible with both v1 (32-col frames) and v2 (40-col + events/labels)
  SQLite flight databases produced by 2_pi4/debug_recorder.py.
================================================================================
"""

from __future__ import annotations

import os
import sys
import csv
import json
import math
import zlib
import sqlite3
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

TOOLS_DIR = Path(__file__).resolve().parent
ROOT_DIR = TOOLS_DIR.parent
PI4_DIR = ROOT_DIR / "2_pi4"
DOWNLOADS_DIR = Path.home() / "Downloads"
RECORDINGS_DIR = ROOT_DIR / "data" / "recordings"
AI_EXPORTS_DIR = ROOT_DIR / "data" / "ai_exports"

for _dir in (ROOT_DIR, PI4_DIR):
    if str(_dir) not in sys.path:
        sys.path.insert(0, str(_dir))

from brain.planner_config import TOF_MAX_RANGE_M  # noqa: E402
from brain.vehicle_params import MAX_STEERING_RAD  # noqa: E402

from debug_recorder import (  # noqa: E402
    AnomalyFlag,
    TelemetryLogReader,
    _classify_log_severity,
    _decode_anomaly_flags,
    _extract_f_tof_min,
    _open_sqlite_ro,
    add_label,
    race_summary,
)
from flog_logger import get_flog_frame_count  # noqa: E402

# Exact 16-channel cross-eyed VL53L8CX mounting geometry from brain/tof_gap_scout.py
# Format: (sensor_name, mount_x_m, mount_y_m, heading_rad)  [+X right, +Y forward]
FRONT_TOF_SENSOR_RIG: List[Tuple[str, float, float, float]] = [
    ("tof_front_left_4.1deg",   -0.058, 0.092, 1.6821),
    ("tof_front_left_15.4deg",  -0.058, 0.092, 1.4857),
    ("tof_front_left_26.6deg",  -0.058, 0.092, 1.2894),
    ("tof_front_left_37.9deg",  -0.058, 0.092, 1.0930),
    ("tof_front_left_49.1deg",  -0.057, 0.090, 0.8967),
    ("tof_front_left_60.4deg",  -0.057, 0.090, 0.7003),
    ("tof_front_left_71.6deg",  -0.057, 0.090, 0.5040),
    ("tof_front_left_82.9deg",  -0.057, 0.090, 0.3076),
    ("tof_front_right_4.1deg",   0.058, 0.092, 1.4595),
    ("tof_front_right_15.4deg",  0.058, 0.092, 1.6559),
    ("tof_front_right_26.6deg",  0.058, 0.092, 1.8522),
    ("tof_front_right_37.9deg",  0.058, 0.092, 2.0486),
    ("tof_front_right_49.1deg",  0.057, 0.090, 2.2449),
    ("tof_front_right_60.4deg",  0.057, 0.090, 2.4413),
    ("tof_front_right_71.6deg",  0.057, 0.090, 2.6376),
    ("tof_front_right_82.9deg",  0.057, 0.090, 2.8340),
]

TOF_SENSOR_NAMES = [s[0] for s in FRONT_TOF_SENSOR_RIG]
_SEVERITY_RANK = {"CRITICAL": 0, "WARN": 1, "INFO": 2}
_EMERGENCY_KEYWORDS = ("PIVOT", "REVERSE", "DECEL", "STUCK", "EMERGENCY")
_IDLE_MODES = ("STOPPED", "STANDBY", "OFFLINE", "IDLE", "WARMUP", "PAUSED")
# How far below the planner limit a value still counts as saturated
_TOF_SAT_MARGIN_M = 0.01
_STEER_SAT_MARGIN_DEG = 1.0


def _safe_float(val: Any, default: float = 0.0) -> float:
    if val is None:
        return default
    try:
        f = float(val)
        return f if math.isfinite(f) else default
    except (TypeError, ValueError):
        return default


def _safe_int(val: Any, default: int = 0) -> int:
    if val is None:
        return default
    try:
        return int(val)
    except (TypeError, ValueError):
        return default


def _percentile_summary(arr: np.ndarray) -> Dict[str, float]:
    """Computes compact min/mean/p95/max summary for finite values."""
    if arr.size == 0:
        return {"min": 0.0, "mean": 0.0, "p95": 0.0, "max": 0.0}
    finite = arr[np.isfinite(arr)]
    if finite.size == 0:
        return {"min": 0.0, "mean": 0.0, "p95": 0.0, "max": 0.0}
    return {
        "min": round(float(np.min(finite)), 3),
        "mean": round(float(np.mean(finite)), 3),
        "p95": round(float(np.percentile(finite, 95)), 3),
        "max": round(float(np.max(finite)), 3),
    }


def _count_contiguous_clusters(frame_ids: Sequence[int], max_gap: int = 12) -> int:
    if not frame_ids:
        return 0
    clusters = 1
    prev = frame_ids[0]
    for fid in frame_ids[1:]:
        if fid - prev > max_gap + 1:
            clusters += 1
        prev = fid
    return clusters


# Cached .db paths already rebuilt in this process (a CLI --rebuild rebuilds each once, then reuses it).
_REBUILT_THIS_RUN: set = set()


def reconstructed_db_path(flog_path: str | Path) -> Path:
    """Cache location of the .db reconstructed from a .flog (shared with the Pi 4 Debug Studio replay)."""
    return RECORDINGS_DIR / (Path(flog_path).stem + ".db")


def _preserve_labels(db_path: Path) -> List[Tuple[Any, ...]]:
    """Reads user/AI frame-range labels out of an existing .db so a rebuild does not lose them."""
    if not db_path.exists():
        return []
    try:
        conn = sqlite3.connect(str(db_path))
        try:
            return conn.execute(
                "SELECT start_frame, end_frame, tag, note, author, created_at FROM labels ORDER BY label_id;"
            ).fetchall()
        finally:
            conn.close()
    except Exception:
        return []


def ensure_db_for_recording(path: str | Path, rebuild: bool = False, current_code: bool = False) -> Path:
    """
    Returns a SQLite .db path for any recording. A .db is returned unchanged. A binary
    .flog is replayed through AutonomousBrain (tools/reconstruct_flight.py) into
    data/recordings/<stem>.db; an existing .db at least as new as the .flog is reused
    unless rebuild=True (rebuilds keep labels). The replay runs the recorded code snapshot;
    current_code=True replays today's brain/ instead. Progress goes to stderr to keep --json clean.
    """
    p = Path(path)
    if p.suffix.lower() != ".flog":
        return p
    if not p.exists():
        raise FileNotFoundError(f"Flight recording not found: {p}")

    out_db = reconstructed_db_path(p)
    key = str(out_db.resolve())
    fresh = out_db.exists() and out_db.stat().st_mtime >= p.stat().st_mtime
    if fresh and not (rebuild and key not in _REBUILT_THIS_RUN):
        return out_db

    if str(TOOLS_DIR) not in sys.path:
        sys.path.insert(0, str(TOOLS_DIR))
    from reconstruct_flight import reconstruct_flog_to_db  # lazy: imports the full planner stack

    labels = _preserve_labels(out_db)
    print(f"[flog] Reconstructing {p.name} -> {out_db} (replays the planner over every frame)...", file=sys.stderr)
    out_db.parent.mkdir(parents=True, exist_ok=True)
    summary = reconstruct_flog_to_db(str(p), str(out_db), current_code=current_code)
    _REBUILT_THIS_RUN.add(key)
    print(
        f"[flog] {summary['total_frames']} frames in {summary['elapsed_s']:.1f}s | "
        f"truncated_tail_bytes={summary['truncated_tail_bytes']} corrupt_skips={summary['corrupt_skips']} | "
        f"Pi-vs-replay command divergences={summary['diverged_frames_count']}",
        file=sys.stderr,
    )
    print(f"[flog] Replayed with {summary['code']}", file=sys.stderr)
    if summary["pi_files_mismatched"]:
        print(f"[flog] WARNING: these differed on the Pi from the snapshot: "
              f"{', '.join(summary['pi_files_mismatched'])}", file=sys.stderr)
    if labels:
        conn = sqlite3.connect(str(out_db))
        try:
            conn.executemany(
                "INSERT INTO labels (start_frame, end_frame, tag, note, author, created_at) VALUES (?, ?, ?, ?, ?, ?);",
                labels,
            )
            conn.commit()
        finally:
            conn.close()
    return out_db


def list_recordings(
    directories: Sequence[Path] = (DOWNLOADS_DIR, RECORDINGS_DIR),
    include_counts: bool = True,
) -> List[Dict[str, Any]]:
    """
    Lists local recordings (.flog and .db) across Downloads and data/recordings/, newest first.
    A .db that was reconstructed from a listed .flog is hidden: the .flog entry stands for both.
    """
    seen = set()
    candidates: List[Path] = []
    for d in directories:
        if not d.exists():
            continue
        for p in list(d.glob("*.db")) + list(d.glob("*.flog")):
            rp = p.resolve()
            if rp not in seen:
                seen.add(rp)
                candidates.append(p)
    # The same .flog copied into both folders is one recording (keep the first folder's copy).
    flog_keys = set()
    deduped: List[Path] = []
    for p in candidates:
        if p.suffix.lower() == ".flog":
            key = (p.name, p.stat().st_size)
            if key in flog_keys:
                continue
            flog_keys.add(key)
        deduped.append(p)
    candidates = deduped
    flog_stems = {p.stem for p in candidates if p.suffix.lower() == ".flog"}
    candidates = [p for p in candidates if p.suffix.lower() == ".flog" or p.stem not in flog_stems]
    candidates.sort(key=lambda p: p.stat().st_mtime, reverse=True)

    results: List[Dict[str, Any]] = []
    for idx, p in enumerate(candidates, 1):
        st = p.stat()
        is_flog = p.suffix.lower() == ".flog"
        source = "Downloads" if p.parent.resolve() == DOWNLOADS_DIR.resolve() else "data/recordings"
        entry: Dict[str, Any] = {
            "index": idx,
            "path": str(p),
            "name": p.name,
            "source": source,
            "kind": "flog" if is_flog else "db",
            "size_mb": round(st.st_size / (1024 * 1024), 2),
            "mtime": st.st_mtime,
            "schema_version": 1,
            "reconstructed": not is_flog,
            "total_frames": 0,
            "driving_seconds": 0.0,
            "anomalies_count": 0,
            "anomaly_clusters": 0,
        }
        db_p = p
        if is_flog:
            cache = reconstructed_db_path(p)
            entry["reconstructed"] = cache.exists() and cache.stat().st_mtime >= st.st_mtime
            entry["total_frames"] = get_flog_frame_count(str(p))
            db_p = cache
        if include_counts and entry["reconstructed"]:
            try:
                reader = TelemetryLogReader(str(db_p))
                summary = reader.get_summary()
                entry["schema_version"] = summary.get("schema_version", 1)
                entry["total_frames"] = summary.get("total_frames", 0)
                entry["driving_seconds"] = summary.get("driving_seconds", 0.0)
                entry["anomalies_count"] = summary.get("anomalies_count", 0)
                reader.close()

                conn = _open_sqlite_ro(str(db_p))
                anom_ids = [
                    r[0] for r in conn.execute(
                        "SELECT frame_id FROM frames WHERE anomaly_flags > 0 ORDER BY frame_id ASC;"
                    ).fetchall()
                ]
                conn.close()
                entry["anomaly_clusters"] = _count_contiguous_clusters(anom_ids, max_gap=12)
            except Exception:
                pass
        results.append(entry)
    return results


def resolve_db_path(spec: Optional[str], rebuild: bool = False, current_code: bool = False) -> Path:
    """
    Resolves a recording from explicit path, 'latest', None, or 1-based index into a SQLite .db path.
    A .flog (by path, name, index or 'latest') is reconstructed to a cached .db on first use.
    """
    if spec is None or str(spec).strip().lower() in ("", "latest"):
        recs = list_recordings(include_counts=False)
        if not recs:
            raise FileNotFoundError(
                f"No .flog/.db recordings found in {DOWNLOADS_DIR} or {RECORDINGS_DIR}."
            )
        return ensure_db_for_recording(recs[0]["path"], rebuild, current_code)

    s = str(spec).strip()
    if s.isdigit():
        recs = list_recordings(include_counts=False)
        idx = int(s) - 1
        if 0 <= idx < len(recs):
            return ensure_db_for_recording(recs[idx]["path"], rebuild, current_code)
        raise FileNotFoundError(f"Recording index {s} out of range (1..{len(recs)}).")

    p = Path(s)
    if p.exists():
        return ensure_db_for_recording(p, rebuild, current_code)
    for d in (RECORDINGS_DIR, DOWNLOADS_DIR):
        cand = d / s
        if cand.exists():
            return ensure_db_for_recording(cand, rebuild, current_code)
    raise FileNotFoundError(f"Recording not found: {spec}")


class FlightSession:
    """
    Loads a v1 or v2 SQLite flight recording into normalized frames and typed NumPy arrays
    for fast diagnostics, incident clustering, visualization, comparison, and export.
    """

    def __init__(self, db_path: str | Path):
        # A .flog is transparently replayed into its cached .db first.
        self.source_path = str(db_path)
        self.db_path = str(ensure_db_for_recording(db_path))
        if not os.path.exists(self.db_path):
            raise FileNotFoundError(f"Flight database not found: {self.db_path}")

        reader = TelemetryLogReader(self.db_path)
        self.session_info = reader.get_session_info()
        self.summary_raw = reader.get_summary()
        self.labels = reader.get_labels()
        self.raw_events = reader.get_events(limit=5000)
        reader.close()

        self.schema_version = int(self.session_info.get("schema_version") or 1)
        self.git_commit = str(self.session_info.get("git_commit") or "")
        self.config = self.session_info.get("config") or {}
        self.tof_sat_m = self._recorded_limit("TOF_MAX_RANGE_M", TOF_MAX_RANGE_M) - _TOF_SAT_MARGIN_M
        self.steer_sat_deg = (
            math.degrees(self._recorded_limit("MAX_STEERING_RAD", MAX_STEERING_RAD)) - _STEER_SAT_MARGIN_DEG
        )

        self.frames: List[Dict[str, Any]] = []
        self.frame_index_by_id: Dict[int, int] = {}
        self.mode_transitions: List[Dict[str, Any]] = []
        self.mcu_logs: List[Dict[str, Any]] = []
        self.mcu_400hz: List[Dict[str, Any]] = []
        self.n_mcu_400hz: int = 0

        self._load_frames()
        self._load_mcu_400hz()
        self._build_arrays()
        self._build_timelines()

    def _recorded_limit(self, name: str, current: float) -> float:
        """A planner limit as the recording was driven; today's value if the recording did not store it."""
        recorded = self.config.get("planner_config") or {}
        return _safe_float(recorded.get(name), current)

    def _load_frames(self):
        conn = _open_sqlite_ro(self.db_path)
        try:
            cur = conn.cursor()
            cols = [r[1] for r in cur.execute("PRAGMA table_info(frames);").fetchall()]
            col_set = set(cols)
            base_cols = [
                "frame_id", "timestamp", "sim_time", "driving_time", "is_driving", "mode",
                "v_cmd", "v_real", "steer_cmd_deg", "steer_actual_deg",
                "fl_rpm_cmd", "fr_rpm_cmd", "rl_rpm_cmd", "rr_rpm_cmd",
                "fl_rpm_act", "fr_rpm_act", "rl_rpm_act", "rr_rpm_act",
                "yaw_deg", "pitch_deg", "roll_deg", "gyro_z", "accel_fwd", "accel_lat",
                "slip_state", "slip_ratio", "plan_ms", "map_ms", "osqp_iters",
                "f_tof_min", "anomaly_flags", "payload_compressed",
            ]
            v2_cols = [
                "v_tgt", "step_ms", "scout_ms", "servo_pulse_us", "status",
                "shield_active", "is_on_ramp", "is_wrong_way",
            ]
            select_cols = [c for c in base_cols + v2_cols if c in col_set]
            cur.execute(f"SELECT {', '.join(select_cols)} FROM frames ORDER BY frame_id ASC;")
            rows = cur.fetchall()
        finally:
            conn.close()

        for row in rows:
            rec = dict(zip(select_cols, row))
            blob = rec.pop("payload_compressed", None)
            payload: Dict[str, Any] = {}
            if blob:
                try:
                    payload = json.loads(zlib.decompress(blob).decode("utf-8"))
                except Exception:
                    payload = {}

            fid = _safe_int(rec.get("frame_id"))
            mode = str(rec.get("mode") or payload.get("mode") or "UNKNOWN")
            flags_dict = payload.get("flags") if isinstance(payload.get("flags"), dict) else {}
            shield_dict = payload.get("shield") if isinstance(payload.get("shield"), dict) else {}

            tof_raw = payload.get("tof_ranges_raw")
            if not isinstance(tof_raw, list) or len(tof_raw) == 0:
                tof_raw = [0.0] * 16
            tof_clean = payload.get("tof_ranges")
            if not isinstance(tof_clean, list) or len(tof_clean) == 0:
                tof_clean = tof_raw

            tof_raw_16 = [_safe_float(x, 0.0) for x in (tof_raw + [0.0] * 16)[:16]]
            tof_clean_16 = [_safe_float(x, 0.0) for x in (tof_clean + [0.0] * 16)[:16]]

            # Reconstruct f_tof_min accurately even if v1 recorded default 1.0 when f_tof was absent
            f_tof_min = _extract_f_tof_min(payload) if payload else _safe_float(rec.get("f_tof_min"), 1.0)
            if payload.get("f_tof") is None and payload.get("f_tof_raw") is None and rec.get("f_tof_min") is not None:
                db_ftof = _safe_float(rec.get("f_tof_min"), 1.0)
                if db_ftof < f_tof_min and db_ftof > 0.001:
                    f_tof_min = db_ftof

            v_cmd = _safe_float(rec.get("v_cmd"), _safe_float(payload.get("v_cmd")))
            v_real = _safe_float(rec.get("v_real"), _safe_float(payload.get("v_real", payload.get("v_est"))))
            v_tgt = _safe_float(
                rec.get("v_tgt") if "v_tgt" in rec else payload.get("v_tgt"),
                v_cmd,
            )

            shield_active = bool(
                rec["shield_active"]
                if "shield_active" in rec and rec["shield_active"] is not None
                else (shield_dict.get("active") or shield_dict.get("reverse_suggested"))
            )
            is_on_ramp = bool(
                rec["is_on_ramp"]
                if "is_on_ramp" in rec and rec["is_on_ramp"] is not None
                else payload.get("is_on_ramp")
            )
            is_wrong_way = bool(
                rec["is_wrong_way"]
                if "is_wrong_way" in rec and rec["is_wrong_way"] is not None
                else payload.get("is_wrong_way")
            )

            mcu_main_conn = payload.get("mcu_main_connected")
            mcu_tof_conn = payload.get("mcu_tof_connected")
            stm32_front = flags_dict.get("stm32_front")
            stm32_rear = flags_dict.get("stm32_rear")
            imu_online = flags_dict.get("imu_online")
            override_active = bool(flags_dict.get("override_active", False))
            fake_data = bool(flags_dict.get("fake_data", False))
            planner_running = bool(
                payload.get("planner_running")
                if "planner_running" in payload
                else flags_dict.get("planner_running", mode not in ("STOPPED", "STANDBY", "OFFLINE"))
            )

            raw_flags = _safe_int(rec.get("anomaly_flags"))
            eff_flags = raw_flags
            if shield_active:
                eff_flags |= AnomalyFlag.SHIELD
            if is_wrong_way:
                eff_flags |= AnomalyFlag.WRONG_WAY
            if (
                planner_running or mode not in _IDLE_MODES
            ) and (
                mcu_main_conn is False
                or mcu_tof_conn is False
                or stm32_front is False
                or stm32_rear is False
                or imu_online is False
            ):
                eff_flags |= AnomalyFlag.LINK_DROP
            if (
                mode not in ("STOPPED", "STANDBY", "OFFLINE")
                and mcu_tof_conn is not False
                and 0.001 < f_tof_min < 0.12
            ):
                eff_flags |= AnomalyFlag.PROXIMITY

            plan_ms = _safe_float(rec.get("plan_ms"), _safe_float(payload.get("plan_ms")))
            step_ms = _safe_float(rec.get("step_ms") if "step_ms" in rec else payload.get("step_ms"))
            if plan_ms > 16.6 or step_ms > 16.6:
                eff_flags |= AnomalyFlag.LATENCY_SPIKE

            frame_entry: Dict[str, Any] = {
                "frame_id": fid,
                "timestamp": _safe_float(rec.get("timestamp")),
                "sim_time": _safe_float(rec.get("sim_time")),
                "driving_time": _safe_float(rec.get("driving_time")),
                "is_driving": int(_safe_int(rec.get("is_driving"))),
                "mode": mode,
                "status": str(rec.get("status") if "status" in rec and rec["status"] is not None else (payload.get("status") or "")),
                "planner_running": planner_running,
                "v_cmd": v_cmd,
                "v_tgt": v_tgt,
                "v_real": v_real,
                "steer_cmd_deg": _safe_float(rec.get("steer_cmd_deg")),
                "steer_actual_deg": _safe_float(rec.get("steer_actual_deg")),
                "fl_rpm_cmd": _safe_float(rec.get("fl_rpm_cmd")),
                "fr_rpm_cmd": _safe_float(rec.get("fr_rpm_cmd")),
                "rl_rpm_cmd": _safe_float(rec.get("rl_rpm_cmd")),
                "rr_rpm_cmd": _safe_float(rec.get("rr_rpm_cmd")),
                "fl_rpm_act": _safe_float(rec.get("fl_rpm_act")),
                "fr_rpm_act": _safe_float(rec.get("fr_rpm_act")),
                "rl_rpm_act": _safe_float(rec.get("rl_rpm_act")),
                "rr_rpm_act": _safe_float(rec.get("rr_rpm_act")),
                "yaw_deg": _safe_float(rec.get("yaw_deg")),
                "pitch_deg": _safe_float(rec.get("pitch_deg")),
                "roll_deg": _safe_float(rec.get("roll_deg")),
                "gyro_z": _safe_float(rec.get("gyro_z")),
                "accel_fwd": _safe_float(rec.get("accel_fwd")),
                "accel_lat": _safe_float(rec.get("accel_lat")),
                "slip_state": str(rec.get("slip_state") or "NORMAL"),
                "slip_ratio": _safe_float(rec.get("slip_ratio")),
                # Raw slip_ratio inputs (.flog v2 recordings only; NaN when not recorded)
                "slip_diff_err": _safe_float(payload.get("slip_diff_err"), float("nan")),
                "slip_axle_disc": _safe_float(payload.get("slip_axle_disc"), float("nan")),
                "slip_accel_mismatch": _safe_float(payload.get("slip_accel_mismatch"), float("nan")),
                "plan_ms": plan_ms,
                "step_ms": step_ms,
                "map_ms": _safe_float(rec.get("map_ms")),
                "scout_ms": _safe_float(rec.get("scout_ms") if "scout_ms" in rec else payload.get("scout_ms")),
                "opt_prim_ms": _safe_float(payload.get("opt_prim_ms")),
                "opt_alt_ms": _safe_float(payload.get("opt_alt_ms")),
                "osqp_iters": _safe_int(rec.get("osqp_iters")),
                "servo_pulse_us": _safe_int(
                    rec.get("servo_pulse_us") if "servo_pulse_us" in rec else payload.get("servo_pulse_us"),
                    1510,
                ),
                "f_tof_min": f_tof_min,
                "raw_anomaly_flags": raw_flags,
                "anomaly_flags": eff_flags,
                "anomaly_reasons": _decode_anomaly_flags(eff_flags),
                "shield_active": shield_active,
                "shield_chosen": str(shield_dict.get("chosen_name") or ""),
                "shield_reverse": bool(shield_dict.get("reverse_suggested", False)),
                "is_on_ramp": is_on_ramp,
                "is_wrong_way": is_wrong_way,
                "recovery_state": str(payload.get("recovery_state") or ""),
                "mcu_main_connected": True if mcu_main_conn is None else bool(mcu_main_conn),
                "mcu_tof_connected": True if mcu_tof_conn is None else bool(mcu_tof_conn),
                "stm32_front": True if stm32_front is None else bool(stm32_front),
                "stm32_rear": True if stm32_rear is None else bool(stm32_rear),
                "imu_online": True if imu_online is None else bool(imu_online),
                "override_active": override_active,
                "fake_data": fake_data,
                "tof_ranges": tof_clean_16,
                "tof_ranges_raw": tof_raw_16,
                "gap": payload.get("gap") if isinstance(payload.get("gap"), list) else [],
                "pose": payload.get("pose") if isinstance(payload.get("pose"), list) else [],
                "best_line": payload.get("best_line") if isinstance(payload.get("best_line"), list) else [],
                "corridor_left": payload.get("corridor_left") if isinstance(payload.get("corridor_left"), list) else [],
                "corridor_right": payload.get("corridor_right") if isinstance(payload.get("corridor_right"), list) else [],
                "targets": payload.get("targets") if isinstance(payload.get("targets"), list) else [],
                "payload": payload,
                **race_summary(payload),
            }
            self.frame_index_by_id[fid] = len(self.frames)
            self.frames.append(frame_entry)

    def _load_mcu_400hz(self):
        """Loads optional high-rate 400 Hz MCU tick rows from the mcu_400hz table."""
        conn = _open_sqlite_ro(self.db_path)
        try:
            cur = conn.cursor()
            exists = cur.execute(
                "SELECT 1 FROM sqlite_master WHERE type='table' AND name='mcu_400hz' LIMIT 1;"
            ).fetchone()
            if not exists:
                self.mcu_400hz = []
                self.n_mcu_400hz = 0
                return
            rows = cur.execute(
                """
                SELECT sample_id, frame_id, step_counter, timestamp, sim_time, mcu_ts_us,
                       driver_steer_deg, steer_actual_deg, delta_gyro_deg,
                       gyro_z, omega_ref, v_cmd, v_est,
                       fl_rpm, fr_rpm, rl_rpm, rr_rpm, slip_state, flags
                FROM mcu_400hz
                ORDER BY sample_id ASC;
                """
            ).fetchall()
        finally:
            conn.close()

        self.mcu_400hz = [
            {
                "sample_id": int(r[0]),
                "frame_id": int(r[1]),
                "step_counter": int(r[2]),
                "timestamp": float(r[3]),
                "sim_time": float(r[4]),
                "mcu_ts_us": int(r[5]),
                "driver_steer_deg": float(r[6]),
                "steer_actual_deg": float(r[7]),
                "delta_gyro_deg": float(r[8]),
                "gyro_z": float(r[9]),
                "omega_ref": float(r[10]),
                "v_cmd": float(r[11]),
                "v_est": float(r[12]),
                "fl_rpm": int(r[13]),
                "fr_rpm": int(r[14]),
                "rl_rpm": int(r[15]),
                "rr_rpm": int(r[16]),
                "slip_state": str(r[17]),
                "flags": int(r[18]),
            }
            for r in rows
        ]
        self.n_mcu_400hz = len(self.mcu_400hz)

    def _build_arrays(self):
        n = len(self.frames)
        self.n_frames = n
        if n == 0:
            self.frame_ids = np.zeros(0, dtype=np.int64)
            self.timestamps = np.zeros(0, dtype=np.float64)
            self.sim_times = np.zeros(0, dtype=np.float64)
            self.is_driving = np.zeros(0, dtype=np.int8)
            self.v_cmd = np.zeros(0, dtype=np.float64)
            self.v_tgt = np.zeros(0, dtype=np.float64)
            self.v_real = np.zeros(0, dtype=np.float64)
            self.steer_cmd = np.zeros(0, dtype=np.float64)
            self.steer_act = np.zeros(0, dtype=np.float64)
            self.rpms_cmd = np.zeros((0, 4), dtype=np.float64)
            self.rpms_act = np.zeros((0, 4), dtype=np.float64)
            self.pitch_deg = np.zeros(0, dtype=np.float64)
            self.roll_deg = np.zeros(0, dtype=np.float64)
            self.gyro_z = np.zeros(0, dtype=np.float64)
            self.accel_fwd = np.zeros(0, dtype=np.float64)
            self.accel_lat = np.zeros(0, dtype=np.float64)
            self.slip_ratio = np.zeros(0, dtype=np.float64)
            self.plan_ms = np.zeros(0, dtype=np.float64)
            self.step_ms = np.zeros(0, dtype=np.float64)
            self.map_ms = np.zeros(0, dtype=np.float64)
            self.scout_ms = np.zeros(0, dtype=np.float64)
            self.opt_prim_ms = np.zeros(0, dtype=np.float64)
            self.opt_alt_ms = np.zeros(0, dtype=np.float64)
            self.f_tof_min = np.zeros(0, dtype=np.float64)
            self.tof_ranges = np.zeros((0, 16), dtype=np.float64)
            self.tof_ranges_raw = np.zeros((0, 16), dtype=np.float64)
            self.shield_active = np.zeros(0, dtype=bool)
            self.is_on_ramp = np.zeros(0, dtype=bool)
            self.is_wrong_way = np.zeros(0, dtype=bool)
            self.planner_running = np.zeros(0, dtype=bool)
            return

        self.frame_ids = np.array([f["frame_id"] for f in self.frames], dtype=np.int64)
        self.timestamps = np.array([f["timestamp"] for f in self.frames], dtype=np.float64)
        self.sim_times = np.array([f["sim_time"] for f in self.frames], dtype=np.float64)
        self.is_driving = np.array([f["is_driving"] for f in self.frames], dtype=np.int8)
        self.v_cmd = np.array([f["v_cmd"] for f in self.frames], dtype=np.float64)
        self.v_tgt = np.array([f["v_tgt"] for f in self.frames], dtype=np.float64)
        self.v_real = np.array([f["v_real"] for f in self.frames], dtype=np.float64)
        self.steer_cmd = np.array([f["steer_cmd_deg"] for f in self.frames], dtype=np.float64)
        self.steer_act = np.array([f["steer_actual_deg"] for f in self.frames], dtype=np.float64)
        self.rpms_cmd = np.array(
            [[f["fl_rpm_cmd"], f["fr_rpm_cmd"], f["rl_rpm_cmd"], f["rr_rpm_cmd"]] for f in self.frames],
            dtype=np.float64,
        )
        self.rpms_act = np.array(
            [[f["fl_rpm_act"], f["fr_rpm_act"], f["rl_rpm_act"], f["rr_rpm_act"]] for f in self.frames],
            dtype=np.float64,
        )
        self.pitch_deg = np.array([f["pitch_deg"] for f in self.frames], dtype=np.float64)
        self.roll_deg = np.array([f["roll_deg"] for f in self.frames], dtype=np.float64)
        self.gyro_z = np.array([f["gyro_z"] for f in self.frames], dtype=np.float64)
        self.accel_fwd = np.array([f["accel_fwd"] for f in self.frames], dtype=np.float64)
        self.accel_lat = np.array([f["accel_lat"] for f in self.frames], dtype=np.float64)
        self.slip_ratio = np.array([f["slip_ratio"] for f in self.frames], dtype=np.float64)
        self.plan_ms = np.array([f["plan_ms"] for f in self.frames], dtype=np.float64)
        self.step_ms = np.array([f["step_ms"] for f in self.frames], dtype=np.float64)
        self.map_ms = np.array([f["map_ms"] for f in self.frames], dtype=np.float64)
        self.scout_ms = np.array([f["scout_ms"] for f in self.frames], dtype=np.float64)
        self.opt_prim_ms = np.array([f["opt_prim_ms"] for f in self.frames], dtype=np.float64)
        self.opt_alt_ms = np.array([f["opt_alt_ms"] for f in self.frames], dtype=np.float64)
        self.f_tof_min = np.array([f["f_tof_min"] for f in self.frames], dtype=np.float64)
        self.tof_ranges = np.array([f["tof_ranges"] for f in self.frames], dtype=np.float64)
        self.tof_ranges_raw = np.array([f["tof_ranges_raw"] for f in self.frames], dtype=np.float64)
        self.shield_active = np.array([f["shield_active"] for f in self.frames], dtype=bool)
        self.is_on_ramp = np.array([f["is_on_ramp"] for f in self.frames], dtype=bool)
        self.is_wrong_way = np.array([f["is_wrong_way"] for f in self.frames], dtype=bool)
        self.planner_running = np.array([f["planner_running"] for f in self.frames], dtype=bool)

    def _build_timelines(self):
        if not self.frames:
            return

        # Mode transitions
        prev_mode: Optional[str] = None
        for f in self.frames:
            m = f["mode"]
            if prev_mode is not None and m != prev_mode:
                self.mode_transitions.append({
                    "frame_id": f["frame_id"],
                    "sim_time": round(f["sim_time"], 3),
                    "from_mode": prev_mode,
                    "to_mode": m,
                })
            prev_mode = m

        # Prefer v2 events table if it contains MCU_LOG rows; otherwise reconstruct from frame payloads
        v2_mcu = [e for e in self.raw_events if e.get("event_type") == "MCU_LOG"]
        if v2_mcu:
            for e in v2_mcu:
                msg = str((e.get("details") or {}).get("msg") or e.get("label") or "").strip()
                if msg:
                    self.mcu_logs.append({
                        "frame_id": _safe_int(e.get("frame_id")),
                        "sim_time": round(_safe_float(e.get("sim_time")), 3),
                        "severity": str(e.get("severity") or "INFO"),
                        "message": msg,
                    })
            return

        seen_window: List[str] = []
        for f in self.frames:
            p = f["payload"]
            candidates: List[str] = []
            raw_log = p.get("mcu_log")
            if isinstance(raw_log, list):
                for item in raw_log:
                    if item is not None:
                        s = str(item).strip()
                        if s:
                            candidates.append(s)
            msg = p.get("mcu_msg")
            if msg is not None:
                s_msg = str(msg).strip()
                if s_msg and s_msg not in candidates:
                    candidates.append(s_msg)

            for s in candidates:
                if s in seen_window:
                    continue
                seen_window.append(s)
                if len(seen_window) > 100:
                    seen_window.pop(0)
                sev = _classify_log_severity(s)
                self.mcu_logs.append({
                    "frame_id": f["frame_id"],
                    "sim_time": round(f["sim_time"], 3),
                    "severity": sev,
                    "message": s,
                })

    def _compute_continuity_and_distance(self) -> Dict[str, Any]:
        if self.n_frames < 2:
            return {
                "wall_duration_s": 0.0,
                "driving_seconds": float(self.summary_raw.get("driving_seconds") or 0.0),
                "effective_hz": 0.0,
                "gap_count": 0,
                "max_gap_s": 0.0,
                "distance_m": 0.0,
            }
        dt = np.diff(self.timestamps)
        pos_dt = dt[dt > 0]
        wall_dur = float(self.timestamps[-1] - self.timestamps[0])
        median_dt = float(np.median(pos_dt)) if pos_dt.size > 0 else (1.0 / 60.0)
        eff_hz = (1.0 / median_dt) if median_dt > 0 else 0.0
        gaps = dt[dt > 0.05]
        dt_clipped = np.clip(dt, 0.0, 0.1)
        drv_mask = self.is_driving[1:] == 1
        dist_m = float(np.sum(np.abs(self.v_real[1:][drv_mask]) * dt_clipped[drv_mask])) if np.any(drv_mask) else 0.0
        drv_s = float(np.sum(dt_clipped[drv_mask])) if np.any(drv_mask) else 0.0
        return {
            "wall_duration_s": round(max(0.0, wall_dur), 2),
            "driving_seconds": round(drv_s, 2),
            "effective_hz": round(eff_hz, 1),
            "gap_count": int(gaps.size),
            "max_gap_s": round(float(np.max(gaps)), 3) if gaps.size > 0 else 0.0,
            "distance_m": round(dist_m, 2),
        }

    def run_diagnostics(self) -> List[Dict[str, Any]]:
        """Runs Folkrace-specific automated health & physics diagnostics."""
        findings: List[Dict[str, Any]] = []
        if self.n_frames == 0:
            return [{
                "severity": "CRITICAL",
                "category": "RECORDING",
                "code": "EMPTY_DB",
                "title": "Database contains zero telemetry frames",
                "evidence": "0 rows in frames table.",
                "sample_frames": [],
            }]

        drv = self.is_driving == 1
        n_drv = int(np.sum(drv))
        active = self.planner_running | drv
        n_act = int(np.sum(active))

        cont = self._compute_continuity_and_distance()

        # 1. Wheel RPM asymmetry & tracking
        if n_drv > 0:
            straight_strict = drv & (np.abs(self.v_cmd) > 0.3) & (np.abs(self.steer_cmd) < 5.0)
            straight_loose = drv & (np.abs(self.v_cmd) > 0.3) & (np.abs(self.steer_cmd) < 12.0)
            if int(np.sum(straight_strict)) >= 20:
                rpm_mask = straight_strict
                scope_note = f"{int(np.sum(rpm_mask))} straight (|steer|<5 deg) frames"
                is_strict_straight = True
            elif int(np.sum(straight_loose)) >= 20:
                rpm_mask = straight_loose
                scope_note = f"{int(np.sum(rpm_mask))} near-straight (|steer|<12 deg) frames"
                is_strict_straight = False
            else:
                rpm_mask = drv
                scope_note = f"{n_drv} driving frames (cornering included)"
                is_strict_straight = False

            wheel_names = ["FL", "FR", "RL", "RR"]
            means = [float(np.mean(np.abs(self.rpms_act[rpm_mask, i]))) for i in range(4)]
            cmd_means = [float(np.mean(np.abs(self.rpms_cmd[rpm_mask, i]))) for i in range(4)]
            maes = [float(np.mean(np.abs(self.rpms_cmd[drv, i] - self.rpms_act[drv, i]))) for i in range(4)]
            med_rpm = float(np.median(means))
            med_cmd = float(np.median(cmd_means))
            med_mae = float(np.median(maes))
            if med_rpm > 10.0:
                lags = [(med_rpm - m) / med_rpm * 100.0 for m in means]
                cmd_lags = [(med_cmd - c) / max(1.0, med_cmd) * 100.0 for c in cmd_means]
                worst_lag_idx = int(np.argmax(lags))
                worst_mae_idx = int(np.argmax(maes))
                worst_lag = lags[worst_lag_idx]
                worst_mae = maes[worst_mae_idx]
                mae_outlier = worst_mae > max(80.0, 2.0 * med_mae)
                straight_uncommanded_lag = (
                    is_strict_straight and worst_lag > 15.0 and cmd_lags[worst_lag_idx] < 10.0
                )
                means_str = ", ".join(f"{w}={m:.0f}" for w, m in zip(wheel_names, means))
                mae_str = ", ".join(f"{w}={e:.0f}" for w, e in zip(wheel_names, maes))
                if mae_outlier or straight_uncommanded_lag:
                    focus_idx = worst_mae_idx if mae_outlier else worst_lag_idx
                    sev = "CRITICAL" if (worst_lag > 25.0 and cmd_lags[worst_lag_idx] < 10.0) or worst_mae > 200.0 else "WARN"
                    findings.append({
                        "severity": sev,
                        "category": "POWERTRAIN",
                        "code": "WHEEL_RPM_ASYMMETRY",
                        "title": (
                            f"{wheel_names[focus_idx]} wheel tracking/RPM anomaly "
                            f"(MAE={maes[focus_idx]:.0f} vs median {med_mae:.0f}, lag={lags[focus_idx]:.1f}%)"
                        ),
                        "evidence": f"Mean |RPM_act| ({scope_note}): [{means_str}] (median={med_rpm:.0f}). Tracking MAE: [{mae_str}].",
                        "sample_frames": [int(f["frame_id"]) for f in np.array(self.frames)[rpm_mask][:3]],
                    })

            # 2. Speed tracking & stalls
            v_err = self.v_real[drv] - self.v_cmd[drv]
            v_rmse = float(np.sqrt(np.mean(v_err ** 2)))
            v_bias = float(np.mean(v_err))
            stall_mask = (np.abs(self.v_cmd) > 0.5) & (np.abs(self.v_real) < 0.15)
            stall_runs = self._find_runs(stall_mask, min_len=15)
            if stall_runs:
                total_stall_frames = sum(e - s + 1 for s, e in stall_runs)
                samples = [int(self.frame_ids[s]) for s, _ in stall_runs[:5]]
                ranges = ", ".join(f"#{self.frame_ids[s]}-#{self.frame_ids[e]}" for s, e in stall_runs[:4])
                findings.append({
                    "severity": "CRITICAL",
                    "category": "POWERTRAIN",
                    "code": "MECHANICAL_STALL",
                    "title": f"{len(stall_runs)} stall episode(s) detected ({total_stall_frames} frames with |v_cmd|>0.5, |v_real|<0.15)",
                    "evidence": f"Ranges: {ranges}. Driving v_real-v_cmd RMSE={v_rmse:.2f} m/s, bias={v_bias:+.2f} m/s.",
                    "sample_frames": samples,
                })
            elif v_rmse > 0.65:
                findings.append({
                    "severity": "WARN",
                    "category": "POWERTRAIN",
                    "code": "SPEED_TRACKING_ERROR",
                    "title": f"Elevated speed tracking error (RMSE {v_rmse:.2f} m/s)",
                    "evidence": f"Mean bias (v_real - v_cmd) = {v_bias:+.2f} m/s across {n_drv} driving frames.",
                    "sample_frames": [],
                })

            # 3. Steering tracking, saturation, oscillation
            str_err = self.steer_act[drv] - self.steer_cmd[drv]
            str_rmse = float(np.sqrt(np.mean(str_err ** 2)))
            sat_pct = float(np.mean(np.abs(self.steer_cmd[drv]) >= self.steer_sat_deg) * 100.0)
            # Count rapid sign flips across +-5 deg
            drv_steer = self.steer_cmd[drv]
            signs = np.where(drv_steer > 5.0, 1, np.where(drv_steer < -5.0, -1, 0))
            nz = signs[signs != 0]
            flips = int(np.sum(nz[1:] != nz[:-1])) if nz.size > 1 else 0
            drv_s = cont["driving_seconds"] if cont["driving_seconds"] > 0.0 else (n_drv / 60.0)
            flip_hz = flips / max(1e-3, drv_s)
            if str_rmse > 5.0 or sat_pct > 25.0 or flip_hz > 2.5:
                findings.append({
                    "severity": "WARN" if str_rmse <= 10.0 else "CRITICAL",
                    "category": "STEERING",
                    "code": "STEERING_STRESS",
                    "title": f"Steering error/saturation (RMSE {str_rmse:.1f} deg, {sat_pct:.1f}% saturated >={self.steer_sat_deg:.1f} deg)",
                    "evidence": f"Large steering sign reversals (+/-5 deg): {flips} (~{flip_hz:.2f}/s over {drv_s:.1f}s driving).",
                    "sample_frames": [],
                })

        # 4. Hardware / link health
        link_issues: List[Tuple[str, List[int]]] = []
        checks = [
            ("mcu_main_connected", False, "ESP32 Main link offline"),
            ("mcu_tof_connected", False, "ESP32 ToF Hub link offline"),
            ("stm32_front", False, "STM32 Front axle offline"),
            ("stm32_rear", False, "STM32 Rear axle offline"),
            ("imu_online", False, "BNO086 IMU offline"),
        ]
        for key, bad_val, label in checks:
            fids = [f["frame_id"] for f in self.frames if f[key] is bad_val and (f["planner_running"] or f["is_driving"])]
            if fids:
                link_issues.append((f"{label}: {len(fids)} active frames", fids))
        if link_issues:
            all_samples = sorted({fids[0] for _, fids in link_issues})
            findings.append({
                "severity": "CRITICAL",
                "category": "HARDWARE_LINK",
                "code": "LINK_DROP",
                "title": f"Hardware link outage during active run ({len(link_issues)} subsystem(s))",
                "evidence": "; ".join(txt for txt, _ in link_issues),
                "sample_frames": all_samples[:6],
            })

        findings.extend(self._status_diagnostics())

        override_fids = [f["frame_id"] for f in self.frames if f["override_active"]]
        if override_fids:
            findings.append({
                "severity": "INFO",
                "category": "SESSION",
                "code": "OVERRIDE_ACTIVE",
                "title": f"Manual/GUI override_active flag set on {len(override_fids)}/{self.n_frames} frames",
                "evidence": "Control authority or safety interlocks may reflect manual bench/GUI override.",
                "sample_frames": override_fids[:3],
            })

        fake_fids = [f["frame_id"] for f in self.frames if f["fake_data"]]
        if fake_fids:
            findings.append({
                "severity": "INFO",
                "category": "SESSION",
                "code": "FAKE_DATA",
                "title": f"Synthetic bench fake_data flag active on {len(fake_fids)}/{self.n_frames} frames",
                "evidence": "Recorded values include simulated bench packets.",
                "sample_frames": fake_fids[:3],
            })

        # 5. ToF 16-channel health
        if n_act > 0:
            tof_act = self.tof_ranges_raw[active]
            zero_pcts = np.mean(tof_act <= 0.001, axis=0) * 100.0
            sat_pcts = np.mean(tof_act >= self.tof_sat_m, axis=0) * 100.0
            dead_chs = [(i, TOF_SENSOR_NAMES[i], float(zero_pcts[i])) for i in range(16) if zero_pcts[i] > 20.0]
            sat_chs = [(i, TOF_SENSOR_NAMES[i], float(sat_pcts[i])) for i in range(16) if sat_pcts[i] > 98.0]
            if dead_chs:
                desc = ", ".join(f"ch{i}({name.replace('tof_front_', '')}: {pct:.0f}%)" for i, name, pct in dead_chs[:6])
                findings.append({
                    "severity": "WARN" if len(dead_chs) < 4 else "CRITICAL",
                    "category": "SENSORS",
                    "code": "TOF_ZERO_CHANNELS",
                    "title": f"{len(dead_chs)} ToF channel(s) stuck at 0.0m for >20% of active frames",
                    "evidence": desc,
                    "sample_frames": [],
                })
            if sat_chs:
                desc = ", ".join(f"ch{i}({name.replace('tof_front_', '')}: {pct:.0f}%)" for i, name, pct in sat_chs[:6])
                findings.append({
                    "severity": "INFO",
                    "category": "SENSORS",
                    "code": "TOF_SATURATED_CHANNELS",
                    "title": f"{len(sat_chs)} ToF channel(s) saturated >={self.tof_sat_m:.2f}m (>98% of active frames)",
                    "evidence": desc,
                    "sample_frames": [],
                })

        # 6. Planner timing budget
        plan_mask = self.plan_ms > 0.0
        if np.any(plan_mask):
            p_arr = self.plan_ms[plan_mask]
            s_arr = self.step_ms[plan_mask]
            over_plan = self.frame_ids[self.plan_ms > 16.6]
            over_step = self.frame_ids[self.step_ms > 16.6]
            if over_plan.size > 0 or over_step.size > 0:
                findings.append({
                    "severity": "WARN" if over_plan.size < 10 else "CRITICAL",
                    "category": "TIMING",
                    "code": "DEADLINE_OVERRUN",
                    "title": f"60 Hz budget (>16.6ms) exceeded: plan={over_plan.size} frames, step={over_step.size} frames",
                    "evidence": f"plan_ms p95={np.percentile(p_arr, 95):.2f} max={np.max(p_arr):.2f}; step_ms p95={np.percentile(s_arr, 95):.2f} max={np.max(s_arr):.2f}.",
                    "sample_frames": [int(x) for x in (over_plan[:5] if over_plan.size else over_step[:5])],
                })

        # 7. Safety shield, emergency recovery & wrong-way
        if n_drv > 0:
            sh_cnt = int(np.sum(self.shield_active & drv))
            sh_pct = sh_cnt / n_drv * 100.0
            em_cnt = sum(1 for f in self.frames if f["is_driving"] and any(k in f["mode"].upper() for k in _EMERGENCY_KEYWORDS))
            em_pct = em_cnt / n_drv * 100.0
            ww_fids = [f["frame_id"] for f in self.frames if f["is_wrong_way"]]
            if ww_fids:
                findings.append({
                    "severity": "CRITICAL",
                    "category": "NAVIGATION",
                    "code": "WRONG_WAY_TRIGGERED",
                    "title": f"Wrong-way watchdog triggered on {len(ww_fids)} frame(s)",
                    "evidence": f"Frames: {ww_fids[:8]}",
                    "sample_frames": ww_fids[:6],
                })
            if sh_pct > 10.0 or em_pct > 10.0:
                chosen_counts: Dict[str, int] = {}
                for f in self.frames:
                    if f["shield_active"] and f["is_driving"]:
                        cname = f["shield_chosen"] or "unknown"
                        chosen_counts[cname] = chosen_counts.get(cname, 0) + 1
                chosen_txt = ", ".join(f"{k}:{v}" for k, v in sorted(chosen_counts.items(), key=lambda x: -x[1])) or "none"
                findings.append({
                    "severity": "WARN",
                    "category": "NAVIGATION",
                    "code": "HIGH_INTERVENTION_RATE",
                    "title": f"Frequent safety intervention: shield={sh_pct:.1f}% ({sh_cnt}), recovery/pivot={em_pct:.1f}% ({em_cnt})",
                    "evidence": f"Shield chosen modes: {chosen_txt}.",
                    "sample_frames": [],
                })

            # 8. Ramp detector bias check
            ramp_cnt = int(np.sum(self.is_on_ramp & drv))
            ramp_pct = ramp_cnt / n_drv * 100.0
            mean_abs_pitch = float(np.mean(np.abs(self.pitch_deg[drv])))
            mean_pitch = float(np.mean(self.pitch_deg[drv]))
            if ramp_pct > 40.0 and mean_abs_pitch < 5.0:
                findings.append({
                    "severity": "WARN",
                    "category": "SENSORS",
                    "code": "RAMP_FALSE_POSITIVE_BIAS",
                    "title": f"is_on_ramp=True for {ramp_pct:.1f}% of driving despite flat mean |pitch|={mean_abs_pitch:.2f} deg",
                    "evidence": f"pitch_deg min={np.min(self.pitch_deg[drv]):.2f}, mean={mean_pitch:.2f}, max={np.max(self.pitch_deg[drv]):.2f} deg. Check IMU pitch zero/tare or ramp threshold.",
                    "sample_frames": [],
                })

            # 9. Slip ratio vs slip_state calibration
            slip_state_cnt = sum(1 for f in self.frames if f["is_driving"] and f["slip_state"].upper() != "NORMAL")
            slip_ratio_cnt = int(np.sum((np.abs(self.slip_ratio) > 0.35) & drv))
            if slip_ratio_cnt > max(15, int(0.15 * n_drv)) and slip_state_cnt < max(3, int(0.02 * n_drv)):
                findings.append({
                    "severity": "INFO",
                    "category": "DYNAMICS",
                    "code": "SLIP_RATIO_NOISE_MISMATCH",
                    "title": f"|slip_ratio|>0.35 on {slip_ratio_cnt}/{n_drv} driving frames ({slip_ratio_cnt/n_drv*100:.1f}%), but slip_state!=NORMAL only {slip_state_cnt} times",
                    "evidence": "0.35 slip_ratio threshold triggers frequently during normal cornering/wheel mismatch; use slip_state or higher threshold for incidents.",
                    "sample_frames": [],
                })

        # 10. Continuity
        if cont["gap_count"] > 0 and cont["max_gap_s"] > 0.5:
            findings.append({
                "severity": "WARN",
                "category": "RECORDING",
                "code": "RECORDING_GAPS",
                "title": f"{cont['gap_count']} timestamp gap(s) >50ms (max {cont['max_gap_s']:.2f}s)",
                "evidence": f"Effective median rate={cont['effective_hz']:.1f} Hz across {self.n_frames} frames.",
                "sample_frames": [],
            })

        findings.sort(key=lambda x: _SEVERITY_RANK.get(x["severity"], 9))
        return findings

    def _status_diagnostics(self) -> List[Dict[str, Any]]:
        """Faults the hardware reported itself: STM32 motors, ESP32 e-stop, ToF sensors, Pi power and heat."""
        hits: Dict[str, List[int]] = {}
        detail: Dict[str, set] = {}
        max_temp = None

        def hit(code: str, fid: int, what: str) -> None:
            hits.setdefault(code, []).append(fid)
            detail.setdefault(code, set()).add(what)

        armed_seen = False
        pre_arm_estop_frames: List[int] = []

        for f in self.frames:
            p = f["payload"]
            fid = f["frame_id"]
            temp = p.get("pi_temp_c")
            if temp is not None:
                max_temp = temp if max_temp is None else max(max_temp, temp)
            bits = p.get("pi_throttled") or 0
            for bit, name in enumerate(("under-voltage", "frequency capped", "throttled", "soft temperature limit")):
                if bits & (1 << bit):
                    hit("PI_UNDERVOLTAGE" if bit == 0 else "PI_THROTTLED", fid, name)
                elif bits & (1 << (bit + 16)):
                    hit("PI_THROTTLE_SINCE_BOOT", fid, name)
            if not (f["planner_running"] or f["is_driving"]):
                continue
            for axle, st in (p.get("stm32_telem") or {}).items():
                if not (st or {}).get("online"):
                    continue
                for motor in ("m1", "m2"):
                    if st.get(f"{motor}_fault"):
                        hit("MOTOR_FAULT", fid, f"{axle} {motor}")
                if st.get("stall_warning"):
                    hit("MOTOR_STALL_WARNING", fid, axle)
            estop_now = bool((p.get("flags") or {}).get("estop_latched"))
            if not estop_now or abs(float(f.get("v_real", 0.0))) > 0.05:
                armed_seen = True
            if estop_now:
                if armed_seen:
                    hit("ESTOP_LATCHED", fid, "ESP32 Main")
                else:
                    pre_arm_estop_frames.append(fid)
            if f.get("mcu_tof_connected") is not False:  # a lost hub is already a LINK_DROP
                for sid, online in (p.get("tof_sensor_online") or {}).items():
                    if not online:
                        hit("TOF_SENSOR_OFFLINE", fid, f"sensor {sid}")

        if pre_arm_estop_frames and not armed_seen:
            for fid in pre_arm_estop_frames:
                hit("NEVER_ARMED", fid, "ESP32 Main stayed E-stop latched for the whole session")

        kinds = {
            "MOTOR_FAULT": ("CRITICAL", "POWERTRAIN", "STM32 reported a motor fault"),
            "MOTOR_STALL_WARNING": ("WARN", "POWERTRAIN", "STM32 reported a motor stall"),
            "ESTOP_LATCHED": ("CRITICAL", "SAFETY", "E-stop latched during an autonomous run"),
            "NEVER_ARMED": ("WARN", "SAFETY", "E-stop never unlatched during the autonomous run"),
            "TOF_SENSOR_OFFLINE": ("WARN", "SENSORS", "ToF sensor offline while the hub was connected"),
            "PI_UNDERVOLTAGE": ("CRITICAL", "COMPUTE", "Raspberry Pi under-voltage"),
            "PI_THROTTLED": ("WARN", "COMPUTE", "Raspberry Pi slowed down"),
            "PI_THROTTLE_SINCE_BOOT": ("INFO", "COMPUTE", "Raspberry Pi had power or heat limits earlier since boot"),
        }
        findings = []
        for code, fids in hits.items():
            severity, category, title = kinds[code]
            frames = sorted(set(fids))
            evidence = ", ".join(sorted(detail[code]))
            if code.startswith("PI_") and max_temp is not None:
                evidence += f"; max CPU temperature {max_temp:.1f} C"
            findings.append({
                "severity": severity, "category": category, "code": code,
                "title": f"{title} ({len(frames)} frames)", "evidence": evidence, "sample_frames": frames[:5],
            })
        return findings

    @staticmethod
    def _find_runs(mask: np.ndarray, min_len: int = 1) -> List[Tuple[int, int]]:
        runs: List[Tuple[int, int]] = []
        n = int(mask.size)
        i = 0
        while i < n:
            if not mask[i]:
                i += 1
                continue
            j = i
            while j + 1 < n and mask[j + 1]:
                j += 1
            if (j - i + 1) >= min_len:
                runs.append((i, j))
            i = j + 1
        return runs

    def extract_episodes(self, gap_frames: int = 12, include_slip: bool = False) -> List[Dict[str, Any]]:
        """Clusters anomalous/incident frames into discrete episodes with lead-in & outcome."""
        if self.n_frames == 0:
            return []

        stall_indices = set()
        stall_mask = (np.abs(self.v_cmd) > 0.5) & (np.abs(self.v_real) < 0.15)
        for s_idx, e_idx in self._find_runs(stall_mask, min_len=10):
            stall_indices.update(range(s_idx, e_idx + 1))

        cat_defs: List[Tuple[str, str]] = [
            ("WRONG_WAY", "CRITICAL"),
            ("LINK_DROP", "CRITICAL"),
            ("EMERGENCY_RECOVERY", "CRITICAL"),
            ("STALL", "CRITICAL"),
            ("NEAR_COLLISION", "WARN"),
            ("SHIELD_EVADE", "WARN"),
            ("LATENCY_SPIKE", "WARN"),
            ("SEVERE_SLIP", "INFO"),
            ("ROBOT_BRAKE", "INFO"),
        ]

        cat_indices: Dict[str, List[int]] = {c: [] for c, _ in cat_defs}
        for idx, f in enumerate(self.frames):
            mode_u = f["mode"].upper()
            active = f["planner_running"] or f["is_driving"] == 1
            if f["is_wrong_way"]:
                cat_indices["WRONG_WAY"].append(idx)
            if active and (
                not f["mcu_main_connected"]
                or not f["mcu_tof_connected"]
                or not f["stm32_front"]
                or not f["stm32_rear"]
                or not f["imu_online"]
            ):
                cat_indices["LINK_DROP"].append(idx)
            if any(k in mode_u for k in _EMERGENCY_KEYWORDS):
                cat_indices["EMERGENCY_RECOVERY"].append(idx)
            if idx in stall_indices:
                cat_indices["STALL"].append(idx)
            if (
                mode_u not in ("STOPPED", "STANDBY", "OFFLINE")
                and f["mcu_tof_connected"]
                and 0.001 < f["f_tof_min"] < 0.12
            ):
                cat_indices["NEAR_COLLISION"].append(idx)
            if f["shield_active"]:
                cat_indices["SHIELD_EVADE"].append(idx)
            if f["plan_ms"] > 16.6 or f["step_ms"] > 16.6:
                cat_indices["LATENCY_SPIKE"].append(idx)
            if f["braking"]:
                cat_indices["ROBOT_BRAKE"].append(idx)

            slip_u = f["slip_state"].upper()
            is_state_slip = any(k in slip_u for k in ("OVERSTEER", "UNDERSTEER", "SPIN"))
            is_ratio_slip = include_slip and abs(f["slip_ratio"]) > 0.35
            if is_state_slip or is_ratio_slip:
                cat_indices["SEVERE_SLIP"].append(idx)

        episodes: List[Dict[str, Any]] = []
        for cat, sev in cat_defs:
            idxs = cat_indices[cat]
            if not idxs:
                continue
            groups: List[List[int]] = [[idxs[0]]]
            for idx in idxs[1:]:
                if (self.frames[idx]["frame_id"] - self.frames[groups[-1][-1]]["frame_id"]) <= gap_frames + 1:
                    groups[-1].append(idx)
                else:
                    groups.append([idx])

            for g in groups:
                i0, i1 = g[0], g[-1]
                f0, f1 = self.frames[i0], self.frames[i1]
                sl = slice(i0, i1 + 1)
                modes_visited: List[str] = []
                for fr in self.frames[i0:i1 + 1]:
                    if not modes_visited or modes_visited[-1] != fr["mode"]:
                        modes_visited.append(fr["mode"])

                lead_idx = max(0, i0 - 10)
                out_idx = min(self.n_frames - 1, i1 + 10)
                lead_f = self.frames[lead_idx]
                out_f = self.frames[out_idx]

                # MCU logs within [start_frame - 10, end_frame + 10]
                lo_fid = lead_f["frame_id"]
                hi_fid = out_f["frame_id"]
                ep_logs = [
                    m for m in self.mcu_logs
                    if lo_fid <= m["frame_id"] <= hi_fid
                ][:6]

                nz_sims = [fr["sim_time"] for fr in self.frames[i0:i1 + 1] if fr["sim_time"] > 0.0]
                sim_start = min(nz_sims) if nz_sims else float(f0["sim_time"])
                sim_end = max(nz_sims) if nz_sims else float(f1["sim_time"])
                sim_dur = max(0.0, sim_end - sim_start) if len(nz_sims) >= 2 else 0.0
                wall_dur = max(0.0, float(f1["timestamp"] - f0["timestamp"]))
                if sim_dur > 0.0 and (wall_dur == 0.0 or abs(sim_dur - wall_dur) < max(5.0, wall_dur * 2.0)):
                    dur_s = sim_dur
                elif 0.0 < wall_dur <= max(10.0, (i1 - i0 + 1) * 0.5):
                    dur_s = wall_dur
                else:
                    eff_hz = self._compute_continuity_and_distance()["effective_hz"] or 60.0
                    dur_s = (i1 - i0) / max(1.0, eff_hz)

                episodes.append({
                    "episode_id": "",
                    "category": cat,
                    "severity": sev,
                    "start_frame": f0["frame_id"],
                    "end_frame": f1["frame_id"],
                    "frame_count": i1 - i0 + 1,
                    "trigger_frames": len(g),
                    "duration_s": round(dur_s, 2),
                    "sim_start": round(sim_start, 2),
                    "sim_end": round(sim_end, 2),
                    "modes_visited": modes_visited,
                    "peak_metrics": {
                        "min_f_tof": round(float(np.min(self.f_tof_min[sl])), 3),
                        "min_v_real": round(float(np.min(self.v_real[sl])), 2),
                        "max_v_real": round(float(np.max(self.v_real[sl])), 2),
                        "max_abs_steer": round(float(np.max(np.abs(self.steer_cmd[sl]))), 1),
                        "max_abs_slip": round(float(np.max(np.abs(self.slip_ratio[sl]))), 2),
                        "max_plan_ms": round(float(np.max(self.plan_ms[sl])), 2),
                        "max_step_ms": round(float(np.max(self.step_ms[sl])), 2),
                        "max_abs_gyro_z": round(float(np.max(np.abs(self.gyro_z[sl]))), 2),
                        "max_abs_accel_lat": round(float(np.max(np.abs(self.accel_lat[sl]))), 2),
                    },
                    "lead_in": {
                        "frame_id": lead_f["frame_id"],
                        "mode": lead_f["mode"],
                        "v_real": round(lead_f["v_real"], 2),
                        "steer_deg": round(lead_f["steer_cmd_deg"], 1),
                        "f_tof_min": round(lead_f["f_tof_min"], 2),
                    },
                    "outcome": {
                        "frame_id": out_f["frame_id"],
                        "mode": out_f["mode"],
                        "v_real": round(out_f["v_real"], 2),
                        "steer_deg": round(out_f["steer_cmd_deg"], 1),
                        "f_tof_min": round(out_f["f_tof_min"], 2),
                    },
                    "mcu_logs": ep_logs,
                })

        episodes.sort(key=lambda e: (_SEVERITY_RANK.get(e["severity"], 9), -e["duration_s"], -e["frame_count"]))
        for idx, ep in enumerate(episodes, 1):
            ep["episode_id"] = f"EP{idx:02d}"
        return episodes

    def _race_kpis(self) -> Dict[str, Any]:
        """Other robots, learned walls and the known track while the robot drove."""
        rows = [f for f in self.frames if f["is_driving"] == 1] or self.frames

        def share(key: str) -> float:
            return round(100.0 * sum(1 for f in rows if f[key]) / max(1, len(rows)), 1)

        sure = [f for f in rows if f["robot_sure"]]
        dists = [f["robot_dist"] for f in sure if f["robot_dist"] is not None]
        return {
            "robot_pct": share("robot_sure"),
            "robot_sightings": len(self._find_runs(np.array([f["robot_sure"] for f in self.frames]), min_len=1)),
            "robot_min_dist_m": round(min(dists), 2) if dists else None,
            "brake_for_robot_times": len(self._find_runs(np.array([f["braking"] for f in self.frames]), min_len=1)),
            "learned_walls_pct": share("walls_trusted"),
            "has_map": any(f["has_map"] for f in rows),
            "map_good_pct": share("map_good"),
            "on_line_pct": share("on_line"),
            "path_scout": next((f["payload"]["race"]["path_scout"] for f in rows
                                if (f["payload"].get("race") or {}).get("path_scout") is not None), None),
        }

    def _compute_kpis(self) -> Dict[str, Any]:
        cont = self._compute_continuity_and_distance()
        if self.n_frames == 0:
            return {"continuity": cont, "modes": {}, "statuses": {}}

        drv = self.is_driving == 1
        drv_sl = drv if np.any(drv) else slice(None)
        active = self.planner_running | drv
        act_sl = active if np.any(active) else slice(None)

        mode_counts: Dict[str, int] = {}
        status_counts: Dict[str, int] = {}
        for f in self.frames:
            mode_counts[f["mode"]] = mode_counts.get(f["mode"], 0) + 1
            st = f["status"] or "NONE"
            status_counts[st] = status_counts.get(st, 0) + 1

        wheel_means = [round(float(np.mean(np.abs(self.rpms_act[drv_sl, i]))), 1) for i in range(4)]
        wheel_maes = [round(float(np.mean(np.abs(self.rpms_cmd[drv_sl, i] - self.rpms_act[drv_sl, i]))), 1) for i in range(4)]

        tof_act = self.tof_ranges_raw[act_sl]
        tof_channels = []
        for i in range(16):
            ch = tof_act[:, i]
            tof_channels.append({
                "ch": i,
                "name": TOF_SENSOR_NAMES[i],
                "min": round(float(np.min(ch)), 3),
                "p10": round(float(np.percentile(ch, 10)), 3),
                "median": round(float(np.median(ch)), 3),
                "max": round(float(np.max(ch)), 3),
                "zero_pct": round(float(np.mean(ch <= 0.001) * 100.0), 1),
                "sat_pct": round(float(np.mean(ch >= self.tof_sat_m) * 100.0), 1),
            })

        return {
            "continuity": cont,
            "v_cmd": _percentile_summary(self.v_cmd[drv_sl]),
            "v_real": _percentile_summary(self.v_real[drv_sl]),
            "steer_err_rmse": round(float(np.sqrt(np.mean((self.steer_act[drv_sl] - self.steer_cmd[drv_sl]) ** 2))), 2),
            "v_err_rmse": round(float(np.sqrt(np.mean((self.v_real[drv_sl] - self.v_cmd[drv_sl]) ** 2))), 2),
            "rpm_act_abs_mean": {"FL": wheel_means[0], "FR": wheel_means[1], "RL": wheel_means[2], "RR": wheel_means[3]},
            "rpm_tracking_mae": {"FL": wheel_maes[0], "FR": wheel_maes[1], "RL": wheel_maes[2], "RR": wheel_maes[3]},
            "imu": {
                "pitch_deg": _percentile_summary(self.pitch_deg[drv_sl]),
                "roll_deg": _percentile_summary(self.roll_deg[drv_sl]),
                "gyro_z": _percentile_summary(np.abs(self.gyro_z[drv_sl])),
                "accel_lat": _percentile_summary(np.abs(self.accel_lat[drv_sl])),
                "is_on_ramp_pct": round(float(np.mean(self.is_on_ramp[drv_sl]) * 100.0), 1),
            },
            "timing_ms": {
                "plan_ms": _percentile_summary(self.plan_ms[self.plan_ms > 0] if np.any(self.plan_ms > 0) else self.plan_ms),
                "step_ms": _percentile_summary(self.step_ms[self.step_ms > 0] if np.any(self.step_ms > 0) else self.step_ms),
                "map_ms": _percentile_summary(self.map_ms[self.map_ms > 0] if np.any(self.map_ms > 0) else self.map_ms),
                "scout_ms": _percentile_summary(self.scout_ms[self.scout_ms > 0] if np.any(self.scout_ms > 0) else self.scout_ms),
                "opt_prim_ms": _percentile_summary(self.opt_prim_ms[self.opt_prim_ms > 0] if np.any(self.opt_prim_ms > 0) else self.opt_prim_ms),
                "opt_alt_ms": _percentile_summary(self.opt_alt_ms[self.opt_alt_ms > 0] if np.any(self.opt_alt_ms > 0) else self.opt_alt_ms),
            },
            "f_tof_min": _percentile_summary(self.f_tof_min[act_sl]),
            "shield_pct": round(float(np.mean(self.shield_active[drv_sl]) * 100.0), 1),
            "wrong_way_frames": int(np.sum(self.is_wrong_way)),
            "race": self._race_kpis(),
            "mcu_400hz": self._compute_400hz_kpis(),
            "modes": dict(sorted(mode_counts.items(), key=lambda x: -x[1])),
            "statuses": dict(sorted(status_counts.items(), key=lambda x: -x[1])),
            "tof_channels": tof_channels,
        }

    def _compute_400hz_kpis(self) -> Optional[Dict[str, Any]]:
        """Computes 2.5 ms-resolution actuator/IMU/E-Diff KPIs from mcu_400hz ticks."""
        if self.n_mcu_400hz < 20:
            return None

        ts_u32 = np.array([s["mcu_ts_us"] for s in self.mcu_400hz], dtype=np.int64) & 0xFFFFFFFF
        dts_s = (np.diff(ts_u32) & 0xFFFFFFFF).astype(np.float64) * 1e-6
        valid_dt = dts_s[(dts_s > 0.0005) & (dts_s < 0.1)]
        med_dt = float(np.median(valid_dt)) if len(valid_dt) else (1.0 / 400.0)
        eff_hz = round(1.0 / max(1e-6, med_dt), 1)
        gap_gt5ms = int(np.sum((dts_s > 0.005) & (dts_s < 1.0)))

        drv_fids = {f["frame_id"] for f in self.frames if f["is_driving"] == 1}
        fids = np.array([s["frame_id"] for s in self.mcu_400hz], dtype=np.int64)
        flags = np.array([s["flags"] for s in self.mcu_400hz], dtype=np.int32)
        v_est = np.array([s["v_est"] for s in self.mcu_400hz], dtype=np.float64)
        v_cmd = np.array([s["v_cmd"] for s in self.mcu_400hz], dtype=np.float64)
        drv_str = np.array([s["driver_steer_deg"] for s in self.mcu_400hz], dtype=np.float64)
        act_str = np.array([s["steer_actual_deg"] for s in self.mcu_400hz], dtype=np.float64)
        dg = np.array([s["delta_gyro_deg"] for s in self.mcu_400hz], dtype=np.float64)
        gz = np.array([s["gyro_z"] for s in self.mcu_400hz], dtype=np.float64)
        slip_list = [s["slip_state"] for s in self.mcu_400hz]

        if drv_fids:
            drv_mask = np.array([(fid in drv_fids) for fid in fids], dtype=bool)
        else:
            drv_mask = (np.abs(v_est) > 0.15) | ((flags & 0x80) != 0)
        if int(np.sum(drv_mask)) < 20:
            drv_mask = np.ones(self.n_mcu_400hz, dtype=bool)

        n_drv = int(np.sum(drv_mask))
        fs = eff_hz if eff_hz > 10.0 else 400.0

        def _xcorr_lag_ms(a: np.ndarray, b: np.ndarray, max_s: float = 0.25) -> float:
            if len(a) < 40:
                return 0.0
            win = max(5, int(round(fs)))
            if len(a) > win:
                k = np.ones(win, dtype=np.float64) / win
                ah = a - np.convolve(a, k, mode="same")
                bh = b - np.convolve(b, k, mode="same")
            else:
                ah = a - np.mean(a)
                bh = b - np.mean(b)
            if float(np.std(ah)) < 1e-6 or float(np.std(bh)) < 1e-6:
                return 0.0
            max_k = min(int(max_s * fs), len(ah) // 3)
            best_k, best_r = 0, -2.0
            for lag in range(max_k + 1):
                x = ah[: len(ah) - lag] if lag else ah
                y = bh[lag:] if lag else bh
                sx = float(np.std(x))
                sy = float(np.std(y))
                if sx < 1e-9 or sy < 1e-9:
                    continue
                r = float(np.dot(x - np.mean(x), y - np.mean(y)) / (len(x) * sx * sy))
                if r > best_r:
                    best_r = r
                    best_k = lag
            return round(1000.0 * best_k / fs, 1)

        drv_d = drv_str[drv_mask]
        act_d = act_str[drv_mask]
        gz_d = gz[drv_mask]
        vc_d = v_cmd[drv_mask]
        ve_d = v_est[drv_mask]
        dg_abs = np.abs(dg[drv_mask])
        fl_d = flags[drv_mask]

        spec = np.abs(np.fft.rfft(drv_d - np.mean(drv_d))) ** 2
        freqs = np.fft.rfftfreq(len(drv_d), 1.0 / fs)
        band = (freqs > 0.3) & (freqs < 10.0)
        wob_pct = round(float(100.0 * np.sum(spec[(freqs >= 1.5) & (freqs < 6.0)]) / (np.sum(spec) + 1e-12)), 1)
        peak_hz = round(float(freqs[np.argmax(spec * band)]), 2) if np.any(band) and float(np.sum(spec * band)) > 0 else 0.0

        os_cnt = sum(1 for i, m in enumerate(drv_mask) if m and slip_list[i] == "OVERSTEER")
        us_cnt = sum(1 for i, m in enumerate(drv_mask) if m and slip_list[i] == "UNDERSTEER")

        return {
            "samples": self.n_mcu_400hz,
            "driving_samples": n_drv,
            "effective_hz": eff_hz,
            "gap_gt5ms_count": gap_gt5ms,
            "lag_driver_to_act_ms": _xcorr_lag_ms(drv_d, act_d),
            "lag_driver_to_gyro_ms": _xcorr_lag_ms(drv_d, gz_d),
            "lag_act_to_gyro_ms": _xcorr_lag_ms(act_d, gz_d),
            "lag_vcmd_to_vest_ms": _xcorr_lag_ms(vc_d, ve_d),
            "delta_gyro_abs_deg": _percentile_summary(dg_abs),
            "delta_gyro_gt4_pct": round(float(np.mean(dg_abs >= 4.0) * 100.0), 1),
            "countersteer_pct": round(float(np.mean((fl_d & 0x10) != 0) * 100.0), 1),
            "abs_active_pct": {
                "FL": round(float(np.mean((fl_d & 0x01) != 0) * 100.0), 1),
                "FR": round(float(np.mean((fl_d & 0x02) != 0) * 100.0), 1),
                "RL": round(float(np.mean((fl_d & 0x04) != 0) * 100.0), 1),
                "RR": round(float(np.mean((fl_d & 0x08) != 0) * 100.0), 1),
            },
            "slip_pct": {
                "OVERSTEER": round(100.0 * os_cnt / max(1, n_drv), 1),
                "UNDERSTEER": round(100.0 * us_cnt / max(1, n_drv), 1),
            },
            "steer_wobble_1p5_6hz_pct": wob_pct,
            "steer_peak_hz": peak_hz,
        }

    def build_digest(self, max_episodes: int = 15) -> Dict[str, Any]:
        """Builds structured AI debugging briefing for the session."""
        diagnostics = self.run_diagnostics()
        episodes = self.extract_episodes()
        kpis = self._compute_kpis()
        cont = kpis["continuity"]

        return {
            "session": {
                "db_path": self.db_path,
                "filename": os.path.basename(self.db_path),
                "session_id": self.summary_raw.get("session_id", Path(self.db_path).stem),
                "created_at": self.summary_raw.get("created_at", ""),
                "schema_version": self.schema_version,
                "git_commit": self.git_commit,
                "total_frames": self.n_frames,
                "driving_frames": int(np.sum(self.is_driving == 1)),
                "mcu_400hz_samples": self.n_mcu_400hz,
                "frame_range": [int(self.frame_ids[0]), int(self.frame_ids[-1])] if self.n_frames else [0, 0],
                "wall_duration_s": cont["wall_duration_s"],
                "driving_seconds": cont["driving_seconds"],
                "distance_m": cont["distance_m"],
                "effective_hz": cont["effective_hz"],
                "override_frames": sum(1 for f in self.frames if f["override_active"]),
                "link_drop_frames": sum(
                    1 for f in self.frames
                    if (f["planner_running"] or f["is_driving"]) and (
                        not f["mcu_main_connected"] or not f["mcu_tof_connected"] or not f["stm32_front"] or not f["stm32_rear"] or not f["imu_online"]
                    )
                ),
                "file_size_mb": self.summary_raw.get("file_size_mb", 0.0),
            },
            "diagnostics": diagnostics,
            "kpis": kpis,
            "episodes_total": len(episodes),
            "episodes": episodes[:max_episodes],
            "mode_transitions_count": len(self.mode_transitions),
            "mcu_logs": self.mcu_logs,
            "labels": self.labels,
        }

    def inspect_window(
        self,
        start: float,
        end: float,
        by_time: bool = False,
        stride: int = 1,
    ) -> List[Dict[str, Any]]:
        """Returns compact frame summaries within a frame_id or sim_time window."""
        stride = max(1, int(stride))
        matched: List[Dict[str, Any]] = []
        for f in self.frames:
            key_val = f["sim_time"] if by_time else f["frame_id"]
            if start <= key_val <= end:
                matched.append(f)
        sliced = matched[::stride]

        rows: List[Dict[str, Any]] = []
        for f in sliced:
            gap_str = f"{f['gap'][0]:+.2f}m" if len(f["gap"]) >= 1 else "-"
            sh_str = f["shield_chosen"] or ("ON" if f["shield_active"] else "-")
            if f["shield_active"] and f["shield_reverse"]:
                sh_str += "(REV)"
            rows.append({
                "frame_id": f["frame_id"],
                "sim_time": round(f["sim_time"], 2),
                "mode": f["mode"],
                "v_cmd": round(f["v_cmd"], 2),
                "v_real": round(f["v_real"], 2),
                "steer_cmd_deg": round(f["steer_cmd_deg"], 1),
                "steer_actual_deg": round(f["steer_actual_deg"], 1),
                "f_tof_min": round(f["f_tof_min"], 2),
                "slip_ratio": round(f["slip_ratio"], 2),
                "slip_state": f["slip_state"],
                "plan_ms": round(f["plan_ms"], 2),
                "shield": sh_str,
                "gap": gap_str,
                "robot": _robot_short(f),
                "reasons": f["anomaly_reasons"],
            })
        return rows

    def inspect_mcu_400hz(
        self,
        start: float,
        end: float,
        by_time: bool = False,
        stride: int = 1,
    ) -> List[Dict[str, Any]]:
        """Returns 400 Hz MCU tick rows within a frame_id or sim_time window."""
        stride = max(1, int(stride))
        matched: List[Dict[str, Any]] = []
        for s in self.mcu_400hz:
            key_val = s["sim_time"] if by_time else s["frame_id"]
            if start <= key_val <= end:
                matched.append(s)
        sliced = matched[::stride]
        out: List[Dict[str, Any]] = []
        for s in sliced:
            fl = s["flags"]
            abs_wheels = "".join(
                name for bit, name in ((1, "FL"), (2, "FR"), (4, "RL"), (8, "RR")) if fl & bit
            ) or "-"
            tags = []
            if fl & 0x10:
                tags.append("CS")
            if fl & 0x20:
                tags.append("RAMP")
            if not (fl & 0x40):
                tags.append("NO_IMU")
            if not (fl & 0x80):
                tags.append("STOP")
            out.append({
                "sample_id": s["sample_id"],
                "frame_id": s["frame_id"],
                "sim_time": round(s["sim_time"], 3),
                "mcu_ts_ms": round(s["mcu_ts_us"] / 1000.0, 2),
                "driver_steer_deg": round(s["driver_steer_deg"], 1),
                "steer_actual_deg": round(s["steer_actual_deg"], 1),
                "delta_gyro_deg": round(s["delta_gyro_deg"], 1),
                "gyro_z": round(s["gyro_z"], 3),
                "omega_ref": round(s["omega_ref"], 3),
                "v_cmd": round(s["v_cmd"], 2),
                "v_est": round(s["v_est"], 2),
                "rpms": [s["fl_rpm"], s["fr_rpm"], s["rl_rpm"], s["rr_rpm"]],
                "slip_state": s["slip_state"],
                "abs": abs_wheels,
                "flags": ",".join(tags) if tags else "-",
            })
        return out

    def inspect_frame(self, frame_id: int, include_radar: bool = True) -> Dict[str, Any]:
        """Returns deep single-frame inspection plus optional 2D ASCII radar."""
        idx = self.frame_index_by_id.get(int(frame_id))
        if idx is None:
            raise KeyError(f"Frame {frame_id} not found in {self.db_path}")
        f = self.frames[idx]
        p = f["payload"]
        shield = p.get("shield") if isinstance(p.get("shield"), dict) else {}

        # Shield branch safety summary
        shield_branches = {}
        for branch in ("k1_left", "k1_right", "k2_left", "k2_right", "straight", "straight_mpc", "straight_zero"):
            s_key = f"{branch}_safe"
            if s_key in shield:
                shield_branches[branch] = bool(shield[s_key])

        # Corridor width samples along best_line (near/mid/far)
        corridor_samples: List[Dict[str, Any]] = []
        cl, cr, bl = f["corridor_left"], f["corridor_right"], f["best_line"]
        n_pts = min(len(cl), len(cr))
        if n_pts > 0:
            for label, pt_idx in (("near", 0), ("mid", n_pts // 2), ("far", n_pts - 1)):
                lx, ly = float(cl[pt_idx][0]), float(cl[pt_idx][1])
                rx, ry = float(cr[pt_idx][0]), float(cr[pt_idx][1])
                width = math.hypot(rx - lx, ry - ly)
                bx, by = (float(bl[pt_idx][0]), float(bl[pt_idx][1])) if pt_idx < len(bl) else (0.0, 0.0)
                corridor_samples.append({
                    "zone": label,
                    "idx": pt_idx,
                    "width_m": round(width, 3),
                    "left": [round(lx, 3), round(ly, 3)],
                    "right": [round(rx, 3), round(ry, 3)],
                    "best": [round(bx, 3), round(by, 3)],
                })

        tof_table = []
        for i, (name, mx, my, hdg) in enumerate(FRONT_TOF_SENSOR_RIG):
            tof_table.append({
                "ch": i,
                "name": name,
                "raw_m": round(f["tof_ranges_raw"][i], 3),
                "clean_m": round(f["tof_ranges"][i], 3),
                "heading_deg": round(math.degrees(hdg), 1),
            })

        out = {
            "frame_id": f["frame_id"],
            "timestamp": f["timestamp"],
            "sim_time": f["sim_time"],
            "driving_time": f["driving_time"],
            "is_driving": bool(f["is_driving"]),
            "mode": f["mode"],
            "status": f["status"],
            "recovery_state": f["recovery_state"],
            "motion": {
                "v_cmd": round(f["v_cmd"], 3),
                "v_tgt": round(f["v_tgt"], 3),
                "v_real": round(f["v_real"], 3),
                "steer_cmd_deg": round(f["steer_cmd_deg"], 2),
                "steer_actual_deg": round(f["steer_actual_deg"], 2),
                "servo_pulse_us": f["servo_pulse_us"],
                "pose": f["pose"],
            },
            "wheels": {
                "FL": {"cmd": round(f["fl_rpm_cmd"], 1), "act": round(f["fl_rpm_act"], 1), "err": round(f["fl_rpm_act"] - f["fl_rpm_cmd"], 1)},
                "FR": {"cmd": round(f["fr_rpm_cmd"], 1), "act": round(f["fr_rpm_act"], 1), "err": round(f["fr_rpm_act"] - f["fr_rpm_cmd"], 1)},
                "RL": {"cmd": round(f["rl_rpm_cmd"], 1), "act": round(f["rl_rpm_act"], 1), "err": round(f["rl_rpm_act"] - f["rl_rpm_cmd"], 1)},
                "RR": {"cmd": round(f["rr_rpm_cmd"], 1), "act": round(f["rr_rpm_act"], 1), "err": round(f["rr_rpm_act"] - f["rr_rpm_cmd"], 1)},
            },
            "imu": {
                "yaw_deg": round(f["yaw_deg"], 2),
                "pitch_deg": round(f["pitch_deg"], 2),
                "roll_deg": round(f["roll_deg"], 2),
                "gyro_z": round(f["gyro_z"], 3),
                "accel_fwd": round(f["accel_fwd"], 3),
                "accel_lat": round(f["accel_lat"], 3),
                "slip_state": f["slip_state"],
                "slip_ratio": round(f["slip_ratio"], 3),
                **{
                    k: (None if math.isnan(f[k]) else round(f[k], 3))
                    for k in ("slip_diff_err", "slip_axle_disc", "slip_accel_mismatch")
                },
            },
            "timing_ms": {
                "plan_ms": round(f["plan_ms"], 2),
                "step_ms": round(f["step_ms"], 2),
                "map_ms": round(f["map_ms"], 2),
                "scout_ms": round(f["scout_ms"], 2),
                "opt_prim_ms": round(f["opt_prim_ms"], 2),
                "opt_alt_ms": round(f["opt_alt_ms"], 2),
                "osqp_iters": f["osqp_iters"],
            },
            "shield": {
                "active": f["shield_active"],
                "chosen_name": f["shield_chosen"],
                "reverse_suggested": f["shield_reverse"],
                "branches_safe": shield_branches,
            },
            "planner": {
                "gap": f["gap"],
                "targets": f["targets"],
                "corridor_samples": corridor_samples,
                "best_line_len": len(f["best_line"]),
            },
            "links": {
                "mcu_main_connected": f["mcu_main_connected"],
                "mcu_tof_connected": f["mcu_tof_connected"],
                "stm32_front": f["stm32_front"],
                "stm32_rear": f["stm32_rear"],
                "imu_online": f["imu_online"],
                "override_active": f["override_active"],
                "fake_data": f["fake_data"],
                "planner_running": f["planner_running"],
                "is_on_ramp": f["is_on_ramp"],
                "is_wrong_way": f["is_wrong_way"],
            },
            "opponents": p.get("opponents") or [],
            "race": p.get("race") or {},
            "f_tof_min": round(f["f_tof_min"], 3),
            "anomaly_reasons": f["anomaly_reasons"],
            "tof_channels": tof_table,
            "mcu_msg": str(p.get("mcu_msg") or ""),
            "mcu_log": [str(x) for x in (p.get("mcu_log") or [])][-5:],
            "mcu_status": _mcu_status_line(p),
            "mcu_400hz_ticks": self.inspect_mcu_400hz(int(frame_id), int(frame_id)),
        }
        if include_radar:
            out["ascii_radar"] = render_ascii_radar(f)
        return out

    def query_frames(
        self,
        mode: Optional[str] = None,
        status: Optional[str] = None,
        flag: Optional[str] = None,
        driving_only: bool = False,
        shield_only: bool = False,
        wrong_way_only: bool = False,
        on_ramp_only: bool = False,
        link_drop_only: bool = False,
        robot_only: bool = False,
        robot_brake_only: bool = False,
        known_line_only: bool = False,
        min_v: Optional[float] = None,
        max_v: Optional[float] = None,
        max_tof: Optional[float] = None,
        min_slip: Optional[float] = None,
        min_plan_ms: Optional[float] = None,
        min_steer_err: Optional[float] = None,
        frame_range: Optional[Tuple[int, int]] = None,
        sim_range: Optional[Tuple[float, float]] = None,
        limit: int = 50,
    ) -> List[Dict[str, Any]]:
        """Filters frames across scalar and reconstructed telemetry fields."""
        mode_q = mode.upper() if mode else None
        status_q = status.upper() if status else None
        flag_q = flag.upper() if flag else None

        matches: List[Dict[str, Any]] = []
        for f in self.frames:
            if frame_range and not (frame_range[0] <= f["frame_id"] <= frame_range[1]):
                continue
            if sim_range and not (sim_range[0] <= f["sim_time"] <= sim_range[1]):
                continue
            if driving_only and f["is_driving"] != 1:
                continue
            if mode_q and mode_q not in f["mode"].upper():
                continue
            if status_q and status_q not in f["status"].upper():
                continue
            if flag_q and not any(flag_q in r.upper() for r in f["anomaly_reasons"]):
                continue
            if shield_only and not f["shield_active"]:
                continue
            if wrong_way_only and not f["is_wrong_way"]:
                continue
            if on_ramp_only and not f["is_on_ramp"]:
                continue
            if robot_only and not f["robot_sure"]:
                continue
            if robot_brake_only and not f["braking"]:
                continue
            if known_line_only and not f["on_line"]:
                continue
            if link_drop_only and not (
                not f["mcu_main_connected"]
                or not f["mcu_tof_connected"]
                or not f["stm32_front"]
                or not f["stm32_rear"]
                or not f["imu_online"]
            ):
                continue
            if min_v is not None and f["v_real"] < min_v:
                continue
            if max_v is not None and f["v_real"] > max_v:
                continue
            if max_tof is not None and f["f_tof_min"] > max_tof:
                continue
            if min_slip is not None and abs(f["slip_ratio"]) < min_slip:
                continue
            if min_plan_ms is not None and f["plan_ms"] < min_plan_ms:
                continue
            if min_steer_err is not None and abs(f["steer_actual_deg"] - f["steer_cmd_deg"]) < min_steer_err:
                continue

            matches.append({
                "frame_id": f["frame_id"],
                "sim_time": round(f["sim_time"], 2),
                "mode": f["mode"],
                "status": f["status"],
                "v_cmd": round(f["v_cmd"], 2),
                "v_real": round(f["v_real"], 2),
                "steer_cmd_deg": round(f["steer_cmd_deg"], 1),
                "steer_actual_deg": round(f["steer_actual_deg"], 1),
                "f_tof_min": round(f["f_tof_min"], 2),
                "slip_ratio": round(f["slip_ratio"], 2),
                "plan_ms": round(f["plan_ms"], 2),
                "shield": f["shield_chosen"] or ("ON" if f["shield_active"] else "-"),
                "robot": _robot_short(f),
                "reasons": f["anomaly_reasons"],
            })
            if len(matches) >= limit:
                break
        return matches

    def export_bundle(
        self,
        out_dir: Optional[str | Path] = None,
        formats: Sequence[str] = ("md", "json", "csv", "npz", "parquet"),
    ) -> Dict[str, str]:
        """Exports AI digest + flattened CSV + typed NPZ (+ optional Parquet) bundle."""
        stem = Path(self.db_path).stem
        dest = Path(out_dir) if out_dir else (AI_EXPORTS_DIR / stem)
        dest.mkdir(parents=True, exist_ok=True)

        req_formats = {str(fmt).strip().lower() for fmt in formats}
        outputs: Dict[str, str] = {"out_dir": str(dest)}
        digest = self.build_digest()

        if "md" in req_formats:
            md_path = dest / "report.md"
            md_path.write_text(format_digest_markdown(digest), encoding="utf-8")
            outputs["md"] = str(md_path)

        if "json" in req_formats:
            json_path = dest / "digest.json"
            json_path.write_text(json.dumps(digest, indent=2), encoding="utf-8")
            outputs["json"] = str(json_path)

        scalar_cols = [
            "frame_id", "timestamp", "sim_time", "driving_time", "is_driving",
            "mode", "status", "v_cmd", "v_tgt", "v_real",
            "steer_cmd_deg", "steer_actual_deg",
            "fl_rpm_cmd", "fr_rpm_cmd", "rl_rpm_cmd", "rr_rpm_cmd",
            "fl_rpm_act", "fr_rpm_act", "rl_rpm_act", "rr_rpm_act",
            "yaw_deg", "pitch_deg", "roll_deg", "gyro_z", "accel_fwd", "accel_lat",
            "slip_state", "slip_ratio", "slip_diff_err", "slip_axle_disc", "slip_accel_mismatch",
            "plan_ms", "step_ms", "map_ms", "scout_ms",
            "opt_prim_ms", "opt_alt_ms", "osqp_iters", "servo_pulse_us", "f_tof_min",
            "anomaly_flags", "shield_active", "is_on_ramp", "is_wrong_way",
            "mcu_main_connected", "mcu_tof_connected", "stm32_front", "stm32_rear",
            "imu_online", "override_active",
            "robots", "robot_sure", "robot_dist", "robot_closing", "robot_speed", "braking", "moving",
            "walls_trusted", "has_map", "map_good", "map_fit", "line", "lap_robot_gap", "lap_robot_speed",
        ]

        if "csv" in req_formats:
            csv_path = dest / "frames.csv"
            with open(csv_path, "w", newline="", encoding="utf-8") as fh:
                writer = csv.writer(fh)
                tof_cols = [f"tof_raw_{i}" for i in range(16)]
                writer.writerow(scalar_cols + tof_cols)
                for f in self.frames:
                    row = [
                        int(f[c]) if isinstance(f[c], bool) else f[c]
                        for c in scalar_cols
                    ] + [round(x, 3) for x in f["tof_ranges_raw"]]
                    writer.writerow(row)
            outputs["csv"] = str(csv_path)
            if self.mcu_400hz:
                m400_csv = dest / "mcu_400hz.csv"
                m400_cols = [
                    "sample_id", "frame_id", "step_counter", "timestamp", "sim_time", "mcu_ts_us",
                    "driver_steer_deg", "steer_actual_deg", "delta_gyro_deg",
                    "gyro_z", "omega_ref", "v_cmd", "v_est",
                    "fl_rpm", "fr_rpm", "rl_rpm", "rr_rpm", "slip_state", "flags",
                ]
                with open(m400_csv, "w", newline="", encoding="utf-8") as fh:
                    w400 = csv.writer(fh)
                    w400.writerow(m400_cols)
                    for s in self.mcu_400hz:
                        w400.writerow([s[c] for c in m400_cols])
                outputs["mcu_400hz_csv"] = str(m400_csv)

        if "npz" in req_formats:
            n = self.n_frames
            best_arr = np.full((n, 31, 2), np.nan, dtype=np.float32)
            cl_arr = np.full((n, 31, 2), np.nan, dtype=np.float32)
            cr_arr = np.full((n, 31, 2), np.nan, dtype=np.float32)
            pose_arr = np.full((n, 3), np.nan, dtype=np.float32)

            for i, f in enumerate(self.frames):
                for src, dst in (
                    (f["best_line"], best_arr),
                    (f["corridor_left"], cl_arr),
                    (f["corridor_right"], cr_arr),
                ):
                    for j, pt in enumerate(src[:31]):
                        if isinstance(pt, (list, tuple)) and len(pt) >= 2:
                            dst[i, j, 0] = _safe_float(pt[0], math.nan)
                            dst[i, j, 1] = _safe_float(pt[1], math.nan)
                if isinstance(f["pose"], (list, tuple)) and len(f["pose"]) >= 3:
                    pose_arr[i, 0] = _safe_float(f["pose"][0], math.nan)
                    pose_arr[i, 1] = _safe_float(f["pose"][1], math.nan)
                    pose_arr[i, 2] = _safe_float(f["pose"][2], math.nan)

            npz_path = dest / "arrays.npz"
            np.savez_compressed(
                npz_path,
                frame_id=self.frame_ids,
                timestamp=self.timestamps,
                sim_time=self.sim_times,
                driving_time=np.array([f["driving_time"] for f in self.frames], dtype=np.float64),
                is_driving=self.is_driving,
                mode=np.array([f["mode"] for f in self.frames]),
                status=np.array([f["status"] for f in self.frames]),
                v_cmd=self.v_cmd,
                v_tgt=self.v_tgt,
                v_real=self.v_real,
                steer_cmd_deg=self.steer_cmd,
                steer_actual_deg=self.steer_act,
                rpms_cmd=self.rpms_cmd,
                rpms_act=self.rpms_act,
                yaw_deg=np.array([f["yaw_deg"] for f in self.frames], dtype=np.float64),
                pitch_deg=self.pitch_deg,
                roll_deg=self.roll_deg,
                gyro_z=self.gyro_z,
                accel_fwd=self.accel_fwd,
                accel_lat=self.accel_lat,
                slip_ratio=self.slip_ratio,
                slip_diff_err=np.array([f["slip_diff_err"] for f in self.frames], dtype=np.float64),
                slip_axle_disc=np.array([f["slip_axle_disc"] for f in self.frames], dtype=np.float64),
                slip_accel_mismatch=np.array([f["slip_accel_mismatch"] for f in self.frames], dtype=np.float64),
                plan_ms=self.plan_ms,
                step_ms=self.step_ms,
                map_ms=self.map_ms,
                scout_ms=self.scout_ms,
                f_tof_min=self.f_tof_min,
                anomaly_flags=np.array([f["anomaly_flags"] for f in self.frames], dtype=np.int32),
                shield_active=self.shield_active,
                is_on_ramp=self.is_on_ramp,
                is_wrong_way=self.is_wrong_way,
                robots=np.array([f["robots"] for f in self.frames], dtype=np.int8),
                robot_sure=np.array([f["robot_sure"] for f in self.frames]),
                robot_dist=np.array([f["robot_dist"] for f in self.frames], dtype=np.float64),
                robot_speed=np.array([f["robot_speed"] for f in self.frames], dtype=np.float64),
                braking_for_robot=np.array([f["braking"] for f in self.frames]),
                walls_trusted=np.array([f["walls_trusted"] for f in self.frames]),
                on_known_line=np.array([f["on_line"] for f in self.frames]),
                tof_ranges=self.tof_ranges,
                tof_ranges_raw=self.tof_ranges_raw,
                best_line=best_arr,
                corridor_left=cl_arr,
                corridor_right=cr_arr,
                pose=pose_arr,
            )
            outputs["npz"] = str(npz_path)
            if self.mcu_400hz:
                m400_npz = dest / "mcu_400hz.npz"
                np.savez_compressed(
                    m400_npz,
                    sample_id=np.array([s["sample_id"] for s in self.mcu_400hz], dtype=np.int64),
                    frame_id=np.array([s["frame_id"] for s in self.mcu_400hz], dtype=np.int64),
                    step_counter=np.array([s["step_counter"] for s in self.mcu_400hz], dtype=np.int64),
                    timestamp=np.array([s["timestamp"] for s in self.mcu_400hz], dtype=np.float64),
                    sim_time=np.array([s["sim_time"] for s in self.mcu_400hz], dtype=np.float64),
                    mcu_ts_us=np.array([s["mcu_ts_us"] for s in self.mcu_400hz], dtype=np.uint32),
                    driver_steer_deg=np.array([s["driver_steer_deg"] for s in self.mcu_400hz], dtype=np.float32),
                    steer_actual_deg=np.array([s["steer_actual_deg"] for s in self.mcu_400hz], dtype=np.float32),
                    delta_gyro_deg=np.array([s["delta_gyro_deg"] for s in self.mcu_400hz], dtype=np.float32),
                    gyro_z=np.array([s["gyro_z"] for s in self.mcu_400hz], dtype=np.float32),
                    omega_ref=np.array([s["omega_ref"] for s in self.mcu_400hz], dtype=np.float32),
                    v_cmd=np.array([s["v_cmd"] for s in self.mcu_400hz], dtype=np.float32),
                    v_est=np.array([s["v_est"] for s in self.mcu_400hz], dtype=np.float32),
                    rpms_act=np.array([[s["fl_rpm"], s["fr_rpm"], s["rl_rpm"], s["rr_rpm"]] for s in self.mcu_400hz], dtype=np.int16),
                    slip_state=np.array([s["slip_state"] for s in self.mcu_400hz]),
                    flags=np.array([s["flags"] for s in self.mcu_400hz], dtype=np.uint8),
                )
                outputs["mcu_400hz_npz"] = str(m400_npz)

        if "parquet" in req_formats:
            try:
                import pyarrow  # noqa: F401
                import pandas as pd

                records = []
                for f in self.frames:
                    d = {c: (int(f[c]) if isinstance(f[c], bool) else f[c]) for c in scalar_cols}
                    for i in range(16):
                        d[f"tof_raw_{i}"] = round(f["tof_ranges_raw"][i], 3)
                    records.append(d)
                pq_path = dest / "frames.parquet"
                pd.DataFrame.from_records(records).to_parquet(pq_path, index=False, engine="pyarrow")
                outputs["parquet"] = str(pq_path)
            except ImportError:
                outputs["parquet"] = "skipped (pyarrow not installed)"
            except Exception as exc:
                outputs["parquet"] = f"skipped ({exc})"

        return outputs


def _robot_short(frame: Dict[str, Any]) -> str:
    """Nearest robot for the tables: distance, "?" = not sure yet, "BRK" = braking for it."""
    if frame["robot_dist"] is None:
        return "BRK" if frame["braking"] else "-"
    return f"{frame['robot_dist']:.2f}m{'' if frame['robot_sure'] else '?'}{' BRK' if frame['braking'] else ''}"


def render_ascii_radar(
    frame: Dict[str, Any],
    width: int = 49,
    height: int = 23,
) -> str:
    """
    Renders a 2D car-frame top-down ASCII radar (+Y up/forward, +X right).
    Bounds: x in [-1.25, +1.25] m, y in [0.0, 2.20] m.
    Legend: A=car (0,0), #=ToF hit, <=corridor_left, >=corridor_right, *=best_line, G=gap/target, !=shield,
    R=robot, r=robot not sure yet, w=known or learned wall, o=known pillar, L=known racing line.
    """
    x_min, x_max = -1.25, 1.25
    y_min, y_max = 0.0, 2.20
    grid = [[" " for _ in range(width)] for _ in range(height)]

    def _plot(x: float, y: float, ch: str, overwrite: bool = True):
        if not (math.isfinite(x) and math.isfinite(y)):
            return
        if x < x_min or x > x_max or y < y_min or y > y_max:
            return
        col = int(round((x - x_min) / (x_max - x_min) * (width - 1)))
        row = int(round((y_max - y) / (y_max - y_min) * (height - 1)))
        col = max(0, min(width - 1, col))
        row = max(0, min(height - 1, row))
        if overwrite or grid[row][col] == " ":
            grid[row][col] = ch

    # Subtle centerline guide
    mid_col = int(round((0.0 - x_min) / (x_max - x_min) * (width - 1)))
    for r in range(height):
        grid[r][mid_col] = ":"

    # What the robot knows about the track, under everything seen now
    payload = frame.get("payload") if isinstance(frame.get("payload"), dict) else {}
    drawing = payload.get("race_drawing") or {}
    for pts, ch in (*((w, "w") for w in drawing.get("learned_walls") or []),
                    *((w, "w") for w in drawing.get("known_walls") or []),
                    (drawing.get("known_pillars") or [], "o"), (drawing.get("known_line") or [], "L")):
        for pt in pts:
            if pt is not None:
                _plot(_safe_float(pt[0]), _safe_float(pt[1]), ch)

    # Corridor boundaries
    for pt in frame.get("corridor_left") or []:
        if isinstance(pt, (list, tuple)) and len(pt) >= 2:
            _plot(_safe_float(pt[0]), _safe_float(pt[1]), "<")
    for pt in frame.get("corridor_right") or []:
        if isinstance(pt, (list, tuple)) and len(pt) >= 2:
            _plot(_safe_float(pt[0]), _safe_float(pt[1]), ">")

    # Best line trajectory
    for pt in frame.get("best_line") or []:
        if isinstance(pt, (list, tuple)) and len(pt) >= 2:
            _plot(_safe_float(pt[0]), _safe_float(pt[1]), "*")

    # Active shield trajectory if engaged
    shield = payload.get("shield") if isinstance(payload.get("shield"), dict) else {}
    if shield.get("active"):
        chosen_name = shield.get("chosen_name")
        if chosen_name and isinstance(shield.get(chosen_name), list):
            for pt in shield[chosen_name]:
                if isinstance(pt, (list, tuple)) and len(pt) >= 2:
                    _plot(_safe_float(pt[0]), _safe_float(pt[1]), "!")

    # Gap / primary target
    targets = frame.get("targets") or []
    if targets and isinstance(targets[0], (list, tuple)) and len(targets[0]) >= 2:
        _plot(_safe_float(targets[0][0]), _safe_float(targets[0][1]), "G")
    elif isinstance(frame.get("gap"), (list, tuple)) and len(frame["gap"]) >= 2:
        _plot(_safe_float(frame["gap"][0]), _safe_float(frame["gap"][1]), "G")

    # 16 cross-eyed ToF obstacle hits
    tof_vals = frame.get("tof_ranges") or frame.get("tof_ranges_raw") or []
    for i, (_, mx, my, hdg) in enumerate(FRONT_TOF_SENSOR_RIG):
        if i >= len(tof_vals):
            break
        d = _safe_float(tof_vals[i], 0.0)
        if 0.01 < d < 1.78:
            hx = mx + d * math.cos(hdg)
            hy = my + d * math.sin(hdg)
            _plot(hx, hy, "#")

    for o in payload.get("opponents") or []:
        _plot(_safe_float(o["x"]), _safe_float(o["y"]), "R" if o["sure"] else "r")

    # Vehicle origin
    _plot(0.0, 0.0, "A")

    lines = [
        f"Top-Down Radar (Frame #{frame['frame_id']} | mode={frame['mode']} | x=[-1.25..+1.25]m, y=[0..2.2]m)",
        "+" + "-" * width + "+",
    ]
    for r, row_chars in enumerate(grid):
        y_val = y_max - r / max(1, height - 1) * (y_max - y_min)
        suffix = f" {y_val:.1f}m" if r in (0, height // 2, height - 1) else ""
        lines.append("|" + "".join(row_chars) + "|" + suffix)
    lines.append("+" + "-" * width + "+")
    lines.append("Legend: A=robot  #=ToF hit  <=left_wall  >=right_wall  *=best_line  G=target/gap  !=shield"
                 "  R=robot (r=not sure)  w=known wall  o=pillar  L=known line")
    return "\n".join(lines)


def compare_sessions(db_a: str | Path, db_b: str | Path) -> Dict[str, Any]:
    """Computes side-by-side KPI deltas and config/git diff between session A and session B."""
    sa = FlightSession(db_a)
    sb = FlightSession(db_b)
    da = sa.build_digest()
    db = sb.build_digest()

    ka, kb = da["kpis"], db["kpis"]
    ca, cb = ka["continuity"], kb["continuity"]

    def _rate_per_min(ep_list: List[Dict[str, Any]], cat: str, drv_s: float) -> float:
        cnt = sum(1 for e in ep_list if e["category"] == cat)
        return round(cnt / max(1e-3, drv_s / 60.0), 2)

    eps_a = sa.extract_episodes()
    eps_b = sb.extract_episodes()

    metrics = [
        ("Driving Seconds (s)", ca["driving_seconds"], cb["driving_seconds"]),
        ("Distance (m)", ca["distance_m"], cb["distance_m"]),
        ("Mean Speed v_real (m/s)", ka.get("v_real", {}).get("mean", 0.0), kb.get("v_real", {}).get("mean", 0.0)),
        ("Max Speed v_real (m/s)", ka.get("v_real", {}).get("max", 0.0), kb.get("v_real", {}).get("max", 0.0)),
        ("Speed RMSE (m/s)", ka.get("v_err_rmse", 0.0), kb.get("v_err_rmse", 0.0)),
        ("Steer RMSE (deg)", ka.get("steer_err_rmse", 0.0), kb.get("steer_err_rmse", 0.0)),
        ("Plan Time p95 (ms)", ka.get("timing_ms", {}).get("plan_ms", {}).get("p95", 0.0), kb.get("timing_ms", {}).get("plan_ms", {}).get("p95", 0.0)),
        ("Shield Active (%)", ka.get("shield_pct", 0.0), kb.get("shield_pct", 0.0)),
        ("On-Ramp (%)", ka.get("imu", {}).get("is_on_ramp_pct", 0.0), kb.get("imu", {}).get("is_on_ramp_pct", 0.0)),
        ("Robot Ahead (%)", ka.get("race", {}).get("robot_pct", 0.0), kb.get("race", {}).get("robot_pct", 0.0)),
        ("Brakes For Robot", ka.get("race", {}).get("brake_for_robot_times", 0), kb.get("race", {}).get("brake_for_robot_times", 0)),
        ("On Known Line (%)", ka.get("race", {}).get("on_line_pct", 0.0), kb.get("race", {}).get("on_line_pct", 0.0)),
        ("Emergency Eps / min", _rate_per_min(eps_a, "EMERGENCY_RECOVERY", ca["driving_seconds"]), _rate_per_min(eps_b, "EMERGENCY_RECOVERY", cb["driving_seconds"])),
        ("Shield Eps / min", _rate_per_min(eps_a, "SHIELD_EVADE", ca["driving_seconds"]), _rate_per_min(eps_b, "SHIELD_EVADE", cb["driving_seconds"])),
        ("Stall Eps / min", _rate_per_min(eps_a, "STALL", ca["driving_seconds"]), _rate_per_min(eps_b, "STALL", cb["driving_seconds"])),
    ]
    m4a, m4b = ka.get("mcu_400hz"), kb.get("mcu_400hz")
    if isinstance(m4a, dict) and isinstance(m4b, dict):
        metrics.extend([
            ("400 Hz drv->gyro lag (ms)", m4a.get("lag_driver_to_gyro_ms", 0.0), m4b.get("lag_driver_to_gyro_ms", 0.0)),
            ("400 Hz |delta_gyro| p95 (deg)", m4a.get("delta_gyro_abs_deg", {}).get("p95", 0.0), m4b.get("delta_gyro_abs_deg", {}).get("p95", 0.0)),
            ("400 Hz Steer Wobble 1.5-6Hz (%)", m4a.get("steer_wobble_1p5_6hz_pct", 0.0), m4b.get("steer_wobble_1p5_6hz_pct", 0.0)),
        ])

    comparisons = []
    for name, va, vb in metrics:
        delta = round(float(vb) - float(va), 3)
        pct = round(delta / abs(float(va)) * 100.0, 1) if abs(float(va)) > 1e-6 else None
        comparisons.append({"metric": name, "a": va, "b": vb, "delta": delta, "pct_change": pct})

    all_modes = sorted(set(ka.get("modes", {})) | set(kb.get("modes", {})))
    mode_shares = []
    na = max(1, sa.n_frames)
    nb = max(1, sb.n_frames)
    for m in all_modes:
        pa = round(ka.get("modes", {}).get(m, 0) / na * 100.0, 1)
        pb = round(kb.get("modes", {}).get(m, 0) / nb * 100.0, 1)
        mode_shares.append({"mode": m, "a_pct": pa, "b_pct": pb, "delta_pct": round(pb - pa, 1)})

    return {
        "session_a": da["session"],
        "session_b": db["session"],
        "metrics": comparisons,
        "mode_shares": mode_shares,
        "git_diff": {
            "a": da["session"].get("git_commit", ""),
            "b": db["session"].get("git_commit", ""),
        },
        "config_diff": _diff_dicts(sa.config, sb.config),
    }


def _diff_dicts(a: Dict[str, Any], b: Dict[str, Any], prefix: str = "") -> List[Dict[str, Any]]:
    diffs: List[Dict[str, Any]] = []
    for k in sorted(set(a) | set(b)):
        key_path = f"{prefix}.{k}" if prefix else str(k)
        va, vb = a.get(k), b.get(k)
        if isinstance(va, dict) and isinstance(vb, dict):
            diffs.extend(_diff_dicts(va, vb, key_path))
        elif va != vb:
            diffs.append({"key": key_path, "a": va, "b": vb})
    return diffs


# ==============================================================================
# COMPACT MARKDOWN / TABLE FORMATTERS FOR AI & TERMINAL INGESTION
# ==============================================================================

def format_digest_markdown(digest: Dict[str, Any]) -> str:
    s = digest["session"]
    k = digest["kpis"]
    diags = digest["diagnostics"]
    eps = digest["episodes"]

    lines: List[str] = []
    lines.append(f"# Flight Debug Digest: {s['filename']}")
    lines.append("")
    lines.append("## 1. Session Overview")
    lines.append(
        f"- **Session ID**: `{s['session_id']}` | **Schema**: v{s['schema_version']} | "
        f"**Git**: `{s['git_commit'] or 'unknown'}` | **Size**: {s['file_size_mb']} MB"
    )
    m400_note = f" | **400 Hz ticks**: {s['mcu_400hz_samples']}" if s.get("mcu_400hz_samples") else ""
    lines.append(
        f"- **Frames**: {s['total_frames']} total (`{s['frame_range'][0]}..{s['frame_range'][1]}`), "
        f"{s['driving_frames']} driving | **Rate**: {s['effective_hz']} Hz{m400_note}"
    )
    lines.append(
        f"- **Duration & Distance**: {s['wall_duration_s']}s wall, {s['driving_seconds']}s driving, "
        f"est. **{s['distance_m']} m**"
    )
    lines.append(
        f"- **Authority / Links**: override_active={s['override_frames']} frames | "
        f"active_link_drops={s['link_drop_frames']} frames | incidents={digest['episodes_total']}"
    )
    lines.append("")

    lines.append("## 2. Automated Diagnostics")
    if not diags:
        lines.append("- `[INFO]` No significant faults detected.")
    else:
        for d in diags:
            samp = f" (frames: {d['sample_frames']})" if d["sample_frames"] else ""
            lines.append(f"- **[{d['severity']}] `{d['code']}`**: {d['title']}{samp}")
            lines.append(f"  - {d['evidence']}")
    lines.append("")

    lines.append("## 3. KPI Summary")
    lines.append("| Subsystem | Metric | Value |")
    lines.append("| :--- | :--- | :--- |")
    if k.get("v_real"):
        vr = k["v_real"]
        vc = k["v_cmd"]
        lines.append(f"| Speed | v_real (min/mean/p95/max) | {vr['min']} / {vr['mean']} / {vr['p95']} / {vr['max']} m/s (cmd mean={vc['mean']}, RMSE={k['v_err_rmse']}) |")
        lines.append(f"| Steering | tracking RMSE | {k['steer_err_rmse']} deg |")
        rm = k["rpm_act_abs_mean"]
        re = k["rpm_tracking_mae"]
        lines.append(f"| Wheels | mean |RPM_act| | FL={rm['FL']}, FR={rm['FR']}, RL={rm['RL']}, RR={rm['RR']} (MAE: {re['FL']}/{re['FR']}/{re['RL']}/{re['RR']}) |")
        imu = k["imu"]
        lines.append(f"| IMU / Ramp | pitch / |gyro_z| / |a_lat| | pitch={imu['pitch_deg']['mean']} [{imu['pitch_deg']['min']}..{imu['pitch_deg']['max']}] deg, gyro_z_p95={imu['gyro_z']['p95']}, a_lat_p95={imu['accel_lat']['p95']}, on_ramp={imu['is_on_ramp_pct']}% |")
        tm = k["timing_ms"]
        lines.append(f"| Timing (ms) | plan / step / map / scout | plan={tm['plan_ms']['mean']}/{tm['plan_ms']['p95']}/{tm['plan_ms']['max']}, step={tm['step_ms']['mean']}/{tm['step_ms']['p95']}/{tm['step_ms']['max']}, map={tm['map_ms']['mean']}, scout={tm['scout_ms']['mean']} |")
        lines.append(f"| Safety | f_tof_min / shield / wrong_way | tof_min={k['f_tof_min']['min']} (p95={k['f_tof_min']['p95']}), shield={k['shield_pct']}%, wrong_way={k['wrong_way_frames']}f |")
        ra = k["race"]
        near = "-" if ra["robot_min_dist_m"] is None else f"{ra['robot_min_dist_m']}m"
        lines.append(f"| Other robots | seen / nearest / braked for | {ra['robot_pct']}% of driving ({ra['robot_sightings']}x), nearest={near}, braked instead of reversing {ra['brake_for_robot_times']}x |")
        scout = {None: "unknown", True: "path scout", False: "ray scout"}[ra["path_scout"]]
        known = f"own place on the map {ra['map_good_pct']}%, on the known line {ra['on_line_pct']}%" if ra["has_map"] else "no map"
        lines.append(f"| Track knowledge | learned walls / map / scout | learned walls used {ra['learned_walls_pct']}%, {known}, {scout} |")
    m4 = k.get("mcu_400hz")
    if isinstance(m4, dict):
        dg = m4["delta_gyro_abs_deg"]
        ab = m4["abs_active_pct"]
        sl = m4["slip_pct"]
        lines.append(
            f"| MCU 400 Hz | rate / gaps / true lags | {m4['samples']} ticks @ {m4['effective_hz']} Hz (gaps>5ms={m4['gap_gt5ms_count']}), "
            f"lags: drv->act={m4['lag_driver_to_act_ms']}ms, drv->gyro={m4['lag_driver_to_gyro_ms']}ms, "
            f"act->gyro={m4['lag_act_to_gyro_ms']}ms, v_cmd->v_est={m4['lag_vcmd_to_vest_ms']}ms |"
        )
        lines.append(
            f"| E-Diff 400 Hz | delta_gyro / slip / ABS / wobble | |dg|={dg['mean']}/{dg['p95']}/{dg['max']} deg (>4deg={m4['delta_gyro_gt4_pct']}%), "
            f"CS={m4['countersteer_pct']}%, OS={sl['OVERSTEER']}% US={sl['UNDERSTEER']}%, "
            f"ABS={ab['FL']}/{ab['FR']}/{ab['RL']}/{ab['RR']}%, wob={m4['steer_wobble_1p5_6hz_pct']}% (peak {m4['steer_peak_hz']}Hz) |"
        )
    top_modes = ", ".join(f"{m}:{cnt}" for m, cnt in list(k.get("modes", {}).items())[:8])
    top_status = ", ".join(f"{st}:{cnt}" for st, cnt in list(k.get("statuses", {}).items())[:6])
    lines.append(f"| Modes | distribution | {top_modes} |")
    lines.append(f"| Status | planner status | {top_status} |")
    lines.append("")

    lines.append(f"## 4. Top Incident Episodes ({len(eps)} shown of {digest['episodes_total']})")
    if not eps:
        lines.append("- None detected.")
    else:
        lines.append("| ID | Severity | Category | Frames | Sim t (s) | Dur | min_tof | v_real | Modes | Lead-in -> Outcome |")
        lines.append("| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |")
        for e in eps:
            pm = e["peak_metrics"]
            m_str = "->".join(e["modes_visited"][:3]) + ("..." if len(e["modes_visited"]) > 3 else "")
            li = e["lead_in"]
            oc = e["outcome"]
            lo_str = f"{li['mode']}({li['v_real']}m/s) -> {oc['mode']}({oc['v_real']}m/s)"
            lines.append(
                f"| {e['episode_id']} | {e['severity']} | {e['category']} | {e['start_frame']}..{e['end_frame']} ({e['frame_count']}f) | "
                f"{e['sim_start']}..{e['sim_end']} | {e['duration_s']}s | {pm['min_f_tof']}m | {pm['min_v_real']}..{pm['max_v_real']} | {m_str} | {lo_str} |"
            )
    lines.append("")

    lines.append("## 5. ToF 16-Channel Health")
    chs = k.get("tof_channels") or []
    if chs:
        left_meds = [f"{c['ch']}:{c['median']:.2f}" for c in chs[:8]]
        right_meds = [f"{c['ch']}:{c['median']:.2f}" for c in chs[8:]]
        lines.append(f"- **Left Pod (0..7) medians (m)**: {', '.join(left_meds)}")
        lines.append(f"- **Right Pod (8..15) medians (m)**: {', '.join(right_meds)}")
        bad = [c for c in chs if c["zero_pct"] > 5.0]
        if bad:
            lines.append("- **Non-trivial zero readings (>5%)**: " + ", ".join(f"ch{c['ch']}={c['zero_pct']}%" for c in bad))
    lines.append("")

    lines.append("## 6. Deduplicated MCU / System Logs")
    logs = digest.get("mcu_logs") or []
    non_servo = [m for m in logs if not m["message"].startswith('{"pin":')]
    shown = non_servo[:20] if non_servo else logs[:20]
    if not shown:
        lines.append("- None recorded.")
    else:
        for m in shown:
            lines.append(f"- `f#{m['frame_id']} (t={m['sim_time']}s)` [{m['severity']}] {m['message']}")
        if len(logs) > len(shown):
            lines.append(f"- _({len(logs) - len(shown)} additional log entries omitted; see --json or export)_")
    lines.append("")

    if digest.get("labels"):
        lines.append("## 7. Stored Labels")
        for lbl in digest["labels"]:
            lines.append(f"- `#{lbl['start_frame']}..#{lbl['end_frame']}` **{lbl['tag']}** ({lbl['author']}): {lbl['note']}")
        lines.append("")

    if eps:
        lines.append("## 8. Next Drill-Down Commands")
        lead_frames = max(15, int(round(1.5 * (s["effective_hz"] or 60.0))))
        for e in eps[:2]:
            w0 = max(1, e["start_frame"] - lead_frames)
            w1 = e["end_frame"] + 15
            lines.append(f"- `python tools/ai_debug_suite.py window \"{s['db_path']}\" {w0} {w1}`  # Inspect {e['episode_id']} ({e['category']} + ~1.5s lead-in)")
            lines.append(f"- `python tools/ai_debug_suite.py frame \"{s['db_path']}\" {e['start_frame']}`  # Radar at episode start")
    return "\n".join(lines)


def format_episodes_markdown(episodes: List[Dict[str, Any]], db_name: str) -> str:
    lines = [f"# Incident Episodes: {db_name} ({len(episodes)} total)", ""]
    if not episodes:
        lines.append("No incident episodes matched filters.")
        return "\n".join(lines)
    for e in episodes:
        pm = e["peak_metrics"]
        li = e["lead_in"]
        oc = e["outcome"]
        lines.append(
            f"### {e['episode_id']} [{e['severity']}] {e['category']} — frames {e['start_frame']}..{e['end_frame']} "
            f"({e['frame_count']}f, {e['duration_s']}s, sim_t={e['sim_start']}..{e['sim_end']}s)"
        )
        lines.append(
            f"- **Modes**: {' -> '.join(e['modes_visited'])} | **Peaks**: min_tof={pm['min_f_tof']}m, "
            f"v_real=[{pm['min_v_real']}..{pm['max_v_real']}] m/s, max|steer|={pm['max_abs_steer']} deg, "
            f"max|slip|={pm['max_abs_slip']}, max_plan={pm['max_plan_ms']} ms, max_step={pm['max_step_ms']} ms"
        )
        lines.append(
            f"- **Lead-in (#{li['frame_id']})**: {li['mode']} v={li['v_real']}m/s str={li['steer_deg']}deg tof={li['f_tof_min']}m -> "
            f"**Outcome (#{oc['frame_id']})**: {oc['mode']} v={oc['v_real']}m/s str={oc['steer_deg']}deg tof={oc['f_tof_min']}m"
        )
        if e["mcu_logs"]:
            lines.append("- **Logs**: " + " | ".join(f"f#{m['frame_id']}: {m['message']}" for m in e["mcu_logs"][:3]))
        lines.append("")
    return "\n".join(lines)


def format_window_table(rows: List[Dict[str, Any]]) -> str:
    if not rows:
        return "(no frames in range)"
    header = "  fid |  sim_t | mode                    | v_cmd / real | str c /  a | f_tof |  slip | plan_ms | shield        | gap     | robot      | flags"
    sep = "-" * len(header)
    out = [header, sep]
    for r in rows:
        fl = ",".join(r["reasons"]) if r["reasons"] else "-"
        out.append(
            f"{r['frame_id']:5d} | {r['sim_time']:6.2f} | {r['mode']:<23} | "
            f"{r['v_cmd']:5.2f} /{r['v_real']:5.2f} | {r['steer_cmd_deg']:5.1f} /{r['steer_actual_deg']:5.1f} | "
            f"{r['f_tof_min']:5.2f} | {r['slip_ratio']:5.2f} | {r['plan_ms']:7.2f} | "
            f"{r['shield']:<13} | {r['gap']:<7} | {r['robot']:<10} | {fl}"
        )
    return "\n".join(out)


def format_mcu_400hz_table(rows: List[Dict[str, Any]]) -> str:
    if not rows:
        return "(no 400 Hz MCU samples in range)"
    header = "  fid |  mcu_ms | drv /  act /   dg | gyro / oref | v_cmd / v_est | FL /  FR /  RL /  RR | slip       | ABS      | flags"
    sep = "-" * len(header)
    out = [header, sep]
    for r in rows:
        fl, fr, rl, rr = r["rpms"]
        out.append(
            f"{r['frame_id']:5d} | {r['mcu_ts_ms']:7.1f} | "
            f"{r['driver_steer_deg']:5.1f}/{r['steer_actual_deg']:5.1f}/{r['delta_gyro_deg']:+5.1f} | "
            f"{r['gyro_z']:+5.2f}/{r['omega_ref']:+5.2f} | "
            f"{r['v_cmd']:5.2f}/{r['v_est']:5.2f} | "
            f"{fl:4d}/{fr:4d}/{rl:4d}/{rr:4d} | "
            f"{r['slip_state']:<10} | {r['abs']:<8} | {r['flags']}"
        )
    return "\n".join(out)


def _mcu_status_line(payload: Dict[str, Any]) -> str:
    """STM32 axle status, ToF sensors and ESP32 stop state (.flog v3+ and live .db recordings)."""
    parts = []
    stm32 = payload.get("stm32_telem")
    if isinstance(stm32, dict):
        for name in ("front", "rear"):
            axle = stm32.get(name) or {}
            if not axle.get("online"):
                parts.append(f"stm32_{name}=offline")
                continue
            bad = [k for k in ("m1_fault", "m2_fault", "stall_warning", "calib_active") if axle.get(k)]
            bad += [f"no_{k}" for k in ("m1_enabled", "m2_enabled", "enc1_ok", "enc2_ok") if not axle.get(k)]
            parts.append(f"stm32_{name}={'+'.join(bad) or 'ok'}")
    sensors = payload.get("tof_sensor_online")
    if isinstance(sensors, dict):
        down = [sid for sid, ok in sensors.items() if not ok]
        parts.append(f"tof_offline={','.join(down) or 'none'}")
    if payload.get("tof_front_stale"):
        parts.append("tof_front_stale")
    flags = payload.get("flags") if isinstance(payload.get("flags"), dict) else {}
    parts += [k for k in ("estop_latched", "drive_stopped") if flags.get(k)]
    ages = payload.get("tof_age_ms")
    if ages is not None:
        fmt = lambda a: "-" if a is None else str(a)
        parts.append(f"data_age_ms chassis={fmt(payload.get('chassis_age_ms'))} tof={'/'.join(fmt(a) for a in ages)}")
    if payload.get("pi_temp_c") is not None:
        parts.append(f"pi={payload['pi_temp_c']:.1f}C throttled={hex(payload.get('pi_throttled') or 0)}")
    return " | ".join(parts)


def _race_lines(opponents: List[Dict[str, Any]], race: Dict[str, Any]) -> List[str]:
    """Other robots, learned walls and known track of one frame."""
    lines = []
    for o in opponents:
        kind = "sure" if o["sure"] else "not sure"
        kind += ", oncoming" if o["oncoming"] else ""
        kind += ", followed" if o["followed"] else ""
        lines.append(f"- **Robot {o['id']}** ({kind}): x={o['x']} y={o['y']} dist={o['dist']}m closing={o['closing']} "
                     f"speed={o['speed']} m/s age={o['age']}s")
    if not race:
        return lines
    walls, track, robot = race.get("walls"), race.get("map"), race.get("lap_robot")
    lines.append(f"- **Braking for a robot**: {race['braking']} (proof that it moves holds {race['moving_s']}s, "
                 f"reversing put off for {race['braked_s']}s)")
    if walls:
        state = "used" if walls["trusted"] else "own place known" if walls["located"] else "not known yet"
        lines.append(f"- **Learned walls**: {state}, seen in {walls['laps']} laps here")
    if track:
        lines.append(f"- **Known track**: place={track['place']}/{track['places']} good={track['good']} fit={track['fit']} "
                     f"pose={track['pose']} wheel_scale={track['wheel_scale']} strikes={track['strikes']} "
                     f"searches={track['searches']} | line={track['line'] or 'not used'}")
    if robot:
        lines.append(f"- **Robot on the map**: {robot['gap']}m ahead, {robot['side']}m left of the middle, "
                     f"{robot['speed']} m/s, last seen {robot['unseen_s']}s ago")
    return lines


def format_frame_markdown(info: Dict[str, Any]) -> str:
    m = info["motion"]
    w = info["wheels"]
    imu = info["imu"]
    tm = info["timing_ms"]
    sh = info["shield"]
    pl = info["planner"]
    lk = info["links"]

    lines = [
        f"# Frame #{info['frame_id']} (sim_t={info['sim_time']:.3f}s | mode={info['mode']} | status={info['status'] or 'NONE'})",
        "",
        f"- **Motion**: v_cmd={m['v_cmd']} | v_tgt={m['v_tgt']} | v_real={m['v_real']} m/s | steer_cmd={m['steer_cmd_deg']} | steer_act={m['steer_actual_deg']} deg | servo={m['servo_pulse_us']} us | pose={m['pose']}",
        f"- **Wheels (cmd -> act, err)**: FL={w['FL']['cmd']}->{w['FL']['act']} ({w['FL']['err']:+.0f}) | FR={w['FR']['cmd']}->{w['FR']['act']} ({w['FR']['err']:+.0f}) | RL={w['RL']['cmd']}->{w['RL']['act']} ({w['RL']['err']:+.0f}) | RR={w['RR']['cmd']}->{w['RR']['act']} ({w['RR']['err']:+.0f})",
        f"- **IMU / Slip**: yaw={imu['yaw_deg']} pitch={imu['pitch_deg']} roll={imu['roll_deg']} deg | gyro_z={imu['gyro_z']} | a_fwd={imu['accel_fwd']} a_lat={imu['accel_lat']} | slip={imu['slip_state']} ({imu['slip_ratio']})"
        + (
            f" [raw terms: diff_err={imu['slip_diff_err']} rad/s, axle_disc={imu['slip_axle_disc']} m/s, "
            f"accel_mismatch={imu['slip_accel_mismatch']} m/s^2]"
            if imu.get("slip_diff_err") is not None
            else ""
        ),
        f"- **Timing (ms)**: plan={tm['plan_ms']} step={tm['step_ms']} map={tm['map_ms']} scout={tm['scout_ms']} opt_p={tm['opt_prim_ms']} opt_a={tm['opt_alt_ms']} iters={tm['osqp_iters']}",
        f"- **Shield**: active={sh['active']} chosen={sh['chosen_name'] or '-'} rev={sh['reverse_suggested']} | branches={sh['branches_safe']}",
        f"- **Links / Flags**: main={lk['mcu_main_connected']} tof={lk['mcu_tof_connected']} stmF={lk['stm32_front']} stmR={lk['stm32_rear']} imu={lk['imu_online']} | ramp={lk['is_on_ramp']} wrong_way={lk['is_wrong_way']} override={lk['override_active']}",
        f"- **Anomalies**: {', '.join(info['anomaly_reasons']) if info['anomaly_reasons'] else 'NONE'} | f_tof_min={info['f_tof_min']}m",
        f"- **Gap / Targets**: gap={pl['gap']} | targets={pl['targets']}",
    ]
    if pl["corridor_samples"]:
        cs = ", ".join(f"{c['zone']}(w={c['width_m']}m)" for c in pl["corridor_samples"])
        lines.append(f"- **Corridor**: {cs} | best_line_pts={pl['best_line_len']}")
    lines += _race_lines(info["opponents"], info["race"])
    if info["mcu_status"]:
        lines.append(f"- **MCU status**: {info['mcu_status']}")
    if info["mcu_msg"] or info["mcu_log"]:
        lines.append(f"- **MCU msg**: `{info['mcu_msg']}` | recent_log={info['mcu_log']}")
    lines.append("")
    lines.append("Left Pod (ch 0..7):  " + ", ".join(f"c{c['ch']}={c['raw_m']:.2f}" for c in info["tof_channels"][:8]))
    lines.append("Right Pod (ch 8..15): " + ", ".join(f"c{c['ch']}={c['raw_m']:.2f}" for c in info["tof_channels"][8:]))
    if info.get("mcu_400hz_ticks"):
        lines.append("")
        lines.append(f"### 400 Hz MCU Ticks ({len(info['mcu_400hz_ticks'])})")
        lines.append(format_mcu_400hz_table(info["mcu_400hz_ticks"]))
    if "ascii_radar" in info:
        lines.append("")
        lines.append(info["ascii_radar"])
    return "\n".join(lines)


def format_comparison_markdown(comp: Dict[str, Any]) -> str:
    sa = comp["session_a"]
    sb = comp["session_b"]
    lines = [
        f"# Session A/B Comparison",
        f"- **A**: `{sa['filename']}` (frames={sa['total_frames']}, git=`{sa['git_commit'] or 'unknown'}`)",
        f"- **B**: `{sb['filename']}` (frames={sb['total_frames']}, git=`{sb['git_commit'] or 'unknown'}`)",
        "",
        "| Metric | Session A | Session B | Delta (B - A) | % Change |",
        "| :--- | ---: | ---: | ---: | ---: |",
    ]
    for m in comp["metrics"]:
        pct_s = f"{m['pct_change']:+.1f}%" if m["pct_change"] is not None else "-"
        lines.append(f"| {m['metric']} | {m['a']} | {m['b']} | {m['delta']:+.3f} | {pct_s} |")
    lines.append("")
    lines.append("## Mode Share Changes")
    lines.append("| Mode | A % | B % | Delta |")
    lines.append("| :--- | ---: | ---: | ---: |")
    for ms in comp["mode_shares"]:
        lines.append(f"| {ms['mode']} | {ms['a_pct']}% | {ms['b_pct']}% | {ms['delta_pct']:+.1f}% |")
    if comp["config_diff"]:
        lines.append("")
        lines.append("## Config Differences")
        for d in comp["config_diff"][:20]:
            lines.append(f"- `{d['key']}`: `{d['a']}` -> `{d['b']}`")
    return "\n".join(lines)
