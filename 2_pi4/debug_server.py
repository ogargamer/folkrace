#!/usr/bin/env python3
"""
================================================================================
  FOLKRACE PI 4: REAL-TIME TACTICAL DEBUG SERVER & FLIGHT RECORDER
================================================================================
  Hardware Isolation:
    - Strictly pinned to dedicated CPU Core 2 (leaving Core 1 100% to Path Planner).
    - Asynchronous, zero-stall telemetry ingestion.
    - Zero interference with the 60 Hz real-time SL-MPC planning pipeline.

  Capabilities:
    - UDP Telemetry Listener on Port 9876 (accepts planner & sensor packets).
    - SQLite WAL Black Box Flight Recorder (persists to 64GB SD card).
    - Embedded Mission Control Web Server on Port 8080 (HTML5 tactical dashboard).
    - Frame-by-frame time travel API: allows scrubbing back to any exact moment.
    - Anomaly index: instant jump to unexpected slip, contact, or latency events.
================================================================================
"""

import os
import sys
import time
import signal
import json
import math
import zlib
import base64
import hashlib
import socket
import struct
import shutil
import sqlite3
import tempfile
import threading
import queue
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler
from urllib.parse import urlparse, parse_qs
from typing import Dict, List, Optional, Any, Set, Tuple

# Ensure pi4 folder and repo root are in sys.path
CURR_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT_DIR = os.path.dirname(CURR_DIR)
if CURR_DIR not in sys.path:
    sys.path.insert(0, CURR_DIR)
if ROOT_DIR not in sys.path:
    sys.path.insert(0, ROOT_DIR)

try:
    from brain.vehicle_params import SERVO_PULSE_NEUTRAL_US as _CFG_SERVO_NEUTRAL_US
except Exception:
    _CFG_SERVO_NEUTRAL_US = 1510.0

from core_manager import set_core_affinity, get_core_affinity, get_system_cpu_stats
from debug_recorder import TelemetryFlightRecorder, TelemetryLogReader
from flog_logger import get_flog_frame_count
from auto_servo_center import AutoServoCenterCalibrator
from auto_steering_cal import (
    UI_PARAM_DEFAULTS,
    AutoSteeringCalibrator,
    apply_manual_steering_params,
    build_esp_servo_cal_commands,
    normalize_servo_calibration,
    shift_calibration_for_new_center,
)

PORT_HTTP = 8080
PORT_UDP_RECV = 9876
UDP_CMD_PORT = 9877
PLANNER_CMD_UDP_PORT = int(os.environ.get("PLANNER_CMD_UDP_PORT", 9878))
HOST_BIND = "0.0.0.0"

HTML_PATH = os.path.join(CURR_DIR, "web_debug_gui.html")
PHONE_HTML_PATH = os.path.join(CURR_DIR, "web_phone.html")
SERVO_TRIM_CFG_PATH = os.path.join(CURR_DIR, "servo_trim.json")
BASE_SERVO_NEUTRAL_US = float(_CFG_SERVO_NEUTRAL_US)
SERVO_MOUNT_NEUTRAL_US = 1510.0  # Servo's own mid position, for mounting the horn
SERVO_PULSE_MIN_US = 500.0
SERVO_PULSE_MAX_US = 2500.0
START_DELAY_S = 5.0        # Phone Start: countdown on the Pi before the planner is started
RUN_LINK_FRESH_S = 1.5     # Planner heartbeat is 2 Hz; a link is "ready" if it was OK this recently
TOF_SENSOR_LABELS = {"1": "left outer", "2": "left center", "3": "right outer", "4": "right center"}
# Dashboard commands that cancel a pending phone countdown
COUNTDOWN_CANCEL_ACTIONS = frozenset((
    "motors", "estop", "reset", "reconnect", "reset_ports", "planner", "new_session_reset_flow",
    "speed", "steer", "steer_lock", "pulse", "servo_hold_neutral", "bench", "calib", "calib_all", "dfu", "raw",
    "auto_servo_center", "auto_servo_center_stop",
    "auto_steering_cal", "auto_steering_retune", "auto_steering_cal_stop",
))


def send_mcu_cmd(cmd_bytes: bytes) -> bool:
    """Dispatches command bytes to MCU UART Bridge on UDP 127.0.0.1:9877."""
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.sendto(cmd_bytes, ("127.0.0.1", UDP_CMD_PORT))
        sock.close()
        return True
    except Exception as e:
        print(f"[DebugServer] Failed dispatching MCU command: {e}")
        return False


def send_planner_cmd(cmd_bytes: bytes) -> bool:
    """Dispatches Start/Stop command bytes to Core 1 Path Planner on UDP 127.0.0.1:9878."""
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.sendto(cmd_bytes, ("127.0.0.1", PLANNER_CMD_UDP_PORT))
        sock.close()
        return True
    except Exception as e:
        print(f"[DebugServer] Failed dispatching planner command: {e}")
        return False


class DebugServerState:
    def __init__(self):
        self.lock = threading.Lock()
        # Serializes start/stop/countdown so a Stop can never be overtaken by an expiring countdown.
        # Always taken before self.lock, never while holding it.
        self.run_lock = threading.RLock()
        # Changes on every start/stop/cancel. A phone Start must carry the current value, so one that
        # was stuck on a bad link and arrives after a Stop is rejected.
        self.run_token: int = int(time.time() * 1000)
        self.countdown_deadline: Optional[float] = None
        self.run_message: str = ""
        self._run_cmd_t: float = 0.0
        self._planner_seen_t: float = 0.0
        self._planner_reported_running: bool = False
        self._planner_reported_mode: str = ""
        self._link_ok_t: Dict[str, float] = {}
        self._parts_seen: Set[str] = set()  # Encoders, motors and ToF sensors the MCUs have reported on
        self.fake_data_active: bool = False
        self.planner_running: bool = False
        self._bench_t0: float = time.time()
        self._has_saved_trim_file: bool = os.path.exists(SERVO_TRIM_CFG_PATH)
        self.servo_calibration: Dict[str, Any] = self._load_servo_calibration()
        self.servo_center_us: float = float(self.servo_calibration["servo_center_us"])
        self.esp_servo_center_us: Optional[float] = None
        self.esp_servo_cal_supported: bool = False
        self.esp_servo_cal: Optional[Dict[str, Any]] = None
        self.latest_pkt: Dict[str, Any] = {
            "time_step": 0,
            "timestamp": time.time(),
            "sim_time": 0.0,
            "mode": "STOPPED",
            "recovery_state": "STANDBY",
            "escape_state": "NORMAL",
            "status": "STOPPED",
            "planner_running": False,
            "v_cmd": 0.0,
            "v_real": 0.0,
            "v_est": 0.0,
            "steer_cmd_deg": 0.0,
            "steer_actual_deg": 0.0,
            "rpms_cmd": [0.0, 0.0, 0.0, 0.0],
            "rpms_act": [0.0, 0.0, 0.0, 0.0],
            "yaw_deg": 0.0,
            "pitch_deg": 0.0,
            "roll_deg": 0.0,
            "gyro_z": 0.0,
            "accel_fwd": 0.0,
            "accel_lat": 0.0,
            "slip_state": "OFFLINE",
            "slip_ratio": 0.0,
            "flags": {
                "fake_data": False,
                "stm32_front": False,
                "stm32_rear": False,
                "imu": False,
            },
            "tof_ranges": [0.0] * 16,
            "tof_ranges_raw": [0.0] * 16,
            "f_tof": 0.0,
            "gap": [0.0, 0.0, 0.0],
            "targets": [],
            "best_line": [],
            "grid_bounds": [-1.25, 1.25, 0.0, 2.60],
            "grid_shape": [0, 0],
        }
        self.total_frames_received = 0
        self.last_pkt_time = 0.0
        self.last_planner_pkt_time = 0.0
        self.loop_hz = 0.0
        self._hz_counter = 0
        self._last_hz_calc = time.time()
        self.recorder: Optional[TelemetryFlightRecorder] = None
        self.recordings_dir: str = os.path.join(CURR_DIR, "data", "recordings")
        self.flog_session_id: str = ""
        self.flog_path: str = ""
        self.flog_frames: int = 0
        self.flog_dropped: int = 0
        self.flog_bytes: int = 0
        self.last_http_live_poll: float = 0.0
        self._hud_signaled_on: bool = False
        self._last_hud_ping: float = 0.0
        # Forward targets registered dynamically by connecting client IPs
        self.forward_targets: Set[Tuple[str, int]] = set()
        # Fast cached binary & JSON representations (zero redundant work across requests)
        self._cached_bin: Optional[bytes] = None
        self._cached_json: Optional[bytes] = None
        # Persistent WebSocket streaming clients
        self.ws_clients: Set[socket.socket] = set()
        self.ws_lock = threading.Lock()
        self.ws_queue: queue.Queue = queue.Queue(maxsize=15)
        # Dedicated WebSocket broadcast thread offloads all TCP client I/O from UDP telemetry ingestion
        self._ws_thread = threading.Thread(target=self._ws_broadcast_worker, daemon=True, name="WSBroadcaster")
        self._ws_thread.start()
        # Disk stats cache (avoid blocking on SD card stat every 2s)
        self._last_disk_check: float = 0.0
        self._cached_disk_free: float = 0.0
        self._cached_db_size: float = 0.0
        self.auto_steering_cal = AutoSteeringCalibrator(
            get_telemetry=self._get_telemetry_snapshot,
            send_cmd=send_mcu_cmd,
            get_calibration=self.get_servo_calibration,
            save_calibration=self.save_servo_calibration,
            is_busy_external=lambda: self.auto_servo_center.is_running(),
            supports_praw=self.esp_supports_servo_cal,
        )
        self.auto_servo_center = AutoServoCenterCalibrator(
            get_telemetry=self._get_telemetry_snapshot,
            send_cmd=send_mcu_cmd,
            get_center_us=self.get_servo_center_us,
            save_center_us=self.save_servo_center,
            is_busy_external=self.auto_steering_cal.is_running,
            on_center_saved=self._on_auto_center_saved,
        )

    def _get_telemetry_snapshot(self) -> Dict[str, Any]:
        with self.lock:
            snap = dict(self.latest_pkt)
            snap["planner_running"] = self.planner_running
            snap["_pkt_age_s"] = round(time.time() - self.last_pkt_time, 3) if self.last_pkt_time > 0 else 999.0
            return snap

    # ------------------------------------------------------------------ #
    # Autonomous run control (dashboard toggle + phone start/stop)
    # ------------------------------------------------------------------ #
    def set_planner_run(self, enable: bool) -> bool:
        """Starts or stops the planner now and drops any pending countdown."""
        with self.run_lock:
            self.run_token += 1
            self.countdown_deadline = None
            self.run_message = ""
            with self.lock:
                planner_active = (time.time() - self.last_planner_pkt_time <= 1.0)
            ok = send_planner_cmd(b"START\n" if enable else b"STOP\n")
            if enable:
                ok = send_mcu_cmd(b"E\n") and send_mcu_cmd(b"MOTORS\n") and ok
            elif not planner_active:
                ok = send_mcu_cmd(b"ESTOP\n") and send_mcu_cmd(b"RESET\n") and ok
            # else: the path planner brakes actively for 2.0s before disabling the motor drivers
            self._run_cmd_t = time.monotonic()

            with self.lock:
                self.planner_running = enable
                pkt = self.latest_pkt
                pkt["planner_running"] = enable
                if not isinstance(pkt.get("flags"), dict):
                    pkt["flags"] = {}
                pkt["flags"]["planner_running"] = enable
                pkt["mode"] = "DRIVE" if enable else ("BRAKING" if planner_active else "STOPPED")
                if not enable:
                    pkt["v_cmd"] = 0.0
                    pkt["steer_cmd_deg"] = 0.0
                    pkt["best_line"] = []
                    pkt["candidate_lines"] = []
                    pkt["guide_line"] = []
                self.invalidate_caches()
            return ok

    def note_run_telemetry(self, pkt: Dict[str, Any], is_planner: bool) -> None:
        """Tracks planner state and link health from raw packets (latest_pkt mixes both sources)."""
        now = time.monotonic()
        if is_planner:
            self._planner_reported_running = bool(pkt.get("planner_running", False))
            self._planner_reported_mode = str(pkt.get("mode") or "")
            self._planner_seen_t = now
            return
        flags = pkt.get("flags") if isinstance(pkt.get("flags"), dict) else {}
        if pkt.get("mcu_main_connected"):
            self._link_ok_t["main"] = now
            for board in ("stm32_front", "stm32_rear"):
                if flags.get(board):
                    self._link_ok_t[board] = now
            if flags.get("imu_online", True):
                self._link_ok_t["imu"] = now
            stm = pkt.get("stm32_telem") if isinstance(pkt.get("stm32_telem"), dict) else {}
            for end, key in (("F", "front"), ("R", "rear")):
                axle = stm.get(key) or {}
                if not axle.get("online"):
                    continue
                for n in (1, 2):
                    wheel = end + ("L" if n == axle.get("left_motor", 1) else "R")
                    self._parts_seen.update(("enc" + wheel, "motor" + wheel))
                    if axle.get(f"enc{n}_ok", True):
                        self._link_ok_t["enc" + wheel] = now
                    if not axle.get(f"m{n}_fault"):
                        self._link_ok_t["motor" + wheel] = now
        if pkt.get("mcu_tof_connected"):
            self._link_ok_t["tof_board"] = now
            for sid, online in (pkt.get("tof_sensor_online") or {}).items():
                self._parts_seen.add("tof" + str(sid))
                if online:
                    self._link_ok_t["tof" + str(sid)] = now
        if pkt.get("tof_front_ok"):
            self._link_ok_t["tof"] = now

    def _link_fresh(self, key: str) -> bool:
        seen = self._link_ok_t.get(key)
        return seen is not None and time.monotonic() - seen <= RUN_LINK_FRESH_S

    def run_blockers(self) -> List[str]:
        """Reasons Start is refused. Sensor faults are not among them, see run_warnings()."""
        out = []
        if self._planner_seen_t <= 0.0 or time.monotonic() - self._planner_seen_t > RUN_LINK_FRESH_S:
            out.append("Planner not running")
        if self.auto_servo_center.is_running() or self.auto_steering_cal.is_running():
            out.append("Calibration running")
        return out

    def is_holding(self) -> bool:
        """True while the planner would not move the car: it needs Main, one motor board and the front ToF."""
        return not (self._link_fresh("main") and self._link_fresh("tof")
                    and (self._link_fresh("stm32_front") or self._link_fresh("stm32_rear")))

    def run_warnings(self) -> List[str]:
        """What is wrong with the hardware, for the phone page."""
        out = []
        front, rear = self._link_fresh("stm32_front"), self._link_fresh("stm32_rear")
        if not self._link_fresh("main"):
            out.append("ESP32 Main offline")  # Boards, encoders and IMU report through it
        else:
            if not front and not rear:
                out.append("Motor boards offline")
            elif not front or not rear:
                out.append(("Front" if not front else "Rear") + " motor board offline")
            if not self._link_fresh("imu"):
                out.append("IMU offline")
            for wheel, board_ok in (("FL", front), ("FR", front), ("RL", rear), ("RR", rear)):
                for part, label in (("enc", "encoder"), ("motor", "motor")):
                    if board_ok and part + wheel in self._parts_seen and not self._link_fresh(part + wheel):
                        out.append(f"{wheel} {label} fault")
        if not self._link_fresh("tof"):
            out.append("Front ToF offline")
        if self._link_fresh("tof_board"):
            for sid, name in TOF_SENSOR_LABELS.items():
                if "tof" + sid in self._parts_seen and not self._link_fresh("tof" + sid):
                    out.append(f"ToF {name} offline")
        return out

    def _run_state(self) -> str:
        now = time.monotonic()
        if self.countdown_deadline is not None:
            return "countdown"
        if self._planner_seen_t <= 0.0 or now - self._planner_seen_t > RUN_LINK_FRESH_S:
            return "offline"
        # Right after a command trust the command: the next planner packet may predate it
        if self._planner_seen_t <= self._run_cmd_t + 0.3:
            return "running" if self.planner_running else "braking"
        if self._planner_reported_running:
            return "running"
        return "braking" if self._planner_reported_mode == "BRAKING" else "stopped"

    def get_run_status(self) -> Dict[str, Any]:
        """Small status for the phone page (~250 bytes, no HUD stream needed)."""
        with self.run_lock:
            deadline = self.countdown_deadline
            return {
                "state": self._run_state(),
                "remaining_s": round(max(0.0, deadline - time.monotonic()), 2) if deadline is not None else 0.0,
                "delay_s": START_DELAY_S,
                "token": self.run_token,
                "blockers": self.run_blockers(),
                "warnings": self.run_warnings(),
                "holding": self.is_holding(),
                "message": self.run_message,
                "v": round(float(self.latest_pkt.get("v_real") or 0.0), 2),
            }

    def start_countdown(self, token: Any) -> Optional[str]:
        """Starts the delayed start. Returns an error text, or None when the countdown is running."""
        with self.run_lock:
            if token != self.run_token:
                return "State changed, press Start again"
            state = self._run_state()
            if state in ("countdown", "running"):
                return f"Already in {state}"
            blockers = self.run_blockers()
            if blockers:
                return ", ".join(blockers)
            self.run_token += 1
            self.run_message = ""
            self.countdown_deadline = time.monotonic() + START_DELAY_S
            threading.Thread(target=self._countdown_worker, args=(self.run_token, self.countdown_deadline),
                             daemon=True, name="StartCountdown").start()
        print(f"[DebugServer] Phone start: driving in {START_DELAY_S:.0f}s")
        return None

    def _countdown_worker(self, token: int, deadline: float) -> None:
        while True:
            left = deadline - time.monotonic()
            if left <= 0.0:
                break
            time.sleep(min(left, 0.1))
            if self.run_token != token:
                return
        with self.run_lock:
            if self.run_token != token:
                return
            blockers = self.run_blockers()
            if blockers:
                self.cancel_countdown("Start cancelled: " + ", ".join(blockers))
                return
            self.set_planner_run(True)

    def cancel_countdown(self, reason: str) -> None:
        with self.run_lock:
            if self.countdown_deadline is None:
                return
            self.run_token += 1
            self.countdown_deadline = None
            self.run_message = reason
        print(f"[DebugServer] {reason}")

    def phone_stop(self) -> bool:
        """Stops everything that can move the car: countdown, calibrations and autonomous drive."""
        for cal in (self.auto_servo_center, self.auto_steering_cal):
            if cal.is_running():
                cal.stop("Stopped from phone")
        return self.set_planner_run(False)

    def esp_supports_servo_cal(self) -> bool:
        with self.lock:
            return bool(self.esp_servo_cal_supported)

    def get_servo_center_us(self) -> float:
        with self.lock:
            return self.servo_center_us

    def get_servo_calibration(self) -> Dict[str, Any]:
        with self.lock:
            return dict(self.servo_calibration)

    def _load_servo_calibration(self) -> Dict[str, Any]:
        """Load persisted servo neutral & endpoint calibration from disk."""
        try:
            if os.path.exists(SERVO_TRIM_CFG_PATH):
                with open(SERVO_TRIM_CFG_PATH, "r", encoding="utf-8") as f:
                    data = json.load(f)
                return normalize_servo_calibration(data)
        except Exception:
            pass
        return normalize_servo_calibration(None)

    def _load_servo_center(self) -> float:
        return float(self._load_servo_calibration()["servo_center_us"])

    def save_servo_calibration(self, cal: Dict[str, Any]) -> Dict[str, Any]:
        """Normalize, store, and persist full servo calibration to servo_trim.json."""
        cal = dict(cal)
        with self.lock:
            prev = dict(self.servo_calibration)
        # Calibration runs rebuild the dict from scratch: keep the user's typed form values
        for key in UI_PARAM_DEFAULTS:
            if key not in cal and key in prev:
                cal[key] = prev[key]
        norm = normalize_servo_calibration(cal)
        with self.lock:
            self.servo_calibration = norm
            self.servo_center_us = float(norm["servo_center_us"])
            self._has_saved_trim_file = True
        try:
            with open(SERVO_TRIM_CFG_PATH, "w", encoding="utf-8") as f:
                json.dump(norm, f, indent=2)
        except Exception as e:
            print(f"[DebugServer] Failed saving servo calibration: {e}")
        if hasattr(self, "auto_steering_cal"):
            self.auto_steering_cal.sync_calibration_view(norm)
        return dict(norm)

    def save_servo_center(self, center_us: float) -> float:
        """
        Clamp, store, and persist servo neutral pulse (µs) to disk,
        automatically shifting saved min/max PWM by delta_center so saved
        left/right turning angles stay preserved after servo horn removal.
        """
        with self.lock:
            cur_cal = dict(self.servo_calibration)
        updated, delta_us = shift_calibration_for_new_center(cur_cal, float(center_us))
        saved = self.save_servo_calibration(updated)
        if abs(delta_us) >= 0.05:
            print(
                f"[DebugServer] Servo center shifted {delta_us:+.1f} us -> "
                f"min/ctr/max = {saved['servo_min_us']:.1f}/{saved['servo_center_us']:.1f}/{saved['servo_max_us']:.1f} us "
                f"(preserved {saved['left_angle_deg']:.1f}° L / {saved['right_angle_deg']:.1f}° R)"
            )
        if saved.get("endpoint_warning"):
            print(f"[DebugServer] WARNING: {saved['endpoint_warning']}")
        return float(saved["servo_center_us"])

    def _on_auto_center_saved(self, saved_center_us: float, retune_endpoints: bool) -> None:
        """Pushes shifted min/max PWM to ESP32 and optionally chains closed-loop endpoint retuning."""
        cal = self.get_servo_calibration()
        for cmd in build_esp_servo_cal_commands(cal, save_nvs=True):
            send_mcu_cmd(cmd)
            time.sleep(0.025)
        if retune_endpoints and cal.get("calibrated"):
            res = self.auto_steering_cal.start(mode="retarget_saved_angles")
            if not res.get("started"):
                print(f"[DebugServer] Post-center endpoint retune skipped: {res.get('error')}")

    def save_manual_steering_params(self, params: Dict[str, Any]) -> Dict[str, Any]:
        """
        Persists the steering-cal form (Min/Max PWM, Inner/Outer lock, Arc, Speed)
        to servo_trim.json and pushes changed endpoints to ESP32 NVS, like Set Center.
        """
        if self.auto_steering_cal.is_running() or self.auto_servo_center.is_running():
            raise ValueError("Stop the running calibration before saving steering params")
        with self.lock:
            cur = dict(self.servo_calibration)
        updated = apply_manual_steering_params(
            cur,
            min_pwm_us=params.get("min_pwm_us"),
            max_pwm_us=params.get("max_pwm_us"),
            inner_lock_deg=params.get("inner_lock_deg"),
            outer_lock_deg=params.get("outer_lock_deg"),
            arc_distance_m=params.get("arc_distance_m"),
            cruise_speed=params.get("cruise_speed"),
        )
        saved = self.save_servo_calibration(updated)
        for cmd in build_esp_servo_cal_commands(saved, save_nvs=True):
            send_mcu_cmd(cmd)
            time.sleep(0.025)
        print(
            f"[DebugServer] Steering params saved: min/ctr/max = {saved['servo_min_us']:.1f}/"
            f"{saved['servo_center_us']:.1f}/{saved['servo_max_us']:.1f} us, "
            f"{saved['left_angle_deg']:.1f}° L / {saved['right_angle_deg']:.1f}° R, "
            f"Ackermann {saved['ackermann_percent']:.1f}% ({saved['ackermann_source']})"
        )
        return saved

    def sync_calibration_to_vehicle_config(self) -> Dict[str, Any]:
        """Writes calibrated servo PWM limits, max_steering_rad, and ackermann_percent to brain/vehicle_config.json."""
        cal = self.get_servo_calibration()
        cfg_path = os.path.join(ROOT_DIR, "brain", "vehicle_config.json")
        if not os.path.exists(cfg_path):
            return {"ok": False, "error": f"vehicle_config.json not found at {cfg_path}"}
        try:
            with open(cfg_path, "r", encoding="utf-8") as f:
                cfg = json.load(f)
            cfg.setdefault("servo", {})
            cfg.setdefault("vehicle", {})
            # pulse_neutral_us stays the firmware neutral (servo's 1510 us): the
            # ESP32 stores its center as a trim RELATIVE to it in NVS, so writing
            # the calibrated center here would apply the trim twice after a
            # re-flash. Write only the command spans (both sides map to
            # max_steering_rad, the lower lock angle) around that neutral.
            neutral = float(cfg["servo"].get("pulse_neutral_us", BASE_SERVO_NEUTRAL_US))
            ctr = float(cal["servo_center_us"])
            cfg["servo"]["pulse_neutral_us"] = round(neutral, 1)
            cfg["servo"]["pulse_min_us"] = round(neutral - (ctr - float(cal["cmd_min_us"])), 1)
            cfg["servo"]["pulse_max_us"] = round(neutral + (float(cal["cmd_max_us"]) - ctr), 1)
            cfg["vehicle"]["max_steering_rad"] = round(float(cal["effective_max_steer_rad"]), 6)
            cfg["vehicle"]["ackermann_percent"] = round(float(cal["ackermann_percent"]) / 100.0, 4)
            with open(cfg_path, "w", encoding="utf-8") as f:
                json.dump(cfg, f, indent=2)
            synced_params = False
            sync_script = os.path.join(ROOT_DIR, "tools", "sync_params.py")
            if os.path.exists(sync_script):
                import subprocess
                proc = subprocess.run([sys.executable, sync_script], capture_output=True, text=True, timeout=15)
                synced_params = (proc.returncode == 0)
            return {
                "ok": True,
                "config_path": cfg_path,
                "synced_params": synced_params,
                "calibration": cal,
            }
        except Exception as e:
            return {"ok": False, "error": str(e)}

    def _generate_synthetic_benchmark_packet(self, now: float) -> Dict[str, Any]:
        """Generates dynamic synthetic sweep telemetry when benchmark mode is explicitly enabled."""
        t_sec = now - getattr(self, "_bench_t0", now)
        v_sim = 1.5 + 1.5 * math.sin(t_sec * 0.8)
        steer_sim = 20.0 * math.sin(t_sec * 1.2)
        wheel_r = 0.0275
        rpm_sim = (v_sim / wheel_r) * (60.0 / (2.0 * math.pi))
        sim_tof = [round(max(0.05, 1.2 + 0.5 * math.sin(t_sec + i * 0.3)), 3) for i in range(16)]
        return {
            "time_step": int(t_sec * 60),
            "timestamp": now,
            "sim_time": round(t_sec, 3),
            "mode": "DRIVE",
            "recovery_state": "DRIVE",
            "escape_state": "NORMAL",
            "status": "BENCHMARK",
            "v_cmd": round(v_sim, 2),
            "v_real": round(v_sim * 0.98, 2),
            "v_est": round(v_sim * 0.98, 2),
            "steer_cmd_deg": round(steer_sim, 1),
            "steer_actual_deg": round(steer_sim * 0.95, 1),
            "rpms_cmd": [round(rpm_sim, 1)] * 4,
            "rpms_act": [round(rpm_sim * 0.99, 1), round(rpm_sim * 1.01, 1), round(rpm_sim * 0.98, 1), round(rpm_sim * 1.00, 1)],
            "yaw_deg": round(math.degrees(t_sec * 0.5) % 360.0, 1),
            "pitch_deg": 0.0,
            "roll_deg": 0.0,
            "gyro_z": round(0.45 * math.sin(t_sec * 1.2), 3),
            "accel_fwd": round(1.2 * math.cos(t_sec * 0.8), 2),
            "accel_lat": round(0.5 * math.sin(t_sec * 1.0), 2),
            "slip_state": "NORMAL",
            "slip_ratio": 0.02,
            "flags": {
                "fake_data": True,
                "stm32_front": True,
                "stm32_rear": True,
                "imu": True,
            },
            "tof_ranges": sim_tof,
            "tof_ranges_raw": sim_tof,
            "f_tof": min(sim_tof),
            "gap": [0.0, 1.2, 0.45],
            "targets": [[0.0, 1.2, 0.45]],
            "best_line": [[0.0, 0.0], [0.0, 0.6], [round(0.2 * math.sin(t_sec), 2), 1.2]],
            "grid_bounds": [-1.25, 1.25, 0.0, 2.60],
            "grid_shape": [174, 168],
        }

    def _ws_broadcast_worker(self):
        while True:
            try:
                payload = self.ws_queue.get()
                if payload is None:
                    break
                self._send_ws_payload(payload)
            except Exception:
                pass

    def register_client_target(self, target: Tuple[str, int]):
        with self.lock:
            self.forward_targets.add(target)

    def register_ws_client(self, sock: socket.socket):
        with self.ws_lock:
            self.ws_clients.add(sock)
        self.sync_hud_presence(force=True)

    def unregister_ws_client(self, sock: socket.socket):
        with self.ws_lock:
            self.ws_clients.discard(sock)
        self.sync_hud_presence(force=True)

    def has_ws_clients(self) -> bool:
        with self.ws_lock:
            return len(self.ws_clients) > 0

    def has_live_viewer(self, now: Optional[float] = None) -> bool:
        t_now = time.time() if now is None else now
        if self.has_ws_clients():
            return True
        return self.last_http_live_poll > 0.0 and (t_now - self.last_http_live_poll) <= 2.5

    def sync_hud_presence(self, force: bool = False) -> bool:
        """Signals Core 1 planner via HUD_ON / HUD_OFF so full_telemetry is only built when a client watches."""
        now = time.time()
        active = self.has_live_viewer(now)
        if active:
            if force or (not self._hud_signaled_on) or ((now - self._last_hud_ping) >= 1.0):
                self._hud_signaled_on = True
                self._last_hud_ping = now
                send_planner_cmd(b"HUD_ON\n")
        elif self._hud_signaled_on or force:
            self._hud_signaled_on = False
            self._last_hud_ping = 0.0
            send_planner_cmd(b"HUD_OFF\n")
        return active

    def broadcast_ws_binary(self, payload: bytes):
        """Asynchronously dispatches live binary frame without stalling UDP listener."""
        try:
            if self.ws_queue.full():
                _ = self.ws_queue.get_nowait()
            self.ws_queue.put_nowait(payload)
        except Exception:
            pass

    def _send_ws_payload(self, payload: bytes):
        with self.ws_lock:
            if not self.ws_clients:
                return
            clients = list(self.ws_clients)

        length = len(payload)
        if length < 126:
            hdr = struct.pack("!BB", 0x82, length)
        elif length <= 0xFFFF:
            hdr = struct.pack("!BBH", 0x82, 126, length)
        else:
            hdr = struct.pack("!BBQ", 0x82, 127, length)
        frame = hdr + payload

        dead = []
        for s in clients:
            try:
                s.settimeout(0.20)  # 200ms ceiling tolerates temporary Wi-Fi retries
                s.sendall(frame)
            except (socket.timeout, TimeoutError):
                # Temporary Wi-Fi lag; don't disconnect the client
                pass
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
                dead.append(s)

        if dead:
            with self.ws_lock:
                for s in dead:
                    self.ws_clients.discard(s)
                    try:
                        s.close()
                    except Exception:
                        pass

    def invalidate_caches(self):
        self._cached_bin = None
        self._cached_json = None

    def _get_current_effective_packet(self) -> Dict[str, Any]:
        now = time.time()
        if self.fake_data_active and (now - self.last_pkt_time > 1.0):
            return self._generate_synthetic_benchmark_packet(now)
        elif (not self.fake_data_active) and (self.last_pkt_time > 0 and now - self.last_pkt_time > 1.0):
            # Hardware disconnected or timed out: strictly 0 fake data
            pkt = dict(self.latest_pkt)
            pkt["v_cmd"] = 0.0
            pkt["v_real"] = 0.0
            pkt["v_est"] = 0.0
            pkt["steer_cmd_deg"] = 0.0
            pkt["steer_actual_deg"] = 0.0
            pkt["rpms_cmd"] = [0.0, 0.0, 0.0, 0.0]
            pkt["rpms_act"] = [0.0, 0.0, 0.0, 0.0]
            pkt["tof_ranges"] = [0.0] * 16
            pkt["tof_ranges_raw"] = [0.0] * 16
            pkt["f_tof"] = 0.0
            pkt["gyro_z"] = 0.0
            pkt["accel_fwd"] = 0.0
            pkt["accel_lat"] = 0.0
            pkt["yaw_deg"] = 0.0
            pkt["pitch_deg"] = 0.0
            pkt["roll_deg"] = 0.0
            pkt["status"] = "OFFLINE"
            pkt["mode"] = "STANDBY"
            pkt["slip_state"] = "OFFLINE"
            pkt["flags"] = {"fake_data": False, "stm32_front": False, "stm32_rear": False, "imu": False}
            return pkt
        else:
            return self.latest_pkt

    def _get_total_recorded_frames(self) -> int:
        if self.recorder:
            return self.recorder.total_frames_recorded
        # Once the planner reports a .flog session, its recorded-frame count is the truth, even when 0
        # (idle until "Start autonomous drive"). Falling back to total_frames_received would count every
        # heartbeat packet as a frame.
        if self.flog_session_id or self.flog_frames > 0:
            return self.flog_frames
        return self.total_frames_received

    def get_cached_bin(self) -> bytes:
        if self._cached_bin is None:
            pkt = dict(self._get_current_effective_packet())
            pkt["_total_frames"] = self._get_total_recorded_frames()
            self._cached_bin = build_live_binary_packet(pkt)
        return self._cached_bin

    def get_cached_json(self) -> bytes:
        if self._cached_json is None:
            pkt = dict(self._get_current_effective_packet())
            pkt["_total_frames"] = self._get_total_recorded_frames()
            self._cached_json = json.dumps(pkt).encode("utf-8")
        return self._cached_json


STATE = DebugServerState()


def build_live_binary_packet(pkt: Dict[str, Any]) -> bytes:
    """
    Constructs a high-speed compact binary telemetry packet for laptop workstations.
    Packs 232-byte header, compressed costmap binary bytes (~1.8 KB), and meta JSON.
    Total transfer size: ~8-12 KB. Packing time on Pi 4: ~0.02 ms.
    """
    prob_comp_bytes = b""
    haz_comp_bytes = b""
    grid_shape = pkt.get("grid_shape") or [0, 0]
    rows = int(grid_shape[0]) if len(grid_shape) >= 1 and grid_shape[0] is not None else 0
    cols = int(grid_shape[1]) if len(grid_shape) >= 2 and grid_shape[1] is not None else 0
    raw_costmap_len = rows * cols

    if pkt.get("grid_data"):
        try:
            prob_comp_bytes = base64.b64decode(pkt["grid_data"])
        except Exception:
            prob_comp_bytes = b""
    if pkt.get("hazard_data"):
        try:
            haz_comp_bytes = base64.b64decode(pkt["hazard_data"])
        except Exception:
            haz_comp_bytes = b""

    flags = pkt.get("flags") or {}
    if not isinstance(flags, dict):
        flags = {}

    meta = {
        "status": pkt.get("status") or "OK",
        "mode": pkt.get("mode") or "DRIVE",
        "slip_state": pkt.get("slip_state") or "NORMAL",
        "recovery_state": pkt.get("escape_state") or pkt.get("recovery_state") or "DRIVE",
        "best_line": pkt.get("best_line") or [],
        "candidate_lines": pkt.get("candidate_lines") or [],
        "guide_line": pkt.get("guide_line") or [],
        "corridor_left": pkt.get("corridor_left") or [],
        "corridor_right": pkt.get("corridor_right") or [],
        "shield": pkt.get("shield") or {},
        "targets": pkt.get("targets") or [],
        "pose": pkt.get("pose") or [0.0, 0.0, 0.0],
        "trail": pkt.get("trail") or [],
        "sightlines": pkt.get("sightlines") or [],
        "is_wrong_way": bool(pkt.get("is_wrong_way", False)),
        "target_yaw": pkt.get("target_yaw") if pkt.get("target_yaw") is not None else 0.0,
        "total_frames": pkt.get("_total_frames") or 0,
        "flags": flags,
        "planner_running": bool(pkt.get("planner_running") if pkt.get("planner_running") is not None else flags.get("planner_running", False)),
        "servo_pulse_us": pkt.get("servo_pulse_us") if pkt.get("servo_pulse_us") is not None else int(round(BASE_SERVO_NEUTRAL_US)),
        "mcu_msg": pkt.get("mcu_msg") or "",
        "mcu_log": pkt.get("mcu_log") or [],
        "mcu_main_connected": bool(pkt.get("mcu_main_connected", False)),
        "mcu_tof_connected": bool(pkt.get("mcu_tof_connected", False)),
        "mcu_main_port": pkt.get("mcu_main_port") or "",
        "mcu_tof_port": pkt.get("mcu_tof_port") or "",
        "step_ms": pkt.get("step_ms") if pkt.get("step_ms") is not None else 0.0,
        "last_action": pkt.get("last_action") or "",
        "last_cmd_sent": pkt.get("last_cmd_sent") or "",
    }
    for tk in ("tof_target0_mm", "tof_target1_mm", "tof_target0_status", "tof_target1_status", "stm32_telem"):
        if tk in pkt:
            meta[tk] = pkt[tk]
    meta_bytes = json.dumps(meta).encode("utf-8")

    def _f(val: Any, default: float = 0.0) -> float:
        return float(default if val is None else val)

    def _i(val: Any, default: int = 0) -> int:
        return int(default if val is None else val)

    rpms_cmd = pkt.get("rpms_cmd") or [0.0, 0.0, 0.0, 0.0]
    rpms_act = pkt.get("rpms_act") or [0.0, 0.0, 0.0, 0.0]
    tof_ranges = pkt.get("tof_ranges") or pkt.get("tof_ranges_raw") or [0.0] * 16
    if len(tof_ranges) < 16:
        tof_ranges = list(tof_ranges) + [0.0] * (16 - len(tof_ranges))
    gap = pkt.get("gap") or [0.0, 0.0, 0.0]
    bounds = pkt.get("grid_bounds") or [-1.25, 1.25, 0.0, 2.60]
    if len(bounds) < 4:
        bounds = [-1.25, 1.25, 0.0, 2.60]

    header_fmt = "<4s I I d 16f 4f 4f 16f 3f 2H 4f 5I"
    header_size = struct.calcsize(header_fmt)
    total_len = header_size + len(prob_comp_bytes) + len(haz_comp_bytes) + len(meta_bytes)

    v_real_val = pkt.get("v_real")
    if v_real_val is None:
        v_real_val = pkt.get("v_est")
    steer_cmd_val = pkt.get("steer_cmd_deg")
    if steer_cmd_val is None:
        steer_cmd_val = pkt.get("steer_deg")
    steer_act_val = pkt.get("steer_actual_deg")
    if steer_act_val is None:
        steer_act_val = pkt.get("steer_deg")

    header = struct.pack(
        header_fmt,
        b"FOLK",
        total_len,
        _i(pkt.get("time_step"), 0),
        _f(pkt.get("timestamp"), time.time()),
        _f(pkt.get("sim_time"), 0.0),
        _f(pkt.get("v_cmd"), 0.0),
        _f(v_real_val, 0.0),
        _f(steer_cmd_val, 0.0),
        _f(steer_act_val, 0.0),
        _f(pkt.get("yaw_deg"), 0.0),
        _f(pkt.get("pitch_deg"), 0.0),
        _f(pkt.get("roll_deg"), 0.0),
        _f(pkt.get("gyro_z"), 0.0),
        _f(pkt.get("accel_fwd"), 0.0),
        _f(pkt.get("accel_lat"), 0.0),
        _f(pkt.get("slip_ratio"), 0.0),
        _f(pkt.get("f_tof"), 0.0),
        _f(pkt.get("plan_ms"), 0.0),
        _f(pkt.get("map_ms"), 0.0),
        _f(pkt.get("scout_ms"), 0.0),
        _f(rpms_cmd[0] if len(rpms_cmd) > 0 else 0.0),
        _f(rpms_cmd[1] if len(rpms_cmd) > 1 else 0.0),
        _f(rpms_cmd[2] if len(rpms_cmd) > 2 else 0.0),
        _f(rpms_cmd[3] if len(rpms_cmd) > 3 else 0.0),
        _f(rpms_act[0] if len(rpms_act) > 0 else 0.0),
        _f(rpms_act[1] if len(rpms_act) > 1 else 0.0),
        _f(rpms_act[2] if len(rpms_act) > 2 else 0.0),
        _f(rpms_act[3] if len(rpms_act) > 3 else 0.0),
        *[_f(tof_ranges[i], 0.0) for i in range(16)],
        _f(gap[0] if len(gap) > 0 else 0.0),
        _f(gap[1] if len(gap) > 1 else 0.0),
        _f(gap[2] if len(gap) > 2 else 0.0),
        int(rows),
        int(cols),
        _f(bounds[0], -1.25), _f(bounds[1], 1.25), _f(bounds[2], 0.0), _f(bounds[3], 2.60),
        len(prob_comp_bytes),
        raw_costmap_len,
        len(haz_comp_bytes),
        raw_costmap_len,
        len(meta_bytes)
    )

    return header + prob_comp_bytes + haz_comp_bytes + meta_bytes


class DebugHTTPRequestHandler(BaseHTTPRequestHandler):
    """Handles HTTP requests for Mission Control UI and REST endpoints."""
    protocol_version = "HTTP/1.1"

    def setup(self):
        super().setup()
        try:
            self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except Exception:
            pass

    def log_message(self, format, *args):
        # Silence routine request logging to prevent terminal spam
        pass

    def do_GET(self):
        # Phone page: answered before the UDP registration below, which would stream full telemetry to it
        phone_path = urlparse(self.path).path.rstrip("/")
        if phone_path == "/phone":
            self._serve_file(PHONE_HTML_PATH, "text/html; charset=utf-8")
            return
        if phone_path == "/api/run":
            self._send_json(STATE.get_run_status())
            return

        # Auto-register external client IP for direct high-speed UDP streaming
        client_ip = self.client_address[0]
        if client_ip not in ("127.0.0.1", "localhost", "::1"):
            STATE.register_client_target((client_ip, PORT_UDP_RECV))

        parsed = urlparse(self.path)
        path = parsed.path

        if path == "/ws_live":
            upgrade = self.headers.get("Upgrade", "").lower()
            ws_key = self.headers.get("Sec-WebSocket-Key", "")
            if "websocket" in upgrade and ws_key:
                self._handle_websocket_upgrade(ws_key)
                return

        if path in ("/", "/index.html"):
            self._serve_file(HTML_PATH, "text/html")

        elif path == "/api/status":
            self._serve_status()

        elif path == "/api/auto_servo_center":
            self._send_json(STATE.auto_servo_center.get_status())

        elif path == "/api/auto_steering_cal":
            st = STATE.auto_steering_cal.get_status()
            st["calibration"] = STATE.get_servo_calibration()
            self._send_json(st)

        elif path == "/api/live":
            self._serve_live()

        elif path == "/api/live_bin":
            self._serve_live_bin()

        elif path.startswith("/api/register_client"):
            qs = parse_qs(parsed.query)
            target_ip = qs.get("ip", [client_ip])[0]
            port = PORT_UDP_RECV
            if "port" in qs:
                try:
                    port = int(qs["port"][0])
                except ValueError:
                    pass
            STATE.register_client_target((target_ip, port))
            self._send_json({"status": "registered", "target": [target_ip, port]})

        elif path.startswith("/api/frame_bin/"):
            try:
                frame_id = int(path.split("/")[-1])
                self._serve_frame_bin(frame_id)
            except ValueError:
                self.send_error(400, "Invalid frame ID")

        elif path.startswith("/api/frame/"):
            try:
                frame_id = int(path.split("/")[-1])
                self._serve_frame(frame_id)
            except ValueError:
                self._send_json({"error": "Invalid frame ID"}, 400)

        elif path == "/api/anomalies":
            self._serve_anomalies()

        elif path == "/api/sessions":
            self._serve_sessions()

        elif path == "/api/download":
            self._serve_download(parse_qs(parsed.query))

        else:
            self._send_json({"error": "Not Found"}, 404)

    def do_OPTIONS(self):
        self.send_response(204)
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")
        self.end_headers()

    def do_POST(self):
        parsed = urlparse(self.path)
        path = parsed.path
        if path in ("/api/run/start", "/api/run/stop"):
            self._handle_run_command(start=path.endswith("/start"))
            return
        if path in ("/api/mcu/command", "/api/motor/command"):
            content_len = int(self.headers.get("Content-Length", 0))
            body = self.rfile.read(content_len) if content_len > 0 else b"{}"
            try:
                data = json.loads(body.decode("utf-8"))
            except Exception:
                self._send_json({"error": "Invalid JSON"}, 400)
                return

            action = data.get("action", "").lower()
            cmd_str = ""
            if action in COUNTDOWN_CANCEL_ACTIONS:
                STATE.cancel_countdown(f"Start cancelled from dashboard ({action})")

            if action == "motors":
                enable = data.get("enable", True)
                cmd_str = "MOTORS\n" if enable else "DISABLE\n"
            elif action == "estop":
                cmd_str = "ESTOP\n"
            elif action == "pid":
                kp = float(data.get("kp", 0.1))
                ki = float(data.get("ki", 1.5))
                cmd_str = f"PID {kp:.3f} {ki:.3f}\n"
            elif action == "calib":
                axle = int(data.get("axle", 0))
                motor = int(data.get("motor", 1))
                voltage = float(data.get("voltage", 4.0))
                cmd_str = f"CALIB {axle} {motor} {voltage:.1f}\n"
            elif action == "calib_all":
                base_v = float(data.get("voltage", 4.0))
                v_fl = float(data.get("v_fl", base_v))
                v_fr = float(data.get("v_fr", base_v))
                v_rl = float(data.get("v_rl", base_v))
                v_rr = float(data.get("v_rr", base_v))
                cmd_str = f"CALIB_ALL {v_fl:.1f} {v_fr:.1f} {v_rl:.1f} {v_rr:.1f}\n"
            elif action in ("lr_swap", "enc_swap"):
                axle = str(data.get("axle", "")).upper()[:1]
                if axle not in ("F", "R"):
                    self._send_json({"error": "axle must be F or R"}, 400)
                    return
                swapped = 1 if data.get("swapped") else 0
                verb = "LR_SWAP" if action == "lr_swap" else "ENC_SWAP"
                cmd_str = f"{verb} {axle} {swapped}\n"
            elif action == "wheel_sign":
                wheel = str(data.get("wheel", "")).upper()
                if wheel not in ("FL", "FR", "RL", "RR"):
                    self._send_json({"error": "wheel must be FL, FR, RL or RR"}, 400)
                    return
                sign = -1 if int(data.get("sign", 1)) < 0 else 1
                cmd_str = f"WSIGN {wheel} {sign}\n"
            elif action == "save":
                cmd_str = "SAVE\n"
            elif action == "dfu":
                cmd_str = "DFU\n"
            elif action == "speed":
                v = float(data.get("v", 0.0))
                cmd_str = f"V {v:.2f}\n"
            elif action == "steer":
                deg = float(data.get("deg", 0.0))
                max_deg = max(5.0, float(STATE.get_servo_calibration().get("effective_max_steer_deg", 32.2166)))
                # Convert steering angle (-max_deg..+max_deg) to servo dial angle (0..180 deg, 90=Center, 0=Left, 180=Right)
                dial_deg = max(0.0, min(180.0, 90.0 - (deg / max_deg) * 90.0))
                cmd_str = f"A {dial_deg:.1f}\n"
            elif action == "steer_lock":
                # Bench Hard Left/Right: drive the saved Min/Max PWM itself (PRAW = absolute, no trim),
                # not the symmetric limit that "steer" and the planner use.
                cal = STATE.get_servo_calibration()
                if data.get("side") == "left":
                    pwm_us, lock_deg = cal["servo_min_us"], float(cal["left_angle_deg"])
                elif data.get("side") == "right":
                    pwm_us, lock_deg = cal["servo_max_us"], -float(cal["right_angle_deg"])
                else:
                    self._send_json({"error": "steer_lock side must be 'left' or 'right'"}, 400)
                    return
                cmd_str = f"PRAW {float(pwm_us):.1f} {lock_deg:.2f}\n"
            elif action == "trim":
                slider_trim = max(-60.0, min(60.0, float(data.get("trim_us", 0.0))))
                with STATE.lock:
                    center_us = STATE.servo_center_us
                total_trim_us = max(-500.0, min(500.0, (center_us - BASE_SERVO_NEUTRAL_US) + slider_trim))
                cmd_str = f"TRIM {total_trim_us:.1f}\n"
            elif action == "save_trim_center":
                slider_trim = max(-60.0, min(60.0, float(data.get("trim_us", 0.0))))
                new_center = STATE.save_servo_center(STATE.servo_center_us + slider_trim)
                total_trim_us = max(-500.0, min(500.0, new_center - BASE_SERVO_NEUTRAL_US))
                cmd_str = f"TRIM {total_trim_us:.1f}\n"
            elif action == "pulse":
                pulse = float(data.get("pulse", BASE_SERVO_NEUTRAL_US))
                cmd_str = f"P {pulse:.0f}\n"
            elif action == "servo_hold_neutral":
                # Hold the servo at exactly SERVO_MOUNT_NEUTRAL_US, ignoring trim, so the
                # horn can be mounted at the servo's true middle. RESET / any steer
                # command / Auto Center releases it.
                if STATE.esp_supports_servo_cal():
                    cmd_str = f"PRAW {SERVO_MOUNT_NEUTRAL_US:.1f} 0.0\n"
                else:
                    # Old firmware: A 90 = compiled neutral (1510), TRIM 0 removes the offset
                    cmd_str = "TRIM 0.0\nA 90.0\n"
            elif action == "bench":
                if "enabled" in data:
                    STATE.fake_data_active = bool(data["enabled"])
                else:
                    STATE.fake_data_active = not STATE.fake_data_active
                cmd_str = "BENCH\n"
            elif action == "reset":
                cmd_str = "RESET\n"
            elif action in ("reconnect", "reset_ports"):
                cmd_str = "RECONNECT\n"
            elif action == "status":
                cmd_str = "STATUS\n"
            elif action == "planner":
                enable = bool(data.get("enable", False))
                cmd_str = "START\n" if enable else "STOP\n"
            elif action == "new_session_reset_flow":
                cmd_str = "NEW_SESSION_RESET_FLOW\n"
            elif action == "auto_servo_center":
                enable = bool(data.get("enable", True))
                if enable:
                    res = STATE.auto_servo_center.start(
                        max_iterations=data.get("max_iterations"),
                        cruise_speed=data.get("cruise_speed"),
                        drive_distance_m=data.get("drive_distance_m"),
                        tolerance_deg_per_m=data.get("tolerance_deg_per_m"),
                        trim_offset_us=data.get("trim_offset_us"),
                        retune_endpoints=bool(data.get("retune_endpoints", False)),
                    )
                    self._send_json({
                        "status": "started" if res.get("started") else "error",
                        "error": res.get("error"),
                        "action": action,
                        "servo_center_us": STATE.servo_center_us,
                        "servo_calibration": STATE.get_servo_calibration(),
                        "auto_servo_center": STATE.auto_servo_center.get_status(),
                    }, 200 if res.get("started") else 409)
                else:
                    STATE.auto_servo_center.stop()
                    self._send_json({
                        "status": "stopped",
                        "action": action,
                        "servo_center_us": STATE.servo_center_us,
                        "servo_calibration": STATE.get_servo_calibration(),
                        "auto_servo_center": STATE.auto_servo_center.get_status(),
                    })
                return
            elif action == "auto_servo_center_stop":
                STATE.auto_servo_center.stop()
                self._send_json({
                    "status": "stopped",
                    "action": action,
                    "servo_center_us": STATE.servo_center_us,
                    "servo_calibration": STATE.get_servo_calibration(),
                    "auto_servo_center": STATE.auto_servo_center.get_status(),
                })
                return
            elif action in ("auto_steering_cal", "auto_steering_retune"):
                enable = bool(data.get("enable", True))
                if enable:
                    mode = "retarget_saved_angles" if action == "auto_steering_retune" else str(data.get("mode", "calibrate_endpoints"))
                    res = STATE.auto_steering_cal.start(
                        mode=mode,
                        min_pwm_us=data.get("min_pwm_us"),
                        max_pwm_us=data.get("max_pwm_us"),
                        arc_distance_m=data.get("arc_distance_m"),
                        cruise_speed=data.get("cruise_speed"),
                        inner_lock_deg=data.get("inner_lock_deg"),
                        outer_lock_deg=data.get("outer_lock_deg"),
                        tolerance_deg=data.get("tolerance_deg"),
                        max_iterations=data.get("max_iterations"),
                    )
                    self._send_json({
                        "status": "started" if res.get("started") else "error",
                        "error": res.get("error"),
                        "action": action,
                        "servo_calibration": STATE.get_servo_calibration(),
                        "auto_steering_cal": STATE.auto_steering_cal.get_status(),
                    }, 200 if res.get("started") else 409)
                else:
                    STATE.auto_steering_cal.stop()
                    self._send_json({
                        "status": "stopped",
                        "action": action,
                        "servo_calibration": STATE.get_servo_calibration(),
                        "auto_steering_cal": STATE.auto_steering_cal.get_status(),
                    })
                return
            elif action == "auto_steering_cal_stop":
                STATE.auto_steering_cal.stop()
                self._send_json({
                    "status": "stopped",
                    "action": action,
                    "servo_calibration": STATE.get_servo_calibration(),
                    "auto_steering_cal": STATE.auto_steering_cal.get_status(),
                })
                return
            elif action == "sync_vehicle_config":
                param_keys = ("min_pwm_us", "max_pwm_us", "inner_lock_deg", "outer_lock_deg",
                              "arc_distance_m", "cruise_speed")
                if any(k in data for k in param_keys):
                    try:
                        STATE.save_manual_steering_params(data)
                    except ValueError as e:
                        self._send_json({"ok": False, "error": str(e)}, 400)
                        return
                res = STATE.sync_calibration_to_vehicle_config()
                res["servo_calibration"] = STATE.get_servo_calibration()
                self._send_json(res, 200 if res.get("ok") else 500)
                return
            elif action == "keepalive":
                cmd_str = "CLI_KEEPALIVE\n"
            elif action == "raw":
                cmd_str = f"{data.get('cmd', '').strip()}\n"
            else:
                self._send_json({"error": f"Unknown action: {action}"}, 400)
                return

            if action in ("estop", "reset", "speed", "steer", "steer_lock", "pulse", "bench", "servo_hold_neutral") or (action == "motors" and not data.get("enable", True)) or (action == "planner" and data.get("enable", False)):
                if STATE.auto_servo_center.is_running():
                    STATE.auto_servo_center.stop(f"Aborted due to {action}")
                if STATE.auto_steering_cal.is_running():
                    STATE.auto_steering_cal.stop(f"Aborted due to {action}")

            if action == "planner":
                ok = STATE.set_planner_run(bool(data.get("enable", False)))
            elif action == "new_session_reset_flow":
                ok = send_planner_cmd(cmd_str.encode("utf-8"))
                if STATE.recorder is not None:
                    try:
                        rec_dir = STATE.recorder.output_dir
                        STATE.recorder.stop()
                        STATE.recorder = TelemetryFlightRecorder(output_dir=rec_dir)
                        STATE.recorder.start()
                    except Exception as e:
                        print(f"[DebugServer] Recorder rotate error: {e}")
                with STATE.lock:
                    STATE.flog_frames = 0
                    STATE.flog_dropped = 0
                    STATE.flog_bytes = 0
                    STATE.latest_pkt["track_flow"] = {
                        "locked": False,
                        "conf": 0.0,
                        "lap_len_m": 0.0,
                        "s_m": 0.0,
                        "laps": 0,
                    }
                    STATE.invalidate_caches()
            elif action == "save_trim_center":
                ok = True
                for cal_cmd in build_esp_servo_cal_commands(STATE.get_servo_calibration(), save_nvs=True):
                    ok = send_mcu_cmd(cal_cmd) and ok
            elif action == "servo_hold_neutral":
                ok = True
                for line in cmd_str.splitlines():
                    ok = send_mcu_cmd(f"{line}\n".encode("utf-8")) and ok
            else:
                ok = send_mcu_cmd(cmd_str.encode("utf-8"))

            # Update cached state
            with STATE.lock:
                if action == "speed":
                    STATE.latest_pkt["v_cmd"] = float(data.get("v", 0.0))
                elif action == "steer":
                    STATE.latest_pkt["steer_cmd_deg"] = float(data.get("deg", 0.0))
                elif action == "steer_lock":
                    STATE.latest_pkt["steer_cmd_deg"] = lock_deg
                elif action == "estop":
                    STATE.latest_pkt["v_cmd"] = 0.0
                    STATE.latest_pkt["mode"] = "ESTOP"
                elif action == "motors":
                    STATE.latest_pkt["mode"] = "DRIVE" if data.get("enable", True) else "IDLE"
                elif action == "bench":
                    if "flags" not in STATE.latest_pkt:
                        STATE.latest_pkt["flags"] = {}
                    STATE.latest_pkt["flags"]["fake_data"] = STATE.fake_data_active
                    STATE.invalidate_caches()
                if action != "keepalive":
                    STATE.latest_pkt["last_action"] = action
                    STATE.latest_pkt["last_cmd_sent"] = cmd_str.strip()

            self._send_json({
                "status": "dispatched" if ok else "failed",
                "action": action,
                "cmd": cmd_str.strip(),
                "fake_data": STATE.fake_data_active,
                "planner_running": STATE.planner_running,
                "servo_center_us": STATE.servo_center_us,
                "servo_calibration": STATE.get_servo_calibration(),
                "pipe": "pi4 -> esp32 -> stm32"
            })
        else:
            self._send_json({"error": "Endpoint not found"}, 404)

    def _handle_run_command(self, start: bool):
        """Phone Start (countdown) / Stop. Both answer with the resulting run status."""
        content_len = int(self.headers.get("Content-Length") or 0)
        body = self.rfile.read(content_len) if content_len > 0 else b""
        error = None
        if start:
            try:
                token = json.loads(body.decode("utf-8")).get("token")
            except Exception:
                token = None
            error = STATE.start_countdown(token)
        elif not STATE.phone_stop():
            error = "Stop command could not be sent"
        self._send_json({"ok": error is None, "error": error, **STATE.get_run_status()}, 200 if error is None else 409)

    def _handle_websocket_upgrade(self, ws_key: str):
        guid = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
        accept = base64.b64encode(hashlib.sha1((ws_key.strip() + guid).encode("utf-8")).digest()).decode("utf-8")
        handshake = (
            "HTTP/1.1 101 Switching Protocols\r\n"
            "Upgrade: websocket\r\n"
            "Connection: Upgrade\r\n"
            f"Sec-WebSocket-Accept: {accept}\r\n\r\n"
        )
        sock = self.connection
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        sock.settimeout(0.2)
        sock.sendall(handshake.encode("utf-8"))

        STATE.register_ws_client(sock)
        # Push latest frame immediately on connect
        with STATE.lock:
            cur_bin = STATE.get_cached_bin()
        if cur_bin:
            STATE.broadcast_ws_binary(cur_bin)

        try:
            while True:
                try:
                    data = sock.recv(1024)
                    if not data:
                        break
                    # Close frame
                    if (data[0] & 0x0F) == 0x08:
                        break
                    # Ping frame -> reply pong
                    elif (data[0] & 0x0F) == 0x09:
                        pong = bytearray(data)
                        pong[0] = (pong[0] & 0xF0) | 0x0A
                        sock.sendall(pong)
                except (socket.timeout, TimeoutError):
                    # Telemetry clients stream downlink; lack of uplink frames is normal
                    continue
        except Exception:
            pass
        finally:
            STATE.unregister_ws_client(sock)
            try:
                sock.close()
            except Exception:
                pass

    def _serve_file(self, filepath: str, content_type: str):
        if not os.path.exists(filepath):
            self.send_error(404, "File not found")
            return
        try:
            with open(filepath, "rb") as f:
                content = f.read()
            self.send_response(200)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(content)))
            self.send_header("Connection", "keep-alive")
            self.send_header("Cache-Control", "no-cache")
            self.end_headers()
            self.wfile.write(content)
        except Exception as e:
            self.send_error(500, f"Error reading file: {e}")

    def _send_json(self, data: Any, code: int = 200):
        body = json.dumps(data).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Connection", "keep-alive")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(body)

    def _serve_status(self):
        stats = get_system_cpu_stats()
        now = time.time()
        rec_dir = STATE.recorder.output_dir if STATE.recorder else STATE.recordings_dir
        active_log_path = STATE.recorder.db_path if STATE.recorder else STATE.flog_path
        if (now - STATE._last_disk_check) >= 5.0:
            STATE._last_disk_check = now
            try:
                _, _, disk_free = shutil.disk_usage(rec_dir if os.path.exists(rec_dir) else CURR_DIR)
                STATE._cached_disk_free = round(disk_free / (1024**3), 2)
            except Exception:
                pass
            if active_log_path and os.path.exists(active_log_path):
                try:
                    STATE._cached_db_size = round(os.path.getsize(active_log_path) / (1024 * 1024), 2)
                except Exception:
                    pass
            elif STATE.flog_bytes > 0:
                STATE._cached_db_size = round(STATE.flog_bytes / (1024 * 1024), 2)

        if STATE.recorder:
            session_id = STATE.recorder.session_id
            min_frame_id = getattr(STATE.recorder, "min_frame_id", 1)
            total_recorded = STATE.recorder.total_frames_recorded
            dropped_frames = STATE.recorder.dropped_frames
            pruned_frames = STATE.recorder.pruned_frames_count
            driving_seconds = round(STATE.recorder.total_driving_seconds, 1)
            driving_minutes = round(STATE.recorder.total_driving_seconds / 60.0, 1)
            max_buffer_minutes = round((STATE.recorder.max_driving_seconds / 60.0), 1)
            recorder_mode = "sqlite"
        else:
            session_id = STATE.flog_session_id or "none"
            min_frame_id = 1
            total_recorded = STATE.flog_frames
            dropped_frames = STATE.flog_dropped
            pruned_frames = 0
            driving_seconds = round(total_recorded / 60.0, 1)
            driving_minutes = round(driving_seconds / 60.0, 1)
            max_buffer_minutes = 0.0
            recorder_mode = "flog"

        data = {
            "session_id": session_id,
            "recorder_mode": recorder_mode,
            "min_frame_id": min_frame_id,
            "total_recorded": total_recorded,
            "dropped_frames": dropped_frames,
            "pruned_frames": pruned_frames,
            "driving_seconds": driving_seconds,
            "driving_minutes": driving_minutes,
            "max_buffer_minutes": max_buffer_minutes,
            "file_size_mb": STATE._cached_db_size,
            "disk_free_gb": STATE._cached_disk_free,
            "temp_c": stats.get("temp_c", 0.0),
            "loop_hz": round(STATE.loop_hz, 1),
            "cpu_affinity": list(get_core_affinity()),
            "servo_center_us": STATE.servo_center_us,
            "esp_servo_center_us": STATE.esp_servo_center_us,
            "esp_servo_cal_supported": STATE.esp_servo_cal_supported,
            "servo_calibration": STATE.get_servo_calibration(),
            "auto_servo_center": STATE.auto_servo_center.get_status(),
            "auto_steering_cal": STATE.auto_steering_cal.get_status(),
        }
        self._send_json(data)

    def _serve_live(self):
        STATE.last_http_live_poll = time.time()
        STATE.sync_hud_presence()
        with STATE.lock:
            body = STATE.get_cached_json()
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Connection", "keep-alive")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(body)

    def _serve_live_bin(self):
        STATE.last_http_live_poll = time.time()
        STATE.sync_hud_presence()
        with STATE.lock:
            body = STATE.get_cached_bin()
        self.send_response(200)
        self.send_header("Content-Type", "application/octet-stream")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Connection", "keep-alive")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(body)

    def _serve_frame(self, frame_id: int):
        if not STATE.recorder:
            self._send_json({"error": "No active recorder"}, 500)
            return

        reader = TelemetryLogReader(STATE.recorder.db_path)
        frame_data = reader.get_frame(frame_id)
        if frame_data:
            self._send_json(frame_data)
        else:
            self._send_json({"error": f"Frame {frame_id} not found"}, 404)

    def _serve_frame_bin(self, frame_id: int):
        if not STATE.recorder:
            self.send_error(500, "No active recorder")
            return

        reader = TelemetryLogReader(STATE.recorder.db_path)
        frame_data = reader.get_frame(frame_id)
        if frame_data:
            try:
                body = build_live_binary_packet(frame_data)
            except Exception as e:
                self.send_error(500, f"Failed to pack frame {frame_id}: {e}")
                return
            self.send_response(200)
            self.send_header("Content-Type", "application/octet-stream")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()
            self.wfile.write(body)
        else:
            self.send_error(404, f"Frame {frame_id} not found")

    def _serve_anomalies(self):
        if not STATE.recorder:
            self._send_json([])
            return
        reader = TelemetryLogReader(STATE.recorder.db_path)
        anoms = reader.get_anomalies()
        self._send_json(anoms)

    def _serve_sessions(self):
        rec_dir = STATE.recorder.output_dir if STATE.recorder else STATE.recordings_dir
        if not rec_dir or not os.path.isdir(rec_dir):
            self._send_json([])
            return
        cur_name = os.path.basename(STATE.recorder.db_path) if STATE.recorder else (os.path.basename(STATE.flog_path) if STATE.flog_path else "")
        candidates = []
        for fname in os.listdir(rec_dir):
            if not fname.endswith((".flog", ".db")):
                continue
            fpath = os.path.join(rec_dir, fname)
            if not os.path.isfile(fpath):
                continue
            try:
                st = os.stat(fpath)
                wal_size = 0
                if fname.endswith(".db"):
                    wal_path = fpath + "-wal"
                    wal_size = os.path.getsize(wal_path) if os.path.exists(wal_path) else 0
                candidates.append((st.st_mtime, st.st_size + wal_size, fname, fpath))
            except Exception:
                pass
        candidates.sort(key=lambda item: item[0], reverse=True)

        sessions = []
        for mtime, total_size, fname, fpath in candidates[:12]:
            frames = 0
            try:
                if fname.endswith(".flog"):
                    frames = get_flog_frame_count(fpath)
                else:
                    reader = TelemetryLogReader(fpath)
                    _, _, frames = reader.get_frame_bounds()
                    reader.close()
            except Exception:
                pass
            sessions.append({
                "filename": fname,
                "size_bytes": total_size,
                "mtime": mtime,
                "frames": int(frames or 0),
                "is_current": bool(cur_name and fname == cur_name),
            })
        self._send_json(sessions)

    def _serve_download(self, query: Optional[Dict[str, List[str]]] = None):
        rec_dir = STATE.recorder.output_dir if STATE.recorder else STATE.recordings_dir
        target_path = ""
        if query and "file" in query and query["file"]:
            req_name = os.path.basename(query["file"][0])
            if not req_name.endswith((".flog", ".db")):
                self.send_error(400, "Invalid session filename")
                return
            target_path = os.path.join(rec_dir, req_name)
        elif STATE.flog_path and os.path.exists(STATE.flog_path):
            target_path = STATE.flog_path
        elif STATE.recorder and os.path.exists(STATE.recorder.db_path):
            target_path = STATE.recorder.db_path
        elif os.path.isdir(rec_dir):
            cand = [
                os.path.join(rec_dir, f)
                for f in os.listdir(rec_dir)
                if f.endswith((".flog", ".db")) and os.path.isfile(os.path.join(rec_dir, f))
            ]
            if cand:
                cand.sort(key=lambda p: os.path.getmtime(p), reverse=True)
                target_path = cand[0]

        if not target_path or not os.path.exists(target_path):
            self.send_error(404, "Recording not found")
            return

        filename = os.path.basename(target_path)
        if filename.endswith(".flog"):
            try:
                with open(target_path, "rb") as f:
                    content = f.read()
                self.send_response(200)
                self.send_header("Content-Type", "application/octet-stream")
                self.send_header("Content-Disposition", f'attachment; filename="{filename}"')
                self.send_header("Content-Length", str(len(content)))
                self.end_headers()
                self.wfile.write(content)
            except Exception as e:
                self.send_error(500, f"Error sending file: {e}")
            return

        tmp_path = None
        try:
            # Use sqlite3.backup() so frames still buffered in the WAL (-wal)
            # are merged into a consistent, self-contained .db snapshot.
            fd, tmp_path = tempfile.mkstemp(suffix=".db", prefix="dl_")
            os.close(fd)
            src_conn = sqlite3.connect(target_path, timeout=10.0)
            dst_conn = sqlite3.connect(tmp_path)
            try:
                src_conn.backup(dst_conn)
            finally:
                dst_conn.close()
                src_conn.close()

            with open(tmp_path, "rb") as f:
                content = f.read()
            self.send_response(200)
            self.send_header("Content-Type", "application/octet-stream")
            self.send_header("Content-Disposition", f'attachment; filename="{filename}"')
            self.send_header("Content-Length", str(len(content)))
            self.end_headers()
            self.wfile.write(content)
        except Exception as e:
            self.send_error(500, f"Error sending file: {e}")
        finally:
            if tmp_path and os.path.exists(tmp_path):
                try:
                    os.remove(tmp_path)
                except OSError:
                    pass


def udp_listener_worker():
    """
    Dedicated UDP telemetry ingestion and high-speed laptop forwarder on Core 2.
    Receives packets from Core 1 Planner, records to SQLite WAL flight recorder,
    and forwards full-fidelity 1cm telemetry directly to laptop workstation.
    """
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    # 2 MB socket receive buffer prevents kernel drops during peak burst traffic
    try:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 2097152)
    except Exception:
        pass

    try:
        sock.bind((HOST_BIND, PORT_UDP_RECV))
        print(f"[DebugServer] UDP Telemetry Listener active on {HOST_BIND}:{PORT_UDP_RECV}")
    except Exception as e:
        print(f"[DebugServer FATAL] Failed to bind UDP {HOST_BIND}:{PORT_UDP_RECV}: {e}")
        return

    sock.settimeout(1.0)

    # UDP Forwarder socket to laptop (broadcast + direct unicast)
    fwd_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        fwd_sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    except Exception:
        pass
    fwd_sock.setblocking(False)

    while True:
        try:
            data, _ = sock.recvfrom(65535)

            # Direct binary UDP forward to laptop (zero re-encoding or serialization overhead)
            with STATE.lock:
                targets = list(STATE.forward_targets)
            for target in targets:
                try:
                    fwd_sock.sendto(data, target)
                except Exception:
                    pass

            pkt = json.loads(data.decode("utf-8"))

            now = time.time()
            STATE.total_frames_received += 1
            STATE._hz_counter += 1

            if now - STATE._last_hz_calc >= 1.0:
                STATE.loop_hz = STATE._hz_counter / (now - STATE._last_hz_calc)
                STATE._hz_counter = 0
                STATE._last_hz_calc = now

            is_planner = ("best_line" in pkt) or ("plan_ms" in pkt) or ("corridor_left" in pkt) or ("flog_session_id" in pkt)
            STATE.note_run_telemetry(pkt, is_planner)
            tof_diag_keys = (
                "tof_target0_mm",
                "tof_target1_mm",
                "tof_target0_status",
                "tof_target1_status",
            )
            planner_merge_keys = (
                "seq",
                "mcu_timestamp_us",
                "v_est",
                "rpms_cmd",
                "rpms_act",
                "flags",
                "mcu_msg",
                "mcu_log",
                "slip_state",
                "slip_ratio",
                "servo_pulse_us",
                "mcu_main_connected",
                "mcu_tof_connected",
                "mcu_main_port",
                "mcu_tof_port",
                "esp_servo_center_us",
                "esp_servo_trim_us",
                "esp_servo_cal",
                "esp_servo_cal_supported",
                "stm32_telem",
            )

            with STATE.lock:
                if "flog_session_id" in pkt:
                    STATE.flog_session_id = str(pkt.get("flog_session_id") or "")
                    STATE.flog_path = str(pkt.get("flog_path") or "")
                    STATE.flog_frames = int(pkt.get("flog_frames") or 0)
                    STATE.flog_dropped = int(pkt.get("flog_dropped") or 0)
                    STATE.flog_bytes = int(pkt.get("flog_bytes") or 0)
                if pkt.get("esp_servo_cal_supported"):
                    STATE.esp_servo_cal_supported = True
                if isinstance(pkt.get("esp_servo_cal"), dict):
                    STATE.esp_servo_cal = dict(pkt["esp_servo_cal"])
                    STATE.esp_servo_cal_supported = True
                if pkt.get("esp_servo_center_us") is not None:
                    try:
                        esp_c = float(pkt["esp_servo_center_us"])
                        if SERVO_PULSE_MIN_US <= esp_c <= SERVO_PULSE_MAX_US:
                            STATE.esp_servo_center_us = round(esp_c, 1)
                            if not STATE._has_saved_trim_file and not STATE.auto_servo_center.is_running() and not STATE.auto_steering_cal.is_running():
                                updated_cal, _ = shift_calibration_for_new_center(STATE.servo_calibration, STATE.esp_servo_center_us)
                                STATE.servo_calibration = updated_cal
                                STATE.servo_center_us = float(updated_cal["servo_center_us"])
                                STATE.auto_steering_cal.sync_calibration_view(updated_cal)
                    except Exception:
                        pass
                tof_diag_cache = getattr(STATE, "_latest_tof_diag", None)
                if tof_diag_cache is None:
                    tof_diag_cache = {}
                    STATE._latest_tof_diag = tof_diag_cache

                for tk in tof_diag_keys:
                    if tk in pkt:
                        tof_diag_cache[tk] = pkt[tk]
                if isinstance(pkt.get("stm32_telem"), dict):
                    STATE._latest_stm32_telem = dict(pkt["stm32_telem"])
                elif not pkt.get("mcu_main_connected", True) and not is_planner:
                    STATE._latest_stm32_telem = None

                planner_active = (now - STATE.last_planner_pkt_time <= 1.0)
                if is_planner:
                    if tof_diag_cache:
                        for tk, tv in tof_diag_cache.items():
                            if tk not in pkt:
                                pkt[tk] = tv
                    latest_stm32 = getattr(STATE, "_latest_stm32_telem", None)
                    if latest_stm32 is not None and "stm32_telem" not in pkt:
                        pkt["stm32_telem"] = latest_stm32
                    STATE.latest_pkt = dict(pkt)
                    STATE.last_planner_pkt_time = now
                    planner_active = True
                elif not planner_active:
                    # Planner is offline: show direct MCU / bridge telemetry
                    STATE.latest_pkt = dict(pkt)
                else:
                    # Planner is active: copy before merging non-ToF live chassis/link status fields
                    updated = dict(STATE.latest_pkt)
                    for k in planner_merge_keys:
                        if k in pkt:
                            updated[k] = pkt[k]
                    STATE.latest_pkt = updated

                STATE.last_pkt_time = now
                STATE.invalidate_caches()
                should_ws_push = (
                    is_planner
                    and STATE.has_ws_clients()
                    and (now - getattr(STATE, "_last_ws_push", 0.0) >= 0.066)
                )
                bin_data = STATE.get_cached_bin() if should_ws_push else None

            STATE.sync_hud_presence()

            # Push live binary frame to connected WebSockets (throttled to ~15 Hz, only when browser attached)
            if bin_data:
                STATE._last_ws_push = now
                STATE.broadcast_ws_binary(bin_data)

        except socket.timeout:
            STATE.sync_hud_presence()
            continue
        except Exception as e:
            # Drop bad packets without crashing
            continue


def run_debug_server():
    """Main launcher for Debug Server & Flight Recorder on Core 2."""
    def _handle_sigterm(_signum, _frame):
        raise KeyboardInterrupt()

    signal.signal(signal.SIGTERM, _handle_sigterm)

    print("=" * 70)
    print("  FOLKRACE PI 4: REAL-TIME DEBUG SERVER & FLIGHT RECORDER")
    print("=" * 70)

    # 1. HARD HARDWARE ISOLATION: Pin strictly to Core 2 (or 2+3 for I/O)
    set_core_affinity({2, 3}, "DebugServer")

    # 2. Configure recordings directory (Core 1 records append-only .flog directly)
    recordings_dir = os.path.join(CURR_DIR, "data", "recordings")
    os.makedirs(recordings_dir, exist_ok=True)
    STATE.recordings_dir = recordings_dir
    STATE.recorder = None

    # 3. Start UDP Listener Thread on Core 2
    udp_thread = threading.Thread(target=udp_listener_worker, name="UDPListener", daemon=True)
    udp_thread.start()

    # 4. Start High-Performance Threading HTTP & WebSocket Server on Core 2
    server_address = (HOST_BIND, PORT_HTTP)
    httpd = ThreadingHTTPServer(server_address, DebugHTTPRequestHandler)
    print(f"[DebugServer] Web Mission Control GUI: http://localhost:{PORT_HTTP} or http://robot:{PORT_HTTP}")
    print(f"[DebugServer] Phone start/stop page: http://<pi-ip>:{PORT_HTTP}/phone")
    print(f"[DebugServer] Flight logs directory (.flog): {recordings_dir}")
    print("=" * 70)

    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\n[DebugServer] Shutting down...")
    finally:
        STATE.cancel_countdown("Start cancelled: debug server shutting down")
        if STATE.auto_servo_center.is_running():
            STATE.auto_servo_center.stop("DebugServer shutting down")
        if STATE.auto_steering_cal.is_running():
            STATE.auto_steering_cal.stop("DebugServer shutting down")
        send_mcu_cmd(b"ESTOP\n")
        httpd.server_close()
        if STATE.recorder:
            STATE.recorder.stop()


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description="Folkrace Debug Server")
    parser.add_argument("--port", type=int, default=PORT_HTTP, help="HTTP port")
    args = parser.parse_args()
    PORT_HTTP = args.port
    run_debug_server()

