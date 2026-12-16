#!/usr/bin/env python3
"""
================================================================================
  FOLKRACE PI 4: REAL-TIME PATH PLANNER RUNNER (CORE 1 HARD PINNED)
================================================================================
  Hardware Policy & Determinism:
    - Strictly pinned to CPU Core 1 (os.sched_setaffinity(0, {1})).
    - Hard isolation guarantees zero preemption from the Debug Server (Core 2)
      or Linux OS / network stack (Core 0).
    - Asynchronous, non-blocking telemetry broadcast over loopback UDP (Port 9876).
    - If the debug server or SD card experiences latency, packets are dropped
      immediately with zero delay to the planning loop.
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
import socket
import csv
import queue
import threading
import gc
from collections import deque
from typing import Dict, List, Optional, Any, Tuple
import numpy as np

# Small, frequent collections (~1 ms): one rare big one would stall several control frames on Core 1
gc.set_threshold(2000, 50, 50)

# Ensure pi4 folder is in sys.path
CURR_DIR = os.path.dirname(os.path.abspath(__file__))
if CURR_DIR not in sys.path:
    sys.path.insert(0, CURR_DIR)

ROOT_DIR = os.path.dirname(CURR_DIR)
BRAIN_DIR = os.path.join(ROOT_DIR, "brain")
CONTROLLERS_DIR = os.path.join(ROOT_DIR, "5_webots", "simulation", "my_project", "controllers", "tof_path_planner")
for d in (BRAIN_DIR, CONTROLLERS_DIR, os.path.join(CURR_DIR, "brain")):
    if os.path.exists(d) and d not in sys.path:
        sys.path.insert(0, d)

from core_manager import set_core_affinity, set_process_priority, get_core_affinity
from brain import AutonomousBrain, SENSOR_NAMES
from mcu_telemetry_protocol import encode_motion_command
from flog_logger import (
    BinaryFlightLogger,
    FlogFlag,
    FlogStatus,
    pack_flog_event,
    encode_state,
    pack_flog_frame,
    encode_mode_id,
    encode_recovery_state_id,
    encode_slip_state_id,
)
from brain.race_telemetry import empty_race_state, race_drawing, race_state
from brain.planner_config import (
    GRID_X_MIN,
    GRID_X_MAX,
    GRID_Y_MIN,
    GRID_Y_MAX,
    GRID_RES,
    R_INFLATION_M,
    GAP_MAX_LOOKAHEAD_M,
    V_MAX_CRUISE,
    MAX_STEERING_RAD,
)

TRACK_MAP_PATH = os.path.join(CURR_DIR, "track_map.json")  # map and racing line, sent by tools/pi_connect.py --map
STEER_HOLD_MIN_MPS = 0.30     # Below this speed a ToF failsafe brake centers the steering
TARGET_HZ = 60.0
DT_STEP = 1.0 / TARGET_HZ
IDLE_DT_STEP = 0.1             # 10 Hz idle loop when stopped & no browser HUD attached
MCU_REBOOT_SEQ_DROP = 50  # ESP32 Main frame counter falling back this far means it rebooted (not a reordered packet)
LINK_TIMEOUT_S = 0.25  # 250ms link-loss failsafe (matches MCU bridge & ESP32-STM32)
TOF_RESUME_MAX_S = 20.0  # Resume by itself if the ToF hub is back within this time; otherwise disarm
BRAKE_DURATION_S = 2.0  # Active braking hold duration before disabling motor drivers
RACE_DURATION_S = float(os.environ.get("FOLKRACE_RACE_DURATION_S", "180.0"))  # 0 disables timed stop
RACE_FINISH_MAX_OVERTIME_S = 25.0  # Safety cap after RACE_DURATION_S if start line is not crossed
HUD_TELEM_DECIMATION = 4     # 15 Hz live HUD stream only while browser client is attached
HEARTBEAT_DECIMATION = 30    # 2 Hz lean status heartbeat when no live browser client is attached
IDLE_HEARTBEAT_DECIMATION = 5  # 2 Hz heartbeat while running at 10 Hz idle loop
DEBUG_UDP_PORT = int(os.environ.get("DEBUG_UDP_PORT", 9876))
DEBUG_UDP_HOST = os.environ.get("DEBUG_UDP_HOST", "127.0.0.1")
SENSOR_UDP_PORT = int(os.environ.get("SENSOR_UDP_PORT", 9875))
PLANNER_CMD_UDP_PORT = int(os.environ.get("PLANNER_CMD_UDP_PORT", 9878))


def create_nonblocking_udp_socket() -> socket.socket:
    """Creates a UDP socket that will never block under any circumstance."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setblocking(False)
    # 512 KB socket buffer for high-rate full-fidelity telemetry
    try:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 524288)
    except Exception:
        pass
    return sock



def load_track_map(brain: AutonomousBrain, path: str = TRACK_MAP_PATH) -> str:
    """Gives the brain the uploaded map, if there is one. Without it, or with a broken one, it drives as before."""
    if not os.path.exists(path):
        return "No track map, driving by sight only"
    try:
        brain.use_known_track(path)
    except Exception as e:
        brain.use_known_track(None)
        return f"⚠ Track map not usable ({e!r}), driving by sight only"
    track = brain.known_track
    track.search_while_driving = False  # a search takes longer than the ESP32 waits for a command
    return f"Track map loaded: lap {track.n * track.step_m:.1f} m"


class RaceFinishTimer:
    """Runs for `duration_s` (default 180 s), then stops on the first forward start-line crossing."""

    def __init__(self, duration_s: float = RACE_DURATION_S, max_overtime_s: float = RACE_FINISH_MAX_OVERTIME_S):
        self.duration_s = max(0.0, float(duration_s))
        self.max_overtime_s = max(1.0, float(max_overtime_s))
        self.reset()

    def reset(self) -> None:
        self.active = False
        self.start_mono = 0.0
        self.waiting_for_finish = False
        self._announced_overtime = False
        self._start_place: Optional[int] = None
        self._prev_rel: Optional[int] = None
        self._flow_start_s: Optional[float] = None
        self._flow_prev_rel: Optional[float] = None

    def start(self, now_mono: float, known_track: Any = None, flow_query: Any = None) -> None:
        self.reset()
        if self.duration_s <= 0.0:
            return
        self.active = True
        self.start_mono = float(now_mono)
        if known_track is not None:
            n = int(known_track.n)
            self._start_place = int(
                known_track._nearest_place(known_track.start[0], known_track.start[1], 0, n // 2)
            )
            if known_track.good:
                self._prev_rel = (int(known_track.place) - self._start_place) % n
        if flow_query is not None and float(getattr(flow_query, "confidence", 0.0)) > 0.3:
            lap_m = float(getattr(flow_query, "lap_length_m", 0.0) or 0.0)
            if lap_m > 1.0:
                self._flow_start_s = float(getattr(flow_query, "s_m", 0.0)) % lap_m
                self._flow_prev_rel = 0.0

    def update(
        self,
        now_mono: float,
        known_track: Any = None,
        flow_query: Any = None,
    ) -> Tuple[Optional[str], Optional[str]]:
        """Returns (overtime_note, stop_reason). stop_reason is non-None when braking should start now."""
        if not self.active:
            return None, None
        elapsed = max(0.0, float(now_mono) - self.start_mono)
        overtime_note: Optional[str] = None
        crossed = False
        method = ""

        # Primary: known track map start line (forward wrap across start_place)
        if known_track is not None and known_track.good:
            n = int(known_track.n)
            if self._start_place is None:
                self._start_place = int(
                    known_track._nearest_place(known_track.start[0], known_track.start[1], 0, n // 2)
                )
            rel = (int(known_track.place) - self._start_place) % n
            if self._prev_rel is not None and self._prev_rel >= (n // 2) and rel < (n // 2):
                crossed = True
                method = "known map start line"
            self._prev_rel = rel
        else:
            self._prev_rel = None

        # Fallback: learned TrackFlow lap phase when KnownTrack is absent or not localized
        if flow_query is not None and float(getattr(flow_query, "confidence", 0.0)) > 0.3:
            lap_m = float(getattr(flow_query, "lap_length_m", 0.0) or 0.0)
            if lap_m > 1.0:
                s_now = float(getattr(flow_query, "s_m", 0.0))
                if self._flow_start_s is None:
                    self._flow_start_s = s_now % lap_m
                rel_m = (s_now - self._flow_start_s) % lap_m
                if (
                    not crossed
                    and (known_track is None or not known_track.good)
                    and self._flow_prev_rel is not None
                    and self._flow_prev_rel >= 0.5 * lap_m
                    and rel_m < 0.5 * lap_m
                ):
                    crossed = True
                    method = "learned lap start line"
                self._flow_prev_rel = rel_m
        else:
            self._flow_prev_rel = None

        if elapsed < self.duration_s:
            return None, None

        self.waiting_for_finish = True
        if not self._announced_overtime:
            self._announced_overtime = True
            overtime_note = f"🏁 {self.duration_s:.0f}s elapsed — finishing current lap to start line..."

        if crossed:
            self.active = False
            return overtime_note, f"🏁 FINISH ({elapsed:.1f}s, crossed {method}) — braking {BRAKE_DURATION_S:.1f}s to stop"

        if elapsed >= self.duration_s + self.max_overtime_s:
            self.active = False
            return overtime_note, (
                f"🏁 FINISH ({elapsed:.1f}s, {self.max_overtime_s:.0f}s overtime cap) — "
                f"braking {BRAKE_DURATION_S:.1f}s to stop"
            )

        return overtime_note, None


def stopped_telemetry(mode: str, status: str, recovery_state: str, steer_cmd_deg: float = 0.0) -> Dict[str, Any]:
    """Planner telemetry for frames where the brain is not stepped (stopped, braking or sensors offline)."""
    return {
        "mode": mode,
        "status": status,
        "recovery_state": recovery_state,
        "v_cmd": 0.0,
        "v_tgt": 0.0,
        "steer_cmd_deg": steer_cmd_deg,
        "plan_ms": 0.0,
        "map_ms": 0.0,
        "scout_ms": 0.0,
        "osqp_iters": 0,
        "osqp_iters_alt": 0,
        "iters_prim": 0,
        "iters_alt": 0,
        "winner_id": 0,
        "is_wrong_way": False,
        "is_on_ramp": False,
        "step_ms": 0.0,
        "best_line": [],
        "candidate_lines": [],
        "guide_line": [],
        "corridor_left": [],
        "corridor_right": [],
        "targets": [],
        "shield": {},
        "opponents": [],
        "race": empty_race_state(),
        "race_drawing": {},
    }


def run_path_planner():
    def _handle_sigterm(_signum, _frame):
        raise KeyboardInterrupt()

    signal.signal(signal.SIGTERM, _handle_sigterm)

    print("=" * 70)
    print("  FOLKRACE PI 4: REAL-TIME PATH PLANNER (CORE 1 DEDICATED)")
    print("=" * 70)

    # 1. HARD HARDWARE ISOLATION: Pin strictly to CPU Core 1
    pinned = set_core_affinity({1}, "PathPlanner")
    set_process_priority(niceness=-15, realtime_fifo=True, priority=50)

    affinity = get_core_affinity()
    print(f"[Planner Core 1] Verified active CPU affinity: {affinity}")
    if 1 not in affinity:
        print("[Planner Core 1 WARNING] Process is not running on Core 1!")

    # 2. Initialize Shared Autonomous Brain (C++ Costmap, Gap Scout, Curvilinear SL-MPC, Recovery & Watchdog)
    print(f"[Planner Core 1] Initializing Shared Autonomous Brain...")
    brain = AutonomousBrain()
    map_note = load_track_map(brain)

    # 2b. Initialize Power-Kill-Safe Binary Flight Logger (.flog)
    flog_logger = BinaryFlightLogger(target_hz=TARGET_HZ)
    flog_logger.start()

    # Everything loaded so far lives until exit, so no later collection needs to scan it
    gc.collect()
    gc.freeze()

    # 3. Setup Non-Blocking Sockets
    target_addr = (DEBUG_UDP_HOST, DEBUG_UDP_PORT)
    cmd_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    cmd_sock.setblocking(False)
    mcu_cmd_target = ("127.0.0.1", 9877)

    # Lightweight Telemetry Dispatch Worker: offloads JSON dumping and UDP socket I/O to Core 2/3
    telem_queue = queue.Queue(maxsize=90)

    def telemetry_worker():
        try:
            set_core_affinity({2, 3})
        except Exception:
            pass

        # Dedicated background sender socket with 2MB send buffer and safe timeout
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 2097152)
        except Exception:
            pass
        sock.settimeout(0.05)

        while True:
            try:
                telem_dict = telem_queue.get()
                if telem_dict is None:
                    break
                pkt_bytes = json.dumps(telem_dict).encode("utf-8")
                sock.sendto(pkt_bytes, target_addr)
            except Exception:
                pass

    worker_thread = threading.Thread(target=telemetry_worker, daemon=True, name="TelemetryWorker")
    worker_thread.start()

    sensor_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sensor_sock.setblocking(False)
    try:
        sensor_sock.bind(("127.0.0.1", SENSOR_UDP_PORT))
    except Exception as e:
        print(f"[Planner Core 1] Note on sensor socket: {e}")

    planner_cmd_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    planner_cmd_sock.setblocking(False)
    try:
        planner_cmd_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        planner_cmd_sock.bind(("127.0.0.1", PLANNER_CMD_UDP_PORT))
        print(f"[Planner Core 1] Listening for Start/Stop commands on 127.0.0.1:{PLANNER_CMD_UDP_PORT}...")
    except Exception as e:
        print(f"[Planner Core 1] Note on planner command socket: {e}")

    # Text for the flight log. Held here until the next logged frame, so what happened while idle
    # (boot messages, link changes) is written at the start of the next recording.
    pending_events: deque = deque(maxlen=64)
    last_mcu_log_seq = 0

    def note(msg: str):
        print(f"[Planner Core 1] {msg}")
        pending_events.append((time.monotonic(), f"Planner: {msg}"))

    note(map_note)

    def open_new_log():
        """One .flog per Start. Any learned track flow and loaded track map carry over in the header."""
        state: Dict[str, Any] = {}
        brain_state: Dict[str, Any] = {}
        track = getattr(brain, "track_flow", None)
        if track is not None and track.locked:
            try:
                brain_state["track_flow"] = encode_state(track, skip_prefix="_rec_")
            except Exception as e:
                print(f"[Planner Core 1] Track flow state not saved to the log: {e!r}")
        kt = getattr(brain, "known_track", None)
        if kt is not None and isinstance(getattr(kt, "raw_data", None), dict):
            try:
                state["track_map"] = kt.raw_data
                if kt.located:
                    brain_state["known_track"] = {
                        "state": kt.state.tolist(),
                        "cov": kt.cov.tolist(),
                        "place": int(kt.place),
                        "i_line": int(kt.i_line),
                        "fit": float(kt.fit),
                        "located": bool(kt.located),
                        "good": bool(kt.good),
                        "searches": int(kt.searches),
                        "strikes": int(kt.strikes),
                        "turned": float(kt.turned),
                        "at_limit": int(kt.at_limit),
                    }
            except Exception as e:
                print(f"[Planner Core 1] Track map not saved to the log: {e!r}")
        if brain_state:
            state["brain_state"] = brain_state
        flog_logger.rotate_session(state)

    def collect_mcu_log(pkt: Dict[str, Any]):
        nonlocal last_mcu_log_seq
        seq = int(pkt.get("mcu_log_seq") or 0)
        if seq < last_mcu_log_seq:
            last_mcu_log_seq = 0  # the MCU bridge restarted
        if seq > last_mcu_log_seq:
            entries = pkt.get("mcu_log") or []
            now_t = time.monotonic()
            pending_events.extend(
                (now_t, str(t)) for t in entries[-(seq - last_mcu_log_seq):]
                if "Road Mu Updated" not in str(t)  # reply to our own MU sync, up to 2 Hz
            )
            last_mcu_log_seq = seq

    def dispatch_stop_hw():
        try:
            cmd_sock.sendto(b"ESTOP\n", mcu_cmd_target)
            cmd_sock.sendto(b"RESET\n", mcu_cmd_target)
            cmd_sock.sendto(encode_motion_command(0.0, 0.0, 0, step_counter), mcu_cmd_target)
        except Exception:
            pass

    def dispatch_start_hw():
        try:
            cmd_sock.sendto(b"E\n", mcu_cmd_target)
            cmd_sock.sendto(b"MOTORS\n", mcu_cmd_target)
        except Exception:
            pass

    last_sent_esp_mu: Optional[float] = None
    last_sent_esp_mu_t: float = 0.0

    def maybe_sync_esp_mu(force: bool = False):
        nonlocal last_sent_esp_mu, last_sent_esp_mu_t
        te = getattr(brain, "traction_estimator", None)
        if te is None or (not te.enabled) or te.shadow_mode:
            return
        mu_cur = float(brain.mu_val)
        now_t = time.monotonic()
        if (
            force
            or last_sent_esp_mu is None
            or (abs(mu_cur - last_sent_esp_mu) >= 0.02 and (now_t - last_sent_esp_mu_t) >= 0.50)
        ):
            try:
                cmd_sock.sendto(f"MU {mu_cur:.3f}\n".encode("ascii"), mcu_cmd_target)
                last_sent_esp_mu = mu_cur
                last_sent_esp_mu_t = now_t
            except Exception:
                pass

    planner_running = False
    was_mcu_main_connected = False
    was_driving_links_ok = False
    was_logging_active = False
    was_idle_loop = False
    was_tof_stale_braking = False
    flog_error_reported = False
    prev_drive_mode_tag = "NONE"
    brake_until = 0.0
    hud_active_until = 0.0

    live_tof_list: List[float] = [0.0] * 16
    has_live_sensor_feed = False
    front_tof_stale = False
    last_tof_health_reason = "OK"
    tof_lost_at: Optional[float] = None  # monotonic time of a ToF-only outage while driving
    motors_disabled = False              # drivers were switched off during that outage
    last_sensor_time = 0.0
    last_mcu_time = 0.0
    last_mcu_pkt: Optional[Dict[str, Any]] = None
    last_tof_pkt: Optional[Dict[str, Any]] = None

    print(f"[Planner Core 1] Starting Deterministic {TARGET_HZ:.0f} Hz Loop (Period: {DT_STEP*1000:.2f} ms)...")
    print(f"[Planner Core 1] Listening for live ToF stream on 127.0.0.1:{SENSOR_UDP_PORT}...")
    print("=" * 70)

    step_counter = 0
    sim_time = 0.0
    race_timer = RaceFinishTimer()

    # Kinematic tracking states
    v_actual = 0.0
    steer_actual_deg = 0.0
    gyro_z = 0.0
    last_mcu_seq: Optional[int] = None

    t_loop_next = time.perf_counter()

    try:
        while True:
            t_step_start = time.perf_counter()
            sim_time += DT_STEP
            step_counter += 1

            # 0. Drain Start/Stop Planner Commands
            while True:
                try:
                    p_cmd_bytes, _ = planner_cmd_sock.recvfrom(512)
                    p_cmd = p_cmd_bytes.decode("utf-8", errors="ignore").strip().upper()
                    if p_cmd == "START":
                        brake_until = 0.0
                        if not planner_running:
                            planner_running = True
                            if hasattr(brain, "reset_traction_estimator"):
                                brain.reset_traction_estimator()
                            if getattr(brain, "ramp_detector", None) is not None:
                                brain.ramp_detector.reset()
                            race_timer.start(time.monotonic(), brain.known_track, getattr(brain, "last_flow_query", None))
                            open_new_log()
                            dispatch_start_hw()
                            maybe_sync_esp_mu(force=True)
                            note(
                                f"▶ STARTED (Line calc active, motor drivers enabled, "
                                f"mu={brain.mu_val:.2f}, shadow={brain.traction_estimator.shadow_mode}"
                                + (f", race={race_timer.duration_s:.0f}s+start line" if race_timer.active else "")
                                + ")"
                            )
                    elif p_cmd == "STOP":
                        race_timer.reset()
                        if getattr(brain, "ramp_detector", None) is not None:
                            brain.ramp_detector.reset()
                        if planner_running:
                            planner_running = False
                            if was_driving_links_ok or was_mcu_main_connected:
                                brake_until = time.perf_counter() + BRAKE_DURATION_S
                                note(f"🛑 STOPPING — Braking for {BRAKE_DURATION_S:.1f}s before disabling motor drivers...")
                            else:
                                brake_until = 0.0
                                dispatch_stop_hw()
                                note("⏹ STOPPED (Line calc stopped, motors disabled, servo centered)")
                        elif brake_until == 0.0:
                            dispatch_stop_hw()
                            note("⏹ STOPPED (Line calc stopped, motors disabled, servo centered)")
                    elif p_cmd == "TOGGLE":
                        if not planner_running:
                            brake_until = 0.0
                            planner_running = True
                            if hasattr(brain, "reset_traction_estimator"):
                                brain.reset_traction_estimator()
                            if getattr(brain, "ramp_detector", None) is not None:
                                brain.ramp_detector.reset()
                            race_timer.start(time.monotonic(), brain.known_track, getattr(brain, "last_flow_query", None))
                            open_new_log()
                            dispatch_start_hw()
                            maybe_sync_esp_mu(force=True)
                            note(
                                f"▶ STARTED (Line calc active, motor drivers enabled, "
                                f"mu={brain.mu_val:.2f}, shadow={brain.traction_estimator.shadow_mode}"
                                + (f", race={race_timer.duration_s:.0f}s+start line" if race_timer.active else "")
                                + ")"
                            )
                        else:
                            race_timer.reset()
                            if getattr(brain, "ramp_detector", None) is not None:
                                brain.ramp_detector.reset()
                            planner_running = False
                            if was_driving_links_ok or was_mcu_main_connected:
                                brake_until = time.perf_counter() + BRAKE_DURATION_S
                                note(f"🛑 STOPPING — Braking for {BRAKE_DURATION_S:.1f}s before disabling motor drivers...")
                            else:
                                brake_until = 0.0
                                dispatch_stop_hw()
                                note("⏹ STOPPED (Line calc stopped, motors disabled, servo centered)")
                    elif p_cmd == "HUD_ON":
                        hud_active_until = time.monotonic() + 3.0
                    elif p_cmd == "HUD_OFF":
                        hud_active_until = 0.0
                    elif p_cmd == "NEW_SESSION_RESET_FLOW":
                        if getattr(brain, "track_flow", None) is not None:
                            brain.track_flow.reset()
                        if hasattr(brain, "reset_traction_estimator"):
                            brain.reset_traction_estimator()
                            maybe_sync_esp_mu(force=True)
                        if hasattr(brain.costmap, "set_track_flow"):
                            brain.costmap.set_track_flow(0.0, 0.0)
                        if hasattr(brain.planner, "set_track_flow_state"):
                            brain.planner.set_track_flow_state(0.0, 0.0, 0.0, 0.0, 0.0, 10.0, 0.0)
                        new_sid = flog_logger.rotate_session()
                        print(f"[Planner Core 1] 🆕 NEW SESSION ({new_sid}) & IMU Track Flow reset to 0")
                except (BlockingIOError, socket.error):
                    break
                except Exception:
                    break

            # 1. Perception Ingestion: Drain sensor UDP socket to receive latest real-time frame.
            # Coalesce raw datagrams before JSON decoding so bursty packets never waste Core 1 CPU,
            # while preserving every batched 400 Hz MCU sample across all drained datagrams.
            latest_mcu_pkt = None
            raw_mcu_bytes = None
            raw_tof_bytes = None
            raw_mcu400_packets = []
            pending_mcu_400hz = []
            now_mono = time.monotonic()
            while True:
                try:
                    # Full datagram: a smaller buffer silently truncates the JSON and drops all MCU/ToF data
                    raw_bytes, _ = sensor_sock.recvfrom(65535)
                    if b'"mcu_400hz"' in raw_bytes:
                        raw_mcu400_packets.append(raw_bytes)
                    if b'"rpms_act"' in raw_bytes:
                        raw_mcu_bytes = raw_bytes
                    if b'"tof_ranges_raw"' in raw_bytes or b'"tof"' in raw_bytes:
                        raw_tof_bytes = raw_bytes
                except (BlockingIOError, socket.error):
                    break
                except Exception:
                    break

            if raw_mcu_bytes is not None:
                try:
                    pkt = json.loads(raw_mcu_bytes.decode("utf-8"))
                    latest_mcu_pkt = pkt
                    last_mcu_pkt = pkt
                    last_mcu_time = now_mono
                    collect_mcu_log(pkt)
                    if raw_tof_bytes is raw_mcu_bytes:
                        raw_tof_bytes = None
                        last_tof_pkt = pkt
                        if not pkt.get("mcu_tof_connected", False) or not pkt.get("tof_front_ok", True):
                            has_live_sensor_feed = False
                            live_tof_list = [0.0] * 16
                        elif "tof_ranges_raw" in pkt:
                            r_in = pkt["tof_ranges_raw"]
                            live_tof_list = [float(r_in[i]) if i < len(r_in) else 0.0 for i in range(16)]
                            has_live_sensor_feed = True
                            last_sensor_time = now_mono
                except Exception:
                    pass

            if raw_tof_bytes is not None:
                try:
                    pkt = json.loads(raw_tof_bytes.decode("utf-8"))
                    last_tof_pkt = pkt
                    collect_mcu_log(pkt)
                    if not pkt.get("mcu_tof_connected", False) or not pkt.get("tof_front_ok", True):
                        has_live_sensor_feed = False
                        live_tof_list = [0.0] * 16
                    elif "tof_ranges_raw" in pkt:
                        r_in = pkt["tof_ranges_raw"]
                        live_tof_list = [float(r_in[i]) if i < len(r_in) else 0.0 for i in range(16)]
                        has_live_sensor_feed = True
                        last_sensor_time = now_mono
                    elif "tof" in pkt and isinstance(pkt["tof"], dict):
                        t_dict = pkt["tof"]
                        live_tof_list = [float(t_dict.get(k, 0.0)) for k in SENSOR_NAMES]
                        has_live_sensor_feed = True
                        last_sensor_time = now_mono
                except Exception:
                    pass

            if has_live_sensor_feed and (now_mono - last_sensor_time > LINK_TIMEOUT_S):
                has_live_sensor_feed = False
                live_tof_list = [0.0] * 16

            front_tof_stale = bool(last_tof_pkt and last_tof_pkt.get("tof_front_stale", False))

            # Ingest MCU feedback (prefer latest frame, fallback to last valid hardware frame within LINK_TIMEOUT_S)
            active_mcu = latest_mcu_pkt or (last_mcu_pkt if (now_mono - last_mcu_time <= LINK_TIMEOUT_S) else None)
            has_imu_yaw = False
            yaw_deg = 0.0
            accel_fwd_mcu: Optional[float] = None
            accel_lat_mcu: Optional[float] = None
            slip_state_mcu: Optional[str] = None
            if active_mcu and "rpms_act" in active_mcu:
                v_actual = float(active_mcu.get("v_est", active_mcu.get("v_real", v_actual)))
                steer_actual_deg = float(active_mcu.get("steer_actual_deg", steer_actual_deg))
                gyro_z = float(active_mcu.get("gyro_z", 0.0))
                pitch_deg = float(active_mcu.get("pitch_deg", 0.0))
                roll_deg = float(active_mcu.get("roll_deg", 0.0))
                mcu_seq = active_mcu.get("seq")
                if mcu_seq is not None:
                    if last_mcu_seq is not None and int(mcu_seq) < last_mcu_seq - MCU_REBOOT_SEQ_DROP:
                        # ESP32 Main rebooted: the IMU heading restarted, so the learned map no longer lines up
                        brain.track_flow.reset()
                        if brain.known_track is not None:
                            brain.known_track.reset()
                        note("⚠ ESP32 Main rebooted — IMU heading restarted, track flow will relearn.")
                    last_mcu_seq = int(mcu_seq)
                has_imu_yaw = ("yaw_deg" in active_mcu)
                yaw_deg = float(active_mcu.get("yaw_deg", 0.0))
                if "accel_fwd" in active_mcu and "accel_lat" in active_mcu:
                    accel_fwd_mcu = float(active_mcu["accel_fwd"])
                    accel_lat_mcu = float(active_mcu["accel_lat"])
                slip_state_mcu = str(active_mcu.get("slip_state", "NORMAL"))
            else:
                v_actual = 0.0
                steer_actual_deg = 0.0
                gyro_z = 0.0
                pitch_deg = 0.0
                roll_deg = 0.0

            # Ensure hardware starts in safe stopped state when ESP32 Main first connects
            mcu_main_now = bool(active_mcu and active_mcu.get("mcu_main_connected", False))
            flags_dict = (active_mcu.get("flags") or {}) if isinstance(active_mcu, dict) else {}
            if not isinstance(flags_dict, dict):
                flags_dict = {}
            stm32_front_now = bool(flags_dict.get("stm32_front", False))
            stm32_rear_now = bool(flags_dict.get("stm32_rear", False))
            if mcu_main_now and not was_mcu_main_connected and not planner_running:
                dispatch_stop_hw()
            was_mcu_main_connected = mcu_main_now

            if not planner_running:
                prev_drive_mode_tag = "NONE"
            elif mcu_main_now:
                if stm32_front_now and stm32_rear_now:
                    drive_mode_tag = "4WD"
                elif stm32_front_now:
                    drive_mode_tag = "2WD_FWD"
                elif stm32_rear_now:
                    drive_mode_tag = "2WD_RWD"
                else:
                    drive_mode_tag = "OFFLINE"

                if drive_mode_tag != prev_drive_mode_tag:
                    if prev_drive_mode_tag == "4WD" and drive_mode_tag in ("2WD_FWD", "2WD_RWD"):
                        note(f"⚠ Axle degraded: 4WD -> {drive_mode_tag} (continuing)")
                    elif prev_drive_mode_tag in ("2WD_FWD", "2WD_RWD") and drive_mode_tag == "4WD":
                        note("✅ Both STM32 axles online: 4WD restored")
                    prev_drive_mode_tag = drive_mode_tag

            # Permit single-axle 2WD (FWD or RWD) if one STM32 disconnects; stop only if both are offline
            axles_ok = stm32_front_now or stm32_rear_now

            # 2. Execute Shared Autonomous Brain Step (only when started AND Main, ToF & STM32 links are live)
            driving_links_ok = has_live_sensor_feed and mcu_main_now and axles_ok
            hud_attached = (now_mono < hud_active_until)
            need_full_telem = hud_attached and (step_counter % HUD_TELEM_DECIMATION == 0)
            brain_stepped = False
            if planner_running and driving_links_ok and tof_lost_at is not None:
                # ToF hub finished restarting: pick the run back up
                note(f"✅ ToF hub back after {now_mono - tof_lost_at:.1f}s — resuming.")
                tof_lost_at = None
                brake_until = 0.0
                if motors_disabled:
                    motors_disabled = False
                    dispatch_start_hw()
                    maybe_sync_esp_mu(force=True)
            # Age of the data this step runs on (logged: tells late sensors from a slow planner)
            data_t = time.monotonic()
            chassis_rx = (active_mcu or {}).get("chassis_rx_mono")
            chassis_age_s = max(0.0, data_t - chassis_rx) if chassis_rx else None
            tof_rx = (last_tof_pkt or {}).get("tof_sensor_rx_mono") or {}
            tof_age_s = [max(0.0, data_t - tof_rx[k]) if tof_rx.get(k) else None for k in ("1", "2", "3", "4")]
            tof_stale_braking = planner_running and driving_links_ok and front_tof_stale
            if tof_stale_braking and not was_tof_stale_braking:
                note("Front ToF frames late — braking")
            was_tof_stale_braking = tof_stale_braking
            if tof_stale_braking:
                # Front ToF frames late (80-250 ms): never drive on old distances. Brake with the
                # current steering; resumes on the next fresh frame, or escalates to the failsafe below.
                was_driving_links_ok = True
                v_cmd = 0.0
                steer_cmd_deg = math.degrees(steer_cmd_rad)
                run_mode_val = 1
                brain.rate_limited_speed = min(brain.rate_limited_speed, max(0.0, v_actual))
                brain_telem = stopped_telemetry("BRAKING", "TOF_STALE", "DRIVE", steer_cmd_deg)
            elif planner_running and driving_links_ok:
                was_driving_links_ok = True
                brain_stepped = True
                steer_rad = math.radians(steer_actual_deg)
                v_cmd, steer_cmd_rad, brain_telem = brain.step(
                    tof_readings=live_tof_list,
                    v_est=v_actual,
                    steer_actual_rad=steer_rad,
                    gyro_z_rad_s=gyro_z,
                    dt=DT_STEP,
                    sim_time_s=sim_time,
                    full_telemetry=need_full_telem,
                    pitch_rad=math.radians(pitch_deg),
                    roll_rad=math.radians(roll_deg),
                    imu_yaw_rad=(math.radians(yaw_deg) if has_imu_yaw else None),
                    accel_fwd=accel_fwd_mcu,
                    accel_lat=accel_lat_mcu,
                    slip_state=slip_state_mcu,
                )
                maybe_sync_esp_mu(force=False)
                steer_cmd_deg = math.degrees(steer_cmd_rad)
                run_mode_val = 1
                th = brain_telem.get("tof_health") or {}
                th_reason = str(th.get("reason", "OK"))
                if th_reason != last_tof_health_reason:
                    cap = th.get("speed_cap_mps")
                    note(f"ToF sensors: {th_reason}"
                          + (f" — speed limited to {cap:.2f} m/s" if cap is not None else " — back to normal"))
                    last_tof_health_reason = th_reason
                overtime_note, finish_reason = race_timer.update(
                    now_mono, brain.known_track, getattr(brain, "last_flow_query", None)
                )
                if overtime_note:
                    note(overtime_note)
                if finish_reason:
                    planner_running = False
                    v_cmd = 0.0
                    brake_until = time.perf_counter() + BRAKE_DURATION_S
                    if getattr(brain, "ramp_detector", None) is not None:
                        brain.ramp_detector.reset()
                    note(finish_reason)
            else:
                tof_only_loss = mcu_main_now and axles_ok and not has_live_sensor_feed
                if planner_running and was_driving_links_ok:
                    tof_lost_at = now_mono if tof_only_loss else None
                    motors_disabled = False
                    note(f"⚠ FAILSAFE: MCU/ToF link lost — braking {BRAKE_DURATION_S:.1f}s before disabling drivers.")
                    if mcu_main_now:
                        brake_until = time.perf_counter() + BRAKE_DURATION_S
                    else:
                        brake_until = 0.0
                        dispatch_stop_hw()
                elif tof_lost_at is not None and (not planner_running or not (mcu_main_now and axles_ok)):
                    tof_lost_at = None  # Stopped by the user, or no longer a ToF-only outage
                elif tof_lost_at is not None and (now_mono - tof_lost_at) > TOF_RESUME_MAX_S:
                    note(f"⏹ ToF hub not back after {TOF_RESUME_MAX_S:.0f}s — disarmed. Press Start to drive again.")
                    tof_lost_at = None
                    planner_running = False
                    race_timer.reset()
                was_driving_links_ok = False
                v_cmd = 0.0
                # ToF lost mid-corner: keep the last steering while braking instead of
                # straightening into the wall.
                if not (tof_lost_at is not None and abs(v_actual) > STEER_HOLD_MIN_MPS):
                    steer_cmd_rad = 0.0
                steer_cmd_deg = math.degrees(steer_cmd_rad)
                if brake_until > 0.0:
                    if time.perf_counter() < brake_until:
                        run_mode_val = 1
                    else:
                        brake_until = 0.0
                        dispatch_stop_hw()
                        motors_disabled = True
                        run_mode_val = 0
                        note("⏹ STOPPED (Brake complete, motor drivers disabled, servo centered)")
                else:
                    run_mode_val = 0
                # Clear transient run state (costmap, MPC warm-start, pose, recovery, rival trackers) while
                # keeping learned track_flow and known_track across runs. Use NEW_SESSION_RESET_FLOW to clear track_flow.
                if hasattr(brain, "reset_idle"):
                    brain.reset_idle()
                else:
                    brain.rate_limited_speed = 0.0
                    brain.cached_target_speed = 0.0
                    brain.cached_target_steer = 0.0
                    brain._vel_stall_timer = 0.0
                    brain.recovery_manager.reset()
                    brain.watchdog.reset(seed_pose=(0.0, 0.0, 0.0))
                    brain.pose_tracker.reset()
                    if getattr(brain, "moving_test", None) is not None:
                        brain.moving_test.reset()
                    if getattr(brain, "lap_robot", None) is not None:
                        brain.lap_robot.reset()
                    if getattr(brain, "ramp_detector", None) is not None:
                        brain.ramp_detector.reset()
                    if getattr(brain, "track_flow", None) is not None:
                        brain.track_flow.mark_manual_pause()
                mode_str = "BRAKING" if run_mode_val == 1 else ("STOPPED" if not planner_running else "STANDBY")
                status_str = "BRAKING" if run_mode_val == 1 else ("STOPPED" if not planner_running else "OFFLINE")
                brain_telem = stopped_telemetry(
                    mode_str, status_str, "STANDBY" if not planner_running else "OFFLINE", steer_cmd_deg
                )

                # Parked: find the place on the map now, there is no time for it once the robot drives
                track = brain.known_track
                if track is not None and not planner_running and run_mode_val == 0 and abs(v_actual) < 0.05:
                    if last_sensor_time == now_mono and track.wait_at_start(live_tof_list):
                        note(f"Map: start place found, {track.fit * 100:.0f}% of the view fits" if track.good
                             else "Map: the robot does not stand at the start of the map, it would drive by sight only")
                    if need_full_telem:
                        brain_telem["race"]["map"] = race_state(brain)["map"]
                        brain_telem["race_drawing"] = race_drawing(brain)

            # 3. Motion Command Uplink: Dispatch binary packet to ESP32 Main via MCU UART Bridge
            cmd_bytes = encode_motion_command(
                target_v_mps=v_cmd,
                target_steer_rad=steer_cmd_rad,
                run_mode=run_mode_val,
                seq=step_counter,
            )
            try:
                cmd_sock.sendto(cmd_bytes, mcu_cmd_target)
            except Exception:
                pass

            # True closed-loop control actuation latency (from ToF receipt to command dispatch)
            t_ctrl_ms = (time.perf_counter() - t_step_start) * 1000.0

            # 3b. Ultra-Lightweight 60 Hz Binary Flight Logging (.flog)
            # Never record ESP32 bench/fake-data (synthetic) telemetry: it would pollute real flight logs.
            is_fake_data = bool(flags_dict.get("fake_data"))
            # Recording only runs between "Start autonomous drive" and the end of the stop-braking tail;
            # wheel motion, manual override or idle links never start it (FLOG_RECORD_IDLE=1 forces it for debugging).
            active_log = (not is_fake_data) and (
                planner_running
                or (brake_until > 0.0)
                or (os.environ.get("FLOG_RECORD_IDLE") == "1")
            )
            if (active_log or was_logging_active) and not is_fake_data:
                try:
                    shield_dict = brain_telem.get("shield") if isinstance(brain_telem.get("shield"), dict) else {}
                    flog_flags = 0
                    if flags_dict.get("override_active"):
                        flog_flags |= FlogFlag.OVERRIDE_ACTIVE
                    if flags_dict.get("fake_data"):
                        flog_flags |= FlogFlag.FAKE_DATA
                    if flags_dict.get("imu_online"):
                        flog_flags |= FlogFlag.IMU_ONLINE
                    if stm32_front_now:
                        flog_flags |= FlogFlag.STM32_FRONT
                    if stm32_rear_now:
                        flog_flags |= FlogFlag.STM32_REAR
                    if mcu_main_now:
                        flog_flags |= FlogFlag.MCU_MAIN_CONNECTED
                    if has_live_sensor_feed:
                        flog_flags |= FlogFlag.MCU_TOF_CONNECTED
                    if last_tof_pkt and last_tof_pkt.get("tof_front_ok", True):
                        flog_flags |= FlogFlag.TOF_FRONT_OK
                    if has_imu_yaw:
                        flog_flags |= FlogFlag.HAS_IMU_YAW
                    if planner_running:
                        flog_flags |= FlogFlag.PLANNER_RUNNING
                    if brain_stepped:
                        flog_flags |= FlogFlag.BRAIN_STEPPED
                    if brain_telem.get("is_wrong_way"):
                        flog_flags |= FlogFlag.IS_WRONG_WAY
                    if brain_telem.get("is_on_ramp"):
                        flog_flags |= FlogFlag.IS_ON_RAMP
                    if shield_dict.get("active"):
                        flog_flags |= FlogFlag.SHIELD_ACTIVE
                    if shield_dict.get("reverse_suggested"):
                        flog_flags |= FlogFlag.SHIELD_REVERSE
                    if run_mode_val == 1:
                        flog_flags |= FlogFlag.RUN_MODE_ENABLED

                    has_chassis = bool(active_mcu and "rpms_act" in active_mcu)
                    tof_pkt = last_tof_pkt if (has_live_sensor_feed and last_tof_pkt) else {}
                    raw_sc = shield_dict.get("chosen_id")
                    shield_chosen_id = int(raw_sc) if raw_sc is not None else -1

                    # STM32 status bytes, ToF sensor state and ESP32 Main stop state
                    stm32 = (active_mcu.get("stm32_telem") if active_mcu else None) or {}
                    stm32_status = [
                        axle.get("status_raw") if axle.get("online") else None
                        for axle in (stm32.get("front") or {}, stm32.get("rear") or {})
                    ]
                    status_bits = 0
                    sensors_online = (last_tof_pkt or {}).get("tof_sensor_online") or {}
                    for sid in range(1, 5):
                        if sensors_online.get(str(sid)):
                            status_bits |= FlogStatus.TOF_SENSOR_1 << (sid - 1)
                    if front_tof_stale:
                        status_bits |= FlogStatus.TOF_FRONT_STALE
                    if flags_dict.get("estop_latched"):
                        status_bits |= FlogStatus.ESTOP_LATCHED
                    if flags_dict.get("drive_stopped"):
                        status_bits |= FlogStatus.DRIVE_STOPPED

                    while pending_events:
                        event_t, event_text = pending_events.popleft()
                        flog_logger.record_frame_bytes(pack_flog_event(
                            step_counter=step_counter,
                            ts_offset_s=event_t - flog_logger.session_start_monotonic,
                            text=event_text,
                        ))
                    if raw_mcu400_packets:
                        for raw_b in raw_mcu400_packets:
                            try:
                                if raw_b is raw_mcu_bytes and latest_mcu_pkt is not None:
                                    s_list = latest_mcu_pkt.get("mcu_400hz")
                                else:
                                    s_list = json.loads(raw_b.decode("utf-8")).get("mcu_400hz")
                                if s_list:
                                    pending_mcu_400hz.extend(s_list)
                            except Exception:
                                pass
                    if pending_mcu_400hz:
                        flog_logger.record_mcu_400hz(
                            step_counter=step_counter,
                            samples=pending_mcu_400hz,
                            ts_offset_s=time.monotonic() - flog_logger.session_start_monotonic,
                        )

                    flog_bytes = pack_flog_frame(
                        step_counter=step_counter,
                        ts_offset_s=time.monotonic() - flog_logger.session_start_monotonic,
                        sim_time=sim_time,
                        dt=DT_STEP,
                        tof_ranges_m=live_tof_list if has_live_sensor_feed else (0.0,) * 16,
                        tof_target0_status=tof_pkt.get("tof_target0_status"),
                        tof_target0_mm=tof_pkt.get("tof_target0_mm"),
                        tof_target1_mm=tof_pkt.get("tof_target1_mm"),
                        tof_target1_status=tof_pkt.get("tof_target1_status"),
                        stm32_front_status=stm32_status[0],
                        stm32_rear_status=stm32_status[1],
                        status_bits=status_bits,
                        chassis_age_s=chassis_age_s,
                        tof_age_s=tof_age_s,
                        pi_temp_c=flog_logger.pi_temp_c,
                        pi_throttled=flog_logger.pi_throttled,
                        v_est=v_actual,
                        steer_actual_deg=steer_actual_deg,
                        yaw_deg=yaw_deg,
                        pitch_deg=pitch_deg,
                        roll_deg=roll_deg,
                        gyro_z=gyro_z,
                        accel_fwd=float(active_mcu.get("accel_fwd", 0.0)) if has_chassis else 0.0,
                        accel_lat=float(active_mcu.get("accel_lat", 0.0)) if has_chassis else 0.0,
                        rpms_cmd=active_mcu.get("rpms_cmd") if has_chassis else None,
                        rpms_act=active_mcu.get("rpms_act") if has_chassis else None,
                        servo_pulse_us=int(active_mcu.get("servo_pulse_us", 1510)) if has_chassis else 1510,
                        slip_state_id=encode_slip_state_id(active_mcu.get("slip_state", "NORMAL") if has_chassis else "OFFLINE"),
                        slip_ratio=float(active_mcu.get("slip_ratio", 0.0)) if has_chassis else 0.0,
                        flags=flog_flags,
                        v_cmd=v_cmd,
                        v_tgt=float(brain_telem.get("v_tgt", v_cmd)),
                        steer_cmd_deg=steer_cmd_deg,
                        mode_id=encode_mode_id(brain_telem.get("mode")),
                        recovery_state_id=encode_recovery_state_id(brain_telem.get("recovery_state")),
                        winner_id=int(brain_telem.get("winner_id", 0)),
                        shield_chosen_id=shield_chosen_id,
                        osqp_iters=int(brain_telem.get("osqp_iters", 0)),
                        osqp_iters_alt=int(brain_telem.get("osqp_iters_alt", 0)),
                        step_ms=t_ctrl_ms,
                        plan_ms=float(brain_telem.get("plan_ms", 0.0)),
                        map_ms=float(brain_telem.get("map_ms", 0.0)),
                        scout_ms=float(brain_telem.get("scout_ms", 0.0)),
                        pose_x=brain.pose_tracker.x,
                        pose_y=brain.pose_tracker.y,
                        pose_yaw=brain.pose_tracker.yaw,
                        # Raw slip_ratio inputs; None (-> n/a sentinel) when the ESP32 firmware predates them
                        slip_diff_err=active_mcu.get("slip_diff_err") if has_chassis else None,
                        slip_axle_disc=active_mcu.get("slip_axle_disc") if has_chassis else None,
                        slip_accel_mismatch=active_mcu.get("slip_accel_mismatch") if has_chassis else None,
                        race=brain_telem.get("race"),
                        opponents=brain_telem.get("opponents"),
                        gap=brain_telem.get("gap"),
                        # the full telemetry has the whole track flow, the lean one only these two
                        track_flow_locked=bool(brain_telem.get("track_flow_locked", (brain_telem.get("track_flow") or {}).get("locked", False))),
                        track_flow_conf=float(brain_telem.get("track_flow_conf", (brain_telem.get("track_flow") or {}).get("conf", 0.0))),
                    )
                    flog_logger.record_frame_bytes(flog_bytes)
                except Exception as e:
                    if not flog_error_reported:
                        flog_error_reported = True
                        print(f"[Planner Core 1] Flight logging failed, driving on: {e!r}")
            was_logging_active = active_log

            # 4. Compose & Dispatch HUD Telemetry (15 Hz when browser attached, else 2 Hz lean status heartbeat)
            is_idle_loop = (not planner_running) and (brake_until <= 0.0) and (not hud_attached) and (not active_log)
            hb_decim = IDLE_HEARTBEAT_DECIMATION if is_idle_loop else HEARTBEAT_DECIMATION
            if need_full_telem or (not hud_attached and step_counter % hb_decim == 0):
                if need_full_telem:
                    telemetry = dict(brain_telem)
                else:
                    telemetry = {
                        "mode": brain_telem.get("mode", "STOPPED"),
                        "status": brain_telem.get("status", "OFFLINE"),
                        "v_cmd": round(float(v_cmd), 2),
                        "steer_cmd_deg": round(float(steer_cmd_deg), 1),
                    }
                telemetry["time_step"] = step_counter
                telemetry["timestamp"] = time.time()
                telemetry["sim_time"] = round(sim_time, 3)
                telemetry["v_real"] = round(v_actual, 2)
                telemetry["v_est"] = round(v_actual, 3)
                telemetry["steer_actual_deg"] = round(steer_actual_deg, 1)
                telemetry["flog_session_id"] = flog_logger.session_id
                telemetry["flog_path"] = flog_logger.flog_path
                telemetry["flog_frames"] = flog_logger.total_frames_recorded
                telemetry["flog_dropped"] = flog_logger.dropped_frames
                telemetry["flog_bytes"] = flog_logger.total_bytes_written
                if getattr(brain, "track_flow", None) is not None and "track_flow" not in telemetry:
                    telemetry["track_flow"] = brain.track_flow.get_telemetry_dict()
                if getattr(brain, "traction_estimator", None) is not None:
                    trac_dict = brain_telem.get("traction") or brain.traction_estimator.get_telemetry_dict()
                    telemetry["traction"] = trac_dict
                    telemetry["mu_est"] = float(trac_dict.get("mu_est", brain.mu_val))
                    telemetry["mu_obs"] = float(trac_dict.get("mu_obs", brain.mu_val))
                    telemetry["effective_mu"] = round(float(brain.mu_val), 4)

                if need_full_telem:
                    if active_mcu and "rpms_act" in active_mcu:
                        telemetry["rpms_cmd"] = active_mcu.get("rpms_cmd", [0, 0, 0, 0])
                        telemetry["rpms_act"] = active_mcu.get("rpms_act", [0, 0, 0, 0])
                        telemetry["yaw_deg"] = float(active_mcu.get("yaw_deg", 0.0))
                        telemetry["pitch_deg"] = float(active_mcu.get("pitch_deg", 0.0))
                        telemetry["roll_deg"] = float(active_mcu.get("roll_deg", 0.0))
                        telemetry["gyro_z"] = round(gyro_z, 3)
                        telemetry["accel_fwd"] = float(active_mcu.get("accel_fwd", 0.0))
                        telemetry["accel_lat"] = float(active_mcu.get("accel_lat", 0.0))
                        telemetry["slip_state"] = str(active_mcu.get("slip_state", "NORMAL"))
                        telemetry["slip_ratio"] = float(active_mcu.get("slip_ratio", 0.0))
                        for _k in ("slip_diff_err", "slip_axle_disc", "slip_accel_mismatch"):
                            if active_mcu.get(_k) is not None:
                                telemetry[_k] = float(active_mcu[_k])
                        telemetry["servo_pulse_us"] = int(active_mcu.get("servo_pulse_us", 1565))
                        telemetry["flags"] = dict(active_mcu.get("flags", {}))
                        telemetry["mcu_msg"] = active_mcu.get("mcu_msg", "")
                        telemetry["mcu_log"] = active_mcu.get("mcu_log", [])
                        telemetry["mcu_main_connected"] = bool(active_mcu.get("mcu_main_connected", False))
                        telemetry["mcu_tof_connected"] = bool(active_mcu.get("mcu_tof_connected", has_live_sensor_feed))
                        telemetry["mcu_main_port"] = str(active_mcu.get("mcu_main_port", ""))
                        telemetry["mcu_tof_port"] = str(active_mcu.get("mcu_tof_port", ""))
                    else:
                        telemetry["rpms_cmd"] = [0, 0, 0, 0]
                        telemetry["rpms_act"] = [0, 0, 0, 0]
                        telemetry["yaw_deg"] = 0.0
                        telemetry["pitch_deg"] = 0.0
                        telemetry["roll_deg"] = 0.0
                        telemetry["gyro_z"] = 0.0
                        telemetry["accel_fwd"] = 0.0
                        telemetry["accel_lat"] = 0.0
                        telemetry["slip_state"] = "OFFLINE"
                        telemetry["slip_ratio"] = 0.0
                        telemetry["servo_pulse_us"] = 1565
                        telemetry["flags"] = {"fake_data": False, "standalone_sim": False}
                        telemetry["mcu_msg"] = ""
                        telemetry["mcu_log"] = []
                        telemetry["mcu_main_connected"] = False
                        telemetry["mcu_tof_connected"] = bool(has_live_sensor_feed)
                        telemetry["mcu_main_port"] = ""
                        telemetry["mcu_tof_port"] = str(last_tof_pkt.get("mcu_tof_port", "")) if last_tof_pkt else ""

                    telemetry["tof_ranges_raw"] = [round(v, 3) for v in live_tof_list] if has_live_sensor_feed else [0.0] * 16
                    if has_live_sensor_feed and last_tof_pkt:
                        for tk in (
                            "tof_target0_mm",
                            "tof_target1_mm",
                            "tof_target0_status",
                            "tof_target1_status",
                            "tof_front_ok",
                            "tof_sensor_online",
                        ):
                            if tk in last_tof_pkt:
                                telemetry[tk] = last_tof_pkt[tk]
                    else:
                        telemetry["tof_target0_mm"] = [0] * 16
                        telemetry["tof_target1_mm"] = [0] * 16
                        telemetry["tof_target0_status"] = [255] * 16
                        telemetry["tof_target1_status"] = [255] * 16
                    telemetry["grid_shape"] = [int(s) for s in brain.costmap.shape]
                    telemetry["grid_bounds"] = [GRID_X_MIN, GRID_X_MAX, GRID_Y_MIN, GRID_Y_MAX]
                else:
                    telemetry["flags"] = dict(flags_dict)

                telemetry["step_ms"] = round(t_ctrl_ms, 2)
                telemetry["planner_running"] = planner_running
                if not isinstance(telemetry.get("flags"), dict):
                    telemetry["flags"] = {}
                telemetry["flags"]["planner_running"] = planner_running

                # Non-blocking handoff to background worker
                try:
                    if telem_queue.full():
                        _ = telem_queue.get_nowait()
                    telem_queue.put_nowait(telemetry)
                except Exception:
                    pass

            # 8. Deterministic 60 Hz Rate Keeper (throttles to 10 Hz when completely idle)
            step_dt = IDLE_DT_STEP if is_idle_loop else DT_STEP
            if is_idle_loop != was_idle_loop:
                was_idle_loop = is_idle_loop
                t_loop_next = time.perf_counter() + step_dt
            else:
                t_loop_next += step_dt
            t_sleep = t_loop_next - time.perf_counter()
            if t_sleep > 0:
                time.sleep(t_sleep)
            else:
                # Loop overrun: reset deadline
                t_loop_next = time.perf_counter()

    except KeyboardInterrupt:
        print("\n[Planner Core 1] Stopped by user.")
    finally:
        dispatch_stop_hw()
        try:
            flog_logger.stop()
        except Exception:
            pass
        try:
            telem_queue.put_nowait(None)
        except Exception:
            pass


if __name__ == "__main__":
    run_path_planner()
