#!/usr/bin/env python3
"""
================================================================================
  FOLKRACE PI 4: AUTOMATIC STEERING ENDPOINT & ACKERMANN CALIBRATION
================================================================================
  Closed-loop steering angle translator & horn-offset endpoint preserver:
    1. Calibrate Min/Max PWM Mode ("calibrate_endpoints"):
       - User supplies servo min PWM (left lock, us) and max PWM (right lock, us).
       - Runs pre-flight checks (planner idle, MCU/IMU/STM32 online, fresh data,
         no fake data, mutual exclusion with Auto Center, ToF clearance).
       - Disables GYRO countersteer and Rear TV during tests (restored in
         finally/stop).
       - Measures stationary IMU gyro_z bias.
       - Drives low-speed forward & backward arcs at min_pwm_us (left) and
         max_pwm_us (right), actively braking to standstill after each leg and
         returning along the exact same arc to the starting pose.
       - Cancels residual gyro bias via exact unequal-speed fwd/bwd curvature
         averaging using non-steered rear-axle encoder speed (fallback: v_est)
         and MAD outlier rejection:
           kappa = (omega_fwd - omega_bwd) / (v_fwd + v_bwd)
           delta = atan(kappa * WHEELBASE)
       - Computes hybrid Ackermann percentage from measured centerline angle
         and inner-wheel physical lock (default MAX_SERVO_RAD or optional manual
         inner/outer angles), plus kinematic 100%-Ackermann angles and encoder
         cross-checks.
       - Saves min/center/max PWM, left/right angles, spans, and Ackermann %
         to servo_trim.json and pushes runtime calibration to ESP32 NVS.

    2. Re-tune Saved Angles Mode ("retarget_saved_angles"):
       - After removing/reinstalling the servo horn and running Auto Center
         (which immediately shifts min/max PWM by delta_center), this mode runs
         a safeguarded bracketed Illinois / secant / linear-gain root-finder on
         min_pwm_us and max_pwm_us until the physical left and right turning
         angles match the saved target angles within tolerance (compensating for
         servo-arm spline cosine nonlinearity).
================================================================================
"""

import math
import os
import statistics
import sys
import threading
import time
from typing import Any, Callable, Dict, List, Optional, Tuple

CURR_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT_DIR = os.path.dirname(CURR_DIR)
if CURR_DIR not in sys.path:
    sys.path.insert(0, CURR_DIR)
if ROOT_DIR not in sys.path:
    sys.path.insert(0, ROOT_DIR)

try:
    from brain.vehicle_params import (
        ACKERMANN_PERCENT,
        GRAVITY_G,
        MAX_SERVO_RAD,
        MAX_STEERING_RAD,
        MOTOR_DIR,
        SERVO_PULSE_MAX_US,
        SERVO_PULSE_MIN_US,
        SERVO_PULSE_NEUTRAL_US,
        TIRE_MU,
        TRACK_FRONT,
        TRACK_KINGPIN,
        TRACK_REAR,
        WHEELBASE,
        WHEEL_RADIUS,
    )
except Exception:
    TIRE_MU = 0.80
    GRAVITY_G = 9.80665
    WHEELBASE = 0.1325
    TRACK_REAR = 0.1130
    TRACK_FRONT = 0.0980
    TRACK_KINGPIN = 0.0620
    WHEEL_RADIUS = 0.0275
    MOTOR_DIR = 1.0
    ACKERMANN_PERCENT = 0.45
    MAX_SERVO_RAD = 0.610865
    MAX_STEERING_RAD = 0.562285
    SERVO_PULSE_NEUTRAL_US = 1510.0
    SERVO_PULSE_MIN_US = 1239.0
    SERVO_PULSE_MAX_US = 1781.0

from auto_servo_center import VALID_TOF_STATUSES, _TelemetryTracker

BASE_SERVO_NEUTRAL_US = float(SERVO_PULSE_NEUTRAL_US)
BASE_SERVO_MIN_US = float(SERVO_PULSE_MIN_US)
BASE_SERVO_MAX_US = float(SERVO_PULSE_MAX_US)
SERVO_HARD_MIN_US = 500.0
SERVO_HARD_MAX_US = 2500.0
MIN_SIDE_SPAN_US = 30.0
NOMINAL_MAX_STEER_DEG = math.degrees(MAX_STEERING_RAD)
NOMINAL_INNER_LOCK_DEG = math.degrees(MAX_SERVO_RAD)
NOMINAL_US_PER_DEG = (BASE_SERVO_MAX_US - BASE_SERVO_MIN_US) / (2.0 * NOMINAL_MAX_STEER_DEG)
RPM_TO_MPS = (2.0 * math.pi / 60.0) * float(WHEEL_RADIUS) * float(MOTOR_DIR)


def _clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, float(val)))


def _median(vals: List[float]) -> float:
    return float(statistics.median(vals))


def _legacy_dial_to_base_pulse(dial_deg: float) -> float:
    """Matches compile-time servoAngleToPulse() in unmodified ESP32_Main firmware."""
    d = _clamp(dial_deg, 0.0, 180.0)
    if d <= 90.0:
        return BASE_SERVO_MIN_US + (d / 90.0) * (BASE_SERVO_NEUTRAL_US - BASE_SERVO_MIN_US)
    return BASE_SERVO_NEUTRAL_US + ((d - 90.0) / 90.0) * (BASE_SERVO_MAX_US - BASE_SERVO_NEUTRAL_US)


def compute_ackermann_100_angles(
    center_angle_rad: float,
    wheelbase_m: float = WHEELBASE,
    track_kingpin_m: float = TRACK_KINGPIN,
) -> Tuple[float, float]:
    """
    Computes 100% geometric Ackermann inner and outer knuckle angles (rad)
    using the exact formulation in ESP32_Main/src/electronic_diff.cpp.
    """
    delta = abs(float(center_angle_rad))
    if delta < 1e-5:
        return 0.0, 0.0
    sin_d = math.sin(delta)
    cos_d = math.cos(delta)
    half_wk_sin = 0.5 * float(track_kingpin_m) * sin_d
    l_cos = float(wheelbase_m) * cos_d
    l_sin = float(wheelbase_m) * sin_d
    inner_100 = math.atan2(l_sin, max(1e-6, l_cos - half_wk_sin))
    outer_100 = math.atan2(l_sin, l_cos + half_wk_sin)
    return inner_100, outer_100


def compute_hybrid_ackermann(
    center_angle_deg: float,
    inner_lock_deg: Optional[float] = None,
    outer_lock_deg: Optional[float] = None,
    wheelbase_m: float = WHEELBASE,
    track_kingpin_m: float = TRACK_KINGPIN,
    default_inner_deg: float = NOMINAL_INNER_LOCK_DEG,
    default_ack_pct: float = ACKERMANN_PERCENT * 100.0,
) -> Dict[str, Any]:
    """
    Hybrid Ackermann percentage calculation:
      - If both measured inner_lock_deg and outer_lock_deg are supplied, computes
        exact Ackermann % = 100 * (inner - outer) / (inner_100 - outer_100).
      - Otherwise uses inner_lock_deg (or MAX_SERVO_RAD default) with the driven
        centerline turning angle delta via the electronic_diff interpolation:
          delta_in = delta + p * (delta_in_100 - delta)
          => p = (delta_in - delta) / (delta_in_100 - delta)
      - If measured delta exceeds the inner-lock reference, falls back cleanly
        to default_ack_pct and reports the implied inner/outer lock angles.
    """
    delta_deg = abs(float(center_angle_deg))
    delta_rad = math.radians(delta_deg)
    in_100_rad, out_100_rad = compute_ackermann_100_angles(delta_rad, wheelbase_m, track_kingpin_m)
    in_100_deg = math.degrees(in_100_rad)
    out_100_deg = math.degrees(out_100_rad)

    if (
        inner_lock_deg is not None
        and outer_lock_deg is not None
        and float(inner_lock_deg) > float(outer_lock_deg) > 0.0
        and (in_100_deg - out_100_deg) > 1e-4
    ):
        in_d = float(inner_lock_deg)
        out_d = float(outer_lock_deg)
        ack_pct = _clamp(100.0 * (in_d - out_d) / (in_100_deg - out_100_deg), 0.0, 150.0)
        return {
            "ackermann_percent": round(ack_pct, 1),
            "ackermann_source": "measured_inner_outer",
            "inner_lock_deg": round(in_d, 2),
            "outer_lock_deg": round(out_d, 2),
            "inner_100_deg": round(in_100_deg, 2),
            "outer_100_deg": round(out_100_deg, 2),
        }

    using_custom_inner = inner_lock_deg is not None and float(inner_lock_deg) > 0.0
    inner_ref = float(inner_lock_deg) if using_custom_inner else float(default_inner_deg)

    if inner_ref > (delta_deg + 0.05) and (in_100_deg - delta_deg) > 1e-4:
        p = (inner_ref - delta_deg) / (in_100_deg - delta_deg)
        ack_pct = _clamp(100.0 * p, 0.0, 150.0)
        p_clamped = ack_pct / 100.0
        eff_in = delta_deg + p_clamped * (in_100_deg - delta_deg)
        eff_out = delta_deg + p_clamped * (out_100_deg - delta_deg)
        src = "hybrid_inner_lock" if using_custom_inner else "hybrid_max_servo"
        return {
            "ackermann_percent": round(ack_pct, 1),
            "ackermann_source": src,
            "inner_lock_deg": round(eff_in, 2),
            "outer_lock_deg": round(eff_out, 2),
            "inner_100_deg": round(in_100_deg, 2),
            "outer_100_deg": round(out_100_deg, 2),
        }

    ack_pct = _clamp(float(default_ack_pct), 0.0, 150.0)
    p_fb = ack_pct / 100.0
    eff_in = delta_deg + p_fb * (in_100_deg - delta_deg)
    eff_out = delta_deg + p_fb * (out_100_deg - delta_deg)
    return {
        "ackermann_percent": round(ack_pct, 1),
        "ackermann_source": "config_fallback_inner_exceeded",
        "inner_lock_deg": round(eff_in, 2),
        "outer_lock_deg": round(eff_out, 2),
        "inner_100_deg": round(in_100_deg, 2),
        "outer_100_deg": round(out_100_deg, 2),
    }


def compute_expected_front_speed_ratio(
    center_angle_rad: float,
    ackermann_pct: float,
    wheelbase_m: float = WHEELBASE,
    track_front_m: float = TRACK_FRONT,
    track_kingpin_m: float = TRACK_KINGPIN,
) -> float:
    """Computes theoretical v_front_outer / v_front_inner at steady low-speed turn."""
    delta = abs(float(center_angle_rad))
    if delta < 1e-4:
        return 1.0
    in_100, out_100 = compute_ackermann_100_angles(delta, wheelbase_m, track_kingpin_m)
    p = _clamp(ackermann_pct, 0.0, 150.0) / 100.0
    d_in = delta + p * (in_100 - delta)
    d_out = delta + p * (out_100 - delta)
    tan_d = math.tan(delta)
    # Normalize v = 1.0 => omega = tan(delta) / L
    omega = tan_d / float(wheelbase_m)
    vx_in = 1.0 - 0.5 * float(track_front_m) * omega
    vx_out = 1.0 + 0.5 * float(track_front_m) * omega
    vy = tan_d
    v_in = vx_in * math.cos(d_in) + vy * math.sin(d_in)
    v_out = vx_out * math.cos(d_out) + vy * math.sin(d_out)
    if abs(v_in) < 1e-5:
        return 1.0
    return abs(v_out / v_in)


def default_servo_calibration(center_us: Optional[float] = None) -> Dict[str, Any]:
    """Returns default steering calibration dictionary derived from vehicle_params."""
    ctr = round(
        _clamp(
            BASE_SERVO_NEUTRAL_US if center_us is None else float(center_us),
            SERVO_HARD_MIN_US + MIN_SIDE_SPAN_US,
            SERVO_HARD_MAX_US - MIN_SIDE_SPAN_US,
        ),
        1,
    )
    l_span = round(BASE_SERVO_NEUTRAL_US - BASE_SERVO_MIN_US, 1)
    r_span = round(BASE_SERVO_MAX_US - BASE_SERVO_NEUTRAL_US, 1)
    min_u = round(_clamp(ctr - l_span, SERVO_HARD_MIN_US, ctr - MIN_SIDE_SPAN_US), 1)
    max_u = round(_clamp(ctr + r_span, ctr + MIN_SIDE_SPAN_US, SERVO_HARD_MAX_US), 1)
    ack_info = compute_hybrid_ackermann(NOMINAL_MAX_STEER_DEG, default_inner_deg=NOMINAL_INNER_LOCK_DEG)
    r_min = round(WHEELBASE / math.tan(MAX_STEERING_RAD), 3) if MAX_STEERING_RAD > 1e-4 else 0.0
    return {
        "servo_center_us": ctr,
        "servo_min_us": min_u,
        "servo_max_us": max_u,
        "left_span_us": round(ctr - min_u, 1),
        "right_span_us": round(max_u - ctr, 1),
        "left_angle_deg": round(NOMINAL_MAX_STEER_DEG, 2),
        "right_angle_deg": round(NOMINAL_MAX_STEER_DEG, 2),
        "effective_max_steer_deg": round(NOMINAL_MAX_STEER_DEG, 2),
        "effective_max_steer_rad": round(float(MAX_STEERING_RAD), 6),
        "us_per_deg_left": round((ctr - min_u) / NOMINAL_MAX_STEER_DEG, 3),
        "us_per_deg_right": round((max_u - ctr) / NOMINAL_MAX_STEER_DEG, 3),
        "ackermann_percent": round(float(ACKERMANN_PERCENT) * 100.0, 1),
        "ackermann_source": "vehicle_config_default",
        "inner_lock_deg": ack_info["inner_lock_deg"],
        "outer_lock_deg": ack_info["outer_lock_deg"],
        "inner_100_deg": ack_info["inner_100_deg"],
        "outer_100_deg": ack_info["outer_100_deg"],
        "left_turn_radius_m": r_min,
        "right_turn_radius_m": r_min,
        "calibrated": False,
        "endpoints_verified_at_center": False,
        "last_center_shift_us": 0.0,
        "updated_at": 0.0,
    }


def normalize_servo_calibration(
    data: Optional[Dict[str, Any]],
    fallback_center_us: Optional[float] = None,
) -> Dict[str, Any]:
    """Loads legacy or full servo_trim.json dicts into a consistent normalized structure."""
    raw = data if isinstance(data, dict) else {}
    ctr_in = raw.get("servo_center_us", fallback_center_us if fallback_center_us is not None else BASE_SERVO_NEUTRAL_US)
    base = default_servo_calibration(float(ctr_in))
    ctr = base["servo_center_us"]

    min_in = raw.get("servo_min_us")
    max_in = raw.get("servo_max_us")
    l_span_in = raw.get("left_span_us")
    r_span_in = raw.get("right_span_us")

    if min_in is not None:
        min_u = round(_clamp(float(min_in), SERVO_HARD_MIN_US, ctr - MIN_SIDE_SPAN_US), 1)
    elif l_span_in is not None:
        min_u = round(_clamp(ctr - float(l_span_in), SERVO_HARD_MIN_US, ctr - MIN_SIDE_SPAN_US), 1)
    else:
        min_u = base["servo_min_us"]

    if max_in is not None:
        max_u = round(_clamp(float(max_in), ctr + MIN_SIDE_SPAN_US, SERVO_HARD_MAX_US), 1)
    elif r_span_in is not None:
        max_u = round(_clamp(ctr + float(r_span_in), ctr + MIN_SIDE_SPAN_US, SERVO_HARD_MAX_US), 1)
    else:
        max_u = base["servo_max_us"]

    l_span = round(ctr - min_u, 1)
    r_span = round(max_u - ctr, 1)

    l_deg = _clamp(float(raw.get("left_angle_deg", base["left_angle_deg"])), 3.0, 65.0)
    r_deg = _clamp(float(raw.get("right_angle_deg", base["right_angle_deg"])), 3.0, 65.0)
    eff_deg = float(raw.get("effective_max_steer_deg", min(l_deg, r_deg)))
    eff_deg = _clamp(eff_deg, 3.0, 65.0)

    out = dict(base)
    out.update(
        {
            "servo_center_us": ctr,
            "servo_min_us": min_u,
            "servo_max_us": max_u,
            "left_span_us": l_span,
            "right_span_us": r_span,
            "left_angle_deg": round(l_deg, 2),
            "right_angle_deg": round(r_deg, 2),
            "effective_max_steer_deg": round(eff_deg, 2),
            "effective_max_steer_rad": round(math.radians(eff_deg), 6),
            "us_per_deg_left": round(float(raw.get("us_per_deg_left", l_span / max(1.0, l_deg))), 3),
            "us_per_deg_right": round(float(raw.get("us_per_deg_right", r_span / max(1.0, r_deg))), 3),
            "ackermann_percent": round(_clamp(float(raw.get("ackermann_percent", base["ackermann_percent"])), 0.0, 150.0), 1),
            "ackermann_source": str(raw.get("ackermann_source", base["ackermann_source"])),
            "inner_lock_deg": round(float(raw.get("inner_lock_deg", base["inner_lock_deg"])), 2),
            "outer_lock_deg": round(float(raw.get("outer_lock_deg", base["outer_lock_deg"])), 2),
            "inner_100_deg": round(float(raw.get("inner_100_deg", base["inner_100_deg"])), 2),
            "outer_100_deg": round(float(raw.get("outer_100_deg", base["outer_100_deg"])), 2),
            "left_turn_radius_m": round(float(raw.get("left_turn_radius_m", base["left_turn_radius_m"])), 3),
            "right_turn_radius_m": round(float(raw.get("right_turn_radius_m", base["right_turn_radius_m"])), 3),
            "calibrated": bool(raw.get("calibrated", False)),
            "endpoints_verified_at_center": bool(raw.get("endpoints_verified_at_center", False)),
            "last_center_shift_us": round(float(raw.get("last_center_shift_us", 0.0)), 1),
            "updated_at": float(raw.get("updated_at", 0.0)),
        }
    )
    return out


def shift_calibration_for_new_center(
    cal: Dict[str, Any],
    new_center_us: float,
) -> Tuple[Dict[str, Any], float]:
    """
    Shifts servo_min_us and servo_max_us by delta_center = new_center_us - old_center_us
    while preserving the saved left/right turning angles and spans (horn offset compensation).
    Returns (updated_cal, delta_us).
    """
    cur = normalize_servo_calibration(cal)
    old_center = float(cur["servo_center_us"])
    new_center = round(
        _clamp(float(new_center_us), SERVO_HARD_MIN_US + MIN_SIDE_SPAN_US, SERVO_HARD_MAX_US - MIN_SIDE_SPAN_US),
        1,
    )
    delta_us = round(new_center - old_center, 1)

    l_span = max(MIN_SIDE_SPAN_US, float(cur["left_span_us"]))
    r_span = max(MIN_SIDE_SPAN_US, float(cur["right_span_us"]))
    new_min = round(_clamp(new_center - l_span, SERVO_HARD_MIN_US, new_center - MIN_SIDE_SPAN_US), 1)
    new_max = round(_clamp(new_center + r_span, new_center + MIN_SIDE_SPAN_US, SERVO_HARD_MAX_US), 1)

    updated = dict(cur)
    updated["servo_center_us"] = new_center
    updated["servo_min_us"] = new_min
    updated["servo_max_us"] = new_max
    updated["left_span_us"] = round(new_center - new_min, 1)
    updated["right_span_us"] = round(new_max - new_center, 1)
    updated["last_center_shift_us"] = delta_us
    if cur["calibrated"] and abs(delta_us) >= 0.5:
        updated["endpoints_verified_at_center"] = False
    updated["updated_at"] = round(time.time(), 2)
    return updated, delta_us


def build_esp_servo_cal_commands(cal: Dict[str, Any], save_nvs: bool = True) -> List[bytes]:
    """
    Builds backward-compatible ESP32 command sequence:
      - TRIM / TRIM_SAVE / TRIM_GET (supported by all firmware versions)
      - SERVO_CAL / SERVO_CAL_SAVE / SERVO_CAL_GET (supported by runtime-cal firmware)
    """
    c = normalize_servo_calibration(cal)
    trim_offset = _clamp(c["servo_center_us"] - BASE_SERVO_NEUTRAL_US, -500.0, 500.0)
    cmds = [
        f"TRIM {trim_offset:.1f}\n".encode("utf-8"),
        (
            f"SERVO_CAL {c['servo_min_us']:.1f} {c['servo_center_us']:.1f} "
            f"{c['servo_max_us']:.1f} {c['effective_max_steer_deg']:.2f} "
            f"{c['ackermann_percent']:.1f}\n"
        ).encode("utf-8"),
    ]
    if save_nvs:
        cmds.extend([b"TRIM_SAVE\n", b"SERVO_CAL_SAVE\n"])
    cmds.extend([b"TRIM_GET\n", b"SERVO_CAL_GET\n"])
    return cmds


class AutoSteeringCalibrator:
    """
    Closed-loop steering endpoint calibrator & saved-angle PWM retuner.
    Mirrors AutoServoCenterCalibrator safety architecture and telemetry handling.
    """

    ARC_DISTANCE_M = 0.55
    CRUISE_SPEED_MPS = 0.40
    HALF_MU_ACCEL_MPS2 = 0.5 * TIRE_MU * GRAVITY_G
    RAMP_ACCEL_MPS2 = min(1.00, HALF_MU_ACCEL_MPS2)
    BRAKE_DECEL_MPS2 = 1.25
    MAX_ARC_YAW_DEG = 220.0

    BIAS_SAMPLE_SEC = 0.50
    BIAS_POLL_SEC = 0.015
    POST_STEER_WAIT_SEC = 0.22
    STANDSTILL_SPEED_MPS = 0.025
    STANDSTILL_HOLD_SEC = 0.20
    BRAKE_TIMEOUT_SEC = 1.5
    BRAKE_FALLBACK_SEC = 0.25
    CONTROL_DT_SEC = 0.02
    LEG_TIMEOUT_SEC = 7.0
    STALL_TIMEOUT_SEC = 1.5
    TELEM_STALE_SEC = 0.35

    MIN_STEADY_SPEED_MPS = 0.18
    MIN_VALID_ANGLE_DEG = 3.0
    RETUNE_TOL_DEG = 0.50
    RETUNE_MAX_ITERS = 5
    MAX_STEP_US = 60.0

    MIN_FRONT_TOF_M = 0.25
    MIN_SIDE_TOF_M = 0.16

    def __init__(
        self,
        get_telemetry: Callable[[], Dict[str, Any]],
        send_cmd: Callable[[bytes], bool],
        get_calibration: Callable[[], Dict[str, Any]],
        save_calibration: Callable[[Dict[str, Any]], Dict[str, Any]],
        is_busy_external: Optional[Callable[[], bool]] = None,
        supports_praw: Optional[Callable[[], bool]] = None,
    ):
        self._get_telemetry = get_telemetry
        self._send_cmd = send_cmd
        self._get_calibration = get_calibration
        self._save_calibration = save_calibration
        self._is_busy_external = is_busy_external
        self._supports_praw = supports_praw

        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._tof_required: bool = False

        cal = normalize_servo_calibration(get_calibration())
        self._status: Dict[str, Any] = {
            "running": False,
            "mode": "IDLE",
            "phase": "IDLE",
            "side": "",
            "iteration": 0,
            "max_iterations": 2,
            "distance_m": 0.0,
            "target_distance_m": self.ARC_DISTANCE_M,
            "cruise_speed_mps": self.CRUISE_SPEED_MPS,
            "gyro_bias_rad_s": 0.0,
            "servo_center_us": cal["servo_center_us"],
            "servo_min_us": cal["servo_min_us"],
            "servo_max_us": cal["servo_max_us"],
            "left_angle_deg": cal["left_angle_deg"],
            "right_angle_deg": cal["right_angle_deg"],
            "effective_max_steer_deg": cal["effective_max_steer_deg"],
            "ackermann_percent": cal["ackermann_percent"],
            "ackermann_source": cal["ackermann_source"],
            "inner_lock_deg": cal["inner_lock_deg"],
            "outer_lock_deg": cal["outer_lock_deg"],
            "left_turn_radius_m": cal["left_turn_radius_m"],
            "right_turn_radius_m": cal["right_turn_radius_m"],
            "calibrated": cal["calibrated"],
            "endpoints_verified_at_center": cal["endpoints_verified_at_center"],
            "message": "Ready",
            "history": [],
        }

    def is_running(self) -> bool:
        with self._lock:
            return bool(self._status["running"])

    def get_status(self) -> Dict[str, Any]:
        with self._lock:
            out = dict(self._status)
            out["history"] = list(self._status["history"])
            return out

    def sync_calibration_view(self, cal: Dict[str, Any]) -> None:
        """Refreshes cached calibration readout fields when center shifts externally."""
        c = normalize_servo_calibration(cal)
        with self._lock:
            if self._status["running"]:
                return
            self._status.update(
                {
                    "servo_center_us": c["servo_center_us"],
                    "servo_min_us": c["servo_min_us"],
                    "servo_max_us": c["servo_max_us"],
                    "left_angle_deg": c["left_angle_deg"],
                    "right_angle_deg": c["right_angle_deg"],
                    "effective_max_steer_deg": c["effective_max_steer_deg"],
                    "ackermann_percent": c["ackermann_percent"],
                    "ackermann_source": c["ackermann_source"],
                    "inner_lock_deg": c["inner_lock_deg"],
                    "outer_lock_deg": c["outer_lock_deg"],
                    "left_turn_radius_m": c["left_turn_radius_m"],
                    "right_turn_radius_m": c["right_turn_radius_m"],
                    "calibrated": c["calibrated"],
                    "endpoints_verified_at_center": c["endpoints_verified_at_center"],
                }
            )

    def _now(self) -> float:
        return time.monotonic()

    def _sleep(self, seconds: float) -> None:
        time.sleep(seconds)

    def _update_status(self, **kwargs: Any) -> None:
        with self._lock:
            self._status.update(kwargs)

    @staticmethod
    def _read_wheel_speeds_mps(pkt: Dict[str, Any]) -> Optional[Tuple[float, float, float, float]]:
        rpms = pkt.get("rpms_act")
        if isinstance(rpms, (list, tuple)) and len(rpms) >= 4:
            return (
                float(rpms[0]) * RPM_TO_MPS,
                float(rpms[1]) * RPM_TO_MPS,
                float(rpms[2]) * RPM_TO_MPS,
                float(rpms[3]) * RPM_TO_MPS,
            )
        return None

    @classmethod
    def _read_centerline_speed(cls, pkt: Dict[str, Any]) -> Tuple[float, str]:
        """
        Prefers unsteered rear-axle centerline speed 0.5*(v_RL + v_RR) when
        rear encoders are online so assumed ESP32 steering angle never biases v.
        """
        flags = pkt.get("flags") or {}
        rear_ok = flags.get("stm32_rear", True) if isinstance(flags, dict) else True
        ws = cls._read_wheel_speeds_mps(pkt)
        if rear_ok and ws is not None:
            v_rl, v_rr = ws[2], ws[3]
            if abs(v_rl) > 0.01 or abs(v_rr) > 0.01:
                return 0.5 * (v_rl + v_rr), "rear_enc"
        v_raw = pkt.get("v_est")
        if v_raw is None:
            v_raw = pkt.get("v_real")
        return float(v_raw or 0.0), "v_est"

    @staticmethod
    def _read_speed_est(pkt: Dict[str, Any]) -> float:
        v_raw = pkt.get("v_est")
        if v_raw is None:
            v_raw = pkt.get("v_real")
        return float(v_raw or 0.0)

    def _min_tof_zones(self, pkt: Dict[str, Any], indices: Tuple[int, ...]) -> Optional[float]:
        if not pkt.get("mcu_tof_connected"):
            return None
        tof = pkt.get("tof_ranges") or pkt.get("tof_ranges_raw") or []
        if len(tof) < 16:
            return None
        statuses = pkt.get("tof_target0_status")
        vals: List[float] = []
        for idx in indices:
            val = tof[idx]
            if val is None:
                continue
            fval = float(val)
            if 0.035 < fval < 4.5:
                vals.append(fval)
            elif (
                0.02 < fval <= 0.035
                and isinstance(statuses, (list, tuple))
                and idx < len(statuses)
                and int(statuses[idx]) in VALID_TOF_STATUSES
            ):
                vals.append(fval)
        return min(vals) if vals else None

    def _check_arc_obstacle(self, pkt: Dict[str, Any], speed_mps: float) -> Optional[Tuple[str, float]]:
        min_front = self._min_tof_zones(pkt, (0, 1, 2, 3, 8, 9, 10, 11))
        if min_front is not None:
            stop_dist = max(
                self.MIN_FRONT_TOF_M,
                (speed_mps * speed_mps) / (2.0 * self.BRAKE_DECEL_MPS2) + 0.16,
            )
            if min_front < stop_dist:
                return ("front", min_front)
        min_side = self._min_tof_zones(pkt, (4, 5, 6, 7, 12, 13, 14, 15))
        if min_side is not None and min_side < self.MIN_SIDE_TOF_M:
            return ("side", min_side)
        return None

    def _preflight_check(
        self,
        pkt: Dict[str, Any],
        arc_dist_m: float,
        min_pwm_us: float,
        center_us: float,
        max_pwm_us: float,
    ) -> Optional[str]:
        if self._is_busy_external is not None and self._is_busy_external():
            return "Auto Servo Center is currently running — wait or stop it first"
        if pkt.get("planner_running"):
            return "Stop Path Planner before running Steering Calibration"
        if pkt.get("mode") == "ESTOP":
            return "Emergency stop active — clear ESTOP or RESET before Steering Calibration"

        if not (SERVO_HARD_MIN_US <= min_pwm_us < center_us < max_pwm_us <= SERVO_HARD_MAX_US):
            return (
                f"Invalid PWM ordering: require {SERVO_HARD_MIN_US:.0f} <= min ({min_pwm_us:.1f}) "
                f"< center ({center_us:.1f}) < max ({max_pwm_us:.1f}) <= {SERVO_HARD_MAX_US:.0f} us"
            )
        if (center_us - min_pwm_us) < MIN_SIDE_SPAN_US or (max_pwm_us - center_us) < MIN_SIDE_SPAN_US:
            return f"Min and max PWM must each be at least {MIN_SIDE_SPAN_US:.0f} us from center ({center_us:.1f} us)"

        pkt_age = pkt.get("_pkt_age_s")
        if pkt_age is not None and float(pkt_age) > 0.5:
            return "MCU telemetry offline or stale — connect ESP32 Main before starting"
        if "mcu_main_connected" in pkt and pkt.get("mcu_main_connected") is False:
            return "ESP32 Main offline — check USB connection"

        flags = pkt.get("flags") or {}
        if isinstance(flags, dict):
            if flags.get("fake_data"):
                return "Disable Fake Data (Bench) mode before running Steering Calibration"
            if "imu_online" in flags or "imu" in flags:
                imu_ok = flags.get("imu_online") if "imu_online" in flags else flags.get("imu")
                if not imu_ok:
                    return "BNO086 IMU offline — cannot measure turning angle"
            if "stm32_front" in flags or "stm32_rear" in flags:
                if not flags.get("stm32_front") and not flags.get("stm32_rear"):
                    return "STM32 motor controllers offline — cannot drive wheels"

        min_front = self._min_tof_zones(pkt, (0, 1, 2, 3, 8, 9, 10, 11))
        if min_front is not None:
            req_clearance = max(0.32, min(arc_dist_m * 0.70 + 0.16, 1.40))
            if min_front < req_clearance:
                return f"Front obstacle too close ({min_front:.2f}m < {req_clearance:.2f}m required)"
        return None

    def start(
        self,
        mode: str = "calibrate_endpoints",
        min_pwm_us: Optional[float] = None,
        max_pwm_us: Optional[float] = None,
        arc_distance_m: Optional[float] = None,
        cruise_speed: Optional[float] = None,
        inner_lock_deg: Optional[float] = None,
        outer_lock_deg: Optional[float] = None,
        tolerance_deg: Optional[float] = None,
        max_iterations: Optional[int] = None,
    ) -> Dict[str, Any]:
        with self._lock:
            if self._status["running"]:
                return {"started": False, "error": "Steering calibration already running"}

            mode_clean = str(mode or "calibrate_endpoints").strip().lower()
            if mode_clean not in ("calibrate_endpoints", "retarget_saved_angles"):
                return {"started": False, "error": f"Unknown calibration mode: {mode}"}

            cal = normalize_servo_calibration(self._get_calibration())
            center_us = float(cal["servo_center_us"])

            if mode_clean == "retarget_saved_angles":
                if not cal.get("calibrated"):
                    return {
                        "started": False,
                        "error": "No saved turning angles found — run Calibrate Min/Max PWM first",
                    }
                if float(cal["left_angle_deg"]) < self.MIN_VALID_ANGLE_DEG or float(cal["right_angle_deg"]) < self.MIN_VALID_ANGLE_DEG:
                    return {"started": False, "error": "Saved target angles are invalid (< 3 deg)"}

            min_u = round(float(min_pwm_us) if min_pwm_us is not None else float(cal["servo_min_us"]), 1)
            max_u = round(float(max_pwm_us) if max_pwm_us is not None else float(cal["servo_max_us"]), 1)
            arc_dist = _clamp(float(arc_distance_m) if arc_distance_m is not None else self.ARC_DISTANCE_M, 0.35, 1.50)
            speed = _clamp(float(cruise_speed) if cruise_speed is not None else self.CRUISE_SPEED_MPS, 0.25, 0.75)
            tol_deg = _clamp(float(tolerance_deg) if tolerance_deg is not None else self.RETUNE_TOL_DEG, 0.20, 2.50)
            max_iters = int(_clamp(float(max_iterations) if max_iterations is not None else self.RETUNE_MAX_ITERS, 2, 10))

            in_deg = float(inner_lock_deg) if (inner_lock_deg is not None and str(inner_lock_deg) != "") else None
            out_deg = float(outer_lock_deg) if (outer_lock_deg is not None and str(outer_lock_deg) != "") else None
            if in_deg is not None and not (5.0 <= in_deg <= 65.0):
                return {"started": False, "error": "Inner lock angle must be between 5 and 65 deg"}
            if out_deg is not None and not (5.0 <= out_deg <= 65.0):
                return {"started": False, "error": "Outer lock angle must be between 5 and 65 deg"}
            if in_deg is not None and out_deg is not None and in_deg <= out_deg:
                return {"started": False, "error": "Inner lock angle must be greater than outer lock angle"}

            telem = self._get_telemetry() or {}
            err = self._preflight_check(telem, arc_dist, min_u, center_us, max_u)
            if err:
                return {"started": False, "error": err}

            self._tof_required = bool(telem.get("mcu_tof_connected"))
            self._stop_event.clear()

            total_steps = 2 if mode_clean == "calibrate_endpoints" else (2 * max_iters)
            self._status.update(
                {
                    "running": True,
                    "mode": mode_clean,
                    "phase": "STARTING",
                    "side": "",
                    "iteration": 0,
                    "max_iterations": total_steps,
                    "distance_m": 0.0,
                    "target_distance_m": round(arc_dist, 2),
                    "cruise_speed_mps": round(speed, 2),
                    "gyro_bias_rad_s": 0.0,
                    "servo_center_us": center_us,
                    "servo_min_us": min_u,
                    "servo_max_us": max_u,
                    "message": (
                        f"Starting min/max PWM angle calibration ({min_u:.1f} / {max_u:.1f} us)..."
                        if mode_clean == "calibrate_endpoints"
                        else f"Starting closed-loop PWM re-tune to saved angles ({cal['left_angle_deg']:.1f}° L / {cal['right_angle_deg']:.1f}° R)..."
                    ),
                    "history": [],
                }
            )
            self._thread = threading.Thread(
                target=self._run_worker,
                args=(mode_clean, cal, min_u, max_u, arc_dist, speed, in_deg, out_deg, tol_deg, max_iters),
                daemon=True,
                name="AutoSteeringCal",
            )
            self._thread.start()
            return {"started": True, "mode": mode_clean, "servo_min_us": min_u, "servo_max_us": max_u}

    def stop(self, reason: str = "Stopped by user") -> None:
        self._stop_event.set()
        if self.is_running():
            self._update_status(phase="ABORTED", message=reason)
        cal = normalize_servo_calibration(self._get_calibration())
        trim_offset = _clamp(cal["servo_center_us"] - BASE_SERVO_NEUTRAL_US, -500.0, 500.0)
        self._send_cmd(b"V 0.0\n")
        self._send_cmd(f"TRIM {trim_offset:.1f}\n".encode("utf-8"))
        self._send_cmd(b"GYRO 1\n")
        self._send_cmd(b"TV 1\n")
        self._send_cmd(b"RESET\n")

    def _use_praw(self) -> bool:
        if self._supports_praw is not None:
            try:
                return bool(self._supports_praw())
            except Exception:
                return False
        return False

    def _apply_servo_pwm(self, pwm_us: float, est_steer_deg: float) -> float:
        """
        Commands an exact physical servo PWM pulse width (us) while informing the
        ESP32 4WD electronic differential of the approximate steering angle so
        inner/outer wheels spin at matched speeds without tire scrubbing.
        Works on both updated ESP32 firmware (PRAW) and unmodified firmware (A + TRIM).
        """
        clamped_us = round(_clamp(pwm_us, SERVO_HARD_MIN_US, SERVO_HARD_MAX_US), 1)
        if self._use_praw():
            self._send_cmd(f"PRAW {clamped_us:.1f} {est_steer_deg:.2f}\n".encode("utf-8"))
            return clamped_us

        dial_deg = _clamp(90.0 - (est_steer_deg / max(1.0, NOMINAL_MAX_STEER_DEG)) * 90.0, 0.0, 180.0)
        base_pulse = _legacy_dial_to_base_pulse(dial_deg)
        trim_req = clamped_us - base_pulse
        if abs(trim_req) > 495.0:
            dial_deg = 0.0 if clamped_us < BASE_SERVO_NEUTRAL_US else 180.0
            base_pulse = _legacy_dial_to_base_pulse(dial_deg)
            trim_req = _clamp(clamped_us - base_pulse, -500.0, 500.0)
        self._send_cmd(f"A {dial_deg:.1f}\n".encode("utf-8"))
        self._send_cmd(f"TRIM {trim_req:.1f}\n".encode("utf-8"))
        return round(base_pulse + trim_req, 1)

    def _measure_static_gyro_bias(self) -> Dict[str, Any]:
        self._update_status(phase="BIAS_CAL", message="Measuring stationary IMU gyro bias...")
        tracker = _TelemetryTracker(self._get_telemetry, self.TELEM_STALE_SEC, self._now)
        samples: List[float] = []
        t_end = self._now() + self.BIAS_SAMPLE_SEC

        while self._now() < t_end and not self._stop_event.is_set():
            pkt, is_fresh, _, is_stale = tracker.poll()
            if pkt.get("mode") == "ESTOP":
                return {"ok": False, "error": "Emergency stop active"}
            if is_stale:
                return {"ok": False, "error": "Telemetry stalled during gyro bias calibration"}
            if abs(self._read_speed_est(pkt)) > 0.05:
                return {"ok": False, "error": "Vehicle moving during stationary gyro bias calibration"}
            if is_fresh:
                samples.append(float(pkt.get("gyro_z") or 0.0))
            self._sleep(self.BIAS_POLL_SEC)

        if self._stop_event.is_set():
            return {"ok": False, "error": "Stopped by user"}
        if len(samples) < 4:
            return {"ok": False, "error": "Insufficient fresh IMU samples during gyro bias calibration"}

        ordered = sorted(samples)
        if len(ordered) >= 8:
            trim_n = max(1, len(ordered) // 10)
            trimmed = ordered[trim_n:-trim_n]
        else:
            trimmed = ordered

        mean_val = sum(trimmed) / len(trimmed)
        if len(trimmed) >= 2:
            var = sum((x - mean_val) ** 2 for x in trimmed) / len(trimmed)
            if math.sqrt(var) > 0.08:
                return {"ok": False, "error": "IMU gyro noisy or bumped during stationary bias calibration"}

        return {"ok": True, "bias": mean_val}

    def _active_brake_stop(self, direction: int, phase_name: str, base_dist_m: float) -> Dict[str, Any]:
        self._update_status(phase=phase_name, message="Active braking to standstill...")
        self._send_cmd(b"BRAKE\n")

        tracker = _TelemetryTracker(self._get_telemetry, self.TELEM_STALE_SEC, self._now)
        brake_dist_m = 0.0
        t_start = self._now()
        last_brake_tx = t_start
        standstill_since: Optional[float] = None
        sent_v0_fallback = False

        while not self._stop_event.is_set():
            now = self._now()
            pkt, is_fresh, dt, is_stale = tracker.poll(now)
            if pkt.get("mode") == "ESTOP":
                return {"ok": False, "error": "Emergency stop active"}
            if is_stale:
                return {"ok": False, "error": f"Telemetry stalled during {phase_name}"}

            if (now - t_start) > self.BRAKE_FALLBACK_SEC and not sent_v0_fallback:
                v_cmd_pkt = pkt.get("v_cmd")
                if v_cmd_pkt is not None and abs(float(v_cmd_pkt)) > 0.02:
                    self._send_cmd(b"V 0.0\n")
                    sent_v0_fallback = True

            if not sent_v0_fallback and (now - last_brake_tx) >= 0.10:
                self._send_cmd(b"BRAKE\n")
                last_brake_tx = now

            v_meas, _ = self._read_centerline_speed(pkt)
            v_est = self._read_speed_est(pkt)
            if is_fresh:
                v_signed = direction * v_meas
                brake_dist_m += max(0.0, v_signed) * dt
                self._update_status(distance_m=round(base_dist_m + brake_dist_m, 3))

                if max(abs(v_meas), abs(v_est)) <= self.STANDSTILL_SPEED_MPS:
                    if standstill_since is None:
                        standstill_since = now
                    elif (now - standstill_since) >= self.STANDSTILL_HOLD_SEC:
                        return {"ok": True, "brake_dist_m": brake_dist_m}
                else:
                    standstill_since = None

            if (now - t_start) > self.BRAKE_TIMEOUT_SEC:
                self._send_cmd(b"V 0.0\n")
                return {
                    "ok": False,
                    "error": f"{phase_name} failed to reach standstill within {self.BRAKE_TIMEOUT_SEC:.1f}s (v={v_meas:.2f} m/s)",
                }

            self._sleep(self.CONTROL_DT_SEC)

        return {"ok": False, "error": "Stopped by user"}

    @staticmethod
    def _filter_steady_samples(
        samples: List[Tuple[float, float, float, Optional[Tuple[float, float, float, float]]]]
    ) -> Dict[str, Any]:
        """MAD outlier rejection on gyro_z samples; computes weighted omega, v, and encoder diagnostics."""
        omegas = [s[0] for s in samples]
        med = _median(omegas)
        abs_devs = [abs(w - med) for w in omegas]
        mad = _median(abs_devs)
        thresh = max(0.12, 3.5 * 1.4826 * mad)
        inliers = [s for s in samples if abs(s[0] - med) <= thresh]
        if not inliers:
            inliers = samples
        dt_sum = sum(s[2] for s in inliers)
        if dt_sum <= 0.0:
            return {"omega_avg": 0.0, "v_avg": 0.0, "dt_sum": 0.0, "wheels": None}
        omega_avg = sum(s[0] * s[2] for s in inliers) / dt_sum
        v_avg = sum(s[1] * s[2] for s in inliers) / dt_sum

        wheel_inliers = [s for s in inliers if s[3] is not None]
        wheels_avg = None
        if wheel_inliers:
            w_dt = sum(s[2] for s in wheel_inliers)
            if w_dt > 0.0:
                wheels_avg = tuple(
                    sum(s[3][i] * s[2] for s in wheel_inliers) / w_dt for i in range(4)  # type: ignore[index]
                )
        return {
            "omega_avg": omega_avg,
            "v_avg": v_avg,
            "dt_sum": dt_sum,
            "wheels": wheels_avg,
        }

    def _drive_arc_leg(
        self,
        side: str,
        direction: int,
        pwm_us: float,
        speed_mps: float,
        target_dist_m: float,
        gyro_bias: float,
    ) -> Dict[str, Any]:
        """Drives a single forward (+1) or backward (-1) circular arc at fixed servo PWM."""
        dir_label = "FWD" if direction > 0 else "BWD"
        phase = f"{side.upper()}_{dir_label}"
        self._update_status(
            phase=phase,
            side=side,
            distance_m=0.0,
            target_distance_m=round(target_dist_m, 2),
            message=f"{side.capitalize()} ({pwm_us:.1f} us) {'forward' if direction > 0 else 'return'} arc {target_dist_m:.2f}m @ {speed_mps:.2f} m/s...",
        )

        tracker = _TelemetryTracker(self._get_telemetry, self.TELEM_STALE_SEC, self._now)
        dist_m = 0.0
        arc_yaw_rad = 0.0
        v_cmd = 0.0
        t_start = self._now()
        t_prev_cmd = t_start
        last_motion_t = t_start
        steady_samples: List[Tuple[float, float, float, Optional[Tuple[float, float, float, float]]]] = []
        speed_src = "v_est"

        min_steady_v = max(self.MIN_STEADY_SPEED_MPS, 0.72 * speed_mps)
        steady_dist_min = min(0.12, 0.20 * target_dist_m)
        steady_rem_min = min(0.10, 0.18 * target_dist_m)
        max_arc_yaw_rad = math.radians(self.MAX_ARC_YAW_DEG)

        while not self._stop_event.is_set():
            now = self._now()
            cmd_dt = _clamp(now - t_prev_cmd, 0.002, 0.10)
            t_prev_cmd = now

            pkt, is_fresh, dt, is_stale = tracker.poll(now)
            if pkt.get("mode") == "ESTOP":
                return {"ok": False, "error": "Emergency stop active"}
            if is_stale:
                return {"ok": False, "error": f"Telemetry stalled during {phase}"}

            if direction > 0:
                if self._tof_required and (not pkt.get("mcu_tof_connected") or pkt.get("tof_front_ok") is False):
                    self._send_cmd(b"BRAKE\n")
                    return {"ok": False, "error": "Front ToF link lost during arc drive"}
                obs = self._check_arc_obstacle(pkt, max(abs(v_cmd), abs(self._read_speed_est(pkt))))
                if obs is not None:
                    zone_kind, obs_dist = obs
                    self._send_cmd(b"BRAKE\n")
                    return {"ok": False, "error": f"Obstacle detected ({zone_kind}, {obs_dist:.2f}m)"}

            v_meas, speed_src = self._read_centerline_speed(pkt)
            v_signed = direction * v_meas
            gyro_z = float(pkt.get("gyro_z") or 0.0) - gyro_bias
            slip_ratio = float(pkt.get("slip_ratio") or 0.0)
            wheels = self._read_wheel_speeds_mps(pkt)

            if is_fresh:
                dist_m += max(0.0, v_signed) * dt
                arc_yaw_rad += abs(gyro_z) * dt
                self._update_status(distance_m=round(dist_m, 3))

            if abs(v_meas) >= 0.04:
                last_motion_t = now
            elif (now - t_start) > 0.6 and (now - last_motion_t) > self.STALL_TIMEOUT_SEC:
                return {"ok": False, "error": "No wheel motion detected (check motors/battery/encoders)"}

            rem_m = max(0.0, target_dist_m - dist_m)
            v_brake_cap = math.sqrt(max(0.0, 2.0 * self.BRAKE_DECEL_MPS2 * rem_m))
            if (
                dist_m >= target_dist_m
                or rem_m <= 0.02
                or v_brake_cap <= 0.07
                or (direction > 0 and arc_yaw_rad >= max_arc_yaw_rad)
            ):
                break
            if (now - t_start) > self.LEG_TIMEOUT_SEC:
                return {"ok": False, "error": f"{phase} leg timed out at {dist_m:.2f}m"}

            v_target = direction * min(speed_mps, max(0.10, v_brake_cap))
            is_accel = (abs(v_target) > abs(v_cmd)) and (v_target * v_cmd >= 0.0)
            max_dv = (self.RAMP_ACCEL_MPS2 if is_accel else self.BRAKE_DECEL_MPS2) * cmd_dt
            if v_target > v_cmd:
                v_cmd = min(v_target, v_cmd + max_dv)
            else:
                v_cmd = max(v_target, v_cmd - max_dv)

            self._send_cmd(f"V {v_cmd:.2f}\n".encode("utf-8"))

            if (
                is_fresh
                and v_signed >= min_steady_v
                and abs(v_signed - speed_mps) <= 0.25
                and dist_m >= steady_dist_min
                and rem_m >= steady_rem_min
                and slip_ratio <= 0.45
            ):
                steady_samples.append((gyro_z, v_signed, dt, wheels))

            self._sleep(self.CONTROL_DT_SEC)

        if self._stop_event.is_set():
            return {"ok": False, "error": "Stopped by user"}

        brake_res = self._active_brake_stop(direction, f"BRAKE_{phase}", dist_m)
        if not brake_res["ok"]:
            return brake_res

        total_dist_m = dist_m + float(brake_res["brake_dist_m"])
        if len(steady_samples) < 5:
            return {"ok": False, "error": f"Insufficient steady-state samples during {phase}"}

        filt = self._filter_steady_samples(steady_samples)
        if filt["dt_sum"] < 0.18 or filt["v_avg"] < self.MIN_STEADY_SPEED_MPS:
            return {"ok": False, "error": f"Insufficient steady-state cruise duration during {phase}"}

        return {
            "ok": True,
            "omega_avg": float(filt["omega_avg"]),
            "v_avg": float(filt["v_avg"]),
            "wheels": filt["wheels"],
            "dist_m": dist_m,
            "total_dist_m": total_dist_m,
            "speed_src": speed_src,
        }

    def _measure_pwm_turning_angle(
        self,
        side: str,
        pwm_us: float,
        center_us: float,
        est_steer_deg: float,
        arc_dist_m: float,
        cruise_speed: float,
        gyro_bias: float,
    ) -> Dict[str, Any]:
        """Measures true centerline turning angle at fixed pwm_us via fwd+bwd arc pair."""
        applied_us = self._apply_servo_pwm(pwm_us, est_steer_deg)
        self._sleep(self.POST_STEER_WAIT_SEC)

        fwd = self._drive_arc_leg(side, +1, applied_us, cruise_speed, arc_dist_m, gyro_bias)
        if not fwd["ok"]:
            return fwd

        bwd_target = _clamp(float(fwd["total_dist_m"]), 0.25, arc_dist_m * 1.40)
        bwd = self._drive_arc_leg(side, -1, applied_us, cruise_speed, bwd_target, gyro_bias)
        if not bwd["ok"]:
            return bwd

        v_fwd = max(0.15, float(fwd["v_avg"]))
        v_bwd = max(0.15, float(bwd["v_avg"]))
        omega_fwd = float(fwd["omega_avg"])
        omega_bwd = float(bwd["omega_avg"])

        # Exact unequal-speed gyro-bias cancellation
        kappa = (omega_fwd - omega_bwd) / (v_fwd + v_bwd)
        b_resid = (v_bwd * omega_fwd + v_fwd * omega_bwd) / (v_fwd + v_bwd)

        signed_angle_rad = math.atan(kappa * WHEELBASE)
        signed_angle_deg = math.degrees(signed_angle_rad)
        fwd_angle_deg = math.degrees(math.atan((omega_fwd / v_fwd) * WHEELBASE))
        bwd_angle_deg = math.degrees(math.atan((-omega_bwd / v_bwd) * WHEELBASE))

        expected_sign = +1.0 if side == "left" else -1.0
        angle_mag_deg = expected_sign * signed_angle_deg
        if angle_mag_deg < self.MIN_VALID_ANGLE_DEG:
            return {
                "ok": False,
                "error": (
                    f"{side.capitalize()} PWM ({applied_us:.1f} us) produced invalid turning angle "
                    f"{signed_angle_deg:+.2f}° (expected {'positive' if expected_sign > 0 else 'negative'} >= {self.MIN_VALID_ANGLE_DEG:.1f}°)"
                ),
            }

        turn_radius_m = (1.0 / abs(kappa)) if abs(kappa) > 1e-4 else 999.0

        # Optional encoder cross-checks (rear differential yaw & front outer/inner speed ratio)
        rear_enc_angle_deg = None
        front_speed_ratio = None
        fw = fwd.get("wheels")
        if fw is not None:
            v_fl, v_fr, v_rl, v_rr = fw
            v_r = 0.5 * (v_rl + v_rr)
            if abs(v_r) > 0.15:
                k_rear = ((v_rr - v_rl) / TRACK_REAR) / v_r
                rear_enc_angle_deg = round(abs(math.degrees(math.atan(k_rear * WHEELBASE))), 2)
            v_in, v_out = (abs(v_fl), abs(v_fr)) if side == "left" else (abs(v_fr), abs(v_fl))
            if v_in > 0.10:
                front_speed_ratio = round(v_out / v_in, 4)

        return {
            "ok": True,
            "side": side,
            "pwm_us": applied_us,
            "signed_angle_deg": round(signed_angle_deg, 2),
            "angle_deg": round(angle_mag_deg, 2),
            "fwd_angle_deg": round(expected_sign * fwd_angle_deg, 2),
            "bwd_angle_deg": round(expected_sign * bwd_angle_deg, 2),
            "turn_radius_m": round(turn_radius_m, 3),
            "resid_bias_rad_s": round(b_resid, 4),
            "v_fwd": round(v_fwd, 3),
            "v_bwd": round(v_bwd, 3),
            "speed_src": fwd.get("speed_src", "v_est"),
            "rear_enc_angle_deg": rear_enc_angle_deg,
            "front_speed_ratio": front_speed_ratio,
            "span_us": round(abs(applied_us - center_us), 1),
        }

    @classmethod
    def _compute_retune_step_us(
        cls,
        side: str,
        pwm_us: float,
        err_deg: float,
        us_per_deg_nom: float,
        prev_u: Optional[float],
        prev_e: Optional[float],
        u_lo: Optional[float],
        e_lo: Optional[float],
        u_hi: Optional[float],
        e_hi: Optional[float],
        w_lo: float,
        w_hi: float,
    ) -> Tuple[float, str]:
        """
        Safeguarded Illinois bracketed / secant / linear-gain root-finder on
        f(pwm_us) = measured_angle_mag_deg - target_angle_deg = 0.
        Note sign of df/dpwm:
          - Left side (pwm < center): decreasing pwm increases angle => df/dpwm < 0
          - Right side (pwm > center): increasing pwm increases angle => df/dpwm > 0
        """
        slope_sign = -1.0 if side == "left" else +1.0
        s_nom = slope_sign / max(2.0, abs(us_per_deg_nom))  # deg / us

        # Bracket condition: u_lo < u_hi with opposite signs of err_deg
        if (
            u_lo is not None
            and u_hi is not None
            and e_lo is not None
            and e_hi is not None
            and u_lo < u_hi
            and (e_lo * e_hi) < 0.0
        ):
            el = w_lo * e_lo
            eh = w_hi * e_hi
            frac = abs(el) / max(1e-9, abs(el) + abs(eh))
            frac = _clamp(frac, 0.15, 0.85)
            u_next = u_lo + frac * (u_hi - u_lo)
            step_us = u_next - pwm_us
            method = "bracket"
        elif prev_u is not None and prev_e is not None and abs(pwm_us - prev_u) >= 3.0:
            slope = (err_deg - prev_e) / (pwm_us - prev_u)
            if (slope * slope_sign) <= 0.20 * abs(s_nom):
                step_us = -0.85 * (err_deg / s_nom)
                method = "linear"
            else:
                mag_slope = _clamp(abs(slope), 0.35 * abs(s_nom), 2.5 * abs(s_nom))
                clamped_slope = slope_sign * mag_slope
                step_us = -0.85 * (err_deg / clamped_slope)
                method = "secant"
        else:
            step_us = -0.85 * (err_deg / s_nom)
            method = "linear"

        step_us = _clamp(step_us, -cls.MAX_STEP_US, cls.MAX_STEP_US)
        if abs(step_us) < 0.5:
            step_us = 0.5 if (-err_deg * slope_sign) > 0.0 else -0.5
        return step_us, method

    def _retune_single_side(
        self,
        side: str,
        initial_pwm_us: float,
        center_us: float,
        target_angle_deg: float,
        us_per_deg_nom: float,
        arc_dist_m: float,
        cruise_speed: float,
        gyro_bias: float,
        tol_deg: float,
        max_iters: int,
        history: List[Dict[str, Any]],
        iter_offset: int,
    ) -> Dict[str, Any]:
        pwm_us = round(initial_pwm_us, 1)
        min_bound = SERVO_HARD_MIN_US if side == "left" else (center_us + MIN_SIDE_SPAN_US)
        max_bound = (center_us - MIN_SIDE_SPAN_US) if side == "left" else SERVO_HARD_MAX_US
        slope_sign = -1.0 if side == "left" else +1.0

        prev_u: Optional[float] = None
        prev_e: Optional[float] = None
        u_lo: Optional[float] = None
        e_lo: Optional[float] = None
        u_hi: Optional[float] = None
        e_hi: Optional[float] = None
        w_lo = 1.0
        w_hi = 1.0
        last_side_tag: Optional[str] = None
        same_side_count = 0
        side_trials: List[Dict[str, Any]] = []

        for it in range(1, max_iters + 1):
            if self._stop_event.is_set():
                return {"ok": False, "error": "Stopped by user"}

            est_deg = (+target_angle_deg) if side == "left" else (-target_angle_deg)
            self._update_status(
                iteration=iter_offset + it,
                side=side,
                servo_min_us=pwm_us if side == "left" else self._status["servo_min_us"],
                servo_max_us=pwm_us if side == "right" else self._status["servo_max_us"],
            )

            meas = self._measure_pwm_turning_angle(
                side=side,
                pwm_us=pwm_us,
                center_us=center_us,
                est_steer_deg=est_deg,
                arc_dist_m=arc_dist_m,
                cruise_speed=cruise_speed,
                gyro_bias=gyro_bias,
            )
            if not meas["ok"]:
                return meas

            angle_deg = float(meas["angle_deg"])
            err_deg = angle_deg - target_angle_deg
            entry = {
                "iter": iter_offset + it,
                "side": side.upper(),
                "pwm_us": round(pwm_us, 1),
                "fwd_deg": meas["fwd_angle_deg"],
                "bwd_deg": meas["bwd_angle_deg"],
                "angle_deg": round(angle_deg, 2),
                "target_deg": round(target_angle_deg, 2),
                "err_deg": round(err_deg, 2),
                "turn_radius_m": meas["turn_radius_m"],
                "step_us": 0.0,
                "method": "converged",
            }
            side_trials.append({"entry": entry, "meas": meas})

            if abs(err_deg) <= tol_deg:
                history.append(entry)
                self._update_status(
                    history=history,
                    message=(
                        f"{side.capitalize()} locked at {pwm_us:.1f} us "
                        f"({angle_deg:.2f}° vs target {target_angle_deg:.2f}°)"
                    ),
                )
                return {
                    "ok": True,
                    "converged": True,
                    "pwm_us": pwm_us,
                    "meas": meas,
                }

            # Maintain ordered bracket u_lo < u_hi with opposite-signed error
            # For left (df/du < 0): err > 0 belongs on u_lo, err < 0 belongs on u_hi
            # For right (df/du > 0): err < 0 belongs on u_lo, err > 0 belongs on u_hi
            is_low_side = (err_deg > 0.0) if slope_sign < 0.0 else (err_deg < 0.0)
            if is_low_side:
                u_lo, e_lo = pwm_us, err_deg
                if u_hi is not None and u_lo >= u_hi:
                    u_hi, e_hi = None, None
                    w_lo, w_hi = 1.0, 1.0
                    last_side_tag, same_side_count = None, 0
                else:
                    same_side_count = (same_side_count + 1) if last_side_tag == "lo" else 1
                    last_side_tag = "lo"
                    w_lo = 1.0
                    if same_side_count >= 2:
                        w_hi *= 0.5
            else:
                u_hi, e_hi = pwm_us, err_deg
                if u_lo is not None and u_lo >= u_hi:
                    u_lo, e_lo = None, None
                    w_lo, w_hi = 1.0, 1.0
                    last_side_tag, same_side_count = None, 0
                else:
                    same_side_count = (same_side_count + 1) if last_side_tag == "hi" else 1
                    last_side_tag = "hi"
                    w_hi = 1.0
                    if same_side_count >= 2:
                        w_lo *= 0.5

            step_us, method = self._compute_retune_step_us(
                side=side,
                pwm_us=pwm_us,
                err_deg=err_deg,
                us_per_deg_nom=us_per_deg_nom,
                prev_u=prev_u,
                prev_e=prev_e,
                u_lo=u_lo,
                e_lo=e_lo,
                u_hi=u_hi,
                e_hi=e_hi,
                w_lo=w_lo,
                w_hi=w_hi,
            )
            next_pwm = round(_clamp(pwm_us + step_us, min_bound, max_bound), 1)
            applied_step = round(next_pwm - pwm_us, 1)
            entry["step_us"] = applied_step
            entry["method"] = method if abs(applied_step) >= 0.05 else "limit"
            history.append(entry)

            self._update_status(
                phase=f"RETUNE_{side.upper()}",
                history=history,
                message=(
                    f"{side.capitalize()} iter {it}/{max_iters} ({entry['method']}): "
                    f"{angle_deg:.2f}° vs {target_angle_deg:.2f}° -> {applied_step:+.1f} us ({next_pwm:.1f} us)"
                ),
            )

            if abs(applied_step) < 0.05:
                break

            prev_u = pwm_us
            prev_e = err_deg
            pwm_us = next_pwm

        best = min(side_trials, key=lambda t: abs(float(t["entry"]["err_deg"])))
        return {
            "ok": True,
            "converged": False,
            "pwm_us": float(best["entry"]["pwm_us"]),
            "meas": best["meas"],
        }

    def _run_worker(
        self,
        mode: str,
        initial_cal: Dict[str, Any],
        min_pwm_us: float,
        max_pwm_us: float,
        arc_dist_m: float,
        cruise_speed: float,
        inner_lock_deg: Optional[float],
        outer_lock_deg: Optional[float],
        tol_deg: float,
        max_iters: int,
    ) -> None:
        center_us = float(initial_cal["servo_center_us"])
        history: List[Dict[str, Any]] = []

        try:
            self._send_cmd(b"MOTORS\n")
            self._send_cmd(b"GYRO 0\n")
            self._send_cmd(b"TV 0\n")
            self._apply_servo_pwm(center_us, 0.0)
            self._sleep(self.POST_STEER_WAIT_SEC)

            bias_res = self._measure_static_gyro_bias()
            if not bias_res["ok"]:
                if not self._stop_event.is_set():
                    self._update_status(phase="ERROR", message=bias_res["error"])
                return
            gyro_bias = float(bias_res["bias"])
            self._update_status(gyro_bias_rad_s=round(gyro_bias, 4))

            if mode == "calibrate_endpoints":
                est_left_deg = _clamp(
                    (center_us - min_pwm_us) / max(2.0, float(initial_cal.get("us_per_deg_left", NOMINAL_US_PER_DEG))),
                    5.0,
                    55.0,
                )
                est_right_deg = _clamp(
                    (max_pwm_us - center_us) / max(2.0, float(initial_cal.get("us_per_deg_right", NOMINAL_US_PER_DEG))),
                    5.0,
                    55.0,
                )

                self._update_status(iteration=1, side="left")
                left_res = self._measure_pwm_turning_angle(
                    side="left",
                    pwm_us=min_pwm_us,
                    center_us=center_us,
                    est_steer_deg=+est_left_deg,
                    arc_dist_m=arc_dist_m,
                    cruise_speed=cruise_speed,
                    gyro_bias=gyro_bias,
                )
                if not left_res["ok"]:
                    if not self._stop_event.is_set():
                        self._update_status(phase="ERROR", message=left_res["error"])
                    return

                history.append(
                    {
                        "iter": 1,
                        "side": "LEFT",
                        "pwm_us": left_res["pwm_us"],
                        "fwd_deg": left_res["fwd_angle_deg"],
                        "bwd_deg": left_res["bwd_angle_deg"],
                        "angle_deg": left_res["angle_deg"],
                        "target_deg": None,
                        "err_deg": None,
                        "turn_radius_m": left_res["turn_radius_m"],
                        "rear_enc_deg": left_res["rear_enc_angle_deg"],
                        "front_ratio": left_res["front_speed_ratio"],
                        "step_us": 0.0,
                        "method": "measure",
                    }
                )
                self._update_status(
                    left_angle_deg=left_res["angle_deg"],
                    left_turn_radius_m=left_res["turn_radius_m"],
                    history=history,
                    message=(
                        f"Left ({left_res['pwm_us']:.1f} us) = {left_res['angle_deg']:.2f}° "
                        f"(R={left_res['turn_radius_m']:.2f}m). Measuring right..."
                    ),
                )

                self._update_status(iteration=2, side="right")
                right_res = self._measure_pwm_turning_angle(
                    side="right",
                    pwm_us=max_pwm_us,
                    center_us=center_us,
                    est_steer_deg=-est_right_deg,
                    arc_dist_m=arc_dist_m,
                    cruise_speed=cruise_speed,
                    gyro_bias=gyro_bias,
                )
                if not right_res["ok"]:
                    if not self._stop_event.is_set():
                        self._update_status(phase="ERROR", message=right_res["error"])
                    return

                history.append(
                    {
                        "iter": 2,
                        "side": "RIGHT",
                        "pwm_us": right_res["pwm_us"],
                        "fwd_deg": right_res["fwd_angle_deg"],
                        "bwd_deg": right_res["bwd_angle_deg"],
                        "angle_deg": right_res["angle_deg"],
                        "target_deg": None,
                        "err_deg": None,
                        "turn_radius_m": right_res["turn_radius_m"],
                        "rear_enc_deg": right_res["rear_enc_angle_deg"],
                        "front_ratio": right_res["front_speed_ratio"],
                        "step_us": 0.0,
                        "method": "measure",
                    }
                )

                l_deg = float(left_res["angle_deg"])
                r_deg = float(right_res["angle_deg"])
                eff_deg = min(l_deg, r_deg)
                mean_deg = 0.5 * (l_deg + r_deg)
                ack = compute_hybrid_ackermann(
                    center_angle_deg=mean_deg,
                    inner_lock_deg=inner_lock_deg,
                    outer_lock_deg=outer_lock_deg,
                )

                l_span = round(center_us - float(left_res["pwm_us"]), 1)
                r_span = round(float(right_res["pwm_us"]) - center_us, 1)
                new_cal = normalize_servo_calibration(
                    {
                        "servo_center_us": center_us,
                        "servo_min_us": left_res["pwm_us"],
                        "servo_max_us": right_res["pwm_us"],
                        "left_span_us": l_span,
                        "right_span_us": r_span,
                        "left_angle_deg": round(l_deg, 2),
                        "right_angle_deg": round(r_deg, 2),
                        "effective_max_steer_deg": round(eff_deg, 2),
                        "effective_max_steer_rad": round(math.radians(eff_deg), 6),
                        "us_per_deg_left": round(l_span / max(1.0, l_deg), 3),
                        "us_per_deg_right": round(r_span / max(1.0, r_deg), 3),
                        "ackermann_percent": ack["ackermann_percent"],
                        "ackermann_source": ack["ackermann_source"],
                        "inner_lock_deg": ack["inner_lock_deg"],
                        "outer_lock_deg": ack["outer_lock_deg"],
                        "inner_100_deg": ack["inner_100_deg"],
                        "outer_100_deg": ack["outer_100_deg"],
                        "left_turn_radius_m": left_res["turn_radius_m"],
                        "right_turn_radius_m": right_res["turn_radius_m"],
                        "calibrated": True,
                        "endpoints_verified_at_center": True,
                        "last_center_shift_us": 0.0,
                        "updated_at": round(time.time(), 2),
                    }
                )
                saved = self._save_calibration(new_cal)
                for cmd in build_esp_servo_cal_commands(saved, save_nvs=True):
                    self._send_cmd(cmd)
                    self._sleep(0.03)

                self._update_status(
                    phase="CALIBRATED",
                    side="",
                    servo_center_us=saved["servo_center_us"],
                    servo_min_us=saved["servo_min_us"],
                    servo_max_us=saved["servo_max_us"],
                    left_angle_deg=saved["left_angle_deg"],
                    right_angle_deg=saved["right_angle_deg"],
                    effective_max_steer_deg=saved["effective_max_steer_deg"],
                    ackermann_percent=saved["ackermann_percent"],
                    ackermann_source=saved["ackermann_source"],
                    inner_lock_deg=saved["inner_lock_deg"],
                    outer_lock_deg=saved["outer_lock_deg"],
                    left_turn_radius_m=saved["left_turn_radius_m"],
                    right_turn_radius_m=saved["right_turn_radius_m"],
                    calibrated=True,
                    endpoints_verified_at_center=True,
                    history=history,
                    message=(
                        f"Saved! L={saved['left_angle_deg']:.2f}° ({saved['servo_min_us']:.1f} us), "
                        f"R={saved['right_angle_deg']:.2f}° ({saved['servo_max_us']:.1f} us), "
                        f"Ackermann={saved['ackermann_percent']:.1f}% "
                        f"(In {saved['inner_lock_deg']:.1f}° / Out {saved['outer_lock_deg']:.1f}°)"
                    ),
                )
            else:
                # mode == "retarget_saved_angles"
                target_l = float(initial_cal["left_angle_deg"])
                target_r = float(initial_cal["right_angle_deg"])
                us_per_deg_l = float(initial_cal.get("us_per_deg_left", NOMINAL_US_PER_DEG))
                us_per_deg_r = float(initial_cal.get("us_per_deg_right", NOMINAL_US_PER_DEG))

                left_ret = self._retune_single_side(
                    side="left",
                    initial_pwm_us=min_pwm_us,
                    center_us=center_us,
                    target_angle_deg=target_l,
                    us_per_deg_nom=us_per_deg_l,
                    arc_dist_m=arc_dist_m,
                    cruise_speed=cruise_speed,
                    gyro_bias=gyro_bias,
                    tol_deg=tol_deg,
                    max_iters=max_iters,
                    history=history,
                    iter_offset=0,
                )
                if not left_ret["ok"]:
                    if not self._stop_event.is_set():
                        self._update_status(phase="ERROR", message=left_ret["error"])
                    return

                right_ret = self._retune_single_side(
                    side="right",
                    initial_pwm_us=max_pwm_us,
                    center_us=center_us,
                    target_angle_deg=target_r,
                    us_per_deg_nom=us_per_deg_r,
                    arc_dist_m=arc_dist_m,
                    cruise_speed=cruise_speed,
                    gyro_bias=gyro_bias,
                    tol_deg=tol_deg,
                    max_iters=max_iters,
                    history=history,
                    iter_offset=max_iters,
                )
                if not right_ret["ok"]:
                    if not self._stop_event.is_set():
                        self._update_status(phase="ERROR", message=right_ret["error"])
                    return

                new_min = round(float(left_ret["pwm_us"]), 1)
                new_max = round(float(right_ret["pwm_us"]), 1)
                l_span = round(center_us - new_min, 1)
                r_span = round(new_max - center_us, 1)
                meas_l = float(left_ret["meas"]["angle_deg"])
                meas_r = float(right_ret["meas"]["angle_deg"])

                updated_cal = dict(initial_cal)
                updated_cal.update(
                    {
                        "servo_center_us": center_us,
                        "servo_min_us": new_min,
                        "servo_max_us": new_max,
                        "left_span_us": l_span,
                        "right_span_us": r_span,
                        "us_per_deg_left": round(l_span / max(1.0, meas_l), 3),
                        "us_per_deg_right": round(r_span / max(1.0, meas_r), 3),
                        "left_turn_radius_m": left_ret["meas"]["turn_radius_m"],
                        "right_turn_radius_m": right_ret["meas"]["turn_radius_m"],
                        "calibrated": True,
                        "endpoints_verified_at_center": True,
                        "updated_at": round(time.time(), 2),
                    }
                )
                saved = self._save_calibration(normalize_servo_calibration(updated_cal))
                for cmd in build_esp_servo_cal_commands(saved, save_nvs=True):
                    self._send_cmd(cmd)
                    self._sleep(0.03)

                both_ok = bool(left_ret["converged"] and right_ret["converged"])
                final_phase = "RETUNED" if both_ok else "DONE_BEST"
                self._update_status(
                    phase=final_phase,
                    side="",
                    servo_center_us=saved["servo_center_us"],
                    servo_min_us=saved["servo_min_us"],
                    servo_max_us=saved["servo_max_us"],
                    left_angle_deg=saved["left_angle_deg"],
                    right_angle_deg=saved["right_angle_deg"],
                    effective_max_steer_deg=saved["effective_max_steer_deg"],
                    ackermann_percent=saved["ackermann_percent"],
                    left_turn_radius_m=saved["left_turn_radius_m"],
                    right_turn_radius_m=saved["right_turn_radius_m"],
                    calibrated=True,
                    endpoints_verified_at_center=True,
                    history=history,
                    message=(
                        f"Endpoints re-tuned to saved angles! "
                        f"Min={new_min:.1f} us ({meas_l:.2f}°/{target_l:.2f}° L), "
                        f"Max={new_max:.1f} us ({meas_r:.2f}°/{target_r:.2f}° R)"
                    ),
                )
        except Exception as exc:
            self._update_status(phase="ERROR", message=f"Steering calibration error: {exc}")
        finally:
            try:
                if not self._stop_event.is_set() and abs(self._read_speed_est(self._get_telemetry() or {})) > 0.05:
                    self._send_cmd(b"BRAKE\n")
                    last_brake_tx = self._now()
                    t_wait = last_brake_tx + 0.35
                    while self._now() < t_wait and not self._stop_event.is_set():
                        if abs(self._read_speed_est(self._get_telemetry() or {})) <= 0.05:
                            break
                        now_w = self._now()
                        if (now_w - last_brake_tx) >= 0.10:
                            self._send_cmd(b"BRAKE\n")
                            last_brake_tx = now_w
                        self._sleep(0.02)
            except Exception:
                pass
            cur_cal = normalize_servo_calibration(self._get_calibration())
            restore_trim = _clamp(cur_cal["servo_center_us"] - BASE_SERVO_NEUTRAL_US, -500.0, 500.0)
            self._send_cmd(b"V 0.0\n")
            self._send_cmd(f"TRIM {restore_trim:.1f}\n".encode("utf-8"))
            self._send_cmd(b"GYRO 1\n")
            self._send_cmd(b"TV 1\n")
            self._send_cmd(b"RESET\n")
            self._update_status(running=False)
