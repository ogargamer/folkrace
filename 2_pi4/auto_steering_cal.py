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
       - Ackermann %: measured only when the user enters BOTH inner and outer
         wheel lock angles; otherwise the current value is kept (estimating it
         from the gyro angle alone is too ill-conditioned to be useful).
       - Saves min/center/max PWM (= physical locks), left/right angles, spans,
         and Ackermann % to servo_trim.json. The ESP32 gets command endpoints
         where both sides reach the LOWER of the two lock angles, so equal
         +/- steering commands give equal angles.

    2. Horn re-seat: Auto Center shifts min/max PWM by delta_center (exact,
       since the horn offset is a constant PWM offset and the steering stops
       don't move). Endpoints that would pass 500/2500 us are clamped, that
       side's angle is reduced, and a warning is stored.

    3. Re-tune Saved Angles Mode ("retarget_saved_angles"), optional check:
       - Bracketed Illinois / secant / linear-gain root-finder on min_pwm_us
         and max_pwm_us toward the saved angles, bounded so it only ever moves
         from the saved (shifted) limits TOWARD center, never into the stops.
         If a side can't reach its target, the measured angle is saved.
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
    WHEELBASE = 0.131049
    TRACK_REAR = 0.1130
    TRACK_FRONT = 0.0990
    TRACK_KINGPIN = 0.0680
    WHEEL_RADIUS = 0.0275
    MOTOR_DIR = 1.0
    ACKERMANN_PERCENT = 0.30
    MAX_SERVO_RAD = 0.610865
    MAX_STEERING_RAD = 0.562285
    SERVO_PULSE_NEUTRAL_US = 1510.0
    SERVO_PULSE_MIN_US = 1239.0
    SERVO_PULSE_MAX_US = 1781.0

try:
    from brain.vehicle_params import STEERING_LINKAGE_LEFT, STEERING_LINKAGE_RIGHT
except Exception:
    STEERING_LINKAGE_LEFT = ()
    STEERING_LINKAGE_RIGHT = ()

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


# =============================================================================
# Steering linkage curve (CAD): servo travel -> centerline steering angle
# =============================================================================
ESP_CURVE_MAX_KNOTS = 6  # interior knots per side the ESP32 firmware stores
_LINEAR_SHAPE: Tuple[Tuple[float, float], ...] = ((0.0, 0.0), (1.0, 1.0))


def fit_centerline_angle(
    inner_deg: float,
    outer_deg: float,
    wheelbase_m: float = WHEELBASE,
    track_kingpin_m: float = TRACK_KINGPIN,
) -> Tuple[float, float]:
    """
    Fits a measured inner/outer wheel pair to the ESP32 steering model
    (inner = d + p*(inner_100(d) - d), outer = d + p*(outer_100(d) - d)).
    Returns (centerline_deg d, Ackermann percent 100*p).
    """
    i, o = abs(float(inner_deg)), abs(float(outer_deg))
    if i - o < 1e-6:
        return 0.5 * (i + o), 0.0
    lo, hi = o, i
    d = 0.5 * (lo + hi)
    p = 0.0
    for _ in range(80):
        d = 0.5 * (lo + hi)
        in100, out100 = (math.degrees(x) for x in compute_ackermann_100_angles(math.radians(d), wheelbase_m, track_kingpin_m))
        p = (i - o) / max(1e-9, in100 - out100)
        if d + p * (in100 - d) > i:
            hi = d
        else:
            lo = d
    return d, 100.0 * p


def build_linkage_shape(rows: Any) -> Tuple[Tuple[float, float], ...]:
    """
    CAD rows (servo_deg, inner_deg, outer_deg), last row = steering stop ->
    normalized knots (servo_travel_frac, angle_frac) from (0,0) to (1,1).
    Falls back to a straight line if the table is missing or not monotonic.
    """
    try:
        pts = sorted((abs(float(r[0])), fit_centerline_angle(float(r[1]), float(r[2]))[0]) for r in rows)
    except Exception:
        return _LINEAR_SHAPE
    if not pts or pts[-1][0] <= 0.0 or pts[-1][1] <= 0.0:
        return _LINEAR_SHAPE
    lock_s, lock_a = pts[-1]
    knots = [(0.0, 0.0)] + [(s / lock_s, a / lock_a) for s, a in pts]
    for (s0, a0), (s1, a1) in zip(knots, knots[1:]):
        if s1 <= s0 + 1e-6 or a1 <= a0 + 1e-6:
            return _LINEAR_SHAPE
    return tuple(knots)


LINKAGE_SHAPE: Dict[str, Tuple[Tuple[float, float], ...]] = {
    "left": build_linkage_shape(STEERING_LINKAGE_LEFT),
    "right": build_linkage_shape(STEERING_LINKAGE_RIGHT),
}
LINKAGE_SOURCE = "cad" if any(len(v) > 2 for v in LINKAGE_SHAPE.values()) else "linear"


def _interp(knots: Tuple[Tuple[float, float], ...], x: float, inverse: bool) -> float:
    xi, yi = (1, 0) if inverse else (0, 1)
    x = _clamp(x, 0.0, 1.0)
    for k0, k1 in zip(knots, knots[1:]):
        if x <= k1[xi]:
            t = (x - k0[xi]) / max(1e-9, k1[xi] - k0[xi])
            return k0[yi] + t * (k1[yi] - k0[yi])
    return 1.0


def linkage_angle_frac(side: str, travel_frac: float) -> float:
    """Fraction of the lock angle reached at this fraction of lock servo travel."""
    return _interp(LINKAGE_SHAPE.get(side, _LINEAR_SHAPE), travel_frac, inverse=False)


def linkage_travel_frac(side: str, angle_frac: float) -> float:
    """Fraction of lock servo travel needed for this fraction of the lock angle."""
    return _interp(LINKAGE_SHAPE.get(side, _LINEAR_SHAPE), angle_frac, inverse=True)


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


def compute_command_endpoints(
    center_us: float,
    min_us: float,
    max_us: float,
    left_deg: float,
    right_deg: float,
    lock_left: Optional[Tuple[float, float]] = None,
    lock_right: Optional[Tuple[float, float]] = None,
) -> Tuple[float, float]:
    """
    Returns the (min, max) PWM the ESP32 should treat as full steering command.

    The ESP32 scales commands by a single symmetric max_steer = min(left_deg,
    right_deg). Sending the physical lock PWM of the wider side would make that
    side over-steer, so its span is shortened to the PWM that produces the lower
    angle, found through the CAD linkage curve. lock_left / lock_right are the
    physical (lock_span_us, lock_angle_deg); they default to the usable ones.
    """
    eff_deg = min(left_deg, right_deg)
    out = []
    for side, span, deg, lock in (
        ("left", float(center_us) - float(min_us), left_deg, lock_left),
        ("right", float(max_us) - float(center_us), right_deg, lock_right),
    ):
        lock_span, lock_deg = lock if lock is not None else (span, deg)
        travel = linkage_travel_frac(side, eff_deg / max(1e-3, lock_deg))
        out.append(_clamp(travel * lock_span, MIN_SIDE_SPAN_US, max(MIN_SIDE_SPAN_US, span)))
    return round(float(center_us) - out[0], 1), round(float(center_us) + out[1], 1)


def compute_esp_curve(
    side: str,
    eff_deg: float,
    cmd_span_us: float,
    lock_span_us: float,
    lock_deg: float,
) -> List[List[float]]:
    """
    Interior knots [[n, s], ...] for the ESP32's per-side steering curve, where
    n = commanded angle / max_steer and s = fraction of the command span. The
    CAD linkage knots are mapped straight across, so the ESP32's piecewise-linear
    interpolation reproduces the CAD curve exactly. Empty list = straight line.
    """
    knots: List[List[float]] = []
    prev_n = prev_s = 0.0
    shape = LINKAGE_SHAPE.get(side, _LINEAR_SHAPE)
    if len(shape) > ESP_CURVE_MAX_KNOTS + 2:
        # Too many CAD rows for the ESP32: resample evenly in n
        pts = []
        for k in range(1, ESP_CURVE_MAX_KNOTS + 1):
            n = k / (ESP_CURVE_MAX_KNOTS + 1)
            pts.append((linkage_travel_frac(side, n * eff_deg / max(1e-3, lock_deg)), n * eff_deg / max(1e-3, lock_deg)))
    else:
        pts = list(shape[1:-1])
    for travel, angle in pts:
        n = angle * lock_deg / max(1e-3, eff_deg)
        s = travel * lock_span_us / max(1e-3, cmd_span_us)
        if not (prev_n + 0.01 < n < 0.99 and prev_s + 0.005 < s < 0.995):
            continue
        knots.append([round(n, 4), round(s, 4)])
        prev_n, prev_s = n, s
    return knots


def ackermann_lock_angles(center_angle_deg: float, ackermann_pct: float) -> Dict[str, float]:
    """Inner/outer knuckle angles (deg) the ESP32 model assumes for a given centerline angle and Ackermann %."""
    delta_deg = abs(float(center_angle_deg))
    in_100_rad, out_100_rad = compute_ackermann_100_angles(math.radians(delta_deg))
    in_100_deg = math.degrees(in_100_rad)
    out_100_deg = math.degrees(out_100_rad)
    p = _clamp(ackermann_pct, 0.0, 150.0) / 100.0
    return {
        "inner_lock_deg": round(delta_deg + p * (in_100_deg - delta_deg), 2),
        "outer_lock_deg": round(delta_deg + p * (out_100_deg - delta_deg), 2),
        "inner_100_deg": round(in_100_deg, 2),
        "outer_100_deg": round(out_100_deg, 2),
    }


def _turn_radius_m(angle_deg: float) -> float:
    t = math.tan(math.radians(abs(float(angle_deg))))
    return round(WHEELBASE / t, 3) if t > 1e-4 else 999.0


# Steering-cal form fields the user types in the GUI; persisted in servo_trim.json
# so they survive reloads / server restarts (None = blank input).
UI_PARAM_DEFAULTS: Dict[str, Optional[float]] = {
    "ui_arc_distance_m": 0.55,
    "ui_cruise_speed": 0.40,
    "ui_inner_lock_deg": None,
    "ui_outer_lock_deg": None,
}
UI_PARAM_LIMITS: Dict[str, Tuple[float, float]] = {
    "ui_arc_distance_m": (0.35, 1.50),
    "ui_cruise_speed": (0.25, 0.75),
    "ui_inner_lock_deg": (5.0, 65.0),
    "ui_outer_lock_deg": (5.0, 65.0),
}
# Fields owned by the GUI form rather than a calibration run
PERSISTENT_UI_KEYS = tuple(UI_PARAM_DEFAULTS.keys()) + ("endpoint_source",)


def _norm_ui_param(key: str, val: Any) -> Optional[float]:
    if val is None or (isinstance(val, str) and val.strip() == ""):
        return None
    try:
        fval = float(val)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(fval):
        return None
    lo, hi = UI_PARAM_LIMITS[key]
    return round(_clamp(fval, lo, hi), 2)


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
    ack_info = ackermann_lock_angles(NOMINAL_MAX_STEER_DEG, float(ACKERMANN_PERCENT) * 100.0)
    r_min = _turn_radius_m(NOMINAL_MAX_STEER_DEG)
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
        "cmd_min_us": min_u,
        "cmd_max_us": max_u,
        "lock_left_span_us": round(ctr - min_u, 1),
        "lock_right_span_us": round(max_u - ctr, 1),
        "lock_left_angle_deg": round(NOMINAL_MAX_STEER_DEG, 2),
        "lock_right_angle_deg": round(NOMINAL_MAX_STEER_DEG, 2),
        "endpoint_warning": "",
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
        "endpoint_source": "default",
        **UI_PARAM_DEFAULTS,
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
    # Symmetric steering limit = the lower of the two measured lock angles.
    eff_deg = min(l_deg, r_deg)

    # Physical lock (span from center + angle) as measured/tested. The usable
    # endpoints can be shorter if a center shift pushed them into 500/2500 us.
    def _lock(side: str, span: float, deg: float) -> Tuple[float, float]:
        raw_span = raw.get(f"lock_{side}_span_us")
        if raw_span is None or float(raw_span) <= span + 0.05:
            # Not clamped: the usable endpoint IS the physical lock
            return round(span, 1), round(deg, 2)
        raw_deg = _clamp(float(raw.get(f"lock_{side}_angle_deg", deg)), 3.0, 65.0)
        return round(float(raw_span), 1), round(max(deg, raw_deg), 2)

    lock_l_span, lock_l_deg = _lock("left", l_span, l_deg)
    lock_r_span, lock_r_deg = _lock("right", r_span, r_deg)

    cmd_min_u, cmd_max_u = compute_command_endpoints(
        ctr, min_u, max_u, l_deg, r_deg, (lock_l_span, lock_l_deg), (lock_r_span, lock_r_deg)
    )
    esp_curve_l = compute_esp_curve("left", eff_deg, ctr - cmd_min_u, lock_l_span, lock_l_deg)
    esp_curve_r = compute_esp_curve("right", eff_deg, cmd_max_u - ctr, lock_r_span, lock_r_deg)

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
            "cmd_min_us": cmd_min_u,
            "cmd_max_us": cmd_max_u,
            "esp_curve_left": esp_curve_l,
            "esp_curve_right": esp_curve_r,
            "linkage_curve": LINKAGE_SOURCE,
            "lock_left_span_us": lock_l_span,
            "lock_right_span_us": lock_r_span,
            "lock_left_angle_deg": lock_l_deg,
            "lock_right_angle_deg": lock_r_deg,
            "endpoint_warning": str(raw.get("endpoint_warning", "") or ""),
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
            "endpoint_source": str(
                raw.get("endpoint_source") or ("measured" if raw.get("calibrated") else "default")
            ),
        }
    )
    for key, default in UI_PARAM_DEFAULTS.items():
        val = _norm_ui_param(key, raw[key]) if key in raw else default
        out[key] = default if (val is None and default is not None) else val
    return out


def apply_manual_steering_params(
    cal: Dict[str, Any],
    min_pwm_us: Optional[float] = None,
    max_pwm_us: Optional[float] = None,
    inner_lock_deg: Optional[float] = None,
    outer_lock_deg: Optional[float] = None,
    arc_distance_m: Optional[float] = None,
    cruise_speed: Optional[float] = None,
) -> Dict[str, Any]:
    """
    Applies hand-typed steering-cal form values (GUI "Sync Config") to the saved
    calibration. A changed Min/Max PWM becomes the new physical lock on that side;
    its turning angle is estimated from the previous lock through the linkage
    curve (marked endpoint_source="manual" until a calibration run measures it).
    Inner/Outer lock set the Ackermann % the same way a calibration run does.
    Arc distance / speed / lock inputs are stored so the form reloads them.
    """
    cur = normalize_servo_calibration(cal)
    ctr = float(cur["servo_center_us"])
    updated = dict(cur)
    endpoints_changed = False

    for side, req in (("left", min_pwm_us), ("right", max_pwm_us)):
        if req is None:
            continue
        req_f = float(req)
        if not math.isfinite(req_f):
            continue
        if side == "left":
            end = round(_clamp(req_f, SERVO_HARD_MIN_US, ctr - MIN_SIDE_SPAN_US), 1)
            if abs(end - float(cur["servo_min_us"])) < 0.05:
                continue
            span = ctr - end
        else:
            end = round(_clamp(req_f, ctr + MIN_SIDE_SPAN_US, SERVO_HARD_MAX_US), 1)
            if abs(end - float(cur["servo_max_us"])) < 0.05:
                continue
            span = end - ctr
        lock_span = max(MIN_SIDE_SPAN_US, float(cur[f"lock_{side}_span_us"]))
        lock_deg = float(cur[f"lock_{side}_angle_deg"])
        ratio = span / lock_span
        if ratio <= 1.0:
            deg = lock_deg * linkage_angle_frac(side, ratio)
        else:
            # Past the previous lock: linear extrapolation at the lock's mean slope
            deg = lock_deg * ratio
        deg = round(_clamp(deg, 3.0, 65.0), 2)
        updated["servo_min_us" if side == "left" else "servo_max_us"] = end
        updated[f"{side}_span_us"] = round(span, 1)
        updated[f"{side}_angle_deg"] = deg
        updated[f"lock_{side}_span_us"] = round(span, 1)
        updated[f"lock_{side}_angle_deg"] = deg
        updated[f"us_per_deg_{side}"] = round(span / max(1.0, deg), 3)
        updated[f"{side}_turn_radius_m"] = _turn_radius_m(deg)
        endpoints_changed = True

    if endpoints_changed:
        updated["endpoint_warning"] = ""
        updated["endpoint_source"] = "manual"
        updated["endpoints_verified_at_center"] = False
        updated["calibrated"] = False

    in_v = _norm_ui_param("ui_inner_lock_deg", inner_lock_deg)
    out_v = _norm_ui_param("ui_outer_lock_deg", outer_lock_deg)
    eff_deg = min(float(updated["left_angle_deg"]), float(updated["right_angle_deg"]))
    if in_v is not None and out_v is not None:
        if in_v <= out_v:
            raise ValueError(f"Inner lock ({in_v:.1f}°) must be larger than outer lock ({out_v:.1f}°)")
        ack = compute_hybrid_ackermann(eff_deg, inner_lock_deg=in_v, outer_lock_deg=out_v)
    elif in_v is not None or out_v is not None:
        raise ValueError("Fill in BOTH Inner and Outer Lock to set Ackermann %, or leave both blank")
    else:
        kept_pct = float(updated["ackermann_percent"])
        ack = ackermann_lock_angles(eff_deg, kept_pct)
        ack["ackermann_percent"] = round(kept_pct, 1)
        ack["ackermann_source"] = str(updated.get("ackermann_source", "vehicle_config_default"))
    for key in ("ackermann_percent", "ackermann_source", "inner_lock_deg", "outer_lock_deg",
                "inner_100_deg", "outer_100_deg"):
        updated[key] = ack[key]

    updated["ui_inner_lock_deg"] = in_v
    updated["ui_outer_lock_deg"] = out_v
    if arc_distance_m is not None:
        updated["ui_arc_distance_m"] = _norm_ui_param("ui_arc_distance_m", arc_distance_m) or cur["ui_arc_distance_m"]
    if cruise_speed is not None:
        updated["ui_cruise_speed"] = _norm_ui_param("ui_cruise_speed", cruise_speed) or cur["ui_cruise_speed"]
    updated["updated_at"] = round(time.time(), 2)
    return normalize_servo_calibration(updated)


def shift_calibration_for_new_center(
    cal: Dict[str, Any],
    new_center_us: float,
) -> Tuple[Dict[str, Any], float]:
    """
    Horn re-seat compensation. Re-seating the horn on the spline rotates it by a
    fixed angle, i.e. a constant PWM offset, while the steering stops stay put.
    So both physical lock PWMs move by exactly delta_center = new - old center.

    Each endpoint is rebuilt from the saved physical lock span. If it would land
    past the servo's 500/2500 us range it is clamped there, that side's usable
    angle is reduced in proportion, and a warning is stored in
    "endpoint_warning". The physical lock is kept, so moving the horn back
    restores the full angle. Returns (updated_cal, delta_us).
    """
    cur = normalize_servo_calibration(cal)
    old_center = float(cur["servo_center_us"])
    req_center = float(new_center_us)
    new_center = round(
        _clamp(req_center, SERVO_HARD_MIN_US + MIN_SIDE_SPAN_US, SERVO_HARD_MAX_US - MIN_SIDE_SPAN_US),
        1,
    )
    delta_us = round(new_center - old_center, 1)
    warnings: List[str] = []
    if abs(new_center - req_center) >= 0.05:
        warnings.append(
            f"Requested center {req_center:.1f} us is outside the servo's "
            f"{SERVO_HARD_MIN_US:.0f}-{SERVO_HARD_MAX_US:.0f} us range; clamped to {new_center:.1f} us."
        )
    if abs(new_center - BASE_SERVO_NEUTRAL_US) > 500.0:
        warnings.append(
            f"Center {new_center:.1f} us is more than 500 us from the {BASE_SERVO_NEUTRAL_US:.0f} us "
            f"firmware neutral; the ESP32 trim is limited to +/-500 us. Re-seat the servo horn."
        )

    updated = dict(cur)
    for side in ("left", "right"):
        lock_span = max(MIN_SIDE_SPAN_US, float(cur[f"lock_{side}_span_us"]))
        lock_deg = float(cur[f"lock_{side}_angle_deg"])
        if side == "left":
            wanted = new_center - lock_span
            end = round(min(max(wanted, SERVO_HARD_MIN_US), new_center - MIN_SIDE_SPAN_US), 1)
            span = new_center - end
            limit_us = SERVO_HARD_MIN_US
        else:
            wanted = new_center + lock_span
            end = round(max(min(wanted, SERVO_HARD_MAX_US), new_center + MIN_SIDE_SPAN_US), 1)
            span = end - new_center
            limit_us = SERVO_HARD_MAX_US
        deg = lock_deg
        if span < lock_span - 0.05:
            deg = lock_deg * linkage_angle_frac(side, span / lock_span)
            warnings.append(
                f"{side.capitalize()} lock needs {wanted:.1f} us, past the servo's {limit_us:.0f} us limit: "
                f"clamped to {end:.1f} us, {side} angle reduced {lock_deg:.1f}° -> {deg:.1f}°. "
                f"Re-seat the servo horn one spline tooth closer to center to get the full angle back."
            )
            updated[f"{side}_turn_radius_m"] = _turn_radius_m(deg)
        elif abs(deg - float(cur[f"{side}_angle_deg"])) >= 0.005:
            updated[f"{side}_turn_radius_m"] = _turn_radius_m(deg)
        updated["servo_min_us" if side == "left" else "servo_max_us"] = end
        updated[f"{side}_span_us"] = round(span, 1)
        updated[f"{side}_angle_deg"] = round(deg, 2)
        updated[f"lock_{side}_span_us"] = round(lock_span, 1)
        updated[f"lock_{side}_angle_deg"] = round(lock_deg, 2)

    updated["servo_center_us"] = new_center
    updated["endpoint_warning"] = " ".join(warnings)
    updated["last_center_shift_us"] = delta_us
    if cur["calibrated"] and abs(delta_us) >= 0.5:
        updated["endpoints_verified_at_center"] = False
    updated["updated_at"] = round(time.time(), 2)
    # Re-derive cmd_min_us / cmd_max_us from the shifted endpoints
    return normalize_servo_calibration(updated), delta_us


def build_esp_servo_cal_commands(cal: Dict[str, Any], save_nvs: bool = True) -> List[bytes]:
    """
    Builds backward-compatible ESP32 command sequence:
      - TRIM / TRIM_SAVE / TRIM_GET (supported by all firmware versions)
      - SERVO_CAL / SERVO_CAL_SAVE / SERVO_CAL_GET (supported by runtime-cal firmware)
    """
    c = normalize_servo_calibration(cal)
    trim_offset = _clamp(c["servo_center_us"] - BASE_SERVO_NEUTRAL_US, -500.0, 500.0)
    # Send the command endpoints (both sides map to effective_max_steer_deg),
    # not the physical lock PWMs, so equal +/- commands give equal angles.
    cmds = [
        f"TRIM {trim_offset:.1f}\n".encode("utf-8"),
        (
            f"SERVO_CAL {c['cmd_min_us']:.1f} {c['servo_center_us']:.1f} "
            f"{c['cmd_max_us']:.1f} {c['effective_max_steer_deg']:.2f} "
            f"{c['ackermann_percent']:.1f}\n"
        ).encode("utf-8"),
        # Per-side linkage curve: SERVO_CURVE <kL> (n s)*kL <kR> (n s)*kR
        # (n = steer / max_steer, s = fraction of command span; k = 0 -> straight line)
        (
            "SERVO_CURVE "
            + " ".join(
                [str(len(c["esp_curve_left"]))]
                + [f"{n:.4f} {s:.4f}" for n, s in c["esp_curve_left"]]
                + [str(len(c["esp_curve_right"]))]
                + [f"{n:.4f} {s:.4f}" for n, s in c["esp_curve_right"]]
            )
            + "\n"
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

    MIN_FRONT_TOF_M = 0.15
    MIN_SIDE_TOF_M = 0.16

    # SERVO_CAL on the ESP32 only accepts max_steer_deg in this range
    ESP_MIN_STEER_DEG = 10.0
    ESP_MAX_STEER_DEG = 60.0
    PRAW_CONFIRM_TIMEOUT_SEC = 0.6

    # Post-save verification: drive the ESP32's own full-lock steering command
    # (A 0 / A 180 -> saved command endpoints via SERVO_CAL), not a raw PWM, and
    # check both sides reach effective_max_steer_deg.
    VERIFY_ENABLED = True
    VERIFY_TOL_DEG = 1.5
    VERIFY_PULSE_TOL_US = 3.0
    VERIFY_PULSE_WAIT_SEC = 0.40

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
            "verified": None,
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
            stop_dist = self.MIN_FRONT_TOF_M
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
            req_clearance = 0.15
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
            if (in_deg is None) != (out_deg is None):
                return {
                    "started": False,
                    "error": (
                        "Enter both inner and outer wheel lock angles to measure Ackermann %, "
                        f"or leave both blank to keep the current {cal['ackermann_percent']:.1f}%"
                    ),
                }

            if mode_clean == "retarget_saved_angles":
                # Never search outward past the saved (shifted) physical limits.
                min_u = max(min_u, float(cal["servo_min_us"]))
                max_u = min(max_u, float(cal["servo_max_us"]))

            telem = self._get_telemetry() or {}
            err = self._preflight_check(telem, arc_dist, min_u, center_us, max_u)
            if err:
                return {"started": False, "error": err}

            self._tof_required = bool(telem.get("mcu_tof_connected"))
            self._stop_event.clear()

            if mode_clean == "calibrate_endpoints":
                total_steps = 4 if (self.VERIFY_ENABLED and self._use_praw()) else 2
            else:
                total_steps = 2 * max_iters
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
                    "verified": None,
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

    @staticmethod
    def _retune_note(ret: Dict[str, Any], meas_deg: float, target_deg: float) -> str:
        if ret.get("converged"):
            return ""
        if ret.get("at_limit") and meas_deg < target_deg:
            return f", held at tested limit - lock is {target_deg - meas_deg:.2f}° short, saved {meas_deg:.2f}°"
        return f", not converged - saved measured {meas_deg:.2f}°"

    def _esp_angle_range_error(self, eff_deg: float) -> Optional[str]:
        if self.ESP_MIN_STEER_DEG <= eff_deg <= self.ESP_MAX_STEER_DEG:
            return None
        return (
            f"lower lock angle {eff_deg:.1f}° is outside the {self.ESP_MIN_STEER_DEG:.0f}-"
            f"{self.ESP_MAX_STEER_DEG:.0f}° range the ESP32 accepts (it would keep its old max steer). "
            f"Check the min/max PWM values."
        )

    def _confirm_praw_support(self) -> None:
        """
        The A+TRIM fallback assumes old firmware's compile-time spans, which is
        wrong on current firmware. If PRAW support isn't confirmed yet (e.g. the
        SERVO_CAL_GET reply at connect was missed), ask again and wait briefly
        before falling back.
        """
        if self._supports_praw is None or self._use_praw():
            return
        self._send_cmd(b"SERVO_CAL_GET\n")
        t_end = self._now() + self.PRAW_CONFIRM_TIMEOUT_SEC
        while self._now() < t_end and not self._stop_event.is_set():
            if self._use_praw():
                return
            self._sleep(0.03)
        self._update_status(message="ESP32 did not confirm PRAW support - using legacy A+TRIM servo commands")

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

    def _apply_esp_full_lock(self, side: str, expected_us: float) -> float:
        """
        Commands full lock through the ESP32's normal steering mapping (dial A 0 =
        full left, A 180 = full right) and returns the servo pulse the ESP32 reports.
        """
        self._send_cmd(b"A 0.0\n" if side == "left" else b"A 180.0\n")
        self._sleep(self.POST_STEER_WAIT_SEC)
        t_end = self._now() + self.VERIFY_PULSE_WAIT_SEC
        reported: Optional[float] = None
        while not self._stop_event.is_set():
            pkt = self._get_telemetry() or {}
            val = pkt.get("servo_pulse_us")
            if val is not None:
                reported = float(val)
                if abs(reported - expected_us) <= self.VERIFY_PULSE_TOL_US:
                    break
            if self._now() >= t_end:
                break
            self._sleep(0.03)
        return round(reported, 1) if reported is not None else round(expected_us, 1)

    def _verify_saved_endpoints(
        self,
        saved: Dict[str, Any],
        center_us: float,
        arc_dist_m: float,
        cruise_speed: float,
        gyro_bias: float,
        history: List[Dict[str, Any]],
        step_offset: int,
    ) -> Dict[str, Any]:
        """
        Re-drives both sides through the ESP32 full-lock command and checks the
        emitted pulse and measured angle against the saved calibration.
        Returns {"ok": bool, "errors": [...], "max_err_deg": float}.
        """
        target_deg = float(saved["effective_max_steer_deg"])
        errors: List[str] = []
        max_err = 0.0
        for i, side in enumerate(("left", "right")):
            expected_us = float(saved["cmd_min_us"] if side == "left" else saved["cmd_max_us"])
            self._update_status(
                phase="VERIFY",
                side=side,
                iteration=step_offset + i + 1,
                message=f"Verifying {side} full-lock command ({expected_us:.1f} us -> {target_deg:.1f}°)...",
            )
            res = self._measure_pwm_turning_angle(
                side=side,
                pwm_us=expected_us,
                center_us=center_us,
                est_steer_deg=target_deg if side == "left" else -target_deg,
                arc_dist_m=arc_dist_m,
                cruise_speed=cruise_speed,
                gyro_bias=gyro_bias,
                apply_fn=lambda s=side, e=expected_us: self._apply_esp_full_lock(s, e),
            )
            if not res["ok"]:
                return {"ok": False, "errors": [f"{side} verify run failed: {res['error']}"], "max_err_deg": max_err}
            err_deg = round(float(res["angle_deg"]) - target_deg, 2)
            max_err = max(max_err, abs(err_deg))
            history.append(
                {
                    "iter": step_offset + i + 1,
                    "side": side.upper(),
                    "pwm_us": res["pwm_us"],
                    "fwd_deg": res["fwd_angle_deg"],
                    "bwd_deg": res["bwd_angle_deg"],
                    "angle_deg": res["angle_deg"],
                    "target_deg": round(target_deg, 2),
                    "err_deg": err_deg,
                    "turn_radius_m": res["turn_radius_m"],
                    "rear_enc_deg": res["rear_enc_angle_deg"],
                    "front_ratio": res["front_speed_ratio"],
                    "step_us": 0.0,
                    "method": "verify",
                }
            )
            self._update_status(history=history)
            pulse_err = float(res["pwm_us"]) - expected_us
            if abs(pulse_err) > self.VERIFY_PULSE_TOL_US:
                errors.append(
                    f"ESP32 full-{side} command output {res['pwm_us']:.1f} us, expected {expected_us:.1f} us "
                    f"(SERVO_CAL not applied?)"
                )
            if abs(err_deg) > self.VERIFY_TOL_DEG:
                errors.append(
                    f"{side} full lock measured {res['angle_deg']:.2f}° vs {target_deg:.2f}° "
                    f"({err_deg:+.2f}°, tolerance ±{self.VERIFY_TOL_DEG:.1f}°)"
                )
        return {"ok": not errors, "errors": errors, "max_err_deg": round(max_err, 2)}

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

        # Reverse often can't reach the commanded speed (ESC reverse authority, braking
        # transition), so its cruise gate is looser than the forward one.
        min_steady_v = max(self.MIN_STEADY_SPEED_MPS, (0.72 if direction > 0 else 0.45) * speed_mps)
        v_peak = 0.0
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
            wheels = self._read_wheel_speeds_mps(pkt)

            if is_fresh:
                v_peak = max(v_peak, v_signed)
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

            # No per-sample slip_ratio gate: the ESP32 indicator saturates at 1.0 during
            # clean straight cruise (noisy wheel-accel term), starving the sample set.
            # Wheelspin is still rejected by the speed window and MAD gyro filtering.
            if (
                is_fresh
                and v_signed >= min_steady_v
                and abs(v_signed - speed_mps) <= 0.25
                and dist_m >= steady_dist_min
                and rem_m >= steady_rem_min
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
            return {
                "ok": False,
                "error": (
                    f"Insufficient steady-state samples during {phase} "
                    f"({len(steady_samples)}/5, peak {v_peak:.2f} m/s, need >= {min_steady_v:.2f})"
                ),
            }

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
        apply_fn: Optional[Callable[[], float]] = None,
    ) -> Dict[str, Any]:
        """
        Measures true centerline turning angle at fixed pwm_us via fwd+bwd arc pair.
        apply_fn (optional) sets the steering instead of a raw PWM and returns the
        pulse actually applied.
        """
        if apply_fn is not None:
            applied_us = apply_fn()
        else:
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
            hint = ""
            if angle_mag_deg <= -self.MIN_VALID_ANGLE_DEG:
                hint = (
                    " — turn is mirrored: IMU gyro_z sign is inverted (check IMU_MOUNT_VERSION in "
                    "ESP32 config.h matches the chassis) or the servo linkage is reversed"
                )
            return {
                "ok": False,
                "error": (
                    f"{side.capitalize()} PWM ({applied_us:.1f} us) produced invalid turning angle "
                    f"{signed_angle_deg:+.2f}° (expected {'positive' if expected_sign > 0 else 'negative'} >= {self.MIN_VALID_ANGLE_DEG:.1f}°)"
                    f"{hint}"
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
        outer_limit_us: Optional[float] = None,
    ) -> Dict[str, Any]:
        # outer_limit_us = saved physical lock PWM. The search may only move from
        # there toward center, never outward into the steering stop.
        if side == "left":
            min_bound = max(SERVO_HARD_MIN_US, float(outer_limit_us if outer_limit_us is not None else SERVO_HARD_MIN_US))
            max_bound = center_us - MIN_SIDE_SPAN_US
        else:
            min_bound = center_us + MIN_SIDE_SPAN_US
            max_bound = min(SERVO_HARD_MAX_US, float(outer_limit_us if outer_limit_us is not None else SERVO_HARD_MAX_US))
        pwm_us = round(_clamp(initial_pwm_us, min_bound, max_bound), 1)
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
                at_limit = True
                break

            prev_u = pwm_us
            prev_e = err_deg
            pwm_us = next_pwm
        else:
            at_limit = False

        best = min(side_trials, key=lambda t: abs(float(t["entry"]["err_deg"])))
        return {
            "ok": True,
            "converged": False,
            "at_limit": at_limit,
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
            self._confirm_praw_support()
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
                range_err = self._esp_angle_range_error(eff_deg)
                if range_err:
                    self._update_status(phase="ERROR", message=f"Not saved: {range_err}")
                    return
                mean_deg = 0.5 * (l_deg + r_deg)
                if inner_lock_deg is not None and outer_lock_deg is not None:
                    # Measured inner + outer wheel lock: well-conditioned Ackermann %
                    ack = compute_hybrid_ackermann(
                        center_angle_deg=mean_deg,
                        inner_lock_deg=inner_lock_deg,
                        outer_lock_deg=outer_lock_deg,
                    )
                else:
                    # No wheel lock angles measured: keep the current %. Estimating it
                    # from the gyro angle + an assumed inner lock swings 40-95% per
                    # +/-1 deg of angle error, so it would just save noise.
                    kept_pct = float(initial_cal["ackermann_percent"])
                    ack = ackermann_lock_angles(mean_deg, kept_pct)
                    ack["ackermann_percent"] = round(kept_pct, 1)
                    ack["ackermann_source"] = str(initial_cal.get("ackermann_source", "vehicle_config_default"))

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
                        # The tested PWMs are the physical locks
                        "lock_left_span_us": l_span,
                        "lock_right_span_us": r_span,
                        "lock_left_angle_deg": round(l_deg, 2),
                        "lock_right_angle_deg": round(r_deg, 2),
                        "endpoint_warning": "",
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
                if self.VERIFY_ENABLED and self._use_praw() and not self._stop_event.is_set():
                    saved_msg = self.get_status()["message"]
                    self._sleep(self.POST_STEER_WAIT_SEC)  # let SERVO_CAL / NVS writes land
                    ver = self._verify_saved_endpoints(
                        saved, center_us, arc_dist_m, cruise_speed, gyro_bias, history, step_offset=2
                    )
                    if self._stop_event.is_set():
                        return
                    if ver["ok"]:
                        self._update_status(
                            phase="CALIBRATED",
                            side="",
                            verified=True,
                            history=history,
                            message=f"{saved_msg} · Verified both full locks (max error {ver['max_err_deg']:.2f}°)",
                        )
                    else:
                        self._update_status(
                            phase="VERIFY_FAILED",
                            side="",
                            verified=False,
                            history=history,
                            message=(
                                "Saved, but verification failed: " + "; ".join(ver["errors"])
                                + ". Run Re-tune Saved Angles, or Calibrate Min/Max again."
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
                    outer_limit_us=float(initial_cal["servo_min_us"]),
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
                    outer_limit_us=float(initial_cal["servo_max_us"]),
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
                # Converged: keep the target (measurement is within tolerance of it).
                # Not converged: save what the saved PWM actually produces.
                save_l = target_l if left_ret["converged"] else meas_l
                save_r = target_r if right_ret["converged"] else meas_r

                range_err = self._esp_angle_range_error(min(save_l, save_r))
                if range_err:
                    self._update_status(phase="ERROR", history=history, message=f"Not saved: {range_err}")
                    return

                updated_cal = dict(initial_cal)
                updated_cal.update(
                    {
                        "servo_center_us": center_us,
                        "servo_min_us": new_min,
                        "servo_max_us": new_max,
                        "left_span_us": l_span,
                        "right_span_us": r_span,
                        "left_angle_deg": round(save_l, 2),
                        "right_angle_deg": round(save_r, 2),
                        "us_per_deg_left": round(l_span / max(1.0, meas_l), 3),
                        "us_per_deg_right": round(r_span / max(1.0, meas_r), 3),
                        "left_turn_radius_m": left_ret["meas"]["turn_radius_m"],
                        "right_turn_radius_m": right_ret["meas"]["turn_radius_m"],
                        "calibrated": True,
                        "endpoints_verified_at_center": True,
                        "updated_at": round(time.time(), 2),
                    }
                )
                # A side still clamped at 500/2500 us keeps its saved physical lock;
                # otherwise the re-tuned endpoint becomes the new lock.
                for side, span, deg in (("left", l_span, save_l), ("right", r_span, save_r)):
                    if float(initial_cal[f"lock_{side}_span_us"]) <= float(initial_cal[f"{side}_span_us"]) + 0.05:
                        updated_cal[f"lock_{side}_span_us"] = span
                        updated_cal[f"lock_{side}_angle_deg"] = round(deg, 2)
                if not initial_cal.get("endpoint_warning"):
                    updated_cal["endpoint_warning"] = ""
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
                        ("Endpoints re-tuned to saved angles! " if both_ok else "Re-tune finished (best result saved): ")
                        + f"Min={new_min:.1f} us ({meas_l:.2f}°/{target_l:.2f}° L"
                        + self._retune_note(left_ret, meas_l, target_l)
                        + f"), Max={new_max:.1f} us ({meas_r:.2f}°/{target_r:.2f}° R"
                        + self._retune_note(right_ret, meas_r, target_r)
                        + ")"
                        + (f" WARNING: {saved['endpoint_warning']}" if saved.get("endpoint_warning") else "")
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
