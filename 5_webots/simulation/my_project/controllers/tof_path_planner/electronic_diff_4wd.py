"""
================================================================================
  4WD ELECTRONIC DIFFERENTIAL & ACKERMANN KINEMATICS MODULE
  1:1 mirror of 3_esp32/ESP32_Main/src/electronic_diff.cpp (5-Layer 4WD Traction
  Control with V_trq decoupling, split yaw references, and Rear Torque Vectoring)
  for Folkrace Robot in Webots.
================================================================================
"""

import math
import os
import sys

import numpy as np
from typing import Optional, Dict, Any

_CURR_DIR = os.path.dirname(os.path.abspath(__file__))
_REPO_ROOT = os.path.abspath(os.path.join(_CURR_DIR, "..", "..", "..", "..", ".."))
if _REPO_ROOT not in sys.path:
    sys.path.insert(0, _REPO_ROOT)

from brain.planner_config import (
    WHEELBASE,
    REAR_AXLE_OFFSET_M,
    TRACK_REAR,
    TRACK_FRONT,
    TRACK_KINGPIN,
    WHEEL_RADIUS,
    VEHICLE_MASS,
    MAX_SERVO_RAD,
    MAX_STEERING_RAD,
    ACKERMANN_PERCENT,
    MOTOR_DIR,
    V_MAX_WHEEL,
    SERVO_MAX_SPEED_RAD_S,
    TIRE_MU,
    GRAVITY_G,
    SLIP_GATE_SPEED_MPS,
    SLIP_THRESH_SPIN_RAD_S,
)
from brain.vehicle_params import SERVO_HORN_SPEED_RAD_S, STEERING_LINKAGE_LEFT, STEERING_LINKAGE_RIGHT

V_SLIP_GATE = SLIP_GATE_SPEED_MPS         # m/s minimum speed to activate dynamic IMU slip detection
THRESH_SPIN = SLIP_THRESH_SPIN_RAD_S      # rad/s gross yaw rate divergence threshold for oversteer

# Yaw reference & gyro assist (1:1 mirror of ESP32 electronic_diff.cpp)
GYRO_YAW_REF_TAU_S = 0.055                # 55 ms chassis + servo yaw-rate buildup lag
GYRO_YAW_REF_UNWIND_TAU_S = 0.045         # 45 ms yaw-rate unwind lag (prevents false oversteer kicks on turn exits)
TV_YAW_REF_TAU_S = 0.012                  # 12 ms short-lag uncapped yaw target for Rear TV
YAW_ACCEL_LPF_TAU_S = 0.00531             # ~30 Hz 1st-order LPF on yaw accel
GYRO_DEADBAND_RAD_S = 0.38                # IMU yaw-rate soft deadband for servo countersteer
GYRO_KP_STEER = 0.105                     # Proportional gyro countersteer gain at <= v_ref (rad / (rad/s))
GYRO_KD_STEER = 0.004                     # Derivative yaw damper gain at <= v_ref (rad / (rad/s^2))
GYRO_GAIN_SCALE_VREF_MPS = 0.88           # 1/v gain-scheduling knee (keeps open-loop Kp*v/L ~ 0.70, ~3 dB margin)
GYRO_KD_RECOVERY_SCALE = 0.15             # Attenuate D-term during spin recovery
GYRO_MAX_RATE_RAD_S = 12.0                # Countersteer slew cap (rad/s) kept high to avoid phase lag
GYRO_FULL_SPEED_MPS = 0.60                # Speed where gyro assist reaches 100% authority

# Reactive slip telemetry latch timers
UNDERSTEER_CONFIRM_TIME_S = 0.065
OVERSTEER_CONFIRM_TIME_S = 0.035
SLIP_HOLD_TIME_S = 0.035

# Steering cap & asymmetric turn-in slew
STEER_GRIP_MARGIN = 1.25                  # Extra grip margin on speed-based steer cap
PEAK_FRONT_SLIP_RAD = 0.16                # ~9.2 deg peak front slip angle allowance
STEER_SLEW_V_LOW_MPS = 1.20               # Speed below which turn-in uses full servo slew rate
STEER_SLEW_V_HIGH_MPS = 3.80              # Speed where turn-in slew reaches minimum taper
STEER_SLEW_MIN_SCALE = 0.70               # Minimum turn-in servo slew scale at high speed

# Torque-envelope TCS, SVPWM headroom & Feedforward gains (GM3506 @ 12V, 5.6 Ohm)
VTRQ_FULL_V = 6.93                        # Linear SVPWM phase-peak voltage headroom (12V / sqrt(3))
EMERGENCY_CORNER_MU = 1.30                # High-mu emergency sanity ceiling; SL-MPC owns normal corner speeds
COLLISION_RESYNC_MARGIN_MPS = 0.85        # Wide collision resync margin
ENV_ACCEL_MAX_MPS2 = 11.28                # ~1.15 g max longitudinal accel ramp
ENV_DECEL_MAX_MPS2 = 11.28                # ~1.15 g max longitudinal braking ramp
FF_ACCEL_MAX_MPS2 = 7.50                  # ~0.76 g accel FF scale ceiling
FF_DECEL_MAX_MPS2 = 7.85                  # ~0.80 g brake FF scale ceiling
FF_TRACK_TAU_S = 0.12                     # Velocity error -> longitudinal accel FF horizon
OVERSPEED_FLOOR_RAD_S = 18.0              # ~0.50 m/s safety overspeed floor above v_est
UNDERSPEED_FLOOR_RAD_S = 16.0             # ~0.44 m/s ABS underspeed floor below v_est
SLIP_CEILING_RATIO = 0.15                 # 15% high-speed longitudinal slip allowance
ABS_MIN_SPEED_MPS = 0.30                  # Minimum speed for ABS wheel-lock floor
KA_FRONT = 0.61                           # 4WD launch FF gain (V / (m/s^2))
KA_REAR = 0.61                            # 4WD launch FF gain (V / (m/s^2))

# Rear Torque Vectoring & Axle Envelope defaults
TV_DEADBAND_RAD_S = 0.20                  # +/- 0.20 rad/s deadband on yaw rate error
DEFAULT_TV_KP_PSI = 4.0                   # Rear TV proportional slip bias ((rad/s wheel) / (rad/s yaw))
DEFAULT_TV_KD_PSI = 0.08                  # Rear TV yaw acceleration damping ((rad/s wheel) / (rad/s^2))
DEFAULT_TV_MAX_VFF = 1.65                 # Max rear TV feedforward torque voltage differential (V)
DEFAULT_OVERSTEER_MU_CAP = 1.20           # Oversteer reference grip cap for Shore A22 silicone
TV_SLIP_RATIO_MAX = 0.10                  # 10% wheel speed slip ceiling
TV_SLIP_FLOOR_RAD_S = 4.0                 # Low-speed TV slip floor (rad/s)

# Front Kamm Friction Circle & Longitudinal/Lateral Weight Transfer (1:1 mirror of electronic_diff.cpp)
COG_HEIGHT_M = 0.038                      # Effective CoG height above ground (~38 mm)
ACCEL_FWD_LPF_TAU_S = 0.050               # 50 ms LPF on longitudinal accel for weight transfer
ACCEL_CLAMP_MPS2 = 15.0                   # Reject impact spikes in weight-transfer accel estimate
WHEEL_FORCE_PER_VOLT_N = (0.25 * VEHICLE_MASS) / KA_FRONT  # ~0.410 N/V per wheel (GM3506)
FRONT_KAMM_MU_DRIVE = 0.90                # Reserve ~10% steering margin on front throttle circle
FRONT_KAMM_MU_BRAKE = 0.95                # Use 95% of expanded front braking circle
FRONT_DRIVE_MIN_FRAC = 0.15               # Minimum 4WD front drive floor at full lateral saturation
FRONT_BRAKE_MIN_FRAC = 0.25               # Floor on front braking authority at full lateral load
FRONT_LAT_LOAD_TRANSFER = 0.50            # Inside front wheel load taper at 1.0 lateral load
BRAKE_ENGAGE_LOW_MPS = 0.05               # Speed deficit where front braking begins ramping in
BRAKE_ENGAGE_HIGH_MPS = 0.20              # Speed deficit for 100% front brake envelope authority

# Per-Wheel Smart ABS (Preventive Slip-Ratio Speed Floor + Reactive Torque Relief)
ABS_ENABLE_SPEED_MPS = 0.35               # Disable ABS below 0.35 m/s so full stops are crisp
ABS_SLIP_CLEAN = 0.11                     # 11% optimal straight-line brake slip (clean Shore A22)
ABS_SLIP_DUST = 0.07                      # 7% optimal straight-line brake slip (dusty floor)
ABS_LAT_SLIP_TAPER = 0.50                 # Shrink target brake slip by up to 50% in hard turns
ABS_MIN_DROP_MPS = 0.06                   # Ensure braking floor never stalls near 0.35 m/s
ABS_RELIEF_MARGIN = 0.03                  # Reactive torque relief starts 3% past target slip
ABS_RELIEF_SPAN = 0.12                    # Ramp wheel braking torque -> 0 over next 12% excess slip

SLIP_NORMAL = "NORMAL"
SLIP_OVERSTEER = "OVERSTEER"
SLIP_UNDERSTEER = "UNDERSTEER"


class ElectronicDifferential4WD:
    """
    Computes 45% Ackermann steering angles (35 deg inner, 30 deg outer),
    split yaw references, continuous grip-capped PD gyro steering assist,
    Option A1 torque-envelope speed ramping, Rear Torque Vectoring (TV),
    and 4-wheel rotational speeds matching ESP32-S3 electronic_diff.cpp.
    """

    def __init__(
        self,
        wheelbase=WHEELBASE,
        track_rear=TRACK_REAR,
        track_front=TRACK_FRONT,
        track_kingpin=TRACK_KINGPIN,
        wheel_radius=WHEEL_RADIUS,
        max_steer=MAX_STEERING_RAD,
        max_servo_angle=MAX_SERVO_RAD,
        ackermann_percent=ACKERMANN_PERCENT,
        motor_dir=MOTOR_DIR,
        v_max=V_MAX_WHEEL,
        thresh_spin=THRESH_SPIN,
        max_servo_rate=SERVO_MAX_SPEED_RAD_S,
        max_horn_rate=SERVO_HORN_SPEED_RAD_S,
        v_slip_gate=V_SLIP_GATE,
    ):
        self.L = wheelbase
        self.W_r = track_rear
        self.W_f = track_front
        self.W_k = track_kingpin
        self.R_w = wheel_radius
        self.max_steer = max_steer
        self.max_servo_angle = max_servo_angle
        self.ackermann_percent = ackermann_percent
        self.motor_dir = motor_dir
        self.v_max = v_max
        self.thresh_spin = thresh_spin
        self.max_servo_rate = max_servo_rate
        self.v_slip_gate = v_slip_gate

        # CAD linkage per side: (servo horn rad, fraction of full steering), same normalization as the ESP32
        self.max_horn_rate = max_horn_rate
        self._linkage_left = self._linkage_curve(STEERING_LINKAGE_LEFT)
        self._linkage_right = self._linkage_curve(STEERING_LINKAGE_RIGHT)

        self.gyro_assist_enabled = True
        self.rear_tv_enabled = True
        self.front_env_enabled = True
        self.smart_abs_enabled = True
        self.tv_kp_psi = DEFAULT_TV_KP_PSI
        self.tv_kd_psi = DEFAULT_TV_KD_PSI
        self.tv_max_vff = DEFAULT_TV_MAX_VFF
        self.mu_os_cap = DEFAULT_OVERSTEER_MU_CAP
        self.mu_os_cap_manual = False

        self.reset()

    @staticmethod
    def _linkage_curve(rows):
        """Horn angles (rad) and matching fractions of full steering from (servo, inner, outer) degree rows."""
        wheel = [0.0] + [0.5 * (inner + outer) for _, inner, outer in rows]
        horn = [0.0] + [math.radians(servo) for servo, _, _ in rows]
        return horn, [w / wheel[-1] for w in wheel]

    def _steer_to_horn(self, steer_rad: float) -> float:
        horn, frac = self._linkage_left if steer_rad >= 0.0 else self._linkage_right
        return math.copysign(float(np.interp(abs(steer_rad) / self.max_steer, frac, horn)), steer_rad)

    def _horn_to_steer(self, horn_rad: float) -> float:
        horn, frac = self._linkage_left if horn_rad >= 0.0 else self._linkage_right
        return math.copysign(float(np.interp(abs(horn_rad), horn, frac)) * self.max_steer, horn_rad)

    def reset(self) -> None:
        """Resets steering linkage, speed envelope, yaw references, derivative filter, and slip state."""
        self.current_horn_rad = 0.0
        self.current_steer_rad = 0.0
        self.driver_steer_rad = 0.0
        self._prev_delta_gyro_rad = 0.0
        self.rate_limited_speed = 0.0
        self.omega_ref = 0.0
        self.omega_tv_target = 0.0
        self.prev_gyro_z = 0.0
        self.gyro_z_dot_filt = 0.0
        self.accel_fwd_filt = 0.0
        self._prev_v_curr = 0.0
        self._has_prev_v_curr = False
        self._has_prev_gyro = False
        self.slip_state = SLIP_NORMAL
        self._slip_hold_timer = 0.0
        self._understeer_confirm_timer = 0.0
        self._oversteer_confirm_timer = 0.0

    def update(
        self,
        target_v: float,
        target_steer_rad: float,
        gyro_z_rad_s: float = 0.0,
        dt: float = 1.0 / 120.0,
        rear_alpha: float = 1.0,
        v_ground_RL: Optional[float] = None,
        v_ground_RR: Optional[float] = None,
        is_drifting: bool = False,
        mu: float = TIRE_MU,
        v_curr: Optional[float] = None,
        bypass_speed_envelope: bool = False,
        accel_fwd: Optional[float] = None,
        wheel_v_act: Optional[Any] = None,
        imu_valid: bool = True,
        speed_cap_mps: Optional[float] = None,
    ) -> Dict[str, Any]:
        """
        Calculates actuator setpoints given desired longitudinal velocity and virtual steering angle.
        Mirrors ESP32-S3 ElectronicDifferential4WD continuous gyro assist, Option A1 speed envelope,
        and Rear Torque Vectoring.
        """
        safe_dt = dt if dt > 1e-5 else (1.0 / 120.0)
        safe_mu = max(0.10, float(mu))
        v_curr_val = float(v_curr) if v_curr is not None else self.rate_limited_speed
        imu_ok = bool(imu_valid) and (gyro_z_rad_s is not None) and math.isfinite(float(gyro_z_rad_s))
        safe_gyro_z = float(gyro_z_rad_s) if imu_ok else 0.0
        active_speed_cap = (
            min(self.v_max, float(speed_cap_mps))
            if (speed_cap_mps is not None and math.isfinite(float(speed_cap_mps)) and float(speed_cap_mps) > 0.0)
            else 0.0
        )
        v_wheel_cap = active_speed_cap if active_speed_cap > 0.0 else self.v_max

        if isinstance(wheel_v_act, dict):
            w_act = [wheel_v_act.get("FL"), wheel_v_act.get("FR"), wheel_v_act.get("RL"), wheel_v_act.get("RR")]
        elif wheel_v_act is not None and len(wheel_v_act) == 4:
            w_act = list(wheel_v_act)
        else:
            w_act = None

        v_wheel_meas = None
        if w_act is not None:
            valid_w = sorted(float(v) for v in w_act if v is not None and math.isfinite(float(v)))
            if len(valid_w) == 4:
                v_wheel_meas = 0.5 * (valid_w[1] + valid_w[2])
            elif len(valid_w) == 3:
                v_wheel_meas = valid_w[1]
            elif len(valid_w) == 2:
                v_wheel_meas = 0.5 * (valid_w[0] + valid_w[1])
            elif len(valid_w) == 1:
                v_wheel_meas = valid_w[0]

        # ---------------------------------------------------------------------
        # 1. Driver Steering Intent (Speed-Capped & Asymmetric Slew)
        # ---------------------------------------------------------------------
        target_delta = max(-self.max_steer, min(float(target_steer_rad), self.max_steer))

        v_for_steer = max(abs(v_curr_val), abs(self.rate_limited_speed))
        steer_cap_rad = self.max_steer
        if v_for_steer > 0.50:
            delta_grip = math.atan((STEER_GRIP_MARGIN * safe_mu * GRAVITY_G * self.L) / (v_for_steer * v_for_steer))
            steer_cap_rad = min(self.max_steer, delta_grip + PEAK_FRONT_SLIP_RAD)
        capped_target_delta = max(-steer_cap_rad, min(target_delta, steer_cap_rad))

        is_steer_unwinding = (abs(capped_target_delta) < abs(self.driver_steer_rad)) or (
            capped_target_delta * self.driver_steer_rad < 0.0
        )
        slew_scale = 1.0
        if not is_steer_unwinding and v_for_steer > STEER_SLEW_V_LOW_MPS:
            t = min(1.0, (v_for_steer - STEER_SLEW_V_LOW_MPS) / (STEER_SLEW_V_HIGH_MPS - STEER_SLEW_V_LOW_MPS))
            slew_scale = 1.0 - t * (1.0 - STEER_SLEW_MIN_SCALE)
        max_d_driver = self.max_servo_rate * slew_scale * safe_dt

        driver_diff = capped_target_delta - self.driver_steer_rad
        if abs(driver_diff) <= max_d_driver:
            self.driver_steer_rad = capped_target_delta
        else:
            self.driver_steer_rad += math.copysign(max_d_driver, driver_diff)
        self.driver_steer_rad = max(-self.max_steer, min(self.driver_steer_rad, self.max_steer))

        # ---------------------------------------------------------------------
        # 2. Split Yaw References (Option C2) & ~30 Hz LPF on Yaw Accel
        # ---------------------------------------------------------------------
        v_yaw = v_curr_val if abs(v_curr_val) > 0.05 else self.rate_limited_speed
        omega_kin_driver = (v_yaw * math.tan(self.driver_steer_rad)) / self.L

        # 2a. Short-lag (12 ms) uncapped kinematic yaw target for Rear TV turn-in
        alpha_tv_ref = safe_dt / (TV_YAW_REF_TAU_S + safe_dt)
        self.omega_tv_target += alpha_tv_ref * (omega_kin_driver - self.omega_tv_target)

        # 2b. Grip-capped (preserves 1.20 on >=0.80 floors; scales down proportionally on dust <0.80)
        # Mirrors ESP32 main.cpp MU -> OS_MU soft coupling so countersteer triggers earlier on dust.
        eff_os_mu = self.mu_os_cap if self.mu_os_cap_manual else max(0.65, min(DEFAULT_OVERSTEER_MU_CAP, safe_mu * 1.50))
        omega_grip_max = (eff_os_mu * GRAVITY_G) / max(abs(v_yaw), 0.50)
        omega_ref_target = max(-omega_grip_max, min(omega_grip_max, omega_kin_driver))
        is_unwinding = (abs(omega_ref_target) < abs(self.omega_ref)) or (omega_ref_target * self.omega_ref < 0.0)
        tau_ref = GYRO_YAW_REF_UNWIND_TAU_S if is_unwinding else GYRO_YAW_REF_TAU_S
        alpha_ref = safe_dt / (tau_ref + safe_dt)
        self.omega_ref += alpha_ref * (omega_ref_target - self.omega_ref)

        # 2c. ~30 Hz 1st-order LPF on yaw accel
        if not imu_ok:
            self.prev_gyro_z = 0.0
            self.gyro_z_dot_filt = 0.0
            self._has_prev_gyro = False
        else:
            if self._has_prev_gyro:
                d_gyro_raw = (safe_gyro_z - self.prev_gyro_z) / safe_dt
                alpha_d = safe_dt / (YAW_ACCEL_LPF_TAU_S + safe_dt)
                self.gyro_z_dot_filt += alpha_d * (d_gyro_raw - self.gyro_z_dot_filt)
            self.prev_gyro_z = safe_gyro_z
            self._has_prev_gyro = True

        # ---------------------------------------------------------------------
        # 3. Coordinated Continuous PD Gyro-Assisted Steering (Option B1)
        # ---------------------------------------------------------------------
        excess_yaw = 0.0
        if imu_ok:
            if self.omega_ref > 1e-4:
                if safe_gyro_z > self.omega_ref:
                    excess_yaw = safe_gyro_z - self.omega_ref
                elif safe_gyro_z < 0.0:
                    excess_yaw = safe_gyro_z
            elif self.omega_ref < -1e-4:
                if safe_gyro_z < self.omega_ref:
                    excess_yaw = safe_gyro_z - self.omega_ref
                elif safe_gyro_z > 0.0:
                    excess_yaw = safe_gyro_z
            else:
                excess_yaw = safe_gyro_z

        speed_abs = abs(v_yaw)
        gyro_fade = 0.0
        if speed_abs > self.v_slip_gate:
            gyro_fade = min(1.0, (speed_abs - self.v_slip_gate) / max(0.05, GYRO_FULL_SPEED_MPS - self.v_slip_gate))
        speed_sign = 1.0 if v_yaw >= 0.0 else -1.0

        raw_delta_gyro = 0.0
        if imu_ok and self.gyro_assist_enabled and gyro_fade > 0.0 and abs(excess_yaw) > GYRO_DEADBAND_RAD_S:
            excess_db = math.copysign(abs(excess_yaw) - GYRO_DEADBAND_RAD_S, excess_yaw)
            d_weight = min(1.0, abs(excess_db) / 0.25)
            kd_scale = 1.0 if (excess_yaw * self.gyro_z_dot_filt >= 0.0) else GYRO_KD_RECOVERY_SCALE
            gyro_speed_scale = (GYRO_GAIN_SCALE_VREF_MPS / speed_abs) if speed_abs > GYRO_GAIN_SCALE_VREF_MPS else 1.0
            pd_raw = gyro_speed_scale * (
                -(GYRO_KP_STEER * excess_db) - (d_weight * kd_scale * GYRO_KD_STEER * self.gyro_z_dot_filt)
            )
            if excess_yaw > 0.0:
                pd_raw = min(0.0, pd_raw)
            else:
                pd_raw = max(0.0, pd_raw)
            raw_delta_gyro = gyro_fade * speed_sign * pd_raw

        max_d_gyro = GYRO_MAX_RATE_RAD_S * safe_dt
        gyro_diff = raw_delta_gyro - self._prev_delta_gyro_rad
        if abs(gyro_diff) <= max_d_gyro:
            self._prev_delta_gyro_rad = raw_delta_gyro
        else:
            self._prev_delta_gyro_rad += math.copysign(max_d_gyro, gyro_diff)
        delta_gyro = self._prev_delta_gyro_rad

        # The servo horn moves at its own speed; the CAD linkage turns that into wheel angle
        stabilized_target = max(-self.max_steer, min(self.max_steer, self.driver_steer_rad + delta_gyro))
        target_horn = self._steer_to_horn(stabilized_target)
        max_d_horn = self.max_horn_rate * safe_dt
        horn_diff = target_horn - self.current_horn_rad
        if abs(horn_diff) <= max_d_horn:
            self.current_horn_rad = target_horn
        else:
            self.current_horn_rad += math.copysign(max_d_horn, horn_diff)

        self.current_steer_rad = self._horn_to_steer(self.current_horn_rad)
        delta = self.current_steer_rad

        # ---------------------------------------------------------------------
        # 4. Torque-Envelope Speed Target, Overspeed Ceiling & V_trq,ff (Option A1)
        # ---------------------------------------------------------------------
        effective_target_v = float(target_v)
        if active_speed_cap > 0.0:
            effective_target_v = max(-active_speed_cap, min(active_speed_cap, effective_target_v))
        if bypass_speed_envelope:
            self.rate_limited_speed = effective_target_v
        else:
            # Emergency-only high-mu sanity ceiling (1.30 g); SL-MPC owns normal corner speeds
            steer_for_cap = max(abs(self.driver_steer_rad), abs(capped_target_delta))
            tan_steer_cap = abs(math.tan(steer_for_cap))
            if tan_steer_cap > 0.05:
                v_emerg = max(0.80, math.sqrt((EMERGENCY_CORNER_MU * GRAVITY_G * self.L) / tan_steer_cap))
                if effective_target_v > 0.0:
                    effective_target_v = min(effective_target_v, v_emerg)
                elif effective_target_v < 0.0:
                    effective_target_v = max(effective_target_v, -v_emerg)

            # Directional collision resync (never snap across zero away from effective_target_v)
            resync_hi = max(0.0, v_curr_val) + COLLISION_RESYNC_MARGIN_MPS
            resync_lo = min(0.0, v_curr_val) - COLLISION_RESYNC_MARGIN_MPS
            if self.rate_limited_speed > resync_hi:
                self.rate_limited_speed = max(min(effective_target_v, 0.0), v_curr_val)
            elif self.rate_limited_speed < resync_lo:
                self.rate_limited_speed = min(max(effective_target_v, 0.0), v_curr_val)

            if effective_target_v <= v_curr_val:
                if self.rate_limited_speed > v_curr_val:
                    self.rate_limited_speed = max(effective_target_v, v_curr_val)
            else:
                if self.rate_limited_speed < v_curr_val:
                    self.rate_limited_speed = min(effective_target_v, v_curr_val)

            prev_v = self.rate_limited_speed
            speed_err = effective_target_v - self.rate_limited_speed
            is_accel = (self.rate_limited_speed >= 0.0 and speed_err > 0.0) or (
                self.rate_limited_speed <= 0.0 and speed_err < 0.0
            )
            max_dv = (ENV_ACCEL_MAX_MPS2 if is_accel else ENV_DECEL_MAX_MPS2) * safe_dt
            if abs(speed_err) <= max_dv:
                self.rate_limited_speed = effective_target_v
            else:
                self.rate_limited_speed += math.copysign(max_dv, speed_err)

            # Reasonable overspeed / monotonic ABS underspeed envelope
            max_overspeed = max(OVERSPEED_FLOOR_RAD_S * self.R_w, SLIP_CEILING_RATIO * abs(v_curr_val))
            max_underspeed = max(UNDERSPEED_FLOOR_RAD_S * self.R_w, SLIP_CEILING_RATIO * abs(v_curr_val))
            if self.rate_limited_speed > 0.0:
                self.rate_limited_speed = min(self.rate_limited_speed, max(0.0, v_curr_val) + max_overspeed)
            elif self.rate_limited_speed < 0.0:
                self.rate_limited_speed = max(self.rate_limited_speed, min(0.0, v_curr_val) - max_overspeed)

            # Guard ABS floor/ceiling to same-sign deceleration so biased/opposite-sign v_curr
            # never traps launches at 0 or holds negative RPMs during standstill braking,
            # and never exceeds measured wheel speed.
            if v_curr_val > ABS_MIN_SPEED_MPS and prev_v > 0.0 and effective_target_v < v_curr_val and effective_target_v >= 0.0:
                abs_floor = min(prev_v, v_curr_val - max_underspeed)
                if v_wheel_meas is not None:
                    abs_floor = min(abs_floor, max(0.0, v_wheel_meas))
                if abs_floor > 0.0:
                    self.rate_limited_speed = max(self.rate_limited_speed, abs_floor)
            elif v_curr_val < -ABS_MIN_SPEED_MPS and prev_v < 0.0 and effective_target_v > v_curr_val and effective_target_v < 0.0:
                abs_ceil = max(prev_v, v_curr_val + max_underspeed)
                if v_wheel_meas is not None:
                    abs_ceil = max(abs_ceil, min(0.0, v_wheel_meas))
                if abs_ceil < 0.0:
                    self.rate_limited_speed = min(self.rate_limited_speed, abs_ceil)

            if active_speed_cap > 0.0:
                self.rate_limited_speed = max(-active_speed_cap, min(active_speed_cap, self.rate_limited_speed))

        # Longitudinal acceleration feedforward (V_trq,ff = Ka * a_x_cmd)
        v_ff_target = self.rate_limited_speed if (self.rate_limited_speed < -0.05 and effective_target_v >= 0.0) else effective_target_v
        v_err_long = v_ff_target - v_curr_val
        a_x_cmd = 0.0
        if abs(v_err_long) > 0.05:
            a_x_cmd = max(-FF_DECEL_MAX_MPS2, min(FF_ACCEL_MAX_MPS2, v_err_long / FF_TRACK_TAU_S))
        v_ff_front_base = KA_FRONT * a_x_cmd
        v_ff_rear_base = KA_REAR * a_x_cmd

        # 50 ms LPF on longitudinal accel for physical weight-transfer estimation
        alpha_ax = safe_dt / (ACCEL_FWD_LPF_TAU_S + safe_dt)
        if imu_ok and accel_fwd is not None and math.isfinite(float(accel_fwd)):
            ax_clamped = max(-ACCEL_CLAMP_MPS2, min(ACCEL_CLAMP_MPS2, float(accel_fwd)))
            self.accel_fwd_filt += alpha_ax * (ax_clamped - self.accel_fwd_filt)
        elif self._has_prev_v_curr:
            dv_est = max(-ACCEL_CLAMP_MPS2, min(ACCEL_CLAMP_MPS2, (v_curr_val - self._prev_v_curr) / safe_dt))
            self.accel_fwd_filt += alpha_ax * (dv_est - self.accel_fwd_filt)
        else:
            self.accel_fwd_filt = 0.65 * a_x_cmd
        self._prev_v_curr = v_curr_val
        self._has_prev_v_curr = True

        # ---------------------------------------------------------------------
        # 5. Kinematic Yaw Rate & 45% Geometric Ackermann Knuckle Headings
        # ---------------------------------------------------------------------
        sin_d = math.sin(delta)
        cos_d = math.cos(delta)
        tan_d = math.tan(delta)
        omega_cmd = (self.rate_limited_speed * tan_d) / self.L

        if abs(tan_d) > 1e-4:
            half_Wk_sin = (self.W_k * 0.5) * sin_d
            L_cos = self.L * cos_d
            L_sin = self.L * sin_d
            steer_left_true = math.atan2(L_sin, L_cos - half_Wk_sin)
            steer_right_true = math.atan2(L_sin, L_cos + half_Wk_sin)
            steer_left = max(-self.max_servo_angle, min(self.max_servo_angle, delta + self.ackermann_percent * (steer_left_true - delta)))
            steer_right = max(-self.max_servo_angle, min(self.max_servo_angle, delta + self.ackermann_percent * (steer_right_true - delta)))
        else:
            steer_left = delta
            steer_right = delta

        # ---------------------------------------------------------------------
        # 6. Standstill Guard
        # ---------------------------------------------------------------------
        if abs(self.rate_limited_speed) < 0.001 and (
            abs(v_curr_val) < 0.05 or (abs(effective_target_v) < 0.001 and v_curr_val < 0.05)
        ):
            self.omega_ref = 0.0
            self.omega_tv_target = 0.0
            self._prev_delta_gyro_rad = 0.0
            self.accel_fwd_filt = 0.0
            self._prev_v_curr = 0.0
            self._has_prev_v_curr = False
            self.slip_state = SLIP_NORMAL
            self._slip_hold_timer = 0.0
            self._understeer_confirm_timer = 0.0
            self._oversteer_confirm_timer = 0.0
            return {
                "steer_left": steer_left,
                "steer_right": steer_right,
                "steer_rad": delta,
                "driver_steer_rad": self.driver_steer_rad,
                "delta_gyro_rad": 0.0,
                "rate_limited_v": 0.0,
                "v_FL": 0.0, "v_FR": 0.0, "v_RL": 0.0, "v_RR": 0.0,
                "omega_FL": 0.0, "omega_FR": 0.0, "omega_RL": 0.0, "omega_RR": 0.0,
                "vtrq_min_FL": 0.0, "vtrq_max_FL": 0.0, "vtrq_ff_FL": 0.0,
                "vtrq_min_FR": 0.0, "vtrq_max_FR": 0.0, "vtrq_ff_FR": 0.0,
                "vtrq_min_RL": 0.0, "vtrq_max_RL": 0.0, "vtrq_ff_RL": 0.0,
                "vtrq_min_RR": 0.0, "vtrq_max_RR": 0.0, "vtrq_ff_RR": 0.0,
                "omega_cmd": 0.0,
                "omega_ref": 0.0,
                "omega_tv_target": 0.0,
                "delta_omega_tv": 0.0,
                "delta_vtrq_tv": 0.0,
                "scale_factor": 1.0,
                "slip_state": SLIP_NORMAL,
                "yaw_error": 0.0,
                "is_countersteering": False,
                "abs_active_mask": 0,
            }

        # ---------------------------------------------------------------------
        # 7. Reverse Guard (Symmetric 4WD kinematic allocation, zero TV)
        # ---------------------------------------------------------------------
        yaw_error = (safe_gyro_z - self.omega_ref) if imu_ok else 0.0
        if effective_target_v < -0.05 or (self.rate_limited_speed < -0.05 and v_curr_val < 0.05):
            self.slip_state = SLIP_NORMAL
            half_Wr_omega = omega_cmd * (self.W_r * 0.5)
            half_Wf_omega = omega_cmd * (self.W_f * 0.5)
            v_RL = self.rate_limited_speed - half_Wr_omega
            v_RR = self.rate_limited_speed + half_Wr_omega

            fl_x = self.rate_limited_speed - half_Wf_omega
            fr_x = self.rate_limited_speed + half_Wf_omega
            front_y = self.L * omega_cmd
            v_FL = fl_x * math.cos(steer_left) + front_y * math.sin(steer_left)
            v_FR = fr_x * math.cos(steer_right) + front_y * math.sin(steer_right)

            v_peak = max(abs(v_FL), abs(v_FR), abs(v_RL), abs(v_RR))
            scale = 1.0
            if v_peak > v_wheel_cap:
                scale = v_wheel_cap / v_peak
                v_FL *= scale
                v_FR *= scale
                v_RL *= scale
                v_RR *= scale

            max_omega = self.v_max / self.R_w
            omega_FL = max(-max_omega, min(max_omega, (v_FL / self.R_w) * self.motor_dir))
            omega_FR = max(-max_omega, min(max_omega, (v_FR / self.R_w) * self.motor_dir))
            omega_RL = max(-max_omega, min(max_omega, (v_RL / self.R_w) * self.motor_dir))
            omega_RR = max(-max_omega, min(max_omega, (v_RR / self.R_w) * self.motor_dir))
            v_ff_front_clamped = max(-VTRQ_FULL_V, min(VTRQ_FULL_V, v_ff_front_base))
            v_ff_rear_clamped = max(-VTRQ_FULL_V, min(VTRQ_FULL_V, v_ff_rear_base))

            return {
                "steer_left": steer_left,
                "steer_right": steer_right,
                "steer_rad": delta,
                "driver_steer_rad": self.driver_steer_rad,
                "delta_gyro_rad": delta_gyro,
                "rate_limited_v": self.rate_limited_speed,
                "v_FL": v_FL, "v_FR": v_FR, "v_RL": v_RL, "v_RR": v_RR,
                "omega_FL": omega_FL, "omega_FR": omega_FR,
                "omega_RL": omega_RL, "omega_RR": omega_RR,
                "vtrq_min_FL": -VTRQ_FULL_V, "vtrq_max_FL": VTRQ_FULL_V, "vtrq_ff_FL": v_ff_front_clamped,
                "vtrq_min_FR": -VTRQ_FULL_V, "vtrq_max_FR": VTRQ_FULL_V, "vtrq_ff_FR": v_ff_front_clamped,
                "vtrq_min_RL": -VTRQ_FULL_V, "vtrq_max_RL": VTRQ_FULL_V, "vtrq_ff_RL": v_ff_rear_clamped,
                "vtrq_min_RR": -VTRQ_FULL_V, "vtrq_max_RR": VTRQ_FULL_V, "vtrq_ff_RR": v_ff_rear_clamped,
                "omega_cmd": omega_cmd,
                "omega_ref": self.omega_ref,
                "omega_tv_target": self.omega_tv_target,
                "delta_omega_tv": 0.0,
                "delta_vtrq_tv": 0.0,
                "scale_factor": scale,
                "slip_state": SLIP_NORMAL,
                "yaw_error": yaw_error,
                "is_countersteering": False,
                "abs_active_mask": 0,
            }

        # ---------------------------------------------------------------------
        # 8. Cornering State Classification (5-State Model + Hysteretic Telemetry)
        # ---------------------------------------------------------------------
        os_frac = 0.0
        us_frac = 0.0
        raw_slip = SLIP_NORMAL

        if imu_ok and speed_abs >= self.v_slip_gate:
            os_frac = max(0.0, min(1.0, (abs(excess_yaw) - 0.25) / 0.95))

            if os_frac <= 0.05 and abs(self.driver_steer_rad) > 0.08 and abs(self.omega_tv_target) > 0.60:
                turn_sign = 1.0 if self.driver_steer_rad >= 0.0 else -1.0
                us_deficit = (self.omega_tv_target - safe_gyro_z) * turn_sign
                us_frac = max(0.0, min(1.0, (us_deficit - 0.20) / 1.80))

            dyn_thresh = max(max(self.thresh_spin * 2.2, 0.95), 0.40 * abs(self.omega_ref))
            if self.omega_ref > 0.10 and (safe_gyro_z - self.omega_ref) > dyn_thresh:
                raw_slip = SLIP_OVERSTEER
            elif self.omega_ref < -0.10 and (self.omega_ref - safe_gyro_z) > dyn_thresh:
                raw_slip = SLIP_OVERSTEER
            elif abs(safe_gyro_z) > max(1.35, self.thresh_spin * 3.0) and (safe_gyro_z * self.omega_ref <= 0.0):
                raw_slip = SLIP_OVERSTEER
            elif us_frac > 0.45:
                raw_slip = SLIP_UNDERSTEER

        if not imu_ok or speed_abs < self.v_slip_gate:
            self.slip_state = SLIP_NORMAL
            self._slip_hold_timer = 0.0
            self._understeer_confirm_timer = 0.0
            self._oversteer_confirm_timer = 0.0
        elif raw_slip == SLIP_OVERSTEER:
            self._oversteer_confirm_timer += safe_dt
            self._understeer_confirm_timer = 0.0
            if self._oversteer_confirm_timer >= OVERSTEER_CONFIRM_TIME_S:
                self.slip_state = SLIP_OVERSTEER
                self._slip_hold_timer = SLIP_HOLD_TIME_S
        elif raw_slip == SLIP_UNDERSTEER:
            self._understeer_confirm_timer += safe_dt
            self._oversteer_confirm_timer = 0.0
            if self._understeer_confirm_timer >= UNDERSTEER_CONFIRM_TIME_S:
                self.slip_state = SLIP_UNDERSTEER
                self._slip_hold_timer = SLIP_HOLD_TIME_S
        else:
            self._understeer_confirm_timer = 0.0
            self._oversteer_confirm_timer = 0.0
            if self._slip_hold_timer > 0.0:
                self._slip_hold_timer = max(0.0, self._slip_hold_timer - safe_dt)
            else:
                self.slip_state = SLIP_NORMAL

        is_os = os_frac > 0.05
        is_countersteering = is_os and ((delta * safe_gyro_z) <= 0.03 * abs(safe_gyro_z))

        # ---------------------------------------------------------------------
        # 9. Front Axle Kamm Friction Circle (Weight Transfer + L/R Load Split)
        # ---------------------------------------------------------------------
        static_front_frac = max(0.25, min(0.75, (-REAR_AXLE_OFFSET_M) / max(0.05, self.L)))
        a_y_meas = abs(v_yaw * safe_gyro_z) if imu_ok else 0.0
        a_y_cmd = abs(v_yaw * self.omega_tv_target)
        a_y_front = max(a_y_meas, 0.85 * a_y_cmd) if imu_ok else a_y_cmd
        fy_front = static_front_frac * VEHICLE_MASS * a_y_front

        brake_frac = 0.0
        if v_curr_val > 0.20:
            brake_deficit = v_curr_val - effective_target_v
            brake_frac = max(0.0, min(1.0, (brake_deficit - BRAKE_ENGAGE_LOW_MPS) /
                                      (BRAKE_ENGAGE_HIGH_MPS - BRAKE_ENGAGE_LOW_MPS)))
        is_braking = brake_frac > 0.01

        max_mu_g = safe_mu * GRAVITY_G
        a_x_xfer = max(-max_mu_g, min(max_mu_g, 0.75 * self.accel_fwd_filt + 0.25 * a_x_cmd))
        a_x_brk_est = min(a_x_xfer, max(-max_mu_g, 0.65 * a_x_cmd)) if a_x_cmd < 0.0 else a_x_xfer
        h_over_L = COG_HEIGHT_M / max(0.05, self.L)
        nf_min = 0.15 * VEHICLE_MASS * GRAVITY_G
        nf_max = 0.92 * VEHICLE_MASS * GRAVITY_G
        nf_drv = max(nf_min, min(nf_max, VEHICLE_MASS * (GRAVITY_G * static_front_frac - a_x_xfer * h_over_L)))
        nf_brk = max(nf_min, min(nf_max, VEHICLE_MASS * (GRAVITY_G * static_front_frac - a_x_brk_est * h_over_L)))

        cap_drv = FRONT_KAMM_MU_DRIVE * safe_mu * nf_drv
        cap_brk = FRONT_KAMM_MU_BRAKE * safe_mu * nf_brk
        fx_wh_drv = 0.5 * math.sqrt(max(0.0, cap_drv * cap_drv - fy_front * fy_front))
        fx_wh_brk = 0.5 * math.sqrt(max(0.0, cap_brk * cap_brk - fy_front * fy_front))

        v_f_kamm_drv = min(VTRQ_FULL_V, max(VTRQ_FULL_V * FRONT_DRIVE_MIN_FRAC, fx_wh_drv / WHEEL_FORCE_PER_VOLT_N))
        v_f_kamm_brk = min(VTRQ_FULL_V, max(VTRQ_FULL_V * FRONT_BRAKE_MIN_FRAC, fx_wh_brk / WHEEL_FORCE_PER_VOLT_N))

        v_f_max_base = v_f_kamm_drv if self.front_env_enabled else VTRQ_FULL_V
        v_f_min_base = -brake_frac * (v_f_kamm_brk if self.front_env_enabled else VTRQ_FULL_V)
        v_f_ff_base = min(v_ff_front_base, v_f_max_base) if (a_x_cmd > 0.0 and self.front_env_enabled) else v_ff_front_base

        if is_countersteering:
            v_f_max_base = VTRQ_FULL_V * (0.65 + 0.35 * os_frac)
            v_f_min_base = 0.0
            v_f_ff_base = max(v_ff_front_base, 1.5 + 2.5 * os_frac)
        elif is_os:
            os_brk_scale = 1.0 - 0.70 * os_frac
            v_f_max_base = min(v_f_max_base, 0.20 + 0.80 * (1.0 - os_frac))
            v_f_min_base *= os_brk_scale
            v_f_ff_base = max(v_f_min_base, v_ff_front_base * os_brk_scale) if a_x_cmd < 0.0 else 0.0
        elif us_frac > 0.0 and self.front_env_enabled:
            us_brk_scale = 1.0 - 0.50 * us_frac
            v_f_max_base *= (1.0 - 0.85 * us_frac)
            v_f_min_base *= us_brk_scale
            v_f_ff_base = (v_f_ff_base * (1.0 - us_frac)) if a_x_cmd >= 0.0 else max(v_f_min_base, v_ff_front_base * us_brk_scale)

        lat_sig = (v_yaw * safe_gyro_z + 0.35 * v_yaw * self.omega_tv_target) if imu_ok else (v_yaw * self.omega_tv_target)
        lat_load = max(0.0, min(1.0, (a_y_meas if imu_ok else a_y_cmd) / max(1.0, safe_mu * GRAVITY_G)))

        v_min_FL, v_max_FL = v_f_min_base, v_f_max_base
        v_min_FR, v_max_FR = v_f_min_base, v_f_max_base
        if self.front_env_enabled and not is_countersteering:
            inner_f_scale = 1.0 - FRONT_LAT_LOAD_TRANSFER * lat_load
            if lat_sig >= 0.0:
                v_max_FL *= inner_f_scale
                v_min_FL *= inner_f_scale
            else:
                v_max_FR *= inner_f_scale
                v_min_FR *= inner_f_scale

        v_ff_FL = max(v_min_FL, min(v_max_FL, v_f_ff_base))
        v_ff_FR = max(v_min_FR, min(v_max_FR, v_f_ff_base))

        # ---------------------------------------------------------------------
        # 10. Rear Torque Vectoring (Bounded Slip Bias + Coordinated Yaw Damping)
        # ---------------------------------------------------------------------
        delta_omega_tv = 0.0
        delta_vtrq_tv = 0.0
        if imu_ok and self.rear_tv_enabled and speed_abs >= self.v_slip_gate and abs(self.rate_limited_speed) >= 0.05:
            e_psi = (-excess_yaw) if is_os else (self.omega_tv_target - safe_gyro_z)
            e_db = 0.0
            if abs(e_psi) > TV_DEADBAND_RAD_S:
                e_db = math.copysign(abs(e_psi) - TV_DEADBAND_RAD_S, e_psi)

            tv_kd_scale = max(0.0, 1.0 - abs(delta_gyro) / 0.06)
            delta_omega_max = max(TV_SLIP_FLOOR_RAD_S, TV_SLIP_RATIO_MAX * (speed_abs / self.R_w))
            d_term_tv = (
                (tv_kd_scale * self.tv_kd_psi * self.gyro_z_dot_filt)
                if (abs(e_psi) > 0.15 or abs(self.gyro_z_dot_filt) > 3.0)
                else 0.0
            )
            delta_omega_tv = max(-delta_omega_max, min(delta_omega_max, self.tv_kp_psi * e_db - d_term_tv))
            delta_vtrq_tv = (delta_omega_tv / max(1.0, delta_omega_max)) * self.tv_max_vff

        # ---------------------------------------------------------------------
        # 11. Asymmetric Rear V_trq Bounds Across Cornering States
        # ---------------------------------------------------------------------
        if is_os:
            spin_left = (safe_gyro_z > 0.0) if abs(safe_gyro_z) > 0.05 else (excess_yaw > 0.0)
            outer_max = VTRQ_FULL_V * max(0.0, 1.0 - 1.4 * os_frac)
            inner_max = (
                (VTRQ_FULL_V * max(0.10, 0.35 * (1.0 - 0.6 * os_frac)))
                if is_countersteering
                else (VTRQ_FULL_V * 0.45)
            )
            if spin_left:
                v_min_RR, v_max_RR, v_ff_RR = 0.0, outer_max, 0.0
                v_min_RL, v_max_RL = 0.0, inner_max
                v_ff_RL = 0.0 if is_countersteering else max(0.0, min(inner_max, v_ff_rear_base - delta_vtrq_tv))
            else:
                v_min_RL, v_max_RL, v_ff_RL = 0.0, outer_max, 0.0
                v_min_RR, v_max_RR = 0.0, inner_max
                v_ff_RR = 0.0 if is_countersteering else max(0.0, min(inner_max, v_ff_rear_base + delta_vtrq_tv))
        else:
            outer_max = VTRQ_FULL_V
            outer_min = (-VTRQ_FULL_V * brake_frac) if is_braking else -1.0
            inner_max = VTRQ_FULL_V * (1.0 - 0.60 * lat_load)
            inner_min = (-VTRQ_FULL_V * brake_frac * (1.0 - 0.50 * lat_load)) if is_braking else 0.0
            if lat_sig >= 0.0:
                v_min_RL, v_max_RL = inner_min, inner_max
                v_min_RR, v_max_RR = outer_min, outer_max
            else:
                v_min_RL, v_max_RL = outer_min, outer_max
                v_min_RR, v_max_RR = inner_min, inner_max
            v_ff_RL = max(v_min_RL, min(v_max_RL, v_ff_rear_base - delta_vtrq_tv))
            v_ff_RR = max(v_min_RR, min(v_max_RR, v_ff_rear_base + delta_vtrq_tv))

        # ---------------------------------------------------------------------
        # 12. 4-Wheel Speed Allocation + Bounded Rear TV Slip Bias
        # ---------------------------------------------------------------------
        half_Wr_omega_rear = omega_cmd * (self.W_r * 0.5)
        half_Wf_omega = omega_cmd * (self.W_f * 0.5)

        v_tv_bias = delta_omega_tv * self.R_w
        v_diff_RL = (self.rate_limited_speed - half_Wr_omega_rear) - v_tv_bias
        v_diff_RR = (self.rate_limited_speed + half_Wr_omega_rear) + v_tv_bias

        is_drift_active = is_drifting or (rear_alpha < 0.99)
        if is_drift_active and self.rate_limited_speed >= 0.0 and v_ground_RL is not None and v_ground_RR is not None:
            v_RL = v_ground_RL + rear_alpha * max(0.0, v_diff_RL - v_ground_RL)
            v_RR = v_ground_RR + rear_alpha * max(0.0, v_diff_RR - v_ground_RR)
        else:
            v_RL = v_diff_RL
            v_RR = v_diff_RR

        fl_x = self.rate_limited_speed - half_Wf_omega
        fr_x = self.rate_limited_speed + half_Wf_omega
        front_y = self.L * omega_cmd
        v_FL = fl_x * math.cos(steer_left) + front_y * math.sin(steer_left)
        v_FR = fr_x * math.cos(steer_right) + front_y * math.sin(steer_right)

        # ---------------------------------------------------------------------
        # 12b. Per-Wheel Smart ABS (Layer 1: Slip Floor, Layer 2: Torque Relief)
        # ---------------------------------------------------------------------
        abs_active_mask = 0
        if self.smart_abs_enabled and is_braking and v_curr_val > ABS_ENABLE_SPEED_MPS:
            mu_t = max(0.0, min(1.0, (safe_mu - 0.50) / 0.35))
            s_base = ABS_SLIP_DUST + mu_t * (ABS_SLIP_CLEAN - ABS_SLIP_DUST)
            s_abs = s_base * (1.0 - ABS_LAT_SLIP_TAPER * lat_load)

            abs_yaw_rate = safe_gyro_z if imu_ok else omega_cmd
            fl_gx = v_curr_val - 0.5 * self.W_f * abs_yaw_rate
            fr_gx = v_curr_val + 0.5 * self.W_f * abs_yaw_rate
            front_gy = self.L * abs_yaw_rate
            v_gnd = [
                max(0.0, fl_gx * math.cos(steer_left) + front_gy * math.sin(steer_left)),
                max(0.0, fr_gx * math.cos(steer_right) + front_gy * math.sin(steer_right)),
                max(0.0, v_curr_val - 0.5 * self.W_r * abs_yaw_rate),
                max(0.0, v_curr_val + 0.5 * self.W_r * abs_yaw_rate),
            ]
            v_cmds = [v_FL, v_FR, v_RL, v_RR]
            v_mins = [v_min_FL, v_min_FR, v_min_RL, v_min_RR]
            v_ffs = [v_ff_FL, v_ff_FR, v_ff_RL, v_ff_RR]

            for i in range(4):
                if v_gnd[i] <= ABS_ENABLE_SPEED_MPS:
                    continue
                v_floor = max(0.0, min(v_gnd[i] * (1.0 - s_abs), v_gnd[i] - ABS_MIN_DROP_MPS))
                if w_act is not None and w_act[i] is not None and math.isfinite(float(w_act[i])):
                    v_floor = min(v_floor, max(0.0, float(w_act[i])))
                if active_speed_cap > 0.0:
                    v_floor = min(v_floor, active_speed_cap)
                if v_cmds[i] < v_floor:
                    v_cmds[i] = v_floor
                    abs_active_mask |= (1 << i)
                if w_act is not None and w_act[i] is not None:
                    slip_act = (v_gnd[i] - float(w_act[i])) / v_gnd[i]
                    excess = slip_act - (s_abs + ABS_RELIEF_MARGIN)
                    if excess > 0.0:
                        relief = max(0.0, 1.0 - excess / ABS_RELIEF_SPAN)
                        v_mins[i] *= relief
                        if v_ffs[i] < 0.0:
                            v_ffs[i] = max(v_mins[i], v_ffs[i] * relief)
                        abs_active_mask |= (1 << i)

            v_FL, v_FR, v_RL, v_RR = v_cmds
            v_min_FL, v_min_FR, v_min_RL, v_min_RR = v_mins
            v_ff_FL, v_ff_FR, v_ff_RL, v_ff_RR = v_ffs

        v_peak = max(abs(v_FL), abs(v_FR), abs(v_RL), abs(v_RR))
        scale = 1.0
        if v_peak > v_wheel_cap:
            scale = v_wheel_cap / v_peak
            v_FL *= scale
            v_FR *= scale
            v_RL *= scale
            v_RR *= scale

        max_omega = self.v_max / self.R_w
        omega_FL = max(-max_omega, min(max_omega, (v_FL / self.R_w) * self.motor_dir))
        omega_FR = max(-max_omega, min(max_omega, (v_FR / self.R_w) * self.motor_dir))
        omega_RL = max(-max_omega, min(max_omega, (v_RL / self.R_w) * self.motor_dir))
        omega_RR = max(-max_omega, min(max_omega, (v_RR / self.R_w) * self.motor_dir))

        return {
            "steer_left": steer_left,
            "steer_right": steer_right,
            "steer_rad": delta,
            "driver_steer_rad": self.driver_steer_rad,
            "delta_gyro_rad": delta_gyro,
            "rate_limited_v": self.rate_limited_speed,
            "v_FL": v_FL, "v_FR": v_FR, "v_RL": v_RL, "v_RR": v_RR,
            "omega_FL": omega_FL, "omega_FR": omega_FR,
            "omega_RL": omega_RL, "omega_RR": omega_RR,
            "vtrq_min_FL": v_min_FL, "vtrq_max_FL": v_max_FL, "vtrq_ff_FL": v_ff_FL,
            "vtrq_min_FR": v_min_FR, "vtrq_max_FR": v_max_FR, "vtrq_ff_FR": v_ff_FR,
            "vtrq_min_RL": v_min_RL, "vtrq_max_RL": v_max_RL, "vtrq_ff_RL": v_ff_RL,
            "vtrq_min_RR": v_min_RR, "vtrq_max_RR": v_max_RR, "vtrq_ff_RR": v_ff_RR,
            "omega_cmd": omega_cmd,
            "omega_ref": self.omega_ref,
            "omega_tv_target": self.omega_tv_target,
            "delta_omega_tv": delta_omega_tv,
            "delta_vtrq_tv": delta_vtrq_tv,
            "scale_factor": scale,
            "slip_state": self.slip_state,
            "yaw_error": yaw_error,
            "is_countersteering": is_countersteering,
            "abs_active_mask": abs_active_mask,
        }
