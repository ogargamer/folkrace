"""
================================================================================
  FOLKRACE ONLINE TIRE-FRICTION (MU) ESTIMATOR
================================================================================
  Lightweight 60 Hz online grip estimator running inside AutonomousBrain.
  Starts each heat at clean-silicone grip (mu_clean ~ 0.92) and adapts smoothly
  downward when sustained lateral/combined tire saturation is confirmed, with
  slow upward floor correction during clean high-g cornering.

  Design Principles:
    - Uses low-pass filtered planar acceleration hypot(a_fwd_f, a_lat_f) from
      gravity-removed IMU linear acceleration (never v * gyro_z, which inflates
      during oversteer, and never lateral-only, which misfires under combined
      braking + cornering).
    - Sign-invariant to lateral accelerometer convention (works identically on
      ESP32 BNO086 +Left and Webots Accelerometer +Right).
    - Immune to 3WD torque limits and motor back-EMF limits: straight-line
      acceleration shortfall never triggers downward mu decay.
    - Hard freeze gates protect against wall rubs (f_tof < 0.25 m), shield
      swerves, recovery maneuvers, ramps/tilts, low speed, and steering flicks.
    - Demonstrated grip bounds the estimate from below: planar acceleration the
      tires held for PROOF_SUSTAIN_S proves mu was at least that much, so slip
      flags raised well inside the grip limit cannot talk mu down. The proof
      fades with time, and quickly while the tires are overloaded and deliver
      less, so a genuinely slippery surface still pulls mu down.
    - Supports shadow mode (estimate + log without modifying planner mu).
================================================================================
"""

from __future__ import annotations

import math
from collections import deque
from typing import Any, Deque, Dict, Optional, Tuple

try:
    from .planner_config import (
        GRAVITY_G,
        TRACTION_EST_PROOF_FADE_RATE,
        TRACTION_EST_PROOF_BREAK_RATE,
        WHEELBASE,
        MAX_STEERING_RAD,
        TRACTION_EST_ENABLED,
        TRACTION_EST_SHADOW_MODE,
        TRACTION_EST_MU_CLEAN,
        TRACTION_EST_MU_MIN,
        TRACTION_EST_MU_MAX,
        TRACTION_EST_MAX_DOWN_RATE,
        TRACTION_EST_MAX_UP_RATE,
        TRACTION_EST_DOWN_CONFIRM_S,
        TRACTION_EST_UP_CONFIRM_S,
        TRACTION_EST_DOWN_MARGIN,
        TRACTION_EST_UP_MARGIN,
    )
except ImportError:
    from planner_config import (
        GRAVITY_G,
        TRACTION_EST_PROOF_FADE_RATE,
        TRACTION_EST_PROOF_BREAK_RATE,
        WHEELBASE,
        MAX_STEERING_RAD,
        TRACTION_EST_ENABLED,
        TRACTION_EST_SHADOW_MODE,
        TRACTION_EST_MU_CLEAN,
        TRACTION_EST_MU_MIN,
        TRACTION_EST_MU_MAX,
        TRACTION_EST_MAX_DOWN_RATE,
        TRACTION_EST_MAX_UP_RATE,
        TRACTION_EST_DOWN_CONFIRM_S,
        TRACTION_EST_UP_CONFIRM_S,
        TRACTION_EST_DOWN_MARGIN,
        TRACTION_EST_UP_MARGIN,
    )


# Steering-command to chassis yaw response lag (~80-100 ms measured on real car; matches planner_config.py)
YAW_REF_TAU_S = 0.085          # 85 ms chassis + servo yaw buildup lag
YAW_REF_UNWIND_TAU_S = 0.080   # 80 ms yaw unwind lag (prevents false oversteer on corner exit)
ACCEL_LPF_TAU_S = 0.045        # ~3.5 Hz 1st-order LPF on planar linear acceleration
GYRO_LPF_TAU_S = 0.025         # ~6.4 Hz light LPF on gyro_z to reject single-tick spikes
EDIFF_STEER_GRIP_MARGIN = 1.25 # Match electronic_diff.cpp kSteerGripMargin
EDIFF_PEAK_FRONT_SLIP_RAD = 0.16  # Match electronic_diff.cpp kPeakFrontSlipRad

# Freeze-gate thresholds
FREEZE_MIN_F_TOF_M = 0.25
FREEZE_MAX_PITCH_DEG = 5.0
FREEZE_MAX_ROLL_DEG = 10.0
FREEZE_MIN_SPEED_MPS = 1.00
FREEZE_MAX_STEER_RATE_RAD_S = 5.00  # Reject rapid steering flicks/reversals without killing mid-corner MPC modulation
FREEZE_POST_RAMP_S = 0.30      # Settle window after ramp/tilt exit (rejects landing bounce/unload)
FREEZE_POST_SHIELD_S = 0.15    # Settle window after shield swerve release
FREEZE_POST_STEER_TRANSIENT_S = 0.10  # Servo + chassis settle window after rapid steering reversal

# Saturation & plausibility thresholds
MIN_PLANAR_ACCEL_MPS2 = 1.00   # >= ~0.10 g floor rejects offline/zeroed IMU or airborne spin
US_MIN_STEER_RAD = 0.08        # ~4.6 deg min steering demand (matches electronic_diff.cpp; catches high-speed dusty push)
US_MIN_OMEGA_KIN_RAD_S = 1.20  # min expected yaw rate (prevents straight-line 3WD false trips)
US_DEFICIT_ABS_RAD_S = 0.80    # min absolute yaw-rate deficit (rad/s)
US_DEFICIT_REL_FRAC = 0.38     # min relative yaw-rate deficit (above normal ~15-30% clean tire slip compliance)
OS_EXCESS_ABS_RAD_S = 0.95     # fallback oversteer yaw excess threshold (matches ediff)
OS_EXCESS_REL_FRAC = 0.40      # fallback oversteer relative threshold
OS_MIN_GYRO_RAD_S = 1.00       # min filtered yaw rate for ESP32 OVERSTEER flag (rejects S-curve zero-crossings)
UP_MIN_STEER_RAD = 0.08        # min steering angle for upward floor correction
UP_MIN_GYRO_RAD_S = 0.80       # min yaw rate for upward floor correction

# Demonstrated-grip proof & impact shock blanking
PROOF_SUSTAIN_S = 0.10         # planar g must be held this long; shorter peaks are bumps, not grip
PROOF_IMPACT_MPS2 = 28.0       # raw planar accel beyond cornering vibration (~2.85 g): landing/contact shock
PROOF_IMPACT_BLANK_S = 0.20    # freeze adaptation & blank proof until accel LPF and suspension settle
PROOF_BREAK_FRAC = 0.80        # overloaded tires delivering less than this share of the proof contradict it


def _clamp(val: float, lo: float, hi: float) -> float:
    return lo if val < lo else (hi if val > hi else val)


class OnlineTractionEstimator:
    """
    60 Hz online tire-friction (mu_est) estimator with freeze gates,
    asymmetric rate-capped adaptation, and shadow-mode support.
    """

    def __init__(
        self,
        enabled: bool = TRACTION_EST_ENABLED,
        shadow_mode: bool = TRACTION_EST_SHADOW_MODE,
        mu_clean: float = TRACTION_EST_MU_CLEAN,
        mu_min: float = TRACTION_EST_MU_MIN,
        mu_max: float = TRACTION_EST_MU_MAX,
        max_down_rate: float = TRACTION_EST_MAX_DOWN_RATE,
        max_up_rate: float = TRACTION_EST_MAX_UP_RATE,
        down_confirm_s: float = TRACTION_EST_DOWN_CONFIRM_S,
        up_confirm_s: float = TRACTION_EST_UP_CONFIRM_S,
        down_margin: float = TRACTION_EST_DOWN_MARGIN,
        up_margin: float = TRACTION_EST_UP_MARGIN,
        down_tau_s: float = 0.50,
        up_tau_s: float = 1.25,
        wheelbase_m: float = WHEELBASE,
        gravity_g: float = GRAVITY_G,
        max_steer_rad: float = MAX_STEERING_RAD,
        proof_fade_rate: float = TRACTION_EST_PROOF_FADE_RATE,
        proof_break_rate: float = TRACTION_EST_PROOF_BREAK_RATE,
    ):
        self.enabled: bool = bool(enabled)
        self.shadow_mode: bool = bool(shadow_mode)
        self.mu_min: float = max(0.20, float(mu_min))
        self.mu_max: float = max(self.mu_min + 0.05, float(mu_max))
        self.mu_clean: float = _clamp(float(mu_clean), self.mu_min, self.mu_max)

        self.max_down_rate: float = max(0.005, float(max_down_rate))
        self.max_up_rate: float = max(0.002, float(max_up_rate))
        self.down_confirm_s: float = max(0.01, float(down_confirm_s))
        self.up_confirm_s: float = max(0.02, float(up_confirm_s))
        self.down_margin: float = max(0.0, float(down_margin))
        self.up_margin: float = max(0.0, float(up_margin))
        self.down_tau_s: float = max(0.10, float(down_tau_s))
        self.up_tau_s: float = max(0.10, float(up_tau_s))
        self.wheelbase_m: float = max(0.05, float(wheelbase_m))
        self.gravity_g: float = max(1.0, float(gravity_g))
        self.max_steer_rad: float = max(0.10, float(max_steer_rad))
        self.proof_sustain_s: float = max(PROOF_SUSTAIN_S, self.up_confirm_s)
        self.proof_fade_rate: float = max(0.0, float(proof_fade_rate))
        self.proof_break_rate: float = max(0.0, float(proof_break_rate))

        self.reset()

    def reset(self, mu_clean: Optional[float] = None) -> None:
        """Resets mu_est to clean-tire baseline and clears all filters and timers (heat start)."""
        if mu_clean is not None:
            self.mu_clean = _clamp(float(mu_clean), self.mu_min, self.mu_max)
        self.mu_est: float = self.mu_clean
        self.mu_obs: float = self.mu_clean
        self.a_fwd_f: float = 0.0
        self.a_lat_f: float = 0.0
        self.a_planar: float = 0.0
        self.gyro_z_f: float = 0.0
        self.omega_kin_lag: float = 0.0
        self._prev_steer_cmd: Optional[float] = None
        self._accel_init: bool = False
        self._sat_timer_s: float = 0.0
        self._up_timer_s: float = 0.0
        self._last_sat_type: str = ""
        self.mu_proof: float = 0.0  # 0 = nothing demonstrated yet
        self._proof_run_s: float = 0.0
        self._proof_window: Deque[Tuple[float, float]] = deque()  # (age marker, planar g)
        self._impact_blank_s: float = 0.0
        self._post_ramp_freeze_s: float = 0.0
        self._post_shield_freeze_s: float = 0.0
        self._post_steer_freeze_s: float = 0.0
        self.sat_state: str = "NONE"
        self.frozen: bool = True
        self.freeze_reason: str = "init"
        self.updates_down: int = 0
        self.updates_up: int = 0
        self._last_telemetry: Dict[str, Any] = self.get_telemetry_dict()

    def _clear_proof_window(self) -> None:
        self._proof_window.clear()
        self._proof_run_s = 0.0

    def _update_proof(self, overloaded: bool, dt: float) -> None:
        """Raises mu_proof to the planar g held for proof_sustain_s, otherwise fades it."""
        g_now = self.a_planar / self.gravity_g
        rate = self.proof_fade_rate
        if overloaded and g_now < PROOF_BREAK_FRAC * self.mu_proof:
            rate = self.proof_break_rate
        self.mu_proof = max(0.0, self.mu_proof - rate * dt)

        if self._impact_blank_s > 0.0:
            self._clear_proof_window()
            return
        self._proof_run_s += dt
        self._proof_window.append((self._proof_run_s, g_now))
        while self._proof_window and self._proof_window[0][0] < self._proof_run_s - self.proof_sustain_s + 1e-9:
            self._proof_window.popleft()
        if self._proof_run_s >= self.proof_sustain_s:
            held_g = min(g for _, g in self._proof_window)
            self.mu_proof = max(self.mu_proof, min(held_g, self.mu_max))

    def get_telemetry_dict(self) -> Dict[str, Any]:
        """Returns compact telemetry dictionary for HUD, debug_recorder, and unit tests."""
        return {
            "enabled": bool(self.enabled),
            "shadow_mode": bool(self.shadow_mode),
            "mu_est": round(float(self.mu_est), 4),
            "mu_obs": round(float(self.mu_obs), 4),
            "mu_clean": round(float(self.mu_clean), 3),
            "mu_proof": round(float(self.mu_proof), 4),
            "a_planar": round(float(self.a_planar), 3),
            "a_fwd_f": round(float(self.a_fwd_f), 3),
            "a_lat_f": round(float(self.a_lat_f), 3),
            "omega_kin_lag": round(float(self.omega_kin_lag), 3),
            "gyro_z_f": round(float(self.gyro_z_f), 3),
            "sat_state": self.sat_state,
            "sat_timer_ms": round(self._sat_timer_s * 1000.0, 1),
            "up_timer_ms": round(self._up_timer_s * 1000.0, 1),
            "frozen": bool(self.frozen),
            "freeze_reason": self.freeze_reason,
            "updates_down": int(self.updates_down),
            "updates_up": int(self.updates_up),
        }

    def update(
        self,
        v_est: float,
        steer_cmd_rad: float,
        gyro_z_rad_s: float,
        accel_fwd: Optional[float],
        accel_lat: Optional[float],
        slip_state: Optional[str] = None,
        f_tof_m: float = 2.40,
        shield_active: bool = False,
        recovery_state: str = "NORMAL_DRIVE",
        is_on_ramp: bool = False,
        pitch_deg: float = 0.0,
        roll_deg: float = 0.0,
        dt: float = 1.0 / 60.0,
        effective_mu: Optional[float] = None,
    ) -> Dict[str, Any]:
        """
        Executes one 60 Hz traction estimation step.

        Always updates signal LPFs so states remain continuous across freeze
        windows, then checks freeze gates before updating mu_est.
        """
        safe_dt = float(dt) if (dt is not None and math.isfinite(dt) and dt > 1e-5) else (1.0 / 60.0)
        safe_dt = min(safe_dt, 0.10)

        v_val = float(v_est) if math.isfinite(v_est) else 0.0
        raw_steer_val = float(steer_cmd_rad) if math.isfinite(steer_cmd_rad) else 0.0
        gyro_val = float(gyro_z_rad_s) if math.isfinite(gyro_z_rad_s) else 0.0

        # 0. Mirror electronic_diff speed-dependent steering cap so clipped high-speed
        # commands do not inflate omega_kin and cause false understeer triggers.
        steer_val = _clamp(raw_steer_val, -self.max_steer_rad, self.max_steer_rad)
        mu_cap_ref = float(effective_mu) if (effective_mu is not None and math.isfinite(effective_mu)) else self.mu_est
        mu_cap_ref = max(0.20, mu_cap_ref)
        if abs(v_val) > 0.50:
            delta_grip = math.atan(
                (EDIFF_STEER_GRIP_MARGIN * mu_cap_ref * self.gravity_g * self.wheelbase_m)
                / (v_val * v_val)
            )
            steer_cap_rad = min(self.max_steer_rad, delta_grip + EDIFF_PEAK_FRONT_SLIP_RAD)
            steer_val = _clamp(steer_val, -steer_cap_rad, steer_cap_rad)

        # 1. Steering transient rate (computed on effective capped driver steer)
        if self._prev_steer_cmd is None:
            steer_rate = 0.0
        else:
            steer_rate = abs(steer_val - self._prev_steer_cmd) / safe_dt
        self._prev_steer_cmd = steer_val

        # 2. Lagged kinematic yaw rate matching electronic_diff.cpp (55 ms buildup / 20 ms unwind)
        omega_kin = (v_val * math.tan(steer_val)) / self.wheelbase_m
        is_unwinding = (abs(omega_kin) < abs(self.omega_kin_lag)) or (omega_kin * self.omega_kin_lag < 0.0)
        tau_yaw = YAW_REF_UNWIND_TAU_S if is_unwinding else YAW_REF_TAU_S
        alpha_yaw = safe_dt / (tau_yaw + safe_dt)
        self.omega_kin_lag += alpha_yaw * (omega_kin - self.omega_kin_lag)

        # 3. Lightly filtered gyro_z
        alpha_gyro = safe_dt / (GYRO_LPF_TAU_S + safe_dt)
        self.gyro_z_f += alpha_gyro * (gyro_val - self.gyro_z_f)

        # 4. Low-pass filtered planar linear acceleration (never v * gyro_z, never lat-only)
        has_valid_accel = (
            accel_fwd is not None
            and accel_lat is not None
            and math.isfinite(accel_fwd)
            and math.isfinite(accel_lat)
        )
        if has_valid_accel:
            af = float(accel_fwd)
            al = float(accel_lat)
            if not self._accel_init:
                self.a_fwd_f = af
                self.a_lat_f = al
                self._accel_init = True
            else:
                alpha_a = safe_dt / (ACCEL_LPF_TAU_S + safe_dt)
                self.a_fwd_f += alpha_a * (af - self.a_fwd_f)
                self.a_lat_f += alpha_a * (al - self.a_lat_f)
            self.a_planar = math.hypot(self.a_fwd_f, self.a_lat_f)
            self.mu_obs = _clamp(self.a_planar / self.gravity_g, self.mu_min, self.mu_max)
            if math.hypot(af, al) > PROOF_IMPACT_MPS2:
                self._impact_blank_s = PROOF_IMPACT_BLANK_S
            else:
                self._impact_blank_s = max(0.0, self._impact_blank_s - safe_dt)

        if not self.enabled:
            self._sat_timer_s = 0.0
            self._up_timer_s = 0.0
            self.sat_state = "DISABLED"
            self.frozen = True
            self.freeze_reason = "disabled"
            self._last_telemetry = self.get_telemetry_dict()
            return self._last_telemetry

        # 5. Freeze Gates
        rec_upper = str(recovery_state or "NORMAL_DRIVE").upper()
        is_normal_drive = rec_upper in ("NORMAL_DRIVE", "DRIVE", "STUCKRECOVERYSTATE.NORMAL_DRIVE")

        is_ramp_tilt = (
            bool(is_on_ramp)
            or abs(float(pitch_deg)) >= FREEZE_MAX_PITCH_DEG
            or abs(float(roll_deg)) >= FREEZE_MAX_ROLL_DEG
        )
        if is_ramp_tilt:
            self._post_ramp_freeze_s = FREEZE_POST_RAMP_S
        else:
            self._post_ramp_freeze_s = max(0.0, self._post_ramp_freeze_s - safe_dt)

        if bool(shield_active):
            self._post_shield_freeze_s = FREEZE_POST_SHIELD_S
        else:
            self._post_shield_freeze_s = max(0.0, self._post_shield_freeze_s - safe_dt)

        is_steer_transient = steer_rate > FREEZE_MAX_STEER_RATE_RAD_S
        if is_steer_transient:
            self._post_steer_freeze_s = FREEZE_POST_STEER_TRANSIENT_S
        else:
            self._post_steer_freeze_s = max(0.0, self._post_steer_freeze_s - safe_dt)

        freeze_reason = ""
        if not has_valid_accel:
            freeze_reason = "no_accel"
        elif float(f_tof_m) < FREEZE_MIN_F_TOF_M:
            freeze_reason = "close_tof"
        elif bool(shield_active):
            freeze_reason = "shield"
        elif not is_normal_drive:
            freeze_reason = "recovery"
        elif is_ramp_tilt:
            freeze_reason = "ramp_tilt"
        elif v_val < FREEZE_MIN_SPEED_MPS:
            freeze_reason = "low_speed"
        elif is_steer_transient:
            freeze_reason = "steer_transient"
        elif self._impact_blank_s > 0.0:
            freeze_reason = "impact_shock"
        elif self._post_ramp_freeze_s > 0.0:
            freeze_reason = "post_ramp"
        elif self._post_shield_freeze_s > 0.0:
            freeze_reason = "post_shield"
        elif self._post_steer_freeze_s > 0.0:
            freeze_reason = "steer_transient"

        if freeze_reason:
            self._sat_timer_s = 0.0
            self._up_timer_s = 0.0
            self._last_sat_type = ""
            self._clear_proof_window()
            self.sat_state = "NONE"
            self.frozen = True
            self.freeze_reason = freeze_reason
            self._last_telemetry = self.get_telemetry_dict()
            return self._last_telemetry

        self.frozen = False
        self.freeze_reason = ""

        # 6. Saturation Classification (Oversteer & Understeer)
        slip_upper = str(slip_state or "NORMAL").upper()
        slip_is_oversteer = any(k in slip_upper for k in ("OVERSTEER", "SPIN")) and (abs(self.gyro_z_f) >= OS_MIN_GYRO_RAD_S)
        slip_is_understeer = ("UNDERSTEER" in slip_upper)
        slip_is_normal = (not slip_is_oversteer) and (not slip_is_understeer)

        # Fallback kinematic oversteer check (when slip_state is unavailable or lagging)
        if self.omega_kin_lag > 0.10:
            excess_yaw = max(0.0, self.gyro_z_f - self.omega_kin_lag) if self.gyro_z_f >= 0.0 else abs(self.gyro_z_f)
        elif self.omega_kin_lag < -0.10:
            excess_yaw = max(0.0, self.omega_kin_lag - self.gyro_z_f) if self.gyro_z_f <= 0.0 else abs(self.gyro_z_f)
        else:
            excess_yaw = abs(self.gyro_z_f)
        os_thresh = max(OS_EXCESS_ABS_RAD_S, OS_EXCESS_REL_FRAC * abs(self.omega_kin_lag))
        kin_oversteer = (excess_yaw > os_thresh) and (abs(self.gyro_z_f) > 1.35)
        is_oversteer = slip_is_oversteer or kin_oversteer

        # Understeer deficit check (gated on meaningful steering + expected yaw so 3WD/back-EMF cannot trip)
        is_understeer = False
        if (not is_oversteer) and abs(steer_val) >= US_MIN_STEER_RAD and abs(self.omega_kin_lag) >= US_MIN_OMEGA_KIN_RAD_S:
            turn_sign = 1.0 if self.omega_kin_lag >= 0.0 else -1.0
            us_deficit = (self.omega_kin_lag - self.gyro_z_f) * turn_sign
            us_thresh = max(US_DEFICIT_ABS_RAD_S, US_DEFICIT_REL_FRAC * abs(self.omega_kin_lag))
            if us_deficit >= us_thresh:
                is_understeer = True

        # 7. Demonstrated grip: refresh, or let it fade / break
        plausible_accel = (self.a_planar >= MIN_PLANAR_ACCEL_MPS2)
        demand_g = abs(v_val * self.omega_kin_lag) / self.gravity_g
        overloaded = (is_oversteer or is_understeer) and plausible_accel and demand_g >= self.mu_proof
        self._update_proof(overloaded, safe_dt)
        mu_floor = max(self.mu_min, min(self.mu_proof, self.mu_max))

        # 8. Asymmetric Adaptation
        if (
            (is_oversteer or is_understeer)
            and plausible_accel
            and self.mu_est > mu_floor
            and (self.mu_obs < self.mu_est - self.down_margin)
        ):
            cur_sat = "OVERSTEER" if is_oversteer else "UNDERSTEER"
            if cur_sat != self._last_sat_type:
                self._sat_timer_s = 0.0
                self._last_sat_type = cur_sat
            self.sat_state = cur_sat
            self._sat_timer_s += safe_dt
            self._up_timer_s = 0.0
            if self._sat_timer_s >= self.down_confirm_s:
                gap = self.mu_est - self.mu_obs
                raw_drop = (safe_dt / self.down_tau_s) * gap
                max_drop = self.max_down_rate * safe_dt
                step_drop = min(gap, min(raw_drop, max_drop))
                if step_drop > 0.0:
                    self.mu_est = _clamp(self.mu_est - step_drop, mu_floor, self.mu_max)
                    self.updates_down += 1
        elif self.mu_est < mu_floor:
            # More grip was demonstrated than we believe in: climb at the capped rate.
            self.sat_state = "PROVEN_GRIP"
            self._sat_timer_s = 0.0
            self._up_timer_s = 0.0
            self._last_sat_type = ""
            self.mu_est = min(mu_floor, self.mu_est + self.max_up_rate * safe_dt)
            self.updates_up += 1
        elif (
            (not is_oversteer)
            and (not is_understeer)
            and slip_is_normal
            and abs(steer_val) >= UP_MIN_STEER_RAD
            and abs(self.gyro_z_f) >= UP_MIN_GYRO_RAD_S
            and (self.mu_obs > self.mu_est + self.up_margin)
        ):
            self.sat_state = "CLEAN_HIGH_G"
            self._up_timer_s += safe_dt
            self._sat_timer_s = 0.0
            self._last_sat_type = ""
            if self._up_timer_s >= self.up_confirm_s:
                gap = self.mu_obs - self.mu_est
                raw_rise = (safe_dt / self.up_tau_s) * gap
                max_rise = self.max_up_rate * safe_dt
                step_rise = min(gap, min(raw_rise, max_rise))
                if step_rise > 0.0:
                    self.mu_est = _clamp(self.mu_est + step_rise, self.mu_min, self.mu_max)
                    self.updates_up += 1
        else:
            # Clean cornering within grip, or combined braking+cornering where planar a/g >= mu_est
            self.sat_state = "SAT_AT_GRIP" if (is_oversteer or is_understeer) else "NONE"
            self._sat_timer_s = 0.0
            self._up_timer_s = 0.0
            self._last_sat_type = ""

        self._last_telemetry = self.get_telemetry_dict()
        return self._last_telemetry
