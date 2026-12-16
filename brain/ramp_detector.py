"""
================================================================================
  RAMP DETECTION & SPEED GOVERNOR MODULE
================================================================================
  Detects when the vehicle is ascending, traversing, or descending a ramp /
  elevation incline based on IMU pitch and tilt angles.
  When a ramp is detected, enforces RAMP_SPEED_LIMIT_MPS with hysteresis and an
  apex transition hold latch. On the flat deck after a climb a separate limit
  (BRIDGE_SPEED_LIMIT_MPS) applies until the descent starts, and never longer
  than BRIDGE_MAX_TIME_S.
================================================================================
"""

import math
from typing import Dict, Any, Optional

try:
    from .planner_config import (
        ENABLE_RAMP_DETECTION,
        RAMP_SPEED_LIMIT_MPS,
        RAMP_CLIMB_SPEED_LIMIT_MPS,
        RAMP_ENTER_PITCH_DEG,
        RAMP_ENTER_TILT_DEG,
        RAMP_EXIT_PITCH_DEG,
        RAMP_EXIT_TILT_DEG,
        RAMP_HOLD_TIME_S,
        BRIDGE_SPEED_LIMIT_MPS,
        BRIDGE_MAX_TIME_S,
        BRIDGE_MIN_CLIMB_S,
        BRIDGE_MIN_CLIMB_PITCH_DEG,
        BRIDGE_REARM_S,
    )
except ImportError:
    from planner_config import (
        ENABLE_RAMP_DETECTION,
        RAMP_SPEED_LIMIT_MPS,
        RAMP_CLIMB_SPEED_LIMIT_MPS,
        RAMP_ENTER_PITCH_DEG,
        RAMP_ENTER_TILT_DEG,
        RAMP_EXIT_PITCH_DEG,
        RAMP_EXIT_TILT_DEG,
        RAMP_HOLD_TIME_S,
        BRIDGE_SPEED_LIMIT_MPS,
        BRIDGE_MAX_TIME_S,
        BRIDGE_MIN_CLIMB_S,
        BRIDGE_MIN_CLIMB_PITCH_DEG,
        BRIDGE_REARM_S,
    )


class RampDetector:
    """
    Ramp detection and speed governance based on filtered IMU attitude.
    Replaces rollover detection to prevent unwanted countersteering and power cut
    on ramps, instead capping speed to a safe traversing limit.
    """

    def __init__(
        self,
        enabled: bool = ENABLE_RAMP_DETECTION,
        speed_limit_mps: float = RAMP_SPEED_LIMIT_MPS,
        enter_pitch_deg: float = RAMP_ENTER_PITCH_DEG,
        enter_tilt_deg: float = RAMP_ENTER_TILT_DEG,
        exit_pitch_deg: float = RAMP_EXIT_PITCH_DEG,
        exit_tilt_deg: float = RAMP_EXIT_TILT_DEG,
        hold_time_s: float = RAMP_HOLD_TIME_S,
        filter_alpha: float = 0.25,
        bridge_speed_limit_mps: float = BRIDGE_SPEED_LIMIT_MPS,
        bridge_max_time_s: float = BRIDGE_MAX_TIME_S,
        climb_speed_limit_mps: Optional[float] = None,
    ):
        self.enabled = enabled
        self.speed_limit_mps = speed_limit_mps
        if climb_speed_limit_mps is not None:
            self.climb_speed_limit_mps = float(climb_speed_limit_mps)
        elif speed_limit_mps == RAMP_SPEED_LIMIT_MPS:
            self.climb_speed_limit_mps = float(RAMP_CLIMB_SPEED_LIMIT_MPS)
        else:
            self.climb_speed_limit_mps = float(speed_limit_mps)
        self.enter_pitch_deg = enter_pitch_deg
        self.enter_tilt_deg = enter_tilt_deg
        self.exit_pitch_deg = exit_pitch_deg
        self.exit_tilt_deg = exit_tilt_deg
        self.hold_time_s = hold_time_s
        self.filter_alpha = filter_alpha
        self.bridge_speed_limit_mps = bridge_speed_limit_mps
        self.bridge_max_time_s = bridge_max_time_s
        self.reset()

    def reset(self) -> None:
        """Resets detector state and timers."""
        self.is_on_ramp = False
        self.hold_timer = 0.0
        self.filtered_pitch = 0.0
        self.filtered_roll = 0.0
        self._initialized = False
        self.bridge_timer = 0.0      # Time left at the deck limit (0 = not on the deck)
        self._incline_sign = 0       # Pitch sign of the current incline (0 = flat)
        self._incline_s = 0.0        # How long that incline has lasted
        self._climb_sign = 0         # Pitch sign of the last climb, forgotten after BRIDGE_REARM_S
        self._since_climb_s = 0.0

    def _update_bridge(self, pitch_deg: float, dt: float) -> None:
        """
        Tracks climb -> flat deck -> descent. Works for either pitch sign, because the IMU
        mounting decides which way is up: the first incline is the climb, the opposite one
        that follows it is the descent.
        """
        self.bridge_timer = max(0.0, self.bridge_timer - dt)
        if self._climb_sign and not self._incline_sign:
            self._since_climb_s += dt
            if self._since_climb_s > BRIDGE_REARM_S:
                self._climb_sign = 0

        sign = 1 if pitch_deg > 0.0 else -1
        climb_thresh = max(self.enter_pitch_deg, BRIDGE_MIN_CLIMB_PITCH_DEG)
        if abs(pitch_deg) >= climb_thresh:
            if sign != self._incline_sign:
                self._incline_sign = sign
                self._incline_s = 0.0
            self._incline_s += dt
            self.bridge_timer = 0.0
        elif self._incline_sign and (abs(pitch_deg) < self.exit_pitch_deg or sign != self._incline_sign):
            if self._incline_s >= BRIDGE_MIN_CLIMB_S:
                if self._incline_sign == -self._climb_sign:
                    self._climb_sign = 0  # That was the descent
                else:
                    self._climb_sign = self._incline_sign
                    self._since_climb_s = 0.0
                    self.bridge_timer = self.bridge_max_time_s
            self._incline_sign = 0
        elif self._incline_sign:
            self._incline_s += dt

    def update(
        self,
        pitch_rad: float,
        roll_rad: float,
        dt: float = 0.008,
    ) -> Dict[str, Any]:
        """
        Evaluates current attitude for ramp traversal.

        Args:
            pitch_rad: Vehicle pitch angle in radians (either sign may be nose up)
            roll_rad: Vehicle roll angle in radians (+ = lean right, - = lean left)
            dt: Timestep duration (seconds)

        Returns:
            Dictionary with ramp detection state, speed limit, and attitude angles.
        """
        if not self._initialized:
            self.filtered_pitch = pitch_rad
            self.filtered_roll = roll_rad
            self._initialized = True
        else:
            # Low-pass filter to reject high-frequency suspension vibration / bumps
            a = self.filter_alpha
            self.filtered_pitch = a * pitch_rad + (1.0 - a) * self.filtered_pitch
            self.filtered_roll = a * roll_rad + (1.0 - a) * self.filtered_roll

        pitch_deg = abs(math.degrees(self.filtered_pitch))
        roll_deg = abs(math.degrees(self.filtered_roll))
        tilt_deg = math.degrees(math.hypot(self.filtered_pitch, self.filtered_roll))

        if not self.enabled:
            return {
                "is_on_ramp": False,
                "speed_limit": self.speed_limit_mps,
                "pitch_deg": round(pitch_deg, 2),
                "roll_deg": round(roll_deg, 2),
                "tilt_deg": round(tilt_deg, 2),
                "hold_timer": 0.0,
            }

        # Check entry trigger: pitch or tilt exceeds entry threshold
        is_incline = (pitch_deg >= self.enter_pitch_deg) or (tilt_deg >= self.enter_tilt_deg)
        above_exit = (pitch_deg >= self.exit_pitch_deg) or (tilt_deg >= self.exit_tilt_deg)

        if is_incline:
            self.is_on_ramp = True
            self.hold_timer = self.hold_time_s
        elif self.is_on_ramp:
            if above_exit:
                # Still above exit hysteresis floor: keep full hold armed against brief dips
                self.hold_timer = self.hold_time_s
            elif self.hold_timer > 0.0:
                # Latch hold: maintain ramp mode while transitioning across flat apex or leaving ramp
                self.hold_timer = max(0.0, self.hold_timer - dt)
                if self.hold_timer <= 0.0:
                    self.is_on_ramp = False
            else:
                self.is_on_ramp = False

        filtered_pitch_deg = math.degrees(self.filtered_pitch)
        self._update_bridge(filtered_pitch_deg, dt)
        on_bridge = self.bridge_timer > 0.0

        if on_bridge:
            active_limit = self.bridge_speed_limit_mps
        else:
            pitch_sign = 1 if filtered_pitch_deg > 0.0 else (-1 if filtered_pitch_deg < 0.0 else 0)
            is_descent = (self._climb_sign != 0) and (pitch_sign == -self._climb_sign)
            is_climb = (not is_descent) and (pitch_deg >= self.exit_pitch_deg)
            active_limit = self.climb_speed_limit_mps if is_climb else self.speed_limit_mps

        return {
            "is_on_ramp": self.is_on_ramp or on_bridge,
            "speed_limit": active_limit,
            "pitch_deg": round(pitch_deg, 2),
            "roll_deg": round(roll_deg, 2),
            "tilt_deg": round(tilt_deg, 2),
            "hold_timer": round(self.hold_timer, 3),
        }


# Backwards compatibility alias
AntiRolloverController = RampDetector
