"""
================================================================================
  ZERO-CHEATING SENSOR FUSION: 4-WHEEL ENCODERS + BNO08X IMU (120 Hz)
  Computes true forward velocity, yaw rate, and heading without Supervisor shortcuts.
  Features:
    - 4-Wheel Differential Kinematics with 40% Ackermann Steer Projection
    - Median-of-4 Outlier Rejection (robust against single-wheel spin / lift)
    - Real-Time Wheel Slip Detection (Gyro vs Differential Cross-Check)
    - Adaptive Traction-Aware Complementary Filter
    - Standstill & Bidirectional Crash Impact Handlers
================================================================================
"""

import math
from typing import Dict, Optional, Tuple


class IMUEncoderFusion:
    """
    Fuses 4-wheel rotational encoders (PositionSensor) with BNO08x IMU
    (accelerometer, gyroscope, and inertial unit) at 120 Hz.
    """

    def __init__(
        self,
        wheel_radius: float = 0.0275,
        track_rear: float = 0.1130,
        track_front: float = 0.0980,
        wheelbase: float = 0.1325,
        dt: float = 1.0 / 120.0,
    ):
        self.wheel_radius = wheel_radius
        self.track_rear = track_rear
        self.track_front = track_front
        self.wheelbase = wheelbase
        self.dt = dt

        # Encoder state tracking (radians)
        self._prev_pos: Dict[str, Optional[float]] = {
            "FL": None,
            "FR": None,
            "RL": None,
            "RR": None,
        }

        # Filtered kinematic state
        self.v_est: float = 0.0
        self.v_wheels: float = 0.0
        self.v_rear: float = 0.0
        self.v_front: float = 0.0
        self.wheel_speeds: Tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
        self.slip_ratio: float = 0.0
        self.yaw: float = 0.0
        self.yaw_rate: float = 0.0
        self.roll: float = 0.0
        self.pitch: float = 0.0
        self.roll_rate: float = 0.0
        self.pitch_rate: float = 0.0
        self.tilt_mag: float = 0.0
        self.a_forward: float = 0.0
        self.a_lateral: float = 0.0
        self.a_up: float = 0.0
        self.total_distance_m: float = 0.0

        # Hardware devices
        self.encoders: Dict[str, any] = {}
        self.imu_dev = None
        self.gyro_dev = None
        self.accel_dev = None

    def reset(self) -> None:
        """Resets fusion internal kinematic state and encoder baseline."""
        self._prev_pos = {
            "FL": None,
            "FR": None,
            "RL": None,
            "RR": None,
        }
        self.v_est = 0.0
        self.v_wheels = 0.0
        self.v_rear = 0.0
        self.v_front = 0.0
        self.wheel_speeds = (0.0, 0.0, 0.0, 0.0)
        self.slip_ratio = 0.0
        self.yaw = 0.0
        self.yaw_rate = 0.0
        self.roll = 0.0
        self.pitch = 0.0
        self.roll_rate = 0.0
        self.pitch_rate = 0.0
        self.tilt_mag = 0.0
        self.a_forward = 0.0
        self.a_lateral = 0.0
        self.a_up = 0.0
        self.total_distance_m = 0.0

    def attach_devices(
        self,
        encoders: Dict[str, any],
        imu_dev: Optional[any] = None,
        gyro_dev: Optional[any] = None,
        accel_dev: Optional[any] = None,
    ):
        """Attaches initialized Webots device handles."""
        self.encoders = encoders
        self.imu_dev = imu_dev
        self.gyro_dev = gyro_dev
        self.accel_dev = accel_dev

    @property
    def roll_deg(self) -> float:
        return math.degrees(self.roll)

    @property
    def pitch_deg(self) -> float:
        return math.degrees(self.pitch)

    @property
    def tilt_mag_deg(self) -> float:
        return math.degrees(self.tilt_mag)

    def update(
        self,
        dt: Optional[float] = None,
        steer_rad: float = 0.0,
        front_vtrq_avg: float = 0.0,
        rear_vtrq_avg: float = 0.0,
    ) -> Tuple[float, float, float]:
        """
        Executes one 120 Hz fusion cycle matching ESP32 sensor_fusion.cpp (4WD).

        Args:
            dt: Timestep duration (seconds)
            steer_rad: Current active steering angle of the front wheels (radians)
            front_vtrq_avg: Average front-axle torque voltage command (V)
            rear_vtrq_avg: Average rear-axle torque voltage command (V)

        Returns:
            Tuple[float, float, float]: (v_est [m/s], yaw_rate [rad/s], yaw [rad])
        """
        step_dt = dt if (dt is not None and dt > 0.0) else self.dt

        # 1. Read 4 wheel encoders and compute rotational speeds (rad/s)
        wheel_omegas = {}
        for key in ["FL", "FR", "RL", "RR"]:
            dev = self.encoders.get(key)
            if dev is not None:
                curr_p = float(dev.getValue())
                prev_p = self._prev_pos[key]
                if prev_p is not None:
                    dp = curr_p - prev_p
                    if abs(dp) > 50.0:  # Catch rare resets or anomalies
                        dp = 0.0
                    omega = dp / step_dt
                else:
                    omega = 0.0
                self._prev_pos[key] = curr_p
                wheel_omegas[key] = omega
            else:
                wheel_omegas[key] = 0.0

        # 2. Derive linear rolling speed along wheel heading (m/s)
        # Folkrace motor direction convention: negative motor angle pushes vehicle forward
        v_rl = -wheel_omegas["RL"] * self.wheel_radius
        v_rr = -wheel_omegas["RR"] * self.wheel_radius
        v_fl = -wheel_omegas["FL"] * self.wheel_radius
        v_fr = -wheel_omegas["FR"] * self.wheel_radius
        self.wheel_speeds = (v_fl, v_fr, v_rl, v_rr)

        # 3. Read IMU Gyroscope (body frame: +X Pitch, +Y Roll, +Z Yaw)
        gyro_z = 0.0
        gyro_roll = 0.0
        gyro_pitch = 0.0
        if self.gyro_dev is not None:
            raw_gyro = self.gyro_dev.getValues()
            if raw_gyro and len(raw_gyro) >= 3:
                gyro_pitch = float(raw_gyro[0])
                gyro_roll = float(raw_gyro[1])
                gyro_z = float(raw_gyro[2])
        self.yaw_rate = gyro_z
        self.roll_rate = gyro_roll
        self.pitch_rate = gyro_pitch

        # 4. Read Inertial Unit (Euler angles: +X pitch, +Y roll, +Z yaw in ENU vehicle frame)
        g_lat = 0.0
        g_fwd = 0.0
        g_up = 9.80665
        if self.imu_dev is not None:
            rpy = self.imu_dev.getRollPitchYaw()
            if rpy and len(rpy) >= 3:
                # In robot body (+Y Forward, +X Right, +Z Up):
                # rpy[1] is rotation around Y (longitudinal roll / bank)
                # rpy[0] is rotation around X (transverse pitch)
                # rpy[2] is rotation around Z (heading yaw)
                self.pitch = float(rpy[0])
                self.roll = float(rpy[1])
                self.yaw = float(rpy[2])
                self.tilt_mag = float(math.hypot(self.roll, self.pitch))

            # Project world upward reaction (+g along world +Z) into robot body frame
            # so Webots Accelerometer matches BNO086 gravity-removed LINEAR_ACCELERATION.
            quat = self.imu_dev.getQuaternion() if hasattr(self.imu_dev, "getQuaternion") else None
            if quat and len(quat) >= 4:
                qx, qy, qz, qw = float(quat[0]), float(quat[1]), float(quat[2]), float(quat[3])
                g_lat = 9.80665 * 2.0 * (qx * qz - qw * qy)
                g_fwd = 9.80665 * 2.0 * (qy * qz + qw * qx)
                g_up = 9.80665 * (1.0 - 2.0 * (qx * qx + qy * qy))
            else:
                g_lat = -9.80665 * math.sin(self.roll)
                g_fwd = 9.80665 * math.sin(self.pitch) * math.cos(self.roll)
                g_up = 9.80665 * math.cos(self.pitch) * math.cos(self.roll)

        # 5. Read IMU Accelerometer (local robot body: +Y is Forward, +X is Right, +Z is Up)
        # Subtract gravity specific-force projection to obtain pure linear acceleration.
        a_fwd = 0.0
        a_lat = 0.0
        a_up = 0.0
        if self.accel_dev is not None:
            raw_accel = self.accel_dev.getValues()
            if raw_accel and len(raw_accel) >= 3:
                a_lat = float(raw_accel[0]) - g_lat
                a_fwd = float(raw_accel[1]) - g_fwd
                a_up = float(raw_accel[2]) - g_up
        self.a_forward = a_fwd
        self.a_lateral = a_lat
        self.a_up = a_up

        # 6. Kinematic 4-Wheel Speed Calculation & Slip Detection
        # Rear axle: Unsteered pure forward ground speed
        v_rear_avg = 0.5 * (v_rl + v_rr)
        self.v_rear = v_rear_avg

        # Front axle: Steered wheels projected along vehicle longitudinal body axis (+Y)
        cos_steer = math.cos(steer_rad)
        v_fl_proj = v_fl * cos_steer
        v_fr_proj = v_fr * cos_steer
        v_front_avg = 0.5 * (v_fl_proj + v_fr_proj)
        self.v_front = v_front_avg

        # Individual wheel estimates corrected for turning differential using gyro yaw rate
        # v = v_wheel -/+ (track/2) * yaw_rate
        v_rl_body = v_rl + 0.5 * self.track_rear * self.yaw_rate
        v_rr_body = v_rr - 0.5 * self.track_rear * self.yaw_rate
        v_fl_body = v_fl_proj + 0.5 * self.track_front * self.yaw_rate
        v_fr_body = v_fr_proj - 0.5 * self.track_front * self.yaw_rate

        # Yaw rate computed from rear wheel differential vs gyro
        rear_diff_yaw_rate = (v_rr - v_rl) / max(0.01, self.track_rear)
        diff_error = abs(rear_diff_yaw_rate - self.yaw_rate)

        # Axle discrepancy
        axle_discrepancy = abs(v_front_avg - v_rear_avg)

        # Reference wheel selection by torque sign (1:1 mirror of ESP32 sensor_fusion.cpp)
        all_wheel_estimates = sorted([v_rl_body, v_rr_body, v_fl_body, v_fr_body])
        v_trq_avg = 0.5 * (float(front_vtrq_avg) + float(rear_vtrq_avg))
        if v_trq_avg > 0.35:
            # Positive drive: 2nd-lowest (rejects rear spin + 1 faulty low outlier)
            v_wheel_ref = all_wheel_estimates[1]
        elif v_trq_avg < -0.35:
            # Braking: 2nd-highest (rejects locking wheels + 1 faulty high outlier)
            v_wheel_ref = all_wheel_estimates[2]
        else:
            # Coasting / light load: median of 4
            v_wheel_ref = 0.5 * (all_wheel_estimates[1] + all_wheel_estimates[2])
        self.v_wheels = v_wheel_ref

        # 7. Inertial Prediction & Torque/Slip-Gated Complementary Fusion
        FUSION_ACCEL_MAX_MPS2 = 11.28
        IMPACT_ACCEL_MPS2 = 20.0
        HARD_CRASH_ACCEL_MPS2 = 25.0
        ENVELOPE_MARGIN_MPS = 0.60
        IMPACT_WHEEL_BETA = 0.35
        PITCH_RATE_SPIKE_RAD_S = 2.0
        PITCH_RATE_FULL_RAD_S = 6.0
        PITCH_SPIKE_WHEEL_BETA = 0.45

        is_impact = abs(self.a_forward) > IMPACT_ACCEL_MPS2
        accel_for_fusion = 0.0 if is_impact else max(-FUSION_ACCEL_MAX_MPS2, min(FUSION_ACCEL_MAX_MPS2, self.a_forward))

        accel_mismatch = 0.0
        if not is_impact:
            wheel_accel = (v_wheel_ref - self.v_est) / max(1e-4, step_dt)
            accel_mismatch = abs(wheel_accel - accel_for_fusion)

        slip_indicator = min(
            1.0,
            (diff_error / 4.0) * 0.40 +
            (axle_discrepancy / 0.50) * 0.35 +
            (accel_mismatch / 8.0) * 0.25,
        )
        self.slip_ratio = float(slip_indicator)

        min_axle_vtrq = min(abs(float(front_vtrq_avg)), abs(float(rear_vtrq_avg)))
        max_axle_vtrq = max(abs(float(front_vtrq_avg)), abs(float(rear_vtrq_avg)))
        trq_t = min(1.0, max(0.0, (min_axle_vtrq - 0.80) / (2.20 - 0.80)))
        beta_trq = 0.20 - trq_t * (0.20 - 0.035)
        beta_slip = 0.20 - 0.165 * slip_indicator
        beta = min(beta_trq, beta_slip)

        pitch_t = min(1.0, max(0.0, (abs(self.pitch_rate) - PITCH_RATE_SPIKE_RAD_S) / (PITCH_RATE_FULL_RAD_S - PITCH_RATE_SPIKE_RAD_S)))
        if pitch_t > 0.0:
            beta_pitch = beta + pitch_t * (PITCH_SPIKE_WHEEL_BETA - beta)
            beta = max(beta, beta_pitch)

        v_dir = self.v_est if abs(self.v_est) > 0.15 else v_wheel_ref
        impact_opposes_motion = (abs(v_dir) <= 0.15) or ((v_dir * self.a_forward) < 0.0)
        impact_is_vertical = abs(self.a_up) > abs(self.a_forward)
        is_stopping_impact = is_impact and impact_opposes_motion and not impact_is_vertical
        is_crash_impact = is_stopping_impact and (abs(v_wheel_ref) < 0.20 or abs(self.a_forward) > HARD_CRASH_ACCEL_MPS2)

        if abs(v_wheel_ref) < 0.02 and abs(self.a_forward) < 0.20 and max_axle_vtrq < 0.50:
            self.v_est = 0.0
        elif is_crash_impact:
            self.v_est = 0.0
        else:
            v_pred = self.v_est if is_impact else (self.v_est + accel_for_fusion * step_dt)
            beta_eff = max(beta, IMPACT_WHEEL_BETA) if is_impact else beta
            v_pred_clamped = min(
                v_wheel_ref + ENVELOPE_MARGIN_MPS,
                max(v_wheel_ref - ENVELOPE_MARGIN_MPS, v_pred),
            )
            self.v_est = (1.0 - beta_eff) * v_pred_clamped + beta_eff * v_wheel_ref

        # Distance integration
        self.total_distance_m += self.v_est * step_dt

        return self.v_est, self.yaw_rate, self.yaw
