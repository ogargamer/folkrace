"""Unit and closed-loop simulation tests for 2_pi4/auto_steering_cal.py & servo horn offset preservation."""

import json
import math
import os
import sys
import tempfile
import threading
import time
import unittest
from typing import Any, Callable, Dict, List, Optional

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PI4_DIR = os.path.join(ROOT_DIR, "2_pi4")
for path_dir in (ROOT_DIR, PI4_DIR):
    if path_dir not in sys.path:
        sys.path.insert(0, path_dir)

from auto_servo_center import BASE_SERVO_NEUTRAL_US, AutoServoCenterCalibrator  # noqa: E402
from auto_steering_cal import (  # noqa: E402
    AutoSteeringCalibrator,
    RPM_TO_MPS,
    build_esp_servo_cal_commands,
    compute_ackermann_100_angles,
    compute_expected_front_speed_ratio,
    compute_hybrid_ackermann,
    default_servo_calibration,
    normalize_servo_calibration,
    shift_calibration_for_new_center,
)
from brain.vehicle_params import TRACK_FRONT, TRACK_KINGPIN, TRACK_REAR, WHEELBASE  # noqa: E402


class SimulatedSteeringVehicle:
    """
    Deterministic virtual-clock 4WD chassis simulator supporting:
      - Exact legacy (A + TRIM) and updated (PRAW + SERVO_CAL) ESP32 command handling
      - Realistic nonlinear servo-horn crank kinematics (cosine foreshortening when
        horn spline is offset from perpendicular)
      - 4-wheel magnetic encoder RPMs (FL, FR, RL, RR) + BNO086 gyro_z + 16-zone ToF
    """

    def __init__(
        self,
        true_center_us: float = 1510.0,
        horn_offset_us: float = 0.0,
        left_gain_deg_per_us: float = 32.2 / 271.0,
        right_gain_deg_per_us: float = 32.2 / 271.0,
        crank_nonlinearity: float = 0.0,
        static_bias: float = 0.015,
        drive_bias: float = 0.035,
        fwd_speed_scale: float = 1.0,
        bwd_speed_scale: float = 0.88,
        brake_decel_mps2: float = 1.6,
        tof_dist_m: float = 3.0,
        supports_praw: bool = False,
        spike_hook: Optional[Callable[[int, str, float], float]] = None,
        step_hook: Optional[Callable[["SimulatedSteeringVehicle"], None]] = None,
    ):
        self.true_center_us = true_center_us
        self.horn_offset_us = horn_offset_us
        self.left_gain_deg_per_us = left_gain_deg_per_us
        self.right_gain_deg_per_us = right_gain_deg_per_us
        self.crank_nonlinearity = crank_nonlinearity
        self.static_bias = static_bias
        self.drive_bias = drive_bias
        self.fwd_speed_scale = fwd_speed_scale
        self.bwd_speed_scale = bwd_speed_scale
        self.brake_decel_mps2 = brake_decel_mps2
        self.tof_dist_m = tof_dist_m
        self.supports_praw = supports_praw
        self.spike_hook = spike_hook
        self.step_hook = step_hook

        self.lock = threading.Lock()
        self.commands: List[str] = []
        self.cal: Dict[str, Any] = default_servo_calibration(BASE_SERVO_NEUTRAL_US)
        self.saved_cals: List[Dict[str, Any]] = []

        self.sim_time_s = 0.0
        self.trim_us = 0.0
        self.direct_pulse_us = BASE_SERVO_NEUTRAL_US
        self.raw_abs_mode = False
        self.v_cmd = 0.0
        self.v_est = 0.0
        self.mode = "IDLE"
        self.braking = False
        self.gyro_assist = True
        self.tv_enabled = True
        self.seq = 1
        self.mcu_us = 100_000
        self.tof_ranges_raw = [tof_dist_m] * 16
        self.tof_target0_status = [5] * 16
        self.leg_sample_idx = 0
        self.fwd_travel_m = 0.0
        self.bwd_travel_m = 0.0
        self.last_leg_dir = 0
        self.override_pkt: Dict[str, Any] = {}
        self.esp_left_span_us = 271.0
        self.esp_right_span_us = 271.0

    def physical_pwm_us(self) -> float:
        if self.raw_abs_mode:
            return max(500.0, min(2500.0, self.direct_pulse_us))
        return max(500.0, min(2500.0, self.direct_pulse_us + self.trim_us))

    def physical_steer_rad(self, pwm_us: Optional[float] = None) -> float:
        """
        Maps physical servo PWM to true centerline steering angle (rad, +Left, -Right).
        When crank_nonlinearity > 0 and horn_offset_us != 0, models servo-arm sin(phi)
        foreshortening so shifting PWM linearly by horn_offset_us leaves asymmetric angle error!
        """
        u = self.physical_pwm_us() if pwm_us is None else float(pwm_us)
        du = self.true_center_us - u  # > 0 for Left (+), < 0 for Right (-)
        gain = self.left_gain_deg_per_us if du >= 0.0 else self.right_gain_deg_per_us

        if self.crank_nonlinearity > 0.0:
            # Arm angle phi_0 = horn_offset_us * k_arm when wheels are straight.
            # Link throw proportional to sin(phi_0 + k_arm * du) - sin(phi_0).
            k_arm = self.crank_nonlinearity  # rad per us
            phi0 = self.horn_offset_us * k_arm
            eff_du = (math.sin(phi0 + k_arm * du) - math.sin(phi0)) / k_arm
            deg = eff_du * gain
        else:
            deg = du * gain
        return math.radians(max(-60.0, min(60.0, deg)))

    def advance(self, dt_s: float) -> None:
        sub_steps = max(1, int(math.ceil(dt_s / 0.010)))
        sub_dt = dt_s / sub_steps
        for _ in range(sub_steps):
            with self.lock:
                self.sim_time_s += sub_dt
                if self.braking:
                    dv = self.brake_decel_mps2 * sub_dt
                    if abs(self.v_est) <= dv:
                        self.v_est = 0.0
                    else:
                        self.v_est -= math.copysign(dv, self.v_est)
                else:
                    scale = self.fwd_speed_scale if self.v_cmd >= 0 else self.bwd_speed_scale
                    target_v = self.v_cmd * scale
                    dv = 2.0 * sub_dt
                    if target_v > self.v_est:
                        self.v_est = min(target_v, self.v_est + dv)
                    else:
                        self.v_est = max(target_v, self.v_est - dv)

                if self.last_leg_dir > 0 and self.v_est > 0.0:
                    self.fwd_travel_m += self.v_est * sub_dt
                elif self.last_leg_dir < 0 and self.v_est < 0.0:
                    self.bwd_travel_m += abs(self.v_est) * sub_dt

                self.seq += 1
                self.mcu_us = (self.mcu_us + int(round(sub_dt * 1_000_000))) & 0xFFFFFFFF
                self.leg_sample_idx += 1

            if self.step_hook is not None:
                self.step_hook(self)

    def send_cmd(self, raw: bytes) -> bool:
        cmd = raw.decode("utf-8", errors="ignore").strip()
        with self.lock:
            self.commands.append(cmd)
            upper = cmd.upper()
            if upper.startswith("PRAW "):
                if self.supports_praw:
                    parts = cmd.split()
                    self.direct_pulse_us = float(parts[1])
                    self.raw_abs_mode = True
            elif upper.startswith("A "):
                deg = max(0.0, min(180.0, float(cmd.split()[1])))
                self.raw_abs_mode = False
                if deg <= 90.0:
                    self.direct_pulse_us = (BASE_SERVO_NEUTRAL_US - self.esp_left_span_us) + (deg / 90.0) * self.esp_left_span_us
                else:
                    self.direct_pulse_us = BASE_SERVO_NEUTRAL_US + ((deg - 90.0) / 90.0) * self.esp_right_span_us
            elif upper.startswith("TRIM ") and upper not in ("TRIM_SAVE", "TRIM_GET"):
                self.trim_us = float(cmd.split()[1])
            elif upper.startswith("SERVO_CAL ") and upper not in ("SERVO_CAL_SAVE", "SERVO_CAL_GET"):
                if self.supports_praw:
                    parts = cmd.split()
                    if len(parts) >= 4:
                        min_u, ctr_u, max_u = float(parts[1]), float(parts[2]), float(parts[3])
                        self.trim_us = ctr_u - BASE_SERVO_NEUTRAL_US
                        self.esp_left_span_us = ctr_u - min_u
                        self.esp_right_span_us = max_u - ctr_u
            elif upper.startswith("V "):
                self.v_cmd = float(cmd.split()[1])
                self.braking = False
                self.mode = "DRIVE" if abs(self.v_cmd) > 0.001 else "IDLE"
                if self.v_cmd > 0.05 and self.last_leg_dir != 1:
                    self.last_leg_dir = 1
                    self.leg_sample_idx = 0
                elif self.v_cmd < -0.05 and self.last_leg_dir != -1:
                    self.last_leg_dir = -1
                    self.leg_sample_idx = 0
            elif upper == "BRAKE":
                self.v_cmd = 0.0
                self.braking = True
                self.mode = "DRIVE"
            elif upper == "RESET":
                self.v_cmd = 0.0
                self.braking = False
                self.mode = "IDLE"
                self.raw_abs_mode = False
                self.direct_pulse_us = BASE_SERVO_NEUTRAL_US
                self.last_leg_dir = 0
            elif upper == "GYRO 0":
                self.gyro_assist = False
            elif upper == "GYRO 1":
                self.gyro_assist = True
            elif upper == "TV 0":
                self.tv_enabled = False
            elif upper == "TV 1":
                self.tv_enabled = True
        return True

    def get_calibration(self) -> Dict[str, Any]:
        with self.lock:
            return dict(self.cal)

    def save_calibration(self, cal: Dict[str, Any]) -> Dict[str, Any]:
        norm = normalize_servo_calibration(cal)
        with self.lock:
            self.cal = norm
            self.saved_cals.append(dict(norm))
            self.trim_us = norm["servo_center_us"] - BASE_SERVO_NEUTRAL_US
        return dict(norm)

    def get_center_us(self) -> float:
        with self.lock:
            return float(self.cal["servo_center_us"])

    def save_center_us(self, center_us: float) -> float:
        with self.lock:
            updated, _ = shift_calibration_for_new_center(self.cal, center_us)
            self.cal = updated
            self.saved_cals.append(dict(updated))
            self.trim_us = updated["servo_center_us"] - BASE_SERVO_NEUTRAL_US
            return float(updated["servo_center_us"])

    def get_telemetry(self) -> Dict[str, Any]:
        with self.lock:
            delta_rad = self.physical_steer_rad()
            is_moving = abs(self.v_est) > 0.02
            bias = self.drive_bias if is_moving else self.static_bias
            omega_true = (self.v_est * math.tan(delta_rad)) / WHEELBASE
            gyro_z = omega_true + bias

            if self.spike_hook is not None and is_moving:
                leg_name = "FWD" if self.v_est > 0 else "BWD"
                gyro_z = self.spike_hook(self.leg_sample_idx, leg_name, gyro_z)

            # Exact 4-wheel kinematic linear speeds -> RPMs
            v_rl = self.v_est - 0.5 * TRACK_REAR * omega_true
            v_rr = self.v_est + 0.5 * TRACK_REAR * omega_true
            in_100, out_100 = compute_ackermann_100_angles(abs(delta_rad))
            p = 0.45
            if delta_rad >= 0.0:
                d_l = delta_rad + p * (in_100 - delta_rad)
                d_r = delta_rad + p * (out_100 - delta_rad)
            else:
                d_l = -(abs(delta_rad) + p * (out_100 - abs(delta_rad)))
                d_r = -(abs(delta_rad) + p * (in_100 - abs(delta_rad)))
            fl_x = self.v_est - 0.5 * TRACK_FRONT * omega_true
            fr_x = self.v_est + 0.5 * TRACK_FRONT * omega_true
            fy = WHEELBASE * omega_true
            v_fl = fl_x * math.cos(d_l) + fy * math.sin(d_l)
            v_fr = fr_x * math.cos(d_r) + fy * math.sin(d_r)
            rpms = [v / RPM_TO_MPS for v in (v_fl, v_fr, v_rl, v_rr)]

            pkt: Dict[str, Any] = {
                "seq": self.seq,
                "mcu_timestamp_us": self.mcu_us,
                "_pkt_age_s": 0.01,
                "planner_running": False,
                "mcu_main_connected": True,
                "mcu_tof_connected": True,
                "mode": self.mode,
                "v_cmd": round(self.v_cmd, 3),
                "v_est": round(self.v_est * 0.96, 4),  # deliberately slight v_est bias to prove rear encoders win
                "gyro_z": gyro_z,
                "servo_pulse_us": int(round(self.physical_pwm_us())),
                "rpms_act": [round(r, 2) for r in rpms],
                "slip_ratio": 0.03,
                "tof_ranges_raw": list(self.tof_ranges_raw),
                "tof_target0_status": list(self.tof_target0_status),
                "flags": {
                    "fake_data": False,
                    "imu_online": True,
                    "stm32_front": True,
                    "stm32_rear": True,
                },
            }
            pkt.update(self.override_pkt)
            return pkt


class VirtualSteeringCalibrator(AutoSteeringCalibrator):
    def __init__(self, sim: SimulatedSteeringVehicle, is_busy_external=None):
        self._sim = sim
        super().__init__(
            get_telemetry=sim.get_telemetry,
            send_cmd=sim.send_cmd,
            get_calibration=sim.get_calibration,
            save_calibration=sim.save_calibration,
            is_busy_external=is_busy_external,
            supports_praw=lambda: sim.supports_praw,
        )

    def _now(self) -> float:
        with self._sim.lock:
            return self._sim.sim_time_s

    def _sleep(self, seconds: float) -> None:
        self._sim.advance(max(0.001, seconds))


class VirtualCenterCalibrator(AutoServoCenterCalibrator):
    def __init__(self, sim: SimulatedSteeringVehicle, is_busy_external=None, on_center_saved=None):
        self._sim = sim
        super().__init__(
            get_telemetry=sim.get_telemetry,
            send_cmd=sim.send_cmd,
            get_center_us=sim.get_center_us,
            save_center_us=sim.save_center_us,
            is_busy_external=is_busy_external,
            on_center_saved=on_center_saved,
        )

    def _now(self) -> float:
        with self._sim.lock:
            return self._sim.sim_time_s

    def _sleep(self, seconds: float) -> None:
        self._sim.advance(max(0.001, seconds))


def _wait_done(obj: Any, timeout_s: float = 4.0) -> Dict[str, Any]:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        st = obj.get_status()
        if not st["running"]:
            return st
        time.sleep(0.001)
    raise TimeoutError(f"{type(obj).__name__} did not finish in time")


class TestAutoSteeringCal(unittest.TestCase):
    def test_hybrid_ackermann_math_and_fallback(self) -> None:
        # 1. Exact 100% geometric Ackermann angles at 32.22 deg
        in_100, out_100 = compute_ackermann_100_angles(math.radians(32.2166))
        self.assertAlmostEqual(math.degrees(in_100), 36.47, delta=0.1)
        self.assertAlmostEqual(math.degrees(out_100), 28.77, delta=0.1)

        # 2. Hybrid with default MAX_SERVO_RAD (35.0 deg) at 32.22 deg center angle
        hyb = compute_hybrid_ackermann(32.2166, default_inner_deg=35.0)
        self.assertEqual(hyb["ackermann_source"], "hybrid_max_servo")
        self.assertAlmostEqual(hyb["ackermann_percent"], 65.4, delta=1.0)
        self.assertAlmostEqual(hyb["inner_lock_deg"], 35.0, delta=0.05)
        self.assertLess(hyb["outer_lock_deg"], 32.2166)

        # 3. Explicit measured inner & outer angles (35 deg in, 30 deg out)
        meas = compute_hybrid_ackermann(32.2166, inner_lock_deg=35.0, outer_lock_deg=30.0)
        self.assertEqual(meas["ackermann_source"], "measured_inner_outer")
        expected_pct = 100.0 * (35.0 - 30.0) / (math.degrees(in_100) - math.degrees(out_100))
        self.assertAlmostEqual(meas["ackermann_percent"], expected_pct, delta=0.2)

        # 4. Fallback when measured center angle exceeds default 35 deg inner lock
        fb = compute_hybrid_ackermann(38.0, default_inner_deg=35.0, default_ack_pct=45.0)
        self.assertEqual(fb["ackermann_source"], "config_fallback_inner_exceeded")
        self.assertAlmostEqual(fb["ackermann_percent"], 45.0, delta=0.1)
        self.assertGreater(fb["inner_lock_deg"], 38.0)

        # 5. Expected front outer/inner speed ratio > 1.0 in turn
        ratio = compute_expected_front_speed_ratio(math.radians(32.2166), 45.0)
        self.assertAlmostEqual(ratio, 1.398, delta=0.01)

    def test_legacy_normalization_and_center_shift_preserves_angles(self) -> None:
        legacy = normalize_servo_calibration({"servo_center_us": 1520.0})
        self.assertEqual(legacy["servo_center_us"], 1520.0)
        self.assertEqual(legacy["servo_min_us"], 1249.0)
        self.assertEqual(legacy["servo_max_us"], 1791.0)
        self.assertFalse(legacy["calibrated"])

        # Suppose calibrated asymmetric endpoints
        cal = normalize_servo_calibration(
            {
                "servo_center_us": 1510.0,
                "servo_min_us": 1220.0,
                "servo_max_us": 1795.0,
                "left_angle_deg": 33.4,
                "right_angle_deg": 31.8,
                "ackermann_percent": 52.0,
                "calibrated": True,
                "endpoints_verified_at_center": True,
            }
        )
        shifted, delta = shift_calibration_for_new_center(cal, 1558.0)
        self.assertAlmostEqual(delta, 48.0, delta=0.05)
        self.assertAlmostEqual(shifted["servo_center_us"], 1558.0, delta=0.05)
        self.assertAlmostEqual(shifted["servo_min_us"], 1268.0, delta=0.05)
        self.assertAlmostEqual(shifted["servo_max_us"], 1843.0, delta=0.05)
        self.assertEqual(shifted["left_angle_deg"], 33.4)
        self.assertEqual(shifted["right_angle_deg"], 31.8)
        self.assertEqual(shifted["ackermann_percent"], 52.0)
        self.assertFalse(shifted["endpoints_verified_at_center"])

        cmds = [c.decode("utf-8").strip() for c in build_esp_servo_cal_commands(shifted, save_nvs=True)]
        self.assertTrue(any(c.startswith("TRIM +48.0") or c.startswith("TRIM 48.0") for c in cmds), cmds)
        self.assertTrue(any(c.startswith("SERVO_CAL 1268.0 1558.0 1843.0") for c in cmds), cmds)
        self.assertIn("TRIM_SAVE", cmds)
        self.assertIn("SERVO_CAL_SAVE", cmds)

    def test_calibrate_endpoints_asymmetric_with_bias_and_spikes(self) -> None:
        def inject_spikes(idx: int, _leg: str, gz: float) -> float:
            if idx % 23 == 11:
                return gz + 4.0
            if idx % 31 == 17:
                return gz - 3.5
            return gz

        sim = SimulatedSteeringVehicle(
            true_center_us=1510.0,
            left_gain_deg_per_us=33.5 / 290.0,
            right_gain_deg_per_us=30.5 / 260.0,
            static_bias=0.02,
            drive_bias=0.09,
            fwd_speed_scale=1.0,
            bwd_speed_scale=0.82,
            supports_praw=False,
            spike_hook=inject_spikes,
        )
        cal = VirtualSteeringCalibrator(sim)
        res = cal.start(
            mode="calibrate_endpoints",
            min_pwm_us=1220.0,
            max_pwm_us=1770.0,
            arc_distance_m=0.55,
            cruise_speed=0.40,
            inner_lock_deg=35.0,
        )
        self.assertTrue(res["started"], res)
        st = _wait_done(cal)
        self.assertEqual(st["phase"], "CALIBRATED", st)
        self.assertTrue(st["calibrated"])
        self.assertAlmostEqual(st["left_angle_deg"], 33.5, delta=0.5)
        self.assertAlmostEqual(st["right_angle_deg"], 30.5, delta=0.5)
        self.assertAlmostEqual(st["effective_max_steer_deg"], 30.5, delta=0.5)
        self.assertGreater(st["ackermann_percent"], 0.0)
        self.assertEqual(len(st["history"]), 2)
        # Verify legacy firmware protocol restored TRIM to 0.0 and assists enabled
        self.assertIn("GYRO 0", sim.commands)
        self.assertIn("TV 0", sim.commands)
        self.assertIn("GYRO 1", sim.commands)
        self.assertIn("TV 1", sim.commands)
        self.assertIn("RESET", sim.commands)
        self.assertTrue(sim.gyro_assist)
        self.assertTrue(sim.tv_enabled)
        self.assertAlmostEqual(sim.trim_us, 0.0, delta=0.1)

    def test_servo_horn_offset_center_shift_and_nonlinear_retune_chain(self) -> None:
        """
        Full real-world workflow:
          1. Calibrate min/max PWM (1239 / 1781) at original horn position (center=1510) -> saves exact L/R angles.
          2. User removes servo horn and reinstalls it +52 us off-center with crank cosine nonlinearity.
          3. User runs Auto Center with retune_endpoints=True.
          4. Auto Center finds 1562 us, immediately shifts min/max PWM to 1291 / 1833 us,
             and automatically chains into closed-loop retuning so physical turning angles at the
             re-tuned min/max PWM match the original saved L/R angles within <= 0.5 deg!
        """
        sim = SimulatedSteeringVehicle(
            true_center_us=1510.0,
            horn_offset_us=0.0,
            left_gain_deg_per_us=32.5 / 271.0,
            right_gain_deg_per_us=31.5 / 271.0,
            crank_nonlinearity=0.0020,  # noticeable servo-arm cosine foreshortening when offset
            supports_praw=True,
        )
        steer_cal = VirtualSteeringCalibrator(sim)

        # Step 1: Initial calibration at nominal horn position
        self.assertTrue(
            steer_cal.start(mode="calibrate_endpoints", min_pwm_us=1239.0, max_pwm_us=1781.0)["started"]
        )
        st1 = _wait_done(steer_cal)
        self.assertEqual(st1["phase"], "CALIBRATED", st1)
        orig_left_deg = st1["left_angle_deg"]
        orig_right_deg = st1["right_angle_deg"]
        self.assertGreater(orig_left_deg, 28.0)
        self.assertGreater(orig_right_deg, 28.0)

        # Step 2: Simulate removing servo horn and reinstalling +52 us off-center
        horn_shift = 52.0
        sim.true_center_us = 1510.0 + horn_shift
        sim.horn_offset_us = horn_shift

        # Verify naive linear shift alone produces asymmetric angle error due to cosine foreshortening
        naive_min = 1239.0 + horn_shift
        naive_max = 1781.0 + horn_shift
        naive_left_err = abs(math.degrees(sim.physical_steer_rad(naive_min)) - orig_left_deg)
        naive_right_err = abs(-math.degrees(sim.physical_steer_rad(naive_max)) - orig_right_deg)
        self.assertGreater(max(naive_left_err, naive_right_err), 0.7)

        # Step 3: Run Auto Center with auto-chained endpoint retuning
        chain_started = threading.Event()

        def on_center_saved(_saved_center: float, do_retune: bool) -> None:
            if do_retune and sim.get_calibration().get("calibrated"):
                res = steer_cal.start(mode="retarget_saved_angles", tolerance_deg=0.45, max_iterations=6)
                if res.get("started"):
                    chain_started.set()

        center_cal = VirtualCenterCalibrator(
            sim,
            is_busy_external=steer_cal.is_running,
            on_center_saved=on_center_saved,
        )
        self.assertTrue(center_cal.start(max_iterations=6, tolerance_deg_per_m=0.8, retune_endpoints=True)["started"])
        st_ctr = _wait_done(center_cal)
        self.assertEqual(st_ctr["phase"], "CONVERGED", st_ctr)
        self.assertAlmostEqual(st_ctr["servo_center_us"], 1562.0, delta=1.5)

        # Wait for chained retuning to start & finish
        self.assertTrue(chain_started.wait(timeout=2.0), "Chained endpoint retune did not start")
        st_ret = _wait_done(steer_cal)
        self.assertEqual(st_ret["phase"], "RETUNED", st_ret)

        final_cal = sim.get_calibration()
        self.assertTrue(final_cal["endpoints_verified_at_center"])
        # Target angles stayed locked to original saved angles!
        self.assertEqual(final_cal["left_angle_deg"], orig_left_deg)
        self.assertEqual(final_cal["right_angle_deg"], orig_right_deg)

        # Physical turning angles at the re-tuned PWM match original saved angles within 0.5 deg!
        actual_left_deg = math.degrees(sim.physical_steer_rad(final_cal["servo_min_us"]))
        actual_right_deg = -math.degrees(sim.physical_steer_rad(final_cal["servo_max_us"]))
        self.assertAlmostEqual(actual_left_deg, orig_left_deg, delta=0.55)
        self.assertAlmostEqual(actual_right_deg, orig_right_deg, delta=0.55)
        # Verify PRAW and SERVO_CAL commands were used on updated ESP32 firmware
        self.assertTrue(any(c.startswith("PRAW ") for c in sim.commands))
        self.assertTrue(any(c.startswith("SERVO_CAL ") for c in sim.commands))
        self.assertIn("SERVO_CAL_SAVE", sim.commands)

    def test_preflight_guards_and_mid_arc_obstacle_abort(self) -> None:
        sim = SimulatedSteeringVehicle()
        cal = VirtualSteeringCalibrator(sim)

        # Cannot retune before initial calibration
        r0 = cal.start(mode="retarget_saved_angles")
        self.assertFalse(r0["started"])

        # Invalid PWM ordering / span too small
        r1 = cal.start(min_pwm_us=1600.0, max_pwm_us=1780.0)
        self.assertFalse(r1["started"])
        r2 = cal.start(min_pwm_us=1495.0, max_pwm_us=1780.0)
        self.assertFalse(r2["started"])

        # Mutual exclusion with Auto Center
        cal_busy = VirtualSteeringCalibrator(sim, is_busy_external=lambda: True)
        self.assertFalse(cal_busy.start(min_pwm_us=1239.0, max_pwm_us=1781.0)["started"])

        # Bad telemetry states
        for override in (
            {"planner_running": True},
            {"mode": "ESTOP"},
            {"_pkt_age_s": 0.9},
            {"mcu_main_connected": False},
            {"flags": {"fake_data": True, "imu_online": True, "stm32_front": True, "stm32_rear": True}},
            {"flags": {"fake_data": False, "imu_online": False, "stm32_front": True, "stm32_rear": True}},
            {"tof_ranges_raw": [0.20] * 16},
        ):
            s = SimulatedSteeringVehicle()
            with s.lock:
                s.override_pkt = dict(override)
            c = VirtualSteeringCalibrator(s)
            res = c.start(min_pwm_us=1239.0, max_pwm_us=1781.0)
            self.assertFalse(res["started"], f"Expected preflight fail for {override}")

        # Mid-arc side obstacle detection & clean assist restore
        sim_obs = SimulatedSteeringVehicle(tof_dist_m=3.0)

        def inject_side_obstacle(s: SimulatedSteeringVehicle) -> None:
            if s.fwd_travel_m >= 0.22:
                s.step_hook = None
                with s.lock:
                    s.tof_ranges_raw[5] = 0.12  # Outer-left side ToF zone

        sim_obs.step_hook = inject_side_obstacle
        cal_obs = VirtualSteeringCalibrator(sim_obs)
        self.assertTrue(cal_obs.start(min_pwm_us=1239.0, max_pwm_us=1781.0)["started"])
        st_obs = _wait_done(cal_obs)
        self.assertEqual(st_obs["phase"], "ERROR", st_obs)
        self.assertIn("Obstacle", st_obs["message"])
        self.assertIn("BRAKE", sim_obs.commands)
        self.assertIn("GYRO 1", sim_obs.commands)
        self.assertIn("TV 1", sim_obs.commands)
        self.assertIn("RESET", sim_obs.commands)
        self.assertTrue(sim_obs.gyro_assist)
        self.assertTrue(sim_obs.tv_enabled)

    def test_debug_server_persistence_and_center_shift(self) -> None:
        import debug_server  # noqa: E402

        orig_path = debug_server.SERVO_TRIM_CFG_PATH
        with tempfile.TemporaryDirectory() as tmpdir:
            cfg_file = os.path.join(tmpdir, "servo_trim.json")
            debug_server.SERVO_TRIM_CFG_PATH = cfg_file
            try:
                # Start from legacy file with only servo_center_us
                with open(cfg_file, "w", encoding="utf-8") as f:
                    json.dump({"servo_center_us": 1515.0}, f)

                state = debug_server.DebugServerState()
                self.assertEqual(state.get_servo_center_us(), 1515.0)
                cal0 = state.get_servo_calibration()
                self.assertEqual(cal0["servo_min_us"], 1244.0)
                self.assertEqual(cal0["servo_max_us"], 1786.0)

                # Save a calibrated min/max profile
                cal_saved = state.save_servo_calibration(
                    {
                        "servo_center_us": 1515.0,
                        "servo_min_us": 1215.0,
                        "servo_max_us": 1805.0,
                        "left_angle_deg": 34.0,
                        "right_angle_deg": 32.5,
                        "ackermann_percent": 49.0,
                        "calibrated": True,
                        "endpoints_verified_at_center": True,
                    }
                )
                self.assertEqual(cal_saved["left_span_us"], 300.0)
                self.assertEqual(cal_saved["right_span_us"], 290.0)

                # Now simulate centering moving center to 1555.0 (+40 us)
                new_ctr = state.save_servo_center(1555.0)
                self.assertEqual(new_ctr, 1555.0)

                # Reload from disk and verify min/max shifted by +40 us while angles stayed intact
                with open(cfg_file, "r", encoding="utf-8") as f:
                    persisted = json.load(f)
                self.assertEqual(persisted["servo_center_us"], 1555.0)
                self.assertEqual(persisted["servo_min_us"], 1255.0)
                self.assertEqual(persisted["servo_max_us"], 1845.0)
                self.assertEqual(persisted["left_angle_deg"], 34.0)
                self.assertEqual(persisted["right_angle_deg"], 32.5)
                self.assertEqual(persisted["ackermann_percent"], 49.0)
            finally:
                debug_server.SERVO_TRIM_CFG_PATH = orig_path


if __name__ == "__main__":
    unittest.main()
