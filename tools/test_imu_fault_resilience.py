#!/usr/bin/env python3
"""
Focused regression tests for ESP32_Main IMU fault resilience (session_20261214_220401.flog, f#138..668):
  1. Reproduces frozen BNO08x impact reading (a_fwd=-10.76 m/s^2, gyro_z=-0.187 rad/s) in sensor fusion
     and verifies wheel-only odometry fallback when imu_valid=False (stale > 50 ms).
  2. Verifies end-to-end fusion + ElectronicDifferential4WD recovery for target_v=+1.19 and target_v=0.0
     with frozen IMU and biased v_curr=-0.74.
  3. Verifies C++ firmware invariants: non-blocking BNO08xIMU::update() (no delay(), INT-gated SPI sends,
     hardware RST state machine), FLAG_IMU_ONLINE freshness gating, and C++/Python ABS guard parity.
"""

import math
import os
import re
import sys

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PLANNER_DIR = os.path.join(REPO_ROOT, "5_webots", "simulation", "my_project", "controllers", "tof_path_planner")
for p in (REPO_ROOT, PLANNER_DIR):
    if p not in sys.path:
        sys.path.insert(0, p)

from brain.planner_config import (
    WHEEL_RADIUS,
    TRACK_REAR,
    TRACK_FRONT,
    WHEELBASE,
    MOTOR_DIR,
)
from electronic_diff_4wd import ElectronicDifferential4WD

WHEEL_BIT_FL = 1 << 0
WHEEL_BIT_FR = 1 << 1
WHEEL_BIT_RL = 1 << 2
WHEEL_BIT_RR = 1 << 3
WHEEL_MASK_ALL = WHEEL_BIT_FL | WHEEL_BIT_FR | WHEEL_BIT_RL | WHEEL_BIT_RR


class IMUEncoderFusionMirror:
    """1:1 mirror of 3_esp32/ESP32_Main/src/sensor_fusion.cpp (including imu_valid fallback)."""

    def __init__(
        self,
        wheel_radius=WHEEL_RADIUS,
        track_rear=TRACK_REAR,
        track_front=TRACK_FRONT,
        wheelbase=WHEELBASE,
        motor_dir=MOTOR_DIR,
        dt=0.0025,
    ):
        self.R_w = wheel_radius
        self.W_r = track_rear
        self.W_f = track_front
        self.L = wheelbase
        self.motor_dir = motor_dir
        self.dt = dt
        self.reset()

    def reset(self):
        self.v_est = 0.0
        self.yaw_est = 0.0
        self.total_distance_m = 0.0
        self.slip_ratio = 0.0
        self.crash_impulse_mps = 0.0

    def update(
        self,
        fl_rpm,
        fr_rpm,
        rl_rpm,
        rr_rpm,
        gyro_z_rad_s,
        accel_fwd_m_s2,
        steer_rad,
        dt=None,
        front_vtrq_avg=0.0,
        rear_vtrq_avg=0.0,
        wheel_health_mask=WHEEL_MASK_ALL,
        imu_valid=True,
        pitch_rate_rad_s=0.0,
        accel_z_m_s2=0.0,
    ):
        step_dt = dt if (dt is not None and dt > 0.0) else self.dt
        use_imu = bool(imu_valid) and math.isfinite(gyro_z_rad_s) and math.isfinite(accel_fwd_m_s2)

        fl_ok = (wheel_health_mask & WHEEL_BIT_FL) != 0
        fr_ok = (wheel_health_mask & WHEEL_BIT_FR) != 0
        rl_ok = (wheel_health_mask & WHEEL_BIT_RL) != 0
        rr_ok = (wheel_health_mask & WHEEL_BIT_RR) != 0
        has_front = fl_ok or fr_ok
        has_rear = rl_ok or rr_ok

        rpm_to_mps = (2.0 * math.pi / 60.0) * self.R_w * self.motor_dir
        v_fl = fl_rpm * rpm_to_mps
        v_fr = fr_rpm * rpm_to_mps
        v_rl = rl_rpm * rpm_to_mps
        v_rr = rr_rpm * rpm_to_mps

        cos_steer = math.cos(steer_rad)
        v_fl_proj = v_fl * cos_steer
        v_fr_proj = v_fr * cos_steer

        if rl_ok and rr_ok:
            v_rear_avg = 0.5 * (v_rl + v_rr)
        elif rl_ok:
            v_rear_avg = v_rl
        elif rr_ok:
            v_rear_avg = v_rr
        else:
            v_rear_avg = 0.0

        if fl_ok and fr_ok:
            v_front_avg = 0.5 * (v_fl_proj + v_fr_proj)
        elif fl_ok:
            v_front_avg = v_fl_proj
        elif fr_ok:
            v_front_avg = v_fr_proj
        else:
            v_front_avg = 0.0

        if not has_rear and has_front:
            v_rear_avg = v_front_avg
        if not has_front and has_rear:
            v_front_avg = v_rear_avg

        v_kin_base = v_rear_avg if has_rear else v_front_avg
        eff_gyro_z = gyro_z_rad_s if use_imu else ((v_kin_base * math.tan(steer_rad)) / max(0.05, self.L))

        w = []
        if rl_ok:
            w.append(v_rl + 0.5 * self.W_r * eff_gyro_z)
        if rr_ok:
            w.append(v_rr - 0.5 * self.W_r * eff_gyro_z)
        if fl_ok:
            w.append(v_fl_proj + 0.5 * self.W_f * eff_gyro_z)
        if fr_ok:
            w.append(v_fr_proj - 0.5 * self.W_f * eff_gyro_z)
        w.sort()
        n = len(w)

        if has_front and has_rear:
            v_trq_avg = 0.5 * (front_vtrq_avg + rear_vtrq_avg)
        elif has_front:
            v_trq_avg = front_vtrq_avg
        elif has_rear:
            v_trq_avg = rear_vtrq_avg
        else:
            v_trq_avg = 0.0

        if n == 4:
            if v_trq_avg > 0.35:
                v_wheel_ref = w[1]
            elif v_trq_avg < -0.35:
                v_wheel_ref = w[2]
            else:
                v_wheel_ref = 0.5 * (w[1] + w[2])
        elif n == 3:
            if v_trq_avg > 0.35:
                v_wheel_ref = w[1] if (abs(w[1]) > 0.30 and abs(w[0]) < 0.05) else w[0]
            elif v_trq_avg < -0.35:
                v_wheel_ref = w[2] if (abs(w[2] - w[1]) < 1.50) else w[1]
            else:
                v_wheel_ref = w[1]
        elif n == 2:
            if v_trq_avg > 0.35:
                v_wheel_ref = w[1] if (abs(w[1]) > 0.30 and abs(w[0]) < 0.05) else w[0]
            elif v_trq_avg < -0.35:
                v_wheel_ref = w[1] if (abs(w[1] - w[0]) < 1.50) else w[0]
            else:
                v_wheel_ref = 0.5 * (w[0] + w[1])
        elif n == 1:
            v_wheel_ref = w[0]
        else:
            v_wheel_ref = self.v_est

        diff_error = 0.0
        if use_imu:
            if rl_ok and rr_ok:
                diff_error = abs((v_rr - v_rl) / max(0.01, self.W_r) - gyro_z_rad_s)
            elif fl_ok and fr_ok:
                diff_error = abs((v_fr_proj - v_fl_proj) / max(0.01, self.W_f) - gyro_z_rad_s)
        FUSION_ACCEL_MAX_MPS2 = 11.28
        IMPACT_ACCEL_MPS2 = 20.0
        HARD_CRASH_ACCEL_MPS2 = 30.0
        CRASH_WHEEL_DROP_MAX_MPS = 0.65
        CRASH_WHEEL_DROP_FRAC = 0.50
        HARD_CRASH_IMPULSE_MPS = 1.50
        CRASH_IMPULSE_DECAY_MPS2 = 15.0
        ENVELOPE_MARGIN_MPS = 0.60
        IMPACT_WHEEL_BETA = 0.35
        PITCH_RATE_SPIKE_RAD_S = 2.0
        PITCH_RATE_FULL_RAD_S = 6.0
        PITCH_SPIKE_WHEEL_BETA = 0.45

        axle_discrepancy = abs(v_front_avg - v_rear_avg) if (has_front and has_rear) else 0.0
        is_impact = use_imu and abs(accel_fwd_m_s2) > IMPACT_ACCEL_MPS2
        accel_for_fusion = 0.0 if is_impact else max(-FUSION_ACCEL_MAX_MPS2, min(FUSION_ACCEL_MAX_MPS2, accel_fwd_m_s2))
        accel_mismatch = 0.0
        if use_imu and not is_impact:
            wheel_accel = (v_wheel_ref - self.v_est) / max(1e-4, step_dt)
            accel_mismatch = abs(wheel_accel - accel_for_fusion)

        slip_indicator = min(
            1.0,
            (diff_error / 4.0) * 0.40
            + (axle_discrepancy / 0.50) * 0.35
            + (accel_mismatch / 8.0) * 0.25,
        )
        self.slip_ratio = slip_indicator

        if has_front and has_rear:
            min_axle_vtrq = min(abs(front_vtrq_avg), abs(rear_vtrq_avg))
            max_axle_vtrq = max(abs(front_vtrq_avg), abs(rear_vtrq_avg))
        elif has_front:
            min_axle_vtrq = max_axle_vtrq = abs(front_vtrq_avg)
        elif has_rear:
            min_axle_vtrq = max_axle_vtrq = abs(rear_vtrq_avg)
        else:
            min_axle_vtrq = max_axle_vtrq = 0.0

        trq_t = min(1.0, max(0.0, (min_axle_vtrq - 0.80) / (2.20 - 0.80)))
        beta_trq = 0.20 - trq_t * (0.20 - 0.035)
        beta_slip = 0.20 - 0.165 * slip_indicator
        beta = min(beta_trq, beta_slip)

        if use_imu and math.isfinite(pitch_rate_rad_s):
            pitch_t = min(
                1.0,
                max(0.0, (abs(pitch_rate_rad_s) - PITCH_RATE_SPIKE_RAD_S) / (PITCH_RATE_FULL_RAD_S - PITCH_RATE_SPIKE_RAD_S)),
            )
            if pitch_t > 0.0:
                beta_pitch = beta + pitch_t * (PITCH_SPIKE_WHEEL_BETA - beta)
                beta = max(beta, beta_pitch)

        if not use_imu:
            self.crash_impulse_mps = 0.0
            if n == 0 or (abs(v_wheel_ref) < 0.02 and max_axle_vtrq < 0.50):
                self.v_est = 0.0
            else:
                self.v_est = v_wheel_ref
        else:
            v_dir = self.v_est if abs(self.v_est) > 0.15 else v_wheel_ref
            impact_opposes_motion = (abs(v_dir) <= 0.15) or ((v_dir * accel_fwd_m_s2) < 0.0)
            impact_is_vertical = math.isfinite(accel_z_m_s2) and (abs(accel_z_m_s2) > abs(accel_fwd_m_s2))
            is_stopping_impact = is_impact and impact_opposes_motion and not impact_is_vertical
            wheels_dropped = (
                abs(v_wheel_ref) < CRASH_WHEEL_DROP_MAX_MPS
                or (abs(self.v_est) > 0.40 and abs(v_wheel_ref) < CRASH_WHEEL_DROP_FRAC * abs(self.v_est))
            )
            if is_stopping_impact and abs(accel_fwd_m_s2) > HARD_CRASH_ACCEL_MPS2:
                self.crash_impulse_mps += abs(accel_fwd_m_s2) * step_dt
            else:
                self.crash_impulse_mps = max(0.0, self.crash_impulse_mps - CRASH_IMPULSE_DECAY_MPS2 * step_dt)
            is_crash_impact = is_stopping_impact and (
                wheels_dropped or self.crash_impulse_mps >= HARD_CRASH_IMPULSE_MPS
            )
            if abs(v_wheel_ref) < 0.02 and abs(accel_fwd_m_s2) < 0.20 and max_axle_vtrq < 0.50:
                self.v_est = 0.0
                self.crash_impulse_mps = 0.0
            elif is_crash_impact:
                self.v_est = 0.0
                self.crash_impulse_mps = 0.0
            else:
                v_pred = self.v_est if is_impact else (self.v_est + accel_for_fusion * step_dt)
                beta_eff = max(beta, IMPACT_WHEEL_BETA) if is_impact else beta
                v_pred_clamped = min(v_wheel_ref + ENVELOPE_MARGIN_MPS, max(v_wheel_ref - ENVELOPE_MARGIN_MPS, v_pred))
                self.v_est = (1.0 - beta_eff) * v_pred_clamped + beta_eff * v_wheel_ref

        self.total_distance_m += self.v_est * step_dt
        self.yaw_est += eff_gyro_z * step_dt
        return {
            "v_est": self.v_est,
            "v_wheels": v_wheel_ref,
            "slip_ratio": slip_indicator,
            "slip_accel_mismatch": accel_mismatch,
            "yaw_rate": eff_gyro_z,
        }


def test_fusion_reproduces_bug_when_stale_undetected_and_recovers_with_imu_valid_false():
    """Reproduces stationary v_est -> -0.742 m/s under frozen a_fwd=-10.76 and verifies wheel-only fallback."""
    # First confirm frozen IMU drift is now tightly bounded by 0.60 m/s envelope when imu_valid=True
    f_bug = IMUEncoderFusionMirror()
    for _ in range(400):
        out_bug = f_bug.update(0.0, 0.0, 0.0, 0.0, -0.187, -10.76, 0.0, dt=0.0025, imu_valid=True)
    assert abs(out_bug["v_est"] - (-0.579)) < 0.02, f"Expected envelope-clamped -0.579 m/s drift, got {out_bug['v_est']:.3f}"
    assert out_bug["slip_ratio"] >= 0.99, f"Expected pinned slip_ratio=1.0, got {out_bug['slip_ratio']:.3f}"

    # Now switch imu_valid=False (50 ms staleness detected): v_est must snap cleanly to 0.0 m/s
    out_rec = f_bug.update(0.0, 0.0, 0.0, 0.0, -0.187, -10.76, 0.0, dt=0.0025, imu_valid=False)
    assert out_rec["v_est"] == 0.0, f"Wheel-only fallback failed to zero stationary v_est: {out_rec['v_est']:.3f}"
    assert out_rec["slip_ratio"] == 0.0, f"Stale IMU accel must not inflate slip_ratio: {out_rec['slip_ratio']:.3f}"
    assert out_rec["slip_accel_mismatch"] == 0.0

    # Wheel-only odometry while driving forward at 1.2 m/s with IMU still offline
    mps_to_rpm = 60.0 / (2.0 * math.pi * WHEEL_RADIUS * MOTOR_DIR)
    rpm_12 = 1.2 * mps_to_rpm
    out_drive = f_bug.update(rpm_12, rpm_12, rpm_12, rpm_12, -0.187, -10.76, 0.0, dt=0.0025, imu_valid=False)
    assert abs(out_drive["v_est"] - 1.2) < 1e-3, f"Expected wheel-only v_est=1.2 m/s, got {out_drive['v_est']:.3f}"


def test_end_to_end_impact_freeze_and_recovery_sequence():
    """Simulates f#138..668: impact freeze -> 50 ms staleness -> target_v=+1.19 launch -> target_v=0.0 stop."""
    fusion = IMUEncoderFusionMirror()
    ediff = ElectronicDifferential4WD()
    dt = 0.0025  # 400 Hz
    mps_to_rpm = 60.0 / (2.0 * math.pi * WHEEL_RADIUS * MOTOR_DIR)

    # Phase 1: 50 ms (20 ticks) after impact before staleness trips (frozen a_fwd=-10.76, wheels stopped)
    v_est = 0.0
    for _ in range(20):
        diff = ediff.update(
            target_v=1.19, target_steer_rad=0.15,
            gyro_z_rad_s=-0.187, dt=dt, mu=0.95,
            v_curr=v_est, accel_fwd=-10.76, imu_valid=True,
        )
        f_out = fusion.update(0.0, 0.0, 0.0, 0.0, -0.187, -10.76, diff["steer_rad"], dt=dt, imu_valid=True)
        v_est = f_out["v_est"]
    # Even during the 50 ms pre-staleness transient, forward launch must NOT be pinned at 0
    assert diff["rate_limited_v"] > 0.25, f"Trapped during 50 ms pre-staleness transient: {diff['rate_limited_v']:.3f}"

    # Phase 2: Staleness > 50 ms -> imu_valid=False, frozen IMU values zeroed, planner commands +1.19 m/s
    sim_v = 0.0
    for _ in range(120):
        rpm = sim_v * mps_to_rpm
        f_out = fusion.update(rpm, rpm, rpm, rpm, 0.0, 0.0, ediff.current_steer_rad, dt=dt, imu_valid=False)
        v_est = f_out["v_est"]
        diff = ediff.update(
            target_v=1.19, target_steer_rad=0.15,
            gyro_z_rad_s=math.nan, dt=dt, mu=0.95,
            v_curr=v_est, accel_fwd=math.nan, imu_valid=False,
        )
        # Simple vehicle acceleration response to positive commanded wheel speed
        sim_v += max(-8.0, min(6.0, (diff["rate_limited_v"] - sim_v) * 6.0)) * dt
    assert sim_v > 0.80, f"Robot failed to accelerate forward with IMU offline: sim_v={sim_v:.3f}"
    assert diff["delta_gyro_rad"] == 0.0 and diff["delta_omega_tv"] == 0.0

    # Phase 3: Planner commands BRAKING/STOPPED (target_v=0.0) while wheels come to a stop
    for _ in range(160):
        sim_v = max(0.0, sim_v - 6.0 * dt)
        rpm = sim_v * mps_to_rpm
        f_out = fusion.update(rpm, rpm, rpm, rpm, 0.0, 0.0, ediff.current_steer_rad, dt=dt, imu_valid=False)
        diff = ediff.update(
            target_v=0.0, target_steer_rad=0.15,
            gyro_z_rad_s=math.nan, dt=dt, mu=0.95,
            v_curr=f_out["v_est"], accel_fwd=math.nan, imu_valid=False,
        )
    assert diff["rate_limited_v"] == 0.0
    assert diff["omega_FL"] == 0.0 and diff["omega_FR"] == 0.0
    assert diff["omega_RL"] == 0.0 and diff["omega_RR"] == 0.0


def test_firmware_nonblocking_and_staleness_invariants():
    """Verify ESP32_Main C++ source retains non-blocking IMU recovery, freshness checks, and ABS guard."""
    imu_cpp = open(os.path.join(REPO_ROOT, "3_esp32", "ESP32_Main", "src", "imu_bno08x.cpp"), encoding="utf-8").read()
    main_cpp = open(os.path.join(REPO_ROOT, "3_esp32", "ESP32_Main", "src", "main.cpp"), encoding="utf-8").read()
    ediff_cpp = open(os.path.join(REPO_ROOT, "3_esp32", "ESP32_Main", "src", "electronic_diff.cpp"), encoding="utf-8").read()

    # 1. Zero blocking delay() inside BNO08xIMU::update(), stepRecovery(), or handleSerialCommand()
    for fn_name in ("BNO08xIMU::stepRecovery", "BNO08xIMU::update", "BNO08xIMU::handleSerialCommand"):
        m = re.search(rf"{re.escape(fn_name)}\s*\([^)]*\)\s*\{{", imu_cpp)
        assert m, f"Could not find {fn_name} in imu_bno08x.cpp"
        # Walk balanced braces to extract full function body
        depth = 0
        body_start = m.end() - 1
        idx = body_start
        while idx < len(imu_cpp):
            if imu_cpp[idx] == "{":
                depth += 1
            elif imu_cpp[idx] == "}":
                depth -= 1
                if depth == 0:
                    break
            idx += 1
        body = imu_cpp[body_start:idx + 1]
        code_only = re.sub(r"//[^\n]*|/\*.*?\*/", "", body, flags=re.S)
        assert "delay(" not in code_only, f"Blocking delay() found inside {fn_name}!"
        assert "softReset(" not in code_only, f"Blocking softReset() found inside {fn_name}!"

    # 2. INT-gated SPI send + hardware RST recovery state machine present
    assert "trySendFeatureReportRateUs" in imu_cpp
    assert "digitalRead(int_pin_) != LOW" in imu_cpp
    assert "RECOVERY_RST_LOW" in imu_cpp and "RECOVERY_WAIT_BOOT" in imu_cpp
    assert "kUpdateTimeBudgetUs" in imu_cpp

    # 3. main.cpp gates FLAG_IMU_ONLINE on isFresh(), zeroes stale fields, and passes imu_valid
    assert "s_imu.isFresh()" in main_cpp
    assert "imu_online ? FLAG_IMU_ONLINE : 0" in main_cpp
    assert "inputs.imu_valid" in main_cpp
    assert "wheel_mask, imu_valid" in main_cpp
    assert "ediff_gyro_z = imu_valid ? gyro_z : NAN" in main_cpp

    # 4. electronic_diff.cpp guards ABS floor/ceiling to same-sign deceleration
    assert "prev_v > 0.0f && effective_target_v < v_curr && effective_target_v >= 0.0f" in ediff_cpp
    assert "prev_v < 0.0f && effective_target_v > v_curr && effective_target_v < 0.0f" in ediff_cpp

    # 5. Crest-spike & ramp-governor invariants across sensor_fusion.cpp, electronic_diff.cpp, and main.cpp
    fusion_cpp = open(os.path.join(REPO_ROOT, "3_esp32", "ESP32_Main", "src", "sensor_fusion.cpp"), encoding="utf-8").read()
    assert "kFusionAccelMaxMps2" in fusion_cpp
    assert "kHardCrashAccelMps2" in fusion_cpp
    assert "kHardCrashImpulseMps" in fusion_cpp
    assert "kCrashImpulseDecayMps2" in fusion_cpp
    assert "crash_impulse_mps_" in fusion_cpp
    assert "kEnvelopeMarginMps" in fusion_cpp
    assert "kImpactWheelBeta" in fusion_cpp
    assert "impact_opposes_motion" in fusion_cpp
    assert "impact_is_vertical" in fusion_cpp
    assert "pitch_rate_rad_s" in fusion_cpp
    assert "v_floor = fminf(v_floor, fmaxf(0.0f, wheel_v_act_mps[i]))" in ediff_cpp
    assert "abs_floor = fminf(abs_floor, fmaxf(0.0f, v_wheel_meas))" in ediff_cpp
    assert "RAMP_SPEED_LIMIT_MPS" in main_cpp
    assert "LIMIT(2.5m/s)" not in main_cpp


def test_directional_impact_detection():
    """Only opposing horizontal crashes zero v_est; same-direction spikes and vertical landings do not."""
    dt = 0.0025
    mps_to_rpm = 60.0 / (2.0 * math.pi * WHEEL_RADIUS * MOTOR_DIR)

    # 1. Head-on wall crash while moving forward (opposing -35 m/s^2, small vertical) -> resets v_est to 0
    f_fwd = IMUEncoderFusionMirror()
    rpm_20 = 2.0 * mps_to_rpm
    f_fwd.v_est = 2.0
    for _ in range(10):
        f_fwd.update(rpm_20, rpm_20, rpm_20, rpm_20, 0.0, 0.0, 0.0, dt=dt, imu_valid=True)
    # Even with residual wheelspin at 0.6 m/s during the hit, a -35 m/s^2 opposing horizontal impact resets to 0
    rpm_spin = 0.6 * mps_to_rpm
    out_hit = f_fwd.update(rpm_spin, rpm_spin, rpm_spin, rpm_spin, 0.0, -35.0, 0.0, dt=dt, imu_valid=True, accel_z_m_s2=3.0)
    assert out_hit["v_est"] == 0.0, f"Head-on opposing crash must reset v_est to 0, got {out_hit['v_est']:.3f}"

    # 2. Rear-end wall crash while reversing (opposing +35 m/s^2, small vertical) -> resets v_est to 0
    f_rev = IMUEncoderFusionMirror()
    rpm_neg = -1.2 * mps_to_rpm
    f_rev.v_est = -1.2
    for _ in range(10):
        f_rev.update(rpm_neg, rpm_neg, rpm_neg, rpm_neg, 0.0, 0.0, 0.0, dt=dt, imu_valid=True)
    out_rev = f_rev.update(0.0, 0.0, 0.0, 0.0, 0.0, +35.0, 0.0, dt=dt, imu_valid=True, accel_z_m_s2=2.0)
    assert out_rev["v_est"] == 0.0, f"Reverse opposing crash must reset v_est to 0, got {out_rev['v_est']:.3f}"

    # 3. Same-direction forward crest spike (+41 m/s^2 while moving forward) -> must NOT reset to 0 or inflate v_est
    f_crest = IMUEncoderFusionMirror()
    f_crest.v_est = 2.0
    for _ in range(10):
        f_crest.update(rpm_20, rpm_20, rpm_20, rpm_20, 0.0, 0.0, 0.0, dt=dt, imu_valid=True)
    out_crest = f_crest.update(rpm_20, rpm_20, rpm_20, rpm_20, 0.0, +41.0, 0.0, dt=dt, imu_valid=True, accel_z_m_s2=5.0)
    assert abs(out_crest["v_est"] - 2.0) < 0.05, f"Same-direction crest spike corrupted v_est: {out_crest['v_est']:.3f}"

    # 4. Vertical bridge landing (-28 m/s^2 x-coupling but +60 m/s^2 vertical Z) -> must NOT zero speed
    f_land = IMUEncoderFusionMirror()
    f_land.v_est = 2.0
    for _ in range(10):
        f_land.update(rpm_20, rpm_20, rpm_20, rpm_20, 0.0, 0.0, 0.0, dt=dt, imu_valid=True)
    out_land = f_land.update(rpm_20, rpm_20, rpm_20, rpm_20, 0.0, -28.0, 0.0, dt=dt, imu_valid=True, accel_z_m_s2=60.0)
    assert abs(out_land["v_est"] - 2.0) < 0.05, f"Vertical landing falsely zeroed v_est: {out_land['v_est']:.3f}"


    # 5. Realistic 400 Hz multi-tick ramp-seam shocks (10-33 ms while wheels keep rolling at 1.84-2.44 m/s)
    #    must NOT zero v_est (reproduces session_20261215_203807 f#175/-38, f#7086/-46.9, f#10689/-25.6)
    for v_roll, a_shock, duration_ms in (
        (2.10, -25.6, 20.0),   # f#10689-style ramp exit shock
        (1.84, -38.0, 32.5),   # f#175-style 2-frame shock (imp=1.235 m/s < 1.50)
        (2.09, -46.9, 17.5),   # f#7086-style sharp spike (imp=0.82 m/s < 1.50)
    ):
        f_seam = IMUEncoderFusionMirror()
        rpm_r = v_roll * mps_to_rpm
        f_seam.v_est = v_roll
        for _ in range(10):
            f_seam.update(rpm_r, rpm_r, rpm_r, rpm_r, 0.0, 0.0, 0.0, dt=dt, imu_valid=True)
        n_ticks = int(round(duration_ms / (dt * 1000.0)))
        for _ in range(n_ticks):
            out_s = f_seam.update(rpm_r, rpm_r, rpm_r, rpm_r, 0.0, a_shock, 0.0, dt=dt, imu_valid=True, accel_z_m_s2=3.0)
            assert out_s["v_est"] > 0.8 * v_roll, (
                f"Ramp-seam shock ({a_shock} m/s^2 for {duration_ms}ms at v={v_roll}) falsely reset v_est={out_s['v_est']:.3f}"
            )

    # 6. Sustained wall crash with 4WD wheelspin AND a 1-tick ringing dip below 30 m/s^2 MUST still reset v_est to 0
    f_spin = IMUEncoderFusionMirror()
    rpm_wspin = 2.0 * mps_to_rpm
    f_spin.v_est = 2.0
    for _ in range(10):
        f_spin.update(rpm_wspin, rpm_wspin, rpm_wspin, rpm_wspin, 0.0, 0.0, 0.0, dt=dt, imu_valid=True)
    # 14 ticks (35 ms) at -50 m/s^2 with a 1-tick ringing dip to -15 m/s^2 in the middle
    ringing_profile = [-50.0] * 6 + [-15.0] + [-50.0] * 8
    reset_hit = False
    for a_val in ringing_profile:
        out_w = f_spin.update(rpm_wspin, rpm_wspin, rpm_wspin, rpm_wspin, 0.0, a_val, 0.0, dt=dt, imu_valid=True, accel_z_m_s2=2.0)
        if out_w["v_est"] == 0.0:
            reset_hit = True
            break
    assert reset_hit, f"Sustained wall hit with wheelspin & 1-tick ringing dip failed to reset v_est (got {out_w['v_est']:.3f})"


def test_crest_spike_and_high_speed_landing_impact_do_not_inflate_vest():
    """Crest accel spikes (+21/+41/+54 m/s^2) and pitch-rate transitions must not push v_est or wheel commands up."""
    fusion = IMUEncoderFusionMirror()
    ediff = ElectronicDifferential4WD()
    dt = 0.0025  # 400 Hz
    mps_to_rpm = 60.0 / (2.0 * math.pi * WHEEL_RADIUS * MOTOR_DIR)

    # Settle at 2.5 m/s approaching bridge crest
    v_wheel = 2.50
    rpm = v_wheel * mps_to_rpm
    for _ in range(80):
        f_out = fusion.update(rpm, rpm, rpm, rpm, 0.0, 0.0, 0.0, dt=dt, imu_valid=True)
        diff = ediff.update(
            target_v=2.21, target_steer_rad=0.0, gyro_z_rad_s=0.0, dt=dt, mu=1.0,
            v_curr=f_out["v_est"], accel_fwd=0.0, wheel_v_act=(v_wheel,) * 4, speed_cap_mps=2.50,
        )

    # Crest spikes (+21, +41, +54 m/s^2) plus moderate +18 m/s^2 during high pitch rate (4.5 rad/s)
    crest_accels = [21.0, 41.0, 54.0, 41.0, 21.0, 18.0, 18.0, 15.0, 15.0, 25.0, 54.0, 18.0]
    max_v_est = 0.0
    max_wheel_cmd = 0.0
    for a_spike in crest_accels:
        f_out = fusion.update(
            rpm, rpm, rpm, rpm, 0.0, a_spike, 0.0, dt=dt,
            front_vtrq_avg=-3.0, rear_vtrq_avg=-3.0, imu_valid=True, pitch_rate_rad_s=4.5,
        )
        diff = ediff.update(
            target_v=2.21, target_steer_rad=0.0, gyro_z_rad_s=0.0, dt=dt, mu=1.0,
            v_curr=f_out["v_est"], accel_fwd=a_spike, wheel_v_act=(v_wheel,) * 4, speed_cap_mps=2.50,
        )
        max_v_est = max(max_v_est, f_out["v_est"])
        max_wheel_cmd = max(max_wheel_cmd, diff["v_FL"], diff["v_FR"], diff["v_RL"], diff["v_RR"])

    assert max_v_est < v_wheel + 0.15, f"Crest spike inflated v_est to {max_v_est:.3f} (wheels={v_wheel:.2f})"
    assert max_wheel_cmd <= v_wheel + 1e-6, f"Wheel command ({max_wheel_cmd:.3f}) exceeded measured wheels ({v_wheel:.2f}) while braking"
    assert diff["rate_limited_v"] < v_wheel, f"Expected braking below wheel speed, got {diff['rate_limited_v']:.3f}"


def main():
    tests = [
        test_fusion_reproduces_bug_when_stale_undetected_and_recovers_with_imu_valid_false,
        test_end_to_end_impact_freeze_and_recovery_sequence,
        test_firmware_nonblocking_and_staleness_invariants,
        test_directional_impact_detection,
        test_crest_spike_and_high_speed_landing_impact_do_not_inflate_vest,
    ]
    for fn in tests:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\nAll {len(tests)} IMU fault resilience tests passed.")


if __name__ == "__main__":
    main()
