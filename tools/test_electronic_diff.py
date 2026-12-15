#!/usr/bin/env python3
"""
Unit tests for ElectronicDifferential4WD:
  - Physics Kamm front friction circle (lateral load vs steer angle, weight transfer)
  - Smooth braking engagement & slip tapers (no zero-brake cliff on US / mild OS)
  - Inside/outside front L/R load split
  - Two-layer per-wheel smart ABS (preventive slip-ratio floor + reactive torque relief)
"""

import math
import os
import sys

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PLANNER_DIR = os.path.join(REPO_ROOT, "5_webots", "simulation", "my_project", "controllers", "tof_path_planner")
for p in (REPO_ROOT, PLANNER_DIR):
    if p not in sys.path:
        sys.path.insert(0, p)

from electronic_diff_4wd import ElectronicDifferential4WD, VTRQ_FULL_V


def _run_steady(ediff, steps=40, **kwargs):
    out = None
    for _ in range(steps):
        out = ediff.update(**kwargs)
    return out


def test_kamm_lateral_load_vs_steer_angle():
    """Slow hairpin (low a_y, high steer) must allow more front drive than fast kink (high a_y, small steer)."""
    ed_slow = ElectronicDifferential4WD()
    slow = _run_steady(
        ed_slow, steps=30,
        target_v=2.0, target_steer_rad=math.radians(30.0),
        gyro_z_rad_s=3.5, dt=1.0 / 120.0, mu=1.0, v_curr=0.9, accel_fwd=1.0,
    )

    ed_fast = ElectronicDifferential4WD()
    fast = _run_steady(
        ed_fast, steps=30,
        target_v=3.5, target_steer_rad=math.radians(8.0),
        gyro_z_rad_s=3.2, dt=1.0 / 120.0, mu=1.0, v_curr=3.0, accel_fwd=1.0,
    )

    # Outer front (FR in left turn) should have significantly more drive authority in slow hairpin than fast kink
    assert slow["vtrq_max_FR"] > fast["vtrq_max_FR"] + 1.5, (
        f"Expected slow hairpin FR drive ({slow['vtrq_max_FR']:.2f}V) >> fast kink ({fast['vtrq_max_FR']:.2f}V)"
    )
    assert fast["vtrq_max_FR"] < 2.2, f"Fast 0.98g kink should tightly cap front drive, got {fast['vtrq_max_FR']:.2f}V"


def test_weight_transfer_drive_vs_brake():
    """Braking loads front tires (large Kamm circle); hard launch unloads front tires (tighter Kamm circle)."""
    ed_brk = ElectronicDifferential4WD()
    brk = _run_steady(
        ed_brk, steps=30,
        target_v=0.8, target_steer_rad=math.radians(15.0),
        gyro_z_rad_s=4.4, dt=1.0 / 120.0, mu=1.0, v_curr=2.2, accel_fwd=-7.5,
    )
    ed_drv = ElectronicDifferential4WD()
    drv = _run_steady(
        ed_drv, steps=30,
        target_v=3.2, target_steer_rad=math.radians(15.0),
        gyro_z_rad_s=4.4, dt=1.0 / 120.0, mu=1.0, v_curr=2.2, accel_fwd=4.0,
    )
    # Loaded outer front (FR) under trail braking must keep strong brake authority (>> old ~3.26V steer heuristic)
    assert abs(brk["vtrq_min_FR"]) > 5.5, f"Expected strong outer front trail-brake, got {brk['vtrq_min_FR']:.2f}V"
    assert abs(brk["vtrq_min_FR"]) > drv["vtrq_max_FR"] + 3.0, (
        f"Braking circle ({abs(brk['vtrq_min_FR']):.2f}V) should far exceed corner-accel drive circle ({drv['vtrq_max_FR']:.2f}V)"
    )

    # High-speed back-EMF-limited straight (low real accel_fwd) must not be falsely unloaded like a 0.7g launch
    ed_hi = ElectronicDifferential4WD()
    hi = _run_steady(
        ed_hi, steps=30,
        target_v=4.0, target_steer_rad=0.0,
        gyro_z_rad_s=0.0, dt=1.0 / 120.0, mu=1.0, v_curr=2.8, accel_fwd=1.2,
    )
    ed_launch = ElectronicDifferential4WD()
    launch = _run_steady(
        ed_launch, steps=30,
        target_v=3.5, target_steer_rad=0.0,
        gyro_z_rad_s=0.0, dt=1.0 / 120.0, mu=1.0, v_curr=0.6, accel_fwd=7.0,
    )
    assert hi["vtrq_max_FR"] > launch["vtrq_max_FR"] + 0.8, (
        f"High-speed straight ({hi['vtrq_max_FR']:.2f}V) should allow more front drive than 0.7g launch ({launch['vtrq_max_FR']:.2f}V)"
    )


def test_smooth_brake_engagement_and_slip_tapers():
    """Braking ramps smoothly over 0.05..0.20 m/s deficit and never drops to 0 V on understeer or mild non-CS oversteer."""
    ed = ElectronicDifferential4WD()
    out_coast = _run_steady(ed, steps=15, target_v=1.97, target_steer_rad=0.0, gyro_z_rad_s=0.0, v_curr=2.0, accel_fwd=0.0)
    out_mild = _run_steady(ed, steps=15, target_v=1.88, target_steer_rad=0.0, gyro_z_rad_s=0.0, v_curr=2.0, accel_fwd=-2.0)
    out_full = _run_steady(ed, steps=15, target_v=1.00, target_steer_rad=0.0, gyro_z_rad_s=0.0, v_curr=2.0, accel_fwd=-7.5)
    assert out_coast["vtrq_min_FL"] == 0.0
    assert -VTRQ_FULL_V < out_mild["vtrq_min_FL"] < -1.0, f"Expected mid-ramp brake, got {out_mild['vtrq_min_FL']:.2f}V"
    assert out_full["vtrq_min_FL"] < out_mild["vtrq_min_FL"] - 2.0

    # Understeer while braking: steering +20 deg left, actual gyro_z lagging at +1.0 rad/s
    ed_us = ElectronicDifferential4WD()
    us = _run_steady(
        ed_us, steps=30,
        target_v=0.8, target_steer_rad=math.radians(20.0),
        gyro_z_rad_s=1.0, dt=1.0 / 120.0, mu=1.0, v_curr=2.0, accel_fwd=-5.0,
    )
    assert us["vtrq_min_FR"] < -2.0, f"Understeer during braking must NOT zero front brakes (got {us['vtrq_min_FR']:.2f}V)"

    # Mild oversteer (still turned in, not countersteering) while braking: rear cuts to 0, front retains graduated brake
    ed_os = ElectronicDifferential4WD()
    os_out = _run_steady(
        ed_os, steps=10,
        target_v=0.8, target_steer_rad=math.radians(12.0),
        gyro_z_rad_s=4.2, dt=1.0 / 120.0, mu=1.0, v_curr=2.0, accel_fwd=-4.0,
    )
    assert os_out["vtrq_min_RL"] == 0.0 and os_out["vtrq_min_RR"] == 0.0, "Rear brakes must release during oversteer"
    if not os_out["is_countersteering"]:
        assert os_out["vtrq_min_FR"] < -0.5, f"Mild non-CS oversteer should taper front brake, got {os_out['vtrq_min_FR']:.2f}V"


def test_front_lr_lateral_load_split():
    """Unloaded inside front wheel must get tighter bounds than loaded outside front wheel."""
    ed_left = ElectronicDifferential4WD()
    left = _run_steady(
        ed_left, steps=25,
        target_v=0.8, target_steer_rad=math.radians(15.0),
        gyro_z_rad_s=3.5, dt=1.0 / 120.0, mu=1.0, v_curr=2.0, accel_fwd=-5.0,
    )
    # Left turn (+gyro_z): FL is inside, FR is outside
    assert abs(left["vtrq_min_FL"]) < abs(left["vtrq_min_FR"]) - 1.0, (
        f"Left turn: inner FL ({left['vtrq_min_FL']:.2f}V) should be lighter than outer FR ({left['vtrq_min_FR']:.2f}V)"
    )

    ed_right = ElectronicDifferential4WD()
    right = _run_steady(
        ed_right, steps=25,
        target_v=0.8, target_steer_rad=math.radians(-15.0),
        gyro_z_rad_s=-3.5, dt=1.0 / 120.0, mu=1.0, v_curr=2.0, accel_fwd=-5.0,
    )
    # Right turn (-gyro_z): FR is inside, FL is outside
    assert abs(right["vtrq_min_FR"]) < abs(right["vtrq_min_FL"]) - 1.0, (
        f"Right turn: inner FR ({right['vtrq_min_FR']:.2f}V) should be lighter than outer FL ({right['vtrq_min_FL']:.2f}V)"
    )


def test_smart_abs_layer1_preventive_slip_floor():
    """Layer 1 prevents any wheel (including inside rear under TV) from being commanded deep into brake slip."""
    # Hard turn braking at 2.2 m/s (clean mu=1.0 vs dusty mu=0.5)
    ed_clean = ElectronicDifferential4WD()
    ed_clean.rate_limited_speed = 1.6  # simulate already-ramped low target speed
    out_clean = _run_steady(
        ed_clean, steps=25,
        target_v=0.5, target_steer_rad=math.radians(15.0),
        gyro_z_rad_s=3.5, dt=1.0 / 120.0, mu=1.0, v_curr=2.2, accel_fwd=-6.0,
    )
    v_gnd_rl = 2.2 - 0.5 * ed_clean.W_r * 3.5
    v_gnd_rr = 2.2 + 0.5 * ed_clean.W_r * 3.5
    slip_rl = (v_gnd_rl - out_clean["v_RL"]) / v_gnd_rl
    slip_rr = (v_gnd_rr - out_clean["v_RR"]) / v_gnd_rr
    assert slip_rl <= 0.12, f"Inside rear RL commanded slip too deep: {slip_rl*100:.1f}%"
    assert slip_rr <= 0.12, f"Outer rear RR commanded slip too deep: {slip_rr*100:.1f}%"
    assert out_clean["abs_active_mask"] != 0, "Expected smart ABS Layer 1 to engage"

    # Dust (mu=0.5) must tighten target slip relative to clean floor (mu=1.0) in straight braking
    ed_str_clean = ElectronicDifferential4WD()
    ed_str_clean.rate_limited_speed = 1.2
    sc = ed_str_clean.update(target_v=0.0, target_steer_rad=0.0, gyro_z_rad_s=0.0, dt=1.0 / 120.0, mu=1.0, v_curr=2.0, accel_fwd=-5.0)
    ed_str_dust = ElectronicDifferential4WD()
    ed_str_dust.rate_limited_speed = 1.2
    sd = ed_str_dust.update(target_v=0.0, target_steer_rad=0.0, gyro_z_rad_s=0.0, dt=1.0 / 120.0, mu=0.5, v_curr=2.0, accel_fwd=-3.0)
    assert sd["v_RL"] > sc["v_RL"] + 0.04, (
        f"Dust ABS floor ({sd['v_RL']:.3f} m/s) should be higher (tighter slip) than clean ({sc['v_RL']:.3f} m/s)"
    )

    # Low speed (< 0.35 m/s): ABS must disengage so car comes to a full stop
    ed_stop = ElectronicDifferential4WD()
    ed_stop.rate_limited_speed = 0.0
    st = ed_stop.update(target_v=0.0, target_steer_rad=0.0, gyro_z_rad_s=0.0, dt=1.0 / 120.0, mu=1.0, v_curr=0.25, accel_fwd=-2.0)
    assert st["abs_active_mask"] == 0 and st["v_RL"] == 0.0, f"ABS must disengage below 0.35 m/s, got {st['v_RL']}"


def test_smart_abs_layer2_reactive_torque_relief():
    """Layer 2 relieves braking torque ONLY on a wheel that actually dives past target slip."""
    ed_norm = ElectronicDifferential4WD()
    ed_norm.rate_limited_speed = 1.85
    norm = ed_norm.update(
        target_v=0.2, target_steer_rad=0.0, gyro_z_rad_s=0.0,
        dt=1.0 / 120.0, mu=1.0, v_curr=2.0, accel_fwd=-6.0,
        wheel_v_act=(1.92, 1.92, 1.90, 1.90),  # ~4-5% slip: all healthy
    )

    ed_lock = ElectronicDifferential4WD()
    ed_lock.rate_limited_speed = 1.85
    lock = ed_lock.update(
        target_v=0.2, target_steer_rad=0.0, gyro_z_rad_s=0.0,
        dt=1.0 / 120.0, mu=1.0, v_curr=2.0, accel_fwd=-6.0,
        wheel_v_act=(1.92, 1.92, 1.40, 1.90),  # RL diving to 30% slip!
    )

    assert (lock["abs_active_mask"] & (1 << 2)) != 0, "RL ABS bit must be set on lockup"
    assert abs(lock["vtrq_min_RL"]) < 0.15, f"Locking RL must relieve brake torque near 0V, got {lock['vtrq_min_RL']:.2f}V"
    assert abs(lock["vtrq_ff_RL"]) < 0.15, f"Locking RL must relieve negative brake FF, got {lock['vtrq_ff_RL']:.2f}V"
    # Other 3 wheels untouched
    assert abs(lock["vtrq_min_FL"] - norm["vtrq_min_FL"]) < 1e-4
    assert abs(lock["vtrq_min_FR"] - norm["vtrq_min_FR"]) < 1e-4
    assert abs(lock["vtrq_min_RR"] - norm["vtrq_min_RR"]) < 1e-4


def test_biased_negative_vcurr_forward_launch_not_trapped():
    """Frozen-IMU biased v_curr=-0.74 with target_v=+1.19 must NOT trap rate_limited_v at 0 or -0.30."""
    # Case 1: Starting from standstill (rate_limited_speed == 0.0)
    ed = ElectronicDifferential4WD()
    out = _run_steady(
        ed, steps=80,
        target_v=1.19, target_steer_rad=0.0,
        gyro_z_rad_s=-0.187, dt=1.0 / 400.0, mu=0.95,
        v_curr=-0.74, accel_fwd=-10.76,
    )
    assert out["rate_limited_v"] > 0.35, (
        f"Forward launch trapped by negative v_curr=-0.74: rate_limited_v={out['rate_limited_v']:.3f}"
    )
    for w in ("v_FL", "v_FR", "v_RL", "v_RR"):
        assert out[w] > 0.35, f"Wheel {w} not commanding forward launch: {out[w]:.3f}"

    # Case 2: Starting from negative rate_limited_speed (-0.31 m/s) and commanding forward (+1.19)
    ed_rev = ElectronicDifferential4WD()
    ed_rev.rate_limited_speed = -0.31
    out_rev = _run_steady(
        ed_rev, steps=120,
        target_v=1.19, target_steer_rad=0.0,
        gyro_z_rad_s=-0.187, dt=1.0 / 400.0, mu=0.95,
        v_curr=-0.74, accel_fwd=-10.76,
    )
    assert out_rev["rate_limited_v"] > 0.35, (
        f"Forward recovery from -0.31 trapped by negative v_curr=-0.74: rate_limited_v={out_rev['rate_limited_v']:.3f}"
    )

    # Case 3: Symmetric opposite-sign case (v_curr=+0.74, target_v=-1.19 from standstill)
    ed_sym = ElectronicDifferential4WD()
    out_sym = _run_steady(
        ed_sym, steps=80,
        target_v=-1.19, target_steer_rad=0.0,
        gyro_z_rad_s=0.0, dt=1.0 / 400.0, mu=0.95,
        v_curr=0.74, accel_fwd=10.76,
    )
    assert out_sym["rate_limited_v"] < -0.35, (
        f"Reverse launch trapped by positive v_curr=+0.74: rate_limited_v={out_sym['rate_limited_v']:.3f}"
    )


def test_biased_negative_vcurr_standstill_braking_no_negative_rpm():
    """During standstill braking (target_v=0.0) with biased v_curr=-0.74, wheels must stop at 0 RPM."""
    # Case 1: Starting from standstill with non-zero steer and frozen gyro_z=-0.187 (no RL=+38/RR=-38 TV spin)
    ed_zero = ElectronicDifferential4WD()
    out_zero = _run_steady(
        ed_zero, steps=60,
        target_v=0.0, target_steer_rad=0.25,
        gyro_z_rad_s=-0.187, dt=1.0 / 400.0, mu=0.95,
        v_curr=-0.74, accel_fwd=-10.76,
    )
    assert abs(out_zero["rate_limited_v"]) < 1e-6, f"Expected 0.0 m/s, got {out_zero['rate_limited_v']:.3f}"
    assert out_zero["delta_omega_tv"] == 0.0, f"Rear TV must not fire at standstill: {out_zero['delta_omega_tv']:.3f}"
    for w in ("omega_FL", "omega_FR", "omega_RL", "omega_RR"):
        assert out_zero[w] == 0.0, f"Expected zero {w} at standstill, got {out_zero[w]:.3f}"

    # Case 2: Previously reversing at -0.31 m/s, now BRAKING/STOPPED (target_v=0.0) with biased v_curr=-0.74
    ed_hold = ElectronicDifferential4WD()
    ed_hold.rate_limited_speed = -0.31
    out_hold = _run_steady(
        ed_hold, steps=80,
        target_v=0.0, target_steer_rad=0.0,
        gyro_z_rad_s=-0.187, dt=1.0 / 400.0, mu=0.95,
        v_curr=-0.74, accel_fwd=-10.76,
    )
    assert abs(out_hold["rate_limited_v"]) < 1e-6, (
        f"Standstill braking pinned negative by abs_ceil: rate_limited_v={out_hold['rate_limited_v']:.3f}"
    )
    for w in ("omega_FL", "omega_FR", "omega_RL", "omega_RR"):
        assert out_hold[w] == 0.0, f"Negative RPM forced during standstill braking: {w}={out_hold[w]:.3f}"


def test_imu_stale_disables_gyro_assist_and_rear_tv():
    """When IMU is stale (imu_valid=False or NaN gyro_z), gyro assist, Rear TV, and false US cutoff disable cleanly."""
    # First excite gyro countersteer and Rear TV with valid IMU
    ed = ElectronicDifferential4WD()
    active = _run_steady(
        ed, steps=40,
        target_v=2.0, target_steer_rad=math.radians(15.0),
        gyro_z_rad_s=5.0, dt=1.0 / 400.0, mu=0.95,
        v_curr=2.0, accel_fwd=0.0, imu_valid=True,
    )
    assert abs(active["delta_gyro_rad"]) > 0.05, "Expected active gyro countersteer before IMU fault"
    assert abs(active["delta_omega_tv"]) > 0.5, "Expected active Rear TV before IMU fault"

    # Now IMU goes stale (both via imu_valid=False and via NaN gyro_z matching ESP32 C++ path)
    stale = _run_steady(
        ed, steps=60,
        target_v=2.0, target_steer_rad=math.radians(15.0),
        gyro_z_rad_s=-0.187, dt=1.0 / 400.0, mu=0.95,
        v_curr=2.0, accel_fwd=-10.76, imu_valid=False,
    )
    # Compare against falsely treating zeroed gyro_z=0 as valid (which triggers false understeer cutoff)
    ed_fake_us = ElectronicDifferential4WD()
    fake_us = _run_steady(
        ed_fake_us, steps=60,
        target_v=2.0, target_steer_rad=math.radians(15.0),
        gyro_z_rad_s=0.0, dt=1.0 / 400.0, mu=0.95,
        v_curr=2.0, accel_fwd=0.0, imu_valid=True,
    )
    assert abs(stale["delta_gyro_rad"]) < 1e-5, f"Gyro assist should unwind to 0 when IMU stale, got {stale['delta_gyro_rad']}"
    assert stale["delta_omega_tv"] == 0.0 and stale["delta_vtrq_tv"] == 0.0, "Rear TV must disable when IMU stale"
    assert stale["slip_state"] == "NORMAL", f"Must not falsely latch understeer/oversteer when IMU stale: {stale['slip_state']}"
    assert stale["vtrq_max_FR"] > fake_us["vtrq_max_FR"] * 2.0, (
        f"Front drive should not suffer false US cutoff when IMU stale: stale={stale['vtrq_max_FR']:.2f}V vs fake_us={fake_us['vtrq_max_FR']:.2f}V"
    )

    # NaN gyro_z path (exact C++ convention)
    ed_nan = ElectronicDifferential4WD()
    out_nan = _run_steady(
        ed_nan, steps=40,
        target_v=2.0, target_steer_rad=math.radians(20.0),
        gyro_z_rad_s=math.nan, dt=1.0 / 400.0, mu=0.95,
        v_curr=2.0, accel_fwd=math.nan,
    )
    assert out_nan["delta_gyro_rad"] == 0.0
    assert out_nan["delta_omega_tv"] == 0.0
    assert out_nan["slip_state"] == "NORMAL"
    assert math.isfinite(out_nan["v_FL"]) and math.isfinite(out_nan["vtrq_max_FR"])


def test_abs_floors_capped_at_measured_wheel_speed_and_ramp_cap():
    """Inflated v_est must never push ABS floors above measured wheel speed, and ramp cap limits wheel commands."""
    # Flight-log Lap 21 state: v_est=3.50, wheels=2.49, target=2.21
    ed21 = ElectronicDifferential4WD()
    ed21.rate_limited_speed = 3.12
    out21 = _run_steady(
        ed21, steps=40,
        target_v=2.21, target_steer_rad=0.0, gyro_z_rad_s=0.0,
        dt=1.0 / 400.0, mu=1.0, v_curr=3.50, accel_fwd=0.0,
        wheel_v_act=(2.49, 2.49, 2.49, 2.49), speed_cap_mps=2.50,
    )
    assert out21["rate_limited_v"] <= 2.49 + 1e-6, f"Central ABS floor exceeded measured wheels: {out21['rate_limited_v']:.3f}"
    for w in ("v_FL", "v_FR", "v_RL", "v_RR"):
        assert out21[w] <= 2.49 + 1e-6, f"Wheel {w} commanded faster than measured wheel (2.49): {out21[w]:.3f}"

    # Flight-log Lap 31 state: v_est=3.69, wheels=2.83, target=2.24, ramp governor cap=2.50
    ed31 = ElectronicDifferential4WD()
    ed31.rate_limited_speed = 3.29
    out31 = ed31.update(
        target_v=2.24, target_steer_rad=math.radians(10.0), gyro_z_rad_s=1.0,
        dt=1.0 / 400.0, mu=1.0, v_curr=3.69, accel_fwd=0.0,
        wheel_v_act=(2.83, 2.83, 2.83, 2.83), speed_cap_mps=2.50,
    )
    assert out31["rate_limited_v"] <= 2.50 + 1e-6, f"Ramp cap did not clamp rate_limited_v: {out31['rate_limited_v']:.3f}"
    for w in ("v_FL", "v_FR", "v_RL", "v_RR"):
        assert out31[w] <= 2.50 + 1e-6, f"Ramp cap did not clamp {w}: {out31[w]:.3f}"

    # Even without a ramp cap, an inflated v_est=3.69 with wheels at 2.49 must never command > 2.49 while braking
    ed_nocap = ElectronicDifferential4WD()
    ed_nocap.rate_limited_speed = 2.49
    out_nocap = _run_steady(
        ed_nocap, steps=20,
        target_v=2.21, target_steer_rad=0.0, gyro_z_rad_s=0.0,
        dt=1.0 / 400.0, mu=1.0, v_curr=3.69, accel_fwd=0.0,
        wheel_v_act=(2.49, 2.49, 2.49, 2.49),
    )
    for w in ("v_FL", "v_FR", "v_RL", "v_RR"):
        assert out_nocap[w] <= 2.49 + 1e-6, f"Un-capped ABS floor accelerated {w} above measured 2.49: {out_nocap[w]:.3f}"


def test_gyro_speed_scheduling_and_soft_deadband():
    """High-speed 1/v gyro scheduling keeps open-loop gain < 0.75 while soft deadband ignores bump chatter."""
    # 1. Straight-line yaw chatter within 0.38 rad/s soft deadband produces zero servo deflection
    ed_db = ElectronicDifferential4WD()
    out_db = _run_steady(
        ed_db, steps=40,
        target_v=2.5, target_steer_rad=0.0, gyro_z_rad_s=0.35,
        dt=1.0 / 400.0, mu=1.0, v_curr=2.5, accel_fwd=0.0,
    )
    assert out_db["delta_gyro_rad"] == 0.0, f"Expected zero gyro assist inside deadband, got {out_db['delta_gyro_rad']:.4f}"

    # 2. High-speed open-loop DC gain K_loop = |delta_gyro / excess_db| * (v / L) stays bounded < 0.75
    for v_test in (2.2, 3.5):
        ed_hi = ElectronicDifferential4WD()
        out_hi = _run_steady(
            ed_hi, steps=80,
            target_v=v_test, target_steer_rad=0.0, gyro_z_rad_s=2.0,
            dt=1.0 / 400.0, mu=1.0, v_curr=v_test, accel_fwd=0.0,
        )
        excess_db = 2.0 - 0.38
        kp_eff = abs(out_hi["delta_gyro_rad"]) / excess_db
        k_loop = kp_eff * (v_test / ed_hi.L)
        assert k_loop < 0.75, f"Open-loop gyro gain too high at v={v_test} m/s: K_loop={k_loop:.3f}"
        assert out_hi["delta_gyro_rad"] < -math.radians(2.0), (
            f"Oversteer assist too weak at v={v_test} m/s: {math.degrees(out_hi['delta_gyro_rad']):.2f} deg"
        )

    # 3. Genuine spin/oversteer (excess_yaw = 3.0 rad/s at 2.0 m/s) still produces decisive countersteer
    ed_os = ElectronicDifferential4WD()
    out_os = _run_steady(
        ed_os, steps=80,
        target_v=2.0, target_steer_rad=0.0, gyro_z_rad_s=3.0,
        dt=1.0 / 400.0, mu=1.0, v_curr=2.0, accel_fwd=0.0,
    )
    assert out_os["delta_gyro_rad"] < -math.radians(6.5), (
        f"Expected decisive countersteer on 3.0 rad/s oversteer, got {math.degrees(out_os['delta_gyro_rad']):.2f} deg"
    )


def main():
    tests = [
        test_kamm_lateral_load_vs_steer_angle,
        test_weight_transfer_drive_vs_brake,
        test_smooth_brake_engagement_and_slip_tapers,
        test_front_lr_lateral_load_split,
        test_smart_abs_layer1_preventive_slip_floor,
        test_smart_abs_layer2_reactive_torque_relief,
        test_biased_negative_vcurr_forward_launch_not_trapped,
        test_biased_negative_vcurr_standstill_braking_no_negative_rpm,
        test_imu_stale_disables_gyro_assist_and_rear_tv,
        test_abs_floors_capped_at_measured_wheel_speed_and_ramp_cap,
        test_gyro_speed_scheduling_and_soft_deadband,
    ]
    for fn in tests:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\nAll {len(tests)} electronic_diff tests passed.")


if __name__ == "__main__":
    main()
