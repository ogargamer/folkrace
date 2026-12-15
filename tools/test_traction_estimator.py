#!/usr/bin/env python3
"""
================================================================================
  HOST-NATIVE SYNTHETIC UNIT & CLOSED-LOOP PHYSICS TESTS:
  ONLINE TIRE-FRICTION (MU) ESTIMATOR & C++ SL-MPC DYNAMIC SCALING
================================================================================
  Deterministic tests covering:
    1. Clean high-grip cornering (zero false downward drift)
    2. Combined heavy braking + cornering on clean tires (no false dust decay)
    3. Sustained understeer saturation -> smooth downward convergence + rate cap
    4. Sustained oversteer saturation -> planar accel (not inflated v * gyro_z)
    5. Upward floor correction during clean high-g cornering
    6. Every freeze gate (f_tof, shield, recovery, ramp/pitch/roll, low_speed,
       steer_transient, no_accel, 3WD/back-EMF straight shortfall)
    7. Shadow mode vs active mode, AutonomousBrain.reset(), and debug_recorder
    8. Compiled C++ SL-MPC DLL dynamic scaling (v_cruise_min & shield escape_speed)
    9. Closed-loop nonlinear tire-saturation physics simulation (clean vs dusty
       degrading adaptive vs fixed high mu, plus proximity/recovery freeze)
================================================================================
"""

from __future__ import annotations

import math
import os
import sys
import tempfile
import time
from typing import Any, Dict, List, Tuple

import numpy as np

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PLANNERS_DIR = os.path.join(
    REPO_ROOT, "5_webots", "simulation", "my_project", "controllers", "tof_path_planner"
)
PI4_DIR = os.path.join(REPO_ROOT, "2_pi4")
for p in (REPO_ROOT, PLANNERS_DIR, PI4_DIR):
    if p not in sys.path and os.path.exists(p):
        sys.path.insert(0, p)

from brain.traction_estimator import OnlineTractionEstimator
from brain.autonomous_brain import AutonomousBrain
from brain.cpp_smart_hybrid_costmap import CppSmartHybridCostmap, SENSOR_NAMES
from brain.planner_sl_mpc import CurvilinearSLMPC
from brain.planner_config import GRAVITY_G, WHEELBASE, MAX_STEERING_RAD, TRACTION_EST_MU_MIN
from electronic_diff_4wd import ElectronicDifferential4WD
from debug_recorder import TelemetryFlightRecorder, TelemetryLogReader


DT = 1.0 / 60.0


def _open_tofs(dist_m: float = 2.40) -> Dict[str, float]:
    return {name: float(dist_m) for name in SENSOR_NAMES}


def make_estimator(**kw) -> OnlineTractionEstimator:
    """Estimator with a low floor, so tests check convergence on dust rather than the configured TRACTION_EST_MU_MIN."""
    return OnlineTractionEstimator(**{"mu_min": 0.35, **kw})


# ------------------------------------------------------------------------------
# TEST 1: Clean High-Grip Cornering (Zero False Downward Drift)
# ------------------------------------------------------------------------------
def test_1_clean_high_grip_cornering() -> None:
    print("[Test 1] Clean high-grip cornering (zero false downward drift)...")
    est = make_estimator(mu_clean=0.92, shadow_mode=False)
    rng = np.random.default_rng(42)

    v = 2.10
    steer = 0.24  # ~13.8 deg steady turn
    omega_kin = (v * math.tan(steer)) / WHEELBASE  # ~3.88 rad/s
    # Clean tire with realistic ~8% linear compliance + small sensor noise
    for i in range(180):  # 3.0 s
        gyro_z = omega_kin * 0.92 + float(rng.normal(0.0, 0.05))
        a_lat = v * gyro_z + float(rng.normal(0.0, 0.15))
        a_fwd = float(rng.normal(0.0, 0.12))
        res = est.update(
            v_est=v,
            steer_cmd_rad=steer,
            gyro_z_rad_s=gyro_z,
            accel_fwd=a_fwd,
            accel_lat=a_lat,
            slip_state="NORMAL",
            f_tof_m=1.80,
            shield_active=False,
            recovery_state="NORMAL_DRIVE",
            is_on_ramp=False,
            pitch_deg=0.5,
            roll_deg=2.0,
            dt=DT,
        )
    assert est.updates_down == 0, f"Unexpected downward updates on clean corner: {est.updates_down}"
    assert abs(est.mu_est - 0.92) < 1e-6, f"Expected mu_est=0.92, got {est.mu_est}"
    assert not res["frozen"]
    print(f"  -> PASSED (mu_est={est.mu_est:.4f}, updates_down={est.updates_down})")


# ------------------------------------------------------------------------------
# TEST 2: Combined Heavy Braking + Cornering on Clean Tires
# ------------------------------------------------------------------------------
def test_2_combined_braking_cornering_clean() -> None:
    print("[Test 2] Combined heavy braking + cornering on clean tires (no false decay)...")
    est = make_estimator(mu_clean=0.92, shadow_mode=False)

    # Car brakes hard at -7.5 m/s^2 while turning in (a_lat = 5.5 m/s^2 -> planar = 9.30 m/s^2 = 0.948g)
    # Even if front tires push (large understeer yaw deficit), planar friction is ~0.95g >= mu_est!
    v = 2.50
    steer = 0.35
    omega_kin = (v * math.tan(steer)) / WHEELBASE
    for _ in range(90):  # 1.5 s
        gyro_z = omega_kin * 0.45  # Heavy lateral yaw deficit because brakes consume longitudinal grip
        res = est.update(
            v_est=v,
            steer_cmd_rad=steer,
            gyro_z_rad_s=gyro_z,
            accel_fwd=-7.50,
            accel_lat=5.50,
            slip_state="UNDERSTEER",
            f_tof_m=1.20,
            dt=DT,
        )
    assert est.updates_down == 0, f"False dust decay during clean trail braking: updates_down={est.updates_down}"
    assert 0.92 <= est.mu_est <= res["mu_obs"] + 1e-6, f"mu_est left the 0.92..demonstrated range: {est.mu_est}"
    assert res["mu_obs"] > 0.92, f"Expected planar mu_obs > 0.92, got {res['mu_obs']}"
    print(f"  -> PASSED (mu_est={est.mu_est:.4f}, mu_obs={res['mu_obs']:.4f}, sat={res['sat_state']})")


# ------------------------------------------------------------------------------
# TEST 3: Sustained Understeer Saturation + Per-Second Rate Cap + Short Bump Rejection
# ------------------------------------------------------------------------------
def test_3_sustained_understeer_and_rate_cap() -> None:
    print("[Test 3] Sustained understeer saturation -> smooth convergence & rate cap...")
    max_down_rate = 0.08
    est = make_estimator(
        mu_clean=0.92,
        max_down_rate=max_down_rate,
        down_confirm_s=0.10,
        shadow_mode=False,
    )

    v = 2.20
    steer = 0.35
    mu_true = 0.50
    a_lat_true = mu_true * GRAVITY_G  # 4.903 m/s^2
    gyro_z_true = a_lat_true / v      # 2.23 rad/s vs omega_kin = 6.06 rad/s

    # 3a. Brief 60 ms dusty patch (< 100 ms confirm) must NOT drop mu_est
    for _ in range(3):  # 50 ms
        est.update(v_est=v, steer_cmd_rad=steer, gyro_z_rad_s=gyro_z_true,
                   accel_fwd=0.0, accel_lat=a_lat_true, slip_state="UNDERSTEER", dt=DT)
    assert math.isclose(est.mu_est, 0.92, abs_tol=1e-9), "Short <100ms dusty spot should not drop mu_est"

    # Reset timers with 1 clean frame
    est.update(v_est=v, steer_cmd_rad=0.0, gyro_z_rad_s=0.0,
               accel_fwd=0.0, accel_lat=0.0, slip_state="NORMAL", dt=DT)
    # Wait past steer transient (steer jumped 0.35 -> 0.0 -> 0.35)
    est.reset(mu_clean=0.92)

    # 3b. Sustained dusty understeer for 8.0 s -> smooth convergence & strict per-tick cap
    prev_mu = est.mu_est
    max_observed_rate = 0.0
    for step in range(480):  # 8.0 s
        res = est.update(
            v_est=v,
            steer_cmd_rad=steer,
            gyro_z_rad_s=gyro_z_true,
            accel_fwd=0.0,
            accel_lat=a_lat_true,
            slip_state="UNDERSTEER",
            f_tof_m=1.50,
            dt=DT,
        )
        drop_rate = (prev_mu - est.mu_est) / DT
        assert drop_rate <= max_down_rate + 1e-6, (
            f"Rate cap violated at step {step}: {drop_rate:.4f} > {max_down_rate:.4f} mu/s"
        )
        if drop_rate > max_observed_rate:
            max_observed_rate = drop_rate
        if step < 5:  # first 83 ms (< 100 ms confirm)
            assert math.isclose(est.mu_est, 0.92, abs_tol=1e-9), (
                f"Decayed before 100ms confirmation at step {step}: mu={est.mu_est}"
            )
        prev_mu = est.mu_est

    assert abs(est.mu_est - mu_true) <= 0.04, f"Expected convergence near {mu_true}, got {est.mu_est:.4f}"
    assert est.updates_down > 100
    print(
        f"  -> PASSED (mu_est={est.mu_est:.4f} -> true={mu_true:.2f}, "
        f"max_rate={max_observed_rate:.4f} <= {max_down_rate:.4f} mu/s)"
    )


# ------------------------------------------------------------------------------
# TEST 4: Sustained Oversteer Saturation (Uses Planar Accel, NOT Inflated v * gyro_z)
# ------------------------------------------------------------------------------
def test_4_sustained_oversteer_planar_not_v_gyro() -> None:
    print("[Test 4] Sustained oversteer -> uses planar accel, not inflated v * gyro_z...")
    est = make_estimator(mu_clean=0.92, max_down_rate=0.08, shadow_mode=False)

    # Rear breaks loose into a spin: gyro_z = 8.0 rad/s at v = 2.5 m/s -> v * gyro_z = 20.0 m/s^2 (2.04g!)
    # True planar tire force on dusty floor is only 0.48g (a_fwd = -1.5, a_lat = 4.46 -> hypot = 4.71 m/s^2 = 0.48g)
    v = 2.50
    steer = 0.20
    gyro_z_spin = 8.00
    a_fwd = -1.50
    a_lat = -4.46  # Negative sign tests sign-invariance too (Webots vs ESP32 lateral sign)
    expected_mu = math.hypot(a_fwd, a_lat) / GRAVITY_G  # 0.480

    for _ in range(420):  # 7.0 s
        res = est.update(
            v_est=v,
            steer_cmd_rad=steer,
            gyro_z_rad_s=gyro_z_spin,
            accel_fwd=a_fwd,
            accel_lat=a_lat,
            slip_state="OVERSTEER",
            f_tof_m=1.40,
            dt=DT,
        )

    assert res["mu_obs"] < 0.52, f"mu_obs should reflect planar accel (~0.48), got {res['mu_obs']}"
    assert est.mu_est < 0.56, f"Expected mu_est to decay toward ~0.48 during spin, got {est.mu_est:.4f}"
    print(
        f"  -> PASSED (v*gyro_z={v*gyro_z_spin:.1f} m/s^2 ignored; "
        f"mu_obs={res['mu_obs']:.3f}, mu_est={est.mu_est:.4f} vs true={expected_mu:.3f})"
    )


# ------------------------------------------------------------------------------
# TEST 5: Upward Floor Correction on Clean High-G Cornering
# ------------------------------------------------------------------------------
def test_5_upward_floor_correction() -> None:
    print("[Test 5] Clean cornering exceeding artificially low mu_est -> upward correction...")
    max_up_rate = 0.03
    est = make_estimator(
        mu_clean=0.55,
        max_up_rate=max_up_rate,
        up_confirm_s=0.15,
        up_margin=0.04,
        shadow_mode=False,
    )

    v = 2.30
    steer = 0.24
    omega_kin = (v * math.tan(steer)) / WHEELBASE
    a_lat = 0.88 * GRAVITY_G  # Clean 0.88g corner

    prev_mu = est.mu_est
    max_up_obs = 0.0
    for step in range(360):  # 6.0 s
        res = est.update(
            v_est=v,
            steer_cmd_rad=steer,
            gyro_z_rad_s=omega_kin * 0.95,
            accel_fwd=0.0,
            accel_lat=a_lat,
            slip_state="NORMAL",
            f_tof_m=1.80,
            dt=DT,
        )
        up_rate = (est.mu_est - prev_mu) / DT
        assert up_rate <= max_up_rate + 1e-6, f"Upward rate cap violated: {up_rate:.4f} > {max_up_rate:.4f}"
        if up_rate > max_up_obs:
            max_up_obs = up_rate
        if step < 8:  # < 150 ms confirm
            assert math.isclose(est.mu_est, 0.55, abs_tol=1e-9), "Upward nudge fired before 150 ms confirmation"
        prev_mu = est.mu_est

    assert est.mu_est > 0.68, f"Expected slow upward floor correction > 0.68, got {est.mu_est:.4f}"
    assert est.updates_up > 100
    print(
        f"  -> PASSED (mu_est raised 0.550 -> {est.mu_est:.4f}, "
        f"max_up_rate={max_up_obs:.4f} <= {max_up_rate:.4f} mu/s)"
    )


# ------------------------------------------------------------------------------
# TEST 6: Every Freeze Gate & 3WD/Back-EMF Immunity
# ------------------------------------------------------------------------------
def test_6_all_freeze_gates_and_3wd_immunity() -> None:
    print("[Test 6] Every freeze gate + 3WD/back-EMF straight-line immunity...")
    # Base dusty saturation inputs that WOULD definitely decay mu_est if unfrozen
    dusty_kwargs = dict(
        v_est=2.20,
        steer_cmd_rad=0.35,
        gyro_z_rad_s=2.00,
        accel_fwd=0.0,
        accel_lat=4.50,
        slip_state="UNDERSTEER",
        f_tof_m=1.50,
        shield_active=False,
        recovery_state="NORMAL_DRIVE",
        is_on_ramp=False,
        pitch_deg=0.0,
        roll_deg=0.0,
        dt=DT,
    )

    gate_cases = [
        ("close_tof", {"f_tof_m": 0.20}),
        ("shield", {"shield_active": True}),
        ("recovery_rev", {"recovery_state": "PIVOT_REVERSE"}),
        ("recovery_180", {"recovery_state": "CORRECTIVE_180"}),
        ("recovery_wiggle", {"recovery_state": "WIGGLE_ESCAPE"}),
        ("ramp_flag", {"is_on_ramp": True}),
        ("pitch_ge_5", {"pitch_deg": 5.5}),
        ("roll_ge_10", {"roll_deg": -10.5}),
        ("low_speed", {"v_est": 0.85}),
        ("no_accel", {"accel_fwd": None, "accel_lat": None}),
    ]

    for label, override in gate_cases:
        est = make_estimator(mu_clean=0.92, shadow_mode=False)
        kw = dict(dusty_kwargs, **override)
        for _ in range(30):  # 0.50 s
            res = est.update(**kw)
        assert res["frozen"], f"Gate {label} did not report frozen=True"
        assert math.isclose(est.mu_est, 0.92, abs_tol=1e-9), (
            f"Gate {label} leaked mu_est update: {est.mu_est}"
        )

    # Steering flick transient gate: |d(steer)/dt| > 2.0 rad/s
    est = make_estimator(mu_clean=0.92, shadow_mode=False)
    for i in range(30):
        # Oscillate +/- 0.10 rad every tick -> 0.20 / (1/60) = 12 rad/s >> 2.0 rad/s
        s_val = 0.35 if (i % 2 == 0) else 0.25
        kw = dict(dusty_kwargs, steer_cmd_rad=s_val)
        res = est.update(**kw)
    assert res["frozen"] and res["freeze_reason"] == "steer_transient", f"Expected steer_transient, got {res}"
    assert math.isclose(est.mu_est, 0.92, abs_tol=1e-9), "Steering flick leaked mu_est update"

    # Zeroed / offline IMU accel=(0,0) plausibility floor
    est_zero = make_estimator(mu_clean=0.92, shadow_mode=False)
    for _ in range(30):
        est_zero.update(**dict(dusty_kwargs, accel_fwd=0.0, accel_lat=0.0))
    assert math.isclose(est_zero.mu_est, 0.92, abs_tol=1e-9), "Zeroed accel leaked mu_est update"

    # 3WD torque limit / motor back-EMF straight-line shortfall (steer ~ 0, low a_fwd = 2.0 m/s^2)
    est_3wd = make_estimator(mu_clean=0.92, shadow_mode=False)
    for _ in range(120):
        est_3wd.update(
            v_est=3.20,
            steer_cmd_rad=0.02,
            gyro_z_rad_s=0.05,
            accel_fwd=2.00,
            accel_lat=0.10,
            slip_state="NORMAL",
            f_tof_m=2.00,
            dt=DT,
        )
    assert est_3wd.updates_down == 0 and math.isclose(est_3wd.mu_est, 0.92, abs_tol=1e-9), (
        "3WD/back-EMF straight acceleration shortfall falsely dragged mu_est down"
    )

    # Speed-dependent steering-cap parity: at high speed (v=3.5 m/s, mu=0.80), electronic_diff
    # caps driver_steer_rad to atan(1.25*0.80*g*L/v^2) + 0.16 ~= 0.266 rad. Raw MPC steer=0.48 rad
    # must NOT falsely trigger understeer when gyro_z tracks the capped steer cleanly.
    est_cap = make_estimator(mu_clean=0.80, shadow_mode=False)
    v_hi = 3.50
    delta_grip = math.atan((1.25 * 0.80 * GRAVITY_G * WHEELBASE) / (v_hi * v_hi))
    steer_capped = min(MAX_STEERING_RAD, delta_grip + 0.16)
    omega_capped = (v_hi * math.tan(steer_capped)) / WHEELBASE
    for _ in range(60):
        est_cap.update(
            v_est=v_hi,
            steer_cmd_rad=0.48,  # Uncapped raw MPC demand (> steer_capped)
            gyro_z_rad_s=omega_capped * 0.78,  # Normal ~22% slip compliance on capped steer
            accel_fwd=0.0,
            accel_lat=0.72 * GRAVITY_G,
            slip_state="NORMAL",
            f_tof_m=2.00,
            dt=DT,
            effective_mu=0.80,
        )
    assert est_cap.updates_down == 0 and math.isclose(est_cap.mu_est, 0.80, abs_tol=1e-9), (
        f"High-speed steering cap mismatch falsely triggered understeer: mu={est_cap.mu_est}"
    )
    print("  -> PASSED (all 11 freeze gates + zero-accel guard + 3WD immunity + steer-cap parity verified)")


# ------------------------------------------------------------------------------
# TEST 7: Shadow Mode, Active Mode, AutonomousBrain.reset(), & debug_recorder
# ------------------------------------------------------------------------------
def test_7_shadow_mode_brain_reset_and_recorder() -> None:
    print("[Test 7] Shadow mode, active mode, AutonomousBrain.reset(), & debug_recorder...")
    tofs = _open_tofs(2.40)

    # 7a. Shadow mode: logs mu_est decay, does NOT touch brain.mu_val or C++ planner mu
    brain_shadow = AutonomousBrain(
        genes={"mu_friction": 0.80, "traction_est_enabled": 1, "traction_est_shadow_mode": 1, "traction_mu_clean": 0.92},
        disable_alt_solver=True,
    )
    assert math.isclose(brain_shadow.mu_val, 0.80, abs_tol=1e-6)
    assert math.isclose(brain_shadow.traction_estimator.mu_est, 0.92, abs_tol=1e-6)
    brain_shadow.cached_target_steer = 0.35

    last_telem = {}
    for i in range(90):
        # Keep pre-step cached_target_steer steady so steer_transient doesn't trigger
        brain_shadow.cached_target_steer = 0.35
        _, _, last_telem = brain_shadow.step(
            tof_readings=tofs,
            v_est=2.20,
            steer_actual_rad=0.35,
            gyro_z_rad_s=2.00,
            dt=DT,
            sim_time_s=(i + 1) * DT,
            full_telemetry=True,
            accel_fwd=0.0,
            accel_lat=4.50,
            slip_state="UNDERSTEER",
        )
    assert brain_shadow.traction_estimator.mu_est < 0.85, (
        f"Shadow mode should still adapt mu_est, got {brain_shadow.traction_estimator.mu_est}"
    )
    assert math.isclose(brain_shadow.mu_val, 0.80, abs_tol=1e-6), (
        f"Shadow mode must NOT mutate brain.mu_val, got {brain_shadow.mu_val}"
    )
    assert math.isclose(brain_shadow.planner.get_cpp_mu(), 0.80, abs_tol=1e-6)
    assert "traction" in last_telem and "mu_est" in last_telem and "mu_obs" in last_telem

    # Verify debug_recorder stores telemetry["traction"] intact
    with tempfile.TemporaryDirectory() as tmpdir:
        rec = TelemetryFlightRecorder(output_dir=tmpdir, session_name="mu_test", batch_size=1)
        rec.start()
        rec.record_frame(last_telem)
        time.sleep(0.15)
        rec.stop()
        reader = TelemetryLogReader(rec.db_path)
        frame = reader.get_frame(1)
        reader.close()
        assert frame is not None and "traction" in frame, "debug_recorder did not persist traction dict"
        assert math.isclose(frame["traction"]["mu_est"], brain_shadow.traction_estimator.mu_est, abs_tol=1e-3)

    # 7b. Active mode + AutonomousBrain.reset() resets mu_est & planner back to mu_clean
    brain_act = AutonomousBrain(
        genes={"mu_friction": 0.80, "traction_est_enabled": 1, "traction_est_shadow_mode": 0, "traction_mu_clean": 0.94},
        disable_alt_solver=True,
    )
    assert math.isclose(brain_act.mu_val, 0.94, abs_tol=1e-4)
    assert math.isclose(brain_act.planner.get_cpp_mu(), 0.94, abs_tol=1e-4)
    for i in range(90):
        brain_act.cached_target_steer = 0.35
        brain_act.step(
            tof_readings=tofs,
            v_est=2.20,
            steer_actual_rad=0.35,
            gyro_z_rad_s=2.00,
            dt=DT,
            sim_time_s=(i + 1) * DT,
            full_telemetry=False,
            accel_fwd=0.0,
            accel_lat=4.50,
            slip_state="UNDERSTEER",
        )
    assert brain_act.mu_val < 0.87, f"Active mode should apply lower mu_est, got {brain_act.mu_val}"
    assert math.isclose(brain_act.planner.get_cpp_mu(), brain_act.mu_val, abs_tol=1e-4)

    brain_act.reset((0.0, 0.0, 0.0))
    assert math.isclose(brain_act.traction_estimator.mu_est, 0.94, abs_tol=1e-4)
    assert math.isclose(brain_act.mu_val, 0.94, abs_tol=1e-4)
    assert math.isclose(brain_act.planner.get_cpp_mu(), 0.94, abs_tol=1e-4)
    print(
        f"  -> PASSED (shadow_mu={brain_shadow.traction_estimator.mu_est:.4f} w/ brain_mu=0.80; "
        f"active reset -> {brain_act.mu_val:.4f})"
    )


# ------------------------------------------------------------------------------
# TEST 8: Compiled C++ SL-MPC DLL Dynamic Mu Scaling (v_cruise_min & Shield)
# ------------------------------------------------------------------------------
def test_8_cpp_dll_mu_scaling() -> None:
    print("[Test 8] Compiled C++ SL-MPC DLL scales v_cruise_min and shield escape speeds...")
    cm = CppSmartHybridCostmap()
    mpc = CurvilinearSLMPC(
        costmap_engine=cm,
        mu_friction=0.80,
        v_cruise_min=1.223,
        v_cruise_max=4.00,
        v_corner_factor=0.752,
        brake_decel_scale=1.084,
        shield_mode=2,
    )

    # Baseline at mu=0.80
    assert math.isclose(mpc.get_cpp_mu(), 0.80, abs_tol=1e-6)
    assert math.isclose(mpc.get_cpp_v_cruise_min(), 1.223, abs_tol=1e-4)

    # Dusty floor mu=0.45 -> v_cruise_min must scale by sqrt(0.45 / 0.80) = 0.750 -> 0.91725 m/s
    mpc.set_dynamic_mu(0.45)
    expected_v_min_dusty = 1.223 * math.sqrt(0.45 / 0.80)
    cpp_v_min_dusty = mpc.get_cpp_v_cruise_min()
    assert math.isclose(cpp_v_min_dusty, expected_v_min_dusty, abs_tol=1e-3), (
        f"Expected C++ v_cruise_min={expected_v_min_dusty:.4f}, got {cpp_v_min_dusty:.4f}"
    )

    # Sharp hairpin target: dusty mu=0.45 must command speed BELOW legacy 1.223 m/s floor!
    mpc.reset_active_target()
    r_dusty = mpc.plan(xg=-0.75, yg=0.75, theta_g=-0.78, aperture_width=0.50,
                       v_current=1.00, steer_current=0.20, yaw_rate_current=1.50)
    assert r_dusty["cmd_speed_mps"] < 1.15, (
        f"Dusty hairpin speed should drop below 1.223 m/s floor, got {r_dusty['cmd_speed_mps']:.3f}"
    )

    # High clean grip mu=0.95 -> scales upward smoothly (1.223 * sqrt(0.95/0.80) = 1.333 m/s)
    mpc.set_dynamic_mu(0.95)
    expected_v_min_clean = 1.223 * math.sqrt(0.95 / 0.80)
    assert math.isclose(mpc.get_cpp_v_cruise_min(), expected_v_min_clean, abs_tol=1e-3)
    mpc.reset_active_target()
    r_clean = mpc.plan(xg=-0.75, yg=0.75, theta_g=-0.78, aperture_width=0.50,
                       v_current=1.35, steer_current=0.20, yaw_rate_current=2.00)
    assert r_clean["cmd_speed_mps"] > r_dusty["cmd_speed_mps"] + 0.15, (
        f"Clean mu=0.95 ({r_clean['cmd_speed_mps']:.3f}) should be faster than dusty mu=0.45 ({r_dusty['cmd_speed_mps']:.3f})"
    )

    # Shield escape speed test (both Mode 1 legacy and Mode 2 V2) with wide front obstacle ahead
    # so MPC straight course is blocked while left/right swerve escapes remain clear
    pillar_tofs = {name: 2.40 for name in SENSOR_NAMES}
    for key in (
        "tof_front_left_4.1deg",
        "tof_front_left_15.4deg",
        "tof_front_left_26.6deg",
        "tof_front_right_4.1deg",
        "tof_front_right_15.4deg",
        "tof_front_right_26.6deg",
    ):
        pillar_tofs[key] = 0.17
    for _ in range(6):
        cm.update([pillar_tofs[n] for n in SENSOR_NAMES])

    for sh_mode in (1, 2):
        mpc.set_shield_params(shield_mode=sh_mode)
        mpc.set_dynamic_mu(0.80)
        mpc.reset_active_target()
        r_sh_hi = mpc.plan(xg=0.0, yg=0.90, theta_g=0.0, aperture_width=0.50,
                           v_current=1.80, steer_current=0.0, yaw_rate_current=0.0)
        mpc.set_dynamic_mu(0.45)
        mpc.reset_active_target()
        r_sh_lo = mpc.plan(xg=0.0, yg=0.90, theta_g=0.0, aperture_width=0.50,
                           v_current=1.80, steer_current=0.0, yaw_rate_current=0.0)
        assert r_sh_hi["shield"]["active"] and r_sh_lo["shield"]["active"], (
            f"Expected shield active in mode {sh_mode}: hi={r_sh_hi['shield']['active']}, lo={r_sh_lo['shield']['active']}"
        )
        # In Mode 1, emergency_speed = max(v_cruise_min, v * 0.70) and escape_speed = v_cruise_min.
        # Test at v_current=1.30 too so v_cruise_min directly governs the shield speed floor!
        mpc.set_dynamic_mu(0.80)
        mpc.reset_active_target()
        r_sh_hi_lowv = mpc.plan(xg=0.0, yg=0.90, theta_g=0.0, aperture_width=0.50,
                                v_current=1.30, steer_current=0.0, yaw_rate_current=0.0)
        mpc.set_dynamic_mu(0.45)
        mpc.reset_active_target()
        r_sh_lo_lowv = mpc.plan(xg=0.0, yg=0.90, theta_g=0.0, aperture_width=0.50,
                                v_current=1.30, steer_current=0.0, yaw_rate_current=0.0)
        assert r_sh_lo_lowv["shield"]["active"], f"Expected shield active at v=1.30 in mode {sh_mode}"
        assert r_sh_lo_lowv["cmd_speed_mps"] < r_sh_hi_lowv["cmd_speed_mps"] or r_sh_lo_lowv["cmd_speed_mps"] == 0.0, (
            f"Shield mode {sh_mode} dusty speed ({r_sh_lo_lowv['cmd_speed_mps']:.3f}) must be lower than "
            f"clean speed ({r_sh_hi_lowv['cmd_speed_mps']:.3f})"
        )
        assert r_sh_lo_lowv["cmd_speed_mps"] < 1.223, (
            f"Shield mode {sh_mode} dusty speed ({r_sh_lo_lowv['cmd_speed_mps']:.3f}) still stuck at 1.223"
        )
    print(
        f"  -> PASSED (cpp v_min: 0.80->1.223, 0.45->{cpp_v_min_dusty:.3f}, 0.95->{expected_v_min_clean:.3f}; "
        f"hairpin dusty={r_dusty['cmd_speed_mps']:.2f} vs clean={r_clean['cmd_speed_mps']:.2f} m/s)"
    )


# ------------------------------------------------------------------------------
# TEST 9: Closed-Loop Nonlinear Friction-Circle Physics Simulation
# ------------------------------------------------------------------------------
# Exact 16-channel ToF sensor rig (+Y forward, +X right) matching C++ costmap
_TOF_RIG = [
    ("tof_front_left_4.1deg",   -0.058, 0.092, 1.6821),
    ("tof_front_left_15.4deg",  -0.058, 0.092, 1.4857),
    ("tof_front_left_26.6deg",  -0.058, 0.092, 1.2894),
    ("tof_front_left_37.9deg",  -0.058, 0.092, 1.0930),
    ("tof_front_left_49.1deg",  -0.057, 0.090, 0.8967),
    ("tof_front_left_60.4deg",  -0.057, 0.090, 0.7003),
    ("tof_front_left_71.6deg",  -0.057, 0.090, 0.5040),
    ("tof_front_left_82.9deg",  -0.057, 0.090, 0.3076),
    ("tof_front_right_4.1deg",   0.058, 0.092, 1.4595),
    ("tof_front_right_15.4deg",  0.058, 0.092, 1.6559),
    ("tof_front_right_26.6deg",  0.058, 0.092, 1.8522),
    ("tof_front_right_37.9deg",  0.058, 0.092, 2.0486),
    ("tof_front_right_49.1deg",  0.057, 0.090, 2.2449),
    ("tof_front_right_60.4deg",  0.057, 0.090, 2.4413),
    ("tof_front_right_71.6deg",  0.057, 0.090, 2.6376),
    ("tof_front_right_82.9deg",  0.057, 0.090, 2.8340),
]


def _stadium_signed_wall_dist(x: float, y: float, half_straight: float = 1.6, r_mid: float = 1.15, half_w: float = 0.52) -> float:
    """Distance to nearest wall on a stadium loop (positive = inside corridor, <= 0 = hit wall)."""
    # Centerline is a stadium: straights along y = +/- r_mid for x in [-half_straight, +half_straight]
    # and semicircles of radius r_mid centered at (+/- half_straight, 0).
    cx = max(-half_straight, min(half_straight, x))
    d_to_spine = math.hypot(x - cx, y)
    d_from_centerline = abs(d_to_spine - r_mid)
    return half_w - d_from_centerline


def _raycast_stadium(x: float, y: float, yaw: float, max_range: float = 2.40, extra_obs: Tuple[float, float, float] | None = None) -> Dict[str, float]:
    """Ray-marches 16 VL53L8CX beams against the stadium track walls."""
    cy = math.cos(yaw)
    sy = math.sin(yaw)
    readings: Dict[str, float] = {}
    for name, mx, my, h_local in _TOF_RIG:
        # Robot frame: +Y fwd -> (-sy, cy) in world; +X right -> (cy, sy) in world
        ox = x + mx * cy - my * sy
        oy = y + mx * sy + my * cy
        # Local ray direction: (cos(h), sin(h)) in (+X right, +Y fwd)
        lx = math.cos(h_local)
        ly = math.sin(h_local)
        dx = lx * cy - ly * sy
        dy = lx * sy + ly * cy

        t = 0.03
        hit = max_range
        while t < max_range:
            px = ox + dx * t
            py = oy + dy * t
            d_wall = _stadium_signed_wall_dist(px, py)
            if extra_obs is not None:
                d_obs = math.hypot(px - extra_obs[0], py - extra_obs[1]) - extra_obs[2]
                d_wall = min(d_wall, d_obs)
            if d_wall <= 0.0:
                hit = t
                break
            t += max(0.02, min(0.14, d_wall * 0.85))
        readings[name] = max(0.03, min(max_range, hit))
    return readings


def _run_closed_loop_sim(
    duration_s: float,
    mu_floor_fn,
    est_enabled: bool,
    mu_clean: float = 0.92,
    extra_obs_fn=None,
) -> Dict[str, Any]:
    """
    Runs a realistic 120 Hz nonlinear friction-circle chassis with real
    AutonomousBrain (60 Hz C++ costmap + C++ SL-MPC) and real ElectronicDifferential4WD.
    """
    brain = AutonomousBrain(
        genes={
            "traction_est_enabled": 1 if est_enabled else 0,
            "traction_est_shadow_mode": 0,
            "traction_mu_clean": mu_clean,
        },
        disable_alt_solver=True,
    )
    brain.reset((0.0, -1.15, -math.pi / 2.0))
    if not est_enabled:
        brain.set_dynamic_mu(mu_clean)

    ediff = ElectronicDifferential4WD(motor_dir=1.0)
    ediff.reset()

    # World state: start on bottom straight heading +X (yaw = -pi/2 since +Y fwd -> (-sin(yaw), cos(yaw)) = (+1, 0))
    x, y, yaw = 0.0, -1.15, -math.pi / 2.0
    vx = 0.0       # body forward velocity (+Y)
    vy = 0.0       # body lateral velocity (+X right)
    r = 0.0        # body yaw rate (+CCW left)
    a_fwd_meas = 0.0
    a_lat_meas = 0.0
    last_slip_state = "NORMAL"

    dt_phys = 1.0 / 120.0
    cmd_v = 0.0
    cmd_steer = 0.0
    wall_hits = 0
    late_wall_hits = 0
    freeze_violations = 0
    prev_mu_est = brain.traction_estimator.mu_est
    mu_trace: List[float] = []
    corner_speeds_late: List[float] = []
    total_dist = 0.0
    max_slip_angle_deg = 0.0
    recovery_frames = 0
    late_recovery_frames = 0

    m = 1.00
    Iz = 0.0045
    lf = 0.0625
    lr = 0.0700
    Caf = 34.0
    Car = 38.0
    steps = int(round(duration_s / dt_phys))

    for k in range(steps):
        t = (k + 1) * dt_phys
        mu_floor = float(mu_floor_fn(t))
        obs = extra_obs_fn(t, x, y, yaw) if extra_obs_fn is not None else None

        # 60 Hz AutonomousBrain tick
        if k % 2 == 0:
            tofs = _raycast_stadium(x, y, yaw, extra_obs=obs)
            cmd_v, cmd_steer, telem = brain.step(
                tof_readings=tofs,
                v_est=vx,
                steer_actual_rad=ediff.current_steer_rad,
                gyro_z_rad_s=r,
                dt=2.0 * dt_phys,
                sim_time_s=t,
                full_telemetry=False,
                accel_fwd=a_fwd_meas,
                accel_lat=a_lat_meas,
                slip_state=last_slip_state,
            )
            trac = telem["traction"]
            mu_cur = float(trac["mu_est"])
            rec_s = str(telem["recovery_state"]).upper()
            is_rec = rec_s not in ("NORMAL_DRIVE", "DRIVE", "STUCKRECOVERYSTATE.NORMAL_DRIVE")
            if is_rec:
                recovery_frames += 1
                if t > duration_s * 0.55:
                    late_recovery_frames += 1
            if (float(telem["f_tof"]) < 0.25 or is_rec) and abs(mu_cur - prev_mu_est) > 1e-6:
                freeze_violations += 1
            prev_mu_est = mu_cur
            mu_trace.append(mu_cur)
            if t > duration_s * 0.5 and abs(cmd_steer) > 0.18:
                corner_speeds_late.append(vx)

        # 120 Hz ElectronicDifferential4WD
        diff = ediff.update(
            target_v=cmd_v,
            target_steer_rad=cmd_steer,
            gyro_z_rad_s=r,
            dt=dt_phys,
            mu=brain.mu_val,
            v_curr=vx,
        )
        last_slip_state = str(diff["slip_state"])
        delta = float(diff["steer_rad"])
        v_tgt = float(diff["rate_limited_v"])

        # Nonlinear dynamic bicycle model with front/rear friction-circle saturation (tanh brush model)
        # Positive delta turns LEFT (+r CCW, -X body). Positive vy is RIGHT (+X body).
        v_safe = max(0.35, abs(vx))
        # Slip angles (rad)
        alpha_f = delta - math.atan2(-vy + lf * r, v_safe)  # positive -> leftward lateral force (+Fy_left)
        alpha_r = -math.atan2(-vy - lr * r, v_safe)

        # Desired longitudinal force from velocity tracking
        Fx_des = max(-11.0, min(11.0, (v_tgt - vx) / 0.10))
        Fx_max_total = mu_floor * m * GRAVITY_G
        Fx_f_des = 0.5 * Fx_des
        Fx_r_des = 0.5 * Fx_des

        # Per-axle normal load (approx 50/50) & friction circle saturation
        Fz_f = 0.52 * m * GRAVITY_G
        Fz_r = 0.48 * m * GRAVITY_G
        Fy_f_max = mu_floor * Fz_f
        Fy_r_max = mu_floor * Fz_r

        # Front slightly more understeer-prone under combined load
        Fx_f = max(-0.90 * Fy_f_max, min(0.90 * Fy_f_max, Fx_f_des))
        Fx_r = max(-0.90 * Fy_r_max, min(0.90 * Fy_r_max, Fx_r_des))
        Fy_f_avail = math.sqrt(max(0.01, Fy_f_max * Fy_f_max - Fx_f * Fx_f))
        Fy_r_avail = math.sqrt(max(0.01, Fy_r_max * Fy_r_max - Fx_r * Fx_r))

        Fy_f_left = Fy_f_avail * math.tanh((Caf * alpha_f) / max(0.2, Fy_f_avail))
        Fy_r_left = Fy_r_avail * math.tanh((Car * alpha_r) / max(0.2, Fy_r_avail))

        # Body accelerations (+a_fwd forward, +a_lat_left leftward)
        a_fwd_body = (Fx_f + Fx_r - Fy_f_left * math.sin(delta)) / m
        a_lat_left = (Fy_f_left * math.cos(delta) + Fy_r_left) / m
        yaw_acc = (lf * Fy_f_left * math.cos(delta) - lr * Fy_r_left) / Iz

        # Integrate body velocities (vy is +Right, so d(vy)/dt = -a_lat_left - vx * r? Wait:
        # In (+X Right, +Y Fwd), omega x v = (+r k) x (vy i + vx j) = -r*vx i + r*vy j.
        # Inertial accel a_x_right = dv_y/dt - r * vx = -a_lat_left  =>  dv_y/dt = -a_lat_left + r * vx
        # Inertial accel a_y_fwd   = dv_x/dt + r * vy = a_fwd_body   =>  dv_x/dt = a_fwd_body - r * vy
        vx_next = vx + (a_fwd_body - r * vy) * dt_phys
        vy_next = vy + (-a_lat_left + r * vx) * dt_phys
        r_next = r + yaw_acc * dt_phys
        # Mild physical tire damping at very low speed
        if abs(vx_next) < 0.15:
            vy_next *= 0.85
            r_next *= 0.85

        vx = max(-2.5, min(4.2, vx_next))
        vy = max(-3.0, min(3.0, vy_next))
        r = max(-12.0, min(12.0, r_next))
        a_fwd_meas = a_fwd_body
        a_lat_meas = a_lat_left  # BNO086 +Left convention (estimator is sign-invariant)

        if abs(vx) > 0.6:
            beta_deg = abs(math.degrees(math.atan2(vy, abs(vx))))
            if beta_deg > max_slip_angle_deg:
                max_slip_angle_deg = beta_deg

        # Integrate world pose
        yaw_mid = yaw + 0.5 * r * dt_phys
        yaw = math.atan2(math.sin(yaw + r * dt_phys), math.cos(yaw + r * dt_phys))
        dx_w = (-vx * math.sin(yaw_mid) + vy * math.cos(yaw_mid)) * dt_phys
        dy_w = (vx * math.cos(yaw_mid) + vy * math.sin(yaw_mid)) * dt_phys
        x += dx_w
        y += dy_w
        total_dist += math.hypot(dx_w, dy_w)

        # Elastic wall bounce / contact detection (radius 0.075 m)
        d_wall = _stadium_signed_wall_dist(x, y)
        if d_wall < 0.075:
            wall_hits += 1
            if t > duration_s * 0.55:
                late_wall_hits += 1
            # Push back slightly inside wall and damp velocity (wall rub)
            cx = max(-1.6, min(1.6, x))
            rx, ry = x - cx, y
            rn = max(1e-4, math.hypot(rx, ry))
            target_r = 1.15 + (0.52 - 0.080) if rn > 1.15 else 1.15 - (0.52 - 0.080)
            x = cx + (rx / rn) * target_r
            y = (ry / rn) * target_r
            vx *= 0.65
            vy *= 0.25

    return {
        "distance_m": round(total_dist, 2),
        "mu_start": round(mu_trace[0], 4) if mu_trace else mu_clean,
        "mu_end": round(mu_trace[-1], 4) if mu_trace else mu_clean,
        "updates_down": int(brain.traction_estimator.updates_down),
        "wall_hits": int(wall_hits),
        "late_wall_hits": int(late_wall_hits),
        "late_corner_v": round(float(np.mean(corner_speeds_late)) if corner_speeds_late else 0.0, 3),
        "max_beta_deg": round(max_slip_angle_deg, 1),
        "recovery_frames": int(recovery_frames),
        "late_recovery_frames": int(late_recovery_frames),
        "freeze_violations": int(freeze_violations),
    }


def test_9_closed_loop_physics_scenarios() -> None:
    print("[Test 9] Closed-loop nonlinear tire-friction physics (clean, dusty, proximity)...")

    # 9A. Clean-tire run (mu_floor = 0.95): mu_est stays near clean grip, zero wall hits
    m_clean = _run_closed_loop_sim(
        duration_s=12.0,
        mu_floor_fn=lambda t: 0.95,
        est_enabled=True,
        mu_clean=0.92,
    )
    print(f"  [9A Clean 0.95] {m_clean}")
    assert m_clean["mu_end"] >= 0.85, f"False decay on clean floor: mu_end={m_clean['mu_end']}"
    assert m_clean["wall_hits"] == 0, f"Unexpected wall hits on clean floor: {m_clean['wall_hits']}"
    assert m_clean["distance_m"] >= 22.0, f"Clean pace too slow: {m_clean['distance_m']} m"
    assert m_clean["freeze_violations"] == 0

    # 9B. Dusty degrading run (0.95 -> 0.55, just below the configured 0.60 hard floor, at t=2.5s over 35s heat): adaptive vs fixed high mu=0.95
    m_fixed = _run_closed_loop_sim(
        duration_s=35.0,
        mu_floor_fn=lambda t: 0.95 if t < 2.5 else 0.55,
        est_enabled=False,
        mu_clean=0.95,
    )
    m_adapt = _run_closed_loop_sim(
        duration_s=35.0,
        mu_floor_fn=lambda t: 0.95 if t < 2.5 else 0.55,
        est_enabled=True,
        mu_clean=0.92,
    )
    print(f"  [9B Fixed 0.95 on 0.55 dust]    {m_fixed}")
    print(f"  [9B Adaptive mu on 0.55 dust]   {m_adapt}")
    assert m_adapt["mu_end"] <= TRACTION_EST_MU_MIN + 0.04 and m_adapt["updates_down"] >= 50, (
        f"Adaptive estimator failed to converge on dusty floor: {m_adapt}"
    )
    assert m_adapt["wall_hits"] < m_fixed["wall_hits"], (
        f"Adaptive wall hits ({m_adapt['wall_hits']}) did not beat fixed high mu ({m_fixed['wall_hits']})"
    )
    assert m_adapt["late_wall_hits"] < m_fixed["late_wall_hits"], (
        f"Late-heat adaptive wall hits ({m_adapt['late_wall_hits']}) did not beat fixed ({m_fixed['late_wall_hits']})"
    )
    assert m_adapt["distance_m"] > m_fixed["distance_m"], (
        f"Adaptive distance ({m_adapt['distance_m']}m) did not beat fixed high mu ({m_fixed['distance_m']}m)"
    )
    assert m_adapt["freeze_violations"] == 0

    # 9C. Proximity / obstacle freeze check: place blocking obstacle 0.18m ahead at t in [2.0, 3.0]
    def _block_ahead(t, x, y, yaw):
        if 2.0 <= t <= 3.0:
            # 0.22m ahead along robot heading (-sin(yaw), cos(yaw)) with radius 0.10m -> f_tof ~ 0.12m
            return (x - math.sin(yaw) * 0.22, y + math.cos(yaw) * 0.22, 0.10)
        return None

    m_prox = _run_closed_loop_sim(
        duration_s=5.0,
        mu_floor_fn=lambda t: 0.95,
        est_enabled=True,
        mu_clean=0.92,
        extra_obs_fn=_block_ahead,
    )
    print(f"  [9C Proximity/Recovery freeze]  {m_prox}")
    assert m_prox["freeze_violations"] == 0, f"Freeze violations during close obstacle: {m_prox['freeze_violations']}"
    assert m_prox["mu_end"] >= 0.88, f"Proximity/recovery corrupted mu_est: {m_prox['mu_end']}"
    print("  -> PASSED")


# ------------------------------------------------------------------------------
# TEST 10: Demonstrated Grip Bounds mu_est From Below, But Only While It Holds
# ------------------------------------------------------------------------------
def test_10_demonstrated_grip_bound() -> None:
    print("[Test 10] Proven grip resists false slip flags, real low grip still wins...")
    est = make_estimator(mu_clean=1.0, shadow_mode=False)

    def corner(seconds: float, grip_g: float, demand_steer: float = 0.30, v: float = 2.2) -> None:
        for _ in range(int(seconds / DT)):
            est.update(v_est=v, steer_cmd_rad=demand_steer, gyro_z_rad_s=grip_g * GRAVITY_G / v,
                       accel_fwd=0.0, accel_lat=grip_g * GRAVITY_G, f_tof_m=1.5, dt=DT)

    def false_oversteer(seconds: float) -> None:
        # Nearly straight at 0.27 g with an OVERSTEER flag: the pattern that dragged mu down on the real car.
        for _ in range(int(seconds / DT)):
            est.update(v_est=2.2, steer_cmd_rad=0.04, gyro_z_rad_s=1.2, accel_fwd=0.0,
                       accel_lat=0.27 * GRAVITY_G, slip_state="OVERSTEER", f_tof_m=1.5, dt=DT)

    for _ in range(10):  # ten laps: one 0.85 g corner each, then false flags
        corner(0.4, 0.85)
        false_oversteer(1.0)
    on_grip = est.mu_est
    assert on_grip >= 0.80, f"False slip flags dragged mu below proven 0.85 g grip: {on_grip:.3f}"

    # A single hard contact is not grip.
    proof = est.mu_proof
    est.update(v_est=2.2, steer_cmd_rad=0.04, gyro_z_rad_s=0.0, accel_fwd=-60.0, accel_lat=10.0, f_tof_m=1.5, dt=DT)
    false_oversteer(0.2)
    assert est.mu_proof <= proof, f"Impact counted as grip: {proof:.3f} -> {est.mu_proof:.3f}"

    corner(3.0, 0.45)  # slippery floor: tyres overloaded, only 0.45 g comes back
    slippery = est.mu_est
    assert slippery <= 0.52, f"mu_est stuck at {slippery:.3f} on a 0.45 floor"

    for _ in range(6):  # back on good floor
        corner(0.6, 0.85)
    assert est.mu_est >= 0.75, f"mu_est did not climb back after grip returned: {est.mu_est:.3f}"
    print(f"  -> PASSED (good floor {on_grip:.3f}, 0.45 floor {slippery:.3f}, recovered {est.mu_est:.3f})")


# ------------------------------------------------------------------------------
# TEST 11: Post-Ramp Landing Shock, Corner-Exit Unwind & Dusty Convergence After Ramp
# ------------------------------------------------------------------------------
def test_11_post_ramp_shock_and_unwind_immunity() -> None:
    print("[Test 11] Post-ramp landing shocks, corner-exit unwind, and post-ramp dusty detection...")
    est = make_estimator(mu_clean=1.00, shadow_mode=False)

    # 11a. Ramp traversal followed by landing shock (35 m/s^2) and brief low-g bounce/slip flags
    for _ in range(18):  # 0.30 s on ramp
        est.update(
            v_est=2.5, steer_cmd_rad=0.10, gyro_z_rad_s=1.0,
            accel_fwd=-2.0, accel_lat=2.0, slip_state="NORMAL",
            f_tof_m=1.5, is_on_ramp=True, pitch_deg=-12.0, dt=DT,
        )
    # Landing impact right after is_on_ramp turns off, then 0.25 s of unloaded bounce with UNDERSTEER/OVERSTEER flags
    res_shock = est.update(
        v_est=2.6, steer_cmd_rad=0.12, gyro_z_rad_s=0.5,
        accel_fwd=-25.0, accel_lat=25.0, slip_state="OVERSTEER",
        f_tof_m=1.5, is_on_ramp=False, pitch_deg=3.5, dt=DT,
    )
    assert res_shock["frozen"] and res_shock["freeze_reason"] in ("impact_shock", "post_ramp"), (
        f"Expected shock/post_ramp freeze on landing, got {res_shock}"
    )
    for _ in range(15):  # 0.25 s landing bounce
        res_bounce = est.update(
            v_est=2.6, steer_cmd_rad=0.15, gyro_z_rad_s=1.5,
            accel_fwd=0.0, accel_lat=3.0, slip_state="UNDERSTEER",
            f_tof_m=1.5, is_on_ramp=False, pitch_deg=3.0, dt=DT,
        )
        assert res_bounce["frozen"], f"Expected post-ramp/shock freeze during landing bounce: {res_bounce}"
    assert math.isclose(est.mu_est, 1.00, abs_tol=1e-9), f"Ramp landing shock corrupted mu_est: {est.mu_est}"

    # 11b. Smooth corner-exit steering unwind (80 ms real chassis lag): must NOT false-trigger OVERSTEER
    est.reset(mu_clean=1.00)
    v = 2.0
    steer_hist = [0.28] * 6
    for _ in range(25):  # steady clean corner
        omega = (v * math.tan(0.28)) / WHEELBASE
        est.update(
            v_est=v, steer_cmd_rad=0.28, gyro_z_rad_s=omega * 0.90,
            accel_fwd=0.0, accel_lat=0.90 * GRAVITY_G, slip_state="NORMAL",
            f_tof_m=1.5, dt=DT,
        )
    for k in range(12):  # smooth unwind 0.28 -> 0.0 over 200 ms with 83 ms (5-frame) yaw lag
        s_now = max(0.0, 0.28 * (1.0 - (k + 1) / 10.0))
        steer_hist.append(s_now)
        s_lag = steer_hist[-6]
        gz = ((v * math.tan(s_lag)) / WHEELBASE) * 0.90
        a_lat = v * gz
        est.update(
            v_est=v, steer_cmd_rad=s_now, gyro_z_rad_s=gz,
            accel_fwd=0.0, accel_lat=a_lat, slip_state="NORMAL",
            f_tof_m=1.5, dt=DT,
        )
    assert est.updates_down == 0 and est.mu_est >= 0.99, (
        f"Corner-exit steering unwind falsely dropped mu_est: mu={est.mu_est:.4f}, updates_down={est.updates_down}"
    )

    # 11c. Real sustained dusty floor (0.50 g) AFTER a ramp exit must still converge cleanly once settled
    est.reset(mu_clean=0.95)
    for _ in range(10):
        est.update(v_est=2.2, steer_cmd_rad=0.1, gyro_z_rad_s=0.5, accel_fwd=0.0, accel_lat=2.0,
                   is_on_ramp=True, pitch_deg=-10.0, dt=DT)
    a_dust = 0.50 * GRAVITY_G
    gz_dust = a_dust / 2.2
    for _ in range(240):  # 4.0 s on dusty floor
        est.update(
            v_est=2.2, steer_cmd_rad=0.35, gyro_z_rad_s=gz_dust,
            accel_fwd=0.0, accel_lat=a_dust, slip_state="UNDERSTEER",
            f_tof_m=1.5, is_on_ramp=False, pitch_deg=0.0, dt=DT,
        )
    assert est.mu_est <= 0.58, f"Dusty floor failed to converge after ramp exit: mu_est={est.mu_est:.4f}"
    print(f"  -> PASSED (landing shock mu=1.000, unwind updates_down=0, post-ramp dust -> {est.mu_est:.4f})")


def replay_flight_db(db_spec: str, mu_clean: float = 0.92) -> int:
    """Replays OnlineTractionEstimator offline against a Pi 4 SQLite .db recording."""
    from collections import Counter
    from flight_analyzer import FlightSession, resolve_db_path

    db_path = resolve_db_path(db_spec)
    sess = FlightSession(db_path)
    est = make_estimator(mu_clean=mu_clean, shadow_mode=True)
    frz_cnt: Counter = Counter()
    sat_cnt: Counter = Counter()
    mu_min_seen = mu_clean
    mu_max_seen = mu_clean
    prev_t = None

    for f in sess.frames:
        t = float(f.get("sim_time", 0.0))
        dt = (t - prev_t) if (prev_t is not None and 0.002 < (t - prev_t) < 0.25) else DT
        prev_t = t
        rec_state = f.get("recovery_state") or (
            "DRIVE" if f.get("mode") in ("SL_MPC", "RAMP_SL_MPC", "DRIVE") else f.get("mode", "DRIVE")
        )
        res = est.update(
            v_est=float(f.get("v_real", 0.0)),
            steer_cmd_rad=math.radians(float(f.get("steer_cmd_deg", 0.0))),
            gyro_z_rad_s=float(f.get("gyro_z", 0.0)),
            accel_fwd=float(f.get("accel_fwd", 0.0)),
            accel_lat=float(f.get("accel_lat", 0.0)),
            slip_state=str(f.get("slip_state", "NORMAL")),
            f_tof_m=float(f.get("f_tof_min", 2.4)),
            shield_active=bool(f.get("shield_active", False)),
            recovery_state=str(rec_state),
            is_on_ramp=bool(f.get("is_on_ramp", False)),
            pitch_deg=float(f.get("pitch_deg", 0.0)),
            roll_deg=float(f.get("roll_deg", 0.0)),
            dt=dt,
        )
        mu_min_seen = min(mu_min_seen, est.mu_est)
        mu_max_seen = max(mu_max_seen, est.mu_est)
        if res["frozen"]:
            frz_cnt[res["freeze_reason"]] += 1
        else:
            sat_cnt[res["sat_state"]] += 1

    print("=" * 80)
    print(f"  OFFLINE FLIGHT LOG REPLAY: {db_path.name} ({len(sess.frames)} frames)")
    print("=" * 80)
    print(f"  mu_start={mu_clean:.3f} | mu_min={mu_min_seen:.4f} | mu_max={mu_max_seen:.4f} | mu_end={est.mu_est:.4f}")
    print(f"  updates_down={est.updates_down} | updates_up={est.updates_up}")
    print(f"  frozen breakdown: {dict(frz_cnt)}")
    print(f"  active sat states: {dict(sat_cnt)}")
    return 0


def main() -> int:
    import argparse
    parser = argparse.ArgumentParser(description="Online traction estimator unit/physics tests and offline .db replay.")
    parser.add_argument("--replay-db", default="", help="Optional .db path, index, or 'latest' to replay offline")
    parser.add_argument("--mu-clean", type=float, default=0.92, help="Starting mu_clean for offline replay")
    args = parser.parse_args()

    if args.replay_db:
        return replay_flight_db(args.replay_db, mu_clean=args.mu_clean)

    print("=" * 80)
    print("  ONLINE TIRE-FRICTION (MU) ESTIMATOR & C++ SL-MPC SCALING TEST SUITE")
    print("=" * 80)
    test_1_clean_high_grip_cornering()
    test_2_combined_braking_cornering_clean()
    test_3_sustained_understeer_and_rate_cap()
    test_4_sustained_oversteer_planar_not_v_gyro()
    test_5_upward_floor_correction()
    test_6_all_freeze_gates_and_3wd_immunity()
    test_7_shadow_mode_brain_reset_and_recorder()
    test_8_cpp_dll_mu_scaling()
    test_9_closed_loop_physics_scenarios()
    test_10_demonstrated_grip_bound()
    test_11_post_ramp_shock_and_unwind_immunity()
    print("\n" + "=" * 80)
    print("  ALL ONLINE TRACTION ESTIMATOR TESTS PASSED!")
    print("=" * 80)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
