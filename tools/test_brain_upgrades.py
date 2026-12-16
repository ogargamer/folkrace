#!/usr/bin/env python3
"""
Unit tests for Robotex Folkrace upgrades:
  1. Synced 1.0 kg vehicle dynamics in sl_mpc_vehicle_params.hpp and brain/vehicle_params.py
  2. Open-front velocity stall detector -> direct WIGGLE_ESCAPE without premature exit
  3. Seeded Turn-1 anti-wrong-way breadcrumbs (timestamping, expiry, odometry pruning)
  4. Genome parameter wiring (scout_straight_pen_k, scout_straight_exp_k, aggr_min_scale)
     and dead-code cleanup (gap_latch_*, brain.planner_config Section 8)
  5. Ramp speed limit, with a separate, time-limited one on the flat deck
  6. A planner's result does not depend on other planners (shared OSQP workspace)
"""

import json
import math
import os
import sys

import numpy as np

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if REPO_ROOT not in sys.path:
    sys.path.insert(0, REPO_ROOT)

from brain.autonomous_brain import AutonomousBrain
from brain.anti_wrong_way_watchdog import AntiWrongWayWatchdog, BreadcrumbWatchdog, wrap_to_pi
from brain.ramp_detector import RampDetector
from brain.stuck_recovery_manager import StuckRecoveryState
import brain.planner_config as brain_pc
import brain.vehicle_params as vp
from brain.cpp_smart_hybrid_costmap import SENSOR_NAMES
from brain.planner_sl_mpc import CppCurvilinearSLMPC


def _open_tofs(dist_m: float = 2.40) -> dict:
    return {name: float(dist_m) for name in SENSOR_NAMES}


def test_synced_sl_mpc_params():
    print("\n[Test 1] Synced 1.0 kg vehicle dynamics...")
    hpp_path = os.path.join(
        REPO_ROOT,
        "5_webots",
        "simulation",
        "my_project",
        "controllers",
        "tof_path_planner",
        "cpp",
        "sl_mpc_vehicle_params.hpp",
    )
    assert os.path.isfile(hpp_path), f"Missing {hpp_path}"
    with open(hpp_path, "r", encoding="utf-8") as f:
        hpp = f.read()

    for token in ("1.000", "0.004500", "0.062056", "0.068993", "0.131049"):
        assert token in hpp, f"Expected {token} in sl_mpc_vehicle_params.hpp"

    assert math.isclose(vp.VEHICLE_MASS, 1.0, rel_tol=1e-6)
    assert math.isclose(vp.VEHICLE_IZ_KG_M2, 0.0045, rel_tol=1e-6)
    assert math.isclose(vp.FRONT_AXLE_OFFSET_M, 0.062056, rel_tol=1e-6)
    assert math.isclose(vp.REAR_AXLE_OFFSET_M, -0.068993, rel_tol=1e-6)
    assert math.isclose(vp.WHEELBASE, 0.131049, rel_tol=1e-6)  # CAD v121
    print("  -> PASSED")


def test_open_front_stuck_detector():
    print("\n[Test 2] Open-front velocity stall -> WIGGLE_ESCAPE...")
    brain = AutonomousBrain(disable_alt_solver=True)
    brain.reset((0.0, 0.0, 0.0))
    tofs_open = _open_tofs(2.40)
    dt = 0.05
    t = 0.0

    # 1. Stalled (v_est = 0.0) for 0.55 s (< 0.60 s) -> must NOT trigger recovery yet
    for _ in range(11):  # 11 * 0.05 = 0.55 s
        t += dt
        brain.step(tofs_open, v_est=0.0, steer_actual_rad=0.0, gyro_z_rad_s=0.0, dt=dt, sim_time_s=t, full_telemetry=False)
    assert brain.recovery_manager.state == StuckRecoveryState.NORMAL_DRIVE, (
        f"Triggered too early at {t:.2f}s: {brain.recovery_manager.state}"
    )

    # 2. Cross >= 0.60 s threshold -> must jump directly into WIGGLE_ESCAPE
    t += dt
    brain.step(tofs_open, v_est=0.0, steer_actual_rad=0.0, gyro_z_rad_s=0.0, dt=dt, sim_time_s=t, full_telemetry=False)
    assert brain.recovery_manager.state == StuckRecoveryState.WIGGLE_ESCAPE, (
        f"Expected WIGGLE_ESCAPE on open-front stall, got {brain.recovery_manager.state}"
    )
    assert brain._vel_stall_timer == 0.0, "Velocity stall timer must reset on recovery entry"

    # 3. While still stalled (v_est = 0.0) with open front, WIGGLE_ESCAPE must NOT abort at 0.10 s
    seen_signs = set()
    for _ in range(10):  # 0.50 s across >1 wiggle phase
        t += dt
        v_cmd, steer_cmd, _ = brain.step(
            tofs_open, v_est=0.0, steer_actual_rad=0.0, gyro_z_rad_s=0.0, dt=dt, sim_time_s=t, full_telemetry=False
        )
        assert brain.recovery_manager.state == StuckRecoveryState.WIGGLE_ESCAPE, (
            f"WIGGLE_ESCAPE exited prematurely while still stalled at t={t:.2f}s"
        )
        if abs(v_cmd) > 0.05:
            seen_signs.add(1 if v_cmd > 0 else -1)
    assert seen_signs == {1, -1}, f"Expected alternating fwd/rev wiggle pulses, saw {seen_signs}"

    # 4. Once robot breaks free (abs(v_est) >= 0.25), WIGGLE_ESCAPE exits cleanly to NORMAL_DRIVE
    t += dt
    brain.step(tofs_open, v_est=0.35, steer_actual_rad=0.0, gyro_z_rad_s=0.0, dt=dt, sim_time_s=t, full_telemetry=False)
    assert brain.recovery_manager.state == StuckRecoveryState.NORMAL_DRIVE, (
        f"Expected NORMAL_DRIVE after breaking free, got {brain.recovery_manager.state}"
    )
    assert brain._vel_stall_timer == 0.0

    # 5. Blocked-front (< 0.25 m) velocity stall enters PIVOT_REVERSE, and brain.reset() clears timer
    brain.reset((0.0, 0.0, 0.0))
    tofs_blocked = _open_tofs(0.22)
    for _ in range(13):  # 0.65 s
        t += dt
        brain.step(tofs_blocked, v_est=0.0, steer_actual_rad=0.0, gyro_z_rad_s=0.0, dt=dt, sim_time_s=t, full_telemetry=False)
    assert brain.recovery_manager.state == StuckRecoveryState.PIVOT_REVERSE, (
        f"Expected PIVOT_REVERSE for blocked front, got {brain.recovery_manager.state}"
    )

    brain._vel_stall_timer = 0.42
    brain.reset((0.0, 0.0, 0.0))
    assert brain._vel_stall_timer == 0.0
    print("  -> PASSED")


def _walls(left: float, right: float, front: float):
    """16-channel readings: left pod zones look right, right pod zones look left."""
    tofs = _open_tofs(0.0)
    for name in tofs:
        if "15.4deg" in name or "4.1deg" in name:
            tofs[name] = front
        else:
            tofs[name] = right if "front_left" in name else left
    return tofs


def _run_reverse(brain, tofs, gap_side, breadcrumb_yaw=None):
    """Closed-loop reverse stroke on a point model; returns (travel_m, sides used, state after)."""
    rec = brain.recovery_manager
    rec.reset()
    rec.trigger_emergency_recovery(
        current_v=0.0, cached_tofs=tofs, gap_side_hint=gap_side,
        target_breadcrumb_yaw=breadcrumb_yaw, current_yaw=0.0, is_wrong_way=False,
    )
    assert rec.state == StuckRecoveryState.PIVOT_REVERSE
    dt, v, travel, sides = 1.0 / 60.0, 0.0, 0.0, set()
    for _ in range(90):
        active, v_cmd, _ = rec.update(
            dt=dt, current_v=v, cached_tofs=tofs, current_yaw=0.0,
            target_breadcrumb_yaw=breadcrumb_yaw, is_wrong_way=False,
        )
        if not active:
            break
        if rec.state == StuckRecoveryState.PIVOT_REVERSE:
            sides.add(rec._rev_side)
        v += max(-7.0 * dt, min(7.0 * dt, v_cmd - v))
        travel += max(0.0, -v) * dt
    return travel, sides, rec.state


def test_reverse_distance_and_side_vote():
    print("\n[Reverse] ~0.30 m stroke toward the remembered gap / open side...")
    brain = AutonomousBrain(disable_alt_solver=True)
    brain.reset((0.0, 0.0, 0.0))
    wide_left = _walls(left=1.0, right=0.15, front=0.10)
    wide_right = _walls(left=0.15, right=1.0, front=0.10)

    # Breadcrumbs alone would undo the corner (+/-60 deg back along the trail): the gap side must win
    target_dist = brain.recovery_manager.reverse_dist_m
    for tofs, side in ((wide_left, 1.0), (wide_right, -1.0)):
        travel, sides, state = _run_reverse(brain, tofs, gap_side=side, breadcrumb_yaw=math.radians(-60.0 * side))
        assert sides == {side}, f"Expected nose side {side}, got {sides}"
        assert target_dist - 0.06 <= travel <= target_dist + 0.06, (
            f"Reverse travel {travel:.2f} m (target {target_dist:.2f} m)"
        )
        assert state == StuckRecoveryState.NORMAL_DRIVE

    # A clear memory beats a slightly more open wrong side; a weak one loses to the live view
    _, sides, _ = _run_reverse(brain, _walls(left=0.38, right=0.21, front=0.10), gap_side=-0.92)
    assert sides == {-1.0}
    _, sides, _ = _run_reverse(brain, wide_right, gap_side=0.3)
    assert sides == {-1.0}

    # Even surroundings: breadcrumbs break the tie. Turned far past 90 deg from the trail: they lead.
    even = _walls(left=0.20, right=0.20, front=0.10)
    _, sides, _ = _run_reverse(brain, even, gap_side=0.0, breadcrumb_yaw=math.radians(40.0))
    assert sides == {1.0}
    _, sides, _ = _run_reverse(brain, even, gap_side=0.9, breadcrumb_yaw=math.radians(-125.0))
    assert sides == {-1.0}

    # Both corners touching: steer toward the gap instead of straight back
    rec = brain.recovery_manager
    rec.reset()
    rec.trigger_emergency_recovery(current_v=0.0, cached_tofs=_walls(0.03, 0.03, 0.03), gap_side_hint=1.0)
    _, _, steer = rec.update(dt=0.016, current_v=-0.5, cached_tofs=_walls(0.03, 0.03, 0.03))
    assert steer < -0.3, f"Expected full right lock (nose left), got {steer:.2f}"

    # False contact reading at speed: the front reads clear again, so drive on without braking to a stop
    rec.reset()
    rec.trigger_emergency_recovery(current_v=2.5, cached_tofs=_walls(0.6, 0.6, 0.03))
    active, _, _ = rec.update(dt=0.016, current_v=2.5, cached_tofs=_walls(0.6, 0.6, 1.5))
    assert not active and rec.state == StuckRecoveryState.NORMAL_DRIVE
    print("  -> PASSED")


def test_wall_braking():
    print("\n[Braking] Speed target near a wall...")
    brain = AutonomousBrain(disable_alt_solver=True)
    brain.reset((0.0, 0.0, 0.0))
    cap = brain._limit_speed_for_wall
    # Open road is untouched, also when a near wall sits beside a deep gap straight ahead
    assert cap(4.0, 3.5, 2.4, 0.0, 2.4) == 4.0
    assert cap(4.0, 3.5, 0.9, 0.3, 2.3) == 4.0
    # Wall ahead with the gap to the side: strong braking, never below cruise minimum
    t = cap(4.0, 3.5, 1.0, 1.0, 0.8)
    assert brain.v_cruise_min <= t <= 3.5 - 0.6, f"Expected firm braking, got {t:.2f}"
    # The planner's target jumping back up must not release the brakes at once
    low = cap(2.0, 3.0, 0.9, 1.0, 0.8)
    assert cap(3.2, 3.0, 0.9, 1.0, 0.8) <= low + 1e-6
    # At turning speed nothing is limited below cruise minimum
    assert cap(1.5, 1.4, 0.35, 1.0, 0.4) >= brain.v_cruise_min
    print("  -> PASSED")


def test_seeded_turn1_breadcrumbs():
    print("\n[Test 3] Seeded Turn-1 anti-wrong-way breadcrumbs...")
    dog = BreadcrumbWatchdog(lookback_m=8.0, duration_scale=0.35, spacing_m=0.05, max_timeout_s=6.0)
    count = dog.seed_initial_breadcrumbs(0.0, 0.0, 0.0)
    assert count >= 25
    s_dists = [bc.s_dist for bc in dog.breadcrumbs]
    assert math.isclose(s_dists[0], -1.40, abs_tol=0.06), f"First s_dist={s_dists[0]}"
    assert math.isclose(s_dists[-1], 0.0, abs_tol=1e-6), f"Last s_dist={s_dists[-1]}"
    assert math.isclose(dog.breadcrumbs[0].y, -1.40, abs_tol=0.06)

    # First check_wrong_way at non-zero wall/sim time stamps seeded breadcrumbs and detects Turn-1 180 spin
    hazard_clear = np.zeros((175, 168), dtype=np.uint8)
    is_ww, conf, tgt_yaw, _ = dog.check_wrong_way(0.0, 0.0, math.pi, hazard_mask=hazard_clear, now_s=100.0)
    assert is_ww is True, "Seeded breadcrumbs must detect Turn-1 180 spin immediately"
    assert conf >= 0.70
    assert abs(wrap_to_pi(tgt_yaw - 0.0)) < 0.1
    assert all(math.isclose(bc.timestamp, 100.0) for bc in dog.breadcrumbs)

    # Natural expiry via max_timeout_s
    dog.add_point(0.0, 0.0, 0.0, v=0.0, now_s=106.5, state="DRIVE")
    assert len(dog.breadcrumbs) == 0, "Seeded breadcrumbs must expire after max_timeout_s"

    # Natural pruning via driving forward past 1.4 m (beyond effective_lookback_m = 2.8 m)
    dog.seed_initial_breadcrumbs(0.0, 0.0, 0.0, now_s=0.0)
    t = 0.0
    for i in range(1, 70):  # drive to y = 3.45 m
        t += 0.03
        dog.add_point(0.0, i * 0.05, 0.0, v=1.5, now_s=t, state="DRIVE")
    assert all(bc.s_dist > 0.0 for bc in dog.breadcrumbs), "Seeded s_dist <= 0 should prune after driving > 2.8 m"

    # AutonomousBrain.reset() automatically seeds Turn-1 breadcrumbs
    brain = AutonomousBrain(disable_alt_solver=True)
    brain.reset((1.0, 2.0, 0.0))
    seeded = brain.watchdog.breadcrumb_watchdog
    # The seeded trail reaches half the breadcrumb window back, whatever length that is set to
    assert math.isclose(seeded.breadcrumbs[0].s_dist, -0.5 * seeded.effective_lookback_m, abs_tol=seeded.spacing_m)
    assert math.isclose(brain.watchdog.breadcrumb_watchdog.breadcrumbs[-1].x, 1.0, abs_tol=1e-6)
    assert math.isclose(brain.watchdog.breadcrumb_watchdog.breadcrumbs[-1].y, 2.0, abs_tol=1e-6)
    print("  -> PASSED")


def test_param_wiring_and_cleanup():
    print("\n[Test 4] Genome param wiring & dead-code cleanup...")
    genome_path = os.path.join(REPO_ROOT, "5_webots", "optimization", "ga_planner_optimizer", "best_planner_genome.json")
    with open(genome_path, "r", encoding="utf-8") as f:
        genes = json.load(f)["genes"]

    assert "gap_latch_hysteresis" not in genes
    assert "gap_latch_dist_m" not in genes
    assert math.isclose(brain_pc.SCOUT_STRAIGHT_PEN_K, float(genes["scout_straight_pen_k"]), rel_tol=1e-6)
    assert math.isclose(brain_pc.SCOUT_STRAIGHT_EXP_K, float(genes["scout_straight_exp_k"]), rel_tol=1e-6)

    brain_default = AutonomousBrain(disable_alt_solver=True)
    assert math.isclose(brain_default.gap_scout.scout_straight_pen_k, float(genes["scout_straight_pen_k"]), rel_tol=1e-6)
    assert math.isclose(brain_default.gap_scout.scout_straight_exp_k, float(genes["scout_straight_exp_k"]), rel_tol=1e-6)

    custom = dict(genes)
    custom["scout_straight_pen_k"] = 3.21
    custom["scout_straight_exp_k"] = 0.42
    custom["aggr_min_scale"] = 0.50
    brain_custom = AutonomousBrain(genes=custom, disable_alt_solver=True)
    assert math.isclose(brain_custom.gap_scout.scout_straight_pen_k, 3.21, rel_tol=1e-6)
    assert math.isclose(brain_custom.gap_scout.scout_straight_exp_k, 0.42, rel_tol=1e-6)
    assert math.isclose(brain_custom.aggr_min_scale, 0.50, rel_tol=1e-6)

    # Verify Section 8 dead constants are removed from brain.planner_config
    for dead_attr in ("ENABLE_OPTICAL_FLOW_SENSOR", "ENABLE_TRACTION_DRIFT_CONTROL", "K_BETA", "BETA_DRIFT_RAD"):
        assert not hasattr(brain_pc, dead_attr), f"Dead constant {dead_attr} still in brain.planner_config"

    # Verify aggr_min_scale = 0.50 actually scales steering below 0.85 on open straight
    brain_custom.reset((0.0, 0.0, 0.0))
    brain_custom.active_steer = 0.0
    brain_custom.planner.plan = lambda *a, **kw: {"cmd_steer_rad": 0.40, "cmd_speed_mps": 2.0, "shield": {"active": False}}
    _, steer_out, _ = brain_custom.step(
        _open_tofs(2.40), v_est=1.5, steer_actual_rad=0.0, gyro_z_rad_s=0.0, dt=1.0 / 60.0, sim_time_s=0.05, full_telemetry=False
    )
    # With aggr_min_scale=0.50 and err_scale=1.0, step = 0.50 * 0.40 = 0.20 rad (< 0.85 * 0.40 = 0.34 rad)
    assert steer_out < 0.25, f"Expected steer_out < 0.25 (unblocked aggr_min_scale=0.50), got {steer_out}"
    print("  -> PASSED")


def test_ramp_and_bridge_speed_limit():
    print("\n[Test 5] Ramp speed limit and time-limited deck limit...")
    dt = 1.0 / 60.0

    def drive(det, *legs):
        """legs = (pitch_deg, seconds); returns the active limit (None = no limit) of every frame."""
        out = []
        for pitch_deg, seconds in legs:
            for _ in range(round(seconds / dt)):
                r = det.update(math.radians(pitch_deg), 0.0, dt)
                out.append(r["speed_limit"] if r["is_on_ramp"] else None)
        return out

    # Verify default RampDetector picks up synced config limits, then use distinct ramp/deck
    # speeds to distinguish climb/descent frames from bridge-deck frames in the state machine.
    default_det = RampDetector()
    assert default_det.speed_limit_mps == brain_pc.RAMP_SPEED_LIMIT_MPS
    assert default_det.climb_speed_limit_mps == brain_pc.RAMP_CLIMB_SPEED_LIMIT_MPS
    assert default_det.bridge_speed_limit_mps == brain_pc.BRIDGE_SPEED_LIMIT_MPS
    ramp, climb, deck = 2.5, 3.0, 2.2
    for up in (-14.0, 14.0):  # either IMU pitch sign may be the climb
        det = RampDetector(speed_limit_mps=ramp, climb_speed_limit_mps=climb, bridge_speed_limit_mps=deck)
        lims = drive(det, (0.0, 0.5), (up, 0.5))
        assert lims[0] is None and lims[-1] == climb and deck not in lims
        assert drive(det, (0.0, 0.5))[-1] == deck, "flat deck after the climb"
        assert drive(det, (-up, 0.4))[-1] == ramp, "descent"
        lims = drive(det, (0.0, 1.5))
        assert deck not in lims and lims[-1] is None, "no deck limit after the descent"

        # No descent ever seen: the timer alone must end it, and it must not come back
        lims = drive(det, (0.0, 3.0), (up, 0.5), (0.0, 4.0))
        assert 0 < lims.count(deck) * dt <= brain_pc.BRIDGE_MAX_TIME_S + 2 * dt
        assert lims[-1] is None
        # Late descent after the timer ended: still not mistaken for a climb
        lims = drive(det, (up, 0.5), (0.0, 1.5), (-up, 0.5), (0.0, 1.5))
        assert lims.count(deck) * dt <= brain_pc.BRIDGE_MAX_TIME_S + 2 * dt

    assert deck not in drive(RampDetector(speed_limit_mps=ramp, bridge_speed_limit_mps=deck), (0.0, 0.5), (-14.0, 0.10), (0.0, 1.0)), "a bump is not a climb"

    # After a climb + flat deck, a 7 deg descent must latch on its own (enter=6.5 deg), and a brief dip
    # below exit (4.5 deg) after holding inside the hysteresis band (5 deg) must keep the full hold window.
    det_desc = RampDetector(speed_limit_mps=ramp, bridge_speed_limit_mps=deck)
    desc_lims = drive(det_desc, (0.0, 0.3), (14.0, 0.5), (0.0, 0.3), (-7.0, 0.4), (-5.0, 0.5), (-2.0, 0.15), (-5.0, 0.2))
    assert desc_lims[-1] == ramp, f"7 deg descent and brief hysteresis bounce must stay latched, got {desc_lims[-1]}"

    # Flat-ground braking accel bleed-through (~-7.5 deg filtered pitch for 0.35s) must NOT arm the bridge deck timer,
    # and normal cornering body roll (5 deg roll + 2.5 deg pitch) after ramp exit must NOT keep is_on_ramp latched.
    det_brake = RampDetector(speed_limit_mps=ramp, bridge_speed_limit_mps=deck)
    brake_lims = drive(det_brake, (0.0, 0.3), (-7.5, 0.35), (0.0, 0.5))
    assert deck not in brake_lims, "Braking pitch dive (-7.5 deg) must not arm bridge deck timer"
    det_roll = RampDetector(speed_limit_mps=ramp, bridge_speed_limit_mps=deck)
    # Full climb -> deck -> descent, then flat cornering (2.5 deg pitch, 5.0 deg roll): must clear after hold_time_s
    for p_deg, n_f in ((14.0, 30), (0.0, 15), (-14.0, 30)):
        for _ in range(n_f):
            det_roll.update(math.radians(p_deg), 0.0, dt)
    for _ in range(25):  # 0.42s on flat corner (2.5 deg pitch, 5.0 deg roll) -> must clear after hold_time_s=0.24s
        res_roll = det_roll.update(math.radians(2.5), math.radians(5.0), dt)
    assert not res_roll["is_on_ramp"], f"Cornering roll kept is_on_ramp latched on flat ground: {res_roll}"
    print("  -> PASSED")


def test_planner_results_ignore_other_planners():
    print("\n[Test 6] A planner's result does not depend on what was solved before...")

    def drive(planner, other=None):
        """Same inputs every time; `other` solves something different in between."""
        out = []
        for i in range(40):
            side = 0.5 * math.sin(0.2 * i)
            v = 0.8 + 0.02 * i
            r = planner.plan(side, 1.4, math.atan2(side, 1.4), 0.6, v, 0.1 * side, 0.0)
            out.append((r["cmd_steer_rad"], r["cmd_speed_mps"], r["best_cost"]))
            if other is not None:
                other.plan(-0.9, 0.5, -1.0, 0.3, 2.5 - 0.03 * i, -0.3, 1.5)
        return out

    planner, other = CppCurvilinearSLMPC(), CppCurvilinearSLMPC()
    first = drive(planner)
    drive(other)
    planner.reset_active_target()
    assert drive(planner) == first, "an earlier run of another planner changed the result"
    planner.reset_active_target()
    assert drive(planner, other) == first, "a planner solving in between changed the result"
    print("  -> PASSED")


def test_brake_for_moving_close_wall_braking():
    print("\n[Test 7] BRAKE_FOR_MOVING never overrides stop_v into close obstacles...")
    dt = 1.0 / 60.0
    genes = {
        "brake_for_moving": 1,
        "moving_stop_gap_m": 0.195,
        "moving_min_speed_mps": 0.907,
        "moving_max_brake_s": 1.14,
        "contact_push_s": 0.082,
    }
    brain = AutonomousBrain(genes=genes, disable_alt_solver=True)
    brain.planner.plan = lambda *a, **kw: {
        "cmd_steer_rad": 0.0,
        "cmd_speed_mps": 1.5,
        "shield": {"active": True, "reverse_suggested": True, "chosen_name": "reverse"},
    }

    # 1. Just above moving_stop_gap_m where stop_v < moving_min_speed: stop_v must cap speed (never 0.907)
    brain.reset((0.0, 0.0, 0.0))
    brain.moving_test._moves_s = 0.25
    brain.rate_limited_speed = 1.2
    v_cmd, _, telem = brain.step(
        _open_tofs(0.24), v_est=1.2, steer_actual_rad=0.0, gyro_z_rad_s=0.0, dt=dt, sim_time_s=0.1, full_telemetry=False
    )
    expected_stop_v = math.sqrt(2.0 * brain_pc.WALL_BRAKE_DECEL * (0.24 - 0.195))
    assert brain.braking_for_robot, "Expected braking_for_robot above stop gap"
    assert telem["v_tgt"] <= expected_stop_v + 0.02 and telem["v_tgt"] < 0.907, (
        f"moving_min_speed overrode stop_v: v_tgt={telem['v_tgt']}, stop_v={expected_stop_v:.3f}"
    )

    # 2. Inside moving_stop_gap_m (< 0.195 m) at speed: must brake hard to 0.0 m/s, never +0.91 m/s
    brain.reset((0.0, 0.0, 0.0))
    brain.moving_test._moves_s = 0.25
    brain.rate_limited_speed = 1.0
    v_cmd, _, telem = brain.step(
        _open_tofs(0.14), v_est=1.0, steer_actual_rad=0.0, gyro_z_rad_s=0.0, dt=dt, sim_time_s=0.1, full_telemetry=False
    )
    assert brain.braking_for_robot, "Expected braking_for_robot while braking down from speed"
    assert telem["v_tgt"] == 0.0 and v_cmd == 0.0, f"Expected 0.0 m/s brake inside stop gap, got v_cmd={v_cmd}, v_tgt={telem['v_tgt']}"

    # 3. Once slowed down (v_est <= 0.25) with clearance still < moving_stop_gap_m: release cleanly to PIVOT_REVERSE
    brain.moving_test._moves_s = 0.25
    v_cmd, _, telem = brain.step(
        _open_tofs(0.14), v_est=0.20, steer_actual_rad=0.0, gyro_z_rad_s=0.0, dt=dt, sim_time_s=0.12, full_telemetry=False
    )
    assert brain.recovery_manager.state == StuckRecoveryState.PIVOT_REVERSE, (
        f"Expected clean release to PIVOT_REVERSE when clearance did not open, got {brain.recovery_manager.state}"
    )
    assert v_cmd <= 0.0, f"Expected non-positive v_cmd on PIVOT_REVERSE release, got {v_cmd}"

    # 4. Wall contact (<= 0.05 m) even at speed: must release immediately to PIVOT_REVERSE (not drive at +0.91/+1.07)
    brain.reset((0.0, 0.0, 0.0))
    brain.moving_test._moves_s = 0.25
    brain.rate_limited_speed = 1.5
    v_cmd, _, telem = brain.step(
        _open_tofs(0.04), v_est=1.5, steer_actual_rad=0.0, gyro_z_rad_s=0.0, dt=dt, sim_time_s=0.1, full_telemetry=False
    )
    assert brain.recovery_manager.state == StuckRecoveryState.PIVOT_REVERSE, (
        f"Expected PIVOT_REVERSE on wall contact, got {brain.recovery_manager.state}"
    )
    assert not brain.braking_for_robot and v_cmd < 1.5, f"Wall contact must release to decelerating PIVOT_REVERSE: v_cmd={v_cmd}"
    # Continuing deceleration reaches reverse (< 0.0 m/s) promptly
    for k in range(1, 10):
        v_cmd, _, _ = brain.step(
            _open_tofs(0.04), v_est=max(0.0, 1.5 - 0.2 * k), steer_actual_rad=0.0, gyro_z_rad_s=0.0,
            dt=dt, sim_time_s=0.1 + k * dt, full_telemetry=False,
        )
    assert v_cmd < 0.0, f"Expected PIVOT_REVERSE to command negative speed, got {v_cmd}"
    print("  -> PASSED")


def test_ramp_detector_reset_clears_stale_tilt():
    print("\n[Test 8] RampDetector.reset() clears stale pre-start tilt & bridge latch...")
    dt = 1.0 / 60.0
    det = RampDetector()
    # Simulate pre-start handling tilt (e.g. picking up and setting down the car)
    for _ in range(20):
        det.update(math.radians(15.0), 0.0, dt)
    for _ in range(5):
        det.update(0.0, 0.0, dt)
    assert det.is_on_ramp or det.bridge_timer > 0.0, "Pre-start tilt should have latched ramp/bridge state"

    det.reset()
    for i in range(50):
        res = det.update(math.radians(1.1 * (1.0 - i / 50.0)), 0.0, dt)
        assert not res["is_on_ramp"], f"Stale ramp latch survived reset at frame {i+1}: {res}"
    print("  -> PASSED")


if __name__ == "__main__":
    test_synced_sl_mpc_params()
    test_open_front_stuck_detector()
    test_reverse_distance_and_side_vote()
    test_wall_braking()
    test_seeded_turn1_breadcrumbs()
    test_param_wiring_and_cleanup()
    test_ramp_and_bridge_speed_limit()
    test_planner_results_ignore_other_planners()
    test_brake_for_moving_close_wall_braking()
    test_ramp_detector_reset_clears_stale_tilt()
    print("\nALL BRAIN UPGRADE TESTS PASSED!")
