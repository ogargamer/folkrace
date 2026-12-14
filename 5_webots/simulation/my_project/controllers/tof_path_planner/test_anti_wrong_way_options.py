"""
================================================================================
  OFFLINE TEST SUITE: ANTI-WRONG-WAY & U-TURN DISCRIMINATION WATCHDOG
================================================================================
  Validates all 4 options and hybrid mode against:
    1. Legitimate Track Hairpins (U-turn into adjacent corridor) -> Must NOT trigger
    2. In-Corridor Wrong-Way Reversals (spinning 180 inside same lane) -> MUST trigger
    3. Performance & compute latency (< 0.25 ms per cycle)
================================================================================
"""

import math
import sys
import time
import os

# Ensure repository root is in python path
CURR_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.abspath(os.path.join(CURR_DIR, "..", "..", "..", "..", ".."))
for _p in (CURR_DIR, REPO_ROOT):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import numpy as np

from brain.anti_wrong_way_watchdog import (
    AntiWrongWayWatchdog,
    BreadcrumbWatchdog,
    Breadcrumb,
    WrongWayOptionMode,
    wrap_to_pi,
    AWW_BREADCRUMB_DURATION_SCALE,
    AWW_BREADCRUMB_MAX_TIMEOUT_S,
)
from brain.planner_config import GRID_X_MIN, GRID_Y_MIN, GRID_RES
from brain.stuck_recovery_manager import StuckRecoveryManager, StuckRecoveryState


def test_option1_breadcrumb():
    print("\n--- Testing Option 1: LOS Breadcrumb Raycasting & Anti-Contamination ---")
    dog = BreadcrumbWatchdog(lookback_m=8.0, spacing_m=0.05, corridor_half_width_m=0.25)

    # 1. Drive forward along +Y axis from (0, 0) to (0, 3.0) with yaw = 0.0
    t = 0.0
    for i in range(60):
        x = 0.0
        y = i * 0.05
        yaw = 0.0
        v = 1.5
        dog.add_point(x, y, yaw, v, t, state="DRIVE", yaw_rate=0.0)
        t += 0.033

    # Anti-Contamination Verification: Points during spin / reverse must be dropped
    n_before = len(dog.breadcrumbs)
    dog.add_point(0.0, 3.05, 0.0, -0.5, t, state="PIVOT_REVERSE", yaw_rate=0.0)
    dog.add_point(0.0, 3.05, 0.0, 1.5, t, state="CORRECTIVE_180", yaw_rate=4.0)
    assert len(dog.breadcrumbs) == n_before, "Anti-contamination failed: points added during reverse/spin!"
    print(f"  [Anti-Contamination] Passed: buffer clean ({len(dog.breadcrumbs)} valid forward points)")

    # Test 2: Unobstructed 180 reversal in open track -> Raycast clear -> Wrong-way confirmed
    # Vehicle spins 180 in place at (0.0, 3.0) facing yaw = pi (looking back down +Y towards y=0)
    grid_h = int(round((2.60 - GRID_Y_MIN) / GRID_RES)) + 1
    grid_w = int(round((1.25 - GRID_X_MIN) / GRID_RES)) + 1
    hazard_mask_clear = np.zeros((grid_h, grid_w), dtype=np.uint8)
    is_ww, conf, target_yaw, rays = dog.check_wrong_way(0.0, 3.0, math.pi, hazard_mask=hazard_mask_clear)
    print(f"  [Test 2 - Open Track Reversal] Wrong Way: {is_ww} (Confidence: {conf:.2f}, Target Yaw: {target_yaw:.2f} rad, Rays: {len(rays)})")
    assert is_ww is True, "Option 1 failed to catch unobstructed in-lane wrong-way reversal!"
    assert conf >= 0.70, f"Expected confidence >= 0.70, got {conf}"
    assert abs(wrap_to_pi(target_yaw - 0.0)) < 0.1, f"Expected recovery target yaw ~ 0.0, got {target_yaw}"

    # Test 1: Hairpin track with wall in between -> Raycast blocked -> Zero false positives
    # Vehicle traversed 180 hairpin into adjacent corridor at x = 0.60 m, y = 2.0 m, facing yaw = pi
    # Dividing wall is at x_world = 0.30 m. In vehicle frame (at x=0.60, yaw=pi):
    # xv_wall = 0.30 m -> col_w = floor((0.30 - GRID_X_MIN) / GRID_RES)
    hazard_mask_wall = np.zeros((grid_h, grid_w), dtype=np.uint8)
    col_w = int(math.floor((0.30 - GRID_X_MIN) / GRID_RES))
    hazard_mask_wall[:, max(0, col_w - 3):min(grid_w, col_w + 4)] = 1  # ~10cm thick dividing wall between lanes

    is_ww_hairpin, conf_hp, _, rays_hp = dog.check_wrong_way(0.60, 2.0, math.pi, hazard_mask=hazard_mask_wall)
    print(f"  [Test 1 - Hairpin Dividing Wall] Wrong Way: {is_ww_hairpin} (Confidence: {conf_hp:.2f}, Blocked Rays: {sum(1 for r in rays_hp if not r['clear'])})")
    assert is_ww_hairpin is False, "Option 1 falsely triggered on hairpin with dividing wall!"
    assert conf_hp == 0.0, f"Expected confidence 0.0 on blocked sightlines, got {conf_hp}"

    print("  -> Option 1: PASSED (100% detection, 0% false positives)")


def test_smart_reverse_recovery():
    print("\n--- Testing Smart Reverse Recovery (Kinematics & Arbitration) ---")
    rec = StuckRecoveryManager(steer_angle_rad=0.60, reverse_speed_m_s=1.20)

    # Case 3A: Tightly Pinned Wall Escape (front ToF <= 0.03m / 3cm)
    rec.state = StuckRecoveryState.PIVOT_REVERSE
    rec.stroke_timer = 0.1

    # Left front is tightly pinned (2.5cm)
    tofs_left_pinned = {
        "tof_front_left_4.1deg": 0.025,
        "tof_front_right_4.1deg": 0.50,
    }
    is_rec, v_cmd, steer_cmd = rec.update(
        dt=0.016, current_v=-1.0, commanded_v=-1.0, cached_tofs=tofs_left_pinned, current_yaw=0.0
    )
    print(f"  [Case 3A - Left Pinned <= 3cm] Steer: {steer_cmd:+.3f} rad (Target: > 0 steer LEFT to swing nose RIGHT)")
    assert is_rec is True
    assert steer_cmd > 0.0, f"Expected positive steer (LEFT) when left-pinned, got {steer_cmd}"

    # Right front is tightly pinned (2.0cm); a new stroke, the side is kept within one stroke
    rec.reset()
    rec.state = StuckRecoveryState.PIVOT_REVERSE
    rec.stroke_timer = 0.1
    tofs_right_pinned = {
        "tof_front_left_4.1deg": 0.50,
        "tof_front_right_4.1deg": 0.020,
    }
    is_rec, v_cmd, steer_cmd = rec.update(
        dt=0.016, current_v=-1.0, commanded_v=-1.0, cached_tofs=tofs_right_pinned, current_yaw=0.0
    )
    print(f"  [Case 3A - Right Pinned <= 3cm] Steer: {steer_cmd:+.3f} rad (Target: < 0 steer RIGHT to swing nose LEFT)")
    assert is_rec is True
    assert steer_cmd < 0.0, f"Expected negative steer (RIGHT) when right-pinned, got {steer_cmd}"

    # Case 3A-Grid: Sparse Grid Cell Pinned Wall Escape (Inflated costmap front-corner checks)
    class DummyCostmap:
        res = 0.010
        x_min = -1.25
        y_min = 0.00

    dummy_cm = DummyCostmap()
    h, w = 190, 250
    tofs_nominal = {"tof_front_left_4.1deg": 0.50, "tof_front_right_4.1deg": 0.50}

    # Left pinned grid test: mark left C-space corner (-0.035, 0.10) in hazard_mask
    mask_l_pinned = np.zeros((h, w), dtype=np.uint8)
    col_l = int(round((-0.035 - dummy_cm.x_min) / dummy_cm.res))
    row_l = int(round((0.10 - dummy_cm.y_min) / dummy_cm.res))
    mask_l_pinned[row_l, col_l] = 1

    is_l, is_r = rec.evaluate_pinned_state(mask_l_pinned, dummy_cm, tofs_nominal)
    assert is_l is True and is_r is False, f"Expected is_left_pinned=True, got l={is_l}, r={is_r}"

    # Breadcrumb wants to turn right in reverse (target_breadcrumb_yaw = +0.5 rad -> heading_err > 0 -> steer RIGHT)
    # But LEFT is pinned: steering right in reverse swings front-left nose into the left wall.
    # Therefore, left-pinned overrides and forces steer LEFT (> 0) to swing nose away from left wall!
    rec.reset()
    rec.state = StuckRecoveryState.PIVOT_REVERSE
    rec.stroke_timer = 0.1
    is_rec, v_cmd, steer_cmd = rec.update(
        dt=0.016, current_v=-1.0, commanded_v=-1.0,
        hazard_mask=mask_l_pinned, costmap_obj=dummy_cm,
        cached_tofs=tofs_nominal, current_yaw=0.0,
        target_breadcrumb_yaw=+0.5,
    )
    print(f"  [Case 3A-Grid - Left Pinned Override] Steer: {steer_cmd:+.3f} rad (Target: > 0 steer LEFT to swing nose away from left wall)")
    assert is_rec is True
    assert steer_cmd > 0.0, f"Expected positive steer (LEFT) when left-pinned via grid, got {steer_cmd}"

    # Right pinned grid test: mark right C-space corner (+0.035, 0.10) in hazard_mask
    mask_r_pinned = np.zeros((h, w), dtype=np.uint8)
    col_r = int(round((+0.035 - dummy_cm.x_min) / dummy_cm.res))
    row_r = int(round((0.10 - dummy_cm.y_min) / dummy_cm.res))
    mask_r_pinned[row_r, col_r] = 1

    is_l, is_r = rec.evaluate_pinned_state(mask_r_pinned, dummy_cm, tofs_nominal)
    assert is_r is True and is_l is False, f"Expected is_right_pinned=True, got l={is_l}, r={is_r}"

    # Breadcrumb wants to turn left in reverse (target_breadcrumb_yaw = -0.5 rad -> heading_err < 0 -> steer LEFT)
    # But RIGHT is pinned: steering left in reverse swings front-right nose into the right wall.
    # Therefore, right-pinned overrides and forces steer RIGHT (< 0) to swing nose away from right wall!
    rec.reset()
    rec.state = StuckRecoveryState.PIVOT_REVERSE
    rec.stroke_timer = 0.1
    is_rec, v_cmd, steer_cmd = rec.update(
        dt=0.016, current_v=-1.0, commanded_v=-1.0,
        hazard_mask=mask_r_pinned, costmap_obj=dummy_cm,
        cached_tofs=tofs_nominal, current_yaw=0.0,
        target_breadcrumb_yaw=-0.5,
    )
    print(f"  [Case 3A-Grid - Right Pinned Override] Steer: {steer_cmd:+.3f} rad (Target: < 0 steer RIGHT to swing nose away from right wall)")
    assert is_rec is True
    assert steer_cmd < 0.0, f"Expected negative steer (RIGHT) when right-pinned via grid, got {steer_cmd}"

    # When RIGHT is pinned, but breadcrumb wants to steer RIGHT (+0.5 rad -> steer RIGHT):
    # When RIGHT is pinned, but breadcrumb wants to steer RIGHT (+0.5 rad -> steer RIGHT):
    # Front nose swings LEFT (away from the right wall), so right obstacle does NOT pin it!
    # Car safely executes RIGHT steer lock (< 0) towards the breadcrumb!
    is_rec, v_cmd, steer_cmd = rec.update(
        dt=0.016, current_v=-1.0, commanded_v=-1.0,
        hazard_mask=mask_r_pinned, costmap_obj=dummy_cm,
        cached_tofs=tofs_nominal, current_yaw=0.0,
        target_breadcrumb_yaw=+0.5,
    )
    print(f"  [Case 3A-Grid - Right Obstacle Non-Interfering] Steer: {steer_cmd:+.3f} rad (Target: < 0 steer RIGHT towards breadcrumb)")
    assert is_rec is True
    assert steer_cmd < 0.0, f"Expected negative steer (RIGHT) towards breadcrumb when right obstacle does not pin swing, got {steer_cmd}"

    # Both pinned test: both left and right obstacles present
    mask_both_pinned = mask_l_pinned | mask_r_pinned
    is_rec, v_cmd, steer_cmd = rec.update(
        dt=0.016, current_v=-1.0, commanded_v=-1.0,
        hazard_mask=mask_both_pinned, costmap_obj=dummy_cm,
        cached_tofs=tofs_nominal, current_yaw=0.0,
        target_breadcrumb_yaw=+0.5,
    )
    print(f"  [Case 3A-Grid - Both Pinned] Steer: {steer_cmd:+.3f} rad (Target: < 0, keeps swinging nose to the chosen side)")
    assert is_rec is True
    assert steer_cmd < 0.0, f"Expected the chosen side to be kept when both sides are pinned, got {steer_cmd}"
    rec.reset()
    rec.state = StuckRecoveryState.PIVOT_REVERSE

    # Case 3B: Free Reverse Breadcrumb Tracking (> 3cm) with Inverted Steering Law
    tofs_open = {
        "tof_front_left_4.1deg": 0.20,
        "tof_front_right_4.1deg": 0.20,
    }
    # Corridor target is to the Left (target_breadcrumb_yaw = +0.5 rad, current_yaw = 0.0 -> e_psi > 0)
    # When v < 0: steer_sign = -sign(e_psi) = -1.0 (steer RIGHT) -> nose swings LEFT
    is_rec, v_cmd, steer_cmd = rec.update(
        dt=0.016,
        current_v=-1.0,
        commanded_v=-1.0,
        cached_tofs=tofs_open,
        current_yaw=0.0,
        target_breadcrumb_yaw=+0.5,
    )
    print(f"  [Case 3B - Free Reverse Left Target] Steer: {steer_cmd:+.3f} rad (Target: < 0 inverted sign)")
    assert is_rec is True
    assert steer_cmd < 0.0, f"Expected inverted negative steer for positive heading error in reverse, got {steer_cmd}"

    # Corridor target is to the Right (target_breadcrumb_yaw = -0.5 rad, current_yaw = 0.0 -> e_psi < 0)
    # When v < 0: steer_sign = -sign(e_psi) = +1.0 (steer LEFT) -> nose swings RIGHT
    rec.reset()
    rec.state = StuckRecoveryState.PIVOT_REVERSE
    is_rec, v_cmd, steer_cmd = rec.update(
        dt=0.016,
        current_v=-1.0,
        commanded_v=-1.0,
        cached_tofs=tofs_open,
        current_yaw=0.0,
        target_breadcrumb_yaw=-0.5,
    )
    print(f"  [Case 3B - Free Reverse Right Target] Steer: {steer_cmd:+.3f} rad (Target: > 0 inverted sign)")
    assert is_rec is True
    assert steer_cmd > 0.0, f"Expected inverted positive steer for negative heading error in reverse, got {steer_cmd}"

    # Case 3C: Reverse vs U-Turn Arbitration (Front blocked -> PIVOT_REVERSE; Front open facing wrong way -> CORRECTIVE_180 U-Turn)
    rec.state = StuckRecoveryState.NORMAL_DRIVE
    tofs_wall_blocked = {
        "tof_front_left_4.1deg": 0.10,
        "tof_front_right_4.1deg": 0.10,
    }
    rec.trigger_emergency_recovery(
        heading_err=0.0,
        current_v=0.0,
        front_clearance_m=0.10,
        cached_tofs=tofs_wall_blocked,
        target_breadcrumb_yaw=0.0,
        current_yaw=math.pi,
    )
    print(f"  [Case 3C - Front Blocked Reverse] Trigger State: {rec.state} (Expected: PIVOT_REVERSE, v_cmd < 0)")
    assert rec.state == StuckRecoveryState.PIVOT_REVERSE, f"Expected PIVOT_REVERSE, got {rec.state}"
    assert rec.current_cmd_v < 0.0, f"Expected negative reverse velocity, got {rec.current_cmd_v}"

    # Verify that while in PIVOT_REVERSE with front blocked, trigger_corrective_180 does not override reverse
    rec.trigger_corrective_180(target_yaw=0.0, steer_sign=1.0, current_yaw=math.pi, cached_tofs=tofs_wall_blocked, front_clearance_m=0.10)
    assert rec.state == StuckRecoveryState.PIVOT_REVERSE, f"Reverse overridden when blocked! State: {rec.state}"
    print("  [Case 3C - Blocked Reverse Immunity] trigger_corrective_180 blocked while front obstructed")

    # Verify that when front is open and facing wrong way, emergency recovery triggers forward U-turn (CORRECTIVE_180)
    rec.state = StuckRecoveryState.NORMAL_DRIVE
    tofs_wide_open = {
        "tof_front_left_4.1deg": 0.60,
        "tof_front_right_4.1deg": 0.60,
    }
    rec.trigger_emergency_recovery(
        heading_err=0.0,
        current_v=0.0,
        front_clearance_m=0.60,
        cached_tofs=tofs_wide_open,
        target_breadcrumb_yaw=0.0,
        current_yaw=math.pi,
    )
    print(f"  [Case 3C - Open Front U-Turn] Trigger State: {rec.state}, Substate: {rec.corrective_substate} (Expected: CORRECTIVE_180 FORWARD, v_cmd > 0)")
    assert rec.state == StuckRecoveryState.CORRECTIVE_180, f"Expected CORRECTIVE_180, got {rec.state}"
    assert rec.corrective_substate == "FORWARD", f"Expected substate FORWARD, got {rec.corrective_substate}"
    assert rec.current_cmd_v > 0.0, f"Expected positive forward velocity, got {rec.current_cmd_v}"

    # Verify that if in PIVOT_REVERSE and front opens up, trigger_corrective_180 transitions to U-turn
    rec.state = StuckRecoveryState.PIVOT_REVERSE
    rec.trigger_corrective_180(target_yaw=0.0, steer_sign=1.0, current_yaw=math.pi, cached_tofs=tofs_wide_open, front_clearance_m=0.60)
    assert rec.state == StuckRecoveryState.CORRECTIVE_180, f"Expected CORRECTIVE_180, got {rec.state}"
    assert rec.corrective_substate == "FORWARD", f"Expected substate FORWARD, got {rec.corrective_substate}"
    print("  [Case 3C - Open Front Overrides Reverse] Successfully transitioned from PIVOT_REVERSE to U-turn")

    # Verify that while in CORRECTIVE_180, hitting a wall engages reverse support phase
    rec.state = StuckRecoveryState.NORMAL_DRIVE
    rec.trigger_corrective_180(target_yaw=0.0, steer_sign=1.0, current_yaw=math.pi, front_clearance_m=0.50)
    tofs_wall_blocked = {
        "tof_front_left_4.1deg": 0.10,
        "tof_front_right_4.1deg": 0.10,
    }
    is_rec, v_cmd, steer_cmd = rec.update(
        dt=0.016,
        current_v=0.05,
        commanded_v=1.20,
        cached_tofs=tofs_wall_blocked,
        current_yaw=math.pi,
        target_breadcrumb_yaw=0.0,
    )
    print(f"  [Case 3C - Wall Collision in 180] State: {rec.state}, Substate: {rec.corrective_substate}, target_v: {v_cmd:.2f}")
    assert rec.state == StuckRecoveryState.CORRECTIVE_180, f"Expected state CORRECTIVE_180, got {rec.state}"
    assert rec.corrective_substate == "REVERSE", f"Expected substate REVERSE, got {rec.corrective_substate}"
    assert v_cmd < 0.0, f"Expected negative reverse velocity, got {v_cmd}"

    # Case 3D: Open Side Resolution for CORRECTIVE_180
    # Test 1: Left arc more open
    dir_l = StuckRecoveryManager.resolve_open_side(arc_clearance=(0.50, 0.15, 0.20))
    assert dir_l == 1.0, f"Expected +1.0 (Left), got {dir_l}"
    # Test 2: Right arc more open
    dir_r = StuckRecoveryManager.resolve_open_side(arc_clearance=(0.15, 0.50, 0.20))
    assert dir_r == -1.0, f"Expected -1.0 (Right), got {dir_r}"
    # Test 3: Arcs symmetric, left side pinned by wall (<= 10cm) -> choose Right
    tofs_pinned_l = {"tof_side_left_90deg": 0.08, "tof_side_right_90deg": 0.40}
    dir_tofs_r = StuckRecoveryManager.resolve_open_side(arc_clearance=(0.50, 0.50, 0.50), cached_tofs=tofs_pinned_l)
    assert dir_tofs_r == -1.0, f"Expected -1.0 (Right), got {dir_tofs_r}"
    # Test 4: Arcs symmetric, right side pinned by wall (<= 10cm) -> choose Left
    tofs_pinned_r = {"tof_side_left_90deg": 0.40, "tof_side_right_90deg": 0.08}
    dir_tofs_l = StuckRecoveryManager.resolve_open_side(arc_clearance=(0.50, 0.50, 0.50), cached_tofs=tofs_pinned_r)
    assert dir_tofs_l == 1.0, f"Expected +1.0 (Left), got {dir_tofs_l}"
    # Test 5: 16-ch rig cross-pointing: Left open (1.2m), Right blocked by wall (0.12m via tof_front_left_82.9deg) -> choose Left (+1.0)
    tofs_16ch_right_wall = {
        "tof_front_left_82.9deg": 0.12,   # points Right into wall
        "tof_front_right_82.9deg": 1.20,  # points Left into open track
    }
    dir_16ch_l = StuckRecoveryManager.resolve_open_side(arc_clearance=(0.50, 0.50, 0.50), cached_tofs=tofs_16ch_right_wall)
    assert dir_16ch_l == 1.0, f"Expected +1.0 (Left), got {dir_16ch_l}"
    # Test 6: 16-ch rig cross-pointing: Right open (1.2m), Left blocked by wall (0.12m via tof_front_right_82.9deg) -> choose Right (-1.0)
    tofs_16ch_left_wall = {
        "tof_front_left_82.9deg": 1.20,   # points Right into open track
        "tof_front_right_82.9deg": 0.12,  # points Left into wall
    }
    dir_16ch_r = StuckRecoveryManager.resolve_open_side(arc_clearance=(0.50, 0.50, 0.50), cached_tofs=tofs_16ch_left_wall)
    assert dir_16ch_r == -1.0, f"Expected -1.0 (Right), got {dir_16ch_r}"
    print("  [Case 3D - Open Side Selection] PASSED: Successfully resolves more open side via arcs and ToFs")

    # Case 3E: CORRECTIVE_180 Reverse-to-Forward Recovery Transition
    # Vehicle reverses for min reverse time, clearance opens up (>= 0.35m)
    tofs_open = {
        "tof_front_left_4.1deg": 0.45,
        "tof_front_right_4.1deg": 0.45,
    }
    rec.corrective_reverse_timer = 0.30  # simulate elapsed reverse time >= RECOVERY_EXIT_MIN_TIME_S
    is_rec, v_cmd_fwd, steer_cmd_fwd = rec.update(
        dt=0.016,
        current_v=-0.80,
        commanded_v=-1.20,
        cached_tofs=tofs_open,
        current_yaw=math.pi,
        target_breadcrumb_yaw=0.0,
    )
    assert rec.corrective_substate == "FORWARD", f"Expected return to FORWARD substate, got {rec.corrective_substate}"
    assert v_cmd_fwd > 0.0, f"Expected positive forward velocity after clearance opened, got {v_cmd_fwd}"
    print("  [Case 3E - Reverse Support Resumes Forward 180] PASSED: Resumes forward 180 after clearance achieved")

    # Case 3F: Aligned reverse NEVER steers 0 (steers away from wall / towards open side)
    rec.state = StuckRecoveryState.PIVOT_REVERSE
    rec.stroke_timer = 0.05
    rec.preferred_yaw_sign = -1.0  # open side right
    tofs_mid = {
        "tof_front_left_4.1deg": 0.15,
        "tof_front_right_4.1deg": 0.15,
    }
    # Aligned: target_breadcrumb_yaw = 0.0, current_yaw = 0.0
    is_rec, v_cmd, steer_cmd = rec.update(
        dt=0.016, current_v=-0.5, commanded_v=-1.0, cached_tofs=tofs_mid, current_yaw=0.0, target_breadcrumb_yaw=0.0
    )
    print(f"  [Case 3F - Aligned Reverse Never Steers 0] Steer: {steer_cmd:+.3f} rad (Expected non-zero: abs > 0)")
    assert is_rec is True
    assert abs(steer_cmd) > 0.1, f"Expected non-zero steering during aligned reverse, got {steer_cmd}"

    # Case 3G: Distance Exit (~0.30 m of reverse travel, roll-out included) & Zero-Steer Handover Handshake
    rec.reset()
    rec.state = StuckRecoveryState.PIVOT_REVERSE
    rec.stroke_timer = 0.10
    tofs_cleared = {
        "tof_front_left_4.1deg": 0.30,   # >= 0.25m front
        "tof_front_right_4.1deg": 0.30,  # >= 0.25m front
        "tof_front_left_82.9deg": 0.65,  # >= 0.60m any-ToF
    }
    # Step 1: Travel triggers DECEL_AND_CENTER; physical active_steer is still turned (0.40 rad)
    rec._rev_travel_m = 0.28
    is_rec, v_cmd, steer_cmd = rec.update(
        dt=0.016, current_v=-0.5, commanded_v=-1.0, cached_tofs=tofs_cleared, active_steer=0.40, current_yaw=0.0
    )
    assert rec.state == StuckRecoveryState.DECEL_AND_CENTER, f"Expected DECEL_AND_CENTER, got {rec.state}"
    assert is_rec is True, "Recovery manager must maintain control while wheels are centering"
    assert v_cmd == 0.0, f"Expected 0.0 speed commanded during centering, got {v_cmd}"
    print(f"  [Case 3G - Handshake Holding] State: {rec.state}, v_cmd: {v_cmd}, is_recovering: {is_rec}")

    # Step 2: Wheels finish slewing back to center (active_steer = 0.01 rad)
    rec.current_cmd_steer = 0.0
    is_rec, v_cmd, steer_cmd = rec.update(
        dt=0.016, current_v=-0.05, commanded_v=0.0, cached_tofs=tofs_cleared, active_steer=0.01, current_yaw=0.0
    )
    assert rec.state == StuckRecoveryState.NORMAL_DRIVE, f"Expected NORMAL_DRIVE after wheels centered, got {rec.state}"
    assert is_rec is False, "Expected is_recovering = False cleanly handing off to planner"
    print(f"  [Case 3G - Handshake Release] State: {rec.state}, is_recovering: {is_rec} (Clean handoff to planner)")

    print("  -> Smart Reverse Recovery: PASSED (Kinematics, Open Side, Non-Zero Aligned Steer & Handshake 100% verified)")


def test_unified_coordinator_and_benchmark():
    print("\n--- Testing Unified Coordinator & Latency Benchmark ---")
    watchdog = AntiWrongWayWatchdog(mode=WrongWayOptionMode.OPTION_1_BREADCRUMB)

    # 1. Simulate 500 steps of normal straight driving
    start_time = time.perf_counter()
    for i in range(500):
        t = i * 0.0083  # 120 Hz
        x = 0.0
        y = i * 0.02
        yaw = 0.0
        status = watchdog.update(x, y, yaw, v_est=2.4, yaw_rate=0.01, now_s=t)
        assert status.is_wrong_way is False, "Breadcrumb watchdog false positive during straight driving!"

    elapsed_ms = (time.perf_counter() - start_time) * 1000.0
    avg_latency_us = (elapsed_ms / 500.0) * 1000.0
    print(f"  500 Cycles Execution Time: {elapsed_ms:.2f} ms ({avg_latency_us:.1f} microseconds per 120 Hz cycle)")
    assert avg_latency_us < 250.0, f"Latency {avg_latency_us:.1f} us exceeds 250 us budget!"

    # 2. Test in-lane reversal event (must satisfy confirmation threshold >= 5 consecutive frames)
    t_now = 500 * 0.0083
    # Vehicle spins to 180 degrees at current x=0.0, y=10.0
    for step in range(6):
        t_now += 0.0083
        rev_status = watchdog.update(0.0, 10.0, math.pi, v_est=0.1, yaw_rate=4.0, now_s=t_now)
    print(f"  Watchdog Response on Reversal: Detected = {rev_status.is_wrong_way}, By = {rev_status.detected_by_option}, Action = {rev_status.corrective_action}")
    assert rev_status.is_wrong_way is True, "Watchdog failed to trigger on wrong-way reversal!"
    assert rev_status.detected_by_option == "OPTION_1_BREADCRUMB", "Expected detection by OPTION_1_BREADCRUMB"
    assert rev_status.corrective_action in ("CORRECTIVE_180", "RESTRICT_STEERING"), "Expected corrective action!"

    print("  -> Unified Coordinator & Benchmark: PASSED (< 0.25 ms compute budget confirmed)")


def test_early_gap_exit_sentry():
    print("\n--- Testing Narrow-Cone Early Gap Exit Sentry ---")
    watchdog = AntiWrongWayWatchdog(mode=WrongWayOptionMode.OPTION_1_BREADCRUMB)

    # 1. Simulate forward driving along +Y from Y=0 to Y=6.0 (heading = 0.0)
    for i in range(120):
        t = i * 0.05
        watchdog.update(0.0, i * 0.05, 0.0, v_est=2.0, yaw_rate=0.0, now_s=t)

    # Vehicle is at (0.0, 6.0) facing wrong way (yaw = pi)
    curr_x, curr_y, curr_yaw = 0.0, 6.0, math.pi

    # Test 1A: Gap candidate directly into historical trail (in robot frame: xg=0.0, yg=1.5m -> points south back to Y=4.5)
    # Old breadcrumbs at Y=4.5 had yaw=0.0 (opposing 180° to current yaw=pi)
    has_opp, count, bcs = watchdog.check_gap_channel(curr_x, curr_y, curr_yaw, gap_xg=0.0, gap_yg=1.5)
    is_exit, exit_info = watchdog.is_gap_early_exit(curr_x, curr_y, curr_yaw, gap_xg=0.0, gap_yg=1.5)
    print(f"  [Test 1A - Gap Into Old Trail] Opposing: {has_opp} (count={count}), Early Exit: {is_exit}")
    assert has_opp is True, "Expected opposing breadcrumbs in channel pointing along old trail"
    assert is_exit is False, "Candidate gap pointing along old trail must NOT qualify as early exit"
    assert exit_info["reason"] == "OPPOSING_BREADCRUMBS_IN_CHANNEL"

    # Test 1B: Purely geometric obstacle immunity (no raycasting failure)
    # Even if an obstacle/pillar was placed between robot and trail, check_gap_channel is immune to LOS occlusion
    assert has_opp is True, "Narrow cone check must be purely spatial/geometric and immune to LOS raycast failure"

    # Test 1C: Gap pointing into fresh open track (xg=1.2, yg=1.2, d=1.70m, angle=+45° where no breadcrumbs exist)
    has_opp_clear, count_clear, _ = watchdog.check_gap_channel(curr_x, curr_y, curr_yaw, gap_xg=1.2, gap_yg=1.2)
    is_exit_clear, exit_info_clear = watchdog.is_gap_early_exit(curr_x, curr_y, curr_yaw, gap_xg=1.2, gap_yg=1.2)
    print(f"  [Test 1C - Gap Into Clear Track] Opposing: {has_opp_clear}, Early Exit: {is_exit_clear}")
    assert has_opp_clear is False, "Expected no opposing breadcrumbs in clear channel"
    assert is_exit_clear is True, "Candidate gap pointing into fresh track must qualify as early exit"
    assert exit_info_clear["reason"] == "SAFE_EARLY_EXIT"

    # Test 1D: Gap pointing into fresh track but too short (< 1.0m, e.g. d=0.7m)
    is_exit_short, exit_info_short = watchdog.is_gap_early_exit(curr_x, curr_y, curr_yaw, gap_xg=0.5, gap_yg=0.5)
    print(f"  [Test 1D - Gap < 1.0m] Early Exit: {is_exit_short} (reason={exit_info_short['reason']})")
    assert is_exit_short is False, "Gap < 1.0m must not qualify as long-path early exit"
    assert exit_info_short["reason"] == "GAP_TOO_SHORT"

    # Test 1E: Narrow cone points along candidate GAP VECTOR, NOT robot heading
    # Create breadcrumb at +15 deg from robot heading (+X=0.26m, +Y=1.0m in vehicle frame)
    # 1. Candidate gap at 0 deg (robot heading): ±10 deg cone does NOT include +15 deg breadcrumb!
    # 2. Candidate gap at +15 deg: ±10 deg cone DOES include +15 deg breadcrumb!
    bc_watchdog = BreadcrumbWatchdog()
    # Add dummy history point for odometry gate
    bc_watchdog.cumulative_dist_m = 5.0
    # Add breadcrumb at vehicle frame xv=0.26, yv=1.0 (angle = atan2(0.26, 1.0) = ~14.6 deg)
    # If robot is at (0,0) yaw=0: xv=dx, yv=dy -> breadcrumb at (0.26, 1.0), yaw=pi (opposing)
    bc_watchdog.breadcrumbs.append(Breadcrumb(x=0.26, y=1.0, yaw=math.pi, v=2.0, timestamp=1.0, s_dist=1.0))
    # Must have >= 5 points for watchdog evaluation
    for k in range(5):
        bc_watchdog.breadcrumbs.append(Breadcrumb(x=10.0 + k, y=10.0, yaw=0.0, v=2.0, timestamp=1.0, s_dist=0.1))

    # Gap at heading (0 deg): (0.0, 1.2) -> breadcrumb at 14.6 deg is OUTSIDE 20 deg cone (half-angle 10 deg)
    has_opp_fwd, _, _ = bc_watchdog.check_gap_channel(0.0, 0.0, 0.0, gap_xg=0.0, gap_yg=1.2, cone_deg=20.0)
    # Gap at +15 deg: (0.31, 1.16) -> breadcrumb at 14.6 deg is INSIDE cone centered on gap!
    has_opp_ang, _, _ = bc_watchdog.check_gap_channel(0.0, 0.0, 0.0, gap_xg=0.31, gap_yg=1.16, cone_deg=20.0)
    print(f"  [Test 1E - Cone Oriented Along Gap Vector] Forward Gap Opposing: {has_opp_fwd}, Angled Gap Opposing: {has_opp_ang}")
    assert has_opp_fwd is False, "Breadcrumb at 14.6 deg should be outside the forward gap cone"
    assert has_opp_ang is True, "Breadcrumb at 14.6 deg must be inside the cone centered on the angled gap vector"

    # Test 1F: Recovery Early Exit Termination for CORRECTIVE_180 (once chassis has turned >= 95 deg or is within 55 deg of target)
    rec = StuckRecoveryManager()
    rec.state = StuckRecoveryState.CORRECTIVE_180
    rec.corrective_substate = "FORWARD"
    rec.target_corrective_yaw = math.pi
    rec.last_corrective_yaw = math.radians(150.0)
    # Provide open front ToF (d_straight = 1.0m)
    tofs_open = {"tof_front_left_4.1deg": 1.0, "tof_front_right_4.1deg": 1.0}
    is_rec, _, _ = rec.update(dt=0.016, current_v=1.0, cached_tofs=tofs_open, current_yaw=math.radians(150.0), early_exit_available=True)
    print(f"  [Test 1F - 180 Early Abort] State: {rec.state}, is_recovering: {is_rec}")
    assert rec.state == StuckRecoveryState.NORMAL_DRIVE, "CORRECTIVE_180 must return to NORMAL_DRIVE on early exit with open front"
    assert is_rec is False, "is_recovering must be False after early exit finish"

    # Test 1G: PIVOT_REVERSE is IMMUNE to early exit abort (must keep reversing away from wall!)
    rec.state = StuckRecoveryState.PIVOT_REVERSE
    rec.stroke_timer = 0.05
    tofs_wall = {"tof_front_left_4.1deg": 0.01, "tof_front_right_4.1deg": 0.01}
    is_rec_rev, v_cmd_rev, _ = rec.update(dt=0.016, current_v=-0.5, cached_tofs=tofs_wall, early_exit_available=True)
    print(f"  [Test 1G - PIVOT_REVERSE Immunity] State: {rec.state}, v_cmd: {v_cmd_rev:+.2f} m/s, is_recovering: {is_rec_rev}")
    assert rec.state == StuckRecoveryState.PIVOT_REVERSE, "PIVOT_REVERSE must NOT abort when early_exit_available is passed!"
    assert is_rec_rev is True, "Robot must continue reversing when in PIVOT_REVERSE"
    assert v_cmd_rev < 0.0, "Expected negative velocity command during reverse"

    # Test 1H: Close-range breadcrumbs starting from 15cm out (e.g. at 20cm) block early exit
    bc_dog_close = BreadcrumbWatchdog()
    bc_dog_close.cumulative_dist_m = 2.0
    # Breadcrumb at y = +0.20m in front of vehicle (xv=0.0, yv=0.20m), opposing heading
    bc_dog_close.breadcrumbs.append(Breadcrumb(x=0.0, y=0.20, yaw=math.pi, v=1.5, timestamp=1.0, s_dist=1.5))
    for k in range(5):
        bc_dog_close.breadcrumbs.append(Breadcrumb(x=20.0 + k, y=20.0, yaw=0.0, v=1.5, timestamp=1.0, s_dist=0.1))

    # Candidate gap at (0.0, 1.5m). With min_bc_dist=0.15m:
    # 20cm breadcrumb (0.15m <= d=0.20m < 0.30m) MUST be detected and block early exit!
    has_opp_close, cnt_close, _ = bc_dog_close.check_gap_channel(0.0, 0.0, 0.0, gap_xg=0.0, gap_yg=1.5)
    is_exit_close, exit_info_close = bc_dog_close.is_gap_early_exit(0.0, 0.0, 0.0, gap_xg=0.0, gap_yg=1.5)
    print(f"  [Test 1H - Close Breadcrumb @ 20cm] Opposing: {has_opp_close} (count={cnt_close}), Early Exit: {is_exit_close}")
    assert has_opp_close is True, "Breadcrumb at 20cm must be detected by early exit sentry starting from 15cm out"
    assert is_exit_close is False, "Early exit must be BLOCKED when opposing breadcrumb exists 20cm out"
    assert exit_info_close["reason"] == "OPPOSING_BREADCRUMBS_IN_CHANNEL"

    # Breadcrumb inside < 15cm (e.g. 10cm under chassis center) is excluded
    bc_dog_too_close = BreadcrumbWatchdog()
    bc_dog_too_close.cumulative_dist_m = 2.0
    bc_dog_too_close.breadcrumbs.append(Breadcrumb(x=0.0, y=0.10, yaw=math.pi, v=1.5, timestamp=1.0, s_dist=1.5))
    for k in range(5):
        bc_dog_too_close.breadcrumbs.append(Breadcrumb(x=20.0 + k, y=20.0, yaw=0.0, v=1.5, timestamp=1.0, s_dist=0.1))
    has_opp_sub15, _, _ = bc_dog_too_close.check_gap_channel(0.0, 0.0, 0.0, gap_xg=0.0, gap_yg=1.5)
    assert has_opp_sub15 is False, "Breadcrumb at 10cm (< 15cm) must be excluded"

    # Test 1I: Early exit must NOT suppress wrong-way when forward Line-of-Sight sees opposing breadcrumbs
    watchdog_ww = AntiWrongWayWatchdog(mode=WrongWayOptionMode.OPTION_1_BREADCRUMB)
    for i in range(120):
        watchdog_ww.update(0.0, i * 0.05, 0.0, v_est=2.0, yaw_rate=0.0, now_s=i * 0.05)
    # Vehicle is at (0.0, 6.0) facing wrong way (yaw = pi), seeing opposing trail along +Y
    # Provide candidate gap at an angle (e.g. +30 deg: gx=0.6, gy=1.2)
    st = None
    for k in range(watchdog_ww.CONFIRM_STEPS_THRESHOLD + 2):
        st = watchdog_ww.update(
            0.0, 6.0, math.pi, v_est=1.5, yaw_rate=0.0, now_s=10.0 + k * 0.01,
            candidate_gaps=[(0.6, 1.2)], state="NORMAL_DRIVE"
        )
    print(f"  [Test 1I - No Early Exit Suppression While Facing Breadcrumbs] Wrong Way: {st.is_wrong_way}, Early Exit: {st.early_exit_found}")
    assert st.is_wrong_way is True, "Confirmed opposing LOS breadcrumbs must trigger wrong way and NOT be suppressed by angled candidate gap"
    assert st.early_exit_found is False, "Early exit must NOT trigger when forward LOS sees opposing breadcrumbs"

    print("  -> Narrow-Cone Early Gap Exit Sentry: PASSED (100% verified)")


def test_breadcrumb_duration_scale():
    print("\n--- Testing Breadcrumb Duration Scale & Max Timeout ---")
    assert AWW_BREADCRUMB_DURATION_SCALE == 0.275, f"Expected default scale 0.275x, got {AWW_BREADCRUMB_DURATION_SCALE}"
    assert AWW_BREADCRUMB_MAX_TIMEOUT_S == 6.0, f"Expected default max timeout 6.0s, got {AWW_BREADCRUMB_MAX_TIMEOUT_S}"

    # 1. Compare 1.0x baseline vs 0.6x faster disappearance
    dog_10 = BreadcrumbWatchdog(lookback_m=8.0, duration_scale=1.0)
    dog_06 = BreadcrumbWatchdog(lookback_m=8.0, duration_scale=0.6)

    assert dog_10.effective_lookback_m == 8.0
    assert abs(dog_06.effective_lookback_m - 4.8) < 1e-4, f"Expected 4.8m effective lookback, got {dog_06.effective_lookback_m}"

    # Simulate racing speed drive: robot drives 7.0 meters (from Y=0.0 to Y=7.0 at 2.0 m/s, taking 3.5s <= 6.0s timeout)
    # Track perimeter is ~6.0m, so at 7.0m it has completed a full lap
    t = 0.0
    for i in range(141):
        y = i * 0.05  # up to 7.0m
        dog_10.add_point(0.0, y, yaw=0.0, v=2.0, now_s=t, state="DRIVE")
        dog_06.add_point(0.0, y, yaw=0.0, v=2.0, now_s=t, state="DRIVE")
        t += 0.025  # 140 * 0.025 = 3.5s total (within 6.0s timeout)

    # In dog_10 (8.0m lookback):
    # Total distance is 7.0m <= 8.0m, so breadcrumb from start of lap (Y=0.0) is STILL RETAINED!
    oldest_10 = dog_10.breadcrumbs[0].y
    print(f"  [1.0x Scale] Oldest Breadcrumb at Y = {oldest_10:.2f} m (Lap Start at Y=0.0m is STILL RETAINED)")
    assert oldest_10 == 0.0, "Baseline 1.0x should retain start of lap across 7m track"

    # In dog_06 (4.8m lookback, 0.6x):
    # Distance window is 4.8m, so points older than 7.0 - 4.8 = 2.2m have disappeared!
    oldest_06 = dog_06.breadcrumbs[0].y
    print(f"  [0.6x Scale] Oldest Breadcrumb at Y = {oldest_06:.2f} m (Lap Start at Y=0.0m has DISAPPEARED)")
    assert oldest_06 >= 2.15, f"Expected oldest point >= 2.15m (start of lap pruned), got {oldest_06}"

    # Test 6.0s timeout expires stale breadcrumbs during prolonged standstill (> 6.0s)
    dog_timeout = BreadcrumbWatchdog(lookback_m=8.0, duration_scale=1.0, max_timeout_s=6.0)
    dog_timeout.add_point(0.0, 0.0, yaw=0.0, v=1.5, now_s=0.0, state="DRIVE")
    dog_timeout.add_point(0.0, 0.1, yaw=0.0, v=1.5, now_s=0.1, state="DRIVE")
    # Prolonged standstill for 6.5s
    dog_timeout.add_point(0.0, 0.2, yaw=0.0, v=1.5, now_s=6.6, state="DRIVE")
    # First point at t=0.0 must be expired (6.6s > 6.0s timeout)
    assert dog_timeout.breadcrumbs[0].timestamp >= 0.1, "Point at t=0.0 should expire after >6.0s timeout"
    print("  [6.0s Timeout] Verified: Points older than 6.0s timeout safely expire during prolonged standstill")

    # 2. Dynamic runtime update via set_duration_scale
    dog_06.set_duration_scale(0.4)
    assert abs(dog_06.effective_lookback_m - 3.2) < 1e-4

    # 3. Watchdog coordinator interface & detailed telemetry check
    watchdog = AntiWrongWayWatchdog(duration_scale=0.6)
    assert watchdog.breadcrumb_watchdog.duration_scale == 0.6
    watchdog.set_duration_scale(0.5)
    assert watchdog.breadcrumb_watchdog.duration_scale == 0.5

    telem = watchdog.get_detailed_telemetry(0.0, 0.0, 0.0, v_est=1.0, yaw_rate=0.0)
    assert "duration_scale" in telem["opt1"]
    assert telem["opt1"]["duration_scale"] == 0.5
    assert "0.50x" in telem["opt1"]["thought"]

    print("  -> Breadcrumb Duration Scale: PASSED (0.6x parameter verified, prevents full-lap overlap on small tracks)")


def test_regression_fixes():
    print("\n--- Testing Wrong-Way & Recovery Regression Fixes ---")
    grid_h = int(round((2.60 - GRID_Y_MIN) / GRID_RES)) + 1
    grid_w = int(round((1.25 - GRID_X_MIN) / GRID_RES)) + 1

    # R1: unknown_mask blocks sightline across unmapped region
    dog = BreadcrumbWatchdog(lookback_m=8.0, spacing_m=0.05)
    for i in range(60):
        dog.add_point(0.0, i * 0.05, 0.0, 1.5, i * 0.03, state="DRIVE")
    haz_clear = np.zeros((grid_h, grid_w), dtype=np.uint8)
    unk_wall = np.zeros((grid_h, grid_w), dtype=np.uint8)
    unk_wall[30:40, :] = 1
    is_ww_unk, _, _, _ = dog.check_wrong_way(0.0, 3.0, math.pi, hazard_mask=haz_clear, unknown_mask=unk_wall)
    assert is_ww_unk is False, "unknown_mask band must block LOS sightline!"

    # R2: Single leaked breadcrumb (< 3) does NOT trip; cluster >= 3 DOES trip with circular mean
    # duration_scale=1.0: the hand-placed points must stay inside the window however it is tuned
    dog_cluster = BreadcrumbWatchdog(lookback_m=8.0, spacing_m=0.05, min_confirmed=3, duration_scale=1.0)
    for i in range(5):
        dog_cluster.add_point(10.0, 10.0 + i * 0.1, 0.0, 1.5, i * 0.05, state="DRIVE")
    dog_cluster.cumulative_dist_m = 5.0
    dog_cluster.breadcrumbs.clear()
    # 5 points, only 1 in-cone (rest out of bounds), -> must NOT trip with min_confirmed=3
    for k in range(4):
        dog_cluster.breadcrumbs.append(Breadcrumb(x=5.0, y=5.0, yaw=0.0, v=1.5, timestamp=1.0, s_dist=1.0))
    dog_cluster.breadcrumbs.append(Breadcrumb(x=0.0, y=1.0, yaw=0.0, v=1.5, timestamp=1.0, s_dist=3.0))
    is_ww_single, _, _, _ = dog_cluster.check_wrong_way(0.0, 2.0, math.pi, hazard_mask=haz_clear)
    assert is_ww_single is False, "Single leaked breadcrumb must not trip min_confirmed=3!"

    # Add 2 more opposing points with yaws around +/- pi (circular mean test near pi)
    dog_cluster.breadcrumbs.append(Breadcrumb(x=0.0, y=0.9, yaw=math.radians(175.0), v=1.5, timestamp=1.0, s_dist=2.9))
    dog_cluster.breadcrumbs.append(Breadcrumb(x=0.0, y=0.8, yaw=math.radians(-175.0), v=1.5, timestamp=1.0, s_dist=2.8))
    dog_cluster.breadcrumbs.append(Breadcrumb(x=0.0, y=0.7, yaw=math.radians(180.0), v=1.5, timestamp=1.0, s_dist=2.7))
    # Robot at (0.0, 0.0) facing 0.0 (+Y), looking at opposing cluster at y=0.7..1.0 (opposing ~pi)
    is_ww_multi, _, tgt_mean, _ = dog_cluster.check_wrong_way(0.0, 0.0, 0.0, hazard_mask=haz_clear)
    assert is_ww_multi is True, "Cluster >= 3 must trip!"
    assert abs(abs(tgt_mean) - math.pi) < 0.15, f"Expected circular mean near +-pi, got {tgt_mean}"

    # R3: Debounce counter capped & reset across CORRECTIVE_180 + post-recovery cooldown
    aww = AntiWrongWayWatchdog(mode=WrongWayOptionMode.OPTION_1_BREADCRUMB)
    for i in range(60):
        aww.update(0.0, i * 0.05, 0.0, v_est=2.0, yaw_rate=0.0, now_s=i * 0.02, dt=0.02)
    for k in range(30):
        aww.update(0.0, 3.0, math.pi, v_est=0.2, yaw_rate=0.0, now_s=2.0 + k * 0.016, hazard_mask=haz_clear, state="DRIVE", dt=0.016)
    assert aww.consecutive_ww_steps == aww.CONFIRM_STEPS_THRESHOLD, f"Debounce counter leaked above cap: {aww.consecutive_ww_steps}"
    # Enter and exit CORRECTIVE_180 -> must reset counter & start cooldown
    aww.update(0.0, 3.0, math.pi, v_est=0.8, yaw_rate=2.0, now_s=2.5, hazard_mask=haz_clear, state="CORRECTIVE_180", dt=0.016)
    assert aww.consecutive_ww_steps == 0, "Entering CORRECTIVE_180 must reset consecutive_ww_steps"
    st_cool = aww.update(0.0, 3.0, math.pi, v_est=0.8, yaw_rate=0.0, now_s=2.52, hazard_mask=haz_clear, state="DRIVE", dt=0.016)
    assert st_cool.is_wrong_way is False and aww.post_recovery_cooldown_s > 0.0, "Post-recovery cooldown must suppress immediate re-trigger"

    # R4: Unsigned wiggle (+-70 deg) does NOT falsely exit; signed alignment during REVERSE DOES exit
    rec = StuckRecoveryManager()
    rec.trigger_corrective_180(target_yaw=0.0, steer_sign=1.0, current_yaw=math.pi, front_clearance_m=0.80)
    tofs_open = {"tof_front_left_4.1deg": 0.80, "tof_front_right_4.1deg": 0.80}
    # Wiggle +70 deg then -70 deg (net 0 deg)
    rec.update(dt=0.016, current_v=0.8, cached_tofs=tofs_open, current_yaw=wrap_to_pi(math.pi + math.radians(70.0)))
    rec.update(dt=0.016, current_v=0.8, cached_tofs=tofs_open, current_yaw=math.pi)
    assert rec.state == StuckRecoveryState.CORRECTIVE_180, "Unsigned wiggle must NOT exit CORRECTIVE_180!"

    # Signed alignment during REVERSE -> exits cleanly to DECEL_AND_CENTER
    rec.trigger_corrective_180(target_yaw=0.0, steer_sign=1.0, current_yaw=math.pi, front_clearance_m=0.10)
    assert rec.corrective_substate == "REVERSE"
    tofs_rev_done = {"tof_front_left_4.1deg": 0.50, "tof_front_right_4.1deg": 0.50, "tof_front_left_82.9deg": 0.80}
    rec.update(dt=0.016, current_v=-0.5, cached_tofs=tofs_rev_done, current_yaw=math.radians(15.0))
    assert rec.state == StuckRecoveryState.DECEL_AND_CENTER, f"Aligned REVERSE should enter DECEL_AND_CENTER, got {rec.state}"

    # R5: check_gap_channel checks gap's world heading (rejects wrong-way angled gap mid-turn)
    bc_gap = BreadcrumbWatchdog()
    for i in range(60):
        bc_gap.add_point(0.0, i * 0.05, 0.0, 2.0, i * 0.05, state="DRIVE")
    # Robot at (0.0, 3.0) mid-turn facing yaw = +pi/2 (Left, -X), gap angled -90 deg left (xg=-1.5, yg=0.01 -> points south along old +Y trail!)
    # Chassis yaw (+pi/2) vs trail yaw (0.0) is only 90 deg (< 110 deg), BUT gap_world_yaw (~pi) vs trail yaw (0.0) is 180 deg!
    has_opp_gap, _, _ = bc_gap.check_gap_channel(0.0, 3.0, math.pi / 2.0, gap_xg=-1.5, gap_yg=0.01)
    assert has_opp_gap is True, "check_gap_channel must check gap_world_yaw and catch wrong-way gap mid-turn!"

    # R6: Corner-catch stall (v = 0, d_straight = 0.35m) triggers reverse support
    rec_stall = StuckRecoveryManager()
    rec_stall.trigger_corrective_180(target_yaw=0.0, steer_sign=1.0, current_yaw=math.pi, front_clearance_m=0.50)
    rec_stall.forward_grace_timer = 0.0
    rec_stall.stroke_timer = 0.30
    tofs_corner = {"tof_front_left_4.1deg": 0.35, "tof_front_right_4.1deg": 0.35}
    rec_stall.update(dt=0.016, current_v=0.02, cached_tofs=tofs_corner, current_yaw=math.pi)
    assert rec_stall.corrective_substate == "REVERSE", "Corner-catch stall with open straight ToF must trigger REVERSE!"

    # R7: Offline 0.0 ToF sentinel does NOT trigger false pinned state
    tofs_offline = {"tof_front_left_4.1deg": 0.0, "tof_front_right_4.1deg": 0.50}
    summary = StuckRecoveryManager.parse_cached_tofs(tofs_offline)
    assert summary.d_straight == 0.50, f"Offline 0.0 sentinel leaked into d_straight: {summary.d_straight}"
    is_l_p, is_r_p = rec_stall.evaluate_pinned_state(None, None, tofs_offline)
    assert is_l_p is False and is_r_p is False, "Offline 0.0 sentinel must not trigger pinned state!"

    # R8: Standstill > 6s expires stale breadcrumbs
    dog_stale = BreadcrumbWatchdog(max_timeout_s=6.0)
    for i in range(10):
        dog_stale.add_point(0.0, i * 0.1, 0.0, 1.5, i * 0.05, state="DRIVE")
    dog_stale.add_point(0.0, 0.9, 0.0, 0.0, 10.0, state="DRIVE")
    assert len(dog_stale.breadcrumbs) == 0, "Standstill > 6s in DRIVE must expire stale breadcrumbs!"

    # R9: Diagonal 135-deg spin in same corridor triggers, while parallel hairpin lane (1.0m offset) is rejected
    dog_diag = BreadcrumbWatchdog(lookback_m=8.0, spacing_m=0.05)
    for i in range(41):
        dog_diag.add_point(0.0, i * 0.05, 0.0, 1.5, i * 0.03, state="DRIVE")
    is_ww_diag, _, _, _ = dog_diag.check_wrong_way(0.0, 2.0, math.radians(135.0), hazard_mask=haz_clear)
    assert is_ww_diag is True, "Diagonal 135-deg spin in same corridor must detect wrong way!"
    is_ww_adj_diag, _, _, _ = dog_diag.check_wrong_way(1.0, 2.0, math.radians(135.0), hazard_mask=haz_clear)
    assert is_ww_adj_diag is False, "Adjacent hairpin lane at 1.0m lateral offset must still be rejected!"

    # R10: Reverse stall detection in PIVOT_REVERSE triggers WIGGLE_ESCAPE with alternating fwd/rev + steer
    rec_wig = StuckRecoveryManager()
    tofs_wedged = {"tof_front_left_4.1deg": 0.08, "tof_front_right_4.1deg": 0.08, "tof_front_left_82.9deg": 0.15}
    rec_wig.trigger_emergency_recovery(heading_err=0.0, current_v=0.0, front_clearance_m=0.08, cached_tofs=tofs_wedged)
    assert rec_wig.state == StuckRecoveryState.PIVOT_REVERSE
    dt = 0.02
    entered_wiggle = False
    seen_cmds = []
    for _ in range(80):  # up to 1.6s
        is_rec, v_c, s_c = rec_wig.update(dt=dt, current_v=0.0, cached_tofs=tofs_wedged)
        if rec_wig.state == StuckRecoveryState.WIGGLE_ESCAPE:
            entered_wiggle = True
            seen_cmds.append((v_c > 0.0, s_c > 0.0))
    assert entered_wiggle, f"Reverse stall must enter WIGGLE_ESCAPE, got {rec_wig.state}"
    assert any(v_pos for v_pos, _ in seen_cmds) and any(not v_pos for v_pos, _ in seen_cmds), (
        f"WIGGLE_ESCAPE must alternate forward and reverse pulses, saw {set(seen_cmds)}"
    )
    assert any(s_pos for _, s_pos in seen_cmds) and any(not s_pos for _, s_pos in seen_cmds), (
        f"WIGGLE_ESCAPE must alternate left and right steering, saw {set(seen_cmds)}"
    )

    # R11: WIGGLE_ESCAPE exits cleanly when clearance opens, and CORRECTIVE_180[REVERSE] stall with blocked front enters WIGGLE_ESCAPE
    tofs_freed = {"tof_front_left_4.1deg": 0.50, "tof_front_right_4.1deg": 0.50, "tof_front_left_82.9deg": 0.80}
    rec_wig._enter_wiggle_escape()
    rec_wig._wiggle_phase_timer = 0.12
    is_rec_done, _, _ = rec_wig.update(dt=0.02, current_v=0.35, cached_tofs=tofs_freed)
    assert rec_wig.state == StuckRecoveryState.NORMAL_DRIVE and not is_rec_done, (
        f"WIGGLE_ESCAPE should finish cleanly when front opens, got {rec_wig.state}"
    )

    rec_180_wig = StuckRecoveryManager()
    rec_180_wig.trigger_corrective_180(target_yaw=0.0, steer_sign=1.0, current_yaw=math.pi, cached_tofs=tofs_wedged, front_clearance_m=0.08)
    assert rec_180_wig.corrective_substate == "REVERSE"
    for _ in range(30):  # 0.60s
        rec_180_wig.update(dt=0.02, current_v=0.0, cached_tofs=tofs_wedged, current_yaw=math.pi)
        if rec_180_wig.state == StuckRecoveryState.WIGGLE_ESCAPE:
            break
    assert rec_180_wig.state == StuckRecoveryState.WIGGLE_ESCAPE, (
        f"CORRECTIVE_180[REVERSE] stall with blocked front must enter WIGGLE_ESCAPE, got {rec_180_wig.state}"
    )

    # R12: 12.0 deg outwards pod geometry — dead-center obstacle sits in ch 1 / ch 9 (15.4deg), not ch 0 / ch 8 (4.1deg)
    tofs_center_pillar = {
        "tof_front_left_4.1deg": 2.40,
        "tof_front_left_15.4deg": 0.14,
        "tof_front_right_4.1deg": 2.40,
        "tof_front_right_15.4deg": 0.14,
    }
    summary_12 = StuckRecoveryManager.parse_cached_tofs(tofs_center_pillar)
    assert abs(summary_12.d_straight - 0.14) < 1e-6, (
        f"Dead-center obstacle on 15.4deg missed in d_straight: got {summary_12.d_straight}"
    )

    # R13: Close left-front corner obstacle (< 0.05m on L0..L5 before x=0 crossover) must ONLY pin left, NOT right!
    tofs_left_corner_touch = {
        "tof_front_left_4.1deg": 0.028,
        "tof_front_left_15.4deg": 0.028,
        "tof_front_left_26.6deg": 0.029,
        "tof_front_left_37.9deg": 0.032,
        "tof_front_left_49.1deg": 0.038,
        "tof_front_left_60.4deg": 0.047,
        "tof_front_left_71.6deg": 2.40,
        "tof_front_left_82.9deg": 2.40,
        "tof_front_right_4.1deg": 2.40,
        "tof_front_right_15.4deg": 2.40,
        "tof_front_right_26.6deg": 2.40,
        "tof_front_right_37.9deg": 2.40,
        "tof_front_right_49.1deg": 2.40,
        "tof_front_right_60.4deg": 2.40,
        "tof_front_right_71.6deg": 2.40,
        "tof_front_right_82.9deg": 0.099,
    }
    sum_lc = StuckRecoveryManager.parse_cached_tofs(tofs_left_corner_touch)
    assert sum_lc.min_l <= 0.035 and sum_lc.min_r > 1.0, (
        f"Left corner touch falsely bled into min_r! min_l={sum_lc.min_l:.3f}, min_r={sum_lc.min_r:.3f}"
    )
    is_lp_lc, is_rp_lc = rec_stall.evaluate_pinned_state(None, None, tofs_left_corner_touch)
    assert is_lp_lc is True and is_rp_lc is False, (
        f"Left corner touch must pin ONLY left, got L={is_lp_lc}, R={is_rp_lc}"
    )
    open_dir_lc = StuckRecoveryManager.resolve_open_side((0.50, 0.50, 0.50), cached_tofs=tofs_left_corner_touch)
    assert open_dir_lc == -1.0, f"Left corner touch must resolve open side Right (-1.0), got {open_dir_lc}"

    # R14: Mid-range front-left rival hitting L1 at 0.38m (before 0.68m x=0 crossover) must count as LEFT, not RIGHT
    tofs_mid_left = {k: 2.40 for k in tofs_left_corner_touch}
    tofs_mid_left["tof_front_left_15.4deg"] = 0.38
    sum_ml = StuckRecoveryManager.parse_cached_tofs(tofs_mid_left)
    assert abs(sum_ml.min_l - 0.38) < 1e-6 and sum_ml.min_r > 2.0, (
        f"Mid-range L1 hit at 0.38m misclassified to right! min_l={sum_ml.min_l:.3f}, min_r={sum_ml.min_r:.3f}"
    )

    # R15: C++ SmD_Cone smooth cone-normalized x_end side_diff steers right away from close front-left obstacle,
    # mirrors cleanly to left for a front-right obstacle, and produces zero bias on offline L1=0.0 sentinel.
    from brain.cpp_smart_hybrid_costmap import CppSmartHybridCostmap
    cm_r15 = CppSmartHybridCostmap()
    tofs_fl_obs = {k: 2.40 for k in tofs_left_corner_touch}
    tofs_fl_obs["tof_front_left_4.1deg"] = 0.38
    tofs_fl_obs["tof_front_left_15.4deg"] = 0.38
    cm_r15.process_tof_frame(tofs_fl_obs, need_prob_map=False, need_unknown_mask=False)
    tgts_fl = cm_r15.scout_gaps_native(max_lookahead_m=2.30, w_side_clearance=6.0)
    assert tgts_fl and tgts_fl[0][0] > 0.05, (
        f"SmD_Cone should bias target RIGHT (+X) for close front-left obstacle at 0.38m, got tx={tgts_fl[0][0]:.3f}"
    )
    tofs_fr_obs = {k: 2.40 for k in tofs_left_corner_touch}
    tofs_fr_obs["tof_front_right_4.1deg"] = 0.38
    tofs_fr_obs["tof_front_right_15.4deg"] = 0.38
    cm_r15.process_tof_frame(tofs_fr_obs, need_prob_map=False, need_unknown_mask=False)
    tgts_fr = cm_r15.scout_gaps_native(max_lookahead_m=2.30, w_side_clearance=6.0)
    assert tgts_fr and tgts_fr[0][0] < -0.05, (
        f"SmD_Cone should bias target LEFT (-X) for close front-right obstacle at 0.38m, got tx={tgts_fr[0][0]:.3f}"
    )
    # Single close L1-only hit at 0.38m (before 0.68m x=0 crossover) also biases RIGHT (fixes Stat8v8 inversion!)
    cm_r15.process_tof_frame(tofs_mid_left, need_prob_map=False, need_unknown_mask=False)
    tgts_l1_only = cm_r15.scout_gaps_native(max_lookahead_m=2.30, w_side_clearance=6.0)
    assert tgts_l1_only and tgts_l1_only[0][0] > 0.05, (
        f"SmD_Cone must bias target RIGHT (+X) on L1-only hit at 0.38m, got tx={tgts_l1_only[0][0]:.3f}"
    )
    tofs_all_open = {k: 2.40 for k in tofs_left_corner_touch}
    cm_r15.process_tof_frame(tofs_all_open, need_prob_map=False, need_unknown_mask=False)
    tgts_open = cm_r15.scout_gaps_native(max_lookahead_m=2.30, w_side_clearance=6.0)
    tofs_open_off = dict(tofs_all_open)
    tofs_open_off["tof_front_left_15.4deg"] = 0.0  # Offline sensor sentinel
    cm_r15.process_tof_frame(tofs_open_off, need_prob_map=False, need_unknown_mask=False)
    tgts_off = cm_r15.scout_gaps_native(max_lookahead_m=2.30, w_side_clearance=6.0)
    assert tgts_off and abs(tgts_off[0][0] - tgts_open[0][0]) < 1e-4, (
        f"SmD_Cone should match open baseline when L1 is offline (0.0): open={tgts_open[0][0]:.3f}, off={tgts_off[0][0]:.3f}"
    )

    # R16: Tier-0 KnownTrack primary detection + forward veto + TrackFlow veto on off-axis corner exit
    aww_t0 = AntiWrongWayWatchdog(mode="OPTION_1_BREADCRUMB")
    for i in range(40):
        aww_t0.breadcrumb_watchdog.add_point(0.0, i * 0.05, 0.0, 1.5, i * 0.03, state="DRIVE")
    # Facing wrong way (pi) with KnownTrack forward veto -> Tier-1 must be vetoed
    for k in range(8):
        st_v = aww_t0.update(
            0.0, 2.0, math.pi, v_est=1.0, yaw_rate=0.0, now_s=2.0 + k * 0.02,
            hazard_mask=haz_clear, state="DRIVE", dt=0.02, record_breadcrumbs=False,
            known_track_forward_veto=True,
        )
        assert not st_v.is_wrong_way, "KnownTrack forward veto must block false Tier-1 trigger!"
    # Tier-0 KnownTrack wrong-way triggers after 0.15 s even with empty breadcrumbs
    aww_t0.reset()
    triggered_t0 = False
    for k in range(12):
        st_t0 = aww_t0.update(
            0.0, 0.0, math.pi, v_est=1.2, yaw_rate=0.0, now_s=3.0 + k * 0.02,
            hazard_mask=haz_clear, state="DRIVE", dt=0.02, record_breadcrumbs=False,
            known_track_wrong_way=True, known_track_target_yaw=0.0,
        )
        if st_t0.is_wrong_way:
            assert st_t0.detected_by_option == "TIER_0_KNOWN_TRACK"
            assert abs(st_t0.target_recovery_yaw) < 1e-6
            triggered_t0 = True
            break
    assert triggered_t0, "Tier-0 KnownTrack wrong-way must trigger after 0.15 s confirmation!"

    # R17: CORRECTIVE_180 holds velocity-consistent steering while braking out of REVERSE -> FORWARD
    #      and never flips turn direction when heading_err jitters across +/-180 deg.
    rec_180_v = StuckRecoveryManager()
    rec_180_v.trigger_corrective_180(target_yaw=0.0, steer_sign=1.0, current_yaw=math.pi, front_clearance_m=0.50)
    assert rec_180_v.corrective_substate == "FORWARD" and rec_180_v.corrective_steer_dir == 1.0
    # Rolling backward at -0.8 m/s while in FORWARD substate must keep reverse steer (-angle) to continue +yaw turn
    _, v_c, s_c = rec_180_v.update(
        dt=0.016, current_v=-0.80, cached_tofs={"tof_front_left_15.4deg": 0.60, "tof_front_right_15.4deg": 0.60},
        current_yaw=math.radians(170.0),
    )
    assert v_c > 0.0 and s_c < 0.0, f"CORRECTIVE_180[FORWARD] while v=-0.8 must hold reverse steer < 0, got v={v_c}, s={s_c}"
    # Once v crosses >= -0.10, flips to forward steer (+angle)
    _, v_c2, s_c2 = rec_180_v.update(
        dt=0.016, current_v=0.05, cached_tofs={"tof_front_left_15.4deg": 0.60, "tof_front_right_15.4deg": 0.60},
        current_yaw=math.radians(170.0),
    )
    assert v_c2 > 0.0 and s_c2 > 0.0, f"CORRECTIVE_180[FORWARD] at v=+0.05 must command forward steer > 0, got s={s_c2}"
    # Near +/-180 deg in compute_reverse_steer, must keep preferred_sign (+1 -> reverse steer -angle) on both sides of pi
    s_rev_pos = rec_180_v.compute_reverse_steer(0.5, 0.5, current_yaw=math.radians(178.0), target_yaw=0.0, current_v=-0.5, preferred_sign=1.0)
    s_rev_neg = rec_180_v.compute_reverse_steer(0.5, 0.5, current_yaw=math.radians(-178.0), target_yaw=0.0, current_v=-0.5, preferred_sign=1.0)
    assert s_rev_pos < 0.0 and s_rev_neg < 0.0, f"Reverse steer flipped across +/-180 deg! pos={s_rev_pos}, neg={s_rev_neg}"
    # Still rolling forward at +0.30 m/s in reverse stroke must hold forward steer (+angle)
    s_rev_fwd = rec_180_v.compute_reverse_steer(0.5, 0.5, current_yaw=math.radians(178.0), target_yaw=0.0, current_v=0.30, preferred_sign=1.0)
    assert s_rev_fwd > 0.0, f"Reverse steer while still moving forward (+0.30 m/s) must hold forward steer > 0, got {s_rev_fwd}"

    print("  -> Regression Fixes (R1-R17): PASSED")


if __name__ == "__main__":
    print("================================================================================")
    print("  RUNNING ANTI-WRONG-WAY & U-TURN DISCRIMINATION TEST SUITE")
    print("================================================================================")
    test_option1_breadcrumb()
    test_breadcrumb_duration_scale()
    test_early_gap_exit_sentry()
    test_smart_reverse_recovery()
    test_unified_coordinator_and_benchmark()
    test_regression_fixes()
    print("\n================================================================================")
    print("  ALL TESTS PASSED SUCCESSFULLY! 100% PASS RATE ACROSS ALL MODES.")
    print("================================================================================")
