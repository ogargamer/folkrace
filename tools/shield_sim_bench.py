#!/usr/bin/env python3
"""
================================================================================
  OFFLINE 2D SYNTHETIC SHIELD TEST BENCH & DIAGNOSTIC SUITE
================================================================================
  Exercises the native C++ Curvilinear SL-MPC Emergency Shield (and Python
  dual-solver arbitration) against surgical geometric scenarios:
    - False-positive tests (open straight, clean corner unwind, parallel wall graze)
    - False-negative tests (center pillar with both sides open, close dead-end,
      high-speed late corner, low-speed crawl into obstacle)
    - Geometry & kinematics tests (inner-corner clip trap, narrow corridor
      moderate-steer gap, left/right wall evasion, closed-loop 2D survival)
    - Dual-solver arbitration (shield-free challenger vs shield-triggered primary)
    - Microsecond latency benchmark
================================================================================
"""

import argparse
import math
import os
import sys
import time
from typing import Any, Callable, Dict, List, Optional, Tuple
import numpy as np

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if REPO_ROOT not in sys.path:
    sys.path.insert(0, REPO_ROOT)

from brain.planner_sl_mpc import CurvilinearSLMPC
from brain.planner_config import (
    GRID_X_MIN,
    GRID_X_MAX,
    GRID_Y_MIN,
    GRID_Y_MAX,
    R_INFLATION_M,
    MAX_STEERING_RAD,
    WHEELBASE,
    GRAVITY_G,
    load_best_genome_genes,
)


class SyntheticCostmap:
    """Exact analytic 2D inflated costmap implementing probe_path(xs, ys) for C++ SL-MPC."""

    def __init__(
        self,
        r_infl: float = R_INFLATION_M,
        x_min: float = GRID_X_MIN,
        x_max: float = GRID_X_MAX,
        y_min: float = GRID_Y_MIN,
        y_max: float = GRID_Y_MAX,
    ):
        self.r_infl = float(r_infl)
        self.x_min = float(x_min)
        self.x_max = float(x_max)
        self.y_min = float(y_min)
        self.y_max = float(y_max)
        self.rects: List[Tuple[float, float, float, float]] = []  # (x0, y0, x1, y1) uninflated
        self.circles: List[Tuple[float, float, float]] = []       # (cx, cy, radius) uninflated

    def add_rect(self, x0: float, y0: float, x1: float, y1: float) -> "SyntheticCostmap":
        self.rects.append((min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1)))
        return self

    def add_circle(self, cx: float, cy: float, radius: float) -> "SyntheticCostmap":
        self.circles.append((float(cx), float(cy), float(radius)))
        return self

    def add_corridor_walls(self, left_x: float = -0.50, right_x: float = 0.50, y_max: float = 2.60) -> "SyntheticCostmap":
        self.add_rect(-2.0, -0.5, left_x, y_max)
        self.add_rect(right_x, -0.5, 2.0, y_max)
        return self

    def is_point_free(self, x: float, y: float, inflated: bool = True) -> bool:
        if x < self.x_min or x > self.x_max or y < self.y_min or y > self.y_max:
            return False
        r = self.r_infl if inflated else 0.0
        for x0, y0, x1, y1 in self.rects:
            # Distance from point to AABB
            dx = max(x0 - x, 0.0, x - x1)
            dy = max(y0 - y, 0.0, y - y1)
            if (dx * dx + dy * dy) <= (r * r):
                return False
        for cx, cy, rad in self.circles:
            rr = rad + r
            if ((x - cx) ** 2 + (y - cy) ** 2) <= (rr * rr):
                return False
        return True

    def probe_path(self, xs: np.ndarray, ys: np.ndarray) -> bool:
        for i in range(len(xs)):
            if not self.is_point_free(float(xs[i]), float(ys[i]), inflated=True):
                return False
        return True


def make_planner(cm: SyntheticCostmap, genes: Optional[Dict[str, Any]] = None) -> CurvilinearSLMPC:
    g = dict(genes or {})
    planner = CurvilinearSLMPC(
        costmap_engine=cm,
        horizon_N=int(g.get("horizon_N", 30)),
        dt=float(g.get("dt", 1.0 / 60.0)),
        q_progress=float(g.get("q_progress", 36.946)),
        q_cte=float(g.get("q_cte", 23.892)),
        q_heading=float(g.get("q_heading", 17.757)),
        r_steer=float(g.get("r_steer", 1.645)),
        r_accel=float(g.get("r_accel", 2.890)),
        r_steer_rate=float(g.get("r_steer_rate", 2.578)),
        mu_friction=float(g.get("mu_friction", 0.80)),
        v_corner_factor=float(g.get("v_corner_factor", 0.752)),
        v_cruise_max=float(g.get("v_cruise_max", 3.84)),
        v_cruise_min=float(g.get("v_cruise_min", 1.223)),
        alt_switch_hysteresis=float(g.get("alt_switch_hysteresis", 39.065)),
        alt_min_separation_m=float(g.get("alt_min_separation_m", 0.137)),
        alt_aperture_bias=float(g.get("alt_aperture_bias", 2.452)),
        w_gap_clear=float(g.get("w_gap_clear", 21.707)),
        center_bias=float(g.get("center_bias", 0.017)),
        track_width_cap_m=float(g.get("track_width_cap_m", 1.049)),
        corner_outer_bias=float(g.get("corner_outer_bias", 0.002)),
        inner_corner_margin_m=float(g.get("inner_corner_margin_m", 0.021)),
        blind_turn_kappa=float(g.get("blind_turn_kappa", 0.946)),
        brake_decel_scale=float(g.get("brake_decel_scale", 1.084)),
        narrow_corridor_v_gain=float(g.get("narrow_corridor_v_gain", 0.109)),
        use_corridor_flow=int(g.get("use_corridor_flow", 0)),
        **{k: v for k, v in g.items() if k.startswith("shield_")},
    )
    return planner


def _fmt_shield(sh: Dict[str, Any]) -> str:
    flags = (
        f"str={'Y' if sh.get('straight_safe') else 'N'} "
        f"z0={'Y' if sh.get('straight_zero_safe') else 'N'} "
        f"k2L={'Y' if sh.get('k2_left_safe') else 'N'} "
        f"k2R={'Y' if sh.get('k2_right_safe') else 'N'} "
        f"k1L={'Y' if sh.get('k1_left_safe') else 'N'} "
        f"k1R={'Y' if sh.get('k1_right_safe') else 'N'}"
    )
    return f"active={sh.get('active')} chosen={sh.get('chosen_name')}({sh.get('chosen_id')}) [{flags}]"


def _closed_loop_sim(
    cm_world: SyntheticCostmap,
    target_fn: Callable[[float, float, float], Tuple[float, float, float]],
    v0: float,
    steer0: float,
    genes: Dict[str, Any],
    steps: int = 35,
    dt: float = 1.0 / 60.0,
) -> Dict[str, Any]:
    """Runs a short 2D kinematic closed-loop test with vehicle capsule collision check."""
    x, y, psi = 0.0, 0.0, 0.0
    v = float(v0)
    steer = float(steer0)
    mu = float(genes.get("mu_friction", 0.80))
    max_a = mu * GRAVITY_G
    servo_rate = 22.0

    # Local-frame transformed costmap wrapper
    class LocalViewCostmap:
        def __init__(self):
            self.pose = (0.0, 0.0, 0.0)

        def probe_path(self, xs: np.ndarray, ys: np.ndarray) -> bool:
            px, py, ppsi = self.pose
            cp, sp = math.cos(ppsi), math.sin(ppsi)
            for i in range(len(xs)):
                lx, ly = float(xs[i]), float(ys[i])
                if lx < cm_world.x_min or lx > cm_world.x_max or ly < cm_world.y_min or ly > cm_world.y_max:
                    return False
                wx = px + cp * lx - sp * ly
                wy = py + sp * lx + cp * ly
                if not cm_world.is_point_free(wx, wy, inflated=True):
                    return False
            return True

    local_cm = LocalViewCostmap()
    planner = make_planner(local_cm, genes)

    shield_frames = 0
    reverse_frames = 0
    collided = False
    min_clearance_hit = None
    modes: List[str] = []

    for step in range(steps):
        local_cm.pose = (x, y, psi)
        tx_w, ty_w, ap = target_fn(x, y, psi)
        # Transform target to robot local frame
        dx_w = tx_w - x
        dy_w = ty_w - y
        cp, sp = math.cos(psi), math.sin(psi)
        xg = cp * dx_w + sp * dy_w
        yg = -sp * dx_w + cp * dy_w
        theta_g = math.atan2(xg, max(0.20, yg))

        yaw_rate = max(-max_a / max(0.35, v), min(max_a / max(0.35, v), (v / WHEELBASE) * math.tan(steer)))
        res = planner.plan(
            xg=xg, yg=max(0.20, yg), theta_g=theta_g, aperture_width=ap,
            v_current=v, steer_current=steer, yaw_rate_current=yaw_rate,
            full_telemetry=True,
        )
        sh = res["shield"]
        if sh.get("active"):
            shield_frames += 1
            modes.append(str(sh.get("chosen_name")))
        if sh.get("reverse_suggested"):
            reverse_frames += 1
            break

        cmd_steer = float(res["cmd_steer_rad"])
        cmd_speed = float(res["cmd_speed_mps"])

        # Integrate 1 step of physical bicycle with grip circle
        max_ds = servo_rate * dt
        steer += max(-max_ds, min(max_ds, cmd_steer - steer))
        lat_a = (v * v) * abs(math.tan(steer)) / WHEELBASE
        avail_sq = max_a * max_a - lat_a * lat_a
        ax_lim = math.sqrt(avail_sq) if avail_sq > 0.0 else 0.45 * max_a
        if cmd_speed < v:
            v = max(cmd_speed, v - ax_lim * dt)
        else:
            v = min(cmd_speed, v + ax_lim * dt)
        dpsi = max(-max_a / max(0.35, v), min(max_a / max(0.35, v), (v / WHEELBASE) * math.tan(steer)))
        psi_mid = psi + 0.5 * dpsi * dt
        psi += dpsi * dt
        x -= v * math.sin(psi_mid) * dt
        y += v * math.cos(psi_mid) * dt

        # Check physical body collision (uninflated + 0.055m car half-width at center & +0.06m bumper)
        fx = x - 0.06 * math.sin(psi)
        fy = y + 0.06 * math.cos(psi)
        # Check physical collision against uninflated obstacles with 0.055m body radius
        old_r = cm_world.r_infl
        cm_world.r_infl = 0.055
        ok = cm_world.is_point_free(x, y, inflated=True) and cm_world.is_point_free(fx, fy, inflated=True)
        cm_world.r_infl = old_r
        if not ok:
            collided = True
            min_clearance_hit = (round(x, 3), round(y, 3), step)
            break

    return {
        "collided": collided,
        "hit_at": min_clearance_hit,
        "final_pose": (round(x, 3), round(y, 3), round(math.degrees(psi), 1)),
        "final_v": round(v, 2),
        "shield_frames": shield_frames,
        "reverse_frames": reverse_frames,
        "modes": sorted(set(modes)),
    }


def run_suite(genes: Dict[str, Any], verbose: bool = True) -> List[Dict[str, Any]]:
    results: List[Dict[str, Any]] = []

    def record(name: str, passed: bool, detail: str, extra: Optional[Dict[str, Any]] = None):
        results.append({"name": name, "passed": bool(passed), "detail": detail, **(extra or {})})
        if verbose:
            tag = "PASS" if passed else "FAIL"
            print(f"  [{tag}] {name:34s} | {detail}", flush=True)

    # ------------------------------------------------------------------
    # S1: Open straight at high speed -> NO shield trigger
    # ------------------------------------------------------------------
    cm = SyntheticCostmap().add_corridor_walls(-0.50, 0.50)
    pl = make_planner(cm, genes)
    res = pl.plan(0.0, 2.0, 0.0, 0.90, 3.5, 0.0, 0.0, full_telemetry=True)
    sh = res["shield"]
    record("S1_open_straight_no_fp", not sh["active"], _fmt_shield(sh))

    # ------------------------------------------------------------------
    # S2: Clean left corner exit / S-curve unwind -> NO false k2_right!
    # Car currently has steer=+0.45 rad (turning left), target is ahead-right
    # so MPC unwinds cleanly while best_line is 100% free inside corridor.
    # Holding constant steer=+0.45 rad crashes into the left wall at x=-0.35!
    # ------------------------------------------------------------------
    cm = SyntheticCostmap().add_corridor_walls(-0.35, 0.50)
    pl = make_planner(cm, genes)
    res = pl.plan(0.10, 1.8, 0.05, 0.70, 2.8, 0.45, 2.0, full_telemetry=True)
    sh = res["shield"]
    # Check if best_line is actually collision-free
    bl = res["best_line"]
    bl_free = all(cm.is_point_free(p[0], p[1]) for p in bl[:15]) if bl else False
    record(
        "S2_corner_unwind_no_false_trigger",
        (not sh["active"]) if bl_free else True,
        f"bl_free={bl_free} cmd_steer={math.degrees(res['cmd_steer_rad']):+.1f}deg {_fmt_shield(sh)}",
    )

    # ------------------------------------------------------------------
    # S3: Parallel wall graze (car 9cm from left wall, heading straight) -> NO false reverse
    # ------------------------------------------------------------------
    cm = SyntheticCostmap().add_corridor_walls(-0.09, 0.85)
    pl = make_planner(cm, genes)
    res = pl.plan(0.15, 1.8, 0.08, 0.70, 2.0, 0.0, 0.0, full_telemetry=True)
    sh = res["shield"]
    record(
        "S3_parallel_wall_graze_no_reverse",
        not sh["reverse_suggested"],
        f"cmd_steer={math.degrees(res['cmd_steer_rad']):+.1f}deg {_fmt_shield(sh)}",
    )

    # ------------------------------------------------------------------
    # S4: Dead-center pillar at y=0.40m (both sides wide open!)
    # Car at 2.2 m/s heading dead-center with MPC pointed straight at it
    # -> Shield MUST intervene (not sit idle when both k2_l and k2_r are safe!)
    # ------------------------------------------------------------------
    cm = SyntheticCostmap().add_corridor_walls(-0.55, 0.55).add_circle(0.0, 0.40, 0.08)
    pl = make_planner(cm, genes)
    res = pl.plan(0.0, 1.8, 0.0, 0.50, 2.2, 0.0, 0.0, full_telemetry=True)
    sh = res["shield"]
    intervened = bool(sh["active"]) and (abs(res["cmd_steer_rad"]) > 0.20) and (not sh["reverse_suggested"])
    record(
        "S4_center_pillar_both_open_evade",
        intervened,
        f"cmd_steer={math.degrees(res['cmd_steer_rad']):+.1f}deg v_cmd={res['cmd_speed_mps']:.2f} {_fmt_shield(sh)}",
    )

    # ------------------------------------------------------------------
    # S5: Left blocked + obstacle dead ahead (y=0.36m), right side open -> swerve RIGHT
    # ------------------------------------------------------------------
    cm = SyntheticCostmap().add_corridor_walls(-0.50, 0.55).add_rect(-0.50, 0.36, 0.04, 0.65)
    pl = make_planner(cm, genes)
    res = pl.plan(0.0, 1.8, 0.0, 0.40, 2.2, 0.0, 0.0, full_telemetry=True)
    sh = res["shield"]
    ok = (sh["active"] and res["cmd_steer_rad"] < -0.20) or (not sh["active"] and res["cmd_steer_rad"] < -0.25)
    record(
        "S5_left_blocked_swerve_right",
        ok and not sh["reverse_suggested"],
        f"cmd_steer={math.degrees(res['cmd_steer_rad']):+.1f}deg v_cmd={res['cmd_speed_mps']:.2f} {_fmt_shield(sh)}",
    )

    # ------------------------------------------------------------------
    # S6: Right blocked + obstacle dead ahead (y=0.36m), left side open -> swerve LEFT
    # ------------------------------------------------------------------
    cm = SyntheticCostmap().add_corridor_walls(-0.55, 0.50).add_rect(-0.04, 0.36, 0.50, 0.65)
    pl = make_planner(cm, genes)
    res = pl.plan(0.0, 1.8, 0.0, 0.40, 2.2, 0.0, 0.0, full_telemetry=True)
    sh = res["shield"]
    ok = (sh["active"] and res["cmd_steer_rad"] > 0.20) or (not sh["active"] and res["cmd_steer_rad"] > 0.25)
    record(
        "S6_right_blocked_swerve_left",
        ok and not sh["reverse_suggested"],
        f"cmd_steer={math.degrees(res['cmd_steer_rad']):+.1f}deg v_cmd={res['cmd_speed_mps']:.2f} {_fmt_shield(sh)}",
    )

    # ------------------------------------------------------------------
    # S7: Inner-corner clip trap (immediate left wall up to y=0.22m, then 90-deg left turn)
    # k1_left is BLOCKED by the immediate inner corner, k2_left is CLEAR, straight & right BLOCKED.
    # If shield slams +MAX_STEERING immediately at Step 0, the car clips the inner wall!
    # ------------------------------------------------------------------
    cm = (
        SyntheticCostmap()
        .add_rect(-1.2, -0.2, -0.14, 0.20)   # Immediate inner-left corner wall
        .add_rect(0.22, -0.2, 1.2, 0.65)     # Right wall
        .add_rect(-1.2, 0.55, 1.2, 1.2)      # Far outer wall ahead
    )
    pl = make_planner(cm, genes)
    res = pl.plan(-0.35, 0.40, -0.7, 0.30, 1.8, 0.0, 0.0, full_telemetry=True)
    sh = res["shield"]
    # Also run closed-loop 2D check to see if it clips the inner corner!
    cl = _closed_loop_sim(cm, lambda x, y, psi: (-0.50, 0.38, 0.30), v0=1.8, steer0=0.0, genes=genes, steps=25)
    record(
        "S7_inner_corner_clip_trap",
        not cl["collided"],
        f"step0: steer={math.degrees(res['cmd_steer_rad']):+.1f}deg {_fmt_shield(sh)} | cl={cl}",
    )

    # ------------------------------------------------------------------
    # S8: Narrow corridor where full-lock L/R hit side walls, moderate right gap is clear!
    # Corridor x in [-0.28, 0.42], obstacle on left [-0.28, 0.02] at y=[0.35, 0.55].
    # Right gap x in [0.02, 0.42] (40cm wide, ~25cm free after 7.5cm inflation on each side).
    # ------------------------------------------------------------------
    cm = (
        SyntheticCostmap()
        .add_corridor_walls(-0.26, 0.42)
        .add_rect(-0.26, 0.32, 0.02, 0.55)
    )
    pl = make_planner(cm, genes)
    res = pl.plan(0.0, 1.5, 0.0, 0.35, 2.0, 0.0, 0.0, full_telemetry=True)
    sh = res["shield"]
    record(
        "S8_narrow_moderate_gap_no_rev",
        not sh["reverse_suggested"],
        f"cmd_steer={math.degrees(res['cmd_steer_rad']):+.1f}deg v_cmd={res['cmd_speed_mps']:.2f} {_fmt_shield(sh)}",
    )

    # ------------------------------------------------------------------
    # S9: Dead-end solid wall at y=0.18m, v=1.5 m/s -> MUST trigger reverse (chosen_id == 4)
    # ------------------------------------------------------------------
    cm = SyntheticCostmap().add_corridor_walls(-0.40, 0.40).add_rect(-0.50, 0.18, 0.50, 0.40)
    pl = make_planner(cm, genes)
    res = pl.plan(0.0, 0.50, 0.0, 0.20, 1.5, 0.0, 0.0, full_telemetry=True)
    sh = res["shield"]
    record(
        "S9_dead_end_wall_triggers_reverse",
        bool(sh["reverse_suggested"]),
        f"cmd_steer={math.degrees(res['cmd_steer_rad']):+.1f}deg v_cmd={res['cmd_speed_mps']:.2f} {_fmt_shield(sh)}",
    )

    # ------------------------------------------------------------------
    # S10: High-speed (3.5 m/s) late wall at y=0.60m, left open -> closed-loop must survive!
    # ------------------------------------------------------------------
    cm = (
        SyntheticCostmap()
        .add_rect(0.35, -0.2, 1.2, 1.5)      # Right wall
        .add_rect(-1.2, 0.72, 1.2, 1.5)      # Far wall ahead
        .add_rect(-1.2, -0.2, -0.55, 0.15)   # Left wall ending at corner
    )
    cl = _closed_loop_sim(cm, lambda x, y, psi: (-0.80, 0.45, 0.45), v0=3.5, steer0=0.0, genes=genes, steps=35)
    record(
        "S10_high_speed_late_corner_survive",
        not cl["collided"],
        f"cl={cl}",
    )

    # ------------------------------------------------------------------
    # S11: Dual-solver shield arbitration (native C++ costmap for realistic 0.4ms budget)!
    # Right-side obstacle at 0.35m blocks straight/right incumbent; left side wide open.
    # Planner MUST pick Challenger (winner_id == 1) despite large hysteresis!
    # ------------------------------------------------------------------
    from brain.cpp_smart_hybrid_costmap import CppSmartHybridCostmap, SENSOR_NAMES
    cm11 = CppSmartHybridCostmap(
        grid_bounds=(GRID_X_MIN, GRID_X_MAX, GRID_Y_MIN, GRID_Y_MAX),
        resolution=0.015,
        r_inflation_m=float(genes.get("r_inflation_m", 0.075)),
    )
    tofs11 = {name: 2.20 for name in SENSOR_NAMES}
    # Obstacle blocking right/center at 0.44m; left corridor open so Challenger clears cleanly
    tofs11["tof_front_right_4.1deg"] = 0.45
    tofs11["tof_front_right_15.4deg"] = 0.44
    tofs11["tof_front_left_15.4deg"] = 0.46
    tofs11["tof_front_left_26.6deg"] = 0.48
    tofs11["tof_front_left_37.9deg"] = 0.52
    cm11.process_tof_frame(tofs11, need_prob_map=False, need_unknown_mask=False)
    pl = make_planner(cm11, genes)
    pl.costmap = cm11
    pl._active_target = (0.15, 1.50)
    res = pl.plan(
        xg=0.15, yg=1.50, theta_g=0.10, aperture_width=0.30,
        v_current=2.0, steer_current=0.0, yaw_rate_current=0.0,
        extra_targets=[
            (0.15, 1.50, 0.30, True),    # Incumbent: goes straight into right/center obstacle!
            (-0.65, 1.40, 0.60, True),   # Challenger: clean left corridor!
        ],
        full_telemetry=True,
    )
    sh = res["shield"]
    record(
        "S11_dual_solver_prefers_safe_alt",
        res["winner_id"] == 1 and not sh["reverse_suggested"],
        f"winner={res['winner_id']} cost_p={res['cost_primary']:.1f} cost_a={res['cost_alt']} {_fmt_shield(sh)}",
    )

    # ------------------------------------------------------------------
    # S12: Low-speed crawl (0.5 m/s) into close wall at y=0.14m -> MUST detect & reverse
    # ------------------------------------------------------------------
    cm = SyntheticCostmap().add_corridor_walls(-0.35, 0.35).add_rect(-0.40, 0.14, 0.40, 0.35)
    pl = make_planner(cm, genes)
    res = pl.plan(0.0, 0.50, 0.0, 0.20, 0.50, 0.0, 0.0, full_telemetry=True)
    sh = res["shield"]
    record(
        "S12_low_speed_crawl_wall_detect",
        bool(sh["reverse_suggested"] or sh["active"]),
        f"v_cmd={res['cmd_speed_mps']:.2f} {_fmt_shield(sh)}",
    )

    # ------------------------------------------------------------------
    # S13: Brake-First Before Reverse & Post-Recovery Grace (AutonomousBrain)
    # ------------------------------------------------------------------
    from brain.autonomous_brain import AutonomousBrain
    from brain.cpp_smart_hybrid_costmap import SENSOR_NAMES as _SNAMES
    brain = AutonomousBrain(genes=genes)
    brain.reset()
    # Approach wall at 0.30m at high speed (2.5 m/s): frame 1 should BRAKE FIRST (not instant PIVOT_REVERSE)
    tofs_bf = {n: 0.30 for n in _SNAMES}
    v_bf, st_bf, tel_bf = brain.step(tofs_bf, v_est=2.5, steer_actual_rad=0.0, gyro_z_rad_s=0.0, dt=1.0/60.0, sim_time_s=1.0, full_telemetry=False)
    bf_ok = ("PIVOT" not in str(tel_bf.get("mode", ""))) and (v_bf < 2.5)
    # Very close wall at 0.16m at low speed (0.4 m/s): MUST immediately trigger PIVOT_REVERSE
    brain.reset()
    tofs_close = {n: 0.16 for n in _SNAMES}
    v_cl, st_cl, tel_cl = brain.step(tofs_close, v_est=0.4, steer_actual_rad=0.0, gyro_z_rad_s=0.0, dt=1.0/60.0, sim_time_s=1.0, full_telemetry=False)
    close_ok = ("PIVOT" in str(tel_cl.get("mode", ""))) or (v_cl <= 0.0)
    record(
        "S13_brake_first_vs_close_reverse",
        bf_ok and close_ok,
        f"hi_spd_mode={tel_bf.get('mode')} v_cmd={v_bf:.2f} | close_mode={tel_cl.get('mode')} v_cmd={v_cl:.2f}",
    )

    # ------------------------------------------------------------------
    # S14: Never un-steer a tight corner when evading in same direction
    # Car already turning hard left (+28 deg) approaching outer hairpin wall ahead
    # -> Shield must NOT reduce steering magnitude down to +17.7 deg!
    # ------------------------------------------------------------------
    cm14 = (
        SyntheticCostmap()
        .add_rect(0.32, -0.2, 1.2, 1.2)      # Right wall
        .add_rect(-1.2, 0.42, 1.2, 1.2)      # Outer hairpin wall ahead
        .add_rect(-1.2, -0.2, -0.60, 0.10)   # Wide open left exit
    )
    pl14 = make_planner(cm14, genes)
    res14 = pl14.plan(-0.65, 0.35, -1.0, 0.45, 2.2, math.radians(28.0), 4.0, full_telemetry=True)
    sh14 = res14["shield"]
    no_unsteer = (not sh14["active"]) or (res14["cmd_steer_rad"] >= math.radians(22.0)) or sh14["reverse_suggested"]
    record(
        "S14_never_unsteer_tight_corner",
        no_unsteer,
        f"cmd_steer={math.degrees(res14['cmd_steer_rad']):+.1f}deg v_cmd={res14['cmd_speed_mps']:.2f} {_fmt_shield(sh14)}",
    )

    # ------------------------------------------------------------------
    # S15: Native C++ costmap + SL-MPC latency benchmark (200 calls)
    # ------------------------------------------------------------------
    from brain.cpp_smart_hybrid_costmap import CppSmartHybridCostmap, SENSOR_NAMES
    real_cm = CppSmartHybridCostmap(
        grid_bounds=(GRID_X_MIN, GRID_X_MAX, GRID_Y_MIN, GRID_Y_MAX),
        resolution=0.015,
        r_inflation_m=float(genes.get("r_inflation_m", 0.075)),
    )
    tofs = {name: 1.8 for name in SENSOR_NAMES}
    tofs["tof_front_left_15.4deg"] = 0.45
    tofs["tof_front_right_15.4deg"] = 0.45
    real_cm.process_tof_frame(tofs, need_prob_map=False, need_unknown_mask=False)
    real_pl = make_planner(real_cm, genes)
    real_pl.costmap = real_cm
    t0 = time.perf_counter()
    n_bench = 200
    for _ in range(n_bench):
        real_pl.plan(0.0, 1.5, 0.0, 0.40, 2.5, 0.0, 0.0, full_telemetry=False)
    avg_ms = (time.perf_counter() - t0) * 1000.0 / n_bench
    record("S15_native_plan_with_shield_latency", avg_ms < 2.0, f"avg={avg_ms:.3f} ms/frame (budget <2.0ms)")

    return results


def main() -> int:
    parser = argparse.ArgumentParser(description="Offline 2D synthetic shield test bench.")
    parser.add_argument("--quiet", action="store_true")
    parser.add_argument("--mode", type=int, default=2, choices=[0, 1, 2], help="Shield mode: 0=OFF, 1=LEGACY, 2=V2")
    parser.add_argument("--compare", action="store_true", help="Run LEGACY (mode=1) and V2 (mode=2) back-to-back")
    args = parser.parse_args()

    genes, path = load_best_genome_genes()
    modes_to_run = [1, 2] if args.compare else [args.mode]
    exit_rc = 0
    for m in modes_to_run:
        g = dict(genes)
        g["shield_mode"] = m
        g["shield_alt_arbitration"] = 1 if m == 2 else 0
        m_name = {0: "OFF", 1: "LEGACY", 2: "V2"}[m]
        print("=" * 84, flush=True)
        print(f"  SHIELD 2D SYNTHETIC TEST BENCH [mode={m} {m_name}] (genome={os.path.basename(path) if path else 'defaults'})", flush=True)
        print("=" * 84, flush=True)
        results = run_suite(g, verbose=not args.quiet)
        n_pass = sum(1 for r in results if r["passed"])
        print("=" * 84, flush=True)
        print(f"  SUMMARY [{m_name}]: {n_pass}/{len(results)} scenarios passed", flush=True)
        print("=" * 84, flush=True)
        if m == 2 and n_pass != len(results):
            exit_rc = 1
    return exit_rc


if __name__ == "__main__":
    sys.exit(main())
