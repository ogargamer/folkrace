"""
================================================================================
  16-CHANNEL TOF & 15mm COSTMAP MULTI-TARGET GAP SCOUT MODULE

  Key Upgrades:
  1. RAYTRACING ON INFLATED COSTMAP (Hazard Mask):
     Directly casts radial lines across the front FOV through the expanded
     hazard grid (15mm resolution, dilated for vehicle clearance).
     For each line, computes the exact unobstructed distance to the first obstacle.
  2. MULTI-TARGET DISCOVERY:
     Finds the top local maxima (distinct furthest clear targets) so the vehicle
     is not stuck to a single centerline point.
  (Both describe the ray scout, now the fallback. By default scout_gap() returns the
  single continuous target of the path scout, see cpp/path_scout.hpp.)
  3. APERTURE & HEADING ESTIMATION:
     Provides primary target (xg, yg, width, theta) plus alternative targets
     so the trajectory planners evaluate candidates toward multiple openings.
================================================================================
"""

import math
from typing import Dict, List, Optional, Tuple
import numpy as np

try:
    from .planner_config import (
        GAP_MIN_WIDTH_M,
        GAP_MIN_LOOKAHEAD_M,
        GAP_MAX_LOOKAHEAD_M,
        GRID_X_MIN,
        GRID_X_MAX,
        GRID_Y_MIN,
        GRID_Y_MAX,
        GRID_RES,
        TOF_MAX_RANGE_M,
        R_INFLATION_M,
        WEIGHT_GAP_DISTANCE,
        WEIGHT_GAP_WIDTH,
        WEIGHT_ALIGN_STEER,
        WEIGHT_ALIGN_STRAIGHT,
        WEIGHT_SIDE_CLEARANCE,
        TRACK_CORRIDOR_WIDTH_M,
        GAP_DIST_THRESH_M,
        GAP_DIST_EXP_K,
        ALT_MIN_SEPARATION_M,
        ALT_APERTURE_BIAS,
        SCOUT_OBS_WIDTH_M,
        SCOUT_STRAIGHT_PEN_K,
        SCOUT_STRAIGHT_EXP_K,
        WHEELBASE,
        MAX_STEERING_RAD,
        DT_PLANNER,
    )
except ImportError:
    from planner_config import (
        GAP_MIN_WIDTH_M,
        GAP_MIN_LOOKAHEAD_M,
        GAP_MAX_LOOKAHEAD_M,
        GRID_X_MIN,
        GRID_X_MAX,
        GRID_Y_MIN,
        GRID_Y_MAX,
        GRID_RES,
        TOF_MAX_RANGE_M,
        R_INFLATION_M,
        WEIGHT_GAP_DISTANCE,
        WEIGHT_GAP_WIDTH,
        WEIGHT_ALIGN_STEER,
        WEIGHT_ALIGN_STRAIGHT,
        WEIGHT_SIDE_CLEARANCE,
        TRACK_CORRIDOR_WIDTH_M,
        GAP_DIST_THRESH_M,
        GAP_DIST_EXP_K,
        ALT_MIN_SEPARATION_M,
        ALT_APERTURE_BIAS,
        SCOUT_OBS_WIDTH_M,
        SCOUT_STRAIGHT_PEN_K,
        SCOUT_STRAIGHT_EXP_K,
        WHEELBASE,
        MAX_STEERING_RAD,
        DT_PLANNER,
    )

# 16-Channel Physical ToF Sensor Mounting Poses
# Format: (sensor_name, mount_x, mount_y, heading_rad, max_range_m)
FRONT_TOF_SENSOR_RIG = [
    # Front-Left Array (cross-pointing Right, rotated 12.0 deg outwards, 156 deg total FOV)
    # Leftmost ToF (zones -6.4 deg to +27.4 deg rel to +Y, outer edge -12.0 deg)
    ("tof_front_left_4.1deg",  -0.058, 0.092, 1.6821, TOF_MAX_RANGE_M),
    ("tof_front_left_15.4deg", -0.058, 0.092, 1.4857, TOF_MAX_RANGE_M),
    ("tof_front_left_26.6deg", -0.058, 0.092, 1.2894, TOF_MAX_RANGE_M),
    ("tof_front_left_37.9deg", -0.058, 0.092, 1.0930, TOF_MAX_RANGE_M),
    # Left ToF (pointing right, zones +38.6 deg to +72.4 deg, outer edge +78.0 deg)
    ("tof_front_left_49.1deg", -0.057, 0.090, 0.8967, TOF_MAX_RANGE_M),
    ("tof_front_left_60.4deg", -0.057, 0.090, 0.7003, TOF_MAX_RANGE_M),
    ("tof_front_left_71.6deg", -0.057, 0.090, 0.5040, TOF_MAX_RANGE_M),
    ("tof_front_left_82.9deg", -0.057, 0.090, 0.3076, TOF_MAX_RANGE_M),
    # Front-Right Array (cross-pointing Left, mirrored along Y axis, rotated 12.0 deg outwards)
    # Rightmost ToF (zones +6.4 deg to -27.4 deg rel to +Y, outer edge +12.0 deg)
    ("tof_front_right_4.1deg",   0.058, 0.092, 1.4595, TOF_MAX_RANGE_M),
    ("tof_front_right_15.4deg",  0.058, 0.092, 1.6559, TOF_MAX_RANGE_M),
    ("tof_front_right_26.6deg",  0.058, 0.092, 1.8522, TOF_MAX_RANGE_M),
    ("tof_front_right_37.9deg",  0.058, 0.092, 2.0486, TOF_MAX_RANGE_M),
    # Right ToF (pointing left, zones -38.6 deg to -72.4 deg, outer edge -78.0 deg)
    ("tof_front_right_49.1deg",  0.057, 0.090, 2.2449, TOF_MAX_RANGE_M),
    ("tof_front_right_60.4deg",  0.057, 0.090, 2.4413, TOF_MAX_RANGE_M),
    ("tof_front_right_71.6deg",  0.057, 0.090, 2.6376, TOF_MAX_RANGE_M),
    ("tof_front_right_82.9deg",  0.057, 0.090, 2.8340, TOF_MAX_RANGE_M),
]


# 16-Channel ToF Pod Geometry:
# 8 zones per corner, each zone has 11.25 deg FOV (8 * 11.25 deg = 90.0 deg total FOV per pod).
# Zone midpoints: -6.375 deg, +4.875 deg, ..., +72.375 deg.
# Zone outer bounds: from -12.0 deg (-0.2094 rad) to +78.0 deg (+1.3614 rad). Outer edges meet at 156 deg.
_NUM_CORNER_RAYS = 90

# Left Pod (-0.0575m, 0.091m, cross-pointing Right): -12.0 deg to +78.0 deg rel to +Y
_LEFT_REL_ANGLES = np.linspace(math.radians(-12.0), math.radians(78.0), _NUM_CORNER_RAYS)
_LEFT_AZIMUTHS = (math.pi / 2.0) - _LEFT_REL_ANGLES
_LEFT_COS = np.cos(_LEFT_AZIMUTHS)
_LEFT_SIN = np.sin(_LEFT_AZIMUTHS)

# Right Pod (+0.0575m, 0.091m, cross-pointing Left): +12.0 deg to -78.0 deg rel to +Y (i.e. -12.0 deg to +78.0 deg leftwards)
_RIGHT_REL_ANGLES = np.linspace(math.radians(12.0), -math.radians(78.0), _NUM_CORNER_RAYS)
_RIGHT_AZIMUTHS = (math.pi / 2.0) - _RIGHT_REL_ANGLES
_RIGHT_COS = np.cos(_RIGHT_AZIMUTHS)
_RIGHT_SIN = np.sin(_RIGHT_AZIMUTHS)

# Precomputed (name, x0, cos_heading, max_range) for geometric left/right x_end classification
_RIG_X0_COS = [(s[0], float(s[1]), math.cos(float(s[3])), float(s[4])) for s in FRONT_TOF_SENSOR_RIG]


class ToFGapScout:
    """
    Scouts furthest points and navigable openings by combining direct ToF sensor
    beam sightlines (LUT) with C++ inflated obstacle raycasting.
    """

    def __init__(
        self,
        w_gap_distance: float = WEIGHT_GAP_DISTANCE,
        w_gap_width: float = WEIGHT_GAP_WIDTH,
        w_align_steer: float = WEIGHT_ALIGN_STEER,
        w_align_straight: float = WEIGHT_ALIGN_STRAIGHT,
        w_side_clearance: float = WEIGHT_SIDE_CLEARANCE,
        gap_dist_exp_k: float = GAP_DIST_EXP_K,
        gap_dist_thresh_m: float = GAP_DIST_THRESH_M,
        gap_progress_margin_m: Optional[float] = None,
        alt_min_separation_m: float = ALT_MIN_SEPARATION_M,
        alt_aperture_bias: float = ALT_APERTURE_BIAS,
        scout_obs_width_m: float = SCOUT_OBS_WIDTH_M,
        scout_block_dist_m: Optional[float] = None,
        scout_straight_pen_k: float = SCOUT_STRAIGHT_PEN_K,
        scout_straight_exp_k: float = SCOUT_STRAIGHT_EXP_K,
        ray_origin_offset_m: float = 0.0575,
        w_gap_clear: float = 3.00,
        use_path_scout: bool = False,
        **kwargs,
    ):
        self.use_path_scout = bool(use_path_scout)
        self.w_gap_distance = float(w_gap_distance)
        self.w_gap_width = float(w_gap_width)
        self.w_align_steer = float(w_align_steer)
        self.w_align_straight = float(w_align_straight)
        self.w_side_clearance = float(w_side_clearance)
        self.gap_dist_exp_k = float(gap_dist_exp_k)
        if gap_progress_margin_m is not None:
            self.gap_dist_thresh_m = float(TRACK_CORRIDOR_WIDTH_M + gap_progress_margin_m)
        else:
            self.gap_dist_thresh_m = float(gap_dist_thresh_m)
        self.alt_min_separation_m = float(alt_min_separation_m)
        self.alt_aperture_bias = float(alt_aperture_bias)
        self.scout_obs_width_m = float(scout_obs_width_m)
        self.scout_block_dist_m = float(scout_block_dist_m) if scout_block_dist_m is not None else None
        self.scout_straight_pen_k = float(scout_straight_pen_k)
        self.scout_straight_exp_k = float(scout_straight_exp_k)
        self.ray_origin_offset_m = float(ray_origin_offset_m)
        self.w_gap_clear = float(kwargs.get("alt_lookahead_depth_weight", w_gap_clear))
        self.last_xg: float = 0.0
        self.last_yg: float = 1.20
        self.last_aperture: float = 0.50
        self.last_targets: List[Tuple[float, float, float]] = []

    def scout_gap(
        self,
        tof_readings: Dict[str, float],
        hazard_mask: Optional[np.ndarray] = None,
        costmap_obj: Optional[any] = None,
        target_lookahead_m: float = 2.30,
        steer_current: float = 0.0,
        prob_map: Optional[np.ndarray] = None,
        anchor_x: float = 0.0,
        anchor_y: float = 0.0,
        anchor_yaw: float = 0.0,
        pose: Tuple[float, float, float] = (0.0, 0.0, 0.0),
        speed: float = 0.0,
        mu: float = 0.80,
        max_steer_rad: float = MAX_STEERING_RAD,
    ) -> Tuple[float, float, float, float]:
        """
        Returns primary (x_g, y_g, aperture_width_m, recovery_heading_rad).
        Also stores multi-target options in self.last_targets: [(xg, yg, score), ...].
        """
        if self.use_path_scout:
            targets = costmap_obj.scout_path_native(
                anchor=(anchor_x, anchor_y, anchor_yaw), pose=pose, speed=speed, steer=steer_current,
                mu=mu, wheelbase=WHEELBASE, max_steer=max_steer_rad, dt=DT_PLANNER, hazard_mask=hazard_mask,
            ) or [(anchor_x, anchor_y + 0.40, 0.40, False)]
        else:
            targets = self.find_furthest_targets(
                tof_readings=tof_readings,
                hazard_mask=hazard_mask,
                costmap_obj=costmap_obj,
                max_lookahead_m=target_lookahead_m,
                top_k=2,
                steer_current=steer_current,
                anchor_x=anchor_x,
                anchor_y=anchor_y,
                anchor_yaw=anchor_yaw,
            )

        if not targets:
            xg_prim = anchor_x
            yg_prim = anchor_y + max(GAP_MIN_LOOKAHEAD_M, min(target_lookahead_m, GAP_MAX_LOOKAHEAD_M))
            aperture = 0.45
        else:
            xg_prim, yg_prim, aperture = targets[0][:3]

        # Raw physical target coordinates directly without EMA smoothing or midpoint blending
        self.last_xg = xg_prim
        self.last_yg = yg_prim
        self.last_aperture = aperture
        self.last_targets = targets

        raw_rel = math.atan2(xg_prim - anchor_x, max(0.20, yg_prim - anchor_y)) + anchor_yaw
        theta_g = math.atan2(math.sin(raw_rel), math.cos(raw_rel))
        return xg_prim, yg_prim, aperture, theta_g

    def find_furthest_targets(
        self,
        tof_readings: Optional[Dict[str, float]] = None,
        hazard_mask: Optional[np.ndarray] = None,
        costmap_obj: Optional[any] = None,
        max_lookahead_m: float = 1.40,
        top_k: int = 3,
        steer_current: float = 0.0,
        prob_map: Optional[np.ndarray] = None,
        anchor_x: float = 0.0,
        anchor_y: float = 0.0,
        anchor_yaw: float = 0.0,
    ) -> List[Tuple[float, float, float]]:
        """
        Extracts furthest targets by evaluating real ToF beam sightlines and dense radial
        rays through the C++ inflated costmap (hazard_mask).
        Guarantees targets lie on physical clear space at the true lookahead distance
        without colliding with inflated obstacle boundaries.
        Returns list of (x, y, aperture_width).
        """
        # Fast C++ Native Gap Scout Path (0.05 ms vs 5 ms)
        if costmap_obj is not None and hasattr(costmap_obj, "scout_gaps_native") and hasattr(costmap_obj, "_handle") and costmap_obj._handle:
            targets = costmap_obj.scout_gaps_native(
                max_lookahead_m=max_lookahead_m,
                steer_current=steer_current,
                w_gap_distance=self.w_gap_distance,
                w_gap_width=self.w_gap_width,
                w_align_steer=self.w_align_steer,
                w_align_straight=self.w_align_straight,
                w_side_clearance=self.w_side_clearance,
                gap_dist_exp_k=self.gap_dist_exp_k,
                gap_dist_thresh_m=self.gap_dist_thresh_m,
                alt_min_separation_m=self.alt_min_separation_m,
                alt_aperture_bias=self.alt_aperture_bias,
                scout_obs_width_m=self.scout_obs_width_m,
                scout_block_dist_m=self.scout_block_dist_m if self.scout_block_dist_m is not None else max_lookahead_m,
                scout_straight_pen_k=self.scout_straight_pen_k,
                scout_straight_exp_k=self.scout_straight_exp_k,
                top_k=top_k,
                hazard_mask=hazard_mask,
                anchor_x=anchor_x,
                anchor_y=anchor_y,
                anchor_yaw=anchor_yaw,
            )
            return targets

        if hazard_mask is None or costmap_obj is None:
            return [(0.0, max_lookahead_m, 0.40)]

        res = costmap_obj.res
        x_min = costmap_obj.x_min
        y_min = costmap_obj.y_min
        h, w = hazard_mask.shape
        step_ds = max(res * 0.8, 0.012)

        candidates = []

        # ----------------------------------------------------------------------
        # 1. EVALUATE 16 PHYSICAL TOF BEAM SIGHTLINES (LUT + MEASURED RANGES)
        # ----------------------------------------------------------------------
        if tof_readings:
            active_rig = FRONT_TOF_SENSOR_RIG
            for s_name, sx, sy, heading, max_range in active_rig:
                raw_z = tof_readings.get(s_name, max_range)
                if raw_z is None or raw_z <= 0.0 or math.isnan(raw_z):
                    continue
                z = min(max_range, max(0.10, raw_z))
                cos_h = math.cos(heading)
                sin_h = math.sin(heading)

                clear_dist = z
                hit_obs = False
                n_steps = int(z / step_ds)
                for s in range(1, n_steps + 1):
                    d = s * step_ds
                    px = sx + d * cos_h
                    py = sy + d * sin_h
                    col = int(round((px - x_min) / res))
                    row = int(round((py - y_min) / res))
                    if row < 0 or row >= h or col < 0 or col >= w:
                        clear_dist = max(0.0, d - step_ds)
                        break
                    if hazard_mask[row, col] > 0:
                        clear_dist = max(0.0, d - step_ds)
                        hit_obs = True
                        break

                # Target at maximum clear beam distance (backed off by 7.5cm safety margin ONLY if obstacle hit)
                eff_dist = max(0.05, clear_dist - 0.075) if hit_obs else clear_dist
                tx = sx + eff_dist * cos_h
                ty = max(0.08, sy + eff_dist * sin_h)
                d_ax = tx - anchor_x
                d_ay = max(0.05, ty - anchor_y)
                total_dist = math.hypot(d_ax, d_ay)

                # Heading in steering coordinates relative to anchor (positive = left)
                raw_rel = math.atan2(d_ax, d_ay) + anchor_yaw
                rel_angle = math.atan2(math.sin(raw_rel), math.cos(raw_rel))
                steer_equiv = -rel_angle

                # Aperture estimation around this beam
                aperture_m = max(GAP_MIN_WIDTH_M, min(1.20, total_dist * 0.35))
                is_clear = (not hit_obs) and (raw_z >= (max_range - 0.01) or total_dist >= (max_lookahead_m - 0.05))
                candidates.append({
                    "tx": tx, "ty": ty, "dist": total_dist,
                    "aperture": aperture_m, "steer_equiv": steer_equiv,
                    "rel_angle": rel_angle,
                    "is_clear": is_clear,
                })

        # ----------------------------------------------------------------------
        # 2. EVALUATE DENSE RADIAL RAYS (180 TOTAL: 90 PER FRONT CORNER POD)
        # Left Corner (-0.07m, 0.095m):  90 rays spanning -89 deg to 0 deg (Left to Center)
        # Right Corner (+0.07m, 0.095m): 90 rays spanning 0 deg to +89 deg (Center to Right)
        # ----------------------------------------------------------------------
        max_r = min(max_lookahead_m, GAP_MAX_LOOKAHEAD_M)
        n_steps = int(max_r / step_ds)

        corner_fans = [
            (-self.ray_origin_offset_m, 0.091, _LEFT_COS, _LEFT_SIN),
            (self.ray_origin_offset_m, 0.091, _RIGHT_COS, _RIGHT_SIN),
        ]

        for ox, oy, cos_arr, sin_arr in corner_fans:
            for i in range(_NUM_CORNER_RAYS):
                cos_az = float(cos_arr[i])
                sin_az = float(sin_arr[i])
                clear_dist = max_r
                hit_obs = False

                for s in range(1, n_steps + 1):
                    d = s * step_ds
                    px = ox + d * cos_az
                    py = oy + d * sin_az
                    col = int(round((px - x_min) / res))
                    row = int(round((py - y_min) / res))
                    if row < 0 or row >= h or col < 0 or col >= w:
                        clear_dist = max(0.0, d - step_ds)
                        break
                    if hazard_mask[row, col] > 0:
                        clear_dist = max(0.0, d - step_ds)
                        hit_obs = True
                        break

                eff_dist = max(0.05, clear_dist - 0.06) if hit_obs else clear_dist
                # Physical target point in vehicle local coordinates (origin at vehicle center / rear axle)
                tx = ox + eff_dist * cos_az
                ty = max(0.08, oy + eff_dist * sin_az)
                d_ax = tx - anchor_x
                d_ay = max(0.05, ty - anchor_y)
                total_dist = math.hypot(d_ax, d_ay)

                # True relative angle from anchor to target (tx, ty)
                raw_rel = math.atan2(d_ax, d_ay) + anchor_yaw
                rel_angle = math.atan2(math.sin(raw_rel), math.cos(raw_rel))
                steer_equiv = -rel_angle
                aperture_m = max(GAP_MIN_WIDTH_M, min(1.20, total_dist * 0.30))

                candidates.append({
                    "tx": tx, "ty": ty, "dist": total_dist,
                    "aperture": aperture_m, "steer_equiv": steer_equiv,
                    "rel_angle": rel_angle,
                    "is_clear": not hit_obs,
                })

        if not candidates:
            return [(anchor_x, anchor_y + max_lookahead_m, 0.40, True)]

        max_clear_dist = max([c["dist"] for c in candidates])
        has_far_path = max_clear_dist > 0.85
        min_allowed_dist = max(0.30, max_clear_dist * 0.45) if has_far_path else 0.30

        # ----------------------------------------------------------------------
        # 3. SCORE CANDIDATE TARGETS
        # ----------------------------------------------------------------------
        # Check forward clearance directly along vehicle forward axis from anchor
        d_center = max_clear_dist
        if hazard_mask is not None:
            n_center_steps = int(max_r / step_ds)
            cos_fwd = -math.sin(anchor_yaw)
            sin_fwd =  math.cos(anchor_yaw)
            for s in range(1, n_center_steps + 1):
                d = s * step_ds
                px = anchor_x + d * cos_fwd
                py = anchor_y + 0.091 + d * sin_fwd
                col = int(round((px - x_min) / res))
                row = int(round((py - y_min) / res))
                if row < 0 or row >= h or col < 0 or col >= w or hazard_mask[row, col] > 0:
                    d_center = max(0.0, d - step_ds)
                    break
            else:
                d_center = max_r
        else:
            center_cands = [c["dist"] for c in candidates if abs(c["rel_angle"]) < math.radians(6)]
            d_center = max(center_cands) if center_cands else max_clear_dist

        # Compute side clearance asymmetry matching C++ SmD_Cone:
        # Cone-normalized smooth tanh(x_end / (0.04 + 0.06 * r)) clearance deficit
        # with fixed symmetric denominator (C-infinity smooth, zero step jumps,
        # exact mirror symmetry, fixes 12.0 deg cross-pod close-range inversion,
        # skips offline <= 0.0 sensors).
        side_diff = 0.0
        if tof_readings:
            if any("front" in k for k in tof_readings):
                signed_def = 0.0
                sum_r = 0.0
                n_valid = 0
                for k, (s_name, sx, cos_h, max_r_s) in enumerate(_RIG_X0_COS):
                    raw_val = tof_readings.get(s_name, max_r_s)
                    if raw_val is None or raw_val <= 0.0 or math.isnan(raw_val) or math.isinf(raw_val):
                        continue
                    # Mirror partner offline: skip this beam too so the surviving side cannot dominate the balance
                    mirror_val = tof_readings.get(_RIG_X0_COS[(k + 8) % 16][0], max_r_s)
                    if mirror_val is None or mirror_val <= 0.0 or math.isnan(mirror_val) or math.isinf(mirror_val):
                        continue
                    r_clamped = min(max_r_s, max(0.001, float(raw_val)))
                    x_end = sx + r_clamped * cos_h
                    sigma_x = 0.04 + 0.06 * r_clamped
                    signed_def += math.tanh(x_end / sigma_x) * (max_r_s - r_clamped)
                    sum_r += r_clamped
                    n_valid += 1
                if n_valid > 0:
                    diff_m = signed_def / (0.5 * n_valid)
                    mean_r = sum_r / n_valid
                    side_diff = diff_m / max(0.25, mean_r)
            else:
                left_keys = ["tof_fl_3", "tof_fr_0", "tof_fr_1", "tof_fr_2", "tof_bl_0", "tof_bl_1", "tof_bl_2", "tof_bl_3"]
                right_keys = ["tof_fr_3", "tof_fl_0", "tof_fl_1", "tof_fl_2", "tof_br_0", "tof_br_1", "tof_br_2", "tof_br_3"]
                l_vals = [tof_readings.get(k, TOF_MAX_RANGE_M) for k in left_keys]
                r_vals = [tof_readings.get(k, TOF_MAX_RANGE_M) for k in right_keys]
                if l_vals and r_vals:
                    l_total = sum(l_vals) / len(l_vals)
                    r_total = sum(r_vals) / len(r_vals)
                    denom = max(0.25, 0.5 * (l_total + r_total))
                    side_diff = (l_total - r_total) / denom

        w_straight = self.w_align_straight
        straight_block_penalty = 0.0
        theta_shadow = 0.0
        eff_block_dist = self.scout_block_dist_m if self.scout_block_dist_m is not None else max_r
        if d_center < eff_block_dist:
            theta_shadow = math.atan2(self.scout_obs_width_m * 0.5, max(d_center, 0.05))
            straight_block_penalty = self.scout_straight_pen_k * max(0.0, (eff_block_dist - d_center) / eff_block_dist)

        # Relax steer alignment penalty when facing an obstacle or turn
        w_steer = self.w_align_steer if (abs(steer_current) > 0.08 and d_center >= 1.0) else 0.20

        scored_candidates = []
        for c in candidates:
            if c["dist"] < min_allowed_dist:
                continue

            d_cand = c["dist"]
            d_thresh = self.gap_dist_thresh_m
            dist_base = d_cand / max(max_clear_dist, 0.10)
            if d_cand > d_thresh:
                # Slight exponential boost for distances exceeding threshold (open track corridor towards progress)
                excess = d_cand - d_thresh
                dist_factor = dist_base * math.exp(self.gap_dist_exp_k * excess)
            else:
                dist_factor = dist_base

            width_norm = c["aperture"] / 1.00
            steer_diff = abs(c["steer_equiv"] - steer_current)
            straight_diff = abs(c["rel_angle"])

            # Neighboring ToF Zone Width Bonus (0.3x lowest cost / best neighboring zone clearance)
            neighbor_bonus = 0.0
            if tof_readings:
                # Find matching physical zone index for candidate angle
                rel_deg = math.degrees(c["rel_angle"])
                active_rig = FRONT_TOF_SENSOR_RIG
                if rel_deg >= 0.0:
                    z_idx = min(7, max(0, int(round((rel_deg + 6.375) / 11.25))))
                else:
                    z_idx = min(15, max(8, 8 + int(round((-rel_deg + 6.375) / 11.25))))
                
                left_neighbor_dist = tof_readings.get(active_rig[z_idx - 1][0], 0.0) if (z_idx > 0 and z_idx != 8) else 0.0
                right_neighbor_dist = tof_readings.get(active_rig[z_idx + 1][0], 0.0) if (z_idx < 15 and z_idx != 7) else 0.0
                min_neighbor_dist = max(left_neighbor_dist, right_neighbor_dist)
                neighbor_norm = min(TOF_MAX_RANGE_M, min_neighbor_dist) / TOF_MAX_RANGE_M
                neighbor_bonus = 0.30 * self.w_gap_width * neighbor_norm

            # Side clearance alignment bonus:
            # c["rel_angle"] < 0 is left. -sin(rel_angle) > 0 for left targets.
            # If side_diff > 0 (left has longer reading), left targets receive a strong bonus!
            side_bonus = self.w_side_clearance * side_diff * (-math.sin(c["rel_angle"]))

            # Penalize center/straight targets within dynamic angular shadow cone
            center_penalty = 0.0
            if straight_block_penalty > 0.0 and theta_shadow > 0.001 and abs(c["rel_angle"]) < theta_shadow:
                angle_ratio = 1.0 - (abs(c["rel_angle"]) / theta_shadow)
                center_penalty = straight_block_penalty * math.exp(self.scout_straight_exp_k * angle_ratio)

            clear_bonus = self.w_gap_clear if c.get("is_clear", False) else 0.0

            score = (
                self.w_gap_distance * dist_factor
                + self.w_gap_width * width_norm
                + neighbor_bonus
                + side_bonus
                + clear_bonus
                - center_penalty
                - w_steer * steer_diff
                - w_straight * straight_diff
            )
            scored_candidates.append((score, c))

        scored_candidates.sort(key=lambda item: item[0], reverse=True)

        # ----------------------------------------------------------------------
        # 4. SMART DUAL-PATH SELECTION (Primary Racing Line + 1 Smart Challenger)
        # ----------------------------------------------------------------------
        targets = []
        if scored_candidates:
            best_score, c0 = scored_candidates[0]
            tx0, ty0, ap0 = c0["tx"], c0["ty"], c0["aperture"]
            targets.append((tx0, ty0, ap0, bool(c0.get("is_clear", False))))

            if top_k >= 2:
                # Target 1: Smart Challenger Line
                # Select the best distinct corridor opening on the opposite side of
                # the obstacle / centerline or separated by at least alt_min_separation_m.
                # The challenger is scored with alt_aperture_bias weighting safe clearance.
                challenger_candidates = []
                for _, c in scored_candidates:
                    tx, ty, ap = c["tx"], c["ty"], c["aperture"]
                    lat_sep = abs(tx - tx0)
                    ang_sep = abs(c["rel_angle"] - c0["rel_angle"])
                    is_opposite_side = (tx0 < -0.04 and tx > 0.04) or (tx0 > 0.04 and tx < -0.04)
                    min_ang_sep = math.radians(24.0)

                    # Must be separated by minimum distance AND not be an immediately adjacent zone
                    if (lat_sep >= self.alt_min_separation_m or is_opposite_side) and (ang_sep >= min_ang_sep or is_opposite_side):
                        # Compute challenger score with aperture bias
                        d_cand = c["dist"]
                        d_thresh = self.gap_dist_thresh_m
                        dist_base = d_cand / max(max_clear_dist, 0.10)
                        if d_cand > d_thresh:
                            dist_factor = dist_base * math.exp(self.gap_dist_exp_k * (d_cand - d_thresh))
                        else:
                            dist_factor = dist_base

                        width_norm = ap / 1.00
                        steer_diff = abs(c["steer_equiv"] - steer_current)
                        straight_diff = abs(c["rel_angle"])
                        side_bonus_alt = (self.w_side_clearance * 0.45) * side_diff * (-math.sin(c["rel_angle"]))
                        clear_bonus_alt = (self.w_gap_clear * self.alt_aperture_bias) if c.get("is_clear", False) else 0.0
                        center_penalty = 0.0
                        if straight_block_penalty > 0.0 and theta_shadow > 0.001 and abs(c["rel_angle"]) < theta_shadow:
                            angle_ratio = 1.0 - (abs(c["rel_angle"]) / theta_shadow)
                            center_penalty = straight_block_penalty * math.exp(self.scout_straight_exp_k * angle_ratio)

                        score_alt = (
                            self.w_gap_distance * dist_factor
                            + (self.w_gap_width * self.alt_aperture_bias) * width_norm
                            + side_bonus_alt
                            + clear_bonus_alt
                            - center_penalty
                            - w_steer * steer_diff
                            - w_straight * straight_diff
                        )
                        challenger_candidates.append((score_alt, c))

                if challenger_candidates:
                    challenger_candidates.sort(key=lambda item: item[0], reverse=True)
                    best_challenger = challenger_candidates[0][1]
                    targets.append((best_challenger["tx"], best_challenger["ty"], best_challenger["aperture"], bool(best_challenger.get("is_clear", False))))
                else:
                    # Fallback: next distinct candidate by spatial separation >= 15 cm
                    for _, c in scored_candidates:
                        tx, ty, ap = c["tx"], c["ty"], c["aperture"]
                        if math.hypot(tx - tx0, ty - ty0) >= 0.15:
                            targets.append((tx, ty, ap, bool(c.get("is_clear", False))))
                            break

                # Additional targets if top_k > 2 requested
                if top_k > 2:
                    for _, c in scored_candidates:
                        tx, ty, ap = c["tx"], c["ty"], c["aperture"]
                        if any(math.hypot(tx - ex, ty - ey) < 0.18 for (ex, ey, *_) in targets):
                            continue
                        targets.append((tx, ty, ap, bool(c.get("is_clear", False))))
                        if len(targets) >= top_k:
                            break

        # Fallback if no target met threshold
        if not targets:
            best_c = max(candidates, key=lambda x: x["dist"])
            targets = [(best_c["tx"], best_c["ty"], 0.40, bool(best_c.get("is_clear", False)))]

        return targets

