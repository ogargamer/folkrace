"""
================================================================================
  FOLKRACE AUTONOMOUS BRAIN: MASTER COORDINATOR (FRAMEWORK-AGNOSTIC)
================================================================================
  Single authoritative autonomous perception and trajectory optimization brain.
  Executed identically in:
    1. Webots Simulation (120 Hz / 60 Hz harness)
    2. Raspberry Pi 4 Real-World Runner (Core 1 dedicated 60 Hz loop)

  Encapsulates:
    - 30 mm minimum floor ToF perception pre-processor
    - C++ Smart Hybrid Costmap (native AVX2 / ARM64 .so)
    - ToF Gap Scout & Aperture Evaluator
    - Curvilinear Slack-Constrained SL-MPC (Native OSQP solver)
    - SE(2) Forward Lookahead Anchor Pose Projector (cancels ToF & actuator lag)
    - Stuck Recovery State Machine & 5-Step Costmap Escape Arc Evaluator
    - Anti-Wrong-Way Watchdog Sentry & Early Gap Exit Evaluator
================================================================================
"""

import os
import sys
import time
import math
from typing import Dict, List, Optional, Tuple, Any, Union
import numpy as np

# Ensure brain directory is on sys.path only when run standalone (avoid shadowing controller planner_config)
CURR_DIR = os.path.dirname(os.path.abspath(__file__))
if __package__ in (None, "") and CURR_DIR not in sys.path:
    sys.path.insert(0, CURR_DIR)

try:
    from .pose_tracker import PoseTracker, wrap_to_pi
    from .cpp_smart_hybrid_costmap import CppSmartHybridCostmap, SENSOR_NAMES
    from .tof_gap_scout import ToFGapScout
    from .planner_sl_mpc import CurvilinearSLMPC
    from .stuck_recovery_manager import StuckRecoveryManager, StuckRecoveryState
    from .anti_wrong_way_watchdog import AntiWrongWayWatchdog
    from .ramp_detector import RampDetector
    from .tof_health import ToFHealthMonitor
    from .opponent_detector import OpponentDetector
    from .track_flow_mapper import ImuTrackFlowMapper, TrackFlowQuery
    from .traction_estimator import OnlineTractionEstimator
    from .known_track import KnownTrack, guide_params, line_params
    from .robot_ahead import LapRobot, MovingThingTest
    from .race_telemetry import race_drawing, race_state
except ImportError:
    from pose_tracker import PoseTracker, wrap_to_pi
    from cpp_smart_hybrid_costmap import CppSmartHybridCostmap, SENSOR_NAMES
    from tof_gap_scout import ToFGapScout
    from planner_sl_mpc import CurvilinearSLMPC
    from stuck_recovery_manager import StuckRecoveryManager, StuckRecoveryState
    from anti_wrong_way_watchdog import AntiWrongWayWatchdog
    from ramp_detector import RampDetector
    from tof_health import ToFHealthMonitor
    from opponent_detector import OpponentDetector
    from track_flow_mapper import ImuTrackFlowMapper, TrackFlowQuery
    from traction_estimator import OnlineTractionEstimator
    from known_track import KnownTrack, guide_params, line_params
    from robot_ahead import LapRobot, MovingThingTest
    from race_telemetry import race_drawing, race_state

try:
    from .planner_config import (
        BRAKE_FOR_MOVING,
        KNOWN_LINE_PAUSE_S,
        LINE_GUIDE,
        KNOWN_ROBOT_MOVES,
        MOVING_MAX_BRAKE_S,
        MOVING_MIN_SPEED_MPS,
        MOVING_STOP_GAP_M,
        GRID_X_MIN,
        GRID_X_MAX,
        GRID_Y_MIN,
        GRID_Y_MAX,
        GRID_RES,
        R_INFLATION_M,
        V_MIN_CRUISE,
        V_MAX_CRUISE,
        MAX_STEERING_RAD,
        SERVO_MAX_SPEED_RAD_S,
        RECOVERY_REVERSE_DIST_M,
        RECOVERY_REVERSE_SPEED_MPS,
        RECOVERY_CORRECTIVE_180_SPEED_MPS,
        RECOVERY_STEER_ANGLE_RAD,
        RECOVERY_CLEARANCE_EXIT_M,
        RECOVERY_ANY_TOF_EXIT_M,
        RECOVERY_ARC_LOOKAHEAD_M,
        REV_GAP_MEMORY_TAU_S,
        WALL_BRAKE_DECEL,
        OPP_DETECTOR_ENABLED,
        WALL_BRAKE_LAG_S,
        WALL_TURN_RADIUS_M,
        WALL_TURN_ROOM_M,
        WALL_BRAKE_FIRM_DECEL,
        WALL_BRAKE_HOLD_FRAMES,
        BRAKE_DECEL_MAX,
        ACCEL_FWD_MAX,
        ACCEL_FWD_RATIO,
        BRAKE_DECEL_RATIO,
        GRAVITY_G,
        MPC_MU_FRICTION,
        MPC_CENTER_BIAS,
        MPC_MAX_ITER,
        COSTMAP_PERSISTENCE_FRAMES,
        GAP_USE_TRUE_APERTURE,
        USE_PATH_SCOUT,
        PATH_SCOUT_PARAMS,
        WEIGHT_GAP_CENTER,
        SCOUT_OBS_WIDTH_M,
        SCOUT_STRAIGHT_PEN_K,
        SCOUT_STRAIGHT_EXP_K,
        TOF_MAX_RANGE_M,
        TOF_AGE_SHIFT_MAX_S,
        WHEELBASE,
        R_MIN_TURN,
        FLOW_OUTER_SETUP_BIAS,
        FLOW_APEX_BIAS,
        FLOW_GAP_BIAS,
        FLOW_ALT_BIAS,
        FLOW_SPEED_BLEND,
        FLOW_V_CORNER_SCALE,
        FLOW_EXIT_BOOST,
        FLOW_KNOWN_GRIP_BOOST,
        FLOW_TANGENT_GAIN,
        FLOW_LEAD_S,
        SHIELD_MODE,
        SHIELD_CHECK_HORIZON_S,
        SHIELD_SPEED_HORIZON_GAIN,
        SHIELD_EVADE_HORIZON_S,
        SHIELD_SKIP_S_M,
        SHIELD_MID_STEER_FRAC,
        SHIELD_BRAKE_SCALE,
        SHIELD_MIN_ESCAPE_FRAC,
        SHIELD_BUMPER_OFFSET_M,
        SHIELD_MAX_CHECK_DIST_M,
        SHIELD_REV_DIST_M,
        SHIELD_ALT_ARBITRATION,
        SHIELD_REV_CONFIRM_FRAMES,
        TRACTION_EST_ENABLED,
        TRACTION_EST_SHADOW_MODE,
        TRACTION_EST_MU_CLEAN,
        TRACTION_EST_MU_MIN,
        TRACTION_EST_MU_MAX,
        TRACTION_EST_MAX_DOWN_RATE,
        TRACTION_EST_MAX_UP_RATE,
        TRACTION_EST_DOWN_CONFIRM_S,
        TRACTION_EST_UP_CONFIRM_S,
        TRACTION_EST_DOWN_MARGIN,
        TRACTION_EST_UP_MARGIN,
    )
except ImportError:
    from planner_config import (
        BRAKE_FOR_MOVING,
        KNOWN_LINE_PAUSE_S,
        LINE_GUIDE,
        KNOWN_ROBOT_MOVES,
        MOVING_MAX_BRAKE_S,
        MOVING_MIN_SPEED_MPS,
        MOVING_STOP_GAP_M,
        GRID_X_MIN,
        GRID_X_MAX,
        GRID_Y_MIN,
        GRID_Y_MAX,
        GRID_RES,
        R_INFLATION_M,
        V_MIN_CRUISE,
        V_MAX_CRUISE,
        MAX_STEERING_RAD,
        SERVO_MAX_SPEED_RAD_S,
        RECOVERY_REVERSE_DIST_M,
        RECOVERY_REVERSE_SPEED_MPS,
        RECOVERY_CORRECTIVE_180_SPEED_MPS,
        RECOVERY_STEER_ANGLE_RAD,
        RECOVERY_CLEARANCE_EXIT_M,
        RECOVERY_ANY_TOF_EXIT_M,
        RECOVERY_ARC_LOOKAHEAD_M,
        REV_GAP_MEMORY_TAU_S,
        WALL_BRAKE_DECEL,
        OPP_DETECTOR_ENABLED,
        WALL_BRAKE_LAG_S,
        WALL_TURN_RADIUS_M,
        WALL_TURN_ROOM_M,
        WALL_BRAKE_FIRM_DECEL,
        WALL_BRAKE_HOLD_FRAMES,
        BRAKE_DECEL_MAX,
        ACCEL_FWD_MAX,
        ACCEL_FWD_RATIO,
        BRAKE_DECEL_RATIO,
        GRAVITY_G,
        MPC_MU_FRICTION,
        MPC_CENTER_BIAS,
        MPC_MAX_ITER,
        COSTMAP_PERSISTENCE_FRAMES,
        GAP_USE_TRUE_APERTURE,
        USE_PATH_SCOUT,
        PATH_SCOUT_PARAMS,
        WEIGHT_GAP_CENTER,
        SCOUT_OBS_WIDTH_M,
        SCOUT_STRAIGHT_PEN_K,
        SCOUT_STRAIGHT_EXP_K,
        TOF_MAX_RANGE_M,
        TOF_AGE_SHIFT_MAX_S,
        WHEELBASE,
        R_MIN_TURN,
        FLOW_OUTER_SETUP_BIAS,
        FLOW_APEX_BIAS,
        FLOW_GAP_BIAS,
        FLOW_ALT_BIAS,
        FLOW_SPEED_BLEND,
        FLOW_V_CORNER_SCALE,
        FLOW_EXIT_BOOST,
        FLOW_KNOWN_GRIP_BOOST,
        FLOW_TANGENT_GAIN,
        FLOW_LEAD_S,
        SHIELD_MODE,
        SHIELD_CHECK_HORIZON_S,
        SHIELD_SPEED_HORIZON_GAIN,
        SHIELD_EVADE_HORIZON_S,
        SHIELD_SKIP_S_M,
        SHIELD_MID_STEER_FRAC,
        SHIELD_BRAKE_SCALE,
        SHIELD_MIN_ESCAPE_FRAC,
        SHIELD_BUMPER_OFFSET_M,
        SHIELD_MAX_CHECK_DIST_M,
        SHIELD_REV_DIST_M,
        SHIELD_ALT_ARBITRATION,
        SHIELD_REV_CONFIRM_FRAMES,
        TRACTION_EST_ENABLED,
        TRACTION_EST_SHADOW_MODE,
        TRACTION_EST_MU_CLEAN,
        TRACTION_EST_MU_MIN,
        TRACTION_EST_MU_MAX,
        TRACTION_EST_MAX_DOWN_RATE,
        TRACTION_EST_MAX_UP_RATE,
        TRACTION_EST_DOWN_CONFIRM_S,
        TRACTION_EST_UP_CONFIRM_S,
        TRACTION_EST_DOWN_MARGIN,
        TRACTION_EST_UP_MARGIN,
    )

MIN_TOF_PHYSICAL_M = 0.030  # 30 mm minimum floor matching physical VL53L8CX blind zone


class AutonomousBrain:
    """
    Unified, framework-agnostic Autonomous Driving Brain for Folkrace.
    Consumes clean physical sensor readings and produces motion targets.
    """

    def __init__(self, genes: Optional[Dict[str, Any]] = None, disable_alt_solver: bool = False):
        self.disable_alt_solver = bool(disable_alt_solver)
        # 1. Perception & Navigation Engines
        self.r_infl = R_INFLATION_M
        self.costmap = CppSmartHybridCostmap(
            grid_bounds=(GRID_X_MIN, GRID_X_MAX, GRID_Y_MIN, GRID_Y_MAX),
            resolution=GRID_RES,
            r_inflation_m=self.r_infl,
        )
        self.gap_scout = ToFGapScout()
        self.planner = CurvilinearSLMPC(costmap_engine=self.costmap)
        self.planner.costmap = self.costmap

        self.pose_tracker = PoseTracker()

        # 2. Safety State Machines
        self.recovery_manager = StuckRecoveryManager(
            reverse_speed_m_s=RECOVERY_REVERSE_SPEED_MPS,
            forward_speed_m_s=V_MIN_CRUISE,
            corrective_forward_speed_m_s=RECOVERY_CORRECTIVE_180_SPEED_MPS,
            steer_angle_rad=RECOVERY_STEER_ANGLE_RAD,
            clearance_exit_m=RECOVERY_CLEARANCE_EXIT_M,
            any_tof_exit_m=RECOVERY_ANY_TOF_EXIT_M,
            servo_slew_rad_s=SERVO_MAX_SPEED_RAD_S,
            brake_decel_max=BRAKE_DECEL_MAX,
            accel_fwd_max=ACCEL_FWD_MAX,
            arc_lookahead_m=RECOVERY_ARC_LOOKAHEAD_M,
        )
        self.watchdog = AntiWrongWayWatchdog()
        self.watchdog.seed_initial_breadcrumbs(0.0, 0.0, 0.0)
        self.ramp_detector = RampDetector()
        self.tof_health_monitor = ToFHealthMonitor()
        self.opponent_detector = OpponentDetector(enabled=OPP_DETECTOR_ENABLED and not self.disable_alt_solver)
        self.last_tof_health = None
        self.flow_outer_setup_bias = float(FLOW_OUTER_SETUP_BIAS)
        self.flow_apex_bias = float(FLOW_APEX_BIAS)
        self.flow_gap_bias = float(FLOW_GAP_BIAS)
        self.flow_alt_bias = float(FLOW_ALT_BIAS)
        self.flow_speed_blend = float(FLOW_SPEED_BLEND)
        self.flow_v_corner_scale = float(FLOW_V_CORNER_SCALE)
        self.flow_exit_boost = float(FLOW_EXIT_BOOST)
        self.flow_known_grip_boost = float(FLOW_KNOWN_GRIP_BOOST)
        self.flow_tangent_gain = float(FLOW_TANGENT_GAIN)
        self.flow_lead_s = float(FLOW_LEAD_S)
        self.track_flow = ImuTrackFlowMapper(
            v_corner_scale=self.flow_v_corner_scale,
            flow_lead_s=self.flow_lead_s,
            enabled=(not self.disable_alt_solver),
        )
        self.last_flow_query = TrackFlowQuery()
        self.known_track: Optional[KnownTrack] = None  # use_known_track(); None = drive without a map
        self._line_params = line_params({})
        self._guide_params = guide_params({})
        self.line_guide = bool(LINE_GUIDE)
        self.moving_test = MovingThingTest()
        self.lap_robot = LapRobot()
        self.brake_for_moving = bool(BRAKE_FOR_MOVING)
        self.known_robot_moves = bool(KNOWN_ROBOT_MOVES)
        self._line_wait_s = 0.0
        self.line_use = ""              # what the known line did in this step: GUIDES, DRIVES or nothing
        self.braking_for_robot = False  # this step braked for a moving thing instead of reversing
        self.traction_estimator = OnlineTractionEstimator(
            enabled=TRACTION_EST_ENABLED,
            shadow_mode=TRACTION_EST_SHADOW_MODE,
            mu_clean=TRACTION_EST_MU_CLEAN,
            mu_min=TRACTION_EST_MU_MIN,
            mu_max=TRACTION_EST_MU_MAX,
            max_down_rate=TRACTION_EST_MAX_DOWN_RATE,
            max_up_rate=TRACTION_EST_MAX_UP_RATE,
            down_confirm_s=TRACTION_EST_DOWN_CONFIRM_S,
            up_confirm_s=TRACTION_EST_UP_CONFIRM_S,
            down_margin=TRACTION_EST_DOWN_MARGIN,
            up_margin=TRACTION_EST_UP_MARGIN,
        )
        self.last_traction_res: Dict[str, Any] = self.traction_estimator.get_telemetry_dict()

        # 3. Dynamic Tuning Parameters
        self.base_mu = MPC_MU_FRICTION
        self.mu_val = self.base_mu
        self.target_lookahead_m = 2.40
        self.aggr_dist_far = 2.40
        self.aggr_dist_close = 1.00
        self.aggr_min_scale = 0.85
        self.steer_deadband = 0.002
        self.v_cruise_min = V_MIN_CRUISE
        self.v_cruise_max = V_MAX_CRUISE
        self.shield_rev_confirm_frames = max(1, int(SHIELD_REV_CONFIRM_FRAMES))
        self.max_steer_rad = MAX_STEERING_RAD

        # 4. Internal State Memories
        self.step_counter = 0
        self.active_steer = 0.0
        self.cached_target_steer = 0.0
        self.cached_target_speed = 0.0
        self.rate_limited_speed = 0.0
        self.was_recovering = False
        self._vel_stall_timer = 0.0
        self._close_stall_timer = 0.0
        self._shield_rev_streak = 0
        self._post_recovery_grace_s = 0.0
        self._gap_side_mem = 0.0  # +1 = planner's gap was left, -1 = right
        self.wall_turn_room_m = WALL_TURN_ROOM_M
        self.wall_turn_radius_m = WALL_TURN_RADIUS_M
        self.moving_stop_gap_m = MOVING_STOP_GAP_M
        self.moving_min_speed = MOVING_MIN_SPEED_MPS
        self.time_limited = True  # False: solve in full however slow the PC is (the GA runs many simulators at once)
        self.contact_push_s = 0.0  # how long to keep driving into something before reversing
        self._push_time_s = 0.0
        self._firm_braking = False
        self._brake_hold_speed = 0.0
        self._brake_hold_frames = 0
        self.mode_desc = "SL_MPC"
        self.last_aww_status = None
        self.last_gap_info = (0.0, 1.0, 0.50, 0.0)
        self.last_plan_res: Dict[str, Any] = {}
        self.cached_f_tof = TOF_MAX_RANGE_M
        self._clean_tofs: Dict[str, float] = {name: TOF_MAX_RANGE_M for name in SENSOR_NAMES}

        if genes:
            self.configure(genes)
        else:
            try:
                from .planner_config import load_best_genome_genes
            except ImportError:
                from planner_config import load_best_genome_genes
            best_genes, best_path = load_best_genome_genes()
            if best_genes:
                print(f"[AutonomousBrain] Auto-loaded best genome from {best_path}", flush=True)
                self.configure(best_genes)
            elif self.traction_estimator.enabled and not self.traction_estimator.shadow_mode:
                self.set_dynamic_mu(self.traction_estimator.mu_est)

    def use_known_track(self, path: Optional[Any], position: str = "matched") -> None:
        """Drive with a map and racing line from tools/make_track_map.py (path or loaded dict). None = without."""
        self.known_track = KnownTrack(path, position) if path else None
        self.planner.set_guide(None)

    def _guide_with_line(self) -> bool:
        """Hands the planner the line ahead to keep to. False = it plans as without a map."""
        line = None
        if self.known_track.good and self.recovery_manager.state == StuckRecoveryState.NORMAL_DRIVE:
            line = self.known_track.ahead()
        if line is not None:
            line[3][:] *= self._line_params[-1]
        return self.planner.set_guide(line, self._guide_params)

    def _known_line(self, v: float, steer: float, anchor: Tuple[float, float, float], dt: float) -> Optional[Dict[str, Any]]:
        """The plan along the known racing line, None when there is no line, no sure place on it or no free way along it."""
        self._line_wait_s = max(0.0, self._line_wait_s - dt)
        if not self.known_track.good or self.recovery_manager.state != StuckRecoveryState.NORMAL_DRIVE:
            return None
        line = self.known_track.ahead()
        if line is None:
            return None
        line[3][:] *= self._line_params[-1]
        robot_v = self.lap_robot.velocity() if self.known_robot_moves else (0.0, 0.0)
        plan = self.planner.follow_line(line, self._line_params, v, steer, *anchor, self.known_track.unknown(), robot_v)
        if plan is None:
            self._line_wait_s = KNOWN_LINE_PAUSE_S
            return None
        return plan if self._line_wait_s <= 0.0 else None

    def _configure_path_scout(self, genes: Dict[str, Any]) -> bool:
        """Pushes the path scout weights to the native library. False = drive with the ray scout."""
        if not int(genes.get("use_path_scout", USE_PATH_SCOUT)):
            return False
        weights = [float(genes.get(name, default)) for name, default in PATH_SCOUT_PARAMS.items()]
        if self.costmap.set_path_scout_params(weights):
            return True
        print("[AutonomousBrain] Native library has no path scout, using the ray scout. Rebuild it (2_pi4/build_so.sh).", flush=True)
        return False

    def configure(self, genes: Dict[str, Any]) -> None:
        """Applies dynamic tuning parameters or genome weights."""
        if not genes:
            return

        self.base_mu = float(genes.get("mu_friction", MPC_MU_FRICTION))
        self.mu_val = self.base_mu
        self.r_infl = float(genes.get("r_inflation_m", R_INFLATION_M))
        self.target_lookahead_m = float(genes.get("target_lookahead_m", 2.40))
        self.aggr_dist_far = float(genes.get("aggr_dist_far_m", 2.40))
        self.aggr_dist_close = float(genes.get("aggr_dist_close_m", 1.00))
        self.aggr_min_scale = max(0.10, min(1.0, float(genes.get("aggr_min_scale", 0.85))))
        self.steer_deadband = float(genes.get("steer_deadband_rad", 0.002))
        self.v_cruise_min = float(genes.get("v_cruise_min", V_MIN_CRUISE))
        self.v_cruise_max = float(genes.get("v_cruise_max", V_MAX_CRUISE))
        self.wall_turn_room_m = float(genes.get("wall_turn_room_m", WALL_TURN_ROOM_M))
        self.wall_turn_radius_m = float(genes.get("wall_turn_radius_m", WALL_TURN_RADIUS_M))
        self.moving_stop_gap_m = float(genes.get("moving_stop_gap_m", MOVING_STOP_GAP_M))
        self.moving_min_speed = float(genes.get("moving_min_speed_mps", MOVING_MIN_SPEED_MPS))
        self.moving_test.max_brake_s = float(genes.get("moving_max_brake_s", MOVING_MAX_BRAKE_S))
        # A genome may lock less than the chassis limit, so it can be swapped without a rebuild
        self.max_steer_rad = max(0.30, min(MAX_STEERING_RAD, float(genes.get("max_steering_rad", MAX_STEERING_RAD))))
        self.contact_push_s = float(genes.get("contact_push_s", 0.0))
        self._line_params = line_params(genes)
        self._guide_params = guide_params(genes)
        self.line_guide = bool(int(genes.get("line_guide", LINE_GUIDE)))
        self.brake_for_moving = bool(int(genes.get("brake_for_moving", BRAKE_FOR_MOVING)))
        self.known_robot_moves = bool(int(genes.get("known_robot_moves", KNOWN_ROBOT_MOVES)))
        self._push_time_s = 0.0

        self.flow_outer_setup_bias = float(genes.get("flow_outer_setup_bias", FLOW_OUTER_SETUP_BIAS))
        self.flow_apex_bias = float(genes.get("flow_apex_bias", FLOW_APEX_BIAS))
        self.flow_gap_bias = float(genes.get("flow_gap_bias", FLOW_GAP_BIAS))
        self.flow_alt_bias = float(genes.get("flow_alt_bias", FLOW_ALT_BIAS))
        self.flow_speed_blend = float(genes.get("flow_speed_blend", FLOW_SPEED_BLEND))
        self.flow_v_corner_scale = float(genes.get("flow_v_corner_scale", FLOW_V_CORNER_SCALE))
        self.flow_exit_boost = float(genes.get("flow_exit_boost", FLOW_EXIT_BOOST))
        self.flow_known_grip_boost = float(genes.get("flow_known_grip_boost", FLOW_KNOWN_GRIP_BOOST))
        self.flow_tangent_gain = float(genes.get("flow_tangent_gain", FLOW_TANGENT_GAIN))
        self.flow_lead_s = float(genes.get("flow_lead_s", FLOW_LEAD_S))
        _flow_enabled = (not self.disable_alt_solver) and bool(int(genes.get("use_track_flow", 1)))
        self.track_flow = ImuTrackFlowMapper(
            v_corner_scale=self.flow_v_corner_scale,
            brake_decel_scale=float(genes.get("brake_decel_scale", 1.0)),
            flow_lead_s=self.flow_lead_s,
            enabled=_flow_enabled,
        )
        self.last_flow_query = TrackFlowQuery()

        self.costmap = CppSmartHybridCostmap(
            grid_bounds=(GRID_X_MIN, GRID_X_MAX, GRID_Y_MIN, GRID_Y_MAX),
            resolution=GRID_RES,
            r_inflation_m=self.r_infl,
        )
        if hasattr(self.costmap, "set_advanced_params"):
            self.costmap.set_advanced_params(
                persistence_frames=int(genes.get("costmap_persistence", COSTMAP_PERSISTENCE_FRAMES)),
                fix_yaw_sign=int(genes.get("fix_yaw_sign", 1)),
                use_true_aperture=int(genes.get("use_true_aperture", GAP_USE_TRUE_APERTURE)),
                w_gap_center=float(genes.get("w_gap_center", WEIGHT_GAP_CENTER)),
            )

        self.gap_scout = ToFGapScout(
            w_gap_distance=float(genes.get("w_gap_distance", 3.50)),
            w_gap_width=float(genes.get("w_gap_width", 2.00)),
            w_align_steer=float(genes.get("w_gap_steer", 0.80)),
            w_align_straight=float(genes.get("w_gap_straight", 0.40)),
            w_side_clearance=float(genes.get("w_side_clearance", 2.80)),
            gap_dist_exp_k=float(genes.get("gap_dist_exp_k", 0.60)),
            gap_dist_thresh_m=float(genes.get("gap_dist_thresh_m", 0.95)),
            alt_min_separation_m=float(genes.get("alt_min_separation_m", 0.25)),
            alt_aperture_bias=float(genes.get("alt_aperture_bias", 1.80)),
            scout_obs_width_m=float(genes.get("scout_obs_width_m", SCOUT_OBS_WIDTH_M)),
            scout_block_dist_m=float(genes.get("scout_block_dist_m", self.target_lookahead_m)),
            scout_straight_pen_k=float(genes.get("scout_straight_pen_k", SCOUT_STRAIGHT_PEN_K)),
            scout_straight_exp_k=float(genes.get("scout_straight_exp_k", SCOUT_STRAIGHT_EXP_K)),
            w_gap_clear=float(genes.get("w_gap_clear", genes.get("alt_lookahead_depth_weight", 3.00))),
            use_path_scout=self._configure_path_scout(genes),
        )

        self.shield_rev_confirm_frames = max(
            1, int(genes.get("shield_rev_confirm_frames", SHIELD_REV_CONFIRM_FRAMES))
        )
        _sh_mode = int(genes.get("shield_mode", SHIELD_MODE))
        _sh_alt_arb = genes.get("shield_alt_arbitration", None)
        if _sh_alt_arb is None:
            _sh_alt_arb = int(SHIELD_ALT_ARBITRATION) if _sh_mode == 2 else 0

        self.planner = CurvilinearSLMPC(
            costmap_engine=self.costmap,
            horizon_N=int(genes.get("horizon_N", 30)),
            dt=float(genes.get("dt", 0.016667)),
            q_progress=float(genes.get("q_progress", 8.00)),
            q_cte=float(genes.get("q_cte", 18.00)),
            q_heading=float(genes.get("q_heading", 8.00)),
            r_steer=float(genes.get("r_steer", 5.00)),
            r_accel=float(genes.get("r_accel", 2.00)),
            r_steer_rate=float(genes.get("r_steer_rate", 10.00)),
            mu_friction=self.mu_val,
            v_corner_factor=float(genes.get("v_corner_factor", 0.95)),
            v_cruise_max=self.v_cruise_max,
            v_cruise_min=self.v_cruise_min,
            alt_switch_hysteresis=float(genes.get("alt_switch_hysteresis", 15.00)),
            alt_min_separation_m=float(genes.get("alt_min_separation_m", 0.25)),
            alt_aperture_bias=float(genes.get("alt_aperture_bias", 1.80)),
            w_gap_clear=float(genes.get("w_gap_clear", 5.00)),
            center_bias=float(genes.get("center_bias", MPC_CENTER_BIAS)),
            track_width_cap_m=float(genes.get("track_width_cap_m", 1.25)),
            corner_outer_bias=float(genes.get("corner_outer_bias", 0.0)),
            inner_corner_margin_m=float(genes.get("inner_corner_margin_m", 0.0)),
            blind_turn_kappa=float(genes.get("blind_turn_kappa", 0.0)),
            brake_decel_scale=float(genes.get("brake_decel_scale", 1.0)),
            narrow_corridor_v_gain=float(genes.get("narrow_corridor_v_gain", 0.0)),
            use_corridor_flow=int(genes.get("use_corridor_flow", 0)),
            fix_yaw_sign=int(genes.get("fix_yaw_sign", 1)),
            mpc_v_nom_min=float(genes.get("mpc_v_nom_min", 1.20)),
            mpc_max_iter=int(genes.get("mpc_max_iter", MPC_MAX_ITER)),
            flow_outer_setup_bias=self.flow_outer_setup_bias,
            flow_apex_bias=self.flow_apex_bias,
            flow_speed_blend=self.flow_speed_blend,
            flow_exit_boost=self.flow_exit_boost,
            flow_tangent_gain=self.flow_tangent_gain,
            flow_known_grip_boost=self.flow_known_grip_boost,
            flow_alt_bias=self.flow_alt_bias,
            shield_mode=_sh_mode,
            shield_check_horizon_s=float(genes.get("shield_check_horizon_s", SHIELD_CHECK_HORIZON_S)),
            shield_speed_horizon_gain=float(genes.get("shield_speed_horizon_gain", SHIELD_SPEED_HORIZON_GAIN)),
            shield_evade_horizon_s=float(genes.get("shield_evade_horizon_s", SHIELD_EVADE_HORIZON_S)),
            shield_skip_s_m=float(genes.get("shield_skip_s_m", SHIELD_SKIP_S_M)),
            shield_mid_steer_frac=float(genes.get("shield_mid_steer_frac", SHIELD_MID_STEER_FRAC)),
            shield_brake_scale=float(genes.get("shield_brake_scale", SHIELD_BRAKE_SCALE)),
            shield_min_escape_frac=float(genes.get("shield_min_escape_frac", SHIELD_MIN_ESCAPE_FRAC)),
            shield_bumper_offset_m=float(genes.get("shield_bumper_offset_m", SHIELD_BUMPER_OFFSET_M)),
            shield_max_check_dist_m=float(genes.get("shield_max_check_dist_m", SHIELD_MAX_CHECK_DIST_M)),
            shield_rev_dist_m=float(genes.get("shield_rev_dist_m", SHIELD_REV_DIST_M)),
            shield_alt_arbitration=int(_sh_alt_arb),
        )
        self.planner.costmap = self.costmap
        self.planner.single_line = self.gap_scout.use_path_scout

        rec_steer = min(self.max_steer_rad, float(genes.get("recovery_steer_angle_rad", RECOVERY_STEER_ANGLE_RAD)))
        r_min_turn = WHEELBASE / max(0.01, math.tan(abs(rec_steer)))
        rec_speed = min(RECOVERY_REVERSE_SPEED_MPS, float(math.sqrt(max(0.01, self.mu_val * 9.81 * r_min_turn))))
        if "recovery_reverse_speed" in genes:
            rec_speed = float(genes["recovery_reverse_speed"])
        rec_fwd_speed = float(math.sqrt(max(0.01, 0.90 * self.mu_val * 9.81 * r_min_turn)))

        self.recovery_manager = StuckRecoveryManager(
            reverse_speed_m_s=rec_speed,
            corrective_forward_speed_m_s=rec_fwd_speed,
            steer_angle_rad=rec_steer,
            clearance_exit_m=float(genes.get("recovery_clearance_exit_m", RECOVERY_CLEARANCE_EXIT_M)),
            any_tof_exit_m=float(genes.get("recovery_any_tof_exit_m", RECOVERY_ANY_TOF_EXIT_M)),
            servo_slew_rad_s=SERVO_MAX_SPEED_RAD_S,
            brake_decel_max=BRAKE_DECEL_MAX,
            accel_fwd_max=ACCEL_FWD_MAX,
            arc_lookahead_m=float(genes.get("recovery_arc_lookahead_m", RECOVERY_ARC_LOOKAHEAD_M)),
            reverse_dist_m=float(genes.get("recovery_reverse_dist_m", RECOVERY_REVERSE_DIST_M)),
            mu_friction=self.mu_val,
        )

        # Configure Online Traction (mu) Estimator
        def _parse_bool(val: Any, default: bool) -> bool:
            if val is None:
                return default
            if isinstance(val, bool):
                return val
            if isinstance(val, (int, float)):
                return bool(int(val))
            return str(val).strip().lower() in ("1", "true", "yes", "on")

        self.traction_estimator = OnlineTractionEstimator(
            enabled=_parse_bool(genes.get("traction_est_enabled"), TRACTION_EST_ENABLED),
            shadow_mode=_parse_bool(genes.get("traction_est_shadow_mode"), TRACTION_EST_SHADOW_MODE),
            mu_clean=float(genes.get("traction_mu_clean", TRACTION_EST_MU_CLEAN)),
            mu_min=float(genes.get("traction_mu_min", TRACTION_EST_MU_MIN)),
            mu_max=float(genes.get("traction_mu_max", TRACTION_EST_MU_MAX)),
            max_down_rate=float(genes.get("traction_max_down_rate", TRACTION_EST_MAX_DOWN_RATE)),
            max_up_rate=float(genes.get("traction_max_up_rate", TRACTION_EST_MAX_UP_RATE)),
            down_confirm_s=float(genes.get("traction_down_confirm_s", TRACTION_EST_DOWN_CONFIRM_S)),
            up_confirm_s=float(genes.get("traction_up_confirm_s", TRACTION_EST_UP_CONFIRM_S)),
            down_margin=float(genes.get("traction_down_margin", TRACTION_EST_DOWN_MARGIN)),
            up_margin=float(genes.get("traction_up_margin", TRACTION_EST_UP_MARGIN)),
        )
        self.last_traction_res = self.traction_estimator.get_telemetry_dict()
        if self.traction_estimator.enabled and not self.traction_estimator.shadow_mode:
            self.set_dynamic_mu(self.traction_estimator.mu_est)

    def reset_traction_estimator(self, mu_clean: Optional[float] = None) -> None:
        """Resets online traction estimator to clean-tire grip (called on heat start / reset)."""
        self.traction_estimator.reset(mu_clean=mu_clean)
        self.last_traction_res = self.traction_estimator.get_telemetry_dict()
        if self.traction_estimator.enabled and not self.traction_estimator.shadow_mode:
            self.set_dynamic_mu(self.traction_estimator.mu_est)
        else:
            self.set_dynamic_mu(self.base_mu)

    def set_dynamic_mu(self, new_mu: float) -> None:
        """Dynamically updates the effective tire-road friction coefficient."""
        self.mu_val = float(new_mu)
        if hasattr(self.planner, "set_dynamic_mu"):
            self.planner.set_dynamic_mu(new_mu)
        if hasattr(self.recovery_manager, "mu_friction"):
            self.recovery_manager.mu_friction = float(new_mu)
            r_min_turn = WHEELBASE / max(0.01, math.tan(max(0.01, abs(self.recovery_manager.steer_angle))))
            self.recovery_manager.corrective_forward_speed = float(
                math.sqrt(max(0.01, 0.90 * self.mu_val * 9.81 * r_min_turn))
            )

    def _limit_speed_for_wall(self, target: float, v: float, f_tof: float, xg: float, yg: float) -> float:
        """Caps the forward speed target so the car can slow to turning speed before the wall ahead.

        Only the free distance toward a gap that lies nearly straight ahead counts as open road.
        While real braking is needed, the target is also kept from jumping back up for a few frames.
        """
        gap_ang = abs(math.degrees(math.atan2(xg, max(0.01, yg))))
        ahead_w = max(0.0, min(1.0, (40.0 - gap_ang) / 25.0))  # 1 up to 15 deg off center, 0 from 40 deg
        d_free = f_tof + ahead_w * max(0.0, math.hypot(xg, yg) - f_tof)

        v = max(0.0, v)
        r_turn = max(R_MIN_TURN, self.wall_turn_radius_m)
        v_turn = max(self.v_cruise_min, math.sqrt(0.90 * self.mu_val * GRAVITY_G * r_turn))
        room = max(0.0, d_free - self.wall_turn_room_m - v * WALL_BRAKE_LAG_S)
        need = (v * v - v_turn * v_turn) / (2.0 * max(0.05, room))
        self._firm_braking = need >= WALL_BRAKE_FIRM_DECEL

        target = min(target, math.sqrt(v_turn * v_turn + 2.0 * WALL_BRAKE_DECEL * room))
        if need >= WALL_BRAKE_DECEL:
            # Ask for the needed force directly: the ESP32 brakes with speed error / 0.12 s
            target = min(target, max(self.v_cruise_min, v - 0.12 * min(7.85, need)))

        if not self._firm_braking:
            self._brake_hold_frames = 0
            return target
        if self._brake_hold_frames > 0 and target > self._brake_hold_speed:
            self._brake_hold_frames -= 1
            return self._brake_hold_speed
        if target < v - 0.15:
            self._brake_hold_speed = target
            self._brake_hold_frames = WALL_BRAKE_HOLD_FRAMES
        else:
            self._brake_hold_frames = 0
        return target

    def reset_idle(self) -> None:
        """Resets transient run state between runs while preserving learned TrackFlow and KnownTrack."""
        self.costmap.clear()
        self.costmap.reset_path_scout()
        self.pose_tracker.reset()
        self.recovery_manager.reset()
        self.watchdog.reset(seed_pose=(0.0, 0.0, 0.0))
        self.ramp_detector.reset()
        self.moving_test.reset()
        self.lap_robot.reset()
        self.track_flow.mark_manual_pause()
        if hasattr(self.planner, "reset_active_target"):
            self.planner.reset_active_target()
        self.active_steer = 0.0
        self.cached_target_steer = 0.0
        self.cached_target_speed = 0.0
        self.rate_limited_speed = 0.0
        self._vel_stall_timer = 0.0
        self._close_stall_timer = 0.0
        self._shield_rev_streak = 0
        self._post_recovery_grace_s = 0.0
        self._gap_side_mem = 0.0
        self._push_time_s = 0.0
        self._firm_braking = False
        self._brake_hold_speed = 0.0
        self._brake_hold_frames = 0
        self._line_wait_s = 0.0

    def reset(self, start_pose: Tuple[float, float, float] = (0.0, 0.0, 0.0)) -> None:
        """Resets all internal filters, costmap, pose tracker, and recovery state machines."""
        self.costmap.clear()
        self.costmap.reset_path_scout()
        self.pose_tracker.reset(start_pose[0], start_pose[1], start_pose[2])
        self.recovery_manager.reset()
        self.watchdog.reset(seed_pose=start_pose)
        self.ramp_detector.reset()
        self.tof_health_monitor.reset()
        self.opponent_detector.reset()
        self.last_tof_health = None
        self.track_flow.reset()
        if self.known_track is not None:
            self.known_track.reset()
        self.moving_test.reset()
        self.lap_robot.reset()
        self._line_wait_s = 0.0
        self.last_flow_query = TrackFlowQuery()
        if hasattr(self.costmap, "set_track_flow"):
            self.costmap.set_track_flow(0.0, 0.0)
        if hasattr(self.planner, "set_track_flow_state"):
            self.planner.set_track_flow_state(0.0, 0.0, 0.0, 0.0, 0.0, 10.0, 0.0)
        self.last_aww_status = None
        if hasattr(self.planner, "reset_active_target"):
            self.planner.reset_active_target()
        self.step_counter = 0
        self.active_steer = 0.0
        self.cached_target_steer = 0.0
        self.cached_target_speed = 0.0
        self.rate_limited_speed = 0.0
        self.was_recovering = False
        self._vel_stall_timer = 0.0
        self._close_stall_timer = 0.0
        self._shield_rev_streak = 0
        self._post_recovery_grace_s = 0.0
        self._gap_side_mem = 0.0  # +1 = planner's gap was left, -1 = right
        self._push_time_s = 0.0
        self._firm_braking = False
        self._brake_hold_speed = 0.0
        self._brake_hold_frames = 0
        self.mode_desc = "SL_MPC"
        self.cached_f_tof = TOF_MAX_RANGE_M
        self.reset_traction_estimator()

    def _chip_motion(
        self, tof_age_s: Optional[List[float]], v_est: float, yaw_rate: float, dt: float
    ) -> Optional[List[float]]:
        """Robot pose (x, y, yaw) at each ToF chip's measurement, relative to the pose the costmap is drawn for.

        Only the difference between the chips: the planner already allows for the common delay.
        """
        if tof_age_s is None:
            return None
        map_age = self.pose_tracker.tof_latency_steps * dt
        out: List[float] = []
        for age in tof_age_s:
            older = max(-TOF_AGE_SHIFT_MAX_S, min(TOF_AGE_SHIFT_MAX_S, age - map_age))
            fwd, yaw = -v_est * older, -yaw_rate * older
            out += (-fwd * math.sin(0.5 * yaw), fwd * math.cos(0.5 * yaw), yaw)
        return out

    def step(
        self,
        tof_readings: Union[Dict[str, float], List[float]],
        v_est: float,
        steer_actual_rad: float,
        gyro_z_rad_s: float,
        dt: float = 0.016667,
        sim_time_s: float = 0.0,
        ground_truth_pose: Optional[Tuple[float, float, float]] = None,
        full_telemetry: bool = True,
        pitch_rad: float = 0.0,
        roll_rad: float = 0.0,
        imu_yaw_rad: Optional[float] = None,
        accel_fwd: Optional[float] = None,
        accel_lat: Optional[float] = None,
        slip_state: Optional[str] = None,
        tof_age_s: Optional[List[float]] = None,
    ) -> Tuple[float, float, Dict[str, Any]]:
        """
        Executes one full autonomous perception and trajectory optimization step (typically @ 60 Hz).

        Args:
            tof_readings: 16-channel ToF ranges (either as dict name->meters or list of 16 floats).
            v_est: Current fused forward velocity estimate (m/s).
            steer_actual_rad: Current active steering angle of the front wheels (radians).
            gyro_z_rad_s: Current body yaw rate around Z-axis (rad/s).
            dt: Timestep duration in seconds (default 1/60s = 0.016667s).
            sim_time_s: Current wall or simulation timestamp in seconds.
            ground_truth_pose: Optional (x, y, yaw) from simulator supervisor for global tracking.
            full_telemetry: If False, skips constructing high-allocation trajectory arrays (lean fast-path).
            tof_age_s: Time since each of the 4 ToF chips measured (chip = channel // 4). None = all TOF_LATENCY_S ago.

        Returns:
            Tuple[float, float, Dict[str, Any]]:
              - cmd_speed_mps: Commanded forward linear velocity (m/s).
              - cmd_steer_rad: Commanded virtual center steering angle (radians).
              - telemetry: Comprehensive or lean telemetry dictionary for logging/GUI.
        """
        t_start = time.perf_counter()
        self.step_counter += 1
        prev_steer_cmd = self.cached_target_steer

        # 1. Perception Pre-Processing & 30mm Blind-Zone Clamping (In-Place Mutation)
        # Values <= 0.0 mean an offline sensor. The health monitor holds side sensors briefly across
        # blips and zeroes sensors that look blind; the costmap leaves zeroed rays as blind space that
        # the gap scout will not treat as open.
        if isinstance(tof_readings, (list, tuple)):
            raw16 = [float(tof_readings[i]) if i < len(tof_readings) else TOF_MAX_RANGE_M for i in range(16)]
        else:
            raw16 = [float(tof_readings.get(name, TOF_MAX_RANGE_M)) for name in SENSOR_NAMES]
        tof_health = self.tof_health_monitor.update(raw16, v_est, dt, self.v_cruise_min)
        self.last_tof_health = tof_health
        clean_tofs = self._clean_tofs
        for i, name in enumerate(SENSOR_NAMES):
            val = tof_health.ranges[i]
            if val <= 0.0 or math.isnan(val):
                clean_tofs[name] = 0.0
            else:
                clean_tofs[name] = max(MIN_TOF_PHYSICAL_M, min(TOF_MAX_RANGE_M, val))

        # At 12.0 deg outwards, ch 1 (left_15.4deg: -0.75..+10.5 deg) and ch 9 (right_15.4deg: -10.5..+0.75 deg)
        # are the center-crossing straight-ahead zones (ch 0/8 point outwards at +/-6.4 deg).
        _f_vals = [
            clean_tofs.get("tof_front_left_15.4deg", TOF_MAX_RANGE_M),
            clean_tofs.get("tof_front_right_15.4deg", TOF_MAX_RANGE_M),
        ]
        _valid_f = [v for v in _f_vals if v > 0.0]
        f_tof = min(_valid_f) if _valid_f else TOF_MAX_RANGE_M
        self.cached_f_tof = f_tof

        # 2. Dead-Reckoning Odometry Update
        self.pose_tracker.update_odometry(
            v_est=v_est, yaw_rate=gyro_z_rad_s, dt=dt, imu_yaw_rad=imu_yaw_rad
        )
        nav_pose = ground_truth_pose if ground_truth_pose is not None else (self.pose_tracker.x, self.pose_tracker.y, self.pose_tracker.yaw)

        # 2b. IMU Track-Flow Recording, Loop Closure & Multi-Lap Lookahead (100% onboard IMU + encoders)
        is_reversing = (self.recovery_manager.state != StuckRecoveryState.NORMAL_DRIVE)
        prev_ww = bool(self.last_aww_status and self.last_aww_status.is_wrong_way)
        # Headings go in as raw IMU yaw: the local frame is re-zeroed on every stop, the learned map is not.
        flow_frame = self.pose_tracker.imu_frame_offset
        flow_q = self.track_flow.update(
            v_est=v_est,
            yaw_rad=wrap_to_pi(self.pose_tracker.yaw - flow_frame),
            gyro_z_rad_s=gyro_z_rad_s,
            x_odom=self.pose_tracker.x,
            y_odom=self.pose_tracker.y,
            dt=dt,
            sim_time_s=sim_time_s,
            pitch_rad=pitch_rad,
            is_recovering=is_reversing,
            is_wrong_way=prev_ww,
            mu_friction=self.mu_val,
            front_clear_m=f_tof,
        )
        self.last_flow_query = flow_q

        # 2c. Opponent detection at the pose the ToF frame was measured at. Reported only, does not steer yet.
        # Zones that tof_health filled in or held are guesses, so they go in as offline.
        tof_pose = self.pose_tracker.pose_history[0]
        since_tof = math.hypot(self.pose_tracker.x - tof_pose[0], self.pose_tracker.y - tof_pose[1])
        true_tofs = [r if r == h else 0.0 for r, h in zip(raw16, tof_health.ranges)]
        self.opponent_detector.update(
            true_tofs, tof_pose, v_est, dt, pitch_rad, blocked=is_reversing,
            place=(wrap_to_pi(tof_pose[2] - flow_frame), flow_q.s_m - since_tof, flow_q.confidence, flow_q.lap_length_m),
        )

        # 2d. Own place on the map made before the race, if there is one
        chip_motion = self._chip_motion(tof_age_s, v_est, gyro_z_rad_s, dt)
        if self.known_track is not None:
            self.known_track.update(
                true_tofs, tof_pose,
                wrap_to_pi(tof_pose[2] - flow_frame), v_est, None if chip_motion is None else np.reshape(chip_motion, (4, 3)),
                pitch=pitch_rad, odom_now=(self.pose_tracker.x, self.pose_tracker.y, self.pose_tracker.yaw),
            )
        self.moving_test.update(true_tofs, tof_pose, dt, known_track=self.known_track, pitch_rad=pitch_rad)
        self.lap_robot.update(self.known_track, v_est, dt)

        # Phase-aware & traffic-gated gap bias direction:
        # - Attenuate smoothly when an obstacle/opponent is very close ahead (f_tof < 0.75 m)
        #   so reactive evasion ALWAYS wins over track-flow bias in head-on traffic!
        # - Approaching blind corner (f_tof < 1.65 m) or imminent turn (|k_near| > 0.30): favor known turn direction
        # - Long open straight: gently favor outside setup (-0.30 * approach_setup) or stay neutral at X-crossings
        flow_signal_dir = 0.0
        if flow_q.confidence > 0.15:
            traffic_gate = max(0.0, min(1.0, (f_tof - 0.45) / 0.35))
            if f_tof < 1.65 or abs(flow_q.kappa_near) > 0.30:
                flow_signal_dir = flow_q.turn_sign_ahead * flow_q.confidence * traffic_gate
            elif abs(flow_q.approach_setup_signal) > 0.10:
                flow_signal_dir = -0.30 * flow_q.approach_setup_signal * flow_q.confidence * traffic_gate
            flow_signal_dir = max(-1.0, min(1.0, flow_signal_dir))

        if hasattr(self.costmap, "set_track_flow"):
            self.costmap.set_track_flow(self.flow_gap_bias, flow_signal_dir)
        if hasattr(self.planner, "set_track_flow_state"):
            self.planner.set_track_flow_state(
                confidence=flow_q.confidence,
                kappa_near=flow_q.kappa_near,
                kappa_mid=flow_q.kappa_mid,
                approach_setup=flow_q.approach_setup_signal,
                exit_straightness=flow_q.exit_straightness,
                v_limit_mps=flow_q.v_flow_limit_mps,
                flow_signal_dir=flow_signal_dir,
            )

        # 3. C++ Smart Hybrid Costmap Processing
        t_map_0 = time.perf_counter()
        need_unknown = (getattr(self.watchdog, "mode", "DISABLED") != "DISABLED")
        self.costmap.set_sensor_motion(chip_motion)
        prob_map, hazard_mask, map_ms = self.costmap.process_tof_frame(
            clean_tofs, need_prob_map=full_telemetry, need_unknown_mask=need_unknown
        )
        t_map_ms = (time.perf_counter() - t_map_0) * 1000.0

        # 4. 3-Step Composite SE(2) Forward Lookahead Anchor Projection
        (dx_3, dy_3, delta_yaw_3), v_3, steer_3 = self.pose_tracker.compute_projected_anchor(
            v_current=v_est,
            steer_current=steer_actual_rad,
            steer_target=self.cached_target_steer,
            dt=dt,
            is_reversing=is_reversing,
            yaw_rate=gyro_z_rad_s,
        )

        # 5. Gap Scouting from Projected Anchor
        t_scout_0 = time.perf_counter()
        pose = (self.pose_tracker.x, self.pose_tracker.y, self.pose_tracker.yaw)
        xg, yg, width, theta_g = self.gap_scout.scout_gap(
            tof_readings=clean_tofs,
            hazard_mask=hazard_mask,
            costmap_obj=self.costmap,
            target_lookahead_m=self.target_lookahead_m,
            steer_current=steer_3,
            prob_map=prob_map if full_telemetry else None,
            anchor_x=dx_3,
            anchor_y=dy_3,
            anchor_yaw=delta_yaw_3,
            pose=pose,
            speed=v_est,
            mu=self.mu_val,
            max_steer_rad=self.max_steer_rad,
        )
        t_scout_ms = (time.perf_counter() - t_scout_0) * 1000.0
        self.last_gap_info = (xg, yg, width, theta_g)

        # 6. Curvilinear SL-MPC Trajectory Optimization
        t_plan_0 = time.perf_counter()
        plan_res, guided = None, False
        if self.known_track is not None:
            if self.line_guide:
                guided = self._guide_with_line()
            else:
                self.planner.set_guide(None)
                plan_res = self._known_line(v_3, steer_3, (dx_3, dy_3, delta_yaw_3), dt)
        on_line = guided or plan_res is not None
        self.line_use = "GUIDES" if guided else "DRIVES" if on_line else ""
        plan_res = plan_res or self.planner.plan(
            xg=xg,
            yg=yg,
            theta_g=theta_g,
            aperture_width=width,
            v_current=v_3,
            steer_current=steer_3,
            yaw_rate_current=gyro_z_rad_s,
            extra_targets=(None if self.disable_alt_solver else getattr(self.gap_scout, "last_targets", None)),
            x0=dx_3,
            y0=dy_3,
            psi0=delta_yaw_3,
            t_frame_start=t_start if self.time_limited else None,
            pitch_rad=pitch_rad,
            full_telemetry=full_telemetry,
        )
        t_plan_ms = (time.perf_counter() - t_plan_0) * 1000.0
        self.last_plan_res = plan_res
        if self.planner.single_line and plan_res.get("winner_id") == 1:
            x_alt, y_alt = self.gap_scout.last_targets[1][:2]
            self.costmap.set_path_scout_target(x_alt, y_alt, pose)

        raw_target_steer = float(plan_res.get("cmd_steer_rad", 0.0))
        raw_target_speed = float(plan_res.get("cmd_speed_mps", self.v_cruise_min))

        min_fwd_dist = f_tof

        # 6b. Remember which side the gap was on: after an impact the live view is mostly wall
        if (
            self.recovery_manager.state == StuckRecoveryState.NORMAL_DRIVE
            and v_est > 0.30
            and width > 0.0
            and abs(xg) > 1e-3
        ):
            side_now = max(-1.0, min(1.0, -xg / 0.60))
            self._gap_side_mem += min(1.0, dt / REV_GAP_MEMORY_TAU_S) * (side_now - self._gap_side_mem)

        # 6c. Brake in time for a wall or slower rival ahead
        if not on_line:  # the line's speeds know the wall already
            raw_target_speed = self._limit_speed_for_wall(raw_target_speed, v_est, f_tof, xg, yg)
        else:
            if (
                self.known_robot_moves
                and self.lap_robot.found
                and self.lap_robot.unseen_s <= 0.15
                and (f_tof < 0.90 or self.lap_robot.gap < 0.70)
            ):
                d_follow = max(0.0, self.lap_robot.gap - 0.25)
                v_follow = math.sqrt(max(0.0, self.lap_robot.speed) ** 2 + 2.0 * WALL_BRAKE_DECEL * d_follow)
                raw_target_speed = min(raw_target_speed, max(self.v_cruise_min * 0.7, v_follow))
            if (not self.ramp_detector.is_on_ramp and f_tof < 0.35) or f_tof < 0.22:
                raw_target_speed = self._limit_speed_for_wall(raw_target_speed, v_est, f_tof, xg, yg)
            self._firm_braking = True

        # 7. Candidate Gap Scout Target for Early Exit (primary target only — what SL-MPC will execute)
        candidate_gaps = []
        if min_fwd_dist >= 0.50:
            raw_targets = getattr(self.gap_scout, "last_targets", []) or []
            if raw_targets:
                tgt = raw_targets[0]
                if isinstance(tgt, (list, tuple)) and len(tgt) >= 2:
                    gx_c, gy_c = float(tgt[0]), float(tgt[1])
                    tgt_corr_yaw = getattr(self.recovery_manager, "target_corrective_yaw", None)
                    gap_aligned = True
                    if tgt_corr_yaw is not None and math.hypot(gx_c, gy_c) > 1e-3:
                        gap_world_yaw = wrap_to_pi(nav_pose[2] - math.atan2(gx_c, gy_c))
                        gap_aligned = abs(wrap_to_pi(tgt_corr_yaw - gap_world_yaw)) <= math.radians(35.0)
                    if gap_aligned:
                        candidate_gaps.append((gx_c, gy_c))

        # 8. Anti-Wrong-Way Watchdog (Detection before recovery arbitration; recording deferred until post-recovery speed/state settle)
        if getattr(self.watchdog, "mode", "DISABLED") != "DISABLED":
            known_ww = False
            known_fwd_veto = False
            known_tgt_yaw = None
            if self.known_track is not None:
                known_err = self.known_track.heading_error()
                if known_err is not None:
                    # Reject marginal KnownTrack re-localization against a confident forward TrackFlow lock
                    marginal_vs_flow = (
                        flow_q.forward_veto
                        and flow_q.confidence >= 0.75
                        and self.known_track.fit < 0.75
                    )
                    known_ww = (abs(known_err) >= math.radians(115.0)) and not marginal_vs_flow
                    known_fwd_veto = abs(known_err) <= math.radians(65.0)
                    known_tgt_yaw = wrap_to_pi(nav_pose[2] - known_err)
            aww_status = self.watchdog.update(
                x=nav_pose[0],
                y=nav_pose[1],
                yaw=nav_pose[2],
                v_est=v_est,
                yaw_rate=gyro_z_rad_s,
                cached_tofs=clean_tofs,
                now_s=sim_time_s,
                hazard_mask=hazard_mask,
                state=self.recovery_manager.state,
                candidate_gaps=candidate_gaps,
                costmap_obj=self.costmap,
                unknown_mask=self.costmap.unknown_mask,
                dt=dt,
                record_breadcrumbs=False,
                track_flow_wrong_way=flow_q.wrong_way_detected,
                track_flow_ww_conf=flow_q.wrong_way_conf,
                track_flow_target_yaw=(
                    wrap_to_pi(flow_q.wrong_way_target_yaw + flow_frame)
                    if flow_q.wrong_way_target_yaw is not None else None
                ),
                track_flow_forward_veto=flow_q.forward_veto,
                known_track_wrong_way=known_ww,
                known_track_target_yaw=known_tgt_yaw,
                known_track_forward_veto=known_fwd_veto,
            )
            self.last_aww_status = aww_status

            if aww_status.pending_wrong_way and not aww_status.is_wrong_way and self.recovery_manager.state == StuckRecoveryState.NORMAL_DRIVE:
                raw_target_speed = min(raw_target_speed, 0.0)

            if aww_status.is_wrong_way and self.recovery_manager.state == StuckRecoveryState.NORMAL_DRIVE:
                self.track_flow.notify_wrong_way_triggered(
                    sim_time_s=sim_time_s,
                    from_track_flow=(aww_status.detected_by_option == "TIER_2_TRACK_FLOW"),
                )
                tgt_yaw = aww_status.target_recovery_yaw if aww_status.target_recovery_yaw is not None else wrap_to_pi(nav_pose[2] + math.pi)
                yaw_diff = wrap_to_pi(tgt_yaw - nav_pose[2])
                arc_cl = self.recovery_manager.evaluate_costmap_escape_arcs(hazard_mask, self.costmap)
                is_l_pin, is_r_pin = self.recovery_manager.evaluate_pinned_state(hazard_mask, self.costmap, clean_tofs)
                open_side = self.recovery_manager.resolve_open_side(
                    arc_clearance=arc_cl,
                    cached_tofs=clean_tofs,
                    heading_err=yaw_diff,
                    is_left_pinned=is_l_pin,
                    is_right_pinned=is_r_pin,
                )
                self.recovery_manager.trigger_corrective_180(
                    target_yaw=tgt_yaw,
                    steer_sign=open_side,
                    current_yaw=nav_pose[2],
                    arc_clearance=arc_cl,
                    cached_tofs=clean_tofs,
                    front_clearance_m=min_fwd_dist,
                    hazard_mask=hazard_mask,
                    costmap_obj=self.costmap,
                    is_left_pinned=is_l_pin,
                    is_right_pinned=is_r_pin,
                )
        else:
            self.last_aww_status = None

        # 9. Stuck Detection & Shield Reverse Evaluation
        _shield_cur = plan_res.get("shield", {})
        if self.recovery_manager.state == StuckRecoveryState.NORMAL_DRIVE:
            if min_fwd_dist < 0.20 and v_est < 0.35 and raw_target_speed > 0.5:
                self._close_stall_timer += dt
            else:
                self._close_stall_timer = 0.0
            if abs(v_est) < 0.12 and abs(raw_target_speed) > 0.50:
                self._vel_stall_timer += dt
            else:
                self._vel_stall_timer = 0.0
        else:
            self._close_stall_timer = 0.0
            self._vel_stall_timer = 0.0
        is_close_stall = (self._close_stall_timer >= 0.05)
        is_vel_stall = (self._vel_stall_timer >= 0.60)
        is_stall = is_close_stall or is_vel_stall
        if self._post_recovery_grace_s > 0.0:
            self._post_recovery_grace_s = max(0.0, self._post_recovery_grace_s - dt)

        is_wall_contact = (min_fwd_dist <= 0.05)
        raw_shield_reverse = bool(_shield_cur.get("reverse_suggested", False))
        if raw_shield_reverse and self.recovery_manager.state == StuckRecoveryState.NORMAL_DRIVE:
            self._shield_rev_streak += 1
        else:
            self._shield_rev_streak = 0

        # Brake-First Before Reverse (Shield V3, active when shield_mode == 2):
        # At speed (v > 0.75 m/s) with forward space (f_tof > 0.22 m), execute full
        # emergency braking + best-clearance steer instead of locking prematurely into
        # PIVOT_REVERSE (zero stopping-distance loss, instant forward resume if gap opens!).
        # Also honor a 0.25s post-recovery grace window so exit from DECEL_CENTER never oscillates.
        _is_shield_v2 = (getattr(self.planner, "shield_mode", 2) == 2)
        if not raw_shield_reverse:
            shield_reverse = False
        elif not _is_shield_v2:
            shield_reverse = True
        elif self._post_recovery_grace_s > 0.0 and min_fwd_dist > 0.14:
            shield_reverse = False
            raw_target_speed = min(raw_target_speed, self.v_cruise_min)
        elif min_fwd_dist <= 0.22 or (v_est <= 0.75 and min_fwd_dist <= 0.45):
            shield_reverse = (self._shield_rev_streak >= 1)
        elif self._shield_rev_streak < max(2, self.shield_rev_confirm_frames):
            # High speed with >0.22m clearance: brake hard + best-clearance steer first
            # (2 frames = 33ms) so transient glitches/passing opponents clear without
            # burning 1.5s in PIVOT_REVERSE, while still catching stationary hairpin walls in time.
            shield_reverse = False
            raw_target_speed = 0.0
        else:
            shield_reverse = True

        is_aww_wrong_way = bool(self.last_aww_status and self.last_aww_status.is_wrong_way)
        target_breadcrumb_yaw = (
            self.last_aww_status.target_recovery_yaw
            if (self.last_aww_status and self.last_aww_status.target_recovery_yaw is not None)
            else self.watchdog.get_reverse_breadcrumb_yaw(nav_pose[0], nav_pose[1], nav_pose[2])
        )

        wants_reverse = shield_reverse or is_wall_contact or is_stall
        self.braking_for_robot = False
        if (
            self.brake_for_moving and (wants_reverse or raw_shield_reverse) and not is_vel_stall
            and self.recovery_manager.state == StuckRecoveryState.NORMAL_DRIVE
            and self.moving_test.brake_instead(f_tof, dt)
        ):
            # A robot, not a wall: it drives on, so stay behind it instead of reversing.
            # Never let moving_min_speed override stop_v into close obstacles: brake down to
            # 0.0 m/s inside moving_stop_gap_m and release cleanly to PIVOT_REVERSE on wall
            # contact or once slowed down without clearance opening.
            stop_v = math.sqrt(2.0 * WALL_BRAKE_DECEL * max(0.0, f_tof - self.moving_stop_gap_m))
            if is_wall_contact or (f_tof <= self.moving_stop_gap_m and v_est <= 0.25):
                wants_reverse = True
                if self.contact_push_s > 0.0:
                    self._push_time_s = self.contact_push_s
            else:
                wants_reverse = False
                self.braking_for_robot = True
                if f_tof <= self.moving_stop_gap_m:
                    raw_target_speed = 0.0
                    self._firm_braking = True
                else:
                    raw_target_speed = min(stop_v, max(self.moving_min_speed, max(0.0, v_est)))
                    if stop_v < v_est:
                        self._firm_braking = True
        if self.contact_push_s > 0.0:
            if wants_reverse and self.recovery_manager.state == StuckRecoveryState.NORMAL_DRIVE:
                # A light robot gives way when pushed, a wall stops the car: push on only while it still moves
                self._push_time_s += dt
                if self._push_time_s <= self.contact_push_s and v_est > 0.25 and not is_stall:
                    wants_reverse = False
                    raw_target_speed = max(raw_target_speed, self.v_cruise_min)
            elif min_fwd_dist > 0.25:
                self._push_time_s = 0.0

        if wants_reverse and self.recovery_manager.state == StuckRecoveryState.NORMAL_DRIVE:
            open_front_stall = bool(is_vel_stall and not shield_reverse and not is_wall_contact and min_fwd_dist >= 0.25)
            _arc_cl = self.recovery_manager.evaluate_costmap_escape_arcs(hazard_mask, self.costmap)
            _is_l_pin, _is_r_pin = self.recovery_manager.evaluate_pinned_state(hazard_mask, self.costmap, clean_tofs)
            _side = self.recovery_manager.resolve_escape_steer_dir(
                arc_clearance=_arc_cl, heading_err=float(theta_g),
                is_left_pinned=_is_l_pin, is_right_pinned=_is_r_pin,
            )
            self._close_stall_timer = 0.0
            self._vel_stall_timer = 0.0
            self.recovery_manager.trigger_emergency_recovery(
                heading_err=float(theta_g),
                steer_dir=_side,
                current_v=v_est,
                current_steer=steer_actual_rad,
                instant_reverse=True,
                target_breadcrumb_yaw=target_breadcrumb_yaw,
                current_yaw=nav_pose[2],
                front_clearance_m=min_fwd_dist,
                hazard_mask=hazard_mask,
                costmap_obj=self.costmap,
                cached_tofs=clean_tofs,
                is_left_pinned=_is_l_pin,
                is_right_pinned=_is_r_pin,
                is_wrong_way=is_aww_wrong_way,
                open_front_stall=open_front_stall,
                gap_side_hint=self._gap_side_mem,
            )

        # 10. Execute Recovery State Machine
        is_early_exit = bool(
            self.last_aww_status
            and self.last_aww_status.early_exit_found
            and self.recovery_manager.state == StuckRecoveryState.CORRECTIVE_180
            and min_fwd_dist >= 0.80
        )
        is_recovering, rec_v, rec_steer = self.recovery_manager.update(
            dt=dt,
            current_v=v_est,
            commanded_v=raw_target_speed,
            cached_tofs=clean_tofs,
            heading_err=float(theta_g),
            active_steer=steer_actual_rad,
            hazard_mask=hazard_mask,
            costmap_obj=self.costmap,
            current_yaw=nav_pose[2],
            target_breadcrumb_yaw=target_breadcrumb_yaw,
            early_exit_available=is_early_exit,
            is_wrong_way=is_aww_wrong_way,
        )

        if is_recovering:
            if not self.was_recovering:
                self.rate_limited_speed = min(self.rate_limited_speed, max(0.0, v_est)) if rec_v >= 0.0 else min(self.rate_limited_speed, v_est)
            target_speed = rec_v
            target_steer = rec_steer
            self.active_steer = rec_steer
            rec_state = getattr(self.recovery_manager.state, 'name', str(self.recovery_manager.state))
            if rec_state == "CORRECTIVE_180":
                sub = getattr(self.recovery_manager, "corrective_substate", "FORWARD")
                self.mode_desc = f"PIVOT_180_{sub}"
            elif rec_state == "PIVOT_REVERSE":
                self.mode_desc = "PIVOT_REVERSE"
            elif rec_state == "DECEL_AND_CENTER":
                self.mode_desc = "DECEL_CENTER"
            else:
                self.mode_desc = f"ESCAPE_{rec_state}"
            self.was_recovering = True
            if hasattr(self.planner, "reset_active_target"):
                self.planner.reset_active_target()
        else:
            if self.was_recovering:
                self.was_recovering = False
                self.active_steer = steer_actual_rad
                self._close_stall_timer = 0.0
                self._vel_stall_timer = 0.0
                self._shield_rev_streak = 0
                self._post_recovery_grace_s = 0.25

            target_speed = raw_target_speed
            target_steer = raw_target_steer
            is_shield_active = bool(_shield_cur.get("active", False)) and (v_est >= 0.15 or raw_shield_reverse)

            if on_line:
                self.active_steer = target_steer
                self.mode_desc = "KNOWN_LINE"
            elif is_shield_active:
                self.active_steer = max(-self.max_steer_rad, min(self.max_steer_rad, target_steer))
                c_name = _shield_cur.get("chosen_name", "ACTIVE").replace("_", " ").upper()
                self.mode_desc = f"SHIELD_{c_name}"
            else:
                steer_delta = target_steer - self.active_steer
                # Progressive distance & offset aggressiveness
                if min_fwd_dist >= self.aggr_dist_far:
                    dist_scale = self.aggr_min_scale
                elif min_fwd_dist <= self.aggr_dist_close:
                    dist_scale = 1.0
                else:
                    frac = (self.aggr_dist_far - min_fwd_dist) / max(0.001, (self.aggr_dist_far - self.aggr_dist_close))
                    dist_scale = float(self.aggr_min_scale + (frac ** 1.5) * (1.0 - self.aggr_min_scale))

                err_mag = abs(steer_delta)
                if err_mag <= self.steer_deadband:
                    err_scale = 0.90
                elif err_mag >= 0.05:
                    err_scale = 1.0
                else:
                    err_frac = (err_mag - self.steer_deadband) / max(0.001, (0.05 - self.steer_deadband))
                    err_scale = float(0.90 + err_frac * (1.0 - 0.90))

                steer_aggressiveness = float(max(0.10, min(1.0, dist_scale * err_scale)))
                self.active_steer = max(
                    -self.max_steer_rad,
                    min(self.max_steer_rad, self.active_steer + steer_aggressiveness * steer_delta),
                )
                self.mode_desc = "SL_MPC"

        # 10b. Ramp Detection & Speed Governance (Unified Hardware & Sim Safety)
        ramp_res = self.ramp_detector.update(pitch_rad=pitch_rad, roll_rad=roll_rad, dt=dt)
        if ramp_res["is_on_ramp"]:
            ramp_cap = float(ramp_res["speed_limit"])
            if target_speed > 0.0:
                target_speed = min(target_speed, ramp_cap)
            elif target_speed < 0.0:
                target_speed = max(target_speed, -ramp_cap)
            if "RAMP" not in self.mode_desc:
                self.mode_desc = f"RAMP_{self.mode_desc}"

        # 10b1. ToF degradation governor: missing sensors cap the speed (0 = both front sensors offline).
        # Only forward speed is capped, except a full front outage which also stops recovery reversing.
        cap = tof_health.speed_cap_mps
        if cap is not None:
            if cap <= 0.0:
                target_speed = 0.0
            elif target_speed > cap:
                target_speed = cap

        # 10b2. Online Tire-Friction (mu) Estimation (60 Hz)
        # Uses pre-gyro commanded steer from the executed interval (prev_steer_cmd),
        # gravity-removed planar acceleration, and strict freeze gates.
        is_shield_for_trac = bool(_shield_cur.get("active", False) or _shield_cur.get("reverse_suggested", False))
        trac_res = self.traction_estimator.update(
            v_est=v_est,
            steer_cmd_rad=prev_steer_cmd,
            gyro_z_rad_s=gyro_z_rad_s,
            accel_fwd=accel_fwd,
            accel_lat=accel_lat,
            slip_state=slip_state,
            f_tof_m=f_tof,
            shield_active=is_shield_for_trac,
            recovery_state=str(getattr(self.recovery_manager.state, "name", self.recovery_manager.state)),
            is_on_ramp=bool(ramp_res["is_on_ramp"]),
            pitch_deg=math.degrees(pitch_rad),
            roll_deg=math.degrees(roll_rad),
            dt=dt,
            effective_mu=self.mu_val,
        )
        self.last_traction_res = trac_res
        if self.traction_estimator.enabled and not self.traction_estimator.shadow_mode:
            new_mu = float(self.traction_estimator.mu_est)
            if abs(new_mu - self.mu_val) > 1e-4:
                self.set_dynamic_mu(new_mu)

        # 10c. Unified Dynamic Speed Rate Limiter (Smooth takeoff, no 0 -> 400 RPM step shock)
        if is_recovering:
            # Directional physical resync: only pull toward v_est when the robot has already slowed past the command
            target_v = target_speed
            if target_v < self.rate_limited_speed and v_est < self.rate_limited_speed:
                self.rate_limited_speed = max(target_v, v_est)
            elif target_v > self.rate_limited_speed and v_est > self.rate_limited_speed:
                self.rate_limited_speed = min(target_v, v_est)
            d_limit = 1.35 * min(12.0, BRAKE_DECEL_RATIO * self.mu_val * GRAVITY_G)
            speed_err = target_v - self.rate_limited_speed
            max_dv = d_limit * dt
            if abs(speed_err) <= max_dv:
                self.rate_limited_speed = target_v
            else:
                self.rate_limited_speed += math.copysign(max_dv, speed_err)
        else:
            target_v = target_speed
            v_curr = v_est

            # Loose 60 Hz guardrail clamp; 400 Hz ESP32 electronic_diff governs physical traction ramp
            a_limit = 2.2 * min(12.0, ACCEL_FWD_RATIO * self.mu_val * GRAVITY_G)
            d_limit = 1.5 * min(12.0, BRAKE_DECEL_RATIO * self.mu_val * GRAVITY_G)

            # Cap forward/reverse command lead above physical speed without pinning at +0.14 when v_est < 0
            v_curr_fwd = max(0.0, v_curr)
            v_curr_rev = min(0.0, v_curr)
            if self.rate_limited_speed >= 0.0:
                if self.rate_limited_speed > (v_curr_fwd + 0.85):
                    self.rate_limited_speed = v_curr_fwd + 0.85
            else:
                if self.rate_limited_speed < (v_curr_rev - 0.85):
                    self.rate_limited_speed = v_curr_rev - 0.85

            # Braking starts from the real speed: drop the launch lead (up to +0.85 m/s) at once
            # instead of spending several frames ramping it down while still driving forward.
            if max(0.0, target_v) < v_curr < self.rate_limited_speed:
                self.rate_limited_speed = v_curr
            # The ESP32 brakes in proportion to the speed error and has its own traction ramp, so
            # ramping the error up here as well only delays the braking.
            if self._firm_braking and 0.0 <= target_v < self.rate_limited_speed:
                self.rate_limited_speed = target_v

            speed_err = target_v - self.rate_limited_speed
            is_accel = (self.rate_limited_speed >= 0.0 and speed_err > 0.0) or (self.rate_limited_speed <= 0.0 and speed_err < 0.0)
            max_dv = (a_limit if is_accel else d_limit) * dt

            if abs(speed_err) <= max_dv:
                self.rate_limited_speed = target_v
            else:
                self.rate_limited_speed += math.copysign(max_dv, speed_err)

        target_speed = self.rate_limited_speed
        self.cached_target_speed = target_speed
        self.cached_target_steer = self.active_steer

        # 10d. Breadcrumb Recording / Freeze State (post-recovery & post-command arbitration)
        if getattr(self.watchdog, "mode", "DISABLED") != "DISABLED":
            is_aww_frozen = (
                is_recovering
                or self.recovery_manager.state != StuckRecoveryState.NORMAL_DRIVE
                or v_est < 0.0
                or target_speed <= 0.0
                or raw_target_speed <= 0.0
                or shield_reverse
                or is_wall_contact
                or is_stall
                or abs(gyro_z_rad_s) > 3.5
                or bool(
                    self.last_aww_status
                    and (self.last_aww_status.pending_wrong_way or self.last_aww_status.is_wrong_way)
                )
            )
            self.watchdog.record_breadcrumb(
                x=nav_pose[0],
                y=nav_pose[1],
                yaw=nav_pose[2],
                v_est=v_est,
                yaw_rate=gyro_z_rad_s,
                now_s=sim_time_s,
                state=self.recovery_manager.state,
                freeze_recording=is_aww_frozen,
                freeze_old_state=is_aww_frozen,
                dt=dt,
            )

        t_total_ms = (time.perf_counter() - t_start) * 1000.0

        # 11. Compile Telemetry Dictionary
        if full_telemetry:
            if self.last_aww_status is not None and getattr(self.watchdog, "mode", "DISABLED") != "DISABLED":
                trail_pts = [
                    [round(float(p.x), 3), round(float(p.y), 3)]
                    for p in list(self.watchdog.breadcrumb_watchdog.breadcrumbs)[::2]
                ][-60:]
                sightline_rays = [
                    {
                        "xv": round(float(r["xv"]), 3),
                        "yv": round(float(r["yv"]), 3),
                        "clear": bool(r["clear"]),
                        "opposing": bool(r["opposing"]),
                        "heading_diff_deg": round(float(r["heading_diff_deg"]), 1),
                    }
                    for r in (self.last_aww_status.sightline_rays or [])
                ]
                raw_tgt_yaw = self.last_aww_status.target_recovery_yaw
                if raw_tgt_yaw is None:
                    raw_tgt_yaw = getattr(self.recovery_manager, "target_corrective_yaw", None)
                aww_target_yaw = round(float(raw_tgt_yaw), 3) if raw_tgt_yaw is not None else 0.0
            else:
                trail_pts = []
                sightline_rays = []
                aww_target_yaw = 0.0

            telemetry = {
                "time_step": self.step_counter,
                "sim_time": round(float(sim_time_s), 3),
                "mode": self.mode_desc,
                "planner": "SL_MPC",
                "status": plan_res.get("status", "OK"),
                "v_cmd": round(float(target_speed), 2),
                "tof_health": tof_health.to_dict(),
                "v_tgt": round(float(raw_target_speed), 2),
                "v_est": round(float(v_est), 2),
                "steer_cmd_deg": round(math.degrees(self.active_steer), 1),
                "steer_deg": round(math.degrees(self.active_steer), 1),
                "steer_actual_deg": round(math.degrees(steer_actual_rad), 1),
                "pose": [round(float(nav_pose[0]), 3), round(float(nav_pose[1]), 3), round(float(nav_pose[2]), 3)],
                "proj_anchor": [round(float(dx_3), 3), round(float(dy_3), 3), round(float(delta_yaw_3), 3)],
                "proj_v": round(float(v_3), 2),
                "proj_steer_deg": round(math.degrees(steer_3), 1),
                "f_tof": round(float(f_tof), 3),
                "tof": {k: round(float(v), 3) for k, v in clean_tofs.items()},
                "tof_ranges": [round(float(clean_tofs.get(k, TOF_MAX_RANGE_M)), 3) for k in SENSOR_NAMES],
                "gap": [round(float(xg), 3), round(float(yg), 3), round(float(width), 3)],
                "targets": getattr(self.gap_scout, "last_targets", []),
                "best_line": plan_res.get("best_line", []),
                "candidate_lines": plan_res.get("candidate_lines", []),
                "guide_line": plan_res.get("guide_line", []),
                "corridor_left": plan_res.get("corridor_left", []),
                "corridor_right": plan_res.get("corridor_right", []),
                "shield": plan_res.get("shield", {}),
                "plan_ms": round(float(t_plan_ms), 2),
                "map_ms": round(float(t_map_ms), 2),
                "scout_ms": round(float(t_scout_ms), 2),
                "opt_prim_ms": round(float(plan_res.get("opt_prim_ms", 0.0)), 2),
                "opt_alt_ms": round(float(plan_res.get("opt_alt_ms", 0.0)), 2),
                "osqp_iters": int(plan_res.get("osqp_iters", 0)),
                "osqp_iters_alt": int(plan_res.get("osqp_iters_alt", 0)),
                "iters_prim": int(plan_res.get("osqp_iters", 0)),
                "iters_alt": int(plan_res.get("osqp_iters_alt", 0)),
                "status_prim": plan_res.get("status_prim"),
                "status_alt": plan_res.get("status_alt"),
                "cost_primary": round(float(plan_res["cost_primary"]), 3) if plan_res.get("cost_primary") is not None else None,
                "cost_alt": round(float(plan_res["cost_alt"]), 3) if plan_res.get("cost_alt") is not None else None,
                "depth_credit": round(float(plan_res.get("depth_credit", 0.0)), 3),
                "winner_id": int(plan_res.get("winner_id", 0)),
                "active_target": [round(float(v), 3) for v in self.planner._active_target] if getattr(self.planner, "_active_target", None) is not None else None,
                "step_ms": round(float(t_total_ms), 2),
                "recovery_state": str(self.recovery_manager.state),
                "is_wrong_way": bool(self.last_aww_status.is_wrong_way) if self.last_aww_status else False,
                "target_yaw": aww_target_yaw,
                "trail": trail_pts,
                "sightlines": sightline_rays,
                "is_on_ramp": bool(ramp_res["is_on_ramp"]),
                "ramp_speed_limit": float(ramp_res["speed_limit"]),
                "pitch_deg": float(ramp_res["pitch_deg"]),
                "roll_deg": float(ramp_res["roll_deg"]),
                "track_flow": self.track_flow.get_telemetry_dict(),
                "opponents": self.opponent_detector.get_telemetry(),
                "race": race_state(self),
                "race_drawing": race_drawing(self),
                "mu_est": float(trac_res["mu_est"]),
                "mu_obs": float(trac_res["mu_obs"]),
                "effective_mu": round(float(self.mu_val), 4),
                "traction": trac_res,
            }
        else:
            telemetry = {
                "time_step": self.step_counter,
                "sim_time": round(float(sim_time_s), 3),
                "mode": self.mode_desc,
                "planner": "SL_MPC",
                "status": plan_res.get("status", "OK"),
                "v_cmd": round(float(target_speed), 2),
                "tof_health": tof_health.to_dict(),
                "v_tgt": round(float(raw_target_speed), 2),
                "v_est": round(float(v_est), 2),
                "steer_cmd_deg": round(math.degrees(self.active_steer), 1),
                "steer_deg": round(math.degrees(self.active_steer), 1),
                "steer_actual_deg": round(math.degrees(steer_actual_rad), 1),
                "f_tof": round(float(f_tof), 3),
                "gap": [round(float(xg), 3), round(float(yg), 3), round(float(width), 3)],
                "plan_ms": round(float(t_plan_ms), 2),
                "map_ms": round(float(t_map_ms), 2),
                "scout_ms": round(float(t_scout_ms), 2),
                "opt_prim_ms": round(float(plan_res.get("opt_prim_ms", 0.0)), 2),
                "opt_alt_ms": round(float(plan_res.get("opt_alt_ms", 0.0)), 2),
                "osqp_iters": int(plan_res.get("osqp_iters", 0)),
                "osqp_iters_alt": int(plan_res.get("osqp_iters_alt", 0)),
                "iters_prim": int(plan_res.get("osqp_iters", 0)),
                "iters_alt": int(plan_res.get("osqp_iters_alt", 0)),
                "status_prim": plan_res.get("status_prim"),
                "status_alt": plan_res.get("status_alt"),
                "cost_primary": round(float(plan_res["cost_primary"]), 3) if plan_res.get("cost_primary") is not None else None,
                "cost_alt": round(float(plan_res["cost_alt"]), 3) if plan_res.get("cost_alt") is not None else None,
                "depth_credit": round(float(plan_res.get("depth_credit", 0.0)), 3),
                "winner_id": int(plan_res.get("winner_id", 0)),
                "active_target": [round(float(v), 3) for v in self.planner._active_target] if getattr(self.planner, "_active_target", None) is not None else None,
                "step_ms": round(float(t_total_ms), 2),
                "recovery_state": str(self.recovery_manager.state),
                "is_wrong_way": bool(self.last_aww_status.is_wrong_way) if self.last_aww_status else False,
                "is_on_ramp": bool(ramp_res["is_on_ramp"]),
                "ramp_speed_limit": float(ramp_res["speed_limit"]),
                "pitch_deg": float(ramp_res["pitch_deg"]),
                "roll_deg": float(ramp_res["roll_deg"]),
                "track_flow_locked": bool(flow_q.locked),
                "track_flow_conf": round(float(flow_q.confidence), 3),
                "opponents": self.opponent_detector.get_telemetry(),
                "race": race_state(self),
                "mu_est": float(trac_res["mu_est"]),
                "mu_obs": float(trac_res["mu_obs"]),
                "effective_mu": round(float(self.mu_val), 4),
                "traction": trac_res,
            }

        return (target_speed, self.active_steer, telemetry)
