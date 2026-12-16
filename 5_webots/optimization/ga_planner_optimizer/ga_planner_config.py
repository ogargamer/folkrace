"""
================================================================================
  HEADLESS GENETIC ALGORITHM (GA) CONFIGURATION & GENE SPECIFICATIONS
================================================================================
  Central control file for tuning the C++ Curvilinear SL-MPC planner in Webots.
  Exposes all GA parameters, CPU worker settings, fitness parameters,
  and individual gene tables for the C++ SL-MPC architecture.
================================================================================
"""

import os
import sys
import math
import json
from typing import Dict, List, Tuple, Any, Optional
import numpy as np

_REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", ".."))
if _REPO_ROOT not in sys.path:
    sys.path.append(_REPO_ROOT)

from brain import planner_config as cfg

# ==============================================================================
# 1. GA OPTIMIZER & WORKER POOL HYPERPARAMETERS
# ==============================================================================

# Number of parallel headless Webots workers / CPU cores to utilize (8 physical / 16 SMT threads -> 10 optimal)
NUM_CPU_CORES: int = 10

# Population size per generation (40 candidates: 4 full 10-worker batches)
POPULATION_SIZE: int = 40

# Maximum number of generations to run
NUM_GENERATIONS: int = 9999

# Evaluation duration per scenario in simulation seconds (25s gives almost 3 laps)
EVALUATION_DURATION_S: float = 25.0

# Automatic Linear Evaluation Duration Scaling (+2.5s per wall-clock hour = +5.0s per 2 hours continuously)
AUTO_SCALE_EVAL_DURATION: bool = False
EVAL_DURATION_HOURLY_GROWTH_S: float = 2.50  # Linear seconds added per wall-clock hour (+5s every 2h)
EVAL_DURATION_MAX_S: float = 60.0            # Maximum simulation duration ceiling

# Number of evaluation runs per candidate to average (1 for deterministic, >1 if noisy)
RUNS_PER_EVALUATION: int = 1

# Optimization Algorithm: 'CMA_ES' (Covariance Matrix Adaptation), 'GA' (Genetic Algorithm)
ALGORITHM: str = "CMA_ES"

# Seed initial search distribution/population from best_planner_genome.json instead of defaults
SEED_FROM_BEST_GENOME_DEFAULT: bool = True
BEST_GENOME_PATH: str = os.path.join(os.path.dirname(os.path.abspath(__file__)), "best_planner_genome.json")

# CMA-ES Hyperparameters (Wide exploration sigma = 0.30 across normalized [0, 1] parameter space)
CMA_SIGMA0: float = 0.25             # Initial search step size in normalized [0, 1] parameter space
CMA_RESTART_ON_CONVERGENCE: bool = True  # Automatically re-seed if search distribution collapses

# Genetic Operator Rates (Used when ALGORITHM == 'GA')
CROSSOVER_RATE: float = 0.85
MUTATION_RATE: float = 0.25
MUTATION_SCALE: float = 0.22     # Gaussian mutation sigma as a fraction of gene span
ELITISM_COUNT: int = 4           # Top candidates guaranteed to survive untouched
TOURNAMENT_SIZE: int = 3         # Selection pressure for GA tournament selection

# Active Path Planner to Optimize (Exclusively C++ Curvilinear S-L MPC)
ACTIVE_PLANNER: str = "OPTION_2_SL_MPC"

# Headless Webots Simulation Settings
def _resolve_webots_binary() -> str:
    env_bin = os.environ.get("WEBOTS_BIN")
    if env_bin:
        return env_bin
    for sub in ("ucrt64", "mingw64"):
        cand = os.path.join(r"C:\Program Files\Webots", "msys64", sub, "bin", "webots.exe")
        if os.path.isfile(cand):
            return cand
    return r"C:\Program Files\Webots\msys64\ucrt64\bin\webots.exe"


WEBOTS_BINARY: str = _resolve_webots_binary()
BASE_WORKER_PORT: int = 10200
TIMEOUT_PER_TRIAL_WALL_S: float = 420.0

# Moving Obstacle Parameters (Track 1 = 1.00 m/s forward, Track 2 = 1.00 m/s reverse/opposite)
ENABLE_MOVING_OBSTACLES: bool = True
USE_TRACK2: bool = True  # Whether to evaluate candidate on 2nd track (-1.00 m/s opposite direction) alongside Track 1 (1.00 m/s)
MOVING_OBSTACLE_SPEED_MPS: float = 1.00
TRACK1_MOVING_OBSTACLE_SPEED_MPS: float = 1.00
TRACK2_MOVING_OBSTACLE_SPEED_MPS: float = -1.00
MOVING_OBSTACLE_NAMES: List[str] = [
    "MOVING_OBSTACLE",
    "MOVING_OBSTACLE_2",
    "MOVING_OBSTACLE_3",
]

# Scenarios each candidate drives in track_main.wbt. Opponents are ordered 400 g, 500 g, 700 g.
#   weight:        share of the weighted average (0 = check only, never trained on)
#   reverse_lap:   we drive the lap the other way round
#   opponent_dirs: +1 = along the normal lap direction, -1 = against it
#   start_slots:   which world-file start pose each opponent takes (unused when the races vary, see race_start)
#   known_map:     we know the map and racing line of the world, like the champion drive. Without it we drive like the
#                  car does today, and like the champion does whenever it loses its place on the map.
GA_SCENARIOS: Dict[str, Dict[str, Any]] = {
    "forward_map":  {"weight": 0.35, "reverse_lap": False, "opponent_dirs": [1, 1, 1], "start_slots": [0, 1, 2], "known_map": True},
    "forward":      {"weight": 0.20, "reverse_lap": False, "opponent_dirs": [1, 1, 1], "start_slots": [0, 1, 2]},
    "reverse_lap":  {"weight": 0.37, "reverse_lap": True, "opponent_dirs": [-1, -1, -1], "start_slots": [2, 1, 0]},
    "one_oncoming": {"weight": 0.08, "reverse_lap": False, "opponent_dirs": [1, -1, 1], "start_slots": [0, 1, 2]},
    "all_oncoming": {"weight": 0.00, "reverse_lap": False, "opponent_dirs": [-1, -1, -1], "start_slots": [0, 1, 2]},
}
GA_FORWARD_SCENARIOS: List[str] = ["forward_map", "forward"]  # all robots going the right way
GA_TRAINING_SCENARIOS: List[str] = [name for name, sc in GA_SCENARIOS.items() if sc["weight"] > 0.0]
SCENARIO_MIN_SHARE: float = 0.15  # Share of the score that comes from the worst main scenario
SCENARIO_MAIN_WEIGHT: float = 0.20  # Lighter scenarios (head-on traffic is rare) never count as the worst one

# Every generation drives another race, the same one for all its candidates: otherwise the search learns one race by heart
VARY_RACES: bool = True
START_SIDE_M, START_AHEAD_M, START_TURN_DEG = 0.15, 0.10, 8.0  # how badly we can be placed on the start
CHECK_RACE_SEED: int = 10001  # the final check drives races the search has not seen


def race_start(seed: int) -> Dict[str, Any]:
    """Sensor noise, our place at the start and where the others start (rivals_ahead). The same seed gives the same race."""
    rng = np.random.default_rng([seed, 77])
    return {
        "noise_seed": int(seed),
        "start_offset": [float(rng.uniform(-a, a)) for a in (START_SIDE_M, START_AHEAD_M, START_TURN_DEG)],
        "rivals_seed": int(seed),
    }


# ==============================================================================
# 2. FITNESS & DISQUALIFICATION REWARD WEIGHTS
# ==============================================================================

FITNESS_PROGRESS_WEIGHT: float = 150.0
FITNESS_SPEED_WEIGHT: float = 30.0
FITNESS_LAP_BONUS: float = 150.0
FITNESS_COLLISION_PENALTY: float = 450.0
FITNESS_STALL_PENALTY: float = 900.0
# Small bonus for contacts after which we are still moving on; capped so that progress always decides
FITNESS_CONTACT_WIN_BONUS: float = 40.0
FITNESS_CONTACT_WIN_MAX: int = 8

STALL_SPEED_THRESHOLD_MPS: float = 0.15
STALL_MAX_DURATION_S: float = 1.50

# Duration Normalization & Survival Bonus Hyperparameters
FITNESS_BASE_DURATION_S: float = 25.0        # Reference baseline duration (s) for standard ~10k fitness scaling
FITNESS_DURATION_BONUS_MAX: float = 0.10     # Max bonus fraction (+10%) for running longer sim without crashing



# ==============================================================================
# 3. GENE SPECIFICATIONS FOR C++ CURVILINEAR SL-MPC
# ==============================================================================
# Format: (gene_name, min_val, max_val, type, default_val, description)

OPTION_2_SL_MPC_GENE_SPECS: List[Tuple[str, float, float, type, float, str]] = [
    # Speeds & Limits (Real-world physical wheel ceiling = 4.00 m/s from vehicle_config.json)
    ("v_cruise_max",         4.00,   4.00,   float,  4.00,   "Max straight clearing speed (m/s, real-world physical limit)"),
    ("v_cruise_min",         0.95,   1.45,   float,  1.223,  "Min corner crawl speed (m/s); full steering lock only grips below about 1.2 m/s"),
    # Horizon & Discretization (Fixed at N=30, dt=1/60s to match native C++ OSQP codegen & 60 Hz Pi/ToF loop)
    ("horizon_N",           30.0,   30.0,    int,   30.0,    "MPC prediction horizon steps (fixed at 30 in native QP tables)"),
    ("dt",                   0.016667, 0.016667, float, 0.016667, "MPC prediction discretization timestep (s)"),
    # Tire Friction & Costmap Inflation (Real-world MU = 0.80, real-world inflation = 0.075 m)
    ("mu_friction",          0.80,   0.80,   float,  0.80,   "Tire friction coefficient governing steer vs brake loads"),
    ("r_inflation_m",        0.075,  0.075,  float,  0.075,  "ToF obstacle expansion / inflation radius (m, real-world costmap)"),
    # MPC Objective Weights (Defaulted to best_planner_genome.json)
    ("q_progress",           0.50,  40.00,   float, 25.143,  "Longitudinal progress reward weight"),
    ("q_cte",                1.00,  60.00,   float, 59.998,  "Cross-track error penalty weight"),
    ("q_heading",            2.00,  25.00,   float,  2.788,  "Heading error penalty weight"),
    ("r_steer",              1.00,  15.00,   float,  3.631,  "Steering angle effort penalty weight"),
    ("r_accel",              0.01,   6.00,   float,  1.722,  "Acceleration/braking effort penalty weight"),
    ("r_steer_rate",         0.50,  35.00,   float,  2.020,  "Steering rate slew penalty weight"),
    ("v_corner_factor",      0.60,   0.98,   float,  0.677,  "Friction circle speed scaling for curvature"),
    ("center_bias",          0.00,   0.50,   float,  0.000,  "Corridor centering blend (0=guide line, 1=corridor midpoint)"),
    # Gap Scout Parameters (Defaulted to best_planner_genome.json)
    ("target_lookahead_m",   2.30,   2.30,   float,  2.30,   "Scout lookahead target projection distance (m)"),
    # Path Scout: one continuous target from drivable curves
    ("use_path_scout",           1.00,   1.00,    int,   1.00,   "1=path scout, 0=ray scout with the primary/challenger duel"),
    ("path_w_depth",               2.00,  20.00,  float, 13.077,  "Path scout free distance weight"),
    ("path_depth_exp",             0.00,   1.20,  float,  0.537,  "Path scout extra growth of the distance term beyond path_depth_thresh_m"),
    ("path_depth_thresh_m",        0.80,   1.30,  float,  0.821,  "Path scout distance (m) where that growth starts"),
    ("path_w_open",                0.00,   8.00,  float,  5.572,  "Path scout smooth bonus for open directions"),
    ("path_open_at_m",             1.20,   2.25,  float,  1.982,  "Free distance (m) that counts as open"),
    ("path_w_side",                0.00,   7.00,  float,  2.364,  "Path scout pull towards the side with more room"),
    ("path_w_center",              0.00,   4.00,  float,  2.284,  "Path scout pull towards the middle of an opening"),
    ("path_w_straight",            0.00,   2.50,  float,  0.738,  "Path scout penalty on heading change"),
    ("path_w_steer",               0.00,   4.00,  float,  0.000,  "Path scout penalty on leaving the present steering direction while the way ahead is open"),
    ("path_memory_s",              0.00,   0.15,  float,  0.003,  "Anti-switching: how long (s) old heading scores linger"),
    ("path_w_hold",                0.00,   5.00,  float,  0.000,  "Anti-switching: bonus for the target driven so far"),
    ("path_peak_width",            0.00,   1.50,  float,  0.944,  "Anti-switching: averages the target over headings scoring nearly as high"),
    ("path_w_length",              0.00,   8.00,  float,  2.534,  "Path scout reward for longer drivable curves"),
    ("path_w_grip",                0.00,  10.00,  float,  0.000,  "Path scout penalty on curves beyond the grip at the present speed"),
    ("path_w_last_path",           0.00,   6.00,  float,  2.926,  "Anti-switching: penalty on curves away from the last planned path"),
    ("path_block_width_m",         0.05,   0.45,  float,  0.306,  "Assumed width (m) of an obstacle straight ahead"),
    ("path_block_penalty",         0.00,   5.00,  float,  0.507,  "Path scout penalty on driving at an obstacle straight ahead"),
    ("path_block_exp",             0.10,   3.00,  float,  2.488,  "Path scout growth of that penalty towards the obstacle centre"),
    # Ray scout and its primary/challenger duel: unused with use_path_scout = 1, so fixed to keep them out of the search
    ("w_gap_distance",           9.921, 9.921,  float, 9.921,  "Gap scout distance reward weight"),
    ("w_gap_width",              0.236, 0.236,  float, 0.236,  "Gap scout aperture width reward weight"),
    ("w_gap_steer",              1.669, 1.669,  float, 1.669,  "Gap scout steering alignment penalty weight"),
    ("w_gap_straight",           0.337, 0.337,  float, 0.337,  "Gap scout straight heading alignment reward weight"),
    ("w_side_clearance",         4.336, 4.336,  float, 4.336,  "Gap scout side asymmetry clearance weight"),
    ("gap_dist_exp_k",           0.278, 0.278,  float, 0.278,  "Gap scout exponential distance reward factor"),
    ("gap_dist_thresh_m",        0.821, 0.821,  float, 0.821,  "Gap scout distance threshold (m) to engage exponential reward"),
    ("scout_obs_width_m",        0.306, 0.306,  float, 0.306,  "Effective obstacle width (m) for angular shadow projection"),
    ("scout_straight_pen_k",     0.507, 0.507,  float, 0.507,  "Base straight obstacle penalty scaling factor"),
    ("scout_straight_exp_k",     2.488, 2.488,  float, 2.488,  "Exponential curvature factor peaking at dead center (0 deg)"),
    ("alt_min_separation_m",     0.191, 0.191,  float, 0.191,  "Min lateral separation (m) between primary and challenger lines"),
    ("alt_aperture_bias",        3.106, 3.106,  float, 3.106,  "Challenger aperture width bias multiplier"),
    ("alt_switch_hysteresis",    48.389, 48.389,  float, 48.389,  "MPC cost reduction threshold needed to switch lines"),
    ("w_gap_clear",              23.525, 23.525,  float, 23.525,  "Lookahead projection depth credit and clear gap weight in dual-line arbitration"),
    ("w_gap_center",             0.757, 0.757,  float, 0.757,  "True-aperture corridor edge-clearance centering weight"),
    ("flow_alt_bias",            3.921, 3.921,  float, 3.921,  "Dual-path challenger flow arbitration credit"),
    # Straight Quieting & Anti-Oscillation Adaptive Steering Response
    ("aggr_dist_far_m",      2.30,   2.30,   float,  2.30,   "Forward clearance distance (m) to engage max straight quieting"),
    ("aggr_dist_close_m",    0.80,   1.30,   float,  1.042,  "Emergency distance threshold (m) below which 100% steering authority is engaged"),
    ("aggr_min_scale",       0.70,   1.00,   float,  0.850,  "Minimal steering authority scale on open straights"),
    ("steer_deadband_rad",   0.000,  0.005,  float,  0.002,  "Steering error deadband (rad) for sensor noise quieting"),
    # Stuck & Emergency Recovery
    ("recovery_clearance_exit_m", 0.25, 0.25, float, 0.25,   "Front clearance threshold (m) to conclude reverse and center steering"),
    ("recovery_steer_angle_rad",0.572468, 0.572468, float, 0.572468, "Recovery pivot steering angle (rad), full lock"),
    ("recovery_arc_lookahead_m",0.10, 0.15,  float,  0.139,  "Kinematic escape arc lookahead length (m) on costmap"),
    # Track-Aware Cornering & Corridor Flow (4-Robot Validated SL-MPC Extensions; Neutral Defaults = Baseline)
    ("use_corridor_flow",        0.00,   1.00,    int,   0.0,   "Enable corridor-aware blockage and narrow-gap speed flow (0=baseline, 1=flow)"),
    ("track_width_cap_m",        0.82,   1.25,  float,  1.25,   "One-sided 1.0m track-width corridor clamp (m; 1.25=off)"),
    ("corner_outer_bias",        0.00,   0.75,  float,  0.00,   "Soft outside-entry bias inside free corridor on turns"),
    ("inner_corner_margin_m",    0.00,   0.08,  float,  0.00,   "Inner-apex kinematic turn-radius clearance margin (m)"),
    ("blind_turn_kappa",         0.00,   1.40,  float,  0.00,   "Blind 90-deg corner curvature floor (1/m)"),
    ("brake_decel_scale",        0.60,   1.25,  float,  1.00,   "Backward braking deceleration multiplier"),
    ("narrow_corridor_v_gain",   0.00,   1.00,  float,  0.00,   "Speed moderation in genuinely narrow (<0.48m) corridors"),
    # IMU Track-Flow Multi-Lap Predictive Optimization (Zero-Cheating; Neutral Defaults = Baseline)
    ("flow_outer_setup_bias",    0.00,   0.85,  float,  0.00,   "Outside-in corner approach corridor setup bias"),
    ("flow_apex_bias",           0.00,   0.85,  float,  0.00,   "Turn-in inside-apex corridor clipping bias"),
    ("flow_gap_bias",            0.00,   5.00,  float,  0.00,   "Traffic-gated Gap Scout turn-direction angular bias"),
    ("flow_speed_blend",         0.00,   0.90,  float,  0.00,   "Predictive curvature braking ceiling blend"),
    ("flow_v_corner_scale",      0.65,   1.35,  float,  0.90,   "Learned curvature speed profile cornering grip scale"),
    ("flow_exit_boost",          0.00,   0.45,  float,  0.00,   "Straight-exit cornering grip & blind-turn relaxation boost"),
    ("flow_known_grip_boost",    0.00,   0.35,  float,  0.00,   "Open-corridor known-track cornering grip multiplier"),
    ("flow_tangent_gain",        0.00,   0.65,  float,  0.00,   "Hermite guide-spline turn-in tangent rotation gain"),
    ("flow_lead_s",              0.00,   0.45,  float,  0.00,   "Speed-adaptive time-to-corner lookahead lead (s)"),
    # Emergency Safety Shield V2 Parameters
    ("shield_mode",               2.00,   2.00,    int,  2.00,   "Emergency Shield mode (0=OFF, 1=LEGACY, 2=V2)"),
    ("shield_check_horizon_s",    0.10,   0.22,  float,  0.14,   "Base MPC trajectory collision-check horizon (s)"),
    ("shield_speed_horizon_gain", 0.00,   0.10,  float,  0.018,  "Extra check horizon (s) per m/s above 1.5 m/s"),
    ("shield_evade_horizon_s",    0.12,   0.22,  float,  0.15,   "Base evasion rollout horizon (s)"),
    ("shield_skip_s_m",           0.04,   0.095, float,  0.070,  "Initial arc-length skip (m) for side-wall inflation grace"),
    ("shield_mid_steer_frac",     0.35,   0.80,  float,  0.55,   "Moderate-steer evasion fraction of MAX_STEERING_RAD"),
    ("shield_brake_scale",        0.55,   0.95,  float,  0.82,   "Gentle evasion speed scale factor"),
    ("shield_min_escape_frac",    0.35,   0.90,  float,  0.58,   "Min survival fraction for partial escape before reverse"),
    ("shield_bumper_offset_m",    0.040,  0.075, float,  0.052,  "Forward bumper capsule probe offset (m)"),
    ("shield_max_check_dist_m",   0.30,   0.55,  float,  0.41,   "Max arc-length (m) checked along best_line"),
    ("shield_rev_dist_m",         0.12,   0.32,  float,  0.22,   "Forward clearance (m) below which all-blocked can reverse"),
    ("shield_alt_arbitration",    0.00,   1.00,    int,  1.00,   "Prefer shield-safer solver in dual-path arbitration (0/1)"),
    ("shield_rev_confirm_frames", 1.00,   4.00,    int,  2.00,   "Consecutive reverse frames required when f_tof >= 0.24m"),
    # Contact
    ("contact_push_s",            0.00,   0.40,  float,  0.00,   "Time (s) to keep driving into something while still moving, before reversing"),
    ("wall_turn_room_m",          0.15,   0.45,  float,  0.40,   "Room (m) left in front of a wall or robot when braking for it"),
    ("wall_turn_radius_m",        0.20,   0.60,  float,  cfg.WALL_TURN_RADIUS_M, "Turn radius (m) the speed in front of a wall is planned for"),
    ("recovery_reverse_dist_m",   0.15,   0.40,  float,  cfg.RECOVERY_REVERSE_DIST_M, "How far (m) one reverse goes; the car sees nothing behind it"),
    # Robots ahead: brake instead of reversing (brain/robot_ahead.py)
    ("moving_stop_gap_m",         0.00,   0.30,  float,  cfg.MOVING_STOP_GAP_M, "Room (m) left to a moving robot when braking for it"),
    ("moving_min_speed_mps",      0.00,   1.20,  float,  cfg.MOVING_MIN_SPEED_MPS, "Never slower (m/s) than this behind a moving robot"),
    ("moving_max_brake_s",        0.30,   2.00,  float,  cfg.MOVING_MAX_BRAKE_S, "Brake this long (s) for a moving robot before reversing after all"),
    # Known racing line (only acts with a map). Not searched: line_wheelbase_m and line_understeer are measured,
    # line_grip is set so high that it never limits, the line_converge_*, line_steer_lead_s and line_clear_m belong
    # to the old follower (line_guide = 0), and so do known_robot_moves and the LAP_ROBOT_* parameters.
    ("line_speed_scale",          0.90,   1.35,  float,  cfg.LINE_SPEED_SCALE, "On the speeds of the racing line"),
    ("line_lat_accel",            6.00,  12.00,  float,  cfg.LINE_LAT_ACCEL, "Cornering (m/s^2) allowed in turns tighter than the line's"),
    ("line_speed_lead_s",        -0.20,   0.10,  float,  cfg.LINE_SPEED_LEAD_S, "The line's speed is taken this much (s) further ahead"),
    ("line_speed_tau_s",          0.00,   0.25,  float,  cfg.LINE_SPEED_TAU_S, "How strongly (s) the line's acceleration is asked for in advance"),
    ("line_cte_gain",             0.00,  14.00,  float,  cfg.LINE_CTE_GAIN, "On q_cte: how hard it keeps to the line"),
    ("line_heading_gain",         0.00,   5.00,  float,  cfg.LINE_HEADING_GAIN, "On q_heading while there is a line"),
    ("line_margin_m",             0.00,   0.08,  float,  cfg.LINE_MARGIN_M, "The target stays this far (m) inside the free corridor"),
    ("line_blocked_speed",        0.40,   1.00,  float,  cfg.LINE_BLOCKED_SPEED, "Share of the line's speed where something stands on the line"),
    ("line_costmap_m",            0.00,   1.20,  float,  cfg.LINE_COSTMAP_M, "How far ahead (m) something on the line slows us"),
    # Multi-lookahead Frenet Hermite rejoin, horizon ramp, curvature-scheduled CTE, and QP steering-rate damping
    ("line_steer_rate_gain",      5.00,  60.00,  float,  cfg.LINE_STEER_RATE_GAIN, "Multiplier on QP steering-rate penalty P_vdelta while guided"),
    ("line_horizon_exp",          0.00,   2.50,  float,  cfg.LINE_HORIZON_EXP, "Horizon ramp exponent on lateral CTE weight P_d[k] (0=flat)"),
    ("line_straight_cte_floor",   0.05,   1.00,  float,  cfg.LINE_STRAIGHT_CTE_FLOOR, "Fraction of CTE weight kept on straights (1.0=constant)"),
    ("line_curv_scan_m",          0.50,   1.80,  float,  cfg.LINE_CURV_SCAN_M, "Lookahead distance (m) to detect upcoming corner curvature"),
    ("line_kappa_lead_s",         0.00,   0.08,  float,  cfg.LINE_KAPPA_LEAD_S, "Curvature feedforward phase lead (s) compensating steering lag"),
    ("line_lookahead_1_m",        0.30,   0.80,  float,  cfg.LINE_LOOKAHEAD_1_M, "Near Frenet Hermite rejoin distance (m)"),
    ("line_lookahead_2_m",        0.70,   1.40,  float,  cfg.LINE_LOOKAHEAD_2_M, "Mid Frenet Hermite rejoin distance (m)"),
    ("line_lookahead_3_m",        1.30,   2.30,  float,  cfg.LINE_LOOKAHEAD_3_M, "Far Frenet Hermite rejoin distance (m)"),
    ("line_lookahead_w1",         0.00,   1.00,  float,  cfg.LINE_LOOKAHEAD_W1, "Weight on near Frenet Hermite rejoin distance"),
    ("line_lookahead_w2",         0.00,   1.00,  float,  cfg.LINE_LOOKAHEAD_W2, "Weight on mid Frenet Hermite rejoin distance"),
    ("line_lookahead_w3",         0.00,   1.00,  float,  cfg.LINE_LOOKAHEAD_W3, "Weight on far Frenet Hermite rejoin distance"),
]


# ==============================================================================
# 4. CHROMOSOME CODEC & REPAIR ENGINE
# ==============================================================================

class BasePlannerGenome:
    """Generic genome wrapper providing serialization, clamping, and repair."""

    def __init__(self, specs: List[Tuple[str, float, float, type, float, str]], values: Optional[Dict[str, Any]] = None):
        self.specs = specs
        self.values: Dict[str, Any] = {}
        for name, min_v, max_v, vtype, def_v, _ in specs:
            if values and name in values:
                self.values[name] = vtype(values[name])
            elif values and name == "w_gap_clear" and "alt_lookahead_depth_weight" in values:
                self.values[name] = vtype(values["alt_lookahead_depth_weight"])
            else:
                self.values[name] = vtype(def_v)
        self.clamp_and_repair()

    def to_dict(self) -> Dict[str, Any]:
        return dict(self.values)

    def to_array(self) -> np.ndarray:
        arr = []
        for name, _, _, _, _, _ in self.specs:
            arr.append(float(self.values[name]))
        return np.array(arr, dtype=np.float64)

    def from_array(self, arr: np.ndarray):
        for idx, (name, min_v, max_v, vtype, _, _) in enumerate(self.specs):
            if idx < len(arr):
                val = arr[idx]
                if vtype is int:
                    val = int(round(val))
                self.values[name] = vtype(val)
        self.clamp_and_repair()

    def clamp_and_repair(self):
        for name, min_v, max_v, vtype, _, _ in self.specs:
            val = self.values[name]
            val = max(min_v, min(max_v, val))
            if vtype is int:
                val = int(round(val))
            elif vtype is float:
                if min_v == max_v:
                    # Preserve full precision for fixed physical constants (e.g. dt=0.016667, recovery_steer=0.572468)
                    val = float(min_v)
                else:
                    val = round(float(val), 3)
            self.values[name] = vtype(val)

    def get_bounds(self) -> Tuple[np.ndarray, np.ndarray]:
        lower = np.array([s[1] for s in self.specs], dtype=np.float64)
        upper = np.array([s[2] for s in self.specs], dtype=np.float64)
        return lower, upper


class Option2SLMPCGenome(BasePlannerGenome):
    def __init__(self, values: Optional[Dict[str, Any]] = None):
        super().__init__(OPTION_2_SL_MPC_GENE_SPECS, values)


def get_genome_class(planner_name: Optional[str] = None):
    """Factory returning genome class (exclusively C++ SL-MPC)."""
    return Option2SLMPCGenome


def load_best_planner_genome(
    filepath: Optional[str] = None,
    genome_cls: Optional[Any] = None,
) -> Tuple[Optional[BasePlannerGenome], float, Dict[str, Any]]:
    """
    Loads chromosome and metrics from best_planner_genome.json (or specified filepath).
    Returns (genome_instance, fitness, metrics_dict).
    """
    path = filepath or BEST_GENOME_PATH
    if not os.path.exists(path):
        return None, -1e9, {}
    try:
        with open(path, "r", encoding="utf-8") as f:
            data = json.load(f)
        genes = data.get("genes") or data.get("best_genome") or data
        fitness = float(data.get("fitness", data.get("best_fitness", -1e9)))
        metrics = data.get("metrics", data.get("best_metrics", {}))
        cls = genome_cls or get_genome_class()
        genome = cls(genes)
        return genome, fitness, metrics
    except Exception as e:
        print(f"[Genome Loader] Warning: Failed to load genome from {path}: {e}", flush=True)
        return None, -1e9, {}


def generate_logical_initial_population(
    genome_cls,
    pop_size: int,
    seed_genome: Optional[Any] = None,
) -> List[BasePlannerGenome]:
    """
    Generates a structured, physically logical initial population (Gen 0)
    combining distinct driving archetypes with stratified Latin-hypercube sampling.
    If seed_genome is provided, it is injected as Archetype 0 and perturbations center on it.
    """
    sample_inst = genome_cls()
    specs = sample_inst.specs
    lower, upper = sample_inst.get_bounds()
    span = upper - lower

    archetypes = [
        # 0. Cyan Champion Calibrated Baseline
        {
            "v_cruise_max": 4.00, "v_cruise_min": 1.223,
            "horizon_N": 30, "dt": 0.016667,
            "mu_friction": 0.80, "r_inflation_m": 0.075,
            "q_progress": 15.0, "q_cte": 18.0, "q_heading": 8.0,
            "r_steer": 5.0, "r_accel": 2.0, "r_steer_rate": 10.0,
            "v_corner_factor": 0.95,
            "center_bias": 0.0,
            "target_lookahead_m": 2.30,
            "aggr_dist_far_m": 2.30, "aggr_dist_close_m": 1.00, "aggr_min_scale": 0.72,
            "steer_deadband_rad": 0.002,
            "recovery_clearance_exit_m": 0.25, "recovery_steer_angle_rad": 0.572468,
            "recovery_arc_lookahead_m": 0.13,
        },
        # 1. High-Momentum Apex Striker
        {
            "v_cruise_max": 4.00, "v_cruise_min": 1.50,
            "horizon_N": 30, "dt": 0.016667,
            "mu_friction": 0.80, "r_inflation_m": 0.075,
            "q_progress": 18.0, "q_cte": 14.0, "q_heading": 6.0,
            "r_steer": 3.5, "r_accel": 1.5, "r_steer_rate": 8.0,
            "v_corner_factor": 0.95,
            "center_bias": 0.0,
            "target_lookahead_m": 2.30,
            "aggr_dist_far_m": 2.30, "aggr_dist_close_m": 1.10, "aggr_min_scale": 0.75,
            "steer_deadband_rad": 0.002,
            "recovery_clearance_exit_m": 0.25, "recovery_steer_angle_rad": 0.572468,
            "recovery_arc_lookahead_m": 0.12,
        },
        # 2. Safe High-Clearance Sentinel
        {
            "v_cruise_max": 4.00, "v_cruise_min": 1.15,
            "horizon_N": 30, "dt": 0.016667,
            "mu_friction": 0.80, "r_inflation_m": 0.075,
            "q_progress": 10.0, "q_cte": 22.0, "q_heading": 10.0,
            "r_steer": 6.0, "r_accel": 2.5, "r_steer_rate": 12.0,
            "v_corner_factor": 0.90,
            "center_bias": 0.40,
            "target_lookahead_m": 2.30,
            "aggr_dist_far_m": 2.30, "aggr_dist_close_m": 1.20, "aggr_min_scale": 0.80,
            "steer_deadband_rad": 0.003,
            "recovery_clearance_exit_m": 0.25, "recovery_steer_angle_rad": 0.572468,
            "recovery_arc_lookahead_m": 0.15,
        },
    ]

    # Inject seed genome as primary archetype if provided
    if seed_genome is not None:
        if isinstance(seed_genome, BasePlannerGenome):
            archetypes[0] = seed_genome.to_dict()
        elif isinstance(seed_genome, dict):
            genes_dict = seed_genome.get("genes") or seed_genome.get("best_genome") or seed_genome
            arch = dict(genes_dict)
            if "alt_lookahead_depth_weight" in arch and "w_gap_clear" not in arch:
                arch["w_gap_clear"] = arch["alt_lookahead_depth_weight"]
            archetypes[0] = arch

    population: List[BasePlannerGenome] = []
    for arch in archetypes:
        if len(population) < pop_size:
            population.append(genome_cls(arch))

    n_remain = pop_size - len(population)
    if n_remain > 0:
        base_arr = genome_cls(archetypes[0]).to_array()
        for k in range(n_remain):
            grid_frac = (k + 0.5) / n_remain
            noise = (np.random.uniform(-0.35, 0.35, size=base_arr.shape) + (grid_frac - 0.5) * 0.50) * span
            cand_arr = np.clip(base_arr + noise, lower, upper)
            cand = genome_cls()
            cand.from_array(cand_arr)
            if "v_cruise_min" in cand.values and "v_cruise_max" in cand.values:
                cand.values["v_cruise_min"] = min(cand.values["v_cruise_min"], cand.values["v_cruise_max"] - 0.30)
            cand.clamp_and_repair()
            population.append(cand)

    return population


def compute_efficiency_multiplier(gene_dict: Optional[Dict[str, Any]]) -> float:
    """SL-MPC uses constant-time native C++ OSQP solves; multiplier is normalized."""
    return 1.0


def combine_scenario_fitness(fitness_by_name: Dict[str, float]) -> float:
    """Weighted average over the scenarios driven, plus a share for the worst main one."""
    weights = {n: float(GA_SCENARIOS[n]["weight"]) for n in fitness_by_name}
    total = sum(weights.values())
    if total <= 0.0:  # check-only scenarios
        return float(np.mean(list(fitness_by_name.values())))
    avg = sum(weights[n] * f for n, f in fitness_by_name.items()) / total
    main = [f for n, f in fitness_by_name.items() if weights[n] >= SCENARIO_MAIN_WEIGHT]
    return (1.0 - SCENARIO_MIN_SHARE) * avg + SCENARIO_MIN_SHARE * min(main or fitness_by_name.values())


SPEED_PHYSICAL_MAX_MPS: float = 4.00
DISTANCE_VALID_MIN_M: float = 0.10


def compute_scalar_fitness(
    metrics: Dict[str, Any],
    gene_dict: Optional[Dict[str, Any]] = None,
    eval_duration_s: Optional[float] = None,
) -> float:
    """Computes duration-normalized scalar optimization fitness from Webots trial metrics.

    Normalizes distance and lap metrics relative to FITNESS_BASE_DURATION_S (25.0s) so that
    longer simulation runs (e.g. 50s-60s) do not inflate the fitness score. When a candidate
    survives longer runs without crashing or stalling, a modest bonus (up to +10% at
    EVAL_DURATION_MAX_S) is applied to reward extended collision-free survival.
    """
    dist_m = float(metrics.get("distance_m", 0.0))
    mean_speed = float(metrics.get("mean_speed_mps", 0.0))
    laps = int(metrics.get("laps_completed", 0))
    crashed = bool(metrics.get("crashed", False))
    stuck = bool(metrics.get("stalled", False))

    if math.isnan(dist_m) or dist_m <= DISTANCE_VALID_MIN_M:
        return -5000.0

    if math.isnan(mean_speed) or mean_speed < 0.0:
        mean_speed = 0.0
    elif mean_speed > SPEED_PHYSICAL_MAX_MPS:
        mean_speed = SPEED_PHYSICAL_MAX_MPS

    # Determine planned trial evaluation duration for normalization
    trial_dur = eval_duration_s
    if trial_dur is None:
        trial_dur = metrics.get("eval_duration_s") or metrics.get("target_duration_s")
    if trial_dur is None:
        # Fallback to duration_s; if crashed/stuck early, guard against small sim_time inflating distance
        raw_dur = float(metrics.get("duration_s", FITNESS_BASE_DURATION_S))
        trial_dur = max(FITNESS_BASE_DURATION_S, raw_dur) if (crashed or stuck) else raw_dur
    trial_dur = max(1.0, float(trial_dur))

    # Duration normalization: scale distance and laps to baseline 25.0s equivalent
    norm_scale = FITNESS_BASE_DURATION_S / trial_dur
    effective_dist_m = dist_m * norm_scale
    effective_laps = laps * norm_scale

    contact_wins = min(FITNESS_CONTACT_WIN_MAX, int(metrics.get("contact_wins", 0)))

    base_score = (
        (effective_dist_m * FITNESS_PROGRESS_WEIGHT)
        + (mean_speed * FITNESS_SPEED_WEIGHT)
        + (effective_laps * FITNESS_LAP_BONUS)
        + (contact_wins * FITNESS_CONTACT_WIN_BONUS)
    )

    if crashed:
        return float(base_score - FITNESS_COLLISION_PENALTY)
    elif stuck:
        return float(base_score - FITNESS_STALL_PENALTY)
    else:
        # Survival bonus: up to +10% for completing longer evaluations without crashing
        dur_excess = max(0.0, trial_dur - FITNESS_BASE_DURATION_S)
        dur_span = max(1.0, EVAL_DURATION_MAX_S - FITNESS_BASE_DURATION_S)
        bonus_factor = min(1.0, dur_excess / dur_span)
        duration_bonus_mult = 1.0 + (FITNESS_DURATION_BONUS_MAX * bonus_factor)
        return float(base_score * duration_bonus_mult)

