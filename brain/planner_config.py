"""
================================================================================
  AUTONOMOUS TOF PATH PLANNERS: UNIFIED CONFIGURATION & TUNING PARAMETERS
================================================================================
  Single source of truth for:
    1. Physical Vehicle Dimensions, Kinematics & Actuator Limits
    2. Tire Friction & Vehicle Dynamic Traction Envelopes
    3. Sensors, Costmap & Timing (60 Hz ToF & Pi Planning Loop)
    4. Gap Scouting, Aperture Sizing & Selection Weights
    5. Curvilinear Slack-Constrained SL-MPC (Native C++ / OSQP)
    6. Non-Blocking Stuck Detection & Reverse Recovery Manager
    7. Anti-Wrong-Way Watchdog & Early Gap Exit Sentry
================================================================================
"""

import os
import sys
import json
import math
from typing import Any, Dict, List, Optional, Tuple

# Ensure repository root is on sys.path for brain.vehicle_params access
_CURR_DIR = os.path.dirname(os.path.abspath(__file__))
_REPO_ROOT = os.path.abspath(os.path.join(_CURR_DIR, ".."))
if _REPO_ROOT not in sys.path:
    sys.path.insert(0, _REPO_ROOT)

from brain.vehicle_params import (
    REAR_AXLE_OFFSET_M,
    FRONT_AXLE_OFFSET_M,
    WHEELBASE,
    TRACK_REAR,
    TRACK_FRONT,
    TRACK_KINGPIN,
    WHEEL_RADIUS,
    VEHICLE_MASS,
    ACKERMANN_PERCENT,
    MAX_SERVO_RAD,
    MAX_STEERING_RAD,
    SERVO_MAX_SPEED_RAD_S,
    MOTOR_DIR,
    V_MAX_WHEEL,
    V_MAX_CRUISE,
    TIRE_MU,
    GRAVITY_G,
    A_MAX_BASE,
    ACCEL_FWD_RATIO,
    BRAKE_DECEL_RATIO,
    LAT_ACCEL_RATIO,
    ACCEL_FWD_MAX,
    BRAKE_DECEL_MAX,
    LAT_ACCEL_MAX,
    R_MIN_TURN,
    V_MIN_CRUISE,
    SLIP_GATE_SPEED_MPS,
    SLIP_THRESH_SPIN_RAD_S,
    TOF_HZ,
    PI_LOOP_HZ,
    DT_PI_LOOP,
    CONTROL_LOOP_FREQ_HZ,
    CONTROL_LOOP_DT_S,
    SIM_TIME_STEP_MS,
    UART_BAUD,
    GRID_X_MAX,
    GRID_X_MIN,
    GRID_Y_MIN,
    GRID_Y_MAX,
    GRID_RES,
    R_INFLATION_M,
    RAMP_SPEED_LIMIT_MPS,
    RAMP_CLIMB_SPEED_LIMIT_MPS,
    BRIDGE_SPEED_LIMIT_MPS,
    RAMP_ENTER_PITCH_DEG,
    RAMP_ENTER_TILT_DEG,
    RAMP_EXIT_PITCH_DEG,
    RAMP_EXIT_TILT_DEG,
    RAMP_HOLD_TIME_S,
)

# ==============================================================================
# ACTIVE PLANNER CONFIGURATION
# ==============================================================================
PLANNER_TYPE: str = "SL_MPC"


# ==============================================================================
# 1. PHYSICAL VEHICLE, SENSORS & TIMING
# (Unified and synchronized from brain/vehicle_config.json via brain.vehicle_params)
# ==============================================================================

# Simulation Physics & Actuator Step Timing
TIME_STEP_MS: float = float(SIM_TIME_STEP_MS)  # Webots basicTimeStep in ms (matches world file: 8.333333 ms = 120.0 Hz)
DT: float = TIME_STEP_MS / 1000.0              # Physics & fast actuator/IMU step duration (0.00833333 s = 1/120 s)
SIM_HZ: float = 1000.0 / TIME_STEP_MS          # Simulation physics, 4WD motors, steering, and IMU rate (120.0 Hz)

PLANNER_DECIMATION: int = 2                    # 60 Hz Pi/ToF planning on 120 Hz physics/ESP loop
TOF_TIME_STEP_MS: float = TIME_STEP_MS * PLANNER_DECIMATION  # Sim ToF sampling interval in ms
DT_PLANNER: float = DT_PI_LOOP                 # Canonical planner cycle duration (0.0166667 s = 60.0 Hz)
PLANNER_HZ: float = PI_LOOP_HZ                 # ToF scan processing & trajectory planning rate (60.0 Hz)

# Realistic Hardware Latency & Lookahead Compensation (Time-Based)
TOF_LATENCY_S: float = 0.01667          # 16.67 ms (nominal 1 frame @ 60 Hz ToF integration & transport delay)
# The 4 ToF chips measure at different moments. The costmap draws each chip from where the robot was then,
# relative to TOF_LATENCY_S ago; this limits how far from that moment a chip may be moved.
TOF_AGE_SHIFT_MAX_S: float = 0.030
# Steering command -> chassis turning takes ~80-85 ms on the car (2026-12-12 logs; reads as 100 ms in the .flog
# because of sampling), mostly servo travel and tyre build-up. 50 ms is a deliberate
# middle value: the yaw-rate projection is accurate that far, and 25-55 ms drove equally well in Webots.
# Speed needs none here: braking lag is covered by WALL_BRAKE_LAG_S.
ACTUATOR_LATENCY_S: float = 0.05000
TOTAL_LATENCY_S: float = TOF_LATENCY_S + ACTUATOR_LATENCY_S  # 66.67 ms total latency

# Discrete step counts at current DT (120 Hz in simulation = 8.333 ms):
TOF_LATENCY_STEPS: int = max(1, int(round(TOF_LATENCY_S / DT)))        # 2 steps = 16.67 ms
ACTUATOR_LATENCY_STEPS: int = max(1, int(round(ACTUATOR_LATENCY_S / DT))) # 6 steps = 50 ms
TOTAL_LATENCY_STEPS: int = TOF_LATENCY_STEPS + ACTUATOR_LATENCY_STEPS      # 8 steps = 66.7 ms

# 3.3 Sensor Device Names & Measurement Limits (16-Channel Front Rig: only_front_tofs.proto)
TOF_SENSOR_NAMES: List[str] = [
    # Front-Left Array (cross-pointing Right, 8 sensors)
    "tof_front_left_4.1deg",
    "tof_front_left_15.4deg",
    "tof_front_left_26.6deg",
    "tof_front_left_37.9deg",
    "tof_front_left_49.1deg",
    "tof_front_left_60.4deg",
    "tof_front_left_71.6deg",
    "tof_front_left_82.9deg",
    # Front-Right Array (cross-pointing Left, 8 sensors)
    "tof_front_right_4.1deg",
    "tof_front_right_15.4deg",
    "tof_front_right_26.6deg",
    "tof_front_right_37.9deg",
    "tof_front_right_49.1deg",
    "tof_front_right_60.4deg",
    "tof_front_right_71.6deg",
    "tof_front_right_82.9deg",
]
TOF_MAX_RANGE_M: float = 2.40          # meters maximum valid ToF range
TOF_MIN_RANGE_M: float = 0.001         # meters minimum valid ToF range

# Wheel Encoders
ENCODER_NAMES: Dict[str, str] = {
    "FL": "encoder FL",
    "FR": "encoder FR",
    "RL": "encoder RL",
    "RR": "encoder RR",
}

# 3.4 Dynamic Moving Obstacles (On Racing Line)
MOVING_OBSTACLE_NAMES: List[str] = ["MOVING_OBSTACLE", "MOVING_OBSTACLE_2", "MOVING_OBSTACLE_3"]
MOVING_OBSTACLE_SPEED_MPS: float = 1.00     # m/s pace along racing line (default: 1.00 m/s)
MOVING_OBSTACLE_DIRECTION: int = 1          # Direction along trajectory: +1 (Forward) or -1 (Reverse)
MOVING_OBSTACLE_Z_ELEVATION: float = 0.075  # meters elevation above track ground


# ==============================================================================
# 4. GAP SCOUTING & SELECTION WEIGHTS
# ==============================================================================

# 4.1 Gap Aperture & Lookahead Constraints
GAP_MIN_WIDTH_M: float = 0.0           # meters minimum passable aperture width
GAP_MAX_LOOKAHEAD_M: float = 2.30      # meters maximum lookahead distance for gap target
GAP_MIN_LOOKAHEAD_M: float = 0.20      # meters minimum lookahead distance

# 4.2 Candidate Evaluation Weights (GA Champion)
# Score = W_DIST * dist_factor + W_WIDTH * (width/max_w) - W_DEV_STEER * |theta - steer| - W_DEV_STRAIGHT * |theta|
WEIGHT_GAP_DISTANCE: float = 7.026     # Preference for longer/further clear gaps (GA Champion)
WEIGHT_GAP_WIDTH: float = 2.047        # Preference for wider open apertures
WEIGHT_ALIGN_STEER: float = 1.681      # Preference for turning toward where servo is already aiming
WEIGHT_ALIGN_STRAIGHT: float = 0.998   # Preference for going straight when openings are equal
WEIGHT_SIDE_CLEARANCE: float = 2.547   # Preference for steering away from close walls / side asymmetry

# 4.3 Exponential Distance Preference (1.0m Walled Track Geometry)
# Sightlines exceeding GAP_DIST_THRESH_M receive exponential distance reward
TRACK_CORRIDOR_WIDTH_M: float = 1.00   # meters physical track corridor width
GAP_DIST_THRESH_M: float = 0.95        # meters threshold distance to engage exponential gap reward
GAP_DIST_EXP_K: float = 0.717          # Exponential growth scaling factor for distance beyond threshold

# 4.4 Dual-Path Candidate Selection & Smart Challenger Arbitration
ALT_MIN_SEPARATION_M: float = 0.052    # meters minimum lateral separation between primary and challenger targets
ALT_APERTURE_BIAS: float = 1.553       # Multiplier on aperture width reward for challenger target
COSTMAP_PERSISTENCE_FRAMES: int = 0    # Body-frame obstacle persistence frames (0 = zero ghost smear)
GAP_USE_TRUE_APERTURE: int = 1         # 1 = real 180-ray angular gap width, 0 = legacy 0.30*dist
WEIGHT_GAP_CENTER: float = 0.832       # Corridor edge-clearance centering weight in gap scout
SCOUT_OBS_WIDTH_M: float = 0.22        # Effective obstacle width (m) for angular shadow projection
SCOUT_STRAIGHT_PEN_K: float = 2.50     # Base straight obstacle penalty scaling factor
SCOUT_STRAIGHT_EXP_K: float = 1.50     # Exponential curvature factor peaking at dead center (0 deg)

# 4.4 Path Scout (default; the settings above belong to the ray scout it replaced, plus its primary/challenger duel)
USE_PATH_SCOUT: int = 1                # 1 = one continuous target from drivable curves, 0 = ray scout
PATH_SCOUT_PARAMS: Dict[str, float] = {  # gene name -> default, same order as PathScoutParam in path_scout.hpp
    "path_w_depth": 13.077,            # Free distance in the target direction
    "path_depth_exp": 0.537,           # Extra growth of that term beyond path_depth_thresh_m
    "path_depth_thresh_m": 0.821,
    "path_w_open": 5.572,              # Smooth bonus for directions open further than path_open_at_m
    "path_open_at_m": 1.982,
    "path_w_side": 2.364,              # Towards the side with more room
    "path_w_center": 2.284,            # Towards the middle of an opening
    "path_w_straight": 0.738,          # Against large heading changes
    "path_w_steer": 0.0,               # Against leaving the present steering direction while the way ahead is open
    "path_memory_s": 0.003,            # How long old heading scores linger (0 = only the newest frame)
    "path_w_hold": 0.0,                # Stickiness: bonus for the target driven so far
    "path_peak_width": 0.944,          # Averages the target over headings scoring nearly as high
    "path_w_length": 2.534,            # Longer drivable curves
    "path_w_grip": 0.0,                # Against curves beyond the grip at the present speed
    "path_w_last_path": 2.926,         # Stickiness: against curves away from the last planned path
    "path_block_width_m": 0.306,       # Assumed width of an obstacle straight ahead
    "path_block_penalty": 0.507,       # Against driving at it
    "path_block_exp": 2.488,
}


# ==============================================================================
# 5. CURVILINEAR SLACK-CONSTRAINED SL-MPC (OSQP / C++ NATIVE)
# ==============================================================================

# 5.1 Prediction Horizon & Timestep
MPC_HORIZON_N: int = 30                # Prediction horizon steps (fixed at 30 in native QP sparsity table)
MPC_DT: float = 1.0 / 60.0             # seconds per horizon step (exact 60.0 Hz planning loop: ~0.016667 s)
MPC_MAX_ITER: int = 25                 # Primary OSQP iteration cap (converged, ~0.47 ms mean latency)

# 5.2 Cost Function Weights (Quadratic & Linear OSQP Penalties, GA Champion)
MPC_Q_PROGRESS: float = 23.108         # Weight encouraging forward arc-length progress
MPC_Q_CTE: float = 54.342              # Weight penalizing cross-track deviation from guide line
MPC_Q_HEADING: float = 9.685           # Weight penalizing heading error
MPC_R_STEER: float = 4.944             # Weight penalizing steering angle magnitude
MPC_R_ACCEL: float = 3.507             # Weight penalizing longitudinal acceleration/braking effort
MPC_R_STEER_RATE: float = 12.310       # Weight penalizing steering rate slew
MPC_CENTER_BIAS: float = 0.0           # Corridor centering blend in [0.0, 1.0] (0=guide line, 1=corridor midpoint)

# 5.3 Traction Circle & Dynamic Speeds
MPC_MU_FRICTION: float = TIRE_MU       # Tire friction coefficient governing grip envelope (0.86)
MPC_V_CORNER_FACTOR: float = 0.843     # Friction circle cornering speed scaling factor
MPC_V_CRUISE_MAX: float = V_MAX_CRUISE # m/s top cruising speed ceiling (4.0 m/s)
MPC_V_CRUISE_MIN: float = V_MIN_CRUISE # m/s cornering / crawl speed floor (~1.20 m/s)

# 5.4 Challenger Aliases
MPC_ALT_SWITCH_HYSTERESIS: float = 24.484                     # Cost reduction needed for challenger overthrow
MPC_ALT_MIN_SEPARATION_M: float = ALT_MIN_SEPARATION_M        # Minimum lateral separation between paths (m)
MPC_ALT_APERTURE_BIAS: float = ALT_APERTURE_BIAS              # Challenger aperture width bias multiplier
MPC_W_GAP_CLEAR: float = 10.0                                 # Lookahead depth credit & clear horizon weight (m)

# 5.5 Track-Aware Cornering & Corridor Flow Parameters (Neutral Defaults = Baseline)
MPC_USE_CORRIDOR_FLOW: int = 0                                # 1 = corridor-aware blockage & narrow-gap flow, 0 = baseline
MPC_TRACK_WIDTH_CAP_M: float = 1.25                           # One-sided track-width corridor clamp (m; >=1.25 off)
MPC_CORNER_OUTER_BIAS: float = 0.0                            # Soft outside-entry bias inside free corridor on turns
MPC_INNER_CORNER_MARGIN_M: float = 0.0                        # Inner-apex kinematic turn-radius clearance margin (m)
MPC_BLIND_TURN_KAPPA: float = 0.0                             # Blind 90-deg corner curvature floor (1/m)
MPC_BRAKE_DECEL_SCALE: float = 1.0                            # Backward braking deceleration multiplier
MPC_NARROW_CORRIDOR_V_GAIN: float = 0.0                       # Speed moderation in narrow (<0.48m) corridors

# 5.6 IMU Track-Flow Multi-Lap Predictive Optimization Parameters (Neutral Defaults = Baseline)
FLOW_OUTER_SETUP_BIAS: float = 0.0                            # Outside-in corner approach corridor bias [0, 0.85]
FLOW_APEX_BIAS: float = 0.0                                   # Turn-in inside-apex corridor bias [0, 0.85]
FLOW_GAP_BIAS: float = 0.0                                    # Gap scout angular turn-direction bias [0, 6.0]
FLOW_ALT_BIAS: float = 0.0                                    # Dual-path challenger flow arbitration credit [0, 20.0]
FLOW_SPEED_BLEND: float = 0.0                                 # Predictive curvature braking blend [0, 1.0]
FLOW_V_CORNER_SCALE: float = 0.90                             # Learned curvature cornering grip multiplier [0.65, 1.35]
FLOW_EXIT_BOOST: float = 0.0                                  # Early straight-exit throttle/grip boost [0, 0.45]
FLOW_KNOWN_GRIP_BOOST: float = 0.0                            # Open-corridor known-track cornering grip boost [0, 0.35]
FLOW_TANGENT_GAIN: float = 0.0                                # Hermite guide-spline turn-in tangent rotation [0, 0.65]
FLOW_LEAD_S: float = 0.0                                      # Speed-adaptive lookahead lead time [0, 0.35 s]

# 5.7 Emergency Safety Shield V2 Parameters
SHIELD_MODE: int = 2                                          # 0=OFF, 1=LEGACY, 2=V2
SHIELD_CHECK_HORIZON_S: float = 0.14                          # Base MPC trajectory collision-check horizon (s)
SHIELD_SPEED_HORIZON_GAIN: float = 0.018                      # Extra check horizon (s) per m/s above 1.5 m/s
SHIELD_EVADE_HORIZON_S: float = 0.15                          # Base evasion rollout horizon (s)
SHIELD_SKIP_S_M: float = 0.070                                # Initial arc-length skip (m) for side-wall inflation grace
SHIELD_MID_STEER_FRAC: float = 0.55                           # Moderate-steer evasion fraction of MAX_STEERING_RAD
SHIELD_BRAKE_SCALE: float = 0.82                              # Gentle evasion speed scale factor
SHIELD_MIN_ESCAPE_FRAC: float = 0.58                          # Min survival fraction for partial escape before reverse
SHIELD_BUMPER_OFFSET_M: float = 0.052                         # Forward bumper capsule probe offset (m)
SHIELD_MAX_CHECK_DIST_M: float = 0.41                         # Max arc-length (m) checked along best_line (prevents 90-deg corner overshoot)
SHIELD_REV_DIST_M: float = 0.22                               # Min forward clearance (m) below which all-blocked can reverse
SHIELD_ALT_ARBITRATION: int = 1                               # 1=prefer shield-safer solver in dual-path arbitration
SHIELD_REV_CONFIRM_FRAMES: int = 2                            # Consecutive reverse frames required when f_tof >= 0.24m & v >= 0.80m/s


# ==============================================================================
# 6. NON-BLOCKING STUCK & REVERSE RECOVERY MANAGER
# ==============================================================================

# 6.1 Recovery Kinematics & Speed Limits
RECOVERY_STEER_ANGLE_RAD: float = MAX_STEERING_RAD     # radians, steering lock during reverse arc
RECOVERY_REVERSE_SPEED_MPS: float = min(V_MIN_CRUISE, 1.28)  # m/s; capped because the car has no rear sensors
RECOVERY_CORRECTIVE_180_SPEED_MPS: float = V_MIN_CRUISE  # m/s full traction-circle U-turn speed (~1.33 m/s)
RECOVERY_SERVO_SLEW_RAD_S: float = SERVO_MAX_SPEED_RAD_S  # rad/s centering slew rate (15.4 rad/s at 8.4V)
RECOVERY_ARC_LOOKAHEAD_M: float = 0.146                # meters length of kinematic escape arcs projected on costmap

# 6.1b Braking for a wall ahead (caps the planner's forward speed, never raises it)
WALL_BRAKE_DECEL: float = 6.0                # m/s^2 the car reliably delivers under full braking (flight logs: 5-7)
WALL_BRAKE_LAG_S: float = 0.06               # seconds from command to braking force
WALL_TURN_RADIUS_M: float = 0.35             # meters, turn radius the approach speed is planned for (wider than full lock)
WALL_TURN_ROOM_M: float = 0.40               # meters to leave in front of the wall for the turn itself
WALL_BRAKE_FIRM_DECEL: float = 4.0           # m/s^2 needed deceleration above which braking is firm and not interrupted
WALL_BRAKE_HOLD_FRAMES: int = 4              # frames a lower speed target survives the planner's target jumping back up

# 6.2 Stall Detection Triggers & Failsafe Timeouts
RECOVERY_CLEARANCE_EXIT_M: float = 0.25      # meters (25 cm) minimum forward clearance to conclude reverse
RECOVERY_REVERSE_STROKE_MAX_S: float = 1.0  # seconds maximum reverse stroke failsafe
RECOVERY_TOTAL_TIMEOUT_S: float = 1.2       # seconds maximum total recovery duration before forced exit
RECOVERY_EXIT_MIN_TIME_S: float = 0.0        # seconds minimum recovery stroke time before clearance check
RECOVERY_180_TIMEOUT_S: float = 2.5          # seconds timeout for forward-only corrective 180 turn
RECOVERY_180_TIMEOUT_WITH_REV_S: float = 3.5 # seconds timeout for corrective 180 when reverse support engaged
RECOVERY_180_REV_CLEAR_M: float = 0.38       # meters forward clearance required to exit CORRECTIVE_180[REVERSE]
RECOVERY_180_REV_MIN_S: float = 0.1361       # seconds minimum reverse duration in CORRECTIVE_180[REVERSE]
RECOVERY_180_ALIGN_DEG: float = 30.7898      # degrees target alignment tolerance for CORRECTIVE_180 exit
RECOVERY_180_EARLY_EXIT_TURN_DEG: float = 95.0  # degrees minimum net turn before allowing early exit

RECOVERY_REVERSE_DIST_M: float = 0.30        # meters total PIVOT_REVERSE travel, roll-out to standstill included
RECOVERY_REVERSE_STOP_DECEL: float = 7.0     # m/s^2 measured stopping deceleration out of reverse
RECOVERY_REVERSE_STOP_LAG_S: float = 0.03    # seconds from stop command to braking force
RECOVERY_CANCEL_FRONT_M: float = 0.45        # meters clear ahead that cancels a reverse while still rolling forward

# 6.2b Reverse Side Vote (which way the nose swings; + = left)
REV_VOTE_GAP: float = 1.0                    # planner's gap side remembered from just before the stop
REV_VOTE_OPEN: float = 0.6                   # more open side in the live ToF readings
REV_VOTE_BREADCRUMB: float = 0.3             # breadcrumb trail (back the way we came): tie-breaker in normal corners
REV_VOTE_BREADCRUMB_UTURN: float = 1.5       # breadcrumb weight once the car is turned well past 90 deg from the trail
REV_VOTE_PIN: float = 0.3                    # one front corner touching a wall
REV_VOTE_SWITCH: float = 0.35                # opposite vote needed to change side mid-stroke
REV_GAP_MEMORY_TAU_S: float = 0.15           # gap side memory time constant

# 6.3 Multi-Criteria Exit Conditions
RECOVERY_ANY_TOF_EXIT_M: float = 0.60        # meters (60 cm) minimum clearance on at least one ToF to conclude reverse


# ==============================================================================
# 7. ANTI-WRONG-WAY WATCHDOG & EARLY GAP SENTRY
# ==============================================================================

# 7.1 Watchdog Mode & Breadcrumb History
ANTI_WRONG_WAY_MODE: str = "OPTION_1_BREADCRUMB"
AWW_BREADCRUMB_LOOKBACK_M: float = 8.0         # meters baseline historical path retained
AWW_BREADCRUMB_DURATION_SCALE: float = 0.275   # scale factor for breadcrumb fade (0.275x * 8.0m = 2.2m effective window)
AWW_BREADCRUMB_SPACING_M: float = 0.05         # meters minimum spatial spacing between breadcrumb nodes
AWW_BREADCRUMB_MAX_TIMEOUT_S: float = 6.0      # seconds maximum timeout before breadcrumb history expires
AWW_CONFIRM_TIME_S: float = 0.0543             # seconds continuous confirmation (~3-4 frames @ 60 Hz)
AWW_POST_RECOVERY_COOLDOWN_S: float = 0.3703   # seconds cooldown after CORRECTIVE_180 before re-arming
AWW_MIN_CONFIRMED_BREADCRUMBS: int = 3         # minimum confirmed opposing LOS breadcrumbs required
AWW_MAX_DETECT_DIST_M: float = 2.223           # meters forward LOS search envelope (within 2.4m ToF / 2.6m costmap)
AWW_MAX_LAT_XV_M: float = 0.538                # meters lateral in-corridor bound |lat_bc| for wrong-way LOS matching

# 7.2 Narrow-Cone Early Gap Exit Sentry
AWW_EARLY_EXIT_MIN_GAP_M: float = 1.4          # meters minimum scouted gap distance to qualify as long-path early exit
AWW_EARLY_EXIT_CONE_DEG: float = 30.0          # degrees total narrow cone width (±15 deg) oriented along candidate gap vector
AWW_EARLY_EXIT_OPPOSING_DEG: float = 110.0     # degrees heading divergence threshold for opposing breadcrumbs in gap corridor
AWW_EARLY_EXIT_MIN_BC_DIST_M: float = 0.15     # meters minimum distance from robot to evaluate opposing breadcrumbs in gap corridor (starts 15cm out)
AWW_EARLY_EXIT_CORRIDOR_HALF_WIDTH_M: float = 0.35  # meters max lateral corridor half-width for early-exit capsule
AWW_EARLY_EXIT_MIN_HALF_WIDTH_M: float = 0.08       # meters min close-range lateral half-width for early-exit capsule


# ==============================================================================
# 8. RAMP DETECTION & SPEED GOVERNOR
# (Core thresholds & limits synced from brain/vehicle_config.json via vehicle_params.py)
# ==============================================================================

ENABLE_RAMP_DETECTION: bool = True
# RAMP_SPEED_LIMIT_MPS, BRIDGE_SPEED_LIMIT_MPS, RAMP_ENTER_PITCH_DEG, RAMP_ENTER_TILT_DEG,
# RAMP_EXIT_PITCH_DEG, RAMP_EXIT_TILT_DEG, RAMP_HOLD_TIME_S are imported from brain.vehicle_params.
BRIDGE_MAX_TIME_S: float = 0.80         # The deck limit always ends after this time, whatever the IMU says
BRIDGE_MIN_CLIMB_S: float = 0.25        # Only an incline held this long counts as a climb (bumps do not)
BRIDGE_MIN_CLIMB_PITCH_DEG: float = 9.0 # Minimum filtered pitch for bridge climb (rejects flat braking accel bleed-through)
BRIDGE_REARM_S: float = 3.0             # An opposite incline this soon after a climb is its descent, not a new climb


# ==============================================================================
# 8b. ONLINE TIRE-FRICTION (MU) ESTIMATOR
# ==============================================================================

TRACTION_EST_ENABLED: bool = True
TRACTION_EST_SHADOW_MODE: bool = os.environ.get("TRACTION_EST_SHADOW_MODE", "0").strip().lower() in ("1", "true", "yes", "on")
# Real car: start from 1.0 (clean tyres) and let the estimator lower it as the tyres get dusty. The Webots
# simulator has constant grip and overrides this with SIM_TIRE_MU = 0.8 (vehicle_harness.py).
TRACTION_EST_MU_CLEAN: float = TIRE_MU       # Starting grip estimate = vehicle_config.json tire_mu (drops on slip/dust, climbs on clean high-g cornering)
TRACTION_EST_MU_MIN: float = 0.60            # Hard lower bound on the grip estimate (proven grip keeps it higher on good floors)
TRACTION_EST_MU_MAX: float = 1.15            # Upper bound on clean tire grip estimate
TRACTION_EST_MAX_DOWN_RATE: float = 0.32     # Max downward decay rate (mu/s) during confirmed saturation
TRACTION_EST_MAX_UP_RATE: float = 0.12       # Max upward correction rate (mu/s) after proven grip / clean high-g cornering
TRACTION_EST_DOWN_CONFIRM_S: float = 0.083   # Continuous confirmed saturation duration before decay (~5 frames @ 60 Hz)
TRACTION_EST_UP_CONFIRM_S: float = 0.067     # Continuous clean high-g duration before upward nudge (~4 frames @ 60 Hz)
TRACTION_EST_DOWN_MARGIN: float = 0.03       # Deadband below mu_est before decaying
TRACTION_EST_UP_MARGIN: float = 0.02         # Deadband above mu_est before nudging upward
# Grip the tyres demonstrably held (planar g for 100 ms) bounds the estimate from below until the proof expires:
TRACTION_EST_PROOF_FADE_RATE: float = 0.03   # Normal expiry of that proof (mu/s)
TRACTION_EST_PROOF_BREAK_RATE: float = 0.60  # Expiry while overloaded tyres deliver clearly less than the proof (mu/s)


# ==============================================================================
# 8c. OPPONENT DETECTOR (brain/opponent_detector.py)
# ==============================================================================
# Strict on purpose: a missed opponent costs little, a wall taken for an opponent would be rammed.
OPP_DETECTOR_ENABLED: bool = True       # only reports, does not change driving
OPP_MAX_ZONE_ANGLE_DEG: float = 65.0    # zones further to the side are not searched
OPP_MIN_RANGE_M: float = 0.10
OPP_MAX_RANGE_M: float = 1.50           # further away a robot fills less than one zone
OPP_ONE_POD_MIN_ZONES: int = 2          # zones needed when only one pod sees the object (0 = both pods always)
OPP_CLUSTER_RADIUS_M: float = 0.16      # returns this close together are one object
OPP_CLUSTER_MARGIN_M: float = 0.03      # or one zone step at their range plus this, if they stand out from the wall
OPP_CLUSTER_DEPTH_M: float = 0.12       # and their ranges differ by less than this
OPP_BEAM_CORE: float = 0.07             # tan of the half-angle of a zone that surely covers a point
OPP_SEE_PAST_M: float = 0.20            # a zone sees past a place when it reads this much further
OPP_SIDE_ANGLE_DEG: float = 30.0        # how far to each side of the object open space is searched
OPP_MIN_ALONE_FRAC: float = 0.20        # share of the track with open space on both sides
OPP_GATE_M: float = 0.12                # largest jump from the expected place between frames
OPP_MAX_TRACKS: int = 6
OPP_MAX_MISSES: int = 2                 # frames an object may vanish before it is forgotten
OPP_WINDOW_S: float = 0.35              # how much of the track is judged
OPP_MIN_TRACK_S: float = 0.12
OPP_MIN_POINTS: int = 8
OPP_SURE_FRAMES: int = 3                # frames in a row that must pass every test to be "sure"
OPP_MIN_OWN_SPEED_MPS: float = 0.40
OPP_MAX_PITCH_RAD: float = 0.14         # on slopes the zones see floor and bridge parts
OPP_MIN_SPEED_MPS: float = 0.80
OPP_MIN_ONCOMING_MPS: float = 1.00      # slower things that come toward us may be standing still
OPP_MAX_SPEED_MPS: float = 3.00         # faster than any opponent: a measuring error
OPP_MIN_MOVED_M: float = 0.20
OPP_MAX_FIT_ERR_M: float = 0.04
OPP_MIN_GAP_RATE_MPS: float = 0.25      # the distance to us must change at least this fast
OPP_LEFT_M: float = 0.20                # a place counts as left when the object is this far from it
OPP_MIN_LEFT_POINTS: int = 3
OPP_MIN_ZONES_THROUGH: int = 1          # different zones that must see through each left place
OPP_MIN_CLEAR_FRAC: float = 0.50        # share of the left places that must be seen through
OPP_MIN_STANDS_FRAC: float = 0.90       # unless it stood out from the wall beside it this often: a rival at our speed
# Following an opponent that was sure once (looser rules)
OPP_HOLD_GATE_M: float = 0.20           # how far from the expected place its returns are searched
OPP_HOLD_SIZE_M: float = 0.16           # returns this close to the best one belong to it
OPP_MIN_BOTH_FRAC: float = 0.70         # in the middle: or both pods saw it in this share of its track
OPP_HOLD_STAND_OUT_M: float = 0.09      # it must stand this far in front of the wall line beside it
OPP_HOLD_LOST_S: float = 0.35           # forgotten after this long without a return
OPP_HOLD_DOUBT_S: float = 0.17          # dropped after looking wrong for this long
OPP_HOLD_MIN_SPEED_MPS: float = 0.70
OPP_HOLD_RECENT_S: float = 0.12         # it must also have moved that fast over just this last moment
OPP_HOLD_MAX_FIT_ERR_M: float = 0.05    # "sure" only while its path is this smooth: it bends when the track slides to a wall
OPP_HOLD_CLEAR_FRAC: float = 0.40       # share of the left places that must be seen through
# With the walls learned along the lap (wall strip below): what stands free of them needs less proof
OPP_USE_WALL_STRIP: bool = True
OPP_ROOM_M: float = 0.10                # this far in front of the known wall it stands free
OPP_MIN_FREE_FRAC: float = 0.80         # share of its track that must have been that free
OPP_FREE_MIN_ZONES: int = 1             # zones needed then
OPP_FREE_MIN_TRACK_S: float = 0.07      # these four replace the values above
OPP_FREE_MIN_POINTS: int = 5
OPP_FREE_MIN_MOVED_M: float = 0.12
OPP_FREE_SURE_FRAMES: int = 1
OPP_MAX_THIN_FRAC: float = 0.30         # "sure" only when at most this share of its track rests on a single zone,
OPP_THIN_GAP_RATE_MPS: float = 0.80     # unless the distance to us changes this fast: the tunnel phantom rides along

# Wall strip (brain/wall_strip.py): the usual distance to both walls for every place on the lap
STRIP_STEP_M: float = 0.05              # spacing of the places along the lap
STRIP_CELL_M: float = 0.04              # resolution across the track
STRIP_HALF_WIDTH_M: float = 1.00        # walls further from the guide line are not stored
STRIP_AHEAD_M: float = 1.70             # how far ahead of the car the strip is used and written
STRIP_BEHIND_M: float = 0.30
STRIP_MAX_RANGE_M: float = 1.30         # longer returns are too blurred to place a wall
STRIP_LAPS: int = 7                     # the median is taken over this many latest laps
STRIP_MIN_LAPS: int = 2                 # laps needed before a wall counts as known
STRIP_BLUR: int = 1                     # neighbouring places that share their returns
STRIP_MIN_RETURNS: int = 4              # returns a lap needs at one place to count there
STRIP_FIXED_RETURNS: int = 8            # so many returns from one spot in one lap: something stands there
STRIP_FIXED_LAPS: int = 2               # in this many laps: it is fixed, like a pillar
STRIP_MIN_CONFIDENCE: float = 0.40      # of the place on the lap
STRIP_MAX_PLACE_ERR_M: float = 0.80     # own place and the place on the lap may differ this much
STRIP_MATCH_M: float = 0.15             # returns this close to the known wall correct the own place
STRIP_GAIN: float = 0.40                # share of the correction taken per frame
STRIP_DAMPING: float = 0.50             # keeps the correction small when only one wall is seen
STRIP_MIN_FIT: float = 0.40             # share of the returns that must lie on known walls
STRIP_MAX_BAD_FRAMES: int = 20          # after this many frames without, the place is searched anew
STRIP_SEARCH_MAX_ERR_M: float = 0.09    # largest mean misfit of a newly found place
STRIP_VIEW_FIT_M: float = 0.10          # an object only counts as free when this many of the other returns
STRIP_VIEW_MIN_SHARE: float = 0.80      # lie this close to the known walls
STRIP_VIEW_MIN_ZONES: int = 5
STRIP_NEAR_PLACES: int = 2              # neighbouring places checked when asking for the room at a point
STRIP_PILLAR_M: float = 0.10            # closer than this to a fixed spot counts as touching it

# Known track (brain/known_track.py): own place on a map made before the race, and its racing line
KNOWN_ZONE_RAYS_RAD = (-0.087, 0.0, 0.087)  # a zone returns the nearest thing on these rays
KNOWN_PLACES_BEHIND: int = 8            # walls of so many places of the map are looked at
KNOWN_PLACES_AHEAD: int = 48
KNOWN_MAX_RANGE_M: float = 1.60         # longer returns are not used
KNOWN_SIGMA_M: float = 0.015            # expected error of a return: this...
KNOWN_SIGMA_FRAC: float = 0.02          # ...and this share of the distance
KNOWN_GATE: float = 3.0                 # a return fits when it is off by less than so many of these errors
KNOWN_SAME_ERROR_FRAMES: float = 1.5    # errors of so many frames in a row are alike
KNOWN_SHORT_VOTE: float = 0.4           # how much a return too short for the map (another robot?) counts as a misfit
KNOWN_MAX_UNKNOWN_M: float = 2.20       # returns in front of the known walls up to here may block the line
KNOWN_FIT_RATE: float = 0.12            # smoothing of the share of fitting returns, per frame
KNOWN_FIT_START: float = 0.70           # the line is used from this share on...
KNOWN_FIT_KEEP: float = 0.55            # ...until it falls below this one
KNOWN_FIT_LOST: float = 0.40            # below this the place is searched anew
KNOWN_MAX_SIGMA_M: float = 0.08         # and only while the place is at least this certain
KNOWN_LEVEL_PITCH_RAD: float = 0.05    # on a ramp steeper than this the returns count less
KNOWN_LEVEL_PLACES: int = 32            # a ramp this near ahead: the car may look over its walls
KNOWN_MAX_TURNED_RAD: float = 0.20      # the IMU cannot be this wrong within the time below: the map must be
KNOWN_MAX_LIMIT_FRAMES: int = 60        # nor can the wheels be this wrong (KNOWN_SCALE_LIMITS) for so long
KNOWN_MAX_STRIKES: int = 2              # after so many times the map is given up until the next start
KNOWN_TURN_FORGET: float = 0.999        # per frame
KNOWN_DRIFT_ALONG: float = 0.15         # error of the wheels per metre, beyond the learned scale
KNOWN_DRIFT_SIDE: float = 0.10          # sideways slip per metre
KNOWN_DRIFT_YAW: float = 0.02           # error of the IMU turn
KNOWN_SCALE_SIGMA: float = 0.08         # how far the wheel speed may be off, before anything is learned
KNOWN_SCALE_LIMITS = (0.80, 1.15)
KNOWN_START_FRAMES: int = 20            # standing frames before the first search
KNOWN_START_SEARCH = ((0.40, 9), (0.35, 8), (0.35, 7))  # +- and steps: to the side (m), along (m), heading (rad)
KNOWN_START_FIT: float = 0.65           # share of fitting returns a found place needs
KNOWN_WAIT_CHANGE_M: float = 0.05        # waiting for the start: the view changed when more zones than this read...
KNOWN_WAIT_CHANGE_ZONES: int = 2        # ...so much else than before; then the start place is searched again
KNOWN_LOST_FIT: float = 0.80            # the same after the place was lost
KNOWN_SEARCH_PLACES: int = 18           # how many places behind and ahead are searched then
KNOWN_SEARCH_PAUSE: int = 20            # frames between two searches
KNOWN_SEARCH_TRIES: int = 6             # best candidates that are fitted exactly
KNOWN_LINE_POINTS: int = 60             # points of the line given to the planner
KNOWN_LINE_MAX_OFF_M: float = 0.50      # further from the line, or turned away from it more than this: no line
KNOWN_LINE_MAX_TURN_RAD: float = 1.0
KNOWN_LINE_PAUSE_S: float = 0.10        # after the way along the line was blocked, it must be free this long
# How the line is used. Each LINE_ parameter can also be a gene of the same name in small letters.
LINE_GUIDE: int = 1                     # 1 = the line guides plan(); 0 = its own follower (follow_line) takes over
LINE_CTE_GAIN: float = 12.0             # guide: on q_cte, how hard it keeps to the line
LINE_HEADING_GAIN: float = 3.0          # guide: on q_heading
LINE_MARGIN_M: float = 0.02             # guide: the target stays this far inside the free corridor
LINE_BLOCKED_SPEED: float = 0.80        # guide: share of the line's speed where something stands on the line
LINE_GRIP: float = 20.0                 # guide: cornering the optimiser may plan with; the line's speeds keep the limit
LINE_REJOIN_MODE: int = 1               # guide: 0 = direct fixed-line pull (legacy), 1 = 3-lookahead Frenet Hermite rejoin
LINE_STEER_RATE_GAIN: float = 30.0      # guide: multiplier on QP steering-rate penalty P_vdelta
LINE_HORIZON_EXP: float = 1.5           # guide: horizon ramp exponent on P_d[k] (0 = flat)
LINE_STRAIGHT_CTE_FLOOR: float = 0.12   # guide: fraction of CTE weight kept on straights (1.0 = constant)
LINE_CURV_SCAN_M: float = 1.20          # guide: lookahead distance (m) to detect upcoming corner curvature
LINE_KAPPA_LEAD_S: float = 0.04         # guide: curvature feedforward phase lead (s)
LINE_LOOKAHEAD_1_M: float = 0.45        # guide: near Frenet Hermite rejoin distance (m)
LINE_LOOKAHEAD_2_M: float = 1.00        # guide: mid Frenet Hermite rejoin distance (m)
LINE_LOOKAHEAD_3_M: float = 1.80        # guide: far Frenet Hermite rejoin distance (m)
LINE_LOOKAHEAD_W1: float = 0.25         # guide: weight on lookahead 1
LINE_LOOKAHEAD_W2: float = 0.45         # guide: weight on lookahead 2
LINE_LOOKAHEAD_W3: float = 0.30         # guide: weight on lookahead 3
# LINE_CONVERGE_*, LINE_STEER_LEAD_S and LINE_CLEAR_M are the follower's alone
LINE_CONVERGE_M: float = 0.22           # half of an offset is steered away on this way...
LINE_CONVERGE_S: float = 0.06           # ...plus this much per m/s
LINE_STEER_LEAD_S: float = 0.02
LINE_SPEED_LEAD_S: float = 0.0           # aligned with actuator-latency anchor (negative <= -0.10 clamped to guide_s[0] and killed braking FF)
LINE_SPEED_TAU_S: float = 0.12          # the ESP32 turns this speed error (s) into acceleration
LINE_LAT_ACCEL: float = 7.8             # speed limit in turns tighter than the line's
LINE_WHEELBASE_M: float = 0.144         # tan(steer) = curvature * (this + LINE_UNDERSTEER * speed^2)
LINE_UNDERSTEER: float = 0.0042
LINE_COSTMAP_M: float = 0.60            # so far ahead the line must be free in the costmap, like any other path
LINE_CLEAR_M: float = 0.14              # room around returns the map does not explain, from the car's middle line
LINE_SPEED_SCALE: float = 1.00          # on the speeds of the line (keeps headroom for real-world wheel_scale & braking)

# Robots ahead (brain/robot_ahead.py). The two switches can also be genes of the same name in small letters.
BRAKE_FOR_MOVING: int = 1               # 1 = brake instead of reversing while the thing close ahead moves
KNOWN_ROBOT_MOVES: int = 1              # 1 = on the known line, a robot ahead is expected to drive on
# Does it move? Compared with ToF frames so many frames ago; this many of them must show the place differently
MOVING_LOOK_BACK = (6, 8, 9, 10, 12)
MOVING_MIN_VOTES: int = 3
MOVING_MIN_CHANGE_M: float = 0.12       # by at least this much
MOVING_ZONE_RAD: float = 0.14           # zones this near to the direction of the place are asked
MOVING_HALF_WIDTH_M: float = 0.16       # only the nearest thing straight ahead is tested
MOVING_MIN_RANGE_M: float = 0.03
MOVING_MAX_RANGE_M: float = 1.00
MOVING_NEAR_M: float = 0.90             # further away the car does not brake for it
MOVING_HOLD_S: float = 0.25             # a proof is good for this long
MOVING_MAX_BRAKE_S: float = 1.0         # after braking this long the car reverses after all...
MOVING_FORGET: float = 0.5              # ...and this share of the time since then is taken off again
MOVING_STOP_GAP_M: float = 0.10         # room left in front when braking for it
MOVING_MIN_SPEED_MPS: float = 0.60      # but never slower than this: it drives on, and so do we
# The robot ahead along the lap
LAP_ROBOT_PLACES_BEHIND: int = 6
LAP_ROBOT_PILLAR_PLACES: int = 5        # so many places along the lap a pillar takes the room beside it away
LAP_ROBOT_WALL_M: float = 0.04          # returns this close to a wall are the wall
LAP_ROBOT_SIZE_M: float = 0.25          # returns within this way along the lap are one robot
LAP_ROBOT_GATE_M: float = 0.50          # further from the expected place it is another one
LAP_ROBOT_GAIN_WAY: float = 0.40
LAP_ROBOT_GAIN_SIDE: float = 0.30
LAP_ROBOT_GAIN_SPEED: float = 0.05
LAP_ROBOT_FIRST_SPEED: float = 0.70     # share of our own speed it is given when first seen
LAP_ROBOT_MAX_MPS: float = 3.5
LAP_ROBOT_LOST_S: float = 0.70          # forgotten after this long out of sight
LAP_ROBOT_TRUST_S: float = 0.30         # its speed is used only when it was seen this recently
LAP_ROBOT_BEHIND_M: float = 0.30        # forgotten when it is this far behind us
LAP_ROBOT_SPEED_SCALE: float = 0.80     # the planner is told this share of its speed...
LAP_ROBOT_SPEED_LESS: float = 0.10      # ...less this much (m/s)


# ==============================================================================
# 9. BEST GENOME AUTO-LOADING (SHARED BY PI 4, BRAIN & WEBOTS PLANNERS)
# ==============================================================================

BEST_GENOME_SOURCE_PATH: Optional[str] = None


def _find_best_genome_path() -> Optional[str]:
    """Searches local and repository paths for best_planner_genome.json."""
    candidates: List[str] = [
        os.path.join(_CURR_DIR, "best_planner_genome.json"),
        os.path.join(os.path.dirname(_CURR_DIR), "best_planner_genome.json"),
    ]
    probe = _CURR_DIR
    for _ in range(6):
        candidates.append(
            os.path.join(probe, "5_webots", "optimization", "ga_planner_optimizer", "best_planner_genome.json")
        )
        parent = os.path.dirname(probe)
        if parent == probe:
            break
        probe = parent

    for path in candidates:
        if os.path.isfile(path):
            return path
    return None


def load_best_genome_genes() -> Tuple[Dict[str, Any], Optional[str]]:
    """Loads the 'genes' dictionary from best_planner_genome.json if present."""
    path = _find_best_genome_path()
    if not path:
        return {}, None
    try:
        with open(path, "r", encoding="utf-8") as f:
            data = json.load(f)
        genes = data.get("genes") or data.get("best_genome") or {}
        if isinstance(genes, dict) and genes:
            return genes, path
    except Exception as e:
        print(f"[planner_config] Warning: Failed to load {path}: {e}", flush=True)
    return {}, None


def _apply_best_genome_overrides() -> None:
    """Overrides static planner defaults with values from best_planner_genome.json."""
    global BEST_GENOME_SOURCE_PATH
    genes, path = load_best_genome_genes()
    if not genes:
        return
    BEST_GENOME_SOURCE_PATH = path

    mapping = {
        "r_inflation_m": ("R_INFLATION_M", float),
        "target_lookahead_m": ("GAP_MAX_LOOKAHEAD_M", float),
        "w_gap_distance": ("WEIGHT_GAP_DISTANCE", float),
        "w_gap_width": ("WEIGHT_GAP_WIDTH", float),
        "w_gap_steer": ("WEIGHT_ALIGN_STEER", float),
        "w_gap_straight": ("WEIGHT_ALIGN_STRAIGHT", float),
        "w_side_clearance": ("WEIGHT_SIDE_CLEARANCE", float),
        "gap_dist_thresh_m": ("GAP_DIST_THRESH_M", float),
        "gap_dist_exp_k": ("GAP_DIST_EXP_K", float),
        "alt_min_separation_m": ("ALT_MIN_SEPARATION_M", float),
        "alt_aperture_bias": ("ALT_APERTURE_BIAS", float),
        "costmap_persistence": ("COSTMAP_PERSISTENCE_FRAMES", int),
        "use_true_aperture": ("GAP_USE_TRUE_APERTURE", int),
        "w_gap_center": ("WEIGHT_GAP_CENTER", float),
        "scout_obs_width_m": ("SCOUT_OBS_WIDTH_M", float),
        "scout_straight_pen_k": ("SCOUT_STRAIGHT_PEN_K", float),
        "scout_straight_exp_k": ("SCOUT_STRAIGHT_EXP_K", float),
        "use_path_scout": ("USE_PATH_SCOUT", int),
        "mpc_max_iter": ("MPC_MAX_ITER", int),
        "horizon_N": ("MPC_HORIZON_N", int),
        "dt": ("MPC_DT", float),
        "q_progress": ("MPC_Q_PROGRESS", float),
        "q_cte": ("MPC_Q_CTE", float),
        "q_heading": ("MPC_Q_HEADING", float),
        "r_steer": ("MPC_R_STEER", float),
        "r_accel": ("MPC_R_ACCEL", float),
        "r_steer_rate": ("MPC_R_STEER_RATE", float),
        "center_bias": ("MPC_CENTER_BIAS", float),
        "mu_friction": ("MPC_MU_FRICTION", float),
        "v_corner_factor": ("MPC_V_CORNER_FACTOR", float),
        "v_cruise_max": ("MPC_V_CRUISE_MAX", float),
        "v_cruise_min": ("MPC_V_CRUISE_MIN", float),
        "alt_switch_hysteresis": ("MPC_ALT_SWITCH_HYSTERESIS", float),
        "w_gap_clear": ("MPC_W_GAP_CLEAR", float),
        "use_corridor_flow": ("MPC_USE_CORRIDOR_FLOW", int),
        "track_width_cap_m": ("MPC_TRACK_WIDTH_CAP_M", float),
        "corner_outer_bias": ("MPC_CORNER_OUTER_BIAS", float),
        "inner_corner_margin_m": ("MPC_INNER_CORNER_MARGIN_M", float),
        "blind_turn_kappa": ("MPC_BLIND_TURN_KAPPA", float),
        "brake_decel_scale": ("MPC_BRAKE_DECEL_SCALE", float),
        "narrow_corridor_v_gain": ("MPC_NARROW_CORRIDOR_V_GAIN", float),
        "flow_outer_setup_bias": ("FLOW_OUTER_SETUP_BIAS", float),
        "flow_apex_bias": ("FLOW_APEX_BIAS", float),
        "flow_gap_bias": ("FLOW_GAP_BIAS", float),
        "flow_alt_bias": ("FLOW_ALT_BIAS", float),
        "flow_speed_blend": ("FLOW_SPEED_BLEND", float),
        "flow_v_corner_scale": ("FLOW_V_CORNER_SCALE", float),
        "flow_exit_boost": ("FLOW_EXIT_BOOST", float),
        "flow_known_grip_boost": ("FLOW_KNOWN_GRIP_BOOST", float),
        "flow_tangent_gain": ("FLOW_TANGENT_GAIN", float),
        "flow_lead_s": ("FLOW_LEAD_S", float),
        "shield_mode": ("SHIELD_MODE", int),
        "shield_check_horizon_s": ("SHIELD_CHECK_HORIZON_S", float),
        "shield_speed_horizon_gain": ("SHIELD_SPEED_HORIZON_GAIN", float),
        "shield_evade_horizon_s": ("SHIELD_EVADE_HORIZON_S", float),
        "shield_skip_s_m": ("SHIELD_SKIP_S_M", float),
        "shield_mid_steer_frac": ("SHIELD_MID_STEER_FRAC", float),
        "shield_brake_scale": ("SHIELD_BRAKE_SCALE", float),
        "shield_min_escape_frac": ("SHIELD_MIN_ESCAPE_FRAC", float),
        "shield_bumper_offset_m": ("SHIELD_BUMPER_OFFSET_M", float),
        "shield_max_check_dist_m": ("SHIELD_MAX_CHECK_DIST_M", float),
        "shield_rev_dist_m": ("SHIELD_REV_DIST_M", float),
        "shield_alt_arbitration": ("SHIELD_ALT_ARBITRATION", int),
        "shield_rev_confirm_frames": ("SHIELD_REV_CONFIRM_FRAMES", int),
        "recovery_steer_angle_rad": ("RECOVERY_STEER_ANGLE_RAD", float),
        "recovery_clearance_exit_m": ("RECOVERY_CLEARANCE_EXIT_M", float),
        "recovery_arc_lookahead_m": ("RECOVERY_ARC_LOOKAHEAD_M", float),
        "traction_est_enabled": ("TRACTION_EST_ENABLED", lambda v: bool(int(v)) if isinstance(v, (int, float)) else bool(v)),
        "traction_est_shadow_mode": ("TRACTION_EST_SHADOW_MODE", lambda v: bool(int(v)) if isinstance(v, (int, float)) else bool(v)),
        "traction_mu_clean": ("TRACTION_EST_MU_CLEAN", float),
        "traction_mu_min": ("TRACTION_EST_MU_MIN", float),
        "traction_mu_max": ("TRACTION_EST_MU_MAX", float),
        "traction_max_down_rate": ("TRACTION_EST_MAX_DOWN_RATE", float),
        "traction_max_up_rate": ("TRACTION_EST_MAX_UP_RATE", float),
    }

    g = globals()
    for gene_key, (const_name, cast) in mapping.items():
        if gene_key in genes:
            g[const_name] = cast(genes[gene_key])

    for gene_key in PATH_SCOUT_PARAMS:
        if gene_key in genes:
            PATH_SCOUT_PARAMS[gene_key] = float(genes[gene_key])

    # Keep alias constants synchronized
    g["MPC_ALT_MIN_SEPARATION_M"] = g["ALT_MIN_SEPARATION_M"]
    g["MPC_ALT_APERTURE_BIAS"] = g["ALT_APERTURE_BIAS"]


_apply_best_genome_overrides()
