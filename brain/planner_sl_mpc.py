"""
================================================================================
  C++ NATIVE ENGINE: CURVILINEAR SLACK-CONSTRAINED SL-MPC
  - Native AVX2 C++ implementation via ctypes and embedded OSQP solver
  - High-performance replacement for Python prototype
  - Sub-millisecond compute budget (~0.3 ms vs ~26 ms Python)
================================================================================
"""

import ctypes
import math
import os
import sys
import time
from typing import Any, Dict, List, Optional, Tuple, Union
import numpy as np

try:
    from .planner_config import (
        MPC_HORIZON_N,
        MPC_DT,
        MPC_MAX_ITER,
        MPC_Q_PROGRESS,
        MPC_Q_CTE,
        MPC_Q_HEADING,
        MPC_R_STEER,
        MPC_R_ACCEL,
        MPC_R_STEER_RATE,
        MPC_CENTER_BIAS,
        MPC_MU_FRICTION,
        MPC_V_CORNER_FACTOR,
        MPC_V_CRUISE_MAX,
        MPC_V_CRUISE_MIN,
        MPC_ALT_SWITCH_HYSTERESIS,
        MPC_ALT_MIN_SEPARATION_M,
        MPC_ALT_APERTURE_BIAS,
        MPC_W_GAP_CLEAR,
        MPC_USE_CORRIDOR_FLOW,
        MPC_TRACK_WIDTH_CAP_M,
        MPC_CORNER_OUTER_BIAS,
        MPC_INNER_CORNER_MARGIN_M,
        MPC_BLIND_TURN_KAPPA,
        MPC_BRAKE_DECEL_SCALE,
        MPC_NARROW_CORRIDOR_V_GAIN,
        DT_PLANNER,
    )
except ImportError:
    from planner_config import (
        MPC_HORIZON_N,
        MPC_DT,
        MPC_MAX_ITER,
        MPC_Q_PROGRESS,
        MPC_Q_CTE,
        MPC_Q_HEADING,
        MPC_R_STEER,
        MPC_R_ACCEL,
        MPC_R_STEER_RATE,
        MPC_CENTER_BIAS,
        MPC_MU_FRICTION,
        MPC_V_CORNER_FACTOR,
        MPC_V_CRUISE_MAX,
        MPC_V_CRUISE_MIN,
        MPC_ALT_SWITCH_HYSTERESIS,
        MPC_ALT_MIN_SEPARATION_M,
        MPC_ALT_APERTURE_BIAS,
        MPC_W_GAP_CLEAR,
        MPC_USE_CORRIDOR_FLOW,
        MPC_TRACK_WIDTH_CAP_M,
        MPC_CORNER_OUTER_BIAS,
        MPC_INNER_CORNER_MARGIN_M,
        MPC_BLIND_TURN_KAPPA,
        MPC_BRAKE_DECEL_SCALE,
        MPC_NARROW_CORRIDOR_V_GAIN,
        DT_PLANNER,
    )

CURR_DIR = os.path.dirname(os.path.abspath(__file__))
DLL_PATH = None
_ext = ".dll" if sys.platform == "win32" else ".so"
candidates = [
    os.path.join(CURR_DIR, f"curvilinear_sl_mpc{_ext}"),
    os.path.join(os.getcwd(), f"curvilinear_sl_mpc{_ext}"),
    os.path.abspath(os.path.join(CURR_DIR, "..", "2_pi4", f"curvilinear_sl_mpc{_ext}")),
    os.path.abspath(os.path.join(CURR_DIR, "..", "..", "..", "..", "..", "2_pi4", f"curvilinear_sl_mpc{_ext}")),
]
for _cand in candidates:
    if os.path.exists(_cand):
        DLL_PATH = _cand
        break

CPP_AVAILABLE = False
_lib = None

if os.path.exists(DLL_PATH):
    try:
        _lib = ctypes.CDLL(DLL_PATH)
        CPP_AVAILABLE = True
    except Exception as e:
        print(f"[Warning] Failed to load curvilinear_sl_mpc.dll: {e}", flush=True)

PROBE_CALLBACK_TYPE = ctypes.CFUNCTYPE(
    ctypes.c_int,
    ctypes.c_void_p,
    ctypes.POINTER(ctypes.c_float),
    ctypes.POINTER(ctypes.c_float),
    ctypes.c_int,
)

if CPP_AVAILABLE and _lib is not None:
    _lib.sl_mpc_create.argtypes = [
        ctypes.c_void_p, ctypes.c_void_p,
        ctypes.c_int,
        ctypes.c_double,
        ctypes.c_double, ctypes.c_double, ctypes.c_double,
        ctypes.c_double, ctypes.c_double, ctypes.c_double,
        ctypes.c_double, ctypes.c_double,
        ctypes.c_double, ctypes.c_double,
    ]
    _lib.sl_mpc_create.restype = ctypes.c_void_p

    _lib.sl_mpc_destroy.argtypes = [ctypes.c_void_p]
    _lib.sl_mpc_destroy.restype = None

    _lib.sl_mpc_set_costmap.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p]
    _lib.sl_mpc_set_costmap.restype = None

    if hasattr(_lib, "sl_mpc_set_mu"):
        _lib.sl_mpc_set_mu.argtypes = [ctypes.c_void_p, ctypes.c_double]
        _lib.sl_mpc_set_mu.restype = None

    if hasattr(_lib, "sl_mpc_get_mu"):
        _lib.sl_mpc_get_mu.argtypes = [ctypes.c_void_p]
        _lib.sl_mpc_get_mu.restype = ctypes.c_double

    if hasattr(_lib, "sl_mpc_get_v_cruise_min"):
        _lib.sl_mpc_get_v_cruise_min.argtypes = [ctypes.c_void_p]
        _lib.sl_mpc_get_v_cruise_min.restype = ctypes.c_double

    if hasattr(_lib, "sl_mpc_set_center_bias"):
        _lib.sl_mpc_set_center_bias.argtypes = [ctypes.c_void_p, ctypes.c_double]
        _lib.sl_mpc_set_center_bias.restype = None

    if hasattr(_lib, "sl_mpc_set_racing_params"):
        _lib.sl_mpc_set_racing_params.argtypes = [
            ctypes.c_void_p,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_int,
        ]
        _lib.sl_mpc_set_racing_params.restype = None

    if hasattr(_lib, "sl_mpc_set_context"):
        _lib.sl_mpc_set_context.argtypes = [
            ctypes.c_void_p,
            ctypes.c_double,
            ctypes.c_int,
        ]
        _lib.sl_mpc_set_context.restype = None

    if hasattr(_lib, "sl_mpc_set_advanced_params"):
        _lib.sl_mpc_set_advanced_params.argtypes = [
            ctypes.c_void_p,
            ctypes.c_int,
            ctypes.c_double,
        ]
        _lib.sl_mpc_set_advanced_params.restype = None

    if hasattr(_lib, "sl_mpc_set_track_flow"):
        _lib.sl_mpc_set_track_flow.argtypes = [
            ctypes.c_void_p,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
        ]
        _lib.sl_mpc_set_track_flow.restype = None

    if hasattr(_lib, "sl_mpc_set_track_flow_params"):
        _lib.sl_mpc_set_track_flow_params.argtypes = [
            ctypes.c_void_p,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
        ]
        _lib.sl_mpc_set_track_flow_params.restype = None

    if hasattr(_lib, "sl_mpc_get_shield_active"):
        _lib.sl_mpc_get_shield_active.argtypes = [ctypes.c_void_p]
        _lib.sl_mpc_get_shield_active.restype = ctypes.c_int

    if hasattr(_lib, "sl_mpc_get_shield_severity"):
        _lib.sl_mpc_get_shield_severity.argtypes = [ctypes.c_void_p]
        _lib.sl_mpc_get_shield_severity.restype = ctypes.c_int

    if hasattr(_lib, "sl_mpc_set_shield_params"):
        _lib.sl_mpc_set_shield_params.argtypes = [
            ctypes.c_void_p,
            ctypes.c_int,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
        ]
        _lib.sl_mpc_set_shield_params.restype = None

    if hasattr(_lib, "sl_mpc_reset"):
        _lib.sl_mpc_reset.argtypes = [ctypes.c_void_p]
        _lib.sl_mpc_reset.restype = None

    if hasattr(_lib, "sl_mpc_set_max_iter"):
        _lib.sl_mpc_set_max_iter.argtypes = [ctypes.c_void_p, ctypes.c_int]
        _lib.sl_mpc_set_max_iter.restype = None

    _lib.sl_mpc_plan.argtypes = [
        ctypes.c_void_p,
        ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_double,
        ctypes.c_double, ctypes.c_double, ctypes.c_double,
        ctypes.POINTER(ctypes.c_double),
        ctypes.POINTER(ctypes.c_double),
        ctypes.POINTER(ctypes.c_double),
        ctypes.POINTER(ctypes.c_int),
        ctypes.POINTER(ctypes.c_int),
    ]
    _lib.sl_mpc_plan.restype = ctypes.c_int

    if hasattr(_lib, "sl_mpc_plan_projected"):
        _lib.sl_mpc_plan_projected.argtypes = [
            ctypes.c_void_p,
            ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_double,
            ctypes.c_double, ctypes.c_double, ctypes.c_double,
            ctypes.c_double, ctypes.c_double, ctypes.c_double,
            ctypes.POINTER(ctypes.c_double),
            ctypes.POINTER(ctypes.c_double),
            ctypes.POINTER(ctypes.c_double),
            ctypes.POINTER(ctypes.c_int),
            ctypes.POINTER(ctypes.c_int),
        ]
        _lib.sl_mpc_plan_projected.restype = ctypes.c_int

    if hasattr(_lib, "sl_mpc_follow_line"):
        _P_DBL = ctypes.POINTER(ctypes.c_double)
        _lib.sl_mpc_follow_line.argtypes = [
            ctypes.c_void_p, ctypes.c_int, _P_DBL, _P_DBL, _P_DBL, _P_DBL,
            ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_double,
            ctypes.c_int, _P_DBL, _P_DBL, _P_DBL, _P_DBL, _P_DBL,
        ]
        _lib.sl_mpc_follow_line.restype = ctypes.c_int

    if hasattr(_lib, "sl_mpc_set_unknown_velocity"):
        _lib.sl_mpc_set_unknown_velocity.argtypes = [ctypes.c_void_p, ctypes.c_double, ctypes.c_double]
        _lib.sl_mpc_set_unknown_velocity.restype = None

    if hasattr(_lib, "sl_mpc_set_guide"):
        _P_DBL = ctypes.POINTER(ctypes.c_double)
        _lib.sl_mpc_set_guide.argtypes = [ctypes.c_void_p, ctypes.c_int, _P_DBL, _P_DBL, _P_DBL, _P_DBL, _P_DBL]
        _lib.sl_mpc_set_guide.restype = None

    _lib.sl_mpc_get_best_line.argtypes = [
        ctypes.c_void_p,
        ctypes.POINTER(ctypes.c_double),
        ctypes.POINTER(ctypes.c_double),
        ctypes.c_int,
    ]
    _lib.sl_mpc_get_best_line.restype = ctypes.c_int

    _lib.sl_mpc_get_guide_line.argtypes = [
        ctypes.c_void_p,
        ctypes.POINTER(ctypes.c_double),
        ctypes.POINTER(ctypes.c_double),
        ctypes.c_int,
    ]
    _lib.sl_mpc_get_guide_line.restype = ctypes.c_int

    _lib.sl_mpc_get_corridor.argtypes = [
        ctypes.c_void_p,
        ctypes.POINTER(ctypes.c_double),
        ctypes.POINTER(ctypes.c_double),
        ctypes.POINTER(ctypes.c_double),
        ctypes.POINTER(ctypes.c_double),
        ctypes.c_int,
    ]
    _lib.sl_mpc_get_corridor.restype = ctypes.c_int

    _lib.sl_mpc_get_shield_branches.argtypes = [
        ctypes.c_void_p,
        ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_int), ctypes.POINTER(ctypes.c_int),
        ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_int), ctypes.POINTER(ctypes.c_int),
        ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_int), ctypes.POINTER(ctypes.c_int),
        ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_int), ctypes.POINTER(ctypes.c_int),
        ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_int), ctypes.POINTER(ctypes.c_int),
        ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_int), ctypes.POINTER(ctypes.c_int),
        ctypes.POINTER(ctypes.c_int),
        ctypes.POINTER(ctypes.c_int),
    ]
    _lib.sl_mpc_get_shield_branches.restype = ctypes.c_int


class CppCurvilinearSLMPC:
    """
    High-Performance Native C++ Curvilinear SL-MPC Planner.
    100% Drop-In Compatible with CurvilinearSLMPC.
    """

    _guided = False  # set_guide()

    def __init__(
        self,
        costmap_engine: any = None,
        horizon_N: int = MPC_HORIZON_N,
        dt: float = MPC_DT,
        q_progress: float = MPC_Q_PROGRESS,
        q_cte: float = MPC_Q_CTE,
        q_heading: float = MPC_Q_HEADING,
        r_steer: float = MPC_R_STEER,
        r_accel: float = MPC_R_ACCEL,
        r_steer_rate: float = MPC_R_STEER_RATE,
        mu_friction: float = MPC_MU_FRICTION,
        v_corner_factor: float = MPC_V_CORNER_FACTOR,
        v_cruise_max: float = MPC_V_CRUISE_MAX,
        v_cruise_min: float = MPC_V_CRUISE_MIN,
        alt_switch_hysteresis: float = MPC_ALT_SWITCH_HYSTERESIS,
        alt_min_separation_m: float = MPC_ALT_MIN_SEPARATION_M,
        alt_aperture_bias: float = MPC_ALT_APERTURE_BIAS,
        w_gap_clear: float = MPC_W_GAP_CLEAR,
        center_bias: float = MPC_CENTER_BIAS,
        track_width_cap_m: float = MPC_TRACK_WIDTH_CAP_M,
        corner_outer_bias: float = MPC_CORNER_OUTER_BIAS,
        inner_corner_margin_m: float = MPC_INNER_CORNER_MARGIN_M,
        blind_turn_kappa: float = MPC_BLIND_TURN_KAPPA,
        brake_decel_scale: float = MPC_BRAKE_DECEL_SCALE,
        narrow_corridor_v_gain: float = MPC_NARROW_CORRIDOR_V_GAIN,
        use_corridor_flow: int = MPC_USE_CORRIDOR_FLOW,
        fix_yaw_sign: int = 1,
        mpc_v_nom_min: float = 1.20,
        mpc_max_iter: int = MPC_MAX_ITER,
        flow_outer_setup_bias: float = 0.0,
        flow_apex_bias: float = 0.0,
        flow_speed_blend: float = 0.0,
        flow_exit_boost: float = 0.0,
        flow_tangent_gain: float = 0.0,
        flow_known_grip_boost: float = 0.0,
        flow_alt_bias: float = 0.0,
        shield_mode: int = 2,
        shield_check_horizon_s: float = 0.14,
        shield_speed_horizon_gain: float = 0.018,
        shield_evade_horizon_s: float = 0.15,
        shield_skip_s_m: float = 0.070,
        shield_mid_steer_frac: float = 0.55,
        shield_brake_scale: float = 0.82,
        shield_min_escape_frac: float = 0.58,
        shield_bumper_offset_m: float = 0.052,
        shield_max_check_dist_m: float = 0.41,
        shield_rev_dist_m: float = 0.22,
        shield_alt_arbitration: Optional[int] = None,
        **kwargs,
    ):
        self._costmap = costmap_engine
        self.N = int(horizon_N)
        self.dt = float(dt)
        self.q_progress = float(q_progress)
        self.q_cte = float(q_cte)
        self.q_heading = float(q_heading)
        self.r_steer = float(r_steer)
        self.r_accel = float(r_accel)
        self.r_steer_rate = float(r_steer_rate)
        self.mu_friction = float(mu_friction)
        self._base_mu_friction = max(0.20, float(mu_friction))
        self.v_corner_factor = float(v_corner_factor)
        self.v_cruise_max = float(v_cruise_max)
        self.v_cruise_min = float(v_cruise_min)
        self._base_v_cruise_min = float(v_cruise_min)
        self.alt_switch_hysteresis = float(alt_switch_hysteresis)
        self.alt_min_separation_m = float(alt_min_separation_m)
        self.alt_aperture_bias = float(alt_aperture_bias)
        self.w_gap_clear = float(kwargs.get("alt_lookahead_depth_weight", w_gap_clear))
        self.center_bias = max(0.0, min(1.0, float(center_bias)))
        self.track_width_cap_m = max(0.0, float(track_width_cap_m))
        self.corner_outer_bias = max(0.0, min(1.0, float(corner_outer_bias)))
        self.inner_corner_margin_m = max(0.0, min(0.25, float(inner_corner_margin_m)))
        self.blind_turn_kappa = max(0.0, min(3.0, float(blind_turn_kappa)))
        self.brake_decel_scale = max(0.4, min(1.5, float(brake_decel_scale)))
        self.narrow_corridor_v_gain = max(0.0, min(1.0, float(narrow_corridor_v_gain)))
        self.use_corridor_flow = int(bool(use_corridor_flow))
        self.fix_yaw_sign = int(bool(fix_yaw_sign))
        self.mpc_v_nom_min = max(0.80, min(3.50, float(mpc_v_nom_min)))
        self.mpc_max_iter = max(6, min(35, int(mpc_max_iter)))
        self.flow_outer_setup_bias = max(0.0, min(1.0, float(flow_outer_setup_bias)))
        self.flow_apex_bias = max(0.0, min(1.0, float(flow_apex_bias)))
        self.flow_speed_blend = max(0.0, min(1.0, float(flow_speed_blend)))
        self.flow_exit_boost = max(0.0, min(0.60, float(flow_exit_boost)))
        self.flow_tangent_gain = max(0.0, min(0.80, float(flow_tangent_gain)))
        self.flow_known_grip_boost = max(0.0, min(0.50, float(flow_known_grip_boost)))
        self.flow_alt_bias = max(0.0, min(30.0, float(flow_alt_bias)))
        self.shield_mode = max(0, min(2, int(shield_mode)))
        self.shield_check_horizon_s = max(0.08, min(0.45, float(shield_check_horizon_s)))
        self.shield_speed_horizon_gain = max(0.0, min(0.12, float(shield_speed_horizon_gain)))
        self.shield_evade_horizon_s = max(0.08, min(0.35, float(shield_evade_horizon_s)))
        self.shield_skip_s_m = max(0.0, min(0.15, float(shield_skip_s_m)))
        self.shield_mid_steer_frac = max(0.20, min(0.85, float(shield_mid_steer_frac)))
        self.shield_brake_scale = max(0.35, min(1.00, float(shield_brake_scale)))
        self.shield_min_escape_frac = max(0.25, min(1.01, float(shield_min_escape_frac)))
        self.shield_bumper_offset_m = max(0.02, min(0.10, float(shield_bumper_offset_m)))
        self.shield_max_check_dist_m = max(0.25, min(1.20, float(shield_max_check_dist_m)))
        self.shield_rev_dist_m = max(0.12, min(0.45, float(shield_rev_dist_m)))
        self.shield_alt_arbitration = (
            int(bool(shield_alt_arbitration))
            if shield_alt_arbitration is not None
            else (1 if self.shield_mode == 2 else 0)
        )
        self._flow_conf = 0.0
        self._flow_signal_dir = 0.0
        self.dt_actuator = DT_PLANNER
        self.nx = 7
        self.nu = 2
        self._last_winner = 0
        self._active_target: Optional[Tuple[float, float]] = None
        # True: the first target is the line to drive, the second only a way out when that line is blocked
        self.single_line: bool = False
        self._last_alt_target: Optional[Tuple[float, float]] = None

        # Preallocated ctypes outputs
        self._out_steer = ctypes.c_double(0.0)
        self._out_speed = ctypes.c_double(0.0)
        self._out_best_cost = ctypes.c_double(0.0)
        self._out_osqp_iters = ctypes.c_int(0)
        self._out_status_code = ctypes.c_int(0)

        self._max_pts = 64
        self._buf_xs1 = (ctypes.c_double * self._max_pts)()
        self._buf_ys1 = (ctypes.c_double * self._max_pts)()
        self._buf_xs2 = (ctypes.c_double * self._max_pts)()
        self._buf_ys2 = (ctypes.c_double * self._max_pts)()
        self._buf_xs3 = (ctypes.c_double * self._max_pts)()
        self._buf_ys3 = (ctypes.c_double * self._max_pts)()
        self._buf_xs4 = (ctypes.c_double * self._max_pts)()
        self._buf_ys4 = (ctypes.c_double * self._max_pts)()

        self._buf_xs5 = (ctypes.c_double * self._max_pts)()
        self._buf_ys5 = (ctypes.c_double * self._max_pts)()
        self._buf_xs6 = (ctypes.c_double * self._max_pts)()
        self._buf_ys6 = (ctypes.c_double * self._max_pts)()

        self._shield_k1_l_cnt = ctypes.c_int(0)
        self._shield_k1_l_safe = ctypes.c_int(0)
        self._shield_k1_r_cnt = ctypes.c_int(0)
        self._shield_k1_r_safe = ctypes.c_int(0)

        self._shield_k2_l_cnt = ctypes.c_int(0)
        self._shield_k2_l_safe = ctypes.c_int(0)
        self._shield_k2_r_cnt = ctypes.c_int(0)
        self._shield_k2_r_safe = ctypes.c_int(0)

        self._shield_straight_cnt = ctypes.c_int(0)
        self._shield_straight_safe = ctypes.c_int(0)
        self._shield_straight_zero_cnt = ctypes.c_int(0)
        self._shield_straight_zero_safe = ctypes.c_int(0)

        self._shield_active = ctypes.c_int(0)
        self._shield_chosen = ctypes.c_int(-1)

        cm_handle, probe_fn_ptr = self._resolve_costmap()

        # Handle 1: Primary Racing Line solver
        self._handle = _lib.sl_mpc_create(
            cm_handle,
            probe_fn_ptr,
            int(self.N),
            float(self.dt),
            float(self.q_progress),
            float(self.q_cte),
            float(self.q_heading),
            float(self.r_steer),
            float(self.r_accel),
            float(self.r_steer_rate),
            float(self.mu_friction),
            float(self.v_corner_factor),
            float(self.v_cruise_max),
            float(self.v_cruise_min),
        )

        # Handle 2: Smart Challenger Alternative Line solver
        self._handle_alt = _lib.sl_mpc_create(
            cm_handle,
            probe_fn_ptr,
            int(self.N),
            float(self.dt),
            float(self.q_progress),
            float(self.q_cte),
            float(self.q_heading),
            float(self.r_steer),
            float(self.r_accel),
            float(self.r_steer_rate),
            float(self.mu_friction),
            float(self.v_corner_factor),
            float(self.v_cruise_max),
            float(self.v_cruise_min),
        )

        if not self._handle:
            raise RuntimeError("Failed to create C++ CurvilinearSLMPCNative instance")

        # Deterministic 60 Hz iteration caps (prevents tail latency overruns on ARM Cortex-A72)
        if hasattr(_lib, "sl_mpc_set_max_iter"):
            if self._handle:
                _lib.sl_mpc_set_max_iter(self._handle, 14)
            if self._handle_alt:
                _lib.sl_mpc_set_max_iter(self._handle_alt, 6)

        self.set_center_bias(self.center_bias)
        self.set_racing_params(
            track_width_cap_m=self.track_width_cap_m,
            corner_outer_bias=self.corner_outer_bias,
            inner_corner_margin_m=self.inner_corner_margin_m,
            blind_turn_kappa=self.blind_turn_kappa,
            brake_decel_scale=self.brake_decel_scale,
            narrow_corridor_v_gain=self.narrow_corridor_v_gain,
            use_corridor_flow=self.use_corridor_flow,
        )
        if hasattr(_lib, "sl_mpc_set_advanced_params"):
            for h in (self._handle, self._handle_alt):
                if h:
                    _lib.sl_mpc_set_advanced_params(
                        h, ctypes.c_int(self.fix_yaw_sign), ctypes.c_double(self.mpc_v_nom_min)
                    )
        self.set_track_flow_params(
            outer_setup_bias=self.flow_outer_setup_bias,
            apex_bias=self.flow_apex_bias,
            speed_blend=self.flow_speed_blend,
            exit_boost=self.flow_exit_boost,
            tangent_gain=self.flow_tangent_gain,
            known_grip_boost=self.flow_known_grip_boost,
            alt_bias=self.flow_alt_bias,
        )
        self.set_shield_params(
            shield_mode=self.shield_mode,
            check_horizon_s=self.shield_check_horizon_s,
            speed_horizon_gain=self.shield_speed_horizon_gain,
            evade_horizon_s=self.shield_evade_horizon_s,
            skip_s_m=self.shield_skip_s_m,
            mid_steer_frac=self.shield_mid_steer_frac,
            brake_scale=self.shield_brake_scale,
            min_escape_frac=self.shield_min_escape_frac,
            bumper_offset_m=self.shield_bumper_offset_m,
            max_check_dist_m=self.shield_max_check_dist_m,
            rev_dist_m=self.shield_rev_dist_m,
            alt_arbitration=self.shield_alt_arbitration,
        )

    def set_shield_params(
        self,
        shield_mode: int = 2,
        check_horizon_s: float = 0.14,
        speed_horizon_gain: float = 0.018,
        evade_horizon_s: float = 0.15,
        skip_s_m: float = 0.070,
        mid_steer_frac: float = 0.55,
        brake_scale: float = 0.82,
        min_escape_frac: float = 0.58,
        bumper_offset_m: float = 0.052,
        max_check_dist_m: float = 0.41,
        rev_dist_m: float = 0.22,
        alt_arbitration: Optional[int] = None,
    ) -> None:
        """Configures Emergency Shield parameters on both primary and challenger C++ solvers."""
        self.shield_mode = max(0, min(2, int(shield_mode)))
        self.shield_check_horizon_s = max(0.08, min(0.45, float(check_horizon_s)))
        self.shield_speed_horizon_gain = max(0.0, min(0.12, float(speed_horizon_gain)))
        self.shield_evade_horizon_s = max(0.08, min(0.35, float(evade_horizon_s)))
        self.shield_skip_s_m = max(0.0, min(0.15, float(skip_s_m)))
        self.shield_mid_steer_frac = max(0.20, min(0.85, float(mid_steer_frac)))
        self.shield_brake_scale = max(0.35, min(1.00, float(brake_scale)))
        self.shield_min_escape_frac = max(0.25, min(1.01, float(min_escape_frac)))
        self.shield_bumper_offset_m = max(0.02, min(0.10, float(bumper_offset_m)))
        self.shield_max_check_dist_m = max(0.25, min(1.20, float(max_check_dist_m)))
        self.shield_rev_dist_m = max(0.12, min(0.45, float(rev_dist_m)))
        if alt_arbitration is not None:
            self.shield_alt_arbitration = int(bool(alt_arbitration))
        if _lib is not None and hasattr(_lib, "sl_mpc_set_shield_params"):
            for h in (getattr(self, "_handle", None), getattr(self, "_handle_alt", None)):
                if h:
                    _lib.sl_mpc_set_shield_params(
                        h,
                        ctypes.c_int(self.shield_mode),
                        ctypes.c_double(self.shield_check_horizon_s),
                        ctypes.c_double(self.shield_speed_horizon_gain),
                        ctypes.c_double(self.shield_evade_horizon_s),
                        ctypes.c_double(self.shield_skip_s_m),
                        ctypes.c_double(self.shield_mid_steer_frac),
                        ctypes.c_double(self.shield_brake_scale),
                        ctypes.c_double(self.shield_min_escape_frac),
                        ctypes.c_double(self.shield_bumper_offset_m),
                        ctypes.c_double(self.shield_max_check_dist_m),
                        ctypes.c_double(self.shield_rev_dist_m),
                    )

    def reset_active_target(self) -> None:
        """Resets the currently tracked active corridor/target line and OSQP solver warm-start."""
        self._active_target = None
        self._last_alt_target = None
        self._last_winner = 0
        if _lib is not None and hasattr(_lib, "sl_mpc_reset"):
            if hasattr(self, "_handle") and self._handle:
                _lib.sl_mpc_reset(self._handle)
            if hasattr(self, "_handle_alt") and self._handle_alt:
                _lib.sl_mpc_reset(self._handle_alt)

    def set_dynamic_mu(self, new_mu: float) -> None:
        """
        Dynamically updates the tire friction coefficient governing the grip envelope,
        scaled corner floor v_cruise_min, and OSQP solver constraints in native C++ SL-MPC.
        """
        clamped_mu = max(0.20, min(1.50, float(new_mu)))
        self.mu_friction = clamped_mu
        mu_ratio = max(0.20, clamped_mu / max(0.20, self._base_mu_friction))
        self.v_cruise_min = max(
            0.45,
            min(self.v_cruise_max, self._base_v_cruise_min * math.sqrt(mu_ratio)),
        )
        if _lib is not None and hasattr(_lib, "sl_mpc_set_mu"):
            if hasattr(self, "_handle") and self._handle:
                _lib.sl_mpc_set_mu(self._handle, ctypes.c_double(self.mu_friction))
            if hasattr(self, "_handle_alt") and self._handle_alt:
                _lib.sl_mpc_set_mu(self._handle_alt, ctypes.c_double(self.mu_friction))

    def get_cpp_mu(self) -> float:
        """Returns active mu_friction stored inside the native C++ primary solver."""
        if _lib is not None and hasattr(_lib, "sl_mpc_get_mu") and getattr(self, "_handle", None):
            return float(_lib.sl_mpc_get_mu(self._handle))
        return float(self.mu_friction)

    def get_cpp_v_cruise_min(self) -> float:
        """Returns active scaled v_cruise_min stored inside the native C++ primary solver."""
        if _lib is not None and hasattr(_lib, "sl_mpc_get_v_cruise_min") and getattr(self, "_handle", None):
            return float(_lib.sl_mpc_get_v_cruise_min(self._handle))
        return float(self.v_cruise_min)

    def set_center_bias(self, center_bias: float) -> None:
        """Updates the corridor centering blend [0.0, 1.0] on both primary and challenger C++ solvers."""
        self.center_bias = max(0.0, min(1.0, float(center_bias)))
        if _lib is not None and hasattr(_lib, "sl_mpc_set_center_bias"):
            if hasattr(self, "_handle") and self._handle:
                _lib.sl_mpc_set_center_bias(self._handle, ctypes.c_double(self.center_bias))
            if hasattr(self, "_handle_alt") and self._handle_alt:
                _lib.sl_mpc_set_center_bias(self._handle_alt, ctypes.c_double(self.center_bias))

    def set_racing_params(
        self,
        track_width_cap_m: float = 0.0,
        corner_outer_bias: float = 0.0,
        inner_corner_margin_m: float = 0.0,
        blind_turn_kappa: float = 0.0,
        brake_decel_scale: float = 1.0,
        narrow_corridor_v_gain: float = 0.0,
        use_corridor_flow: int = 0,
    ) -> None:
        """Updates racing-line and corridor-flow parameters on both primary and challenger solvers."""
        self.track_width_cap_m = max(0.0, float(track_width_cap_m))
        self.corner_outer_bias = max(0.0, min(1.0, float(corner_outer_bias)))
        self.inner_corner_margin_m = max(0.0, min(0.25, float(inner_corner_margin_m)))
        self.blind_turn_kappa = max(0.0, min(3.0, float(blind_turn_kappa)))
        self.brake_decel_scale = max(0.4, min(1.5, float(brake_decel_scale)))
        self.narrow_corridor_v_gain = max(0.0, min(1.0, float(narrow_corridor_v_gain)))
        self.use_corridor_flow = int(bool(use_corridor_flow))
        if _lib is not None and hasattr(_lib, "sl_mpc_set_racing_params"):
            for h in (getattr(self, "_handle", None), getattr(self, "_handle_alt", None)):
                if h:
                    _lib.sl_mpc_set_racing_params(
                        h,
                        ctypes.c_double(self.track_width_cap_m),
                        ctypes.c_double(self.corner_outer_bias),
                        ctypes.c_double(self.inner_corner_margin_m),
                        ctypes.c_double(self.blind_turn_kappa),
                        ctypes.c_double(self.brake_decel_scale),
                        ctypes.c_double(self.narrow_corridor_v_gain),
                        ctypes.c_int(self.use_corridor_flow),
                    )

    def set_track_flow_params(
        self,
        outer_setup_bias: float = 0.0,
        apex_bias: float = 0.0,
        speed_blend: float = 0.0,
        exit_boost: float = 0.0,
        tangent_gain: float = 0.0,
        known_grip_boost: float = 0.0,
        alt_bias: float = 0.0,
    ) -> None:
        """Configures IMU track-flow predictive racing weights on both primary and challenger solvers."""
        self.flow_outer_setup_bias = max(0.0, min(1.0, float(outer_setup_bias)))
        self.flow_apex_bias = max(0.0, min(1.0, float(apex_bias)))
        self.flow_speed_blend = max(0.0, min(1.0, float(speed_blend)))
        self.flow_exit_boost = max(0.0, min(0.60, float(exit_boost)))
        self.flow_tangent_gain = max(0.0, min(0.80, float(tangent_gain)))
        self.flow_known_grip_boost = max(0.0, min(0.50, float(known_grip_boost)))
        self.flow_alt_bias = max(0.0, min(30.0, float(alt_bias)))
        if _lib is not None and hasattr(_lib, "sl_mpc_set_track_flow_params"):
            for h in (getattr(self, "_handle", None), getattr(self, "_handle_alt", None)):
                if h:
                    _lib.sl_mpc_set_track_flow_params(
                        h,
                        ctypes.c_double(self.flow_outer_setup_bias),
                        ctypes.c_double(self.flow_apex_bias),
                        ctypes.c_double(self.flow_speed_blend),
                        ctypes.c_double(self.flow_exit_boost),
                        ctypes.c_double(self.flow_tangent_gain),
                        ctypes.c_double(self.flow_known_grip_boost),
                    )

    def set_track_flow_state(
        self,
        confidence: float = 0.0,
        kappa_near: float = 0.0,
        kappa_mid: float = 0.0,
        approach_setup: float = 0.0,
        exit_straightness: float = 0.0,
        v_limit_mps: float = 10.0,
        flow_signal_dir: float = 0.0,
    ) -> None:
        """Updates instantaneous IMU track-flow lookahead cues on both C++ solvers."""
        self._flow_conf = max(0.0, min(1.0, float(confidence)))
        self._flow_signal_dir = max(-1.0, min(1.0, float(flow_signal_dir)))
        if _lib is not None and hasattr(_lib, "sl_mpc_set_track_flow"):
            for h in (getattr(self, "_handle", None), getattr(self, "_handle_alt", None)):
                if h:
                    _lib.sl_mpc_set_track_flow(
                        h,
                        ctypes.c_double(self._flow_conf),
                        ctypes.c_double(float(kappa_near)),
                        ctypes.c_double(float(kappa_mid)),
                        ctypes.c_double(float(approach_setup)),
                        ctypes.c_double(float(exit_straightness)),
                        ctypes.c_double(float(v_limit_mps)),
                    )

    @property
    def alt_lookahead_depth_weight(self) -> float:
        return self.w_gap_clear

    @alt_lookahead_depth_weight.setter
    def alt_lookahead_depth_weight(self, val: float):
        self.w_gap_clear = float(val)

    @property
    def costmap(self):
        return getattr(self, "_costmap", None)

    @costmap.setter
    def costmap(self, cm):
        self._costmap = cm
        cm_handle, probe_fn_ptr = self._resolve_costmap()
        if hasattr(self, "_handle") and self._handle:
            _lib.sl_mpc_set_costmap(self._handle, cm_handle, probe_fn_ptr)
        if hasattr(self, "_handle_alt") and self._handle_alt:
            _lib.sl_mpc_set_costmap(self._handle_alt, cm_handle, probe_fn_ptr)

    def _resolve_costmap(self):
        """Extracts native costmap pointer and direct C-ABI probe function pointer."""
        if self._costmap is None:
            return None, None

        if hasattr(self._costmap, "_handle") and self._costmap._handle:
            try:
                try:
                    from . import cpp_smart_hybrid_costmap
                except ImportError:
                    import cpp_smart_hybrid_costmap
                lib_cm = cpp_smart_hybrid_costmap._lib
                probe_addr = ctypes.cast(lib_cm.costmap_probe_path, ctypes.c_void_p).value
                return ctypes.c_void_p(self._costmap._handle), ctypes.c_void_p(probe_addr)
            except Exception as e:
                print(f"[Warning] SL-MPC native costmap probe unavailable ({e}); "
                      f"falling back to SLOW Python probe callback", flush=True)

        if hasattr(self._costmap, "probe_path"):
            def _py_probe_cb(h, xs_ptr, ys_ptr, count):
                xs_arr = np.ctypeslib.as_array(xs_ptr, shape=(count,))
                ys_arr = np.ctypeslib.as_array(ys_ptr, shape=(count,))
                return 1 if self._costmap.probe_path(xs_arr, ys_arr) else 0

            self._cb_ref = PROBE_CALLBACK_TYPE(_py_probe_cb)
            fn_addr = ctypes.cast(self._cb_ref, ctypes.c_void_p).value
            return ctypes.c_void_p(1), ctypes.c_void_p(fn_addr)

        return None, None

    @property
    def _shield_arbitrates(self) -> bool:
        return bool(self.shield_alt_arbitration) and self.shield_mode != 0 and _lib is not None

    @staticmethod
    def _shield_severity(handle) -> int:
        """How badly the shield had to intervene on this solver's line (3 = every way forward is blocked)."""
        if hasattr(_lib, "sl_mpc_get_shield_severity"):
            return int(_lib.sl_mpc_get_shield_severity(handle))
        if hasattr(_lib, "sl_mpc_get_shield_active"):
            return int(_lib.sl_mpc_get_shield_active(handle))
        return 0

    def plan(
        self,
        xg: float,
        yg: float,
        theta_g: float,
        aperture_width: float,
        v_current: float,
        steer_current: float,
        yaw_rate_current: float,
        extra_targets: Optional[List[Tuple[float, float, float]]] = None,
        x0: float = 0.0,
        y0: float = 0.0,
        psi0: float = 0.0,
        t_frame_start: Optional[float] = None,
        frame_budget_ms: float = 15.5,
        pitch_rad: float = 0.0,
        full_telemetry: bool = True,
    ) -> Dict[str, any]:
        """
        Solves the Curvilinear SL-MPC QP using high-speed native C++ core.
        Tracks active line identity, associates perception candidates to Incumbent vs Challenger,
        and arbitrates using alt_switch_hysteresis cost margin.
        """
        # ----------------------------------------------------------------------
        # 0. CANDIDATE ASSOCIATION (INCUMBENT VS CHALLENGER)
        # ----------------------------------------------------------------------
        targets = []
        if extra_targets and len(extra_targets) > 0:
            targets = list(extra_targets)
        elif xg is not None and yg is not None:
            targets = [(float(xg), float(yg), float(aperture_width))]

        if not targets:
            targets = [(0.0, 1.20, 0.40)]

        if self._guided:  # the known line decides where to go, not one of two gaps
            targets = targets[:1]

        prim_target = targets[0]
        alt_target = targets[1] if len(targets) >= 2 else None

        # Associate incoming stateless candidates with tracked active target
        if self._active_target is not None and len(targets) >= 2 and not self.single_line:
            act_x, act_y = self._active_target
            d0 = math.hypot(targets[0][0] - act_x, targets[0][1] - act_y)
            d1 = math.hypot(targets[1][0] - act_x, targets[1][1] - act_y)

            is_clear_0 = bool(targets[0][3]) if len(targets[0]) >= 4 else (math.hypot(targets[0][0], targets[0][1]) >= 2.20)
            is_clear_1 = bool(targets[1][3]) if len(targets[1]) >= 4 else (math.hypot(targets[1][0], targets[1][1]) >= 2.20)

            # If target 1 is closer to our currently followed line, target 1 is Incumbent
            # UNLESS target 1 is blocked by an obstacle while target 0 is completely clear (1.8m opening).
            if d1 < d0 and d1 <= 0.45:
                if (not is_clear_1) and is_clear_0:
                    prim_target = targets[0]
                    alt_target = targets[1]
                else:
                    prim_target = targets[1]
                    alt_target = targets[0]
            elif d0 <= 0.45:
                if (not is_clear_0) and is_clear_1:
                    prim_target = targets[1]
                    alt_target = targets[0]
                else:
                    prim_target = targets[0]
                    alt_target = targets[1]

        tx_prim, ty_prim, ap_prim = prim_target[:3]
        is_clear_prim = bool(prim_target[3]) if len(prim_target) >= 4 else (math.hypot(tx_prim, ty_prim) >= 2.20)
        theta_prim = math.atan2(tx_prim - x0, max(0.20, ty_prim - y0))

        has_opposite_gap = 0
        if alt_target is not None:
            dx_p = tx_prim - x0
            dx_a = alt_target[0] - x0
            is_clear_a = bool(alt_target[3]) if len(alt_target) >= 4 else (math.hypot(alt_target[0], alt_target[1]) >= 1.40)
            if (dx_p * dx_a < -0.005) and (is_clear_a or math.hypot(alt_target[0] - x0, alt_target[1] - y0) >= 1.10):
                has_opposite_gap = 1

        if _lib is not None and hasattr(_lib, "sl_mpc_set_context"):
            if self._handle:
                _lib.sl_mpc_set_context(self._handle, ctypes.c_double(float(pitch_rad)), ctypes.c_int(has_opposite_gap))
            if hasattr(self, "_handle_alt") and self._handle_alt:
                _lib.sl_mpc_set_context(self._handle_alt, ctypes.c_double(float(pitch_rad)), ctypes.c_int(has_opposite_gap))

        t_opt_0 = time.perf_counter()
        t_opt_cpu_0 = time.process_time()

        # ----------------------------------------------------------------------
        # 1. SOLVE INCUMBENT (PRIMARY) RACING LINE
        # ----------------------------------------------------------------------
        # Dynamic Primary OSQP Iteration Scaling based on whole-pipeline budget elapsed so far:
        # Prevents tail-latency overruns when perception (costmap + gap scout) took longer.
        if hasattr(_lib, "sl_mpc_set_max_iter") and self._handle:
            if t_frame_start is not None:
                elapsed_prior_ms = (time.perf_counter() - t_frame_start) * 1000.0
                target_deadline_ms = min(float(frame_budget_ms), 13.2)
                budget_for_prim_ms = target_deadline_ms - elapsed_prior_ms - 0.5  # Reserve 0.5ms for shield
                if budget_for_prim_ms >= 8.0:
                    max_iter_prim = self.mpc_max_iter
                elif budget_for_prim_ms >= 4.5:
                    max_iter_prim = min(10, self.mpc_max_iter)
                else:
                    max_iter_prim = 6
            else:
                max_iter_prim = self.mpc_max_iter
            _lib.sl_mpc_set_max_iter(self._handle, max_iter_prim)

        t_prim_0 = time.perf_counter()
        if hasattr(_lib, "sl_mpc_plan_projected"):
            success_prim = _lib.sl_mpc_plan_projected(
                self._handle,
                float(tx_prim), float(ty_prim), float(theta_prim), float(ap_prim),
                float(v_current), float(steer_current), float(yaw_rate_current),
                float(x0), float(y0), float(psi0),
                ctypes.byref(self._out_steer),
                ctypes.byref(self._out_speed),
                ctypes.byref(self._out_best_cost),
                ctypes.byref(self._out_osqp_iters),
                ctypes.byref(self._out_status_code),
            )
        else:
            success_prim = _lib.sl_mpc_plan(
                self._handle,
                float(tx_prim), float(ty_prim), float(theta_prim), float(ap_prim),
                float(v_current), float(steer_current), float(yaw_rate_current),
                ctypes.byref(self._out_steer),
                ctypes.byref(self._out_speed),
                ctypes.byref(self._out_best_cost),
                ctypes.byref(self._out_osqp_iters),
                ctypes.byref(self._out_status_code),
            )

        status_prim = self._out_status_code.value
        cmd_steer_prim = float(self._out_steer.value)
        cmd_speed_prim = float(self._out_speed.value)
        cost_prim = float(self._out_best_cost.value)
        iters_prim = int(self._out_osqp_iters.value)

        if full_telemetry:
            n_best_prim = _lib.sl_mpc_get_best_line(self._handle, self._buf_xs1, self._buf_ys1, self._max_pts)
            best_line_prim = [[float(self._buf_xs1[i]), float(self._buf_ys1[i])] for i in range(n_best_prim)]
        else:
            best_line_prim = []
        guide_line_prim = []
        t_prim_ms = (time.perf_counter() - t_prim_0) * 1000.0

        # ----------------------------------------------------------------------
        # 2. SOLVE SMART CHALLENGER ALTERNATIVE LINE (if available)
        # ----------------------------------------------------------------------
        has_challenger = False
        status_alt = -1
        cmd_steer_alt = 0.0
        cmd_speed_alt = self.v_cruise_min
        cost_alt = 1e9
        best_line_alt = []
        t_alt_ms = 0.0
        iters_alt = 0

        # Budget-conscious challenger solve with at least 1 iteration:
        # When distinct alternative target exists (has_sep):
        # - Capped iteration budget (8 iters) if remaining frame budget >= 5.5 ms.
        # - Fallback to single iteration (max_iter = 1) when budget is tight (>= 3.2 ms).
        # - Hard skip challenger if remaining budget < 3.2 ms to guarantee strict 60 Hz compliance.
        if alt_target is not None and hasattr(self, "_handle_alt") and self._handle_alt:
            tx_alt, ty_alt, ap_alt = alt_target[:3]
            is_clear_alt = bool(alt_target[3]) if len(alt_target) >= 4 else (math.hypot(tx_alt, ty_alt) >= 2.20)
            min_sep = getattr(self, "alt_min_separation_m", 0.06)
            has_sep = (math.hypot(tx_alt - tx_prim, ty_alt - ty_prim) >= min_sep or abs(tx_alt - tx_prim) >= (min_sep * 0.7))

            if has_sep:
                # Strict Whole-Pipeline Frame Budget Enforcement (Guaranteed < 16.6 ms worst-case):
                # Measure total time spent across the ENTIRE single-frame pipeline so far:
                # (perception + motion latency comp + costmap update + gap scout + primary MPC solve)
                t_check = time.perf_counter()
                elapsed_so_far_ms = ((t_check - t_frame_start) * 1000.0) if t_frame_start is not None else t_prim_ms
                target_deadline_ms = min(float(frame_budget_ms), 13.2)
                budget_remaining_ms = target_deadline_ms - elapsed_so_far_ms

                # Hard budget allocation (calibrated to ARM64 Cortex-A72 execution profile):
                # - High budget (10 iters): ONLY IF budget_remaining >= 6.5 ms
                # - Single iter (1 iter, ~1.2 ms + 0.5 ms shield): IF budget_remaining >= 4.8 ms
                # - Under 4.8 ms: HARD SKIP challenger to guarantee worst-case frame strictly < 16.6 ms!
                if budget_remaining_ms >= 6.5:
                    has_challenger = True
                    max_iter_alt = 10
                elif budget_remaining_ms >= 4.8:
                    has_challenger = True
                    max_iter_alt = 1
                else:
                    has_challenger = False

                if self.single_line and status_prim == 0 and not (self._shield_arbitrates and self._shield_severity(self._handle) >= 3):
                    has_challenger = False

                if has_challenger:
                    if hasattr(_lib, "sl_mpc_reset"):
                        if (
                            self._last_alt_target is None
                            or math.hypot(tx_alt - self._last_alt_target[0], ty_alt - self._last_alt_target[1]) > 0.45
                        ):
                            _lib.sl_mpc_reset(self._handle_alt)
                    self._last_alt_target = (float(tx_alt), float(ty_alt))
                    if hasattr(_lib, "sl_mpc_set_max_iter"):
                        _lib.sl_mpc_set_max_iter(self._handle_alt, max_iter_alt)
                    t_alt_0 = time.perf_counter()
                    theta_alt = math.atan2(tx_alt - x0, max(0.20, ty_alt - y0))
                    if hasattr(_lib, "sl_mpc_plan_projected"):
                        _lib.sl_mpc_plan_projected(
                            self._handle_alt,
                            float(tx_alt), float(ty_alt), float(theta_alt), float(ap_alt),
                            float(v_current), float(steer_current), float(yaw_rate_current),
                            float(x0), float(y0), float(psi0),
                            ctypes.byref(self._out_steer),
                            ctypes.byref(self._out_speed),
                            ctypes.byref(self._out_best_cost),
                            ctypes.byref(self._out_osqp_iters),
                            ctypes.byref(self._out_status_code),
                        )
                    else:
                        _lib.sl_mpc_plan(
                            self._handle_alt,
                            float(tx_alt), float(ty_alt), float(theta_alt), float(ap_alt),
                            float(v_current), float(steer_current), float(yaw_rate_current),
                            ctypes.byref(self._out_steer),
                            ctypes.byref(self._out_speed),
                            ctypes.byref(self._out_best_cost),
                            ctypes.byref(self._out_osqp_iters),
                            ctypes.byref(self._out_status_code),
                        )
                    status_alt = self._out_status_code.value
                    iters_alt = int(self._out_osqp_iters.value)
                    cmd_steer_alt = float(self._out_steer.value)
                    cmd_speed_alt = float(self._out_speed.value)
                    cost_alt = float(self._out_best_cost.value)
                    if full_telemetry:
                        n_best_alt = _lib.sl_mpc_get_best_line(self._handle_alt, self._buf_xs1, self._buf_ys1, self._max_pts)
                        best_line_alt = [[float(self._buf_xs1[i]), float(self._buf_ys1[i])] for i in range(n_best_alt)]
                    t_alt_ms = (time.perf_counter() - t_alt_0) * 1000.0

        # ----------------------------------------------------------------------
        # 3. ARBITRATION BETWEEN INCUMBENT AND CHALLENGER
        # ----------------------------------------------------------------------
        candidate_lines = (
            ([best_line_prim, best_line_alt] if (has_challenger and best_line_alt) else [best_line_prim])
            if full_telemetry else []
        )

        winner = 0
        depth_credit = 0.0
        if has_challenger:
            primary_ok = (status_prim == 0)
            alt_ok = (status_alt == 0)
            sev_prim = 0
            sev_alt = 0
            if self._shield_arbitrates:
                sev_prim = self._shield_severity(self._handle)
                sev_alt = self._shield_severity(self._handle_alt)
            if not primary_ok and alt_ok:
                # Primary line blocked/infeasible, challenger clear: immediate safety switch
                winner = 1
            elif primary_ok and not alt_ok:
                # Challenger infeasible, primary safe: retain primary
                winner = 0
            elif self.shield_alt_arbitration and sev_prim >= 3 and sev_alt < sev_prim:
                # Primary is ALL_BLOCKED_REVERSE while Challenger has a forward path
                winner = 1
            elif self.shield_alt_arbitration and sev_alt >= 3 and sev_prim < sev_alt:
                # Challenger is ALL_BLOCKED_REVERSE while Primary has a forward path
                winner = 0
            elif self.single_line:
                winner = 0
            elif is_clear_alt and not is_clear_prim:
                # Challenger reaches unobstructed open horizon while primary terminates in an obstacle:
                # The clear opening decisively takes precedence over the obstructed path!
                winner = 1
            elif is_clear_prim and not is_clear_alt:
                # Primary is unobstructed while challenger hits an obstacle:
                # Retain primary unobstructed racing line!
                winner = 0
            elif primary_ok and alt_ok:
                # Both are clear or both are obstructed: arbitrate using MPC dynamic cost with hysteresis and depth credit
                d_prim = math.hypot(tx_prim, ty_prim)
                d_alt = math.hypot(tx_alt, ty_alt)
                depth_diff = d_alt - d_prim

                # Base depth credit proportional to lookahead advantage
                depth_credit = self.w_gap_clear * depth_diff

                # Method 2B: Soft dual-path track-flow tie-breaker (favors passing side aligned with upcoming turn)
                if self.flow_alt_bias > 1e-4 and self._flow_conf > 0.15 and abs(self._flow_signal_dir) > 0.05:
                    # theta < 0 is LEFT -> -sin(theta) > 0 for LEFT; +flow_signal_dir favors LEFT
                    align_prim = -math.sin(theta_prim)
                    align_alt = -math.sin(theta_alt)
                    depth_credit += self.flow_alt_bias * self._flow_conf * self._flow_signal_dir * (align_alt - align_prim)

                # Challenger must beat Incumbent by hysteresis cost margin minus lookahead depth credit
                if (cost_alt - depth_credit + self.alt_switch_hysteresis) < cost_prim:
                    winner = 1
                else:
                    winner = 0

        # Update active tracked target to the winning line's target
        if winner == 1 and alt_target is not None:
            self._active_target = (alt_target[0], alt_target[1])
        else:
            self._active_target = (prim_target[0], prim_target[1])
        self._last_winner = winner

        win_handle = self._handle_alt if (winner == 1 and hasattr(self, "_handle_alt") and self._handle_alt) else self._handle

        if full_telemetry:
            n_guide = _lib.sl_mpc_get_guide_line(win_handle, self._buf_xs1, self._buf_ys1, self._max_pts)
            guide_line_win = [[float(self._buf_xs1[i]), float(self._buf_ys1[i])] for i in range(n_guide)] if n_guide > 0 else guide_line_prim

            n_corr = _lib.sl_mpc_get_corridor(win_handle, self._buf_xs1, self._buf_ys1, self._buf_xs2, self._buf_ys2, self._max_pts)
            corridor_left = [[float(self._buf_xs1[i]), float(self._buf_ys1[i])] for i in range(n_corr)]
            corridor_right = [[float(self._buf_xs2[i]), float(self._buf_ys2[i])] for i in range(n_corr)]

            # Extract Emergency Shield evasion branches (Step 0 Left/Right, Step 2 Left/Right, MPC Straight, Zero-Steer Straight)
            t_shield_0 = time.perf_counter()
            _lib.sl_mpc_get_shield_branches(
                win_handle,
                self._buf_xs1, self._buf_ys1, ctypes.byref(self._shield_k1_l_cnt), ctypes.byref(self._shield_k1_l_safe),
                self._buf_xs2, self._buf_ys2, ctypes.byref(self._shield_k1_r_cnt), ctypes.byref(self._shield_k1_r_safe),
                self._buf_xs3, self._buf_ys3, ctypes.byref(self._shield_k2_l_cnt), ctypes.byref(self._shield_k2_l_safe),
                self._buf_xs4, self._buf_ys4, ctypes.byref(self._shield_k2_r_cnt), ctypes.byref(self._shield_k2_r_safe),
                self._buf_xs5, self._buf_ys5, ctypes.byref(self._shield_straight_cnt), ctypes.byref(self._shield_straight_safe),
                self._buf_xs6, self._buf_ys6, ctypes.byref(self._shield_straight_zero_cnt), ctypes.byref(self._shield_straight_zero_safe),
                ctypes.byref(self._shield_active), ctypes.byref(self._shield_chosen)
            )

            n_k1_l = int(self._shield_k1_l_cnt.value)
            n_k1_r = int(self._shield_k1_r_cnt.value)
            n_k2_l = int(self._shield_k2_l_cnt.value)
            n_k2_r = int(self._shield_k2_r_cnt.value)
            n_str  = int(self._shield_straight_cnt.value)
            n_str_zero = int(self._shield_straight_zero_cnt.value)

            k1_left_branch  = [[float(self._buf_xs1[i]), float(self._buf_ys1[i])] for i in range(n_k1_l)] if n_k1_l > 0 else []
            k1_right_branch = [[float(self._buf_xs2[i]), float(self._buf_ys2[i])] for i in range(n_k1_r)] if n_k1_r > 0 else []
            k2_left_branch  = [[float(self._buf_xs3[i]), float(self._buf_ys3[i])] for i in range(n_k2_l)] if n_k2_l > 0 else []
            k2_right_branch = [[float(self._buf_xs4[i]), float(self._buf_ys4[i])] for i in range(n_k2_r)] if n_k2_r > 0 else []
            straight_branch = [[float(self._buf_xs5[i]), float(self._buf_ys5[i])] for i in range(n_str)]  if n_str  > 0 else []
            straight_zero_branch = [[float(self._buf_xs6[i]), float(self._buf_ys6[i])] for i in range(n_str_zero)] if n_str_zero > 0 else []
        else:
            guide_line_win = []
            corridor_left = []
            corridor_right = []
            t_shield_0 = time.perf_counter()
            _lib.sl_mpc_get_shield_branches(
                win_handle,
                None, None, None, ctypes.byref(self._shield_k1_l_safe),
                None, None, None, ctypes.byref(self._shield_k1_r_safe),
                None, None, None, ctypes.byref(self._shield_k2_l_safe),
                None, None, None, ctypes.byref(self._shield_k2_r_safe),
                None, None, None, ctypes.byref(self._shield_straight_safe),
                None, None, None, ctypes.byref(self._shield_straight_zero_safe),
                ctypes.byref(self._shield_active), ctypes.byref(self._shield_chosen)
            )

        chosen_id = int(self._shield_chosen.value)
        chosen_name = None
        if chosen_id == 0:
            chosen_name = "k2_left"
        elif chosen_id == 1:
            chosen_name = "k2_right"
        elif chosen_id == 2:
            chosen_name = "k1_left"
        elif chosen_id == 3:
            chosen_name = "k1_right"
        elif chosen_id == 4:
            chosen_name = "reverse"  # All evasion paths blocked — recovery manager should reverse

        if full_telemetry:
            shield_info = {
                "active": bool(self._shield_active.value),
                "chosen_id": chosen_id,
                "chosen_name": chosen_name,
                "reverse_suggested": (chosen_id == 4),  # True when all 5-step evasion arcs are blocked
                "k1_left": k1_left_branch,
                "k1_left_safe": bool(self._shield_k1_l_safe.value),
                "k1_right": k1_right_branch,
                "k1_right_safe": bool(self._shield_k1_r_safe.value),
                "k2_left": k2_left_branch,
                "k2_left_safe": bool(self._shield_k2_l_safe.value),
                "k2_right": k2_right_branch,
                "k2_right_safe": bool(self._shield_k2_r_safe.value),
                "straight": straight_branch,
                "straight_safe": bool(self._shield_straight_safe.value),
                "straight_mpc": straight_branch,
                "straight_mpc_safe": bool(self._shield_straight_safe.value),
                "straight_zero": straight_zero_branch,
                "straight_zero_safe": bool(self._shield_straight_zero_safe.value),
            }
        else:
            shield_info = {
                "active": bool(self._shield_active.value),
                "chosen_id": chosen_id,
                "chosen_name": chosen_name,
                "reverse_suggested": (chosen_id == 4),
                "k1_left_safe": bool(self._shield_k1_l_safe.value),
                "k1_right_safe": bool(self._shield_k1_r_safe.value),
                "k2_left_safe": bool(self._shield_k2_l_safe.value),
                "k2_right_safe": bool(self._shield_k2_r_safe.value),
                "straight_safe": bool(self._shield_straight_safe.value),
                "straight_zero_safe": bool(self._shield_straight_zero_safe.value),
            }
        t_shield_ms = (time.perf_counter() - t_shield_0) * 1000.0

        # ----------------------------------------------------------------------
        # 4. PACKAGE ACTIVE CONTROL COMMANDS
        # ----------------------------------------------------------------------
        shield_is_active = bool(self._shield_active.value)
        if winner == 1:
            best_line = best_line_alt
            cmd_steer = cmd_steer_alt
            cmd_speed = cmd_speed_alt
            status_desc = "CHALLENGER_OVERTHROW"
            active_cost = cost_alt
        elif status_prim == 0:
            best_line = best_line_prim
            cmd_steer = cmd_steer_prim
            cmd_speed = cmd_speed_prim
            status_desc = "OPTIMAL_OSQP_MPC"
            active_cost = cost_prim
        else:
            best_line = best_line_prim
            cmd_steer = cmd_steer_prim
            cmd_speed = cmd_speed_prim if shield_is_active else self.v_cruise_min
            status_desc = "FALLBACK_SL_MPC"
            active_cost = cost_prim

        t_opt_total_ms = (time.perf_counter() - t_opt_0) * 1000.0
        t_opt_cpu_ms = (time.process_time() - t_opt_cpu_0) * 1000.0

        return {
            "cmd_steer_rad": cmd_steer,
            "cmd_speed_mps": cmd_speed,
            "osqp_status": "solved" if (status_prim == 0 or status_alt == 0) else "fallback",
            "osqp_iters": iters_prim,
            "osqp_iters_alt": iters_alt,
            "status_prim": status_prim,
            "status_alt": status_alt if has_challenger else None,
            "best_cost": active_cost,
            "cost_primary": cost_prim,
            "cost_alt": cost_alt if has_challenger else None,
            "depth_credit": depth_credit,
            "winner_id": winner,
            "status": status_desc,
            "best_line": best_line,
            "guide_line": guide_line_win,
            "candidate_lines": candidate_lines,
            "corridor_left": corridor_left,
            "corridor_right": corridor_right,
            "shield": shield_info,
            "opt_ms": round(t_opt_total_ms, 2),
            "opt_cpu_ms": round(t_opt_cpu_ms, 2),
            "opt_prim_ms": round(t_prim_ms, 2),
            "opt_alt_ms": round(t_alt_ms, 2),
            "opt_shield_ms": round(t_shield_ms, 2),
        }

    def set_guide(self, line: Any, params: Any = None) -> bool:
        """The line plan() keeps to instead of heading for the gap: x, y, curvature, speed in the costmap's frame as
        C-ordered float64 arrays, params in the order of GuideParam. None = no line. False = this library cannot."""
        self._guided = False
        if not hasattr(_lib, "sl_mpc_set_guide"):
            return False
        if line is None:
            _lib.sl_mpc_set_guide(self._handle, 0, None, None, None, None, None)
            return False
        ptr = [a.ctypes.data_as(ctypes.POINTER(ctypes.c_double)) for a in (*line, params)]
        _lib.sl_mpc_set_guide(self._handle, len(line[0]), *ptr)
        self._guided = len(line[0]) >= 4
        return self._guided

    def follow_line(self, line: Any, params: Any, v_current: float, steer_current: float,
                    x0: float, y0: float, psi0: float, unknown: Any,
                    unknown_v: Tuple[float, float] = (0.0, 0.0)) -> Optional[Dict[str, Any]]:
        """Steers along a given line (x, y, curvature, speed in the costmap's frame, C-ordered float64 arrays).
        unknown: x and y of things the map does not know, same frame. unknown_v: how they move (m/s to the right, ahead).

        None when the way along it is not free in the live costmap or the shield would step in: call plan() then.
        """
        if not hasattr(_lib, "sl_mpc_follow_line"):
            return None
        t0 = time.perf_counter()
        if hasattr(_lib, "sl_mpc_set_unknown_velocity"):
            _lib.sl_mpc_set_unknown_velocity(self._handle, *unknown_v)
        ptr = [a.ctypes.data_as(ctypes.POINTER(ctypes.c_double)) for a in (*line, *unknown)]
        steer, speed = ctypes.c_double(0.0), ctypes.c_double(0.0)
        ok = _lib.sl_mpc_follow_line(
            self._handle, len(line[0]), *ptr[:4], v_current, steer_current, x0, y0, psi0, len(unknown[0]), *ptr[4:],
            params.ctypes.data_as(ctypes.POINTER(ctypes.c_double)), ctypes.byref(steer), ctypes.byref(speed))
        self.line_state = int(ok)  # 1 = followed, -1 = blocked in the costmap, -2 = the shield would step in
        if ok <= 0:
            return None
        n = _lib.sl_mpc_get_best_line(self._handle, self._buf_xs1, self._buf_ys1, self._max_pts)
        return {
            "cmd_steer_rad": steer.value, "cmd_speed_mps": speed.value, "status": "KNOWN_LINE",
            "osqp_status": "line", "osqp_iters": 0, "winner_id": 0, "best_cost": 0.0,
            "best_line": [[float(self._buf_xs1[i]), float(self._buf_ys1[i])] for i in range(n)],
            "guide_line": [], "candidate_lines": [], "corridor_left": [], "corridor_right": [],
            "shield": {"active": False, "chosen_id": -1, "chosen_name": None, "reverse_suggested": False},
            "opt_ms": round((time.perf_counter() - t0) * 1000.0, 2), "opt_cpu_ms": 0.0,
        }

    def __del__(self):
        if _lib is not None:
            if hasattr(self, "_handle") and self._handle:
                try:
                    _lib.sl_mpc_destroy(self._handle)
                except Exception:
                    pass
                self._handle = None
            if hasattr(self, "_handle_alt") and self._handle_alt:
                try:
                    _lib.sl_mpc_destroy(self._handle_alt)
                except Exception:
                    pass
                self._handle_alt = None


# Primary export alias
CurvilinearSLMPC = CppCurvilinearSLMPC

__all__ = [
    "CurvilinearSLMPC",
    "CppCurvilinearSLMPC",
    "CPP_AVAILABLE",
]
