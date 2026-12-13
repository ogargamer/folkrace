"""
================================================================================
  PYTHON CTYPES WRAPPER FOR C++ SMART HYBRID COSTMAP (FRONT-ONLY TOF RIG)
  - 16 Front ToF Sensors (8 Left + 8 Right cross-pointing)
  - 64 Cross-beam circle-circle triangulation pairs
  - Continuous Bayesian angular decay
  - Native AVX2 machine-code compilation
  - Sub-0.10 ms execution time
================================================================================
"""

import ctypes
import os
import sys
from typing import Dict, List, Optional, Tuple
import numpy as np

# Load the compiled shared library (platform-specific extension)
CURR_DIR = os.path.dirname(os.path.abspath(__file__))
DLL_PATH = None
_ext = ".dll" if sys.platform == "win32" else ".so"
candidates = [
    os.path.join(CURR_DIR, f"smart_hybrid_costmap_front{_ext}"),
    os.path.join(os.getcwd(), f"smart_hybrid_costmap_front{_ext}"),
    os.path.abspath(os.path.join(CURR_DIR, "..", "2_pi4", f"smart_hybrid_costmap_front{_ext}")),
    os.path.abspath(os.path.join(CURR_DIR, "..", "..", "..", "..", "..", "2_pi4", f"smart_hybrid_costmap_front{_ext}")),
]
for _cand in candidates:
    if os.path.exists(_cand):
        DLL_PATH = _cand
        break

if not DLL_PATH or not os.path.exists(DLL_PATH):
    raise FileNotFoundError(f"Cannot find compiled DLL/SO at any of {candidates}. Run compile_dll.py or build_so.sh first.")

_lib = ctypes.CDLL(DLL_PATH)

# Configure C-API function signatures
_lib.costmap_create.argtypes = [
    ctypes.c_float, ctypes.c_float,  # x_min, x_max
    ctypes.c_float, ctypes.c_float,  # y_min, y_max
    ctypes.c_float, ctypes.c_float,  # res, r_inflation_m
]
_lib.costmap_create.restype = ctypes.c_void_p

_lib.costmap_destroy.argtypes = [ctypes.c_void_p]
_lib.costmap_destroy.restype = None

if hasattr(_lib, "costmap_clear"):
    _lib.costmap_clear.argtypes = [ctypes.c_void_p]
    _lib.costmap_clear.restype = None

_lib.costmap_process_frame.argtypes = [
    ctypes.c_void_p,
    ctypes.POINTER(ctypes.c_float),
    ctypes.POINTER(ctypes.c_float),
    ctypes.POINTER(ctypes.c_uint8),
]
_lib.costmap_process_frame.restype = None

if hasattr(_lib, "costmap_set_sensor_motion"):
    _lib.costmap_set_sensor_motion.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_float)]
    _lib.costmap_set_sensor_motion.restype = None

_lib.costmap_probe_path.argtypes = [
    ctypes.c_void_p,
    ctypes.POINTER(ctypes.c_float),
    ctypes.POINTER(ctypes.c_float),
    ctypes.c_int,
]
_lib.costmap_probe_path.restype = ctypes.c_int

_lib.costmap_get_width.argtypes = [ctypes.c_void_p]
_lib.costmap_get_width.restype = ctypes.c_int

_lib.costmap_get_height.argtypes = [ctypes.c_void_p]
_lib.costmap_get_height.restype = ctypes.c_int

if hasattr(_lib, "costmap_set_advanced_params"):
    _lib.costmap_set_advanced_params.argtypes = [
        ctypes.c_void_p,
        ctypes.c_int,
        ctypes.c_int,
        ctypes.c_int,
        ctypes.c_float,
    ]
    _lib.costmap_set_advanced_params.restype = None

if hasattr(_lib, "costmap_get_unknown_mask"):
    _lib.costmap_get_unknown_mask.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_uint8)]
    _lib.costmap_get_unknown_mask.restype = None

if hasattr(_lib, "costmap_get_blind_mask"):
    _lib.costmap_get_blind_mask.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_uint8)]
    _lib.costmap_get_blind_mask.restype = None

if hasattr(_lib, "costmap_get_perf"):
    _lib.costmap_get_perf.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_float)]
    _lib.costmap_get_perf.restype = None

if hasattr(_lib, "costmap_scout_gaps"):
    _lib.costmap_scout_gaps.argtypes = [
        ctypes.c_void_p,
        ctypes.POINTER(ctypes.c_float),  # ranges_16
        ctypes.c_float, ctypes.c_float,  # max_lookahead_m, steer_current
        ctypes.c_float, ctypes.c_float,  # w_gap_distance, w_gap_width
        ctypes.c_float, ctypes.c_float,  # w_align_steer, w_align_straight
        ctypes.c_float,                  # w_side_clearance
        ctypes.c_float, ctypes.c_float,  # gap_dist_exp_k, gap_dist_thresh_m
        ctypes.c_float, ctypes.c_float,  # alt_min_separation_m, alt_aperture_bias
        ctypes.c_float, ctypes.c_float,  # scout_obs_width_m, scout_block_dist_m
        ctypes.c_float, ctypes.c_float,  # scout_straight_pen_k, scout_straight_exp_k
        ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float), # out_targets_x, y, ap
        ctypes.c_int,                    # max_targets
        ctypes.POINTER(ctypes.c_uint8),  # custom_hazard_mask (optional)
        ctypes.POINTER(ctypes.c_float),  # out_targets_clear (optional)
    ]
    _lib.costmap_scout_gaps.restype = ctypes.c_int

if hasattr(_lib, "costmap_scout_gaps_projected"):
    _lib.costmap_scout_gaps_projected.argtypes = [
        ctypes.c_void_p,
        ctypes.POINTER(ctypes.c_float),  # ranges_16
        ctypes.c_float, ctypes.c_float,  # max_lookahead_m, steer_current
        ctypes.c_float, ctypes.c_float,  # w_gap_distance, w_gap_width
        ctypes.c_float, ctypes.c_float,  # w_align_steer, w_align_straight
        ctypes.c_float,                  # w_side_clearance
        ctypes.c_float, ctypes.c_float,  # gap_dist_exp_k, gap_dist_thresh_m
        ctypes.c_float, ctypes.c_float,  # alt_min_separation_m, alt_aperture_bias
        ctypes.c_float, ctypes.c_float,  # scout_obs_width_m, scout_block_dist_m
        ctypes.c_float, ctypes.c_float,  # scout_straight_pen_k, scout_straight_exp_k
        ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float), # out_targets_x, y, ap
        ctypes.c_int,                    # max_targets
        ctypes.POINTER(ctypes.c_uint8),  # custom_hazard_mask (optional)
        ctypes.POINTER(ctypes.c_float),  # out_targets_clear (optional)
        ctypes.c_float, ctypes.c_float, ctypes.c_float, # anchor_x, anchor_y, anchor_yaw
    ]
    _lib.costmap_scout_gaps_projected.restype = ctypes.c_int

if hasattr(_lib, "costmap_probe_path"):
    _lib.costmap_probe_path.argtypes = [
        ctypes.c_void_p,
        ctypes.POINTER(ctypes.c_float),  # xs
        ctypes.POINTER(ctypes.c_float),  # ys
        ctypes.c_int,                    # count
    ]
    _lib.costmap_probe_path.restype = ctypes.c_int

if hasattr(_lib, "costmap_probe_path_custom"):
    _lib.costmap_probe_path_custom.argtypes = [
        ctypes.c_void_p,
        ctypes.POINTER(ctypes.c_float),  # xs
        ctypes.POINTER(ctypes.c_float),  # ys
        ctypes.c_int,                    # count
        ctypes.POINTER(ctypes.c_uint8),  # custom_hazard_mask
    ]
    _lib.costmap_probe_path_custom.restype = ctypes.c_int

if hasattr(_lib, "costmap_set_track_flow"):
    _lib.costmap_set_track_flow.argtypes = [
        ctypes.c_void_p,
        ctypes.c_float,  # flow_gap_bias
        ctypes.c_float,  # flow_signal_dir
    ]
    _lib.costmap_set_track_flow.restype = None

# Missing in libraries built before path_scout.hpp existed
HAS_PATH_SCOUT: bool = hasattr(_lib, "costmap_path_scout_plan")
if HAS_PATH_SCOUT:
    _c_float_p = ctypes.POINTER(ctypes.c_float)
    _lib.costmap_path_scout_set_params.argtypes = [ctypes.c_void_p, _c_float_p, ctypes.c_int]
    _lib.costmap_path_scout_set_params.restype = ctypes.c_int
    _lib.costmap_path_scout_reset.argtypes = [ctypes.c_void_p]
    _lib.costmap_path_scout_reset.restype = None
    _lib.costmap_path_scout_set_target.argtypes = [ctypes.c_void_p] + [ctypes.c_float] * 5
    _lib.costmap_path_scout_set_target.restype = None
    _lib.costmap_path_scout_plan.argtypes = [
        ctypes.c_void_p,
        _c_float_p,                      # ranges_16
        _c_float_p,                      # anchor x, y, yaw; pose x, y, yaw; speed, steer, mu, wheelbase, max steer
        ctypes.c_float,                  # dt
        ctypes.POINTER(ctypes.c_uint8),  # custom_hazard_mask (optional)
        _c_float_p, _c_float_p, _c_float_p, _c_float_p,  # out x, y, aperture, clear
    ]
    _lib.costmap_path_scout_plan.restype = ctypes.c_int

# Standard sensor names order matching C++ array and only_front_tofs.proto
SENSOR_NAMES = [
    # Front-Left (0..7)
    "tof_front_left_4.1deg",
    "tof_front_left_15.4deg",
    "tof_front_left_26.6deg",
    "tof_front_left_37.9deg",
    "tof_front_left_49.1deg",
    "tof_front_left_60.4deg",
    "tof_front_left_71.6deg",
    "tof_front_left_82.9deg",
    # Front-Right (8..15)
    "tof_front_right_4.1deg",
    "tof_front_right_15.4deg",
    "tof_front_right_26.6deg",
    "tof_front_right_37.9deg",
    "tof_front_right_49.1deg",
    "tof_front_right_60.4deg",
    "tof_front_right_71.6deg",
    "tof_front_right_82.9deg",
]


def _ptr(arr: np.ndarray, ctype):
    """Pointer to an array's data for one C call (the caller keeps the array alive).

    Unlike arr.ctypes.data_as() it leaves no reference cycle behind. At 60 Hz those cycles
    piled up until one garbage collection stalled the planner for tens of milliseconds.
    """
    return ctypes.byref(ctype.from_address(arr.ctypes.data))


class CppSmartHybridCostmap:
    """High-performance C++ Smart Hybrid Costmap for 16-channel Front-Only ToF rig."""

    def __init__(
        self,
        grid_bounds: Tuple[float, float, float, float] = (-1.25, 1.25, 0.0, 2.60),
        resolution: float = 0.015,
        r_inflation_m: float = 0.075,
    ):
        self.x_min, self.x_max, self.y_min, self.y_max = grid_bounds
        self.res = float(resolution)
        self.r_inflation_m = float(r_inflation_m)

        self._handle = _lib.costmap_create(
            self.x_min, self.x_max,
            self.y_min, self.y_max,
            self.res, self.r_inflation_m,
        )
        if not self._handle:
            raise RuntimeError("Failed to create C++ costmap instance")

        self.width = _lib.costmap_get_width(self._handle)
        self.height = _lib.costmap_get_height(self._handle)
        self.shape = (self.height, self.width)
        self.total_cells = self.width * self.height

        # Coordinate meshgrid matching C++ index order (row-major: Y is rows, X is cols)
        xs = np.linspace(self.x_min, self.x_max, self.width, dtype=np.float32)
        ys = np.linspace(self.y_min, self.y_max, self.height, dtype=np.float32)
        self.X, self.Y = np.meshgrid(xs, ys)

        # Preallocated C-contiguous NumPy output buffers
        self.prob_map = np.zeros((self.height, self.width), dtype=np.float32)
        self.hazard_mask = np.zeros((self.height, self.width), dtype=np.uint8)
        self.unknown_mask = np.zeros((self.height, self.width), dtype=np.uint8)
        self._prob_ptr = self.prob_map.ctypes.data_as(ctypes.POINTER(ctypes.c_float))
        self._haz_ptr = self.hazard_mask.ctypes.data_as(ctypes.POINTER(ctypes.c_uint8))
        self._unk_ptr = self.unknown_mask.ctypes.data_as(ctypes.POINTER(ctypes.c_uint8))
        self._lib = _lib
        self.raw_ranges_c = (ctypes.c_float * 16)()
        self._motion_c = (ctypes.c_float * 12)()

        # Preallocated C-types outputs for fast C++ gap scouting
        self._out_act_x = ctypes.c_float(0.0)
        self._out_act_y = ctypes.c_float(0.0)
        self._out_targets_x = (ctypes.c_float * 4)()
        self._out_targets_y = (ctypes.c_float * 4)()
        self._out_targets_ap = (ctypes.c_float * 4)()
        self._out_targets_clear = (ctypes.c_float * 4)()
        self._path_scout_in = (ctypes.c_float * 11)()
        self._perf_buf = (ctypes.c_float * 6)()
        self.last_perf = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

    def __del__(self):
        if hasattr(self, "_handle") and self._handle:
            _lib.costmap_destroy(self._handle)
            self._handle = None

    def clear(self) -> None:
        """Clears probability, hazard output, and persistence buffers."""
        if hasattr(self, "_handle") and self._handle and hasattr(_lib, "costmap_clear"):
            _lib.costmap_clear(self._handle)
        self.prob_map.fill(0.0)
        self.hazard_mask.fill(0)
        self.unknown_mask.fill(1)

    def set_advanced_params(
        self,
        persistence_frames: int = 0,
        fix_yaw_sign: int = 1,
        use_true_aperture: int = 1,
        w_gap_center: float = 0.832,
    ) -> None:
        """Configures persistence, yaw-sign convention, true gap width, and corridor centering."""
        if hasattr(self, "_handle") and self._handle and hasattr(_lib, "costmap_set_advanced_params"):
            _lib.costmap_set_advanced_params(
                self._handle,
                int(persistence_frames),
                int(bool(fix_yaw_sign)),
                int(bool(use_true_aperture)),
                float(w_gap_center),
            )

    def set_track_flow(self, flow_gap_bias: float = 0.0, flow_signal_dir: float = 0.0) -> None:
        """Pushes IMU track-flow gap-scoring bias into the native C++ gap scout."""
        if hasattr(self, "_handle") and self._handle and hasattr(_lib, "costmap_set_track_flow"):
            _lib.costmap_set_track_flow(
                self._handle,
                ctypes.c_float(float(flow_gap_bias)),
                ctypes.c_float(float(flow_signal_dir)),
            )

    def set_path_scout_params(self, values: List[float]) -> bool:
        """Weights in the order of PATH_SCOUT_PARAMS. False when this library has no path scout."""
        if not HAS_PATH_SCOUT:
            return False
        return bool(_lib.costmap_path_scout_set_params(self._handle, (ctypes.c_float * len(values))(*values), len(values)))

    def reset_path_scout(self) -> None:
        if HAS_PATH_SCOUT:
            _lib.costmap_path_scout_reset(self._handle)

    def set_path_scout_target(self, x: float, y: float, pose: Tuple[float, float, float]) -> None:
        """Tells the path scout that another target than its own was driven (body frame)."""
        if HAS_PATH_SCOUT:
            _lib.costmap_path_scout_set_target(self._handle, x, y, *pose)

    def scout_path_native(
        self,
        anchor: Tuple[float, float, float],
        pose: Tuple[float, float, float],
        speed: float,
        steer: float,
        mu: float,
        wheelbase: float,
        max_steer: float,
        dt: float,
        hazard_mask: Optional[np.ndarray] = None,
    ) -> List[Tuple[float, float, float, bool]]:
        """The path scout's target [(x, y, aperture, clear)], plus an emergency alternative if there is one."""
        haz_ptr = None
        if hazard_mask is not None and hazard_mask is not self.hazard_mask:
            haz_c = np.ascontiguousarray(hazard_mask, dtype=np.uint8)
            haz_ptr = _ptr(haz_c, ctypes.c_uint8)
        self._path_scout_in[:] = (*anchor, *pose, speed, steer, mu, wheelbase, max_steer)
        n = _lib.costmap_path_scout_plan(
            self._handle, self.raw_ranges_c, self._path_scout_in, dt, haz_ptr,
            self._out_targets_x, self._out_targets_y, self._out_targets_ap, self._out_targets_clear,
        )
        return [
            (float(self._out_targets_x[i]), float(self._out_targets_y[i]),
             float(self._out_targets_ap[i]), bool(self._out_targets_clear[i] > 0.5))
            for i in range(n)
        ]

    def get_blind_mask(self) -> np.ndarray:
        """Cells inside an offline sensor's cone that no live sensor observed (1 = blind)."""
        out = np.zeros((self.height, self.width), dtype=np.uint8)
        if hasattr(_lib, "costmap_get_blind_mask"):
            _lib.costmap_get_blind_mask(self._handle, _ptr(out, ctypes.c_uint8))
        return out

    def update(self, readings: any, current_steer_rad: float = 0.0) -> Tuple[np.ndarray, np.ndarray, float]:
        """Convenience method accepting either list/array of 16 ranges or dict."""
        if isinstance(readings, (list, tuple, np.ndarray)):
            r_dict = {name: float(readings[i]) for i, name in enumerate(SENSOR_NAMES) if i < len(readings)}
            return self.process_tof_frame(r_dict)
        elif isinstance(readings, dict):
            return self.process_tof_frame(readings)
        return self.prob_map, self.hazard_mask, 0.0

    @staticmethod
    def _extract_range(readings: Dict[str, float], name: str, idx: int) -> float:
        if name in readings:
            return float(readings[name])
        alt = name.replace("15.4", "15.3").replace("37.9", "37.8").replace("60.4", "60.3")
        if alt in readings:
            return float(readings[alt])
        alt2 = name.replace("15.3", "15.4").replace("37.8", "37.9").replace("60.3", "60.4")
        if alt2 in readings:
            return float(readings[alt2])
        # Legacy 4-quadrant fallback
        legacy_fl = ["tof_fl_0", "tof_fl_1", "tof_fl_2", "tof_fl_3"]
        legacy_fr = ["tof_fr_0", "tof_fr_1", "tof_fr_2", "tof_fr_3"]
        if idx < 8:
            leg_name = legacy_fl[idx // 2]
            if leg_name in readings:
                return float(readings[leg_name])
        else:
            leg_name = legacy_fr[(idx - 8) // 2]
            if leg_name in readings:
                return float(readings[leg_name])
        return 2.40

    def set_sensor_motion(self, motion: Optional[List[float]]) -> None:
        """Where the robot was when each of the 4 ToF chips measured: x, y, yaw per chip, relative to the pose
        the map is drawn for. None = all chips measured at that pose. Holds until the next call."""
        if not hasattr(_lib, "costmap_set_sensor_motion"):
            return
        if motion is not None:
            self._motion_c[:] = motion
        _lib.costmap_set_sensor_motion(self._handle, self._motion_c if motion is not None else None)

    def process_tof_frame(
        self, readings: Dict[str, float], noise_pct: float = 0.0, need_prob_map: bool = True, need_unknown_mask: bool = True
    ) -> Tuple[np.ndarray, np.ndarray, float]:
        """Drop-in 50/60 Hz Webots controller execution method returning (prob_map, hazard_mask, exec_ms)."""
        import time
        t0 = time.perf_counter()

        for i, name in enumerate(SENSOR_NAMES):
            raw_z = self._extract_range(readings, name, i)
            if noise_pct > 0.0 and raw_z < 2.399:
                noise = np.random.uniform(-noise_pct, noise_pct) * raw_z
                z = float(np.clip(raw_z + noise, 0.001, 2.40))
            else:
                z = raw_z
            self.raw_ranges_c[i] = z

        _lib.costmap_process_frame(
            self._handle,
            self.raw_ranges_c,
            self._prob_ptr if need_prob_map else None,
            self._haz_ptr,
        )
        if need_prob_map or need_unknown_mask:
            if hasattr(_lib, "costmap_get_unknown_mask"):
                _lib.costmap_get_unknown_mask(
                    self._handle,
                    self._unk_ptr,
                )
            elif need_prob_map:
                self.unknown_mask = ((self.prob_map >= 0.38) & (self.prob_map <= 0.65) & (self.hazard_mask == 0)).astype(np.uint8)
            else:
                self.unknown_mask.fill(0)

        if hasattr(_lib, "costmap_get_perf"):
            _lib.costmap_get_perf(self._handle, self._perf_buf)
            self.last_perf = (
                float(self._perf_buf[0]),
                float(self._perf_buf[1]),
                float(self._perf_buf[2]),
                float(self._perf_buf[3]),
                float(self._perf_buf[4]),
                float(self._perf_buf[5]),
            )

        exec_ms = (time.perf_counter() - t0) * 1000.0
        return self.prob_map, self.hazard_mask, exec_ms

    def process_frame(
        self, readings: Dict[str, float]
    ) -> Tuple[np.ndarray, np.ndarray]:
        """Runs the complete C++ costmap update."""
        for i, name in enumerate(SENSOR_NAMES):
            self.raw_ranges_c[i] = self._extract_range(readings, name, i)

        _lib.costmap_process_frame(
            self._handle,
            self.raw_ranges_c,
            _ptr(self.prob_map, ctypes.c_float),
            _ptr(self.hazard_mask, ctypes.c_uint8),
        )
        if hasattr(_lib, "costmap_get_unknown_mask"):
            _lib.costmap_get_unknown_mask(
                self._handle,
                _ptr(self.unknown_mask, ctypes.c_uint8),
            )
        else:
            self.unknown_mask = ((self.prob_map >= 0.38) & (self.prob_map <= 0.65) & (self.hazard_mask == 0)).astype(np.uint8)

        return self.prob_map, self.hazard_mask

    def build_costmap(
        self, readings: Dict[str, float], noise_pct: float = 0.0
    ) -> np.ndarray:
        """Compatibility wrapper for benchmark evaluation suites."""
        if noise_pct > 0.0:
            noisy = {}
            for k, v in readings.items():
                if v < 2.399:
                    noise = np.random.uniform(-noise_pct, noise_pct) * v
                    noisy[k] = float(np.clip(v + noise, 0.001, 2.40))
                else:
                    noisy[k] = v
            p_map, _ = self.process_frame(noisy)
        else:
            p_map, _ = self.process_frame(readings)

        return p_map

    def probe_path(self, xs: np.ndarray, ys: np.ndarray, hazard_mask: Optional[np.ndarray] = None) -> bool:
        """Instant collision check for an entire trajectory in local frame."""
        xs_c = np.ascontiguousarray(xs, dtype=np.float32)
        ys_c = np.ascontiguousarray(ys, dtype=np.float32)
        n = len(xs_c)

        if hazard_mask is not None and hasattr(_lib, "costmap_probe_path_custom"):
            haz_c = np.ascontiguousarray(hazard_mask, dtype=np.uint8)
            haz_ptr = _ptr(haz_c, ctypes.c_uint8)
            res = _lib.costmap_probe_path_custom(
                self._handle,
                _ptr(xs_c, ctypes.c_float),
                _ptr(ys_c, ctypes.c_float),
                n,
                haz_ptr,
            )
        else:
            res = _lib.costmap_probe_path(
                self._handle,
                _ptr(xs_c, ctypes.c_float),
                _ptr(ys_c, ctypes.c_float),
                n,
            )
        return bool(res == 1)

    def scout_gaps_native(
        self,
        max_lookahead_m: float = 1.40,
        steer_current: float = 0.0,
        w_gap_distance: float = 3.50,
        w_gap_width: float = 2.00,
        w_align_steer: float = 0.80,
        w_align_straight: float = 0.40,
        w_side_clearance: float = 2.80,
        gap_dist_exp_k: float = 0.60,
        gap_dist_thresh_m: float = 0.95,
        gap_progress_margin_m: Optional[float] = None,
        alt_min_separation_m: float = 0.25,
        alt_aperture_bias: float = 1.80,
        scout_obs_width_m: float = 0.22,
        scout_block_dist_m: float = 1.05,
        scout_straight_pen_k: float = 2.50,
        scout_straight_exp_k: float = 1.50,
        top_k: int = 2,
        hazard_mask: Optional[np.ndarray] = None,
        anchor_x: float = 0.0,
        anchor_y: float = 0.0,
        anchor_yaw: float = 0.0,
    ) -> List[Tuple[float, float, float]]:
        """
        Executes C++ native gap scouting across the active hazard_mask.
        Returns: targets_list [(tx, ty, aperture), ...]
        """
        haz_ptr = None
        if hazard_mask is not None and hazard_mask is not self.hazard_mask:
            haz_c = np.ascontiguousarray(hazard_mask, dtype=np.uint8)
            haz_ptr = _ptr(haz_c, ctypes.c_uint8)

        eff_thresh = float(1.00 + gap_progress_margin_m) if gap_progress_margin_m is not None else float(gap_dist_thresh_m)

        if hasattr(_lib, "costmap_scout_gaps_projected"):
            n_found = _lib.costmap_scout_gaps_projected(
                self._handle,
                self.raw_ranges_c,
                float(max_lookahead_m),
                float(steer_current),
                float(w_gap_distance),
                float(w_gap_width),
                float(w_align_steer),
                float(w_align_straight),
                float(w_side_clearance),
                float(gap_dist_exp_k),
                float(eff_thresh),
                float(alt_min_separation_m),
                float(alt_aperture_bias),
                float(scout_obs_width_m),
                float(scout_block_dist_m),
                float(scout_straight_pen_k),
                float(scout_straight_exp_k),
                self._out_targets_x,
                self._out_targets_y,
                self._out_targets_ap,
                int(top_k),
                haz_ptr,
                self._out_targets_clear,
                float(anchor_x),
                float(anchor_y),
                float(anchor_yaw),
            )
        else:
            n_found = _lib.costmap_scout_gaps(
                self._handle,
                self.raw_ranges_c,
                float(max_lookahead_m),
                float(steer_current),
                float(w_gap_distance),
                float(w_gap_width),
                float(w_align_steer),
                float(w_align_straight),
                float(w_side_clearance),
                float(gap_dist_exp_k),
                float(eff_thresh),
                float(alt_min_separation_m),
                float(alt_aperture_bias),
                float(scout_obs_width_m),
                float(scout_block_dist_m),
                float(scout_straight_pen_k),
                float(scout_straight_exp_k),
                self._out_targets_x,
                self._out_targets_y,
                self._out_targets_ap,
                int(top_k),
                haz_ptr,
                self._out_targets_clear,
            )

        targets = []
        for i in range(max(1, min(n_found, top_k))):
            targets.append((
                float(self._out_targets_x[i]),
                float(self._out_targets_y[i]),
                float(self._out_targets_ap[i]),
                bool(self._out_targets_clear[i] > 0.5),
            ))

        return targets
