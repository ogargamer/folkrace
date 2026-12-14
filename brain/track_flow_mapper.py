"""
================================================================================
  FOLKRACE AUTONOMOUS BRAIN: IMU TRACK FLOW MAPPER & PHASE-LOCKED LOCALIZER
================================================================================
  Zero-cheating, onboard-sensor-only track learning and multi-lap lookahead.
  Uses ONLY BNO08x IMU yaw/gyro + fused wheel-encoder velocity (identical in
  Webots simulation and Raspberry Pi 4 hardware).

  Capabilities:
    1. Lap-1 Spatial Recording:
       Records speed-invariant spatial bins (ds = 0.05 m) of signed track
       curvature kappa(s) = d(yaw)/ds, wrapped heading yaw(s), and dead-reckoned
       pose (x, y) while pausing safely during recovery / reverse / wrong-way.
    2. Figure-8-Safe Loop Closure:
       NEVER assumes net lap yaw == +/- 2*pi! Works identically on:
         - Standard closed circuits (net yaw = +/- 360 deg)
         - Figure-8 tracks with X-crossings or overpasses (net yaw = 0 deg)
         - Double-loop / pretzel tracks (arbitrary net yaw)
       Rejects false closures at Figure-8 crossings (90 deg heading mismatch &
       opposite-lobe curvature signature) and parallel straights (2D proximity).
    3. 1D Circular Phase-Locked Bayes Filter (Laps 2+):
       Continuously tracks arc-length phase s in [0, L) along the periodic map
       using odometry motion prediction + multi-tap rotation-invariant heading
       shape likelihood + drift-compensated IMU heading likelihood.
       Automatically compensates for shorter Lap-2+ racing lines, wheel slip,
       and opponent collisions, and globally re-localizes after recoveries.
    4. Online Map Refinement & Racing Lookahead Queries:
       Averages clean laps into the curvature map (filtering Lap-1 opponent
       swerves) and outputs smooth lookahead cues:
         - kappa_now / kappa_near / kappa_mid / kappa_far
         - approach_setup_signal (outside-in corner entry setup)
         - v_flow_limit_mps (backward-propagated friction-circle speed ceiling)
         - exit_straightness (early corner-exit acceleration cue)
================================================================================
"""

import ctypes
import math
import os
import sys
from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Tuple
import numpy as np


_TF_CPP_LIB = None
_TF_CPP_AVAILABLE = False


def _load_track_flow_cpp():
    """Loads native C++ track-flow hot-path exports from brain/curvilinear_sl_mpc.{dll,so}."""
    global _TF_CPP_LIB, _TF_CPP_AVAILABLE
    if _TF_CPP_LIB is not None:
        return _TF_CPP_LIB

    curr_dir = os.path.dirname(os.path.abspath(__file__))
    lib_ext = ".dll" if sys.platform == "win32" else ".so"
    candidates = [
        os.path.join(curr_dir, f"curvilinear_sl_mpc{lib_ext}"),
        os.path.abspath(os.path.join(curr_dir, "..", "2_pi4", f"curvilinear_sl_mpc{lib_ext}")),
    ]
    c_dbl_p = ctypes.POINTER(ctypes.c_double)
    c_int_p = ctypes.POINTER(ctypes.c_int)
    for path in candidates:
        if not os.path.exists(path):
            continue
        try:
            lib = ctypes.CDLL(path)
            if not (hasattr(lib, "tf_bayes_step") and hasattr(lib, "tf_rebuild_v_limit") and hasattr(lib, "tf_query_lookahead")):
                continue
            lib.tf_bayes_step.argtypes = [
                ctypes.c_int, c_dbl_p, c_dbl_p, c_dbl_p, c_dbl_p, ctypes.c_int,
                c_dbl_p, ctypes.c_int, ctypes.c_double, ctypes.c_double, ctypes.c_double,
                c_int_p, c_dbl_p, c_dbl_p, c_dbl_p, c_dbl_p, c_dbl_p,
            ]
            lib.tf_bayes_step.restype = ctypes.c_int

            if hasattr(lib, "tf_bayes_step_rev"):
                lib.tf_bayes_step_rev.argtypes = lib.tf_bayes_step.argtypes
                lib.tf_bayes_step_rev.restype = ctypes.c_int

            lib.tf_rebuild_v_limit.argtypes = [
                ctypes.c_int, c_dbl_p, c_dbl_p, ctypes.c_double,
                ctypes.c_double, ctypes.c_double, ctypes.c_double,
            ]
            lib.tf_rebuild_v_limit.restype = ctypes.c_int

            lib.tf_query_lookahead.argtypes = [
                ctypes.c_int, c_dbl_p, c_dbl_p, ctypes.c_double,
                ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_double,
                c_dbl_p,
            ]
            lib.tf_query_lookahead.restype = ctypes.c_int

            _TF_CPP_LIB = lib
            _TF_CPP_AVAILABLE = True
            return lib
        except Exception:
            continue
    return None


_load_track_flow_cpp()


def _ptr(arr: np.ndarray, ctype):
    """Pointer to an array's data for one C call (the caller keeps the array alive).

    Unlike arr.ctypes.data_as() it leaves no reference cycle behind. At 60 Hz those cycles
    piled up until one garbage collection stalled the planner for tens of milliseconds.
    """
    return ctypes.byref(ctype.from_address(arr.ctypes.data))


def _wrap_pi(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _wrap_pi_arr(arr: np.ndarray) -> np.ndarray:
    return (arr + math.pi) % (2.0 * math.pi) - math.pi


@dataclass
class TrackFlowQuery:
    """Instantaneous predictive track-flow cues at the robot's current pose."""

    locked: bool = False
    confidence: float = 0.0
    lap_length_m: float = 0.0
    s_m: float = 0.0
    laps_learned: int = 0
    kappa_now: float = 0.0          # Signed curvature 0.00 - 0.35 m ahead (+Left / -Right)
    kappa_near: float = 0.0         # Signed curvature 0.25 - 0.85 m ahead (turn-in / apex)
    kappa_mid: float = 0.0          # Signed curvature 0.85 - 1.75 m ahead (approach setup)
    kappa_far: float = 0.0          # Signed curvature 1.75 - 2.80 m ahead (early braking / exit)
    turn_sign_ahead: float = 0.0    # Smooth [-1, +1] upcoming turn direction (+Left / -Right)
    approach_setup_signal: float = 0.0  # [-1, +1]: + = Left turn ahead (setup right), - = Right turn ahead (setup left)
    exit_straightness: float = 0.0  # [0, 1]: 1.0 when exiting a corner into a straight
    v_flow_limit_mps: float = 10.0  # Predictive braking ceiling from upcoming curvature profile (m/s)
    dist_to_peak_turn_m: float = 3.0
    # Tier-2 slow wrong-way backup (dual-hypothesis reverse shadow Bayes filter)
    wrong_way_detected: bool = False
    wrong_way_conf: float = 0.0
    wrong_way_target_yaw: Optional[float] = None
    rev_confidence: float = 0.0
    rev_confirm_m: float = 0.0
    rev_turn_rad: float = 0.0
    forward_veto: bool = False


class ImuTrackFlowMapper:
    """
    Records track curvature flow on Lap 1 using IMU + odometry, detects loop
    closure (including Figure-8 tracks), and provides phase-locked lookahead
    predictions on Laps 2+.
    """

    def __init__(
        self,
        bin_ds_m: float = 0.05,
        min_lap_length_m: float = 8.0,
        max_lap_length_m: float = 80.0,
        closure_window_m: float = 1.8,
        closure_confirm_bins: int = 8,
        smooth_sigma_m: float = 0.22,
        v_corner_scale: float = 0.88,
        brake_decel_scale: float = 0.90,
        lookahead_m: float = 3.0,
        flow_lead_s: float = 0.0,
        enabled: bool = True,
        enable_slow_wrong_way: bool = True,
        ww_min_confirm_m: float = 3.0,
        ww_min_turn_rad: float = 1.05,
        ww_min_verified_lap_frac: float = 0.85,
        ww_cooldown_s: float = 5.0,
    ):
        self.bin_ds_m = max(0.02, float(bin_ds_m))
        self.min_lap_length_m = max(4.0, float(min_lap_length_m))
        self.max_lap_length_m = max(self.min_lap_length_m + 5.0, float(max_lap_length_m))
        self.closure_window_bins = max(12, int(round(closure_window_m / self.bin_ds_m)))
        self.closure_confirm_bins = max(4, int(closure_confirm_bins))
        self.smooth_sigma_bins = max(1.0, float(smooth_sigma_m / self.bin_ds_m))
        self.v_corner_scale = float(v_corner_scale)
        self.brake_decel_scale = float(brake_decel_scale)
        self.lookahead_m = max(1.0, float(lookahead_m))
        self.flow_lead_s = max(0.0, min(0.50, float(flow_lead_s)))
        self.enabled = bool(enabled)
        self.enable_slow_wrong_way = bool(enable_slow_wrong_way)
        self.ww_min_confirm_m = max(1.5, float(ww_min_confirm_m))
        self.ww_min_turn_rad = max(0.50, float(ww_min_turn_rad))
        self.ww_min_verified_lap_frac = max(0.30, min(1.5, float(ww_min_verified_lap_frac)))
        self.ww_cooldown_s = max(1.0, float(ww_cooldown_s))

        # Precompute 1D Gaussian smoothing kernel (odd length)
        half_k = max(2, int(math.ceil(2.5 * self.smooth_sigma_bins)))
        kx = np.arange(-half_k, half_k + 1, dtype=np.float64)
        kern = np.exp(-0.5 * (kx / self.smooth_sigma_bins) ** 2)
        self._smooth_kernel = kern / np.sum(kern)

        # Shape matching taps (in bins) for O(K*M) Bayes likelihood
        self._shape_taps = np.array(
            [max(2, int(round(d / self.bin_ds_m))) for d in (0.30, 0.65, 1.05, 1.50, 2.00)],
            dtype=np.int32,
        )
        self._max_tap = int(self._shape_taps[-1])
        self._map_dy_taps: Optional[np.ndarray] = None
        self._win_offs = np.arange(-12, 13, dtype=np.int32)
        self._map_update_counter: int = 0

        self.reset()

    def reset(self) -> None:
        """Clears all recorded track memory and localization state."""
        self.last_input: Optional[tuple] = None
        # Lap-1 spatial recording lists
        self._rec_x: List[float] = []
        self._rec_y: List[float] = []
        self._rec_yaw: List[float] = []
        self._rec_kappa: List[float] = []
        self._rec_pitch: List[float] = []
        self._rec_clean: List[float] = []

        # Incremental spatial accumulator
        self._accum_ds: float = 0.0
        self._last_bin_yaw: Optional[float] = None
        self._last_clean_yaw: Optional[float] = None
        self._prev_x: Optional[float] = None
        self._prev_y: Optional[float] = None
        self._total_forward_s: float = 0.0
        self._was_paused: bool = False

        # Loop closure candidate hysteresis
        self._cand_lag_bins: Optional[int] = None
        self._cand_streak: int = 0
        self._cand_best_err: float = 1e9

        # Locked periodic track map (available once loop closes)
        self.locked: bool = False
        self.lap_bins: int = 0
        self.lap_length_m: float = 0.0
        self.kappa_map: Optional[np.ndarray] = None
        self.kappa_raw_map: Optional[np.ndarray] = None
        self.heading_map: Optional[np.ndarray] = None
        self.pitch_map: Optional[np.ndarray] = None
        self.map_visits: Optional[np.ndarray] = None
        self._map_dy_taps = None
        self._map_dy_taps_rev = None
        self._map_update_counter = 0

        # 1D Circular Bayes Filter state (Laps 2+)
        self._belief: Optional[np.ndarray] = None
        self._belief_rev: Optional[np.ndarray] = None
        self._yaw_hist: List[float] = []
        self._kappa_hist: List[float] = []
        self._yaw_offset: float = 0.0
        self._s_bin_est: float = 0.0
        self._sub_ds: float = 0.0
        self._prev_s_bin_est: float = 0.0
        self._unwrapped_map_s: float = 0.0
        self.confidence: float = 0.0
        self.laps_learned: int = 0
        self._lost_bins: int = 0
        self._last_abs_head_res: float = math.pi

        # Dual-hypothesis reverse shadow filter & Tier-2 slow wrong-way state
        self._s_rev_est: float = 0.0
        self._prev_s_rev_est: float = 0.0
        self._peak_rev_i: int = 0
        self.rev_confidence: float = 0.0
        self._verified_clean_s_m: float = 0.0
        self._armed_since_pause: bool = True
        self._post_pause_fwd_confirm_m: float = 0.0
        self._post_pause_fwd_turn_rad: float = 0.0
        self._rev_confirm_m: float = 0.0
        self._rev_turn_rad: float = 0.0
        self._rev_llr: float = 0.0
        self._ww_cooldown_until_s: float = 0.0
        self._slow_ww_active: bool = False
        self._slow_ww_target_yaw: Optional[float] = None

        self._last_query: TrackFlowQuery = TrackFlowQuery()
        self._cached_mu: float = 0.80
        self._v_limit_profile: Optional[np.ndarray] = None
        self._v_limit_dirty: bool = True

        # Reusable C-contiguous scratch buffers for zero-allocation native C++ calls
        self._obs_dys_buf = np.zeros(len(self._shape_taps), dtype=np.float64)
        self._query_out_buf = np.zeros(9, dtype=np.float64)
        self._c_peak_i = ctypes.c_int(0)
        self._c_s_est = ctypes.c_double(0.0)
        self._c_mass_near = ctypes.c_double(0.0)
        self._c_head_res = ctypes.c_double(0.0)
        self._c_raw_conf = ctypes.c_double(0.0)
        self._c_log_ev = ctypes.c_double(0.0)

        # Diagnostic metrics
        self.closure_time_s: Optional[float] = None
        self.closure_dist_m: Optional[float] = None

    def mark_manual_pause(self) -> None:
        """
        Called when the robot is stopped/paused externally (e.g., Pi 4 STOP -> START).
        Preserves the learned map for same-track restarts, but disarms Tier-2 slow
        wrong-way until the forward filter confirms >= 2.0 m of clean forward lock
        (so moving the robot to a different track without pressing Reset can never
        cause a bogus 180).

        An unfinished Lap-1 recording is dropped: its x/y positions belong to the
        odometry frame that the stop re-zeroes, so continuing it can close a false loop.
        """
        if not self.locked:
            self.reset()
            return
        self._was_paused = True
        self._armed_since_pause = False
        self._post_pause_fwd_confirm_m = 0.0
        self._post_pause_fwd_turn_rad = 0.0
        self._rev_confirm_m = 0.0
        self._rev_turn_rad = 0.0
        self._rev_llr = 0.0
        self._slow_ww_active = False
        self._slow_ww_target_yaw = None
        if self.locked and self._belief_rev is not None and self.lap_bins > 0:
            self._belief_rev = np.full(self.lap_bins, 1.0 / self.lap_bins, dtype=np.float64)
            self.rev_confidence = 0.0

    def notify_wrong_way_triggered(self, sim_time_s: float, from_track_flow: bool = False) -> None:
        """
        Resets reverse wrong-way accumulators and applies a cooldown after any
        CORRECTIVE_180 is triggered. If triggered by Tier-2 Track Flow, seeds the
        forward filter around the confirmed reverse peak so it re-locks immediately
        once the 180 turnaround completes.
        """
        self._ww_cooldown_until_s = max(self._ww_cooldown_until_s, float(sim_time_s) + self.ww_cooldown_s)
        self._rev_confirm_m = 0.0
        self._rev_turn_rad = 0.0
        self._rev_llr = 0.0
        self._slow_ww_active = False
        self._slow_ww_target_yaw = None
        if self.locked and self.lap_bins >= 10:
            M = self.lap_bins
            if self._belief_rev is not None:
                self._belief_rev = np.full(M, 1.0 / M, dtype=np.float64)
                self.rev_confidence = 0.0
            if from_track_flow and self._belief is not None:
                b_new = np.full(M, 1e-4 / M, dtype=np.float64)
                pk = int(self._peak_rev_i) % M
                for off in range(-6, 7):
                    b_new[(pk + off) % M] += math.exp(-0.5 * (off / 2.2) ** 2)
                b_new /= float(np.sum(b_new))
                self._belief = np.ascontiguousarray(b_new, dtype=np.float64)
                self._s_bin_est = float(pk)
                self._prev_s_bin_est = float(pk)
                self._lost_bins = 0

    def _circular_smooth(self, arr: np.ndarray) -> np.ndarray:
        n = len(arr)
        if n < 5:
            return arr.copy()
        pad = len(self._smooth_kernel) // 2
        if pad >= n:
            return np.full_like(arr, float(np.mean(arr)))
        padded = np.concatenate([arr[-pad:], arr, arr[:pad]])
        return np.convolve(padded, self._smooth_kernel, mode="valid")

    def _rebuild_v_limit_profile(self, mu_friction: float) -> None:
        """
        Precomputes backward-propagated friction-circle speed ceiling for every bin
        on the closed loop. O(M) and only rebuilt when map updates or mu changes.
        """
        if self.kappa_map is None or self.lap_bins < 10:
            self._v_limit_profile = None
            return
        mu = max(0.25, float(mu_friction))
        self._cached_mu = mu
        M = self.lap_bins
        if _TF_CPP_AVAILABLE and _TF_CPP_LIB is not None:
            k_arr = np.ascontiguousarray(self.kappa_map, dtype=np.float64)
            v_prof = np.empty(M, dtype=np.float64)
            rc = _TF_CPP_LIB.tf_rebuild_v_limit(
                M,
                _ptr(k_arr, ctypes.c_double),
                _ptr(v_prof, ctypes.c_double),
                float(self.bin_ds_m),
                float(mu),
                float(self.v_corner_scale),
                float(self.brake_decel_scale),
            )
            if rc == 0:
                self._v_limit_profile = v_prof
                self._v_limit_dirty = False
                return

        g = 9.81
        lat_lim = mu * g * max(0.35, self.v_corner_scale)
        a_brake = max(1.5, mu * g * max(0.35, self.brake_decel_scale))

        # Local curvature ceiling at every bin
        abs_k = np.abs(self.kappa_map)
        v_prof = np.sqrt(lat_lim / np.maximum(abs_k, 0.05))
        v_prof = np.clip(v_prof, 0.80, 10.0)

        # Two circular backward passes ensure exact braking envelope across wrap-around s=0
        two_a_ds = 2.0 * a_brake * self.bin_ds_m
        for _ in range(2):
            for i in range(M - 1, -1, -1):
                v_next = v_prof[(i + 1) % M]
                v_lim = math.sqrt(v_next * v_next + two_a_ds)
                if v_lim < v_prof[i]:
                    v_prof[i] = v_lim

        self._v_limit_profile = v_prof
        self._v_limit_dirty = False

    def _try_loop_closure(self, sim_time_s: float) -> bool:
        """
        Figure-8-safe multi-cue loop closure detector.
        Matches recent W-bin heading shape + wrapped yaw + drift-tolerant 2D pose
        against all earlier bins j with lag L >= min_lap_length_m.
        """
        n = len(self._rec_yaw)
        W = self.closure_window_bins
        min_lag = int(round(self.min_lap_length_m / self.bin_ds_m))
        max_lag = int(round(self.max_lap_length_m / self.bin_ds_m))

        # Need enough history for at least min_lag + W bins
        if n < (min_lag + W + 2):
            return False

        cur = n - 1
        j_max = cur - min_lag
        j_min = max(W, cur - max_lag)
        if j_max < j_min:
            return False

        # Vectorized candidate scan over j in [j_min, j_max]
        js = np.arange(j_min, j_max + 1, dtype=np.int32)
        rec_x = np.asarray(self._rec_x, dtype=np.float64)
        rec_y = np.asarray(self._rec_y, dtype=np.float64)
        rec_yaw = np.asarray(self._rec_yaw, dtype=np.float64)

        # Cue 1: Wrapped heading match (rejects Figure-8 90-deg crossing & 180-deg opposite straight!)
        yaw_now = rec_yaw[cur]
        err_yaw = np.abs(_wrap_pi_arr(yaw_now - rec_yaw[js]))
        mask = err_yaw < 0.58  # ~33 deg
        if not np.any(mask):
            self._cand_streak = max(0, self._cand_streak - 2)
            return False

        cand_js = js[mask]
        cand_err_yaw = err_yaw[mask]

        # Cue 2: Drift-tolerant 2D odometry proximity (rejects distant parallel straights & premature approach!)
        lag_m = (cur - cand_js) * self.bin_ds_m
        dist_xy = np.hypot(rec_x[cur] - rec_x[cand_js], rec_y[cur] - rec_y[cand_js])
        max_xy = np.maximum(0.95, 0.10 * lag_m)
        mask2 = dist_xy < max_xy
        if not np.any(mask2):
            self._cand_streak = max(0, self._cand_streak - 2)
            return False

        cand_js = cand_js[mask2]
        cand_err_yaw = cand_err_yaw[mask2]
        cand_dist_xy = dist_xy[mask2]
        cand_lag_m = lag_m[mask2]

        # Cue 3: Multi-tap relative heading shape match over last closure_window_m (rotation-invariant!)
        # Sample 10 evenly spaced taps across [0.2m .. closure_window_m]
        taps = np.linspace(4, W, 10, dtype=np.int32)
        obs_rel = _wrap_pi_arr(yaw_now - rec_yaw[cur - taps])  # shape (10,)

        # Compute reference relative headings for all surviving candidates: shape (len(cand_js), 10)
        ref_idx = cand_js[:, None] - taps[None, :]
        ref_rel = _wrap_pi_arr(rec_yaw[cand_js][:, None] - rec_yaw[ref_idx])
        shape_err = np.mean(np.abs(_wrap_pi_arr(obs_rel[None, :] - ref_rel)), axis=1)

        # Also check pitch match if ramps/bridges exist
        rec_pitch = np.asarray(self._rec_pitch, dtype=np.float64)
        pitch_err = np.abs(rec_pitch[cur] - rec_pitch[cand_js])

        # Require window curvature diversity OR tighter xy+yaw match on long straights
        obs_turn_span = float(np.max(np.abs(obs_rel)))
        max_shape = 0.28 if obs_turn_span > 0.25 else 0.18
        xy_gate = np.where(obs_turn_span > 0.25, max_xy[mask2], np.minimum(max_xy[mask2], 0.85))
        valid = (shape_err < max_shape) & (cand_dist_xy < xy_gate) & (pitch_err < 0.20)
        if not np.any(valid):
            self._cand_streak = max(0, self._cand_streak - 1)
            return False

        v_js = cand_js[valid]
        v_shape = shape_err[valid]
        v_yaw = cand_err_yaw[valid]
        v_xy = cand_dist_xy[valid]
        v_lag_m = cand_lag_m[valid]

        # Composite score (lower is better): strong 2D proximity prevents sliding along straights
        scores = v_shape * 2.2 + v_yaw * 1.2 + v_xy * 2.4
        best_i = int(np.argmin(scores))
        best_j = int(v_js[best_i])
        best_lag = cur - best_j
        best_score = float(scores[best_i])

        # Reject boundary-clamped matches (means true closure j is still < j_min; wait until interior!)
        if best_j <= j_min + 4:
            self._cand_streak = 0
            self._cand_lag_bins = None
            return False

        # Cue 4: Temporal hysteresis — lag must remain consistent for closure_confirm_bins consecutive bins
        if self._cand_lag_bins is not None and abs(best_lag - self._cand_lag_bins) <= 5:
            self._cand_streak += 1
            # Smooth running lag estimate
            self._cand_lag_bins = int(round(0.7 * self._cand_lag_bins + 0.3 * best_lag))
            self._cand_best_err = min(self._cand_best_err, best_score)
        else:
            self._cand_lag_bins = best_lag
            self._cand_streak = 1
            self._cand_best_err = best_score

        if self._cand_streak >= self.closure_confirm_bins:
            self._lock_map(cur_idx=cur, lag_bins=self._cand_lag_bins, sim_time_s=sim_time_s)
            return True

        return False

    def _lock_map(self, cur_idx: int, lag_bins: int, sim_time_s: float) -> None:
        """Extracts periodic track curvature & heading maps from the confirmed closed loop."""
        M = int(lag_bins)
        start_idx = cur_idx - M + 1
        if start_idx < 0:
            start_idx = 0
            M = cur_idx + 1

        raw_yaw = np.asarray(self._rec_yaw[start_idx : start_idx + M], dtype=np.float64)
        raw_kappa = np.asarray(self._rec_kappa[start_idx : start_idx + M], dtype=np.float64)
        raw_pitch = np.asarray(self._rec_pitch[start_idx : start_idx + M], dtype=np.float64)

        # Distribute tiny wrapped closure residual linearly across the loop so map is C0-continuous
        yaw_wrap_residual = _wrap_pi(raw_yaw[-1] - raw_yaw[0])
        # Compute per-step wrapped deltas and remove residual bias
        d_yaw = np.empty(M, dtype=np.float64)
        d_yaw[0] = _wrap_pi(raw_yaw[0] - self._rec_yaw[max(0, start_idx - 1)])
        if M > 1:
            d_yaw[1:] = _wrap_pi_arr(raw_yaw[1:] - raw_yaw[:-1])

        # Periodic curvature: smooth circularly to suppress Lap-1 steering noise & opponent swerves
        kappa_from_yaw = np.clip(d_yaw / self.bin_ds_m, -4.0, 4.0)
        kappa_blend = 0.75 * kappa_from_yaw + 0.25 * np.clip(raw_kappa, -4.0, 4.0)

        self.lap_bins = M
        self.lap_length_m = M * self.bin_ds_m
        self.kappa_raw_map = kappa_blend.copy()
        self.kappa_map = np.ascontiguousarray(self._circular_smooth(kappa_blend), dtype=np.float64)
        self.heading_map = np.ascontiguousarray(_wrap_pi_arr(raw_yaw), dtype=np.float64)
        self.pitch_map = np.ascontiguousarray(self._circular_smooth(raw_pitch), dtype=np.float64)
        self.map_visits = np.ones(M, dtype=np.float64)
        # Precompute multi-tap heading deltas for O(1)-overhead Bayes shape matching
        self._map_dy_taps = np.ascontiguousarray(
            np.vstack([_wrap_pi_arr(self.heading_map - np.roll(self.heading_map, int(tap))) for tap in self._shape_taps]),
            dtype=np.float64,
        )
        # Precompute reversed multi-tap heading deltas: driving backwards from (i + tap) -> i
        # yields heading delta wrap(h[i] - h[i + tap]) (exact mirror sign of forward turns)
        self._map_dy_taps_rev = np.ascontiguousarray(
            np.vstack([_wrap_pi_arr(self.heading_map - np.roll(self.heading_map, -int(tap))) for tap in self._shape_taps]),
            dtype=np.float64,
        )
        self._map_update_counter = 0

        # Initialize 1D Circular Bayes Filter peaked at end of loop (index M - 1, wrapping to 0)
        self._belief = np.full(M, 1e-4 / M, dtype=np.float64)
        peak_idx = M - 1
        for off in range(-4, 5):
            self._belief[(peak_idx + off) % M] += math.exp(-0.5 * (off / 1.5) ** 2)
        self._belief /= np.sum(self._belief)
        self._belief = np.ascontiguousarray(self._belief, dtype=np.float64)
        # Uniform shadow belief for reverse-direction hypothesis
        self._belief_rev = np.ascontiguousarray(np.full(M, 1.0 / M, dtype=np.float64), dtype=np.float64)
        self._s_rev_est = float(peak_idx)
        self._prev_s_rev_est = float(peak_idx)
        self._peak_rev_i = peak_idx
        self.rev_confidence = 0.0
        self._verified_clean_s_m = 0.0
        self._armed_since_pause = True
        self._post_pause_fwd_confirm_m = 0.0
        self._post_pause_fwd_turn_rad = 0.0
        self._rev_confirm_m = 0.0
        self._rev_turn_rad = 0.0
        self._rev_llr = 0.0
        self._slow_ww_active = False
        self._slow_ww_target_yaw = None

        # Seed recent history ring for Bayes shape matching
        hist_len = self._max_tap + 4
        self._yaw_hist = list(self._rec_yaw[-hist_len:])
        self._kappa_hist = list(self._rec_kappa[-hist_len:])
        self._yaw_offset = 0.0
        self._s_bin_est = float(peak_idx)
        self._prev_s_bin_est = float(peak_idx)
        self._sub_ds = 0.0
        self._unwrapped_map_s = self.lap_length_m
        self.locked = True
        self.confidence = 0.90
        self.laps_learned = 1
        self._lost_bins = 0
        self._v_limit_dirty = True
        self.closure_time_s = float(sim_time_s)
        self.closure_dist_m = float(self._total_forward_s)

    def _bayes_step(
        self,
        yaw_now: float,
        kappa_now: float,
        pitch_now: float,
        is_clean: bool,
        sim_time_s: float = 0.0,
        front_clear_m: float = 2.5,
    ) -> None:
        """Advances the 1D circular Bayes filter by 1 spatial bin (ds = 0.05 m)."""
        M = self.lap_bins
        b = self._belief
        if b is None or self.heading_map is None or self.kappa_map is None:
            return

        # Update recent yaw/kappa ring buffer
        self._yaw_hist.append(yaw_now)
        self._kappa_hist.append(kappa_now)
        max_keep = self._max_tap + 6
        if len(self._yaw_hist) > max_keep:
            self._yaw_hist = self._yaw_hist[-max_keep:]
            self._kappa_hist = self._kappa_hist[-max_keep:]

        floor_w = 0.015 if self._lost_bins > 3 else 0.0025
        has_shape = (len(self._yaw_hist) > self._max_tap and self._map_dy_taps is not None)
        if has_shape:
            h_len = len(self._yaw_hist)
            for idx_t, tap in enumerate(self._shape_taps):
                self._obs_dys_buf[idx_t] = _wrap_pi(yaw_now - self._yaw_hist[h_len - 1 - int(tap)])

        used_cpp = False
        if _TF_CPP_AVAILABLE and _TF_CPP_LIB is not None and M <= 4096:
            if not b.flags["C_CONTIGUOUS"]:
                b = np.ascontiguousarray(b, dtype=np.float64)
                self._belief = b
            pitch_ptr = (
                _ptr(self.pitch_map, ctypes.c_double)
                if self.pitch_map is not None
                else None
            )
            taps_ptr = (
                _ptr(self._map_dy_taps, ctypes.c_double)
                if has_shape
                else None
            )
            rc = _TF_CPP_LIB.tf_bayes_step(
                M,
                _ptr(b, ctypes.c_double),
                _ptr(self.heading_map, ctypes.c_double),
                pitch_ptr,
                taps_ptr,
                len(self._shape_taps) if has_shape else 0,
                _ptr(self._obs_dys_buf, ctypes.c_double),
                1 if has_shape else 0,
                float(yaw_now - self._yaw_offset),
                float(pitch_now),
                float(floor_w),
                ctypes.byref(self._c_peak_i),
                ctypes.byref(self._c_s_est),
                ctypes.byref(self._c_mass_near),
                ctypes.byref(self._c_head_res),
                ctypes.byref(self._c_raw_conf),
                ctypes.byref(self._c_log_ev),
            )
            if rc == 0:
                peak_i = int(self._c_peak_i.value)
                s_est = float(self._c_s_est.value)
                head_res = float(self._c_head_res.value)
                abs_head_res = abs(head_res)
                raw_conf = float(self._c_raw_conf.value)
                log_ev_fwd = float(self._c_log_ev.value)
                used_cpp = True

        if not used_cpp:
            # 1. Motion Predict: circularly shift +1 bin and diffuse slightly (allows +/- 15% path-length diffs)
            b_shift = np.roll(b, 1)
            b_pred = 0.64 * b_shift + 0.18 * np.roll(b_shift, -1) + 0.18 * np.roll(b_shift, 1)
            b_pred = (1.0 - floor_w) * b_pred + (floor_w / M)

            # 3. Observation Likelihood
            h_map = self.heading_map
            err_abs = _wrap_pi_arr((yaw_now - self._yaw_offset) - h_map)
            err_abs_c = np.minimum(np.abs(err_abs), 1.20)
            log_l = -0.5 * (err_abs_c / 0.36) ** 2

            if has_shape:
                obs_dys = self._obs_dys_buf[:, None]
                diff = np.minimum(np.abs(_wrap_pi_arr(obs_dys - self._map_dy_taps)), 1.00)
                mean_shape_sq = np.mean(diff * diff, axis=0)
                log_l += -0.5 * (mean_shape_sq / (0.28 * 0.28))

            if self.pitch_map is not None:
                p_err = np.minimum(np.abs(pitch_now - self.pitch_map), 0.35)
                log_l += -0.5 * (p_err / 0.14) ** 2

            max_ll_f = float(np.max(log_l))
            log_l -= max_ll_f
            like = np.exp(log_l)
            b_post = b_pred * like
            s_sum = float(np.sum(b_post))
            log_ev_fwd = max_ll_f + math.log(max(s_sum, 1e-300))
            if s_sum > 1e-12:
                b_post /= s_sum
            else:
                b_post = np.full(M, 1.0 / M, dtype=np.float64)
            self._belief = b_post

            peak_i = int(np.argmax(b_post))
            win_idxs = (peak_i + self._win_offs) % M
            win_weights = b_post[win_idxs]
            mass_near_peak = float(np.sum(win_weights))
            if mass_near_peak > 1e-6:
                mean_off = float(np.sum(self._win_offs * win_weights) / mass_near_peak)
            else:
                mean_off = 0.0
            s_est = (peak_i + mean_off) % M

            head_res = _wrap_pi((yaw_now - self._yaw_offset) - float(h_map[peak_i]))
            abs_head_res = abs(head_res)
            head_conf = max(0.0, 1.0 - max(0.0, abs_head_res - 0.12) / 0.65)
            raw_conf = mass_near_peak * head_conf
        if raw_conf < 0.30:
            self._lost_bins += 1
        else:
            self._lost_bins = 0
        self.confidence = float(np.clip(raw_conf, 0.0, 1.0))
        self._last_abs_head_res = float(abs_head_res)

        # 4b. Reverse Shadow Bayes Filter (Tier-2 slow wrong-way hypothesis: step -1, heading + pi, -pitch)
        peak_rev = self._peak_rev_i
        s_rev_est = self._s_rev_est
        head_res_rev = math.pi
        raw_conf_rev = 0.0
        if self.enable_slow_wrong_way and self._belief_rev is not None and self._map_dy_taps_rev is not None:
            b_rev = self._belief_rev
            yaw_adj_rev = _wrap_pi((yaw_now - self._yaw_offset) - math.pi)
            floor_rev = 0.012 if self.rev_confidence < 0.50 else 0.0025
            used_cpp_rev = False
            if _TF_CPP_AVAILABLE and _TF_CPP_LIB is not None and hasattr(_TF_CPP_LIB, "tf_bayes_step_rev") and M <= 4096:
                if not b_rev.flags["C_CONTIGUOUS"]:
                    b_rev = np.ascontiguousarray(b_rev, dtype=np.float64)
                    self._belief_rev = b_rev
                pitch_ptr = (
                    _ptr(self.pitch_map, ctypes.c_double)
                    if self.pitch_map is not None
                    else None
                )
                taps_rev_ptr = (
                    _ptr(self._map_dy_taps_rev, ctypes.c_double)
                    if has_shape
                    else None
                )
                rc_r = _TF_CPP_LIB.tf_bayes_step_rev(
                    M,
                    _ptr(b_rev, ctypes.c_double),
                    _ptr(self.heading_map, ctypes.c_double),
                    pitch_ptr,
                    taps_rev_ptr,
                    len(self._shape_taps) if has_shape else 0,
                    _ptr(self._obs_dys_buf, ctypes.c_double),
                    1 if has_shape else 0,
                    float(yaw_adj_rev),
                    float(-pitch_now),
                    float(floor_rev),
                    ctypes.byref(self._c_peak_i),
                    ctypes.byref(self._c_s_est),
                    ctypes.byref(self._c_mass_near),
                    ctypes.byref(self._c_head_res),
                    ctypes.byref(self._c_raw_conf),
                    ctypes.byref(self._c_log_ev),
                )
                if rc_r == 0:
                    peak_rev = int(self._c_peak_i.value)
                    s_rev_est = float(self._c_s_est.value)
                    head_res_rev = float(self._c_head_res.value)
                    raw_conf_rev = float(self._c_raw_conf.value)
                    log_ev_rev = float(self._c_log_ev.value)
                    used_cpp_rev = True

            if not used_cpp_rev:
                b_rs = np.roll(b_rev, -1)
                b_rp = 0.64 * b_rs + 0.18 * np.roll(b_rs, -1) + 0.18 * np.roll(b_rs, 1)
                b_rp = (1.0 - floor_rev) * b_rp + (floor_rev / M)
                h_map = self.heading_map
                err_r = np.minimum(np.abs(_wrap_pi_arr(yaw_adj_rev - h_map)), 1.20)
                ll_r = -0.5 * (err_r / 0.36) ** 2
                if has_shape:
                    obs_dys = self._obs_dys_buf[:, None]
                    diff_r = np.minimum(np.abs(_wrap_pi_arr(obs_dys - self._map_dy_taps_rev)), 1.00)
                    ll_r += -0.5 * (np.mean(diff_r * diff_r, axis=0) / (0.28 * 0.28))
                if self.pitch_map is not None:
                    pe_r = np.minimum(np.abs((-pitch_now) - self.pitch_map), 0.35)
                    ll_r += -0.5 * (pe_r / 0.14) ** 2
                max_ll_r = float(np.max(ll_r))
                ll_r -= max_ll_r
                bp_r = b_rp * np.exp(ll_r)
                ss_r = float(np.sum(bp_r))
                log_ev_rev = max_ll_r + math.log(max(ss_r, 1e-300))
                bp_r = (bp_r / ss_r) if ss_r > 1e-12 else np.full(M, 1.0 / M, dtype=np.float64)
                self._belief_rev = bp_r
                peak_rev = int(np.argmax(bp_r))
                w_idx_r = (peak_rev + self._win_offs) % M
                w_r = bp_r[w_idx_r]
                mass_r = float(np.sum(w_r))
                moff_r = float(np.sum(self._win_offs * w_r) / mass_r) if mass_r > 1e-6 else 0.0
                s_rev_est = (peak_rev + moff_r) % M
                head_res_rev = _wrap_pi(yaw_adj_rev - float(h_map[peak_rev]))
                hconf_r = max(0.0, 1.0 - max(0.0, abs(head_res_rev) - 0.12) / 0.65)
                raw_conf_rev = mass_r * hconf_r

            self.rev_confidence = float(np.clip(raw_conf_rev, 0.0, 1.0))
            ds_rev_bins = s_rev_est - self._prev_s_rev_est
            if ds_rev_bins < -0.5 * M:
                ds_rev_bins += M
            elif ds_rev_bins > 0.5 * M:
                ds_rev_bins -= M
            self._prev_s_rev_est = s_rev_est
            self._s_rev_est = s_rev_est
            self._peak_rev_i = peak_rev
        else:
            ds_rev_bins = 0.0
            self.rev_confidence = 0.0
            log_ev_rev = -100.0

        # Auto-relearn guard: if localization stays lost (< 0.30 fwd conf) for > 6.5 m of clean driving
        # AND the reverse hypothesis is NOT locked (meaning the map is corrupt or car moved to a new track),
        # reset and re-learn cleanly!
        if self._lost_bins >= 130 and self.rev_confidence < 0.45 and (self.laps_learned <= 2 or not self._armed_since_pause):
            self.reset()
            return

        # Track lap count via unwrapped progress
        ds_bins = s_est - self._prev_s_bin_est
        if ds_bins < -0.5 * M:
            ds_bins += M
        elif ds_bins > 0.5 * M:
            ds_bins -= M
        if -5.0 < ds_bins < 15.0:
            self._unwrapped_map_s += ds_bins * self.bin_ds_m
            self.laps_learned = max(1, int(self._unwrapped_map_s // max(1.0, self.lap_length_m)))

        self._prev_s_bin_est = s_est
        self._s_bin_est = s_est

        # Update map-verification & post-pause forward re-arming counters
        # Guard against Figure-8 / opposite-lobe forward matches while reverse evidence dominates.
        not_rev_dominant = (self._rev_llr < 8.0 and self.confidence >= self.rev_confidence - 0.05)
        if is_clean and not_rev_dominant and self.confidence >= 0.72 and abs_head_res < 0.35:
            self._verified_clean_s_m += self.bin_ds_m
            if not self._armed_since_pause:
                self._post_pause_fwd_confirm_m += self.bin_ds_m
                k_map_fwd = float(self.kappa_map[peak_i])
                if abs(k_map_fwd) >= 0.25 and (kappa_now * k_map_fwd) > 0.04 and (log_ev_fwd >= log_ev_rev):
                    self._post_pause_fwd_turn_rad += min(abs(kappa_now), abs(k_map_fwd) + 0.5) * self.bin_ds_m
                if self._post_pause_fwd_confirm_m >= 2.5 and self._post_pause_fwd_turn_rad >= 0.85:
                    self._armed_since_pause = True

        # 4c. Guarded Tier-2 Slow Wrong-Way Accumulator (Wald SPRT Log-Bayes-Factor)
        # Compares unnormalized marginal log-evidence: delta_ll = log P(obs | REV) - log P(obs | FWD).
        # - On straights (even opposite parallel straights of an oval/hairpin): delta_ll ~ 0 (neutral).
        # - On forward corners: FWD matches turn sign & REV contradicts -> delta_ll << 0 (clamps LLR to 0).
        # - On reversed corners: REV matches mirrored turn sign & FWD breaks -> delta_ll >> 0 (LLR surges).
        # NOTE: front_clear_m is NOT used to erase evidence during cornering (corners on 15 m tracks
        # naturally bring walls < 0.70 m); it only gates the final firing moment.
        min_verified_m = max(8.0, self.ww_min_verified_lap_frac * self.lap_length_m)
        ww_armed = (
            self.enable_slow_wrong_way
            and self._verified_clean_s_m >= min_verified_m
            and self._armed_since_pause
            and (sim_time_s >= self._ww_cooldown_until_s)
        )
        delta_ll = max(-8.0, min(8.0, log_ev_rev - log_ev_fwd))
        is_rev_jump = abs(ds_rev_bins) > 16.0  # > 0.80 m phase teleport = new hypothesis, not continuous reverse
        is_rev_bin = (
            ww_armed
            and is_clean
            and not is_rev_jump
            and (self.rev_confidence >= 0.58)
            and (abs(head_res_rev) < 0.55)
            and (-5.0 <= ds_rev_bins <= -0.15)
        )
        is_fwd_contradiction = (
            delta_ll < -0.50
            or (self.confidence >= 0.75 and self.rev_confidence < 0.45 and delta_ll < 0.0)
        )
        if not ww_armed:
            self._rev_llr = 0.0
            self._rev_confirm_m = 0.0
            self._rev_turn_rad = 0.0
            self._slow_ww_active = False
            self._slow_ww_target_yaw = None
        elif is_rev_jump:
            # Reverse belief jumped to a different part of the track -> reset distance/turn progress
            self._rev_confirm_m = 0.0
            self._rev_turn_rad = 0.0
            self._rev_llr = max(0.0, min(self._rev_llr, 10.0))
            self._slow_ww_active = False
            self._slow_ww_target_yaw = None
        elif is_rev_bin:
            # Update SPRT log-likelihood ratio (floored at 0.0)
            self._rev_llr = max(0.0, min(200.0, self._rev_llr + delta_ll))
            if self._rev_llr > 2.0 and delta_ll >= -0.25:
                self._rev_confirm_m += self.bin_ds_m
                k_map_rev = -float(self.kappa_map[peak_rev])
                if abs(k_map_rev) >= 0.25 and (kappa_now * k_map_rev) > 0.04:
                    self._rev_turn_rad += min(abs(kappa_now), abs(k_map_rev) + 0.5) * self.bin_ds_m
            elif is_fwd_contradiction:
                self._rev_confirm_m = max(0.0, self._rev_confirm_m - 2.0 * self.bin_ds_m)
                self._rev_turn_rad = max(0.0, self._rev_turn_rad - 0.08)

            # Trigger ONLY when ALL hold:
            #   1. Strong cumulative Bayes factor (LLR >= 26.0)
            #   2. Sustained reverse distance >= ww_min_confirm_m (3.0 m)
            #   3. Confirmed reversed cornering >= ww_min_turn_rad (1.05 rad ~ 60 deg)
            #   4. Clean reverse pose estimate & minimal front room for accurate target yaw
            if (
                self._rev_llr >= 26.0
                and self._rev_confirm_m >= self.ww_min_confirm_m
                and self._rev_turn_rad >= self.ww_min_turn_rad
                and self.rev_confidence >= 0.65
                and abs(head_res_rev) < 0.50
                and front_clear_m >= 0.25
            ):
                self._slow_ww_active = True
                self._slow_ww_target_yaw = _wrap_pi(float(self.heading_map[peak_rev]) + self._yaw_offset)
            else:
                self._slow_ww_active = False
        else:
            # Decay on clear forward evidence; hold through brief slip/wall-approach dips
            if is_fwd_contradiction:
                self._rev_llr = max(0.0, self._rev_llr + min(-1.5, delta_ll))
                self._rev_confirm_m = max(0.0, self._rev_confirm_m - 2.0 * self.bin_ds_m)
                self._rev_turn_rad = max(0.0, self._rev_turn_rad - 0.08)
            elif is_clean and delta_ll > 0.0 and self.rev_confidence >= 0.45:
                self._rev_llr = max(0.0, min(200.0, self._rev_llr + 0.5 * delta_ll))
            elif self.rev_confidence < 0.35:
                self._rev_confirm_m = max(0.0, self._rev_confirm_m - 0.25 * self.bin_ds_m)
            self._slow_ww_active = False
            self._slow_ww_target_yaw = None

        # 5. Slow online yaw-offset drift compensation & curvature map refinement when highly confident
        # Frozen while reverse evidence is active so wrong-way driving never corrupts the map or yaw offset.
        if is_clean and not_rev_dominant and self.confidence >= 0.68 and abs_head_res < 0.40:
            # Slowly track any real-world IMU yaw drift (rate ~ 0.015 per 5 cm -> adapts over ~3 m)
            self._yaw_offset = _wrap_pi(self._yaw_offset + 0.015 * head_res)

            # Refine curvature map with EMA to average out Lap-1 opponent swerves
            if self.kappa_raw_map is not None and self.map_visits is not None:
                alpha = 0.16
                self.kappa_raw_map[peak_i] = (1.0 - alpha) * self.kappa_raw_map[peak_i] + alpha * kappa_now
                self.map_visits[peak_i] += 1.0
                self._map_update_counter += 1
                # Re-smooth periodically (every 40 bins = 2.0 m) to keep 60 Hz cost minimal
                if self._map_update_counter >= 40:
                    self._map_update_counter = 0
                    self.kappa_map = self._circular_smooth(self.kappa_raw_map)
                    self._v_limit_dirty = True

    def update(
        self,
        v_est: float,
        yaw_rad: float,
        gyro_z_rad_s: float,
        x_odom: float,
        y_odom: float,
        dt: float,
        sim_time_s: float = 0.0,
        pitch_rad: float = 0.0,
        is_recovering: bool = False,
        is_wrong_way: bool = False,
        mu_friction: float = 0.80,
        front_clear_m: float = 2.5,
    ) -> TrackFlowQuery:
        """
        Ingests one 60 Hz sensor frame and returns current predictive TrackFlowQuery.
        """
        self.last_input = (v_est, yaw_rad, gyro_z_rad_s, x_odom, y_odom, dt, sim_time_s, pitch_rad,
                           is_recovering, is_wrong_way, mu_friction, front_clear_m)  # for recorders
        if not self.enabled:
            self._last_query = TrackFlowQuery()
            return self._last_query

        if math.isnan(v_est) or math.isinf(v_est):
            v_est = 0.0
        if math.isnan(yaw_rad) or math.isinf(yaw_rad):
            yaw_rad = 0.0
        if math.isnan(gyro_z_rad_s) or math.isinf(gyro_z_rad_s):
            gyro_z_rad_s = 0.0

        paused = bool(is_recovering or is_wrong_way or v_est < 0.18 or abs(gyro_z_rad_s) > 6.5)

        if paused:
            self._was_paused = True
            self._slow_ww_active = False
            self._last_abs_head_res = math.pi
            if is_recovering or is_wrong_way:
                self._rev_confirm_m = 0.0
                self._rev_turn_rad = 0.0
                self._rev_llr = 0.0
            if self.locked and self._belief is not None:
                # Diffuse belief slightly while recovering so it can re-lock smoothly afterward
                M = self.lap_bins
                self._belief = np.ascontiguousarray(0.92 * self._belief + (0.08 / M), dtype=np.float64)
                if self._belief_rev is not None:
                    self._belief_rev = np.ascontiguousarray(0.92 * self._belief_rev + (0.08 / M), dtype=np.float64)
                self.confidence = 0.0
                self.rev_confidence = 0.0
            self._last_query = TrackFlowQuery(
                locked=self.locked,
                confidence=0.0,
                lap_length_m=self.lap_length_m,
                s_m=(self._s_bin_est * self.bin_ds_m) if self.locked else 0.0,
                laps_learned=self.laps_learned,
            )
            return self._last_query

        # Clean forward motion
        ds_frame = max(0.0, min(0.25, v_est * max(0.0, dt)))
        self._total_forward_s += ds_frame
        self._accum_ds += ds_frame
        self._sub_ds = self._accum_ds

        if self._last_bin_yaw is None:
            self._last_bin_yaw = yaw_rad
            self._prev_x = x_odom
            self._prev_y = y_odom

        # If just resumed from a recovery pause, reset bin baseline to avoid fake curvature jump
        if self._was_paused:
            self._was_paused = False
            self._last_bin_yaw = yaw_rad
            self._accum_ds = 0.0
            self._sub_ds = 0.0
            self._prev_x = x_odom
            self._prev_y = y_odom

        # Emit spatial bins whenever we've moved >= bin_ds_m
        while self._accum_ds >= self.bin_ds_m:
            self._accum_ds -= self.bin_ds_m
            self._sub_ds = self._accum_ds

            dyaw = _wrap_pi(yaw_rad - self._last_bin_yaw)
            # Signed curvature kappa = d(yaw)/ds (+ = Left / CCW, - = Right / CW)
            kappa_bin = max(-4.0, min(4.0, dyaw / self.bin_ds_m))
            # Blend slightly with gyro_z / v_est for crisp instantaneous corner reading
            if v_est > 0.50:
                kappa_gyro = max(-4.0, min(4.0, gyro_z_rad_s / v_est))
                kappa_bin = 0.70 * kappa_bin + 0.30 * kappa_gyro

            self._last_bin_yaw = yaw_rad
            self._prev_x = x_odom
            self._prev_y = y_odom

            if not self.locked:
                self._rec_x.append(float(x_odom))
                self._rec_y.append(float(y_odom))
                self._rec_yaw.append(float(yaw_rad))
                self._rec_kappa.append(float(kappa_bin))
                self._rec_pitch.append(float(pitch_rad))
                self._rec_clean.append(1.0)

                # Guard unbounded memory on endless non-looping tracks
                max_rec_bins = int(round((self.max_lap_length_m * 2.5) / self.bin_ds_m))
                if len(self._rec_yaw) > max_rec_bins:
                    trim = max_rec_bins // 4
                    del self._rec_x[:trim]
                    del self._rec_y[:trim]
                    del self._rec_yaw[:trim]
                    del self._rec_kappa[:trim]
                    del self._rec_pitch[:trim]
                    del self._rec_clean[:trim]

                self._try_loop_closure(sim_time_s=sim_time_s)
            else:
                self._bayes_step(
                    yaw_now=yaw_rad,
                    kappa_now=kappa_bin,
                    pitch_now=pitch_rad,
                    is_clean=(v_est > 0.45),
                    sim_time_s=sim_time_s,
                    front_clear_m=front_clear_m,
                )

        self._last_query = self.query_lookahead(mu_friction=mu_friction, v_est=v_est)
        return self._last_query

    def _sample_window_signed_curvature(
        self, start_bin: float, d_min_m: float, d_max_m: float
    ) -> float:
        """
        Computes a smooth, peak-preserving signed curvature summary over [d_min_m, d_max_m] ahead.
        Preserves sign cleanly and avoids canceling a real turn with adjacent straight bins.
        """
        if self.kappa_map is None or self.lap_bins < 4:
            return 0.0
        M = self.lap_bins
        i0 = int(round(d_min_m / self.bin_ds_m))
        i1 = max(i0 + 1, int(round(d_max_m / self.bin_ds_m)))
        base = int(round(start_bin))
        idxs = (base + np.arange(i0, i1 + 1, dtype=np.int32)) % M
        vals = self.kappa_map[idxs]
        # Peak-weighted average (weights proportional to |kappa| + small floor) so a 90-deg turn
        # occupying 60% of the window isn't diluted to half strength by a straight segment
        weights = np.abs(vals) + 0.25
        return float(np.sum(vals * weights) / np.sum(weights))

    def query_lookahead(self, mu_friction: float = 0.80, v_est: float = 0.0) -> TrackFlowQuery:
        """Computes smooth multi-horizon racing lookahead cues from the locked track map."""
        if (
            not self.enabled
            or not self.locked
            or self.kappa_map is None
            or self.lap_bins < 10
            or self.confidence < 0.30
            or self._slow_ww_active
        ):
            return TrackFlowQuery(
                locked=self.locked,
                confidence=0.0,
                lap_length_m=self.lap_length_m,
                s_m=(self._s_bin_est * self.bin_ds_m) if self.locked else 0.0,
                laps_learned=self.laps_learned,
                wrong_way_detected=bool(self._slow_ww_active),
                wrong_way_conf=float(self.rev_confidence if self._slow_ww_active else 0.0),
                wrong_way_target_yaw=self._slow_ww_target_yaw if self._slow_ww_active else None,
                rev_confidence=float(self.rev_confidence),
                rev_confirm_m=float(self._rev_confirm_m),
                rev_turn_rad=float(self._rev_turn_rad),
            )

        if self._v_limit_dirty or abs(float(mu_friction) - self._cached_mu) > 0.03:
            self._rebuild_v_limit_profile(mu_friction=mu_friction)

        M = self.lap_bins
        s_bin_cur = (self._s_bin_est + (self._sub_ds / self.bin_ds_m)) % M
        s_m = s_bin_cur * self.bin_ds_m
        conf = self.confidence
        # Check the CURRENT frame's live yaw against the map heading (not the stale last-bin residual)
        # so an instantaneous spin drops forward_veto to False on frame 1 before the car moves 5 cm.
        live_head_err = self._last_abs_head_res
        if self.last_input is not None and self.heading_map is not None:
            live_yaw = float(self.last_input[1])
            map_h = float(self.heading_map[int(round(s_bin_cur)) % M])
            live_head_err = abs(_wrap_pi((live_yaw - self._yaw_offset) - map_h))
        fwd_veto = bool(
            self.locked
            and conf >= 0.72
            and self._last_abs_head_res < 0.35
            and live_head_err < 0.35
            and self._rev_llr < 5.0
            and conf > self.rev_confidence + 0.12
        )

        if _TF_CPP_AVAILABLE and _TF_CPP_LIB is not None:
            v_ptr = (
                _ptr(self._v_limit_profile, ctypes.c_double)
                if self._v_limit_profile is not None
                else None
            )
            rc = _TF_CPP_LIB.tf_query_lookahead(
                M,
                _ptr(self.kappa_map, ctypes.c_double),
                v_ptr,
                float(self.bin_ds_m),
                float(s_bin_cur),
                float(v_est),
                float(self.flow_lead_s),
                float(self.lookahead_m),
                _ptr(self._query_out_buf, ctypes.c_double),
            )
            if rc == 0:
                out = self._query_out_buf
                return TrackFlowQuery(
                    locked=True,
                    confidence=conf,
                    lap_length_m=self.lap_length_m,
                    s_m=s_m,
                    laps_learned=self.laps_learned,
                    kappa_now=float(out[0]),
                    kappa_near=float(out[1]),
                    kappa_mid=float(out[2]),
                    kappa_far=float(out[3]),
                    turn_sign_ahead=float(out[4]),
                    approach_setup_signal=float(out[5]),
                    exit_straightness=float(out[6]),
                    v_flow_limit_mps=float(out[7]),
                    dist_to_peak_turn_m=float(out[8]),
                    rev_confidence=float(self.rev_confidence),
                    rev_confirm_m=float(self._rev_confirm_m),
                    rev_turn_rad=float(self._rev_turn_rad),
                    forward_veto=fwd_veto,
                )

        # Speed-adaptive time-to-corner lookahead shift: starts turn-in & outside setup earlier at high speed
        lead_m = self.flow_lead_s * max(0.0, float(v_est) - 1.0)
        s_bin = (s_bin_cur + (lead_m / self.bin_ds_m)) % M

        k_now = self._sample_window_signed_curvature(s_bin, 0.00, 0.35)
        k_near = self._sample_window_signed_curvature(s_bin, 0.25, 0.85)
        k_mid = self._sample_window_signed_curvature(s_bin, 0.85, 1.80)
        k_far = self._sample_window_signed_curvature(s_bin, 1.80, 2.80)

        # Smooth upcoming turn direction signal in [-1, +1] (+ = Left, - = Right)
        # Emphasizes near/mid turns most strongly
        k_turn_blend = 0.55 * k_near + 0.35 * k_mid + 0.10 * k_far
        turn_sign = math.tanh(k_turn_blend / 0.85)

        # Approach outside-in setup signal:
        # Strong when a turn is coming up at mid-range (0.85-1.80 m) while we are NOT yet deep inside a turn.
        # Smoothly suppresses itself as |k_near| rises so robot transitions seamlessly from outside setup -> inside apex!
        not_in_turn_gate = max(0.0, 1.0 - abs(k_near) / 0.90)
        k_approach = 0.72 * k_mid + 0.28 * k_far
        # Deadzone small noise (< 0.20 rad/m)
        if abs(k_approach) < 0.20:
            raw_setup = 0.0
        else:
            eff_ka = math.copysign(abs(k_approach) - 0.20, k_approach)
            raw_setup = math.tanh(eff_ka / 0.80) * not_in_turn_gate

        # Corner-exit straightness cue:
        # High when currently finishing a turn (|k_now| > 0.30) and the next 0.75..2.0 m is straight (|k_exit| < 0.30)
        k_exit_max = max(abs(k_mid), 0.75 * abs(k_far))
        in_corner_frac = min(1.0, max(0.0, (max(abs(k_now), abs(k_near)) - 0.25) / 0.65))
        straight_ahead_frac = min(1.0, max(0.0, (0.45 - k_exit_max) / 0.35))
        exit_straightness = in_corner_frac * straight_ahead_frac

        # Predictive braking speed ceiling interpolated at exact fractional bin s_bin
        v_lim = 10.0
        if self._v_limit_profile is not None:
            i0 = int(math.floor(s_bin)) % M
            i1 = (i0 + 1) % M
            frac = s_bin - math.floor(s_bin)
            v_lim = float((1.0 - frac) * self._v_limit_profile[i0] + frac * self._v_limit_profile[i1])

        # Distance to peak turn within lookahead_m
        n_look = max(4, int(round(self.lookahead_m / self.bin_ds_m)))
        look_idxs = (int(round(s_bin)) + np.arange(1, n_look + 1, dtype=np.int32)) % M
        look_abs_k = np.abs(self.kappa_map[look_idxs])
        peak_rel = int(np.argmax(look_abs_k))
        dist_peak = (peak_rel + 1) * self.bin_ds_m if look_abs_k[peak_rel] > 0.35 else self.lookahead_m

        return TrackFlowQuery(
            locked=True,
            confidence=conf,
            lap_length_m=self.lap_length_m,
            s_m=s_m,
            laps_learned=self.laps_learned,
            kappa_now=k_now,
            kappa_near=k_near,
            kappa_mid=k_mid,
            kappa_far=k_far,
            turn_sign_ahead=turn_sign,
            approach_setup_signal=raw_setup,
            exit_straightness=exit_straightness,
            v_flow_limit_mps=v_lim,
            dist_to_peak_turn_m=dist_peak,
            rev_confidence=float(self.rev_confidence),
            rev_confirm_m=float(self._rev_confirm_m),
            rev_turn_rad=float(self._rev_turn_rad),
            forward_veto=fwd_veto,
        )

    def get_telemetry_dict(self) -> Dict[str, Any]:
        q = self._last_query
        return {
            "locked": bool(q.locked),
            "conf": round(float(q.confidence), 3),
            "lap_len_m": round(float(q.lap_length_m), 2),
            "s_m": round(float(q.s_m), 2),
            "laps": int(q.laps_learned),
            "k_now": round(float(q.kappa_now), 2),
            "k_near": round(float(q.kappa_near), 2),
            "k_mid": round(float(q.kappa_mid), 2),
            "k_far": round(float(q.kappa_far), 2),
            "setup": round(float(q.approach_setup_signal), 3),
            "exit_str": round(float(q.exit_straightness), 3),
            "v_lim": round(float(q.v_flow_limit_mps), 2),
            "rev_conf": round(float(q.rev_confidence), 3),
            "rev_m": round(float(q.rev_confirm_m), 2),
            "ww_slow": bool(q.wrong_way_detected),
        }
