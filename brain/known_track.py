"""
Known track: the robot's own place on a map made before the race, and the racing line ahead of it.

The map comes from tools/make_track_map.py: the walls on both sides of every place along the lap, the pillars, the
start place and the racing line with its speeds. A track that crosses itself on a bridge needs nothing special,
because only the walls a little behind and ahead of the present place on the lap are ever looked at.

Start: while the car stands still the ToF frames are collected, and the place around the start line whose walls fit
them best is searched. Driving: the place is moved by the wheels and the IMU, and corrected by every ToF return that
fits the map (a Kalman filter that also learns how much too fast the wheels read). Returns much shorter than the map
says are other robots or moved things and are left out.

On the Pi both searches take far longer than a control frame. There `search_while_driving` is off, the start place is
searched by wait_at_start() while the car stands stopped, and a place lost for good means driving on without the map.

`good` is True only while most returns fit. Then the brain may follow `ahead()`; otherwise it drives as without a map.

Frame: +X right, +Y forward, yaw counter-clockwise (as PoseTracker). Parameters: KNOWN_* in planner_config.py.
"""

import json
import math
from collections import deque
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

try:
    from . import planner_config as cfg
    from .tof_gap_scout import FRONT_TOF_SENSOR_RIG
except ImportError:
    import planner_config as cfg
    from tof_gap_scout import FRONT_TOF_SENSOR_RIG

_OX = np.array([r[1] for r in FRONT_TOF_SENSOR_RIG])
_OY = np.array([r[2] for r in FRONT_TOF_SENSOR_RIG])
_ANGLE = np.array([r[3] for r in FRONT_TOF_SENSOR_RIG])
_RAYS = np.array(cfg.KNOWN_ZONE_RAYS_RAD)
_FAR = 9.0

# Precomputed constants for fast 1-pose raycasting (4 ToF chips x 4 zones x 3 rays = 48 rays)
_CHIP_OX = _OX[0::4].copy()
_CHIP_OY = _OY[0::4].copy()
_ANG48 = (_ANGLE[:, None] + _RAYS[None, :]).ravel()
_COS48 = np.cos(_ANG48)
_SIN48 = np.sin(_ANG48)
_COS16_3 = _COS48.reshape(16, 3)
_SIN16_3 = _SIN48.reshape(16, 3)
_COS_MID = np.cos(_ANGLE)
_SIN_MID = np.sin(_ANGLE)
_OX16_3 = np.repeat(_OX, len(_RAYS)).reshape(16, len(_RAYS))
_OY16_3 = np.repeat(_OY, len(_RAYS)).reshape(16, len(_RAYS))
_B16 = np.arange(0, 48, 3)
_EMPTY = np.empty(0, dtype=np.float64)
_BITS16 = (1 << np.arange(16, dtype=np.int64))
_ZONES_ARR_CACHE: Dict[int, np.ndarray] = {}


def _zones_for_mask(mask: int) -> np.ndarray:
    arr = _ZONES_ARR_CACHE.get(mask)
    if arr is None:
        arr = np.array([i for i in range(16) if mask & (1 << i)], dtype=np.intp)
        _ZONES_ARR_CACHE[mask] = arr
    return arr

Pose = Tuple[float, float, float]


def _inv3x3(a: np.ndarray) -> Optional[np.ndarray]:
    """Closed-form inverse of a 3x3 float64 matrix, or None if near-singular."""
    a00, a01, a02 = float(a[0, 0]), float(a[0, 1]), float(a[0, 2])
    a10, a11, a12 = float(a[1, 0]), float(a[1, 1]), float(a[1, 2])
    a20, a21, a22 = float(a[2, 0]), float(a[2, 1]), float(a[2, 2])
    c00 = a11 * a22 - a12 * a21
    c01 = a12 * a20 - a10 * a22
    c02 = a10 * a21 - a11 * a20
    det = a00 * c00 + a01 * c01 + a02 * c02
    if abs(det) < 1e-12:
        return None
    inv_d = 1.0 / det
    return np.array((
        (c00 * inv_d, (a02 * a21 - a01 * a22) * inv_d, (a01 * a12 - a02 * a11) * inv_d),
        (c01 * inv_d, (a00 * a22 - a02 * a20) * inv_d, (a02 * a10 - a00 * a12) * inv_d),
        (c02 * inv_d, (a01 * a20 - a00 * a21) * inv_d, (a00 * a11 - a01 * a10) * inv_d),
    ), dtype=np.float64)


def _wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def guide_params(genes: Dict[str, float]) -> np.ndarray:
    """How the line guides the planner, in the order of GuideParam in cpp/curvilinear_sl_mpc.cpp."""
    names = ("SPEED_LEAD_S", "SPEED_TAU_S", "LAT_ACCEL", "WHEELBASE_M", "UNDERSTEER", "COSTMAP_M", "CTE_GAIN",
             "HEADING_GAIN", "MARGIN_M", "BLOCKED_SPEED", "GRIP",
             "REJOIN_MODE", "STEER_RATE_GAIN", "HORIZON_EXP", "STRAIGHT_CTE_FLOOR", "CURV_SCAN_M", "KAPPA_LEAD_S",
             "LOOKAHEAD_1_M", "LOOKAHEAD_2_M", "LOOKAHEAD_3_M",
             "LOOKAHEAD_W1", "LOOKAHEAD_W2", "LOOKAHEAD_W3")
    return np.array([float(genes.get(f"line_{n.lower()}", getattr(cfg, f"LINE_{n}"))) for n in names])


def line_params(genes: Dict[str, float]) -> np.ndarray:
    """How the line is followed, in the order of LineParam in cpp/curvilinear_sl_mpc.cpp, then the speed scale."""
    names = ("CONVERGE_M", "CONVERGE_S", "STEER_LEAD_S", "SPEED_LEAD_S", "SPEED_TAU_S", "LAT_ACCEL", "WHEELBASE_M",
             "UNDERSTEER", "COSTMAP_M", "CLEAR_M", "SPEED_SCALE")
    return np.array([float(genes.get(f"line_{n.lower()}", getattr(cfg, f"LINE_{n}"))) for n in names])


class KnownTrack:
    def __init__(self, path: Any, position: str = "matched"):
        """path: JSON file path or already-loaded track map dict.
        position: "matched" = found with the sensors, "true" = `true_pose` is set from outside (Webots only)."""
        if isinstance(path, dict):
            d = path
        else:
            with open(path, encoding="utf-8") as f:
                d = json.load(f)
        self.raw_data = d
        places, line = np.array(d["places"]), np.array(d["line"])
        self.n = len(places)
        self.mid, self.left, self.right = places[:, :2], places[:, 3:5], places[:, 5:7]
        step = np.roll(self.mid, -1, axis=0) - self.mid
        self.step_m = float(np.hypot(step[:, 0], step[:, 1]).mean())
        self.heading = np.arctan2(-step[:, 0], step[:, 1])
        near = (np.arange(self.n)[:, None] + np.arange(-cfg.KNOWN_PLACES_BEHIND, cfg.KNOWN_LEVEL_PLACES)) % self.n
        self.level_view = np.ptp(places[:, 2][near], axis=1) < 0.03  # no ramp in sight ahead from this place
        near_rev = (np.arange(self.n)[:, None] + np.arange(-cfg.KNOWN_LEVEL_PLACES + 1, cfg.KNOWN_PLACES_BEHIND + 1)) % self.n
        self.level_view_rev = np.ptp(places[:, 2][near_rev], axis=1) < 0.03  # no ramp in sight behind from this place
        self.pillars = np.array(d["pillars"], dtype=float).reshape(-1, 3)
        self.start: Pose = (d["start"][0], d["start"][1], _wrap(d["start"][2] - 0.5 * math.pi))
        self.line = line
        self.line_step_m = float(np.hypot(*(np.roll(line[:, :2], -1, axis=0) - line[:, :2]).T).mean())
        self.true_mode = position == "true"
        self.true_pose: Optional[Pose] = None
        self.search_while_driving = True

        # Precompute tiled contiguous arrays for zero-copy, modulo-free slicing per frame
        nn = self.n
        self._mid_x = np.concatenate([self.mid[:, 0], self.mid[:, 0]])
        self._mid_y = np.concatenate([self.mid[:, 1], self.mid[:, 1]])
        le = np.roll(self.left, -1, axis=0) - self.left
        re = np.roll(self.right, -1, axis=0) - self.right

        def _interleave_tile(a: np.ndarray, b: np.ndarray) -> np.ndarray:
            out = np.empty(2 * nn, dtype=np.float64)
            out[0::2] = a
            out[1::2] = b
            return np.concatenate([out, out])

        self._seg_ax = _interleave_tile(self.left[:, 0], self.right[:, 0])
        self._seg_ay = _interleave_tile(self.left[:, 1], self.right[:, 1])
        self._seg_ex = _interleave_tile(le[:, 0], re[:, 0])
        self._seg_ey = _interleave_tile(le[:, 1], re[:, 1])
        self._seg_c = self._seg_ax * self._seg_ey - self._seg_ay * self._seg_ex
        self._seg_E = np.ascontiguousarray(np.vstack([self._seg_ey, -self._seg_ex]))
        self._seg_A = np.ascontiguousarray(np.vstack([self._seg_ax, -self._seg_ay]))

        self._line_x = np.concatenate([line[:, 0], line[:, 0]])
        self._line_y = np.concatenate([line[:, 1], line[:, 1]])
        self._line_k = np.concatenate([line[:, 2], line[:, 2]])
        self._line_v = np.concatenate([line[:, 3], line[:, 3]])
        self._heading_list = self.heading.tolist()
        self._level_view_list = self.level_view.tolist()
        self._level_view_rev_list = self.level_view_rev.tolist()

        # Precompute which pillars are within 0.7 m of each place's view window (fwd / rev / mid)
        half = (cfg.KNOWN_PLACES_AHEAD + cfg.KNOWN_PLACES_BEHIND) // 2
        self._pillars_near: Optional[Dict[Tuple[int, int], List[List[Tuple[float, float, float, float]]]]] = None
        if len(self.pillars):
            p_lists: Dict[Tuple[int, int], List[List[Tuple[float, float, float, float]]]] = {}
            p_close = [
                np.hypot(self.mid[:, 0] - px, self.mid[:, 1] - py) <= 0.7
                for px, py, _ in self.pillars
            ]
            p_close_2 = [np.concatenate([m, m]) for m in p_close]
            p_info = [(float(px), float(py), float(rad), float(rad * rad)) for px, py, rad in self.pillars]
            for bh, ah in (
                (cfg.KNOWN_PLACES_BEHIND, cfg.KNOWN_PLACES_AHEAD),
                (cfg.KNOWN_PLACES_AHEAD, cfg.KNOWN_PLACES_BEHIND),
                (half, half),
            ):
                w_pts = bh + ah + 1
                per_place: List[List[Tuple[float, float, float, float]]] = []
                for pl in range(nn):
                    s0 = (pl - bh) % nn
                    s1 = s0 + w_pts
                    per_place.append([p_info[k] for k, mask2 in enumerate(p_close_2) if mask2[s0:s1].any()])
                p_lists[(bh, ah)] = per_place
            self._pillars_near = p_lists

        # Preallocated scratch buffers for single-pose _view_one
        s_max = 2 * max(cfg.KNOWN_PLACES_BEHIND + cfg.KNOWN_PLACES_AHEAD, 2 * half)
        self._buf_U = np.empty((48, 2), dtype=np.float64)
        self._buf_U2 = np.empty((48, 2), dtype=np.float64)
        self._buf_den = np.empty((48, s_max), dtype=np.float64)
        self._buf_t = np.empty((48, s_max), dtype=np.float64)
        self._buf_u = np.empty((48, s_max), dtype=np.float64)
        self._buf_b1 = np.empty((48, s_max), dtype=bool)
        self._buf_b2 = np.empty((48, s_max), dtype=bool)
        self._buf_best = np.empty(48, dtype=np.float64)
        self._buf_k = np.empty(48, dtype=np.intp)
        self.reset()

    def reset(self) -> None:
        self.state = np.zeros(4)          # x, y, yaw on the map where the ToF frame was measured; wheel speed scale
        self.cov = np.zeros((4, 4))
        self.located = False              # a place was found
        self.good = False                 # and the returns fit it: the line may be used
        self.fit = 0.0                    # smoothed share of the returns that fit
        self.turned = 0.0                 # how far the returns have turned the heading against the IMU lately
        self.at_limit = 0                 # frames the wheel speed scale has been as far off as allowed
        self.strikes = 0                  # so often that went too far; then the map is not used any more
        self.place = 0                    # nearest place along the lap
        self.i_line = 0
        self._still: List[np.ndarray] = []
        self._waiting: deque = deque(maxlen=cfg.KNOWN_START_FRAMES)  # wait_at_start(): the last frames...
        self._searched: Optional[np.ndarray] = None                  # ...and the view the last search was for
        self._prev: Optional[Tuple[float, float, float]] = None
        self._short = np.zeros(16, dtype=bool)   # zones that see something in front of the known walls, this frame
        self._short_before = self._short         # and the one before
        self._short_bits = 0
        self._short_before_bits = 0
        self._level = True
        self._r = np.zeros(16)
        self._wait = 0                    # frames until the next search
        self.searches = 0

    # ------------------------------------------------------------------ per frame
    def update(self, ranges: Sequence[float], pose: Pose, imu_yaw: float, v_est: float,
               chip_motion: Optional[np.ndarray] = None, pitch: float = 0.0,
               odom_now: Optional[Pose] = None) -> bool:
        """One ToF frame and the pose it was measured at (odometry frame), with the raw IMU yaw there.

        chip_motion: per ToF chip the (x, y, yaw) it measured at, seen from that pose. On a ramp (pitch)
        the returns count a little less.
        odom_now: the present odometry pose, needed for the true position only.
        """
        self._searched = None
        r = np.asarray(ranges, dtype=float)
        level = abs(pitch) < cfg.KNOWN_LEVEL_PITCH_RAD
        self._level = level
        if self.true_mode:
            if self.true_pose is not None and odom_now is not None:
                self._set_true(self.true_pose, odom_now, pose)
                self._compare(r, chip_motion)
            return self.good
        prev, self._prev = self._prev, (pose[0], pose[1], imu_yaw)
        self._wait = max(0, self._wait - 1)
        if not self.located:
            return self.search_while_driving and self._find_start(r, v_est)
        dx = dy = turn = 0.0
        if prev is not None:
            dx, dy, turn = pose[0] - prev[0], pose[1] - prev[1], _wrap(imu_yaw - prev[2])
            if dx * dx + dy * dy > 0.04:  # the odometry was set to zero
                dx = dy = 0.0
        self._move(math.copysign(math.hypot(dx, dy), v_est), turn)
        before = self.state[2]
        self._correct(r, chip_motion, level)
        self.turned = cfg.KNOWN_TURN_FORGET * self.turned + _wrap(self.state[2] - before)
        self.place = self._nearest_place(self.state[0], self.state[1], self.place, 12)
        sure = math.sqrt(max(self.cov[0, 0], self.cov[1, 1])) < cfg.KNOWN_MAX_SIGMA_M
        lo, hi = cfg.KNOWN_SCALE_LIMITS
        self.at_limit = self.at_limit + 1 if not lo < self.state[3] < hi else 0
        if abs(self.turned) > cfg.KNOWN_MAX_TURNED_RAD or self.at_limit > cfg.KNOWN_MAX_LIMIT_FRAMES:
            self.strikes += 1  # the map has other corners, or other distances between them, than the track
            self.turned = self.fit = 0.0
            self.at_limit = 0
        sure = sure and self.strikes < cfg.KNOWN_MAX_STRIKES
        self.good = sure and self.fit > (cfg.KNOWN_FIT_KEEP if self.good else cfg.KNOWN_FIT_START)
        if self.fit < cfg.KNOWN_FIT_LOST and self._wait == 0 and level and self.search_while_driving:
            self._search_lap(r)
        return self.good

    def stand_still(self, ranges: Sequence[float]) -> bool:
        """One ToF frame before the start, while the car does not move."""
        self._prev = None
        done = self.true_mode or self.update(ranges, (0.0, 0.0, 0.0), 0.0, 0.0)
        self._prev = None
        return done

    def wait_at_start(self, ranges: Sequence[float]) -> bool:
        """One ToF frame while the car is stopped and waits for its start (Pi). Searches the start place once the view
        is steady, and again when it has changed. True = this frame was used for a search, see `good`."""
        self._waiting.append(np.minimum(np.asarray(ranges, dtype=float), cfg.KNOWN_MAX_RANGE_M))
        if len(self._waiting) < cfg.KNOWN_START_FRAMES:
            return False

        def changed(a: np.ndarray, b: np.ndarray) -> int:
            return int((np.abs(a - b) > cfg.KNOWN_WAIT_CHANGE_M).sum())

        frames = list(self._waiting)
        half = len(frames) // 2
        view = np.median(frames[half:], axis=0)
        if changed(np.median(frames[:half], axis=0), view) > cfg.KNOWN_WAIT_CHANGE_ZONES:
            return False  # still being carried
        differs = len(view) if self._searched is None else changed(self._searched, view)
        if differs <= cfg.KNOWN_WAIT_CHANGE_ZONES:
            return False
        before = self.state, self.cov, self.place, self.i_line, self.fit, self.located, self.good
        self.reset()
        self._searched = view
        self._still = frames[:-1]
        if not self._find_start(frames[-1], 0.0) and differs <= len(view) // 2:
            # Most of the view is as before: something came to stand in front of the car, which has not moved
            self.state, self.cov, self.place, self.i_line, self.fit, self.located, self.good = before
        return True

    def _set_true(self, pose: Pose, odom_now: Pose, odom_tof: Pose) -> None:
        """Webots only: the place from the simulator instead of the sensors."""
        a = pose[2] - odom_now[2]
        c, s = math.cos(a), math.sin(a)
        dx, dy = odom_tof[0] - odom_now[0], odom_tof[1] - odom_now[1]
        self.state[:3] = pose[0] + c * dx - s * dy, pose[1] + s * dx + c * dy, _wrap(odom_tof[2] + a)
        if not self.located:
            self.place = int(np.argmin(np.hypot(*(self.mid - self.start[:2]).T)))
            self.i_line = int(np.argmin(np.hypot(*(self.line[:, :2] - self.start[:2]).T)))
        self.place = self._nearest_place(self.state[0], self.state[1], self.place, 12)
        self.located = self.good = True

    def pose_now(self, odom_now: Pose, odom_tof: Pose) -> Pose:
        """The place now, not where the ToF frame was measured."""
        a = self.state[2] - odom_tof[2]
        c, s = math.cos(a), math.sin(a)
        dx, dy = odom_now[0] - odom_tof[0], odom_now[1] - odom_tof[1]
        return self.state[0] + c * dx - s * dy, self.state[1] + s * dx + c * dy, _wrap(odom_now[2] + a)

    def ahead(self) -> Optional[Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]]:
        """The line ahead in the ToF frame's pose: x, y, curvature (+ = left), speed. None when too far off it."""
        x, y, yaw = float(self.state[0]), float(self.state[1]), float(self.state[2])
        m = len(self.line)
        s0 = (self.i_line - 10) % m
        s1 = s0 + 35
        dx0 = self._line_x[s0:s1] - x
        dy0 = self._line_y[s0:s1] - y
        d2 = dx0 * dx0 + dy0 * dy0
        k = int(d2.argmin())
        if d2[k] > cfg.KNOWN_LINE_MAX_OFF_M * cfg.KNOWN_LINE_MAX_OFF_M:
            self.i_line = self._line_near_place()
            return None
        i_line = (s0 + k) % m
        self.i_line = i_line
        p0 = (i_line - 1) % m
        p1 = p0 + cfg.KNOWN_LINE_POINTS + 1
        c, s = math.cos(yaw), math.sin(yaw)
        dx = self._line_x[p0:p1] - x
        dy = self._line_y[p0:p1] - y
        lx = c * dx + s * dy
        ly = -s * dx + c * dy
        if abs(math.atan2(-(float(lx[2]) - float(lx[1])), float(ly[2]) - float(ly[1]))) > cfg.KNOWN_LINE_MAX_TURN_RAD:
            return None
        return lx, ly, self._line_k[p0:p1].copy(), self._line_v[p0:p1].copy()

    def heading_error(self) -> Optional[float]:
        """Signed yaw error (rad) relative to the map's forward direction at `self.place`, or None when not locked."""
        if not self.good:
            return None
        return _wrap(float(self.state[2]) - self._heading_list[self.place])

    def off_map_zone_mask(self) -> int:
        """16-bit mask of zones shorter than the known map walls (0xFFFF when not localized)."""
        return self._short_bits if self.good else 0xFFFF

    def _unknown_mask(self) -> int:
        sb = self._short_bits
        if not sb:
            return 0
        pb = self._short_before_bits
        if not pb:
            return 0
        # Equivalent to self._short & (b | np.roll(b, 1) | np.roll(b, -1)) over 16 zones
        adj = pb | ((pb << 1) & 0xFFFF) | (pb >> 15) | (pb >> 1) | ((pb & 1) << 15)
        return sb & adj

    def unknown_zones(self) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Zone indices and middle-ray (x, y) in the ToF frame's pose for returns not on the map."""
        mask = self._unknown_mask()
        if not mask:
            return _EMPTY, _EMPTY, _EMPTY
        z = _zones_for_mask(mask)
        rz = self._r[z]
        return z, _OX[z] + rz * _COS_MID[z], _OY[z] + rz * _SIN_MID[z]

    def unknown(self) -> Tuple[np.ndarray, np.ndarray]:
        """Where something stands that is not on the map (x, y in the ToF frame's pose): other robots, moved things.
        Seen two frames in a row, as single returns can jump."""
        mask = self._unknown_mask()
        if not mask:
            return _EMPTY, _EMPTY
        z = _zones_for_mask(mask)
        rz = self._r[z, None]
        return (_OX16_3[z] + rz * _COS16_3[z]).ravel(), (_OY16_3[z] + rz * _SIN16_3[z]).ravel()

    # ------------------------------------------------------------------ map
    def _nearest_place(self, x: float, y: float, around: int, reach: int) -> int:
        if 2 * reach + 1 >= self.n:
            dx = self._mid_x[:self.n] - x
            dy = self._mid_y[:self.n] - y
            return int((dx * dx + dy * dy).argmin())
        s0 = (around - reach) % self.n
        s1 = s0 + 2 * reach + 1
        dx = self._mid_x[s0:s1] - x
        dy = self._mid_y[s0:s1] - y
        return (s0 + int((dx * dx + dy * dy).argmin())) % self.n

    def _line_near_place(self) -> int:
        gap = np.abs(self.line[:, 4] - self.place)
        return int(np.argmin(np.minimum(gap, self.n - gap)))

    def _view_one(self, x: float, y: float, yaw: float, place: int,
                  motion: Optional[np.ndarray] = None) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Fast single-pose 16-zone 3-ray cast using precomputed interleaved wall segments."""
        align = math.cos(yaw - self._heading_list[place])
        if align >= 0.35:
            behind, ahead = cfg.KNOWN_PLACES_BEHIND, cfg.KNOWN_PLACES_AHEAD
        elif align <= -0.35:
            behind, ahead = cfg.KNOWN_PLACES_AHEAD, cfg.KNOWN_PLACES_BEHIND
        else:
            half = (cfg.KNOWN_PLACES_AHEAD + cfg.KNOWN_PLACES_BEHIND) // 2
            behind, ahead = half, half
        w_len = behind + ahead
        s_cnt = 2 * w_len
        i0 = ((place - behind) % self.n) * 2
        i1 = i0 + s_cnt
        ex_s = self._seg_ex[i0:i1]
        ey_s = self._seg_ey[i0:i1]
        c_s = self._seg_c[i0:i1]

        cs, sn = math.cos(yaw), math.sin(yaw)
        if motion is None:
            px = x + cs * _CHIP_OX - sn * _CHIP_OY
            py = y + sn * _CHIP_OX + cs * _CHIP_OY
            ux = cs * _COS48 - sn * _SIN48
            uy = sn * _COS48 + cs * _SIN48
        else:
            mc, ms = np.cos(motion[:, 2]), np.sin(motion[:, 2])
            cox = motion[:, 0] + mc * _CHIP_OX - ms * _CHIP_OY
            coy = motion[:, 1] + ms * _CHIP_OX + mc * _CHIP_OY
            px = x + cs * cox - sn * coy
            py = y + sn * cox + cs * coy
            w = yaw + _ANG48 + np.repeat(motion[:, 2], 12)
            ux = np.cos(w)
            uy = np.sin(w)

        buf_U = self._buf_U
        buf_U2 = self._buf_U2
        buf_U[:, 0] = ux
        buf_U[:, 1] = uy
        buf_U2[:, 0] = uy
        buf_U2[:, 1] = ux

        den = self._buf_den[:, :s_cnt]
        np.matmul(buf_U, self._seg_E[:, i0:i1], out=den)
        u = self._buf_u[:, :s_cnt]
        np.matmul(buf_U2, self._seg_A[:, i0:i1], out=u)
        off_u = (px[:, None] * uy.reshape(4, 12) - py[:, None] * ux.reshape(4, 12)).reshape(48, 1)
        u -= off_u

        # Check u in [-0.02, 1.02] & |den| >= 1e-9 without dividing all 48*S entries:
        # |u - 0.5| <= 0.52  <=>  |2*num_u - den| <= 1.04*|den|
        t = self._buf_t[:, :s_cnt]
        np.multiply(u, 2.0, out=t)
        t -= den
        np.abs(t, out=t)
        np.abs(den, out=u)
        u *= 1.04
        b1 = self._buf_b1[:, :s_cnt]
        b2 = self._buf_b2[:, :s_cnt]
        np.less_equal(t, u, out=b1)
        np.greater_equal(u, 1.04e-9, out=b2)
        b1 &= b2

        best = self._buf_best
        best.fill(_FAR)
        best_k = self._buf_k
        best_k.fill(0)
        ri, ji = np.nonzero(b1)
        if len(ri):
            ci = ri // 12
            t_h = (c_s[ji] - px[ci] * ey_s[ji] + py[ci] * ex_s[ji]) / den[ri, ji]
            pos = t_h > 0.0
            if pos.any():
                ri = ri[pos]
                ji = ji[pos]
                t_h = t_h[pos]
                order = np.argsort(-t_h)
                ri_o = ri[order]
                best[ri_o] = t_h[order]
                best_k[ri_o] = ji[order]

        if self._pillars_near is not None:
            near_p = self._pillars_near[(behind, ahead)][place]
            if near_p:
                nx_all = ey_s[best_k].copy()
                ny_all = (-ex_s[best_k]).copy()
                px48 = np.repeat(px, 12)
                py48 = np.repeat(py, 12)
                for px_p, py_p, _, r2 in near_p:
                    bx = px_p - px48
                    by = py_p - py48
                    along_p = bx * ux + by * uy
                    side2 = bx * bx + by * by - along_p * along_p
                    hit_p = (side2 < r2) & (along_p > 0.0)
                    if hit_p.any():
                        tp = np.where(hit_p, along_p - np.sqrt(np.maximum(0.0, r2 - side2)), _FAR)
                        closer = tp < best
                        if closer.any():
                            best[closer] = tp[closer]
                            nx_all[closer] = tp[closer] * ux[closer] - bx[closer]
                            ny_all[closer] = tp[closer] * uy[closer] - by[closer]
                z = best.reshape(16, 3).argmin(axis=1)
                idx = _B16 + z
                best16 = best[idx].copy()
                nx16 = nx_all[idx]
                ny16 = ny_all[idx]
            else:
                z = best.reshape(16, 3).argmin(axis=1)
                idx = _B16 + z
                best16 = best[idx].copy()
                k16 = best_k[idx]
                nx16 = ey_s[k16]
                ny16 = -ex_s[k16]
        else:
            z = best.reshape(16, 3).argmin(axis=1)
            idx = _B16 + z
            best16 = best[idx].copy()
            k16 = best_k[idx]
            nx16 = ey_s[k16]
            ny16 = -ex_s[k16]

        ux16 = ux[idx]
        uy16 = uy[idx]
        along = nx16 * ux16 + ny16 * uy16
        along[np.abs(along) < 1e-6] = 1e-6
        n_out = np.empty((16, 2), dtype=np.float64)
        n_out[:, 0] = nx16 / along
        n_out[:, 1] = ny16 / along
        u_out = np.empty((16, 2), dtype=np.float64)
        u_out[:, 0] = ux16
        u_out[:, 1] = uy16
        return best16, n_out, u_out

    def _view(self, poses: np.ndarray, place: int, rays: np.ndarray,
              motion: Optional[np.ndarray] = None) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """What each zone would see from each pose (m, 4: x, y, yaw[, -]): range, and per zone the direction of the
        seen surface (nx, ny). Every zone returns the nearest thing on any of its rays."""
        if len(poses) == 1 and len(rays) == 3 and rays is _RAYS:
            s1, n1, u1 = self._view_one(float(poses[0, 0]), float(poses[0, 1]), float(poses[0, 2]), place, motion)
            return s1[None, :], n1[None, :, :], u1[None, :, :]
        align = np.cos(poses[:, 2] - self._heading_list[place])
        if float(align.min()) >= 0.35:
            behind, ahead = cfg.KNOWN_PLACES_BEHIND, cfg.KNOWN_PLACES_AHEAD
        elif float(align.max()) <= -0.35:
            behind, ahead = cfg.KNOWN_PLACES_AHEAD, cfg.KNOWN_PLACES_BEHIND
        else:
            half = (cfg.KNOWN_PLACES_AHEAD + cfg.KNOWN_PLACES_BEHIND) // 2
            behind, ahead = half, half
        w_len = behind + ahead
        i0 = ((place - behind) % self.n) * 2
        i1 = i0 + 2 * w_len
        ax0, ay0 = self._seg_ax[i0:i1], self._seg_ay[i0:i1]
        ex0, ey0 = self._seg_ex[i0:i1], self._seg_ey[i0:i1]
        ox, oy, ang = _OX, _OY, _ANGLE
        if motion is not None:
            mo = np.repeat(motion, 4, axis=0)
            c, s = np.cos(mo[:, 2]), np.sin(mo[:, 2])
            ox, oy, ang = mo[:, 0] + c * _OX - s * _OY, mo[:, 1] + s * _OX + c * _OY, _ANGLE + mo[:, 2]
        c, s = np.cos(poses[:, 2:3]), np.sin(poses[:, 2:3])
        px = (poses[:, 0:1] + c * ox - s * oy)[:, :, None, None]
        py = (poses[:, 1:2] + s * ox + c * oy)[:, :, None, None]
        w = poses[:, 2][:, None, None] + ang[None, :, None] + rays[None, None, :]
        ux, uy = np.cos(w)[..., None], np.sin(w)[..., None]
        ax, ay = ax0 - px, ay0 - py
        den = ux * ey0 - uy * ex0
        den = np.where(np.abs(den) < 1e-9, 1e-9, den)
        t = (ax * ey0 - ay * ex0) / den
        u = (ax * uy - ay * ux) / den
        t = np.where((t > 0.0) & (u >= -0.02) & (u <= 1.02), t, _FAR)
        k = t.argmin(axis=-1)
        best = np.take_along_axis(t, k[..., None], -1)[..., 0]
        nx, ny = ey0[k], -ex0[k]
        if self._pillars_near is not None:
            for x_p, y_p, _, r2 in self._pillars_near[(behind, ahead)][place]:
                bx, by = x_p - px[..., 0], y_p - py[..., 0]
                along = bx * ux[..., 0] + by * uy[..., 0]
                side2 = bx * bx + by * by - along * along
                tp = np.where((side2 < r2) & (along > 0.0), along - np.sqrt(np.maximum(0.0, r2 - side2)), _FAR)
                closer = tp < best
                best = np.where(closer, tp, best)
                nx = np.where(closer, tp * ux[..., 0] - bx, nx)
                ny = np.where(closer, tp * uy[..., 0] - by, ny)
        z = best.argmin(axis=-1)[..., None]
        pick = [np.take_along_axis(q, z, -1)[..., 0] for q in (best, nx, ny, ux[..., 0], uy[..., 0])]
        along = pick[1] * pick[3] + pick[2] * pick[4]
        along = np.where(np.abs(along) < 1e-6, 1e-6, along)
        return pick[0], np.stack([pick[1] / along, pick[2] / along], -1), np.stack([pick[3], pick[4]], -1)

    @staticmethod
    def _spread(r: np.ndarray) -> np.ndarray:
        return cfg.KNOWN_SIGMA_M + cfg.KNOWN_SIGMA_FRAC * r

    # ------------------------------------------------------------------ driving
    def _move(self, dist: float, turn: float) -> None:
        st = self.state
        x, y, yaw, scale = float(st[0]), float(st[1]), float(st[2]), float(st[3])
        mid = yaw + 0.5 * turn
        fx, fy = -math.sin(mid), math.cos(mid)
        d = dist * scale
        st[0], st[1], st[2] = x + d * fx, y + d * fy, _wrap(yaw + turn)

        # Sparse 4x4 covariance propagation: F = I with F[0,2]=-d*fy, F[1,2]=d*fx, F[0,3]=dist*fx, F[1,3]=dist*fy
        f02, f12, f03, f13 = -d * fy, d * fx, dist * fx, dist * fy
        p = self.cov
        p00, p01, p02, p03 = float(p[0, 0]), float(p[0, 1]), float(p[0, 2]), float(p[0, 3])
        p10, p11, p12, p13 = float(p[1, 0]), float(p[1, 1]), float(p[1, 2]), float(p[1, 3])
        p20, p21, p22, p23 = float(p[2, 0]), float(p[2, 1]), float(p[2, 2]), float(p[2, 3])
        p30, p31, p32, p33 = float(p[3, 0]), float(p[3, 1]), float(p[3, 2]), float(p[3, 3])

        fp00 = p00 + f02 * p20 + f03 * p30
        fp01 = p01 + f02 * p21 + f03 * p31
        fp02 = p02 + f02 * p22 + f03 * p32
        fp03 = p03 + f02 * p23 + f03 * p33
        fp10 = p10 + f12 * p20 + f13 * p30
        fp11 = p11 + f12 * p21 + f13 * p31
        fp12 = p12 + f12 * p22 + f13 * p32
        fp13 = p13 + f12 * p23 + f13 * p33

        ad = abs(dist)
        along, side = cfg.KNOWN_DRIFT_ALONG * ad, cfg.KNOWN_DRIFT_SIDE * ad
        q00 = (along * fx) ** 2 + (side * fy) ** 2 + 1e-7
        q11 = (along * fy) ** 2 + (side * fx) ** 2 + 1e-7
        q01 = (along * along - side * side) * fx * fy

        n01 = fp01 + f12 * fp02 + f13 * fp03 + q01
        p[0, 0] = fp00 + f02 * fp02 + f03 * fp03 + q00
        p[0, 1] = n01
        p[1, 0] = n01
        p[1, 1] = fp11 + f12 * fp12 + f13 * fp13 + q11
        p[0, 2] = p[2, 0] = fp02
        p[0, 3] = p[3, 0] = fp03
        p[1, 2] = p[2, 1] = fp12
        p[1, 3] = p[3, 1] = fp13
        p[2, 2] = p22 + (cfg.KNOWN_DRIFT_YAW * (abs(turn) + 0.002)) ** 2
        p[3, 3] = p33 + 1e-8

    def _compare(self, r: np.ndarray, motion: Optional[np.ndarray]) -> Tuple[np.ndarray, ...]:
        see, n, u = self._view_one(float(self.state[0]), float(self.state[1]), float(self.state[2]), self.place, motion)
        self._short_before, self._r = self._short, r
        self._short_before_bits = self._short_bits
        short = (r > 0.0) & (r < cfg.KNOWN_MAX_UNKNOWN_M) & (see - r > cfg.KNOWN_GATE * (cfg.KNOWN_SIGMA_M + cfg.KNOWN_SIGMA_FRAC * r))
        self._short = short
        self._short_bits = int(_BITS16[short].sum()) if short.any() else 0
        return see, n, u

    def _correct(self, r: np.ndarray, motion: Optional[np.ndarray], level: bool) -> None:
        see, n, u = self._compare(r, motion)
        use = (r > cfg.OPP_MIN_RANGE_M) & (r < cfg.KNOWN_MAX_RANGE_M) & (see < _FAR)
        err = r - see
        s = cfg.KNOWN_SIGMA_M + cfg.KNOWN_SIGMA_FRAC * np.minimum(r, see)
        gate_s = cfg.KNOWN_GATE * s
        # a longer view than the map allows is always a misfit, except over the walls of a ramp; a shorter one may
        # be another robot
        yaw = float(self.state[2])
        pl = self.place
        facing_fwd = math.cos(yaw - self._heading_list[pl]) >= 0.0
        level_ahead = self._level_view_list[pl] if facing_fwd else self._level_view_rev_list[pl]
        fits = use & (np.abs(err) < gate_s)
        n_fits = int(np.count_nonzero(fits))
        n_wrong_far = int(np.count_nonzero((see < cfg.KNOWN_MAX_RANGE_M) & (err > gate_s) & (r > cfg.OPP_MIN_RANGE_M))) if level_ahead else 0
        n_other = int(np.count_nonzero(use & ~fits & (err < 0.0)))
        votes = n_fits + n_wrong_far + cfg.KNOWN_SHORT_VOTE * n_other
        if votes >= 3.0 and level:
            self.fit += cfg.KNOWN_FIT_RATE * (n_fits / votes - self.fit)
        if not n_fits:
            return
        # range = n.(wall - sensor) / n.u, so it changes by -n/(n.u) with the sensor and turns with the arm u*r
        c, sn = math.cos(yaw), math.sin(yaw)
        nf = n[fits]
        uf = u[fits]
        seef = see[fits]
        oxf = _OX[fits]
        oyf = _OY[fits]
        rx = c * oxf - sn * oyf + uf[:, 0] * seef
        ry = sn * oxf + c * oyf + uf[:, 1] * seef
        h3 = np.empty((n_fits, 3), dtype=np.float64)
        h3[:, 0] = -nf[:, 0]
        h3[:, 1] = -nf[:, 1]
        h3[:, 2] = nf[:, 0] * ry - nf[:, 1] * rx
        steep = np.hypot(nf[:, 0], nf[:, 1])          # 1 = the wall faces the zone
        scale_var = 1.0 if level else 3.0
        sig = s[fits] * np.minimum(steep, 6.0) * scale_var
        w = 1.0 / (sig * sig * cfg.KNOWN_SAME_ERROR_FRAMES)
        e = err[fits]

        # Exact Woodbury / push-through Kalman update (column 3 of H is 0):
        # K = P[:, :3] (I_3 + M P[:3, :3])^-1 H3^T W, where M = H3^T W H3 (3x3)
        ht_w = h3.T * w
        m3 = ht_w @ h3
        b3 = ht_w @ e
        p = self.cov
        p43 = p[:, :3]
        a3 = m3 @ p[:3, :3]
        a3[0, 0] += 1.0
        a3[1, 1] += 1.0
        a3[2, 2] += 1.0
        a3_inv = _inv3x3(a3)
        if a3_inv is not None:
            dx = p43 @ (a3_inv @ b3)
            cov_new = p - p43 @ (a3_inv @ (m3 @ p43.T))
        else:
            pht = p43 @ h3.T
            gain = np.linalg.solve(h3 @ pht[:3, :] + np.diag(1.0 / w), pht.T).T
            dx = gain @ e
            cov_new = p - gain @ pht.T
        self.state += dx
        self.state[2] = _wrap(float(self.state[2]))
        lo, hi = cfg.KNOWN_SCALE_LIMITS
        if self.state[3] < lo:
            self.state[3] = lo
        elif self.state[3] > hi:
            self.state[3] = hi
        self.cov = 0.5 * (cov_new + cov_new.T)

    # ------------------------------------------------------------------ searching
    def _find_start(self, r: np.ndarray, v_est: float) -> bool:
        moving = abs(v_est) > 0.05
        if not moving:
            self._still.append(r)
        if self._wait or len(self._still) < (3 if moving else cfg.KNOWN_START_FRAMES):
            return False
        mean = np.median(np.array(self._still[-400:]), axis=0)
        x0, y0, yaw0 = self.start
        c, s = math.cos(yaw0), math.sin(yaw0)
        side, fwd, turn = (np.linspace(-a, a, n) for a, n in cfg.KNOWN_START_SEARCH)
        ss, ff, tt = (a.ravel() for a in np.meshgrid(side, fwd, turn, indexing="ij"))
        poses = np.stack([x0 + c * ss - s * ff, y0 + s * ss + c * ff, yaw0 + tt, np.ones_like(ss)], 1)
        place = self._nearest_place(x0, y0, 0, self.n // 2)
        self._wait = 30
        return self._settle(mean, poses, np.full(len(poses), place), cfg.KNOWN_START_FIT)

    def _search_lap(self, r: np.ndarray) -> None:
        """The place was lost: look for it a little behind and ahead on the lap, the heading is still known."""
        self._wait = cfg.KNOWN_SEARCH_PAUSE
        ahead = np.arange(-cfg.KNOWN_SEARCH_PLACES, cfg.KNOWN_SEARCH_PLACES + 1, 3)
        near = (self.place + ahead) % self.n
        poses, at = [], []
        for side in np.linspace(-0.3, 0.3, 5):
            h = self.heading[near]
            poses.append(np.stack([self.mid[near, 0] + side * np.cos(h), self.mid[near, 1] + side * np.sin(h),
                                   np.full(len(near), self.state[2]), np.full(len(near), self.state[3])], 1))
            at.append(near)
        self._settle(r, np.concatenate(poses), np.concatenate(at), cfg.KNOWN_LOST_FIT)

    def _cost(self, r: np.ndarray, see: np.ndarray) -> np.ndarray:
        """Robust misfit per pose. Zones without a return count when the map shows a near wall there."""
        far = cfg.KNOWN_MAX_RANGE_M
        a, b = np.minimum(r, far), np.minimum(see, far)
        e = np.abs(a - b) / self._spread(np.minimum(a, b))
        return np.where(r > cfg.OPP_MIN_RANGE_M, np.minimum(e, 4.0) ** 2, 0.0).sum(axis=-1)

    def _settle(self, r: np.ndarray, poses: np.ndarray, places: np.ndarray, min_fit: float) -> bool:
        """Takes the best of the poses, after fitting the few best ones exactly. False = none fits well enough."""
        self.searches += 1
        cost = np.zeros(len(poses))
        for p in np.unique(places):
            on = places == p
            cost[on] = self._cost(r, self._view(poses[on], int(p), _RAYS[1:2])[0])
        keep = self.state, self.cov, self.place, self.fit
        best = None
        for k in np.argsort(cost)[:cfg.KNOWN_SEARCH_TRIES]:
            self.state, self.place = poses[k].copy(), int(places[k])
            if not self.located:
                self.state[3] = 1.0
            for gate in (3.0, 2.0, 1.0, 1.0, 1.0, 1.0):  # a wide view first
                self.cov = np.diag([0.1 ** 2, 0.1 ** 2, 0.12 ** 2, 0.0])
                self._fit_step(r, gate)
            see = self._view(self.state[None, :], self.place, _RAYS)[0][0]
            c = float(self._cost(r, see))
            if best is None or c < best[0]:
                use = (r > cfg.OPP_MIN_RANGE_M) & ((r < cfg.KNOWN_MAX_RANGE_M) | (see < cfg.KNOWN_MAX_RANGE_M))
                near = np.abs(r - see) < cfg.KNOWN_GATE * self._spread(np.minimum(r, see))
                best = c, self.state.copy(), self.place, float((near & use).sum()) / max(1, int(use.sum())), int(use.sum())
        if best is None or best[3] < min_fit or best[4] < 5:
            self.state, self.cov, self.place, self.fit = keep
            return False
        _, self.state, self.place, self.fit, _ = best
        self.cov = np.diag([0.05 ** 2, 0.05 ** 2, math.radians(2.0) ** 2, 0.0])
        self.cov[3, 3] = cfg.KNOWN_SCALE_SIGMA ** 2
        self.place = self._nearest_place(self.state[0], self.state[1], self.place, 12)
        self.i_line = self._line_near_place()
        self.located = True
        self.good = self.fit > cfg.KNOWN_FIT_START
        return self.good

    def _fit_step(self, r: np.ndarray, gate: float) -> None:
        see, n, u = (q[0] for q in self._view(self.state[None, :], self.place, _RAYS))
        s = self._spread(np.minimum(r, see))
        on = (r > cfg.OPP_MIN_RANGE_M) & (r < cfg.KNOWN_MAX_RANGE_M) & (np.abs(r - see) < gate * cfg.KNOWN_GATE * s)
        if on.sum() < 3:
            return
        c, sn = math.cos(self.state[2]), math.sin(self.state[2])
        rx, ry = c * _OX - sn * _OY + u[:, 0] * see, sn * _OX + c * _OY + u[:, 1] * see
        h = np.stack([-n[:, 0], -n[:, 1], n[:, 0] * ry - n[:, 1] * rx], 1)[on]
        w = 1.0 / (s[on] * np.minimum(np.hypot(n[on, 0], n[on, 1]), 6.0)) ** 2
        info = h.T @ (h * w[:, None]) + np.diag([4.0, 4.0, 20.0])
        self.state[:3] += np.linalg.solve(info, h.T @ (w * (r - see)[on]))


def _check(path: str) -> int:
    """Run on the Pi by tools/pi_connect.py --map: can this robot use the map, and how long does it take?"""
    import time
    import planner_sl_mpc  # run as a script, so without the package

    if not hasattr(planner_sl_mpc._lib, "sl_mpc_set_guide"):
        print("MAP ERROR: the planner library on this robot is too old to follow a line, rebuild it (build_so.sh)")
        return 1
    track = KnownTrack(path)
    place = track._nearest_place(track.start[0], track.start[1], 0, track.n // 2)
    view = track._view(np.array([[*track.start, 1.0]]), place, _RAYS)[0][0]
    began = time.perf_counter()
    for _ in range(cfg.KNOWN_START_FRAMES):
        track.wait_at_start(view)
    search_ms = 1e3 * (time.perf_counter() - began)
    if not track.good:
        print("MAP ERROR: the start place does not show up on its own map")
        return 1
    began = time.perf_counter()
    for _ in range(60):
        track.update(view, (0.0, 0.0, 0.0), 0.0, 0.0)
    frame_ms = 1e3 * (time.perf_counter() - began) / 60
    print(f"MAP OK: lap {track.n * track.step_m:.1f} m, {len(track.line)} points on the line. "
          f"Takes {frame_ms:.1f} ms per frame, start search {search_ms:.0f} ms")
    return 0


if __name__ == "__main__":
    import sys
    sys.exit(_check(sys.argv[1]))
