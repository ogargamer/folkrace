"""
Wall strip: the usual distance to the left and right wall for every place on the lap.

The place on the lap comes from track_flow_mapper. The first lap after that has learned the track becomes
the guide line: its path, kept as short pieces of IMU heading and wheel speed. Every ToF return is written
down as "this far along the guide line, this far to its left or right". What is kept for each place is the
median over the laps, so another robot that was there once leaves no trace.

This is not a map of the whole track. Only the next two metres of the guide line are ever used together, so
wheel speed errors cannot add up. The car's own place beside the guide line is corrected by its returns on
the known walls in every frame.

Pillars: a fixed thing in the middle of the track is returned by many frames of several laps at the same
place. Those spots are remembered too (`fixed`), also when the car passes them on different sides.

`room()` answers how far a point stands in front of everything fixed. None = not known there.

Frame: +X right, +Y forward, yaw counter-clockwise (as PoseTracker). Parameters: STRIP_* in planner_config.py.
"""

import math
from collections import deque
from typing import Deque, List, Optional, Sequence, Tuple

import numpy as np

try:
    from . import planner_config as cfg
    from .tof_gap_scout import FRONT_TOF_SENSOR_RIG
except ImportError:
    import planner_config as cfg
    from tof_gap_scout import FRONT_TOF_SENSOR_RIG

_OX = np.array([r[1] for r in FRONT_TOF_SENSOR_RIG])
_OY = np.array([r[2] for r in FRONT_TOF_SENSOR_RIG])
_DX = np.array([math.cos(r[3]) for r in FRONT_TOF_SENSOR_RIG])
_DY = np.array([math.sin(r[3]) for r in FRONT_TOF_SENSOR_RIG])

_STEP = cfg.STRIP_STEP_M
_CELL = cfg.STRIP_CELL_M
_INV_CELL = 1.0 / _CELL
_HALF_CELLS = int(round(cfg.STRIP_HALF_WIDTH_M / _CELL))
_N_CELLS = 2 * _HALF_CELLS
_AHEAD = int(round(cfg.STRIP_AHEAD_M / _STEP))
_BEHIND = int(round(cfg.STRIP_BEHIND_M / _STEP))
_MAX_OFF = cfg.STRIP_HALF_WIDTH_M - _CELL
_PILLAR_CELLS = int(round(cfg.STRIP_PILLAR_M / _CELL))
_ARANGE = [np.arange(k, dtype=np.intp) for k in range(17)]
_SEARCH_ALONG = (0, -4, 4, -8, 8)  # points of the guide line around the place on the lap
_SEARCH_SIDE = (0.0, -0.12, 0.12, -0.24, 0.24, -0.36, 0.36)  # metres to the left of it


def _wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class WallStrip:
    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self._lap_len = 0.0
        self._prev: Optional[Tuple[float, float, float]] = None
        self._start_guide()

    def _start_guide(self) -> None:
        """Forget the strip and begin a new guide line at the present place."""
        self.n = 0                 # points of the guide line, one every STRIP_STEP_M
        self.lap_n = 0             # points of one lap; the line goes on a little further, so nothing wraps around
        self.walls: Optional[np.ndarray] = None   # [point, 0 = left / 1 = right], metres from the line, nan = unknown
        self.laps_seen: Optional[np.ndarray] = None  # laps behind each value
        self.fixed: Optional[np.ndarray] = None   # [point, cell]: something stands here in several laps
        self.located = False       # own place known
        self.trusted = False       # and confirmed by the place on the lap: only then room() answers
        self.x = self.y = 0.0      # own place in the frame of the guide line (north = IMU yaw 0)
        self.i = 0                 # nearest point of the guide line
        self._pts: List[Tuple[float, float, float]] = []  # x, y, yaw
        self._waiting: Deque[Tuple[int, np.ndarray, np.ndarray]] = deque()   # returns seen before the line got that far
        self.gap = np.full(16, np.nan)  # per zone: how far its return stands in front of the known wall, nan = not known
        self._gap_list: List[float] = [math.nan] * 16
        self._gap_valid = 0
        self._gap_fit = 0
        self._last_yaw: Optional[float] = None
        self._last_cy = 1.0
        self._last_sy = 0.0
        self._seam = (0.0, 0.0)
        self._seam_known = False
        self._at_seam = False      # still counting from the end of the line, which is the start of the next lap
        self._done = 0             # places of this lap already turned into values
        self._bad = 0
        self._tries = 0

    # ------------------------------------------------------------------ per frame
    def update(self, ranges: Sequence[float], pose: Tuple[float, float, float], imu_yaw: float,
               s_m: float, confidence: float, lap_length_m: float, usable: bool = True) -> bool:
        """Takes one ToF frame, the pose it was measured at and the place on the lap there.

        usable: False while the own motion cannot be trusted or the car reverses. Returns True when the car
        knows its place in the strip and the place on the lap agrees. A weak place on the lap only stops
        the answers: the car still follows its place by its returns on the known walls.
        """
        prev, self._prev = self._prev, pose
        if lap_length_m <= 0.0:
            if self._lap_len > 0.0:
                self.reset()
            return False
        if lap_length_m != self._lap_len:  # learned anew
            self._lap_len = lap_length_m
            self._start_guide()
        self.trusted = False
        if prev is None or not usable:
            return self._interrupted()
        dx, dy = pose[0] - prev[0], pose[1] - prev[1]
        if dx * dx + dy * dy > 0.04:  # the odometry was set to zero
            return self._interrupted()
        # from the odometry frame, which starts anew after each stop, to the IMU frame
        turn = imu_yaw - pose[2]
        c, s = math.cos(turn), math.sin(turn)
        self.x += c * dx - s * dy
        self.y += s * dx + c * dy

        r = ranges if isinstance(ranges, np.ndarray) and ranges.dtype == np.float64 else np.asarray(ranges, dtype=np.float64)
        ok = (r > cfg.OPP_MIN_RANGE_M) & (r < cfg.STRIP_MAX_RANGE_M)
        c, s = math.cos(imu_yaw), math.sin(imu_yaw)
        self._last_yaw, self._last_cy, self._last_sy = imu_yaw, c, s
        ro = r[ok]
        bx = _OX[ok] + ro * _DX[ok]
        by = _OY[ok] + ro * _DY[ok]
        sure = confidence >= cfg.STRIP_MIN_CONFIDENCE
        self._hx = c * bx - s * by  # seen from the car
        self._hy = s * bx + c * by
        if self.walls is None or self.lap_n == 0 or self.n < self.lap_n + _AHEAD:
            self._extend_guide(imu_yaw, s_m, sure)
            return False
        moved = self._locate(s_m, sure)
        if self.located:
            if moved:
                self._compare_xy(self._hx, self._hy)
            j, off, inside, res = self._seen
            self._add(j, off, inside)
            end = self.i - _BEHIND
            if end > self._done:
                self._finish_places(end)
            gap = np.where(off > 0.0, res, -res)  # in front of the wall = positive, on both sides
            self.gap.fill(math.nan)
            self.gap[ok] = np.where(inside, gap, math.nan)
            gl = self.gap.tolist()
            self._gap_list = gl
            valid = fit = 0
            fit_m = cfg.STRIP_VIEW_FIT_M
            for m in gl:
                if m == m:
                    valid += 1
                    if -fit_m < m < fit_m:
                        fit += 1
            self._gap_valid = valid
            self._gap_fit = fit
        self.trusted = self.located and sure
        return self.trusted

    def explains(self, zones: Sequence[int]) -> bool:
        """The known walls fit what all other zones see. If not, the own place is off and an object that seems
        to stand free may be a wall."""
        gl = self._gap_list
        valid = self._gap_valid
        fit = self._gap_fit
        fit_m = cfg.STRIP_VIEW_FIT_M
        for k in zones:
            m = gl[k]
            if m == m:
                valid -= 1
                if -fit_m < m < fit_m:
                    fit -= 1
        return valid >= cfg.STRIP_VIEW_MIN_ZONES and fit >= cfg.STRIP_VIEW_MIN_SHARE * valid

    def _interrupted(self) -> bool:
        self.located = self._at_seam = False
        if self.n and (self.lap_n == 0 or self.n < self.lap_n + _AHEAD):
            self._start_guide()  # the guide line must be one clean lap
        return False

    # ------------------------------------------------------------------ the first lap
    def _extend_guide(self, yaw: float, s_m: float, sure: bool) -> None:
        if not self._pts:
            if not sure:
                return
            self.x = self.y = 0.0
            self._start_s = s_m
            self._pts.append((0.0, 0.0, yaw))
            size = int(1.4 * self._lap_len / _STEP) + 2 * _AHEAD
            self._line = np.zeros((size, 2))
            self._left = np.zeros((size, 2))
            self._lx = np.zeros(size)
            self._ly = np.zeros(size)
            self._left_x = np.zeros(size)
            self._left_y = np.zeros(size)
            self._place = np.zeros(size)
            self._hist = np.zeros((size, _N_CELLS), dtype=np.int32)
            self._lap_walls = np.full((cfg.STRIP_LAPS, size, 2), np.nan)
            self._lap_fixed = np.zeros((cfg.STRIP_LAPS, size, _N_CELLS), dtype=bool)
            self._lap_no = np.zeros(size, dtype=np.int32)
            self.walls = np.full((size, 2), np.nan)
            self._walls_l = np.full(size, np.nan)
            self._walls_r = np.full(size, np.nan)
            self._wall_pts = np.full((size, 2, 2), np.nan)
            self._wp_x = np.full(2 * size, 1e9)
            self._wp_y = np.full(2 * size, 1e9)
            self.laps_seen = np.zeros((size, 2), dtype=np.int32)
            self._laps_l = np.zeros(size, dtype=np.int32)
            self._laps_r = np.zeros(size, dtype=np.int32)
            self.fixed = np.zeros((size, _N_CELLS), dtype=bool)
            self._put_point(0, *self._pts[0])
            self.n = 1
        px, py, _ = self._pts[-1]
        gone = math.hypot(self.x - px, self.y - py)
        while gone >= _STEP and self.n < len(self._line):
            f = _STEP / gone
            px, py = px + f * (self.x - px), py + f * (self.y - py)
            self._pts = [(px, py, yaw)]
            self._put_point(self.n, px, py, yaw)
            self.n += 1
            gone = math.hypot(self.x - px, self.y - py)
        if self.n >= len(self._line):
            self._start_guide()  # never came round
            return
        self._waiting.append((self.n - 1, self._hx + self.x, self._hy + self.y))
        while self._waiting and self._waiting[0][0] + _AHEAD < self.n:
            i, hx, hy = self._waiting.popleft()
            self._write(hx, hy, i)
        if self.lap_n == 0 and sure and self.n * _STEP > 0.7 * self._lap_len:
            ahead = (s_m - self._start_s) % self._lap_len
            if ahead < 0.25 * self._lap_len:
                self.lap_n = max(1, self.n - 1 - int(round(ahead / _STEP)))
                self._place = self._start_s + np.arange(len(self._line)) * self._lap_len / self.lap_n
        if self.lap_n and self.n >= self.lap_n + _AHEAD:
            self._finish_places(self.n)
            self._waiting.clear()
            self._at_seam = True

    def _put_point(self, k: int, x: float, y: float, yaw: float) -> None:
        lx, ly = -math.cos(yaw), -math.sin(yaw)
        self._line[k, 0] = x
        self._line[k, 1] = y
        self._lx[k] = x
        self._ly[k] = y
        self._left[k, 0] = lx
        self._left[k, 1] = ly
        self._left_x[k] = lx
        self._left_y[k] = ly

    # ------------------------------------------------------------------ returns -> strip
    def _project_xy(self, px: np.ndarray, py: np.ndarray, i: int) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """(nearest point of the guide line, distance to the left of it, usable) for points near point i."""
        a = i - _BEHIND if i > _BEHIND else 0
        b = i + _AHEAD
        if b > self.n:
            b = self.n
        dx = px[:, None] - self._lx[a:b]
        dy = py[:, None] - self._ly[a:b]
        j = (dx * dx + dy * dy).argmin(axis=1)
        m = len(px)
        k = _ARANGE[m] if m <= 16 else np.arange(m, dtype=np.intp)
        aj = a + j
        off = dx[k, j] * self._left_x[aj] + dy[k, j] * self._left_y[aj]
        inside = (j > 0) & (j < b - a - 1) & (np.abs(off) < _MAX_OFF)
        return aj, off, inside

    def _project(self, pts: np.ndarray, i: int) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """(nearest point of the guide line, distance to the left of it, usable) for points near point i."""
        return self._project_xy(pts[:, 0], pts[:, 1], i)

    def _write(self, hx: np.ndarray, hy: np.ndarray, i: int) -> None:
        if len(hx):
            self._add(*self._project_xy(hx, hy, i))
        end = i - _BEHIND
        if end > self._done:
            self._finish_places(end)

    def _add(self, j: np.ndarray, off: np.ndarray, ok: np.ndarray) -> None:
        if not ok.any():
            return
        hist = self._hist
        inv_cell = _INV_CELL
        half_c = _HALF_CELLS
        mfloor = math.floor
        for k, o in zip(j[ok].tolist(), off[ok].tolist()):
            hist[k, mfloor(o * inv_cell) + half_c] += 1

    def _finish_places(self, end: int) -> None:
        """Turns the returns of this lap into one value per place once the car has passed it."""
        done = self._done
        if end <= done:
            return
        blur = cfg.STRIP_BLUR
        n_laps = cfg.STRIP_LAPS
        min_ret = cfg.STRIP_MIN_RETURNS
        fix_ret = cfg.STRIP_FIXED_RETURNS
        fix_laps = cfg.STRIP_FIXED_LAPS
        hist = self._hist
        lap_no = self._lap_no
        lap_walls = self._lap_walls
        lap_fixed = self._lap_fixed
        walls = self.walls
        walls_l = self._walls_l
        walls_r = self._walls_r
        laps_seen = self.laps_seen
        laps_l = self._laps_l
        laps_r = self._laps_r
        wall_pts = self._wall_pts
        wp_x = self._wp_x
        wp_y = self._wp_y
        lx_arr = self._lx
        ly_arr = self._ly
        left_x = self._left_x
        left_y = self._left_y
        fixed = self.fixed

        for k in range(done, end):
            a = k - blur if k > blur else 0
            b = k + blur + 1
            h = hist[a:b].sum(axis=0)
            if not h.any():
                continue
            lap = int(lap_no[k]) % n_laps
            lap_no[k] += 1
            for side, part in ((0, h[_HALF_CELLS:]), (1, h[_HALF_CELLS - 1::-1])):
                total = int(part.sum())
                value = math.nan
                if total >= min_ret:
                    half_tot = 0.5 * total
                    acc = 0
                    for q, cnt in enumerate(part.tolist()):
                        if cnt:
                            acc += cnt
                            if acc >= half_tot:
                                value = (q + (half_tot - (acc - cnt)) / cnt) * _CELL
                                break
                lap_walls[lap, k, side] = value
                vals = [v for v in lap_walls[:, k, side].tolist() if v == v]
                n_vals = len(vals)
                laps_seen[k, side] = n_vals
                if side == 0:
                    laps_l[k] = n_vals
                else:
                    laps_r[k] = n_vals
                if n_vals:
                    vals.sort()
                    med = vals[(n_vals - 1) // 2]  # of two, the nearer one
                    sign = 1.0 if side == 0 else -1.0
                    wx = lx_arr[k] + sign * med * left_x[k]
                    wy = ly_arr[k] + sign * med * left_y[k]
                    wall_pts[k, side, 0] = wx
                    wall_pts[k, side, 1] = wy
                    wp_x[2 * k + side] = wx
                    wp_y[2 * k + side] = wy
                    walls[k, side] = med
                    if side == 0:
                        walls_l[k] = med
                    else:
                        walls_r[k] = med
                else:
                    walls[k, side] = math.nan
                    if side == 0:
                        walls_l[k] = math.nan
                    else:
                        walls_r[k] = math.nan
            lap_fixed[lap, k] = h >= fix_ret
            fixed[k] = lap_fixed[:, k].sum(axis=0) >= fix_laps
        old = end - blur - 1
        if old > 0:
            prev_old = done - blur - 1
            hist[prev_old if prev_old > 0 else 0:old] = 0
        self._done = end

    # ------------------------------------------------------------------ own place
    def _locate(self, s_m: float, sure: bool) -> bool:
        if self.located:
            self._nearest(self.i)
            if self.i >= self.lap_n:  # a new lap: go back to the start of the line
                self._finish_places(self.lap_n + _AHEAD)
                self._hist[:] = 0
                self._done = 0
                if self._seam_known:
                    self.x -= self._seam[0]
                    self.y -= self._seam[1]
                    self._nearest(self.i - self.lap_n)
                else:
                    self.located, self._at_seam = False, True
            elif sure and abs(self._gap(s_m, self.i)) > cfg.STRIP_MAX_PLACE_ERR_M:
                self.located = False
        if not self.located:
            x, y, i = self.x, self.y, self.i
            if not sure or not self._search(s_m):
                self.x, self.y, self.i = x, y, i
                return False
            if self._at_seam:  # the same place, first by the end of the line and then by its start
                self._seam, self._seam_known, self._at_seam = (x - self.x, y - self.y), True, False
            self._hist[:] = 0
            self._done = max(0, self.i - _BEHIND)
            self.located, self._bad, self._tries = True, 0, 0
        share, moved = self._correct(self._hx, self._hy, cfg.STRIP_GAIN)
        self._bad = self._bad + 1 if share < cfg.STRIP_MIN_FIT else 0
        if self._bad > cfg.STRIP_MAX_BAD_FRAMES:
            self.located = False
        return moved

    def _gap(self, s_m: float, i: int) -> float:
        half = 0.5 * self._lap_len
        return (s_m - self._place[i] + half) % self._lap_len - half

    def _nearest(self, i: int) -> None:
        a = i - _BEHIND if i > _BEHIND else 0
        b = i + _BEHIND
        if b > self.n:
            b = self.n
        dx = self._lx[a:b] - self.x
        dy = self._ly[a:b] - self.y
        self.i = a + int((dx * dx + dy * dy).argmin())

    def _compare_xy(self, hx: np.ndarray, hy: np.ndarray) -> None:
        """Per return: nearest place, distance to the left of it, usable, and what is missing to the known wall."""
        j, off, ok = self._project_xy(hx + self.x, hy + self.y, self.i)
        self._seen = (j, off, ok, np.where(off > 0.0, self._walls_l[j], -self._walls_r[j]) - off)

    def _correct(self, hx: np.ndarray, hy: np.ndarray, gain: float) -> Tuple[float, bool]:
        """Moves the own place so that the returns lie on the known walls. Returns (share, moved)."""
        self._compare_xy(hx, hy)
        j, off, ok, res = self._seen
        near = ok & (np.abs(res) < cfg.STRIP_MATCH_M)  # nan = wall not known = not near
        n = int(np.count_nonzero(near))
        known = int(np.count_nonzero(ok & (res == res)))
        if n < 4:
            return (1.0 if known < 4 else 0.0), False  # nothing to compare with is no contradiction
        jn = j[near]
        nx, ny = self._left_x[jn], self._left_y[jn]
        r = res[near]
        a = float(nx @ nx) + cfg.STRIP_DAMPING
        b = float(nx @ ny)
        c = float(ny @ ny) + cfg.STRIP_DAMPING
        p, q = float(nx @ r), float(ny @ r)
        det = a * c - b * b
        dx, dy = gain * (c * p - b * q) / det, gain * (a * q - b * p) / det
        self.x += dx
        self.y += dy
        return n / known, True

    def _search(self, s_m: float) -> bool:
        """Finds the place in the strip from the place on the lap and the returns. Each frame tries one place
        along the lap, so no single frame takes long; True once the best of them fits."""
        along = _SEARCH_ALONG[self._tries % len(_SEARCH_ALONG)]
        self._tries += 1
        if along == _SEARCH_ALONG[0]:
            self._best = (1e9, 0, 0.0)
        if len(self._hx) >= 6:
            gap = (s_m - self._place[:self.lap_n] + 0.5 * self._lap_len) % self._lap_len - 0.5 * self._lap_len
            mid = int(np.abs(gap).argmin())
            for side in _SEARCH_SIDE:
                cost = self._try_place(mid + along, side)
                if cost < self._best[0]:
                    self._best = (cost, along, side)
            if along == _SEARCH_ALONG[-1] and self._best[0] <= cfg.STRIP_SEARCH_MAX_ERR_M:
                # The car has moved on since that was tried: it has to fit now as well
                if self._try_place(mid + self._best[1], self._best[2]) <= 1.5 * cfg.STRIP_SEARCH_MAX_ERR_M:
                    for _ in range(3):
                        self._correct(self._hx, self._hy, 1.0)
                    self._nearest(self.i)
                    return True
        return False

    def _try_place(self, i: int, side: float) -> float:
        """Puts the car there and returns the mean misfit of its returns, metres."""
        idx = min(self.lap_n - 1, max(0, i))
        self.i = idx
        self.x = float(self._lx[idx] + side * self._left_x[idx])
        self.y = float(self._ly[idx] + side * self._left_y[idx])
        self._compare_xy(self._hx, self._hy)
        _, _, ok, res = self._seen
        res = res[ok & (res == res)]
        return float(np.minimum(np.abs(res), 0.25).mean()) if len(res) >= 6 else 1e9

    # ------------------------------------------------------------------ question
    def room(self, x: float, y: float, imu_yaw: float) -> Optional[float]:
        """How far this point (car frame) stands in front of the wall behind it, metres. Negative = beyond
        it, 0 = at a pillar. None = the strip does not know this place well enough."""
        if not self.trusted:
            return None
        if imu_yaw == self._last_yaw:
            c, s = self._last_cy, self._last_sy
        else:
            c, s = math.cos(imu_yaw), math.sin(imu_yaw)
            self._last_yaw, self._last_cy, self._last_sy = imu_yaw, c, s
        px = self.x + c * x - s * y
        py = self.y + s * x + c * y
        i = self.i
        a = i - _BEHIND if i > _BEHIND else 0
        b = i + _AHEAD
        if b > self.n:
            b = self.n
        dx = px - self._lx[a:b]
        dy = py - self._ly[a:b]
        j = int((dx * dx + dy * dy).argmin())
        if j <= 0 or j >= b - a - 1:
            return None
        k = a + j
        o = float(dx[j] * self._left_x[k] + dy[j] * self._left_y[k])
        if abs(o) >= _MAX_OFF:
            return None
        a2 = k - cfg.STRIP_NEAR_PLACES if k > cfg.STRIP_NEAR_PLACES else 0
        b2 = k + cfg.STRIP_NEAR_PLACES + 1
        if o > 0.0:
            if int(self._laps_l[a2:b2].min()) < cfg.STRIP_MIN_LAPS:
                return None
            room = float(self._walls_l[a2:b2].min()) - o
        else:
            if int(self._laps_r[a2:b2].min()) < cfg.STRIP_MIN_LAPS:
                return None
            room = float(self._walls_r[a2:b2].min()) + o
        if room > 0.0:
            # Where the track bends, "beside the guide line" can point past the wall: also take the straight distance
            dwx = self._wp_x[2 * a:2 * b] - px
            dwy = self._wp_y[2 * a:2 * b] - py
            d2 = float((dwx * dwx + dwy * dwy).min())
            if d2 < room * room:
                room = math.sqrt(d2)
            cell = math.floor(o * _INV_CELL) + _HALF_CELLS
            c0 = cell - _PILLAR_CELLS if cell > _PILLAR_CELLS else 0
            if self.fixed[a2:b2, c0:cell + _PILLAR_CELLS + 1].any():
                return 0.0
        return room
