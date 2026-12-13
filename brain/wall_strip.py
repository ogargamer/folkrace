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
_HALF_CELLS = int(round(cfg.STRIP_HALF_WIDTH_M / _CELL))
_N_CELLS = 2 * _HALF_CELLS
_AHEAD = int(round(cfg.STRIP_AHEAD_M / _STEP))
_BEHIND = int(round(cfg.STRIP_BEHIND_M / _STEP))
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
        self._waiting: Deque[Tuple[int, np.ndarray]] = deque()   # returns seen before the line got that far
        self.gap = np.full(16, np.nan)  # per zone: how far its return stands in front of the known wall, nan = not known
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

        r = np.asarray(ranges, dtype=np.float64)
        ok = (r > cfg.OPP_MIN_RANGE_M) & (r < cfg.STRIP_MAX_RANGE_M)
        c, s = math.cos(imu_yaw), math.sin(imu_yaw)
        bx, by = (_OX + r * _DX)[ok], (_OY + r * _DY)[ok]
        sure = confidence >= cfg.STRIP_MIN_CONFIDENCE
        self._hits = np.stack([c * bx - s * by, s * bx + c * by], axis=1)  # seen from the car
        if self.walls is None or self.lap_n == 0 or self.n < self.lap_n + _AHEAD:
            self._extend_guide(imu_yaw, s_m, sure)
            return False
        self._locate(s_m, sure)
        if self.located:
            self._compare(self._hits)
            j, off, inside, res = self._seen
            self._add(j, off, inside)
            self._finish_places(max(0, self.i - _BEHIND))
            gap = np.where(off > 0.0, res, -res)  # in front of the wall = positive, on both sides
            self.gap[:] = math.nan
            self.gap[ok] = np.where(inside, gap, math.nan)
        self.trusted = self.located and sure
        return self.trusted

    def explains(self, zones: Sequence[int]) -> bool:
        """The known walls fit what all other zones see. If not, the own place is off and an object that seems
        to stand free may be a wall."""
        others = [abs(m) for k, m in enumerate(self.gap.tolist()) if m == m and k not in zones]  # m == m: not nan
        fit = sum(m < cfg.STRIP_VIEW_FIT_M for m in others)
        return len(others) >= cfg.STRIP_VIEW_MIN_ZONES and fit >= cfg.STRIP_VIEW_MIN_SHARE * len(others)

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
            self._place = np.zeros(size)
            self._hist = np.zeros((size, _N_CELLS), dtype=np.int32)
            self._lap_walls = np.full((cfg.STRIP_LAPS, size, 2), np.nan)
            self._lap_fixed = np.zeros((cfg.STRIP_LAPS, size, _N_CELLS), dtype=bool)
            self._lap_no = np.zeros(size, dtype=np.int32)
            self.walls = np.full((size, 2), np.nan)
            self._wall_pts = np.full((size, 2, 2), np.nan)
            self.laps_seen = np.zeros((size, 2), dtype=np.int32)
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
        self._waiting.append((self.n - 1, self._hits + (self.x, self.y)))
        while self._waiting and self._waiting[0][0] + _AHEAD < self.n:
            i, hits = self._waiting.popleft()
            self._write(hits, i)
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
        self._line[k] = x, y
        self._left[k] = -math.cos(yaw), -math.sin(yaw)

    # ------------------------------------------------------------------ returns -> strip
    def _project(self, pts: np.ndarray, i: int) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """(nearest point of the guide line, distance to the left of it, usable) for points near point i."""
        a, b = max(0, i - _BEHIND), min(self.n, i + _AHEAD)
        line = self._line[a:b]
        dx, dy = pts[:, :1] - line[:, 0], pts[:, 1:] - line[:, 1]
        j = np.argmin(dx * dx + dy * dy, axis=1)
        k, left = np.arange(len(pts)), self._left[a + j]
        off = dx[k, j] * left[:, 0] + dy[k, j] * left[:, 1]
        inside = (j > 0) & (j < b - a - 1) & (np.abs(off) < cfg.STRIP_HALF_WIDTH_M - _CELL)
        return a + j, off, inside

    def _write(self, hits: np.ndarray, i: int) -> None:
        if len(hits):
            self._add(*self._project(hits, i))
        self._finish_places(max(0, i - _BEHIND))

    def _add(self, j: np.ndarray, off: np.ndarray, ok: np.ndarray) -> None:
        for k, cell in zip(j[ok].tolist(), np.floor(off[ok] / _CELL).astype(np.int64).tolist()):
            self._hist[k, cell + _HALF_CELLS] += 1

    def _finish_places(self, end: int) -> None:
        """Turns the returns of this lap into one value per place once the car has passed it."""
        done = self._done
        for k in range(done, end):
            a, b = max(0, k - cfg.STRIP_BLUR), k + cfg.STRIP_BLUR + 1
            h = self._hist[a:b].sum(axis=0)
            if not h.any():
                continue
            lap = self._lap_no[k] % cfg.STRIP_LAPS
            self._lap_no[k] += 1
            for side, part in ((0, h[_HALF_CELLS:]), (1, h[_HALF_CELLS - 1::-1])):
                total = int(part.sum())
                value = math.nan
                if total >= cfg.STRIP_MIN_RETURNS:
                    cum = np.cumsum(part)
                    q = int(np.searchsorted(cum, 0.5 * total))
                    before = cum[q] - part[q]
                    value = (q + (0.5 * total - before) / part[q]) * _CELL
                self._lap_walls[lap, k, side] = value
                vals = self._lap_walls[:, k, side]
                vals = np.sort(vals[~np.isnan(vals)])
                self.laps_seen[k, side] = len(vals)
                if len(vals):
                    sign = 1.0 if side == 0 else -1.0
                    self._wall_pts[k, side] = self._line[k] + sign * vals[(len(vals) - 1) // 2] * self._left[k]
                self.walls[k, side] = vals[(len(vals) - 1) // 2] if len(vals) else math.nan  # of two, the nearer one
            self._lap_fixed[lap, k] = h >= cfg.STRIP_FIXED_RETURNS
            self.fixed[k] = self._lap_fixed[:, k].sum(axis=0) >= cfg.STRIP_FIXED_LAPS
        old = max(0, end - cfg.STRIP_BLUR - 1)
        self._hist[max(0, done - cfg.STRIP_BLUR - 1):old] = 0
        self._done = end

    # ------------------------------------------------------------------ own place
    def _locate(self, s_m: float, sure: bool) -> None:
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
                return
            if self._at_seam:  # the same place, first by the end of the line and then by its start
                self._seam, self._seam_known, self._at_seam = (x - self.x, y - self.y), True, False
            self._hist[:] = 0
            self._done = max(0, self.i - _BEHIND)
            self.located, self._bad, self._tries = True, 0, 0
        share = self._correct(self._hits, cfg.STRIP_GAIN)
        self._bad = self._bad + 1 if share < cfg.STRIP_MIN_FIT else 0
        if self._bad > cfg.STRIP_MAX_BAD_FRAMES:
            self.located = False

    def _gap(self, s_m: float, i: int) -> float:
        half = 0.5 * self._lap_len
        return (s_m - self._place[i] + half) % self._lap_len - half

    def _nearest(self, i: int) -> None:
        a, b = max(0, i - _BEHIND), min(self.n, i + _BEHIND)
        d = self._line[a:b] - (self.x, self.y)
        self.i = a + int(np.argmin((d * d).sum(axis=1)))

    def _compare(self, hits: np.ndarray) -> None:
        """Per return: nearest place, distance to the left of it, usable, and what is missing to the known wall."""
        j, off, ok = self._project(hits + (self.x, self.y), self.i)
        self._seen = (j, off, ok, np.where(off > 0.0, self.walls[j, 0], -self.walls[j, 1]) - off)

    def _correct(self, hits: np.ndarray, gain: float) -> float:
        """Moves the own place so that the returns lie on the known walls. Returns the share that does."""
        self._compare(hits)
        j, off, ok, res = self._seen
        near = ok & (np.abs(res) < cfg.STRIP_MATCH_M)  # nan = wall not known = not near
        known, n = int((ok & ~np.isnan(res)).sum()), int(near.sum())
        if n < 4:
            return 1.0 if known < 4 else 0.0  # nothing to compare with is no contradiction
        nrm, r = self._left[j[near]], res[near]
        nx, ny = nrm[:, 0], nrm[:, 1]
        a, b, c = float(nx @ nx) + cfg.STRIP_DAMPING, float(nx @ ny), float(ny @ ny) + cfg.STRIP_DAMPING
        p, q = float(nx @ r), float(ny @ r)
        det = a * c - b * b
        dx, dy = gain * (c * p - b * q) / det, gain * (a * q - b * p) / det
        self.x += dx
        self.y += dy
        return n / known

    def _search(self, s_m: float) -> bool:
        """Finds the place in the strip from the place on the lap and the returns. Each frame tries one place
        along the lap, so no single frame takes long; True once the best of them fits."""
        along = _SEARCH_ALONG[self._tries % len(_SEARCH_ALONG)]
        self._tries += 1
        if along == _SEARCH_ALONG[0]:
            self._best = (1e9, 0, 0.0)
        if len(self._hits) >= 6:
            gap = (s_m - self._place[:self.lap_n] + 0.5 * self._lap_len) % self._lap_len - 0.5 * self._lap_len
            mid = int(np.argmin(np.abs(gap)))
            for side in _SEARCH_SIDE:
                cost = self._try_place(mid + along, side)
                if cost < self._best[0]:
                    self._best = (cost, along, side)
            if along == _SEARCH_ALONG[-1] and self._best[0] <= cfg.STRIP_SEARCH_MAX_ERR_M:
                # The car has moved on since that was tried: it has to fit now as well
                if self._try_place(mid + self._best[1], self._best[2]) <= 1.5 * cfg.STRIP_SEARCH_MAX_ERR_M:
                    for _ in range(3):
                        self._correct(self._hits, 1.0)
                    self._nearest(self.i)
                    return True
        return False

    def _try_place(self, i: int, side: float) -> float:
        """Puts the car there and returns the mean misfit of its returns, metres."""
        self.i = min(self.lap_n - 1, max(0, i))
        self.x, self.y = (self._line[self.i] + side * self._left[self.i]).tolist()
        self._compare(self._hits)
        _, _, ok, res = self._seen
        res = res[ok & ~np.isnan(res)]
        return float(np.minimum(np.abs(res), 0.25).mean()) if len(res) >= 6 else 1e9


    # ------------------------------------------------------------------ question
    def room(self, x: float, y: float, imu_yaw: float) -> Optional[float]:
        """How far this point (car frame) stands in front of the wall behind it, metres. Negative = beyond
        it, 0 = at a pillar. None = the strip does not know this place well enough."""
        if not self.trusted:
            return None
        c, s = math.cos(imu_yaw), math.sin(imu_yaw)
        p = np.array([[self.x + c * x - s * y, self.y + s * x + c * y]])
        j, off, ok = self._project(p, self.i)
        if not ok[0]:
            return None
        k, o = int(j[0]), float(off[0])
        a, b = max(0, k - cfg.STRIP_NEAR_PLACES), k + cfg.STRIP_NEAR_PLACES + 1
        side = 0 if o > 0.0 else 1
        if self.laps_seen[a:b, side].min() < cfg.STRIP_MIN_LAPS:
            return None
        # The wall on the point's own side counts: the other one can only be further away
        room = float((self.walls[a:b, side] - abs(o)).min())
        # Where the track bends, "beside the guide line" can point past the wall: also take the straight distance
        d = self._wall_pts[max(0, self.i - _BEHIND):self.i + _AHEAD].reshape(-1, 2) - p[0]
        room = min(room, math.sqrt(float(np.nanmin((d * d).sum(axis=1)))))
        cell = int(math.floor(o / _CELL)) + _HALF_CELLS
        m = int(round(cfg.STRIP_PILLAR_M / _CELL))
        if self.fixed[a:b, max(0, cell - m):cell + m + 1].any():
            return min(room, 0.0)
        return room
