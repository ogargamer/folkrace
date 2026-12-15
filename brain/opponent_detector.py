"""
Opponent detector: finds another moving robot ahead from the 16 ToF zones and the car's own motion.

Built to hardly ever call a wall, pillar or sensor phantom an opponent, and then only for a moment, at the
price of missing some real ones. "Not detected" therefore never means "nobody there", and a robot standing still is not reported.

An object becomes an opponent only when it passes every test below:
  1. Both sensor pods, or several zones of one pod, see it at the same place, and no zone of either
     pod looks straight through that place. (The bridge tunnel gives a phantom that one pod sees
     while the other looks past it. One zone as proof works in Webots, but lets that phantom through.)
  2. It moved over the ground, along a steady path.
  3. Zones now look straight through the places where it was. Fixed things rarely pass this: a
     curved wall seems to slide along ahead of the car, but its old places stay solid.
  4. Its distance to the car changed, or it clearly stands out from the wall beside it (a rival that is
     as fast as us). A ceiling, the floor, or a wall the wheels are spinning against keep a constant
     distance and only look like they drive along with the car.
  5. There is open space on both sides of it. A wall always goes on at one side, so it fails even when
     the wheels slip and the measured speed is wrong.

It is marked `sure` once several frames in a row agree and it stands out from the wall. In the middle,
where the beams of both pods cross, being seen by both while it moves proves the same (`_crossed`), so a
robot driving close to a wall counts there too. On the sides only one pod sees it and the strict rule
stays.

From then on it is followed with looser rules (`_follow`): it may keep a constant distance and vanish for
a moment. It is dropped when it stops, when its old places stay solid or it no longer stands out from the wall beside it
(the track slid onto the wall), when zones see through it, or when it stays lost. While lost it is
reported where it should be by now, but not as `sure`.

Known walls (wall_strip.py): after about two laps the car knows how far the walls are at every place on the
lap, and where pillars stand. An object well in front of them, while the rest of the view fits them, stands
free: tests 4 and 5 count as passed for it, one zone is enough, and less movement proves it (OPP_FREE_*). It
must still move and leave free places behind (tests 2 and 3), so a wrong wall alone never makes an opponent.
A single zone at a constant distance is not enough for `sure`: that is how the tunnel phantom looks. While
the place on the lap is not known or uncertain, everything works as without known walls.

Overtaking should use `rival()` only.

Frame: +X right, +Y forward, yaw counter-clockwise (as PoseTracker). Parameters: OPP_* in planner_config.py.
"""

import math
from collections import deque
from dataclasses import dataclass, field
from typing import Any, Deque, Dict, List, Optional, Sequence, Tuple

import numpy as np

try:
    from . import planner_config as cfg
    from .tof_gap_scout import FRONT_TOF_SENSOR_RIG
    from .wall_strip import WallStrip
except ImportError:
    import planner_config as cfg
    from tof_gap_scout import FRONT_TOF_SENSOR_RIG
    from wall_strip import WallStrip

Pose = Tuple[float, float, float]
# x, y, open space on both sides, stands out from the wall beside it, seen by both pods, free of the known walls, one zone only
_Object = Tuple[float, float, bool, bool, bool, bool, bool]

_OX = np.array([r[1] for r in FRONT_TOF_SENSOR_RIG])
_OY = np.array([r[2] for r in FRONT_TOF_SENSOR_RIG])
_DX = np.array([math.cos(r[3]) for r in FRONT_TOF_SENSOR_RIG])
_DY = np.array([math.sin(r[3]) for r in FRONT_TOF_SENSOR_RIG])
_AHEAD = np.abs(np.degrees(np.arctan2(_DX, _DY))) <= cfg.OPP_MAX_ZONE_ANGLE_DEG
_AHEAD_IDX = np.flatnonzero(_AHEAD).tolist()
_RAYS = tuple(zip(_OX.tolist(), _OY.tolist(), _DX.tolist(), _DY.tolist(), np.arctan2(_DX, _DY).tolist()))
_AHEAD_IDX = tuple(_AHEAD_IDX)
_ZONE_STEP = 2.0 * math.sin(0.5 * (_RAYS[2][4] - _RAYS[1][4]))  # gap between two neighbouring zones, per metre of range
_SIDE_RAD = math.radians(cfg.OPP_SIDE_ANGLE_DEG)
_NO_RETURNS = np.zeros(16, dtype=np.float64)
_VIEW_RAD = max(abs(ray[4]) for ray in _RAYS)
_BY_BEARING = tuple(sorted(range(16), key=lambda k: _RAYS[k][4]))  # zones from left to right
_RANK = tuple(next(i for i, z in enumerate(_BY_BEARING) if z == k) for k in range(16))
_BIT_WEIGHTS = (1 << np.arange(16, dtype=np.int64))
_FY0 = _RAYS[0][1]


@dataclass
class Opponent:
    """A confirmed opponent, in the car's frame at the time the ToF frame was measured."""

    x: float              # m, + = right
    y: float              # m, + = ahead
    distance: float       # m from the front bumper line of the sensors
    bearing_rad: float    # + = right
    closing_mps: float    # + = the gap is shrinking
    speed_mps: float      # over the ground
    oncoming: bool        # moves against our heading; also a robot coming back out of a hairpin
    track_id: int
    age_s: float          # since first seen
    sure: bool = False    # seen now and beyond doubt; anything that may touch the opponent must wait for this
    followed: bool = False    # was sure before and is followed with looser rules since


@dataclass
class _Track:
    id: int
    pts: Deque[Tuple[float, float, float, float]]      # t, world x, world y, distance
    seen_through: Deque[int] = field(default_factory=deque)  # bit mask of zones per point
    alone: Deque[bool] = field(default_factory=deque)        # open space on both sides, per point
    stands_out: Deque[bool] = field(default_factory=deque)   # in front of the wall beside it, per point
    both: Deque[bool] = field(default_factory=deque)         # seen by both pods, per point
    free: Deque[bool] = field(default_factory=deque)         # well in front of the wall known from earlier laps, per point
    thin: Deque[bool] = field(default_factory=deque)         # seen by a single zone, per point
    t0: float = 0.0
    misses: int = 0
    passes: int = 0    # frames in a row that passed every test
    held: bool = False     # was sure once, followed with looser rules
    doubt_s: float = 0.0   # how long a followed track has looked wrong
    seen_t: float = 0.0    # last time some zone hit it
    vx: float = 0.0
    vy: float = 0.0
    rms: float = 1e9   # m, distance of the points from the straight line
    rate: float = 0.0  # m/s, change of the distance to us


class OpponentDetector:
    def __init__(self, enabled: bool = True):
        self.enabled = bool(enabled)
        self.opponents: List[Opponent] = []
        self.strip = WallStrip()
        self.reset()

    def reset(self) -> None:
        self._tracks: List[_Track] = []
        self._next_id = 1
        self._t = 0.0
        self.opponents = []
        self.strip.reset()
        self._yaw: Optional[float] = None  # IMU heading while the walls around the car are known
        self.last_input: Optional[tuple] = None

    # ------------------------------------------------------------------ per frame
    def update(
        self,
        ranges: Sequence[float],
        pose: Pose,
        v_est: float,
        dt: float,
        pitch_rad: float = 0.0,
        blocked: bool = False,
        place: Optional[Tuple[float, float, float, float]] = None,
    ) -> List[Opponent]:
        """Takes one ToF frame (16 ranges in m, <= 0 = offline) and the pose it was measured at.

        place: IMU yaw, place on the lap (m), its confidence and the lap length (0 = not learned) at that pose.
            Without it, or while it is uncertain, the detector works from the current view alone.
        blocked: own motion cannot be trusted now (recovery, reversing), so start over.
        """
        self._t += dt
        self.opponents = []
        self.last_input = (ranges, pose, v_est, dt, pitch_rad, blocked, place)  # for recorders
        if not self.enabled:
            return self.opponents
        self._yaw = None
        r_arr: Optional[np.ndarray] = None
        if place is not None and cfg.OPP_USE_WALL_STRIP:
            level = abs(pitch_rad) <= cfg.OPP_MAX_PITCH_RAD  # on slopes the returns are partly floor
            if level:
                r_arr = ranges if isinstance(ranges, np.ndarray) and ranges.dtype == np.float64 else np.asarray(ranges, dtype=np.float64)
            if self.strip.update(r_arr if level else _NO_RETURNS, pose, *place, usable=not blocked and v_est >= 0.0):
                self._yaw = place[0]
        if blocked or v_est < 0.0:
            self._tracks.clear()
            return self.opponents
        searching = v_est >= cfg.OPP_MIN_OWN_SPEED_MPS and abs(pitch_rad) <= cfg.OPP_MAX_PITCH_RAD
        held = [tr for tr in self._tracks if tr.held]
        if not searching:
            self._tracks = held
            if not held:
                return self.opponents

        c, s = math.cos(pose[2]), math.sin(pose[2])
        rr = ranges if isinstance(ranges, list) else (r_arr.tolist() if r_arr is not None else list(ranges))
        for tr in held:
            self._find_again(tr, rr, pose, c, s)
        self._associate(self._find_objects(rr) if searching else [], pose, c, s)
        if self._tracks:
            if r_arr is None:
                r_arr = ranges if isinstance(ranges, np.ndarray) and ranges.dtype == np.float64 else np.asarray(ranges, dtype=np.float64)
            self._check_old_places(r_arr, pose, c, s)
            for tr in self._tracks:
                if tr.held:
                    opp = self._follow(tr, rr, pose, c, s, dt)
                    tr.held = opp is not None  # a dropped track has to pass the strict tests again
                else:
                    opp = self._report(tr, tr.pts[-1][1], tr.pts[-1][2], pose, c, s) if self._judge(tr, c, s) else None
                    tr.passes = tr.passes + 1 if opp is not None else 0
                    enough = cfg.OPP_FREE_SURE_FRAMES if self._free(tr) else cfg.OPP_SURE_FRAMES
                    if tr.passes >= enough and not self._phantom_like(tr) and (tr.stands_out[-1] or self._crossed(tr)):
                        opp.sure = tr.held = True
                        tr.doubt_s, tr.seen_t = 0.0, self._t
                if opp is not None:
                    self.opponents.append(opp)
            if len(self.opponents) > 1:
                self.opponents.sort(key=lambda o: o.distance)
        return self.opponents

    def rival(self) -> Optional[Opponent]:
        """The robot to overtake: the nearest one that is `sure` and drives our way. None = act as if there
        were only walls; also for a robot that stands still."""
        return next((o for o in self.opponents if o.sure and not o.oncoming), None)  # sorted by distance

    def _room(self, x: float, y: float) -> Optional[float]:
        """How far this point stands in front of the wall known from earlier laps. None = not known."""
        return None if self._yaw is None else self.strip.room(x, y, self._yaw)

    # ------------------------------------------------------------------ test 1
    def _find_objects(self, rr: Sequence[float]) -> List[_Object]:
        """Groups near returns into objects.

        A return counts as the middle of its zone, so further away two neighbouring zones on the same robot
        are a whole zone step apart. Such a group must stand out from the wall.
        """
        min_r = cfg.OPP_MIN_RANGE_M
        max_r = cfg.OPP_MAX_RANGE_M
        rays = _RAYS
        pts = []
        for k in _AHEAD_IDX:
            d = rr[k]
            if min_r < d < max_r:
                x0, y0, dx, dy, _ = rays[k]
                pts.append((y0 + d * dy, x0 + d * dx, k, d))
        pts.sort()
        out: List[_Object] = []
        has_walls = self._yaw is not None
        fewest = cfg.OPP_FREE_MIN_ZONES if has_walls else 2
        in_front = self.strip._gap_list if has_walls else ()
        near_m = cfg.OPP_CLUSTER_RADIUS_M
        margin_m = cfg.OPP_CLUSTER_MARGIN_M
        depth_m = cfg.OPP_CLUSTER_DEPTH_M
        room_m = cfg.OPP_ROOM_M
        strip_max_r = cfg.STRIP_MAX_RANGE_M
        one_pod_min = cfg.OPP_ONE_POD_MIN_ZONES
        free_min_z = cfg.OPP_FREE_MIN_ZONES
        mhypot = math.hypot
        strip = self.strip

        while len(pts) >= fewest:
            cy, cx, _, d1 = pts[0]
            beside = _ZONE_STEP * d1 + margin_m
            has_l = has_r = False
            for _ in range(2):
                group = []
                wide = False
                has_l = has_r = False
                sx = sy = 0.0
                for p in pts:
                    gap = mhypot(p[1] - cx, p[0] - cy)
                    if gap < near_m:
                        group.append(p)
                        sx += p[1]
                        sy += p[0]
                        if p[2] < 8:
                            has_l = True
                        else:
                            has_r = True
                    elif gap < beside and abs(p[3] - d1) < depth_m:
                        group.append(p)
                        wide = True
                        sx += p[1]
                        sy += p[0]
                        if p[2] < 8:
                            has_l = True
                        else:
                            has_r = True
                if not group:
                    break
                inv_n = 1.0 / len(group)
                cx, cy = sx * inv_n, sy * inv_n
                if not (has_l and has_r):
                    break
                # Straight ahead both pods see it with up to six zones and the nearest return can be at its edge:
                # collect again around the middle, or it splits in two halves
            n_grp = len(group)
            both_pods = has_l and has_r
            if n_grp == 1:
                if fewest > 1:
                    pts.pop(0)
                    continue
                p0 = group[0]
                g0 = in_front[p0[2]]
                # For ranges within STRIP_MAX_RANGE_M, gap[z] is an upper bound on room() (nan => unknown/outside)
                if p0[3] < strip_max_r and not (g0 >= room_m):
                    pts.pop(0)
                    continue
            zones = [p[2] for p in group]
            non_free_ok = both_pods or (0 < one_pod_min <= n_grp)
            if non_free_ok:
                seen_past, alone = self._look_around(rr, cx, cy)
                if seen_past:
                    pts.pop(0)
                    continue
                free = False
                if has_walls and n_grp >= free_min_z and strip.explains(zones):
                    rm = self._room(cx, cy)
                    free = rm is not None and rm >= room_m
                stands = free or self._stands_out(rr, sorted(zones))
                if stands or not wide:  # a wall also fills zones side by side
                    out.append((cx, cy, alone, stands, both_pods, free, n_grp < 2))
                    if n_grp == 1:
                        pts.pop(0)
                    else:
                        gset = set(group)
                        pts = [p for p in pts if p not in gset]
                    continue
            elif has_walls and n_grp >= free_min_z and strip.explains(zones):
                rm = self._room(cx, cy)
                if rm is not None and rm >= room_m:
                    seen_past, alone = self._look_around(rr, cx, cy)
                    if not seen_past:
                        out.append((cx, cy, alone, True, both_pods, True, n_grp < 2))
                        if n_grp == 1:
                            pts.pop(0)
                        else:
                            gset = set(group)
                            pts = [p for p in pts if p not in gset]
                        continue
            pts.pop(0)
        return out

    @staticmethod
    def _look_around(rr: Sequence[float], cx: float, cy: float) -> Tuple[bool, bool]:
        """(some zone sees straight past this point, there is open space on both sides of it)"""
        fy = cy - _FY0
        see_past_m = cfg.OPP_SEE_PAST_M
        beam_core = cfg.OPP_BEAM_CORE
        side_rad = _SIDE_RAD
        bearing, past = math.atan2(cx, fy), math.hypot(cx, fy) + see_past_m
        open_left = open_right = False
        for d, (x0, y0, dx, dy, b) in zip(rr, _RAYS):
            rx = cx - x0
            ry = cy - y0
            along = rx * dx + ry * dy
            if d > along + see_past_m and along > 0.08:
                if abs(rx * dy - ry * dx) < beam_core * along:
                    return True, False
            if d > past and abs(b - bearing) < side_rad:
                if b < bearing:
                    open_left = True
                elif b > bearing:
                    open_right = True
        return False, open_left and open_right

    @staticmethod
    def _zones_through(r: np.ndarray, px: np.ndarray, py: np.ndarray) -> np.ndarray:
        """For each point: which zones see past it."""
        rx, ry = px[:, None] - _OX, py[:, None] - _OY
        along = rx * _DX + ry * _DY
        off = np.abs(rx * _DY - ry * _DX)
        in_beam = (along > 0.08) & (off < cfg.OPP_BEAM_CORE * along)
        return in_beam & (r > along + cfg.OPP_SEE_PAST_M)

    # ------------------------------------------------------------------ tracking
    def _associate(self, objects: List[_Object], pose: Pose, c: float, s: float) -> None:
        world = [(pose[0] + c * x - s * y, pose[1] + s * x + c * y, math.hypot(x, y), *seen) for x, y, *seen in objects]
        pairs = []
        for tr in self._tracks:  # returns of a followed object must not start a second track
            if tr.held:
                _, x, y, _ = tr.pts[-1]
                world = [w for w in world if math.hypot(w[0] - x, w[1] - y) > cfg.OPP_HOLD_GATE_M]
        for ti, tr in enumerate(self._tracks):
            if tr.held:
                continue
            t, x, y, _ = tr.pts[-1]
            ex, ey = x + tr.vx * (self._t - t), y + tr.vy * (self._t - t)
            for wi, (wx, wy, *_) in enumerate(world):
                d = math.hypot(wx - ex, wy - ey)
                if d < cfg.OPP_GATE_M:
                    pairs.append((d, ti, wi))
        used_t, used_w = set(), set()
        for d, ti, wi in sorted(pairs):
            if ti in used_t or wi in used_w:
                continue
            used_t.add(ti)
            used_w.add(wi)
            self._add_point(self._tracks[ti], world[wi])
        for ti, tr in enumerate(self._tracks):
            if ti not in used_t and not tr.held:
                tr.misses += 1
        self._tracks = [tr for tr in self._tracks if tr.misses <= cfg.OPP_MAX_MISSES]
        for wi, w in enumerate(world):
            if wi not in used_w and len(self._tracks) < cfg.OPP_MAX_TRACKS:
                tr = _Track(id=self._next_id, pts=deque(), t0=self._t)
                self._next_id += 1
                self._add_point(tr, w)
                self._tracks.append(tr)

    def _add_point(self, tr: _Track, w: Tuple[float, float, float, bool, bool, bool, bool, bool]) -> None:
        tr.misses = 0
        tr.pts.append((self._t, w[0], w[1], w[2]))
        tr.seen_through.append(0)
        tr.alone.append(w[3])
        tr.stands_out.append(w[4])
        tr.both.append(w[5])
        tr.free.append(w[6])
        tr.thin.append(w[7])
        while self._t - tr.pts[0][0] > cfg.OPP_WINDOW_S:
            tr.pts.popleft()
            tr.seen_through.popleft()
            tr.alone.popleft()
            tr.stands_out.popleft()
            tr.both.popleft()
            tr.free.popleft()
            tr.thin.popleft()
        if len(tr.pts) >= 4:
            tr.vx, tr.vy, tr.rms, tr.rate = self._fit(tr.pts)

    @staticmethod
    def _fit(pts: Sequence[Tuple[float, float, float, float]]) -> Tuple[float, float, float, float]:
        """Straight-line fit of the track: velocity, rms error, distance rate."""
        n = len(pts)
        t0, x0, y0, r0 = pts[0]
        st = sx = sy = sr = stt = stx = sty = strr = sxx = syy = 0.0
        for t, x, y, r in pts:  # plain floats: faster than numpy for so few points
            t, x, y, r = t - t0, x - x0, y - y0, r - r0
            st += t
            sx += x
            sy += y
            sr += r
            stt += t * t
            stx += t * x
            sty += t * y
            strr += t * r
            sxx += x * x
            syy += y * y
        tt = stt - st * st / n
        if tt < 1e-9:
            return 0.0, 0.0, 1e9, 0.0
        tx, ty, tr_ = stx - st * sx / n, sty - st * sy / n, strr - st * sr / n
        left_over = (sxx - sx * sx / n) + (syy - sy * sy / n) - (tx * tx + ty * ty) / tt
        return tx / tt, ty / tt, math.sqrt(max(0.0, left_over) / n), tr_ / tt

    # ------------------------------------------------------------------ test 3
    def _check_old_places(self, r: np.ndarray, pose: Pose, c: float, s: float) -> None:
        px_list = []
        py_list = []
        refs = []
        px0, py0 = pose[0], pose[1]
        for tr in self._tracks:
            pts = tr.pts
            n = len(pts) - 1
            if n <= 0:
                continue
            st = tr.seen_through
            for k in range(n):
                pt = pts[k]
                px_list.append(pt[1] - px0)
                py_list.append(pt[2] - py0)
                refs.append((st, k))
        if not refs:
            return
        wx = np.array(px_list, dtype=np.float64)
        wy = np.array(py_list, dtype=np.float64)
        through = self._zones_through(r, c * wx + s * wy, -s * wx + c * wy)
        bits = through @ _BIT_WEIGHTS
        for (st, k), b in zip(refs, bits.tolist()):
            if b:
                st[k] |= b

    # ------------------------------------------------------------------ tests 2-4
    def _judge(self, tr: _Track, c: float, s: float) -> bool:
        n = len(tr.pts)
        free = self._free(tr)
        points, seconds, metres = cfg.OPP_MIN_POINTS, cfg.OPP_MIN_TRACK_S, cfg.OPP_MIN_MOVED_M
        if free:
            points, seconds, metres = cfg.OPP_FREE_MIN_POINTS, cfg.OPP_FREE_MIN_TRACK_S, cfg.OPP_FREE_MIN_MOVED_M
        if n < points or tr.misses > 0 or self._t - tr.pts[0][0] < seconds:
            return False
        vx, vy, rms, rate = tr.vx, tr.vy, tr.rms, tr.rate
        speed = math.hypot(vx, vy)
        moved = math.hypot(tr.pts[-1][1] - tr.pts[0][1], tr.pts[-1][2] - tr.pts[0][2])
        if not cfg.OPP_MIN_SPEED_MPS <= speed <= cfg.OPP_MAX_SPEED_MPS or moved < metres or rms > cfg.OPP_MAX_FIT_ERR_M:
            return False
        v_fwd = -s * vx + c * vy
        if v_fwd < 0.0 and speed < cfg.OPP_MIN_ONCOMING_MPS:  # a fixed thing when our speed reads too low
            return False
        if not free and sum(tr.alone) < cfg.OPP_MIN_ALONE_FRAC * n:
            return False
        if abs(rate) < cfg.OPP_MIN_GAP_RATE_MPS and sum(tr.stands_out) < cfg.OPP_MIN_STANDS_FRAC * n:
            return False
        return self._old_places_clear(tr, cfg.OPP_MIN_LEFT_POINTS, cfg.OPP_MIN_CLEAR_FRAC) is True

    @staticmethod
    def _old_places_clear(tr: _Track, min_points: int, min_frac: float) -> Optional[bool]:
        """Zones see through the places it has left. None = it has not left enough places yet."""
        pts = tr.pts
        lx, ly = pts[-1][1], pts[-1][2]
        left_m2 = cfg.OPP_LEFT_M * cfg.OPP_LEFT_M
        min_z = cfg.OPP_MIN_ZONES_THROUGH
        n_left = 0
        clear = 0
        for pt, mask in zip(pts, tr.seen_through):
            dx = lx - pt[1]
            dy = ly - pt[2]
            if dx * dx + dy * dy > left_m2:
                n_left += 1
                if mask.bit_count() >= min_z:
                    clear += 1
        if n_left < min_points:
            return None
        return clear >= min_frac * n_left

    def _report(self, tr: _Track, wx: float, wy: float, pose: Pose, c: float, s: float) -> Opponent:
        wx, wy = wx - pose[0], wy - pose[1]
        x, y = c * wx + s * wy, -s * wx + c * wy
        return Opponent(
            x=x, y=y, distance=math.hypot(x, y - float(_OY[0])), bearing_rad=math.atan2(x, y), closing_mps=-tr.rate,
            speed_mps=math.hypot(tr.vx, tr.vy), oncoming=bool(-s * tr.vx + c * tr.vy < 0.0), track_id=tr.id,
            age_s=self._t - tr.t0, followed=tr.held,
        )

    # ------------------------------------------------------------------ following a sure opponent
    def _expected(self, tr: _Track) -> Tuple[float, float]:
        t, x, y, _ = tr.pts[-1]
        return x + tr.vx * (self._t - t), y + tr.vy * (self._t - t)

    def _find_again(self, tr: _Track, rr: List[float], pose: Pose, c: float, s: float) -> None:
        """Takes the returns around the place where the object should be now. One zone is enough."""
        ex, ey = self._expected(tr)
        wx, wy = ex - pose[0], ey - pose[1]
        x, y = c * wx + s * wy, -s * wx + c * wy
        gate = cfg.OPP_HOLD_GATE_M
        hits = []
        for k, (d, (x0, y0, dx, dy, _)) in enumerate(zip(rr, _RAYS)):
            if d > 0.0:
                px, py = x0 + d * dx, y0 + d * dy
                off = math.hypot(px - x, py - y)
                if off < gate:
                    hits.append((off, px, py, k))
        if not hits:
            return
        _, nx, ny, _ = min(hits)
        near = [h for h in hits if math.hypot(h[1] - nx, h[2] - ny) < cfg.OPP_HOLD_SIZE_M]
        px, py = sum(h[1] for h in near) / len(near), sum(h[2] for h in near) / len(near)
        tr.seen_t = self._t
        room = self._room(px, py)
        free = room is not None and room >= cfg.OPP_ROOM_M and self.strip.explains([h[3] for h in near])
        stands = free or self._stands_out(rr, [h[3] for h in near])
        both = len({h[3] < 8 for h in near}) == 2
        self._add_point(tr, (pose[0] + c * px - s * py, pose[1] + s * px + c * py, math.hypot(px, py), True, stands, both, free, False))

    @staticmethod
    def _stands_out(rr: Sequence[float], zones: List[int]) -> bool:
        """These zones end clearly in front of the straight line between the returns on either side of them.

        A wall, straight or bent around the car, lies on or behind that line. Straight ahead the object is at
        the edge of each pod's view, so there the neighbours are taken from both pods.
        """
        pod0 = []
        pod1 = []
        for k in zones:
            if k < 8:
                pod0.append(k)
            else:
                pod1.append(k)
        if pod0 and pod0[0] > 0 and pod0[-1] < 7 and OpponentDetector._in_front(rr, pod0, pod0[0] - 1, pod0[-1] + 1):
            return True
        if pod1 and pod1[0] > 8 and pod1[-1] < 15 and OpponentDetector._in_front(rr, pod1, pod1[0] - 1, pod1[-1] + 1):
            return True
        if pod0 and pod1:
            ranks = _RANK
            first = last = ranks[zones[0]]
            for k in zones[1:]:
                rk = ranks[k]
                if rk < first:
                    first = rk
                elif rk > last:
                    last = rk
            return first > 0 and last < 15 and OpponentDetector._in_front(rr, zones, _BY_BEARING[first - 1], _BY_BEARING[last + 1])
        return False

    @staticmethod
    def _in_front(rr: List[float], zones: List[int], a: int, b: int) -> bool:
        """Some of these zones end clearly in front of the line between the returns of zones a and b."""
        if rr[a] <= 0.0 or rr[b] <= 0.0:
            return False
        ax, ay = _RAYS[a][0] + rr[a] * _RAYS[a][2], _RAYS[a][1] + rr[a] * _RAYS[a][3]
        ex, ey = _RAYS[b][0] + rr[b] * _RAYS[b][2] - ax, _RAYS[b][1] + rr[b] * _RAYS[b][3] - ay
        for k in zones:
            x0, y0, dx, dy, _ = _RAYS[k]
            den = dx * ey - dy * ex
            if abs(den) > 1e-6 and ((ax - x0) * ey - (ay - y0) * ex) / den - rr[k] > cfg.OPP_HOLD_STAND_OUT_M:
                return True
        return False

    def _crossed(self, tr: _Track) -> bool:
        """Proof for the middle, where the beams of both pods cross: both see it, it moves right now and the
        places it left are free. So a robot close to a wall counts too, although it does not stand out."""
        return (
            sum(tr.both) >= cfg.OPP_MIN_BOTH_FRAC * len(tr.both) and tr.both[-1] and not self._stands_still(tr)
            and self._old_places_clear(tr, cfg.OPP_MIN_LEFT_POINTS, cfg.OPP_MIN_CLEAR_FRAC) is True
        )

    @staticmethod
    def _free(tr: _Track) -> bool:
        """It was well in front of the known walls for most of its track."""
        return sum(tr.free) >= cfg.OPP_MIN_FREE_FRAC * len(tr.free)

    @staticmethod
    def _phantom_like(tr: _Track) -> bool:
        """Mostly a single zone, at a distance that hardly changes: so does the phantom in the bridge tunnel."""
        return abs(tr.rate) < cfg.OPP_THIN_GAP_RATE_MPS and sum(tr.thin) > cfg.OPP_MAX_THIN_FRAC * len(tr.thin)

    def _stands_still(self, tr: _Track) -> bool:
        """Hardly moved lately. Shows within a few frames that the track jumped onto a wall corner, which
        also stands out; the fit over the whole track still has the speed of the robot in it."""
        recent = [p for p in tr.pts if self._t - p[0] <= cfg.OPP_HOLD_RECENT_S]
        if len(recent) < 4:
            return False
        vx, vy, _, _ = self._fit(recent)
        return math.hypot(vx, vy) < cfg.OPP_HOLD_MIN_SPEED_MPS

    def _follow(self, tr: _Track, rr: List[float], pose: Pose, c: float, s: float, dt: float) -> Optional[Opponent]:
        """Keeps reporting an object that was sure once, until it is lost or stops looking like a robot."""
        ex, ey = self._expected(tr)
        opp = self._report(tr, ex, ey, pose, c, s)
        if self._t - tr.seen_t > cfg.OPP_HOLD_LOST_S or abs(opp.bearing_rad) > _VIEW_RAD:
            return None
        seen = tr.seen_t == self._t
        doubt = (
            not cfg.OPP_HOLD_MIN_SPEED_MPS <= opp.speed_mps <= cfg.OPP_MAX_SPEED_MPS
            or self._old_places_clear(tr, cfg.OPP_MIN_LEFT_POINTS, cfg.OPP_HOLD_CLEAR_FRAC) is False
            or self._stands_still(tr)
            or not (tr.stands_out[-1] or self._crossed(tr))
            or self._look_around(rr, opp.x, opp.y)[0]
        )
        tr.doubt_s = tr.doubt_s + dt if doubt else max(0.0, tr.doubt_s - dt)
        if tr.doubt_s > cfg.OPP_HOLD_DOUBT_S:
            return None
        opp.sure = seen and tr.doubt_s == 0.0 and tr.rms <= cfg.OPP_HOLD_MAX_FIT_ERR_M
        return opp

    def get_telemetry(self) -> List[Dict[str, Any]]:
        return [
            {"x": round(o.x, 3), "y": round(o.y, 3), "dist": round(o.distance, 3), "closing": round(o.closing_mps, 2),
             "speed": round(o.speed_mps, 2), "oncoming": o.oncoming, "id": o.track_id, "age": round(o.age_s, 2),
             "sure": o.sure, "followed": o.followed}
            for o in self.opponents
        ]
