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
from typing import Dict, List, Optional, Sequence, Tuple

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

Pose = Tuple[float, float, float]


def _wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def guide_params(genes: Dict[str, float]) -> np.ndarray:
    """How the line guides the planner, in the order of GuideParam in cpp/curvilinear_sl_mpc.cpp."""
    names = ("SPEED_LEAD_S", "SPEED_TAU_S", "LAT_ACCEL", "WHEELBASE_M", "UNDERSTEER", "COSTMAP_M", "CTE_GAIN",
             "HEADING_GAIN", "MARGIN_M", "BLOCKED_SPEED", "GRIP")
    return np.array([float(genes.get(f"line_{n.lower()}", getattr(cfg, f"LINE_{n}"))) for n in names])


def line_params(genes: Dict[str, float]) -> np.ndarray:
    """How the line is followed, in the order of LineParam in cpp/curvilinear_sl_mpc.cpp, then the speed scale."""
    names = ("CONVERGE_M", "CONVERGE_S", "STEER_LEAD_S", "SPEED_LEAD_S", "SPEED_TAU_S", "LAT_ACCEL", "WHEELBASE_M",
             "UNDERSTEER", "COSTMAP_M", "CLEAR_M", "SPEED_SCALE")
    return np.array([float(genes.get(f"line_{n.lower()}", getattr(cfg, f"LINE_{n}"))) for n in names])


class KnownTrack:
    def __init__(self, path: str, position: str = "matched"):
        """position: "matched" = found with the sensors, "true" = `true_pose` is set from outside (Webots only)."""
        with open(path, encoding="utf-8") as f:
            d = json.load(f)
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
        x, y, yaw, _ = self.state
        m = len(self.line)
        near = np.arange(self.i_line - 10, self.i_line + 25) % m
        d = np.hypot(self.line[near, 0] - x, self.line[near, 1] - y)
        k = int(np.argmin(d))
        if d[k] > cfg.KNOWN_LINE_MAX_OFF_M:
            self.i_line = self._line_near_place()
            return None
        self.i_line = int(near[k])
        pts = self.line[np.arange(self.i_line - 1, self.i_line + cfg.KNOWN_LINE_POINTS) % m]
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = pts[:, 0] - x, pts[:, 1] - y
        lx, ly = c * dx + s * dy, -s * dx + c * dy
        if abs(math.atan2(-(lx[2] - lx[1]), ly[2] - ly[1])) > cfg.KNOWN_LINE_MAX_TURN_RAD:
            return None
        return lx.copy(), ly.copy(), pts[:, 2].copy(), pts[:, 3].copy()

    def heading_error(self) -> Optional[float]:
        """Signed yaw error (rad) relative to the map's forward direction at `self.place`, or None when not locked."""
        if not self.good:
            return None
        return _wrap(float(self.state[2]) - float(self.heading[self.place]))

    def unknown(self) -> Tuple[np.ndarray, np.ndarray]:
        """Where something stands that is not on the map (x, y in the ToF frame's pose): other robots, moved things.
        Seen two frames in a row, as single returns can jump."""
        b = self._short_before
        z = np.flatnonzero(self._short & (b | np.roll(b, 1) | np.roll(b, -1)))
        a = (_ANGLE[z, None] + _RAYS).ravel()
        r = np.repeat(self._r[z], len(_RAYS))
        return np.repeat(_OX[z], len(_RAYS)) + r * np.cos(a), np.repeat(_OY[z], len(_RAYS)) + r * np.sin(a)

    # ------------------------------------------------------------------ map
    def _nearest_place(self, x: float, y: float, around: int, reach: int) -> int:
        near = np.arange(around - reach, around + reach + 1) % self.n
        return int(near[np.argmin((self.mid[near, 0] - x) ** 2 + (self.mid[near, 1] - y) ** 2)])

    def _line_near_place(self) -> int:
        gap = np.abs(self.line[:, 4] - self.place)
        return int(np.argmin(np.minimum(gap, self.n - gap)))

    def _view(self, poses: np.ndarray, place: int, rays: np.ndarray,
              motion: Optional[np.ndarray] = None) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """What each zone would see from each pose (m, 4: x, y, yaw[, -]): range, and per zone the direction of the
        seen surface (nx, ny). Every zone returns the nearest thing on any of its rays."""
        align = np.cos(poses[:, 2] - self.heading[place])
        if float(align.min()) >= 0.35:
            behind, ahead = cfg.KNOWN_PLACES_BEHIND, cfg.KNOWN_PLACES_AHEAD
        elif float(align.max()) <= -0.35:
            behind, ahead = cfg.KNOWN_PLACES_AHEAD, cfg.KNOWN_PLACES_BEHIND
        else:
            half = (cfg.KNOWN_PLACES_AHEAD + cfg.KNOWN_PLACES_BEHIND) // 2
            behind, ahead = half, half
        near = np.arange(place - behind, place + ahead + 1) % self.n
        ends = np.stack([self.left[near], self.right[near]])
        a = ends[:, :-1].reshape(-1, 2)
        e = (ends[:, 1:] - ends[:, :-1]).reshape(-1, 2)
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
        ax, ay = a[:, 0] - px, a[:, 1] - py
        den = ux * e[:, 1] - uy * e[:, 0]
        den = np.where(np.abs(den) < 1e-9, 1e-9, den)
        t = (ax * e[:, 1] - ay * e[:, 0]) / den
        u = (ax * uy - ay * ux) / den
        t = np.where((t > 0.0) & (u >= -0.02) & (u <= 1.02), t, _FAR)
        k = t.argmin(axis=-1)
        best = np.take_along_axis(t, k[..., None], -1)[..., 0]
        nx, ny = e[k, 1], -e[k, 0]
        for x, y, rad in self.pillars:
            if np.min(np.hypot(self.mid[near, 0] - x, self.mid[near, 1] - y)) > 0.7:
                continue
            bx, by = x - px[..., 0], y - py[..., 0]
            along = bx * ux[..., 0] + by * uy[..., 0]
            side2 = bx * bx + by * by - along * along
            tp = np.where((side2 < rad * rad) & (along > 0.0), along - np.sqrt(np.maximum(0.0, rad * rad - side2)), _FAR)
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
        x, y, yaw, scale = self.state
        mid = yaw + 0.5 * turn
        fx, fy = -math.sin(mid), math.cos(mid)
        d = dist * scale
        self.state[:] = x + d * fx, y + d * fy, _wrap(yaw + turn), scale
        f = np.eye(4)
        f[0, 2], f[1, 2], f[0, 3], f[1, 3] = -d * fy, d * fx, dist * fx, dist * fy
        self.cov = f @ self.cov @ f.T
        along, side = cfg.KNOWN_DRIFT_ALONG * abs(dist), cfg.KNOWN_DRIFT_SIDE * abs(dist)
        self.cov[0, 0] += (along * fx) ** 2 + (side * fy) ** 2 + 1e-7
        self.cov[1, 1] += (along * fy) ** 2 + (side * fx) ** 2 + 1e-7
        self.cov[0, 1] += (along ** 2 - side ** 2) * fx * fy
        self.cov[1, 0] = self.cov[0, 1]
        self.cov[2, 2] += (cfg.KNOWN_DRIFT_YAW * (abs(turn) + 0.002)) ** 2
        self.cov[3, 3] += 1e-8

    def _compare(self, r: np.ndarray, motion: Optional[np.ndarray]) -> Tuple[np.ndarray, ...]:
        see, n, u = (q[0] for q in self._view(self.state[None, :], self.place, _RAYS, motion))
        self._short_before, self._r = self._short, r
        self._short = (r > 0.0) & (r < cfg.KNOWN_MAX_UNKNOWN_M) & (see - r > cfg.KNOWN_GATE * self._spread(r))
        return see, n, u

    def _correct(self, r: np.ndarray, motion: Optional[np.ndarray], level: bool) -> None:
        see, n, u = self._compare(r, motion)
        use = (r > cfg.OPP_MIN_RANGE_M) & (r < cfg.KNOWN_MAX_RANGE_M) & (see < _FAR)
        err = r - see
        s = self._spread(np.minimum(r, see))
        # a longer view than the map allows is always a misfit, except over the walls of a ramp; a shorter one may
        # be another robot
        facing_fwd = math.cos(float(self.state[2]) - float(self.heading[self.place])) >= 0.0
        level_ahead = self.level_view[self.place] if facing_fwd else self.level_view_rev[self.place]
        wrong_far = level_ahead & (see < cfg.KNOWN_MAX_RANGE_M) & (err > cfg.KNOWN_GATE * s) & (r > cfg.OPP_MIN_RANGE_M)
        fits = use & (np.abs(err) < cfg.KNOWN_GATE * s)
        other = use & ~fits & (err < 0.0)
        votes = fits.sum() + wrong_far.sum() + cfg.KNOWN_SHORT_VOTE * other.sum()
        if votes >= 3.0 and level:
            self.fit += cfg.KNOWN_FIT_RATE * (fits.sum() / votes - self.fit)
        if not fits.any():
            return
        # range = n.(wall - sensor) / n.u, so it changes by -n/(n.u) with the sensor and turns with the arm u*r
        sx, sy = u[:, 0] * see, u[:, 1] * see
        c, sn = math.cos(self.state[2]), math.sin(self.state[2])
        rx, ry = c * _OX - sn * _OY + sx, sn * _OX + c * _OY + sy
        h = np.stack([-n[:, 0], -n[:, 1], n[:, 0] * ry - n[:, 1] * rx, np.zeros(16)], 1)[fits]
        steep = np.hypot(n[:, 0], n[:, 1])[fits]          # 1 = the wall faces the zone
        var = (s[fits] * np.minimum(steep, 6.0) * (1.0 if level else 3.0)) ** 2 * cfg.KNOWN_SAME_ERROR_FRAMES
        e = err[fits]
        pht = self.cov @ h.T
        gain = np.linalg.solve(h @ pht + np.diag(var), pht.T).T
        self.state += gain @ e
        self.state[2] = _wrap(self.state[2])
        lo, hi = cfg.KNOWN_SCALE_LIMITS
        self.state[3] = min(hi, max(lo, self.state[3]))
        self.cov = self.cov - gain @ pht.T
        self.cov = 0.5 * (self.cov + self.cov.T)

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
