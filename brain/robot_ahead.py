"""
Robots ahead: what drives on is no wall.

MovingThingTest: before the car reverses from something close ahead, it asks whether that thing moves. The place where
it stands now is looked up in the ToF frames of a moment ago. If zones saw through that place then, or something stood
in front of it, the thing has moved, so braking is enough: it will be gone in a moment. A wall was already there.
Only good for the nearest thing straight ahead; for single zones elsewhere it often takes walls for robots.

LapRobot: needs a known track (known_track.py). Follows the nearest thing ahead that the map does not explain, in lap
coordinates (way along the lap, metres left of the middle), so it goes on round a bend when out of sight for a moment.
Its speed lets the planner check the racing line against where the robot will be, not where it is.

Frame: +X right, +Y forward, yaw counter-clockwise (as PoseTracker). Parameters: MOVING_* and LAP_ROBOT_* in
planner_config.py.
"""

import math
from collections import deque
from typing import Deque, List, Optional, Sequence, Tuple

import numpy as np

try:
    from . import planner_config as cfg
    from .known_track import KnownTrack
    from .tof_gap_scout import FRONT_TOF_SENSOR_RIG
except ImportError:
    import planner_config as cfg
    from known_track import KnownTrack
    from tof_gap_scout import FRONT_TOF_SENSOR_RIG

Pose = Tuple[float, float, float]
# Per zone: sensor x, y, beam direction x, y and bearing (0 = ahead, + = right)
_ZONES = [(r[1], r[2], math.cos(r[3]), math.sin(r[3]), math.atan2(math.cos(r[3]), math.sin(r[3]))) for r in FRONT_TOF_SENSOR_RIG]
_SENSOR_Y = _ZONES[0][1]


class MovingThingTest:
    def __init__(self) -> None:
        self._frames: Deque[Tuple[Pose, List[float]]] = deque(maxlen=max(cfg.MOVING_LOOK_BACK) + 1)
        self.max_brake_s = cfg.MOVING_MAX_BRAKE_S
        self.reset()

    def reset(self) -> None:
        self._frames.clear()
        self._moves_s = 0.0   # the last proof holds this much longer
        self._braked_s = 0.0  # how long reversing has been put off lately

    def update(self, ranges: Sequence[float], pose: Pose, dt: float) -> None:
        """One ToF frame (0 = no return) and the pose it was measured at."""
        if self._frames and math.hypot(pose[0] - self._frames[-1][0][0], pose[1] - self._frames[-1][0][1]) > 0.2:
            self._frames.clear()  # the odometry was set to zero
        self._frames.append((pose, list(ranges)))
        self._moves_s = max(0.0, self._moves_s - dt)
        self._braked_s = max(0.0, self._braked_s - cfg.MOVING_FORGET * dt)
        if len(self._frames) == self._frames.maxlen and self._has_moved():
            self._moves_s = cfg.MOVING_HOLD_S

    def _has_moved(self) -> bool:
        (px, py, yaw), ranges = self._frames[-1]
        spot = None
        for (x0, y0, dx, dy, _), r in zip(_ZONES, ranges):
            if cfg.MOVING_MIN_RANGE_M < r < cfg.MOVING_MAX_RANGE_M:
                x, y = x0 + r * dx, y0 + r * dy
                if abs(x) < cfg.MOVING_HALF_WIDTH_M and (spot is None or y < spot[1]):
                    spot = x, y
        if spot is None:
            return False
        c, s = math.cos(yaw), math.sin(yaw)
        wx, wy = px + c * spot[0] - s * spot[1], py + s * spot[0] + c * spot[1]
        votes = 0
        for back in cfg.MOVING_LOOK_BACK:
            (qx, qy, qyaw), old = self._frames[-1 - back]
            c, s = math.cos(qyaw), math.sin(qyaw)
            x, y = c * (wx - qx) + s * (wy - qy), -s * (wx - qx) + c * (wy - qy) - _SENSOR_Y
            bearing, dist = math.atan2(x, y), math.hypot(x, y)
            seen = [r for (*_, b), r in zip(_ZONES, old) if abs(b - bearing) < cfg.MOVING_ZONE_RAD and r > cfg.MOVING_MIN_RANGE_M]
            votes += bool(seen) and abs(dist - min(seen)) > cfg.MOVING_MIN_CHANGE_M
        return votes >= cfg.MOVING_MIN_VOTES

    def brake_instead(self, front_m: float, dt: float) -> bool:
        """Call when the car is about to reverse. True = brake only. Not for longer than max_brake_s."""
        if self._moves_s <= 0.0 or front_m >= cfg.MOVING_NEAR_M:
            return False
        self._braked_s += dt
        return self._braked_s <= self.max_brake_s


class LapRobot:
    def __init__(self) -> None:
        self._map: Optional[KnownTrack] = None
        self.reset()

    def reset(self) -> None:
        self.found = False
        self.way = 0.0     # along the lap, m
        self.side = 0.0    # left of the middle, m
        self.speed = 0.0   # along the lap, m/s
        self.gap = 0.0     # way ahead of the car, m
        self.unseen_s = 0.0

    def _read_map(self, track: KnownTrack) -> None:
        along = np.roll(track.mid, -1, axis=0) - np.roll(track.mid, 1, axis=0)
        self._along = along / np.hypot(along[:, 0], along[:, 1])[:, None]
        self._left = np.stack([-self._along[:, 1], self._along[:, 0]], 1)
        self._room_l = ((track.left - track.mid) * self._left).sum(1)
        self._room_r = ((track.right - track.mid) * self._left).sum(1)  # negative
        for x, y, rad in track.pillars:  # between a pillar and the nearer wall there is no robot
            i = int(np.argmin(np.hypot(track.mid[:, 0] - x, track.mid[:, 1] - y)))
            d = float((np.array([x, y]) - track.mid[i]) @ self._left[i])
            near = np.arange(i - cfg.LAP_ROBOT_PILLAR_PLACES, i + cfg.LAP_ROBOT_PILLAR_PLACES + 1) % track.n
            if self._room_l[i] - d > d - self._room_r[i]:
                self._room_r[near] = np.maximum(self._room_r[near], d + rad + 0.02)
            else:
                self._room_l[near] = np.minimum(self._room_l[near], d - rad - 0.02)
        self._map = track

    def _on_lap(self, track: KnownTrack, p: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Way ahead of the car's nearest place, metres left of the middle and place, for points on the map [m, 2]."""
        near = np.arange(track.place - cfg.LAP_ROBOT_PLACES_BEHIND, track.place + cfg.KNOWN_PLACES_AHEAD) % track.n
        v = p[:, None] - track.mid[near]
        k = (v * v).sum(-1).argmin(1)
        v, i = v[np.arange(len(p)), k], near[k]
        return (k - cfg.LAP_ROBOT_PLACES_BEHIND) * track.step_m + (v * self._along[i]).sum(1), (v * self._left[i]).sum(1), i

    def update(self, track: Optional[KnownTrack], v_est: float, dt: float) -> None:
        """Once per ToF frame, after KnownTrack.update()."""
        if track is None or not track.good:
            self.found = False
            return
        if self._map is not track:
            self._read_map(track)
        x, y, yaw, _ = track.state
        own = float(self._on_lap(track, np.array([[x, y]]))[0][0])
        base, lap = track.place * track.step_m + own, track.n * track.step_m
        if self.found:
            self.way += self.speed * dt
            self.unseen_s += dt
        seen = self._look(track, x, y, yaw, own)
        if seen is not None:
            at = base + seen[0]
            off = (at - self.way + 0.5 * lap) % lap - 0.5 * lap
            if self.found and abs(off) < cfg.LAP_ROBOT_GATE_M:
                self.way += cfg.LAP_ROBOT_GAIN_WAY * off
                self.side += cfg.LAP_ROBOT_GAIN_SIDE * (seen[1] - self.side)
                self.speed = min(cfg.LAP_ROBOT_MAX_MPS, max(-1.0, self.speed + cfg.LAP_ROBOT_GAIN_SPEED * off / dt))
                self.unseen_s = 0.0
            elif not self.found or self.unseen_s > 0.2 or off < 0.0:  # a new one, or one nearer than the last
                self.way, self.side, self.speed = at, seen[1], cfg.LAP_ROBOT_FIRST_SPEED * v_est
                self.found, self.unseen_s = True, 0.0
        if self.found:
            gap = self.gap = (self.way - base + 0.5 * lap) % lap - 0.5 * lap
            self.found = self.unseen_s <= cfg.LAP_ROBOT_LOST_S and -cfg.LAP_ROBOT_BEHIND_M <= gap <= cfg.KNOWN_MAX_UNKNOWN_M

    def _look(self, track: KnownTrack, x: float, y: float, yaw: float, own: float) -> Optional[Tuple[float, float]]:
        """The nearest thing between the walls that is not on the map: way ahead of the car, metres left of the middle."""
        px, py = (q[1::3] for q in track.unknown())  # the middle ray of each zone
        if not len(px):
            return None
        c, s = math.cos(yaw), math.sin(yaw)
        way, side, i = self._on_lap(track, np.stack([x + c * px - s * py, y + s * px + c * py], 1))
        ok = (side > self._room_r[i] + cfg.LAP_ROBOT_WALL_M) & (side < self._room_l[i] - cfg.LAP_ROBOT_WALL_M)
        if not ok.any():
            return None
        way, side = way[ok] - own, side[ok]
        one = way < way.min() + cfg.LAP_ROBOT_SIZE_M
        ahead = float(way[one].mean()) + 0.05  # what is seen is its back
        return (ahead, 0.5 * float(side[one].min() + side[one].max())) if ahead > -cfg.LAP_ROBOT_BEHIND_M else None

    def velocity(self) -> Tuple[float, float]:
        """How it moves over the ground in the car's frame (right, ahead), rather too slow than too fast. 0 = unknown."""
        if not self.found or self.unseen_s >= cfg.LAP_ROBOT_TRUST_S:
            return 0.0, 0.0
        v = max(0.0, cfg.LAP_ROBOT_SPEED_SCALE * self.speed - cfg.LAP_ROBOT_SPEED_LESS)
        tx, ty = self._along[int(round(self.way / self._map.step_m)) % self._map.n] * v
        c, s = math.cos(self._map.state[2]), math.sin(self._map.state[2])
        return float(c * tx + s * ty), float(-s * tx + c * ty)
