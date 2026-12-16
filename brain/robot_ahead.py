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
    from .opponent_detector import OpponentDetector
    from .tof_gap_scout import FRONT_TOF_SENSOR_RIG
except ImportError:
    import planner_config as cfg
    from known_track import KnownTrack
    from opponent_detector import OpponentDetector
    from tof_gap_scout import FRONT_TOF_SENSOR_RIG

Pose = Tuple[float, float, float]
# Per zone: sensor x, y, beam direction x, y and bearing (0 = ahead, + = right)
_ZONES = tuple((r[1], r[2], math.cos(r[3]), math.sin(r[3]), math.atan2(math.cos(r[3]), math.sin(r[3]))) for r in FRONT_TOF_SENSOR_RIG)
_SENSOR_Y = _ZONES[0][1]
_MOVING_MIN_DY = 0.85  # straight-ahead zones only (|bearing| <= ~28 deg); covers |x| < 0.16m without side-wall corners
_MOVING_MAX_BEARING_RAD = math.radians(45.0)  # look-back FOV guard so out-of-view spots never mismatch
_MOVING_CONFIRM_FRAMES = 3  # consecutive positive frames required so brief wall/floor blips never latch

# Confirmation gates for LapRobot: prevent 1-frame blips, wall grazes, and stationary corners from latching
_LAP_CONFIRM_HITS = 5
_LAP_CONFIRM_MIN_S = 0.06
_LAP_CONFIRM_MIN_MOVED_M = 0.04
_LAP_CONFIRM_MIN_SPEED_MPS = 0.35
_LAP_CONFIRM_MAX_RMS_M = 0.06
_LAP_CAND_LOST_S = 0.12
_LAP_CAND_STEP_MARGIN_M = 0.12


class MovingThingTest:
    def __init__(self) -> None:
        self._frames: Deque[Tuple[Pose, Tuple[float, ...]]] = deque(maxlen=max(cfg.MOVING_LOOK_BACK) + 1)
        self.max_brake_s = cfg.MOVING_MAX_BRAKE_S
        self.reset()

    def reset(self) -> None:
        self._frames.clear()
        self._moves_s = 0.0   # the last proof holds this much longer
        self._braked_s = 0.0  # how long reversing has been put off lately
        self._confirm_streak = 0

    def update(
        self,
        ranges: Sequence[float],
        pose: Pose,
        dt: float,
        known_track: Optional[KnownTrack] = None,
        pitch_rad: float = 0.0,
    ) -> None:
        """One ToF frame (0 = no return) and the pose it was measured at.
        When a localized KnownTrack is provided, wall-explained rays are masked out before selecting the nearest spot.
        Steep slopes (|pitch_rad| > OPP_MAX_PITCH_RAD) are skipped because ramp/bridge returns are not flat walls."""
        frames = self._frames
        if frames:
            lp = frames[-1][0]
            dx = pose[0] - lp[0]
            dy = pose[1] - lp[1]
            if dx * dx + dy * dy > 0.04:
                frames.clear()  # the odometry was set to zero
        frames.append((pose, tuple(ranges)))
        ms = self._moves_s - dt
        self._moves_s = ms if ms > 0.0 else 0.0
        bs = self._braked_s - cfg.MOVING_FORGET * dt
        self._braked_s = bs if bs > 0.0 else 0.0
        if abs(pitch_rad) > cfg.OPP_MAX_PITCH_RAD:
            self._confirm_streak = 0
            return
        zone_mask = known_track.off_map_zone_mask() if (known_track is not None and known_track.good) else None
        if len(frames) == frames.maxlen and self._has_moved(zone_mask):
            self._confirm_streak += 1
            if self._confirm_streak >= _MOVING_CONFIRM_FRAMES:
                self._moves_s = cfg.MOVING_HOLD_S
        else:
            self._confirm_streak = 0

    def _has_moved(self, zone_mask: Optional[int] = None) -> bool:
        frames = self._frames
        (px, py, yaw), ranges = frames[-1]
        min_r = cfg.MOVING_MIN_RANGE_M
        max_r = cfg.MOVING_MAX_RANGE_M
        half_w = cfg.MOVING_HALF_WIDTH_M
        zones = _ZONES
        spot_x = 0.0
        spot_y = 1e9
        found_spot = False
        for z, ((x0, y0, dx, dy, _), r) in enumerate(zip(zones, ranges)):
            if dy < _MOVING_MIN_DY:
                continue
            if zone_mask is not None and not (zone_mask & (1 << z)):
                continue
            if min_r < r < max_r:
                x = x0 + r * dx
                if -half_w < x < half_w:
                    y = y0 + r * dy
                    if y < spot_y:
                        spot_x = x
                        spot_y = y
                        found_spot = True
        if not found_spot:
            return False
        c, s = math.cos(yaw), math.sin(yaw)
        wx = px + c * spot_x - s * spot_y
        wy = py + s * spot_x + c * spot_y
        votes = 0
        zone_rad = cfg.MOVING_ZONE_RAD
        min_chg = cfg.MOVING_MIN_CHANGE_M
        min_votes = cfg.MOVING_MIN_VOTES
        sensor_y = _SENSOR_Y
        for back in cfg.MOVING_LOOK_BACK:
            (qx, qy, qyaw), old = frames[-1 - back]
            cq, sq = math.cos(qyaw), math.sin(qyaw)
            ddx = wx - qx
            ddy = wy - qy
            vx = cq * ddx + sq * ddy
            vy = -sq * ddx + cq * ddy
            if vy <= sensor_y:
                continue
            if abs(math.atan2(vx, vy - sensor_y)) > _MOVING_MAX_BEARING_RAD:
                continue
            best_ang = zone_rad
            best_diff = 0.0
            matched = False
            for (zx0, zy0, zdx, zdy, _), rz in zip(zones, old):
                if rz <= min_r:
                    continue
                rx = vx - zx0
                ry = vy - zy0
                along = rx * zdx + ry * zdy
                if along <= 0.0:
                    continue
                ang_err = math.atan2(abs(rx * zdy - ry * zdx), along)
                if ang_err < best_ang:
                    best_ang = ang_err
                    best_diff = abs(along - rz)
                    matched = True
            if matched and best_diff > min_chg:
                votes += 1
                if votes >= min_votes:
                    return True
        return False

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
        self._t = 0.0
        self._cand: List[Tuple[float, float, float, float]] = []  # (t, unwrapped way_m, wx, wy)
        self._cand_way = 0.0
        self._cand_side = 0.0
        self._cand_unseen_s = 0.0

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
        # Precompute tiled contiguous arrays for zero-copy, modulo-free projection
        self._mid_x = np.concatenate([track.mid[:, 0], track.mid[:, 0]])
        self._mid_y = np.concatenate([track.mid[:, 1], track.mid[:, 1]])
        self._along_x = np.concatenate([self._along[:, 0], self._along[:, 0]])
        self._along_y = np.concatenate([self._along[:, 1], self._along[:, 1]])
        self._left_x = np.concatenate([self._left[:, 0], self._left[:, 0]])
        self._left_y = np.concatenate([self._left[:, 1], self._left[:, 1]])
        self._mid_x_list = track.mid[:, 0].tolist()
        self._mid_y_list = track.mid[:, 1].tolist()
        self._along_x_list = self._along[:, 0].tolist()
        self._along_y_list = self._along[:, 1].tolist()
        self._map = track

    def _on_lap(self, track: KnownTrack, p: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Way ahead of the car's nearest place, metres left of the middle and place, for points on the map [m, 2]."""
        n = track.n
        behind = cfg.LAP_ROBOT_PLACES_BEHIND
        s0 = (track.place - behind) % n
        s1 = s0 + behind + cfg.KNOWN_PLACES_AHEAD
        dx = p[:, 0:1] - self._mid_x[s0:s1]
        dy = p[:, 1:2] - self._mid_y[s0:s1]
        k = (dx * dx + dy * dy).argmin(axis=1)
        idx = np.arange(len(p), dtype=np.intp)
        vx = dx[idx, k]
        vy = dy[idx, k]
        gi = s0 + k
        way = (k - behind) * track.step_m + vx * self._along_x[gi] + vy * self._along_y[gi]
        side = vx * self._left_x[gi] + vy * self._left_y[gi]
        return way, side, gi % n

    def _fit_candidate(self) -> Optional[Tuple[float, float]]:
        """Linear fit over candidate (t, unwrapped_way, wx, wy): returns (speed_mps, rms_m), or None if not enough span."""
        pts = self._cand
        n = len(pts)
        if n < _LAP_CONFIRM_HITS:
            return None
        t0, w0, _, _ = pts[0]
        span = pts[-1][0] - t0
        if span < _LAP_CONFIRM_MIN_S:
            return None
        st = sw = stt = stw = sww = 0.0
        for t, w, _, _ in pts:
            dt_i = t - t0
            dw_i = w - w0
            st += dt_i
            sw += dw_i
            stt += dt_i * dt_i
            stw += dt_i * dw_i
            sww += dw_i * dw_i
        tt = stt - st * st / n
        if tt < 1e-9:
            return None
        tw = stw - st * sw / n
        speed = tw / tt
        resid = max(0.0, (sww - sw * sw / n) - tw * tw / tt)
        return speed, math.sqrt(resid / n)

    def _update_candidate(self, at: float, side: float, wx: float, wy: float, lap: float, dt: float) -> Optional[Tuple[float, float, float]]:
        """Accumulates a tentative track and returns (way, side, speed) once smooth forward motion is confirmed."""
        cand = self._cand
        if cand:
            step_off = (at - self._cand_way + 0.5 * lap) % lap - 0.5 * lap
            max_step = min(cfg.LAP_ROBOT_GATE_M, _LAP_CAND_STEP_MARGIN_M + cfg.LAP_ROBOT_MAX_MPS * max(dt, self._cand_unseen_s))
            if abs(step_off) <= max_step:
                unwrapped = cand[-1][1] + step_off
                cand.append((self._t, unwrapped, wx, wy))
                if len(cand) > 10:
                    del cand[0]
                self._cand_way = at
                self._cand_side += 0.5 * (side - self._cand_side)
                self._cand_unseen_s = 0.0
                fit = self._fit_candidate()
                if fit is not None:
                    speed, rms = fit
                    moved = cand[-1][1] - cand[0][1]
                    moved_2d = math.hypot(cand[-1][2] - cand[0][2], cand[-1][3] - cand[0][3])
                    if (
                        moved >= _LAP_CONFIRM_MIN_MOVED_M
                        and moved_2d >= _LAP_CONFIRM_MIN_MOVED_M
                        and _LAP_CONFIRM_MIN_SPEED_MPS <= speed <= cfg.LAP_ROBOT_MAX_MPS
                        and rms <= _LAP_CONFIRM_MAX_RMS_M
                    ):
                        cand.clear()
                        return at, self._cand_side, min(cfg.LAP_ROBOT_MAX_MPS, speed)
                return None
        # Start a new tentative candidate
        cand.clear()
        cand.append((self._t, at, wx, wy))
        self._cand_way = at
        self._cand_side = side
        self._cand_unseen_s = 0.0
        return None

    def update(self, track: Optional[KnownTrack], v_est: float, dt: float) -> None:
        """Once per ToF frame, after KnownTrack.update()."""
        if track is None or not track.good:
            self.found = False
            self._cand.clear()
            return
        if self._map is not track:
            self._read_map(track)
        self._t += dt
        st = track.state
        x, y, yaw = float(st[0]), float(st[1]), float(st[2])
        pl = track.place
        own = (x - self._mid_x_list[pl]) * self._along_x_list[pl] + (y - self._mid_y_list[pl]) * self._along_y_list[pl]
        if abs(own) > track.step_m:
            own = float(self._on_lap(track, np.array([[x, y]]))[0][0])
        base = pl * track.step_m + own
        lap = track.n * track.step_m
        if self.found:
            self.way += self.speed * dt
            self.unseen_s += dt
        if self._cand:
            self._cand_unseen_s += dt
            if self._cand_unseen_s > _LAP_CAND_LOST_S:
                self._cand.clear()
        seen = self._look(track, x, y, yaw, own)
        if seen is not None:
            ahead, side, wx, wy = seen
            at = base + ahead
            if self.found:
                off = (at - self.way + 0.5 * lap) % lap - 0.5 * lap
                if abs(off) < cfg.LAP_ROBOT_GATE_M:
                    self.way += cfg.LAP_ROBOT_GAIN_WAY * off
                    self.side += cfg.LAP_ROBOT_GAIN_SIDE * (side - self.side)
                    self.speed = min(cfg.LAP_ROBOT_MAX_MPS, max(-1.0, self.speed + cfg.LAP_ROBOT_GAIN_SPEED * off / dt))
                    self.unseen_s = 0.0
                    self._cand.clear()
                elif self.unseen_s > 0.2 or off < 0.0:  # a closer or replacement robot must confirm first
                    confirmed = self._update_candidate(at, side, wx, wy, lap, dt)
                    if confirmed is not None:
                        self.way, self.side, self.speed = confirmed
                        self.unseen_s = 0.0
            else:
                confirmed = self._update_candidate(at, side, wx, wy, lap, dt)
                if confirmed is not None:
                    self.way, self.side, self.speed = confirmed
                    self.found, self.unseen_s = True, 0.0
        if self.found:
            gap = self.gap = (self.way - base + 0.5 * lap) % lap - 0.5 * lap
            self.found = self.unseen_s <= cfg.LAP_ROBOT_LOST_S and -cfg.LAP_ROBOT_BEHIND_M <= gap <= cfg.KNOWN_MAX_UNKNOWN_M

    def _look(self, track: KnownTrack, x: float, y: float, yaw: float, own: float) -> Optional[Tuple[float, float, float, float]]:
        """The nearest thing between the walls that is not on the map: way ahead, metres left of middle, map (wx, wy)."""
        # On ramps/bridges the 2D flat map does not model the 3D surface; skip new detections and let active tracks coast
        if not track._level or not track._level_view_list[track.place]:
            return None
        z, px, py = track.unknown_zones()
        if not len(z):
            return None
        c, s = math.cos(yaw), math.sin(yaw)
        pts = np.empty((len(z), 2), dtype=np.float64)
        pts[:, 0] = x + c * px - s * py
        pts[:, 1] = y + s * px + c * py
        way, side, i = self._on_lap(track, pts)
        ok = (side > self._room_r[i] + cfg.LAP_ROBOT_WALL_M) & (side < self._room_l[i] - cfg.LAP_ROBOT_WALL_M)
        if not ok.any():
            return None
        way_ok = way[ok] - own
        side_ok = side[ok]
        one = way_ok < way_ok.min() + cfg.LAP_ROBOT_SIZE_M
        ahead = float(way_ok[one].mean()) + 0.05  # what is seen is its back
        if ahead <= -cfg.LAP_ROBOT_BEHIND_M:
            return None
        # Reject shifted/grazing walls and single-pod phantoms: a real robot stands out in front of neighboring zones,
        # no zone looks straight through it, and either both pods see it or there is open space on both sides.
        one_z = z[ok][one].tolist()
        rr = track._r.tolist()
        if not OpponentDetector._stands_out(rr, one_z):
            return None
        cx = float(px[ok][one].mean())
        cy = float(py[ok][one].mean())
        seen_past, alone = OpponentDetector._look_around(rr, cx, cy)
        both_pods = one_z[0] < 8 and one_z[-1] >= 8
        if seen_past or not (alone or both_pods):
            return None
        wx = float(pts[ok][one, 0].mean())
        wy = float(pts[ok][one, 1].mean())
        return ahead, 0.5 * float(side_ok[one].min() + side_ok[one].max()), wx, wy

    def velocity(self) -> Tuple[float, float]:
        """How it moves over the ground in the car's frame (right, ahead), rather too slow than too fast. 0 = unknown."""
        if not self.found or self.unseen_s >= cfg.LAP_ROBOT_TRUST_S:
            return 0.0, 0.0
        v = max(0.0, cfg.LAP_ROBOT_SPEED_SCALE * self.speed - cfg.LAP_ROBOT_SPEED_LESS)
        tx, ty = self._along[int(round(self.way / self._map.step_m)) % self._map.n] * v
        c, s = math.cos(self._map.state[2]), math.sin(self._map.state[2])
        return float(c * tx + s * ty), float(-s * tx + c * ty)
