"""Tests for brain/opponent_detector.py in a small made-up 2D world: python tools/test_opponent_detector.py"""

import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from brain.opponent_detector import Opponent, OpponentDetector
from brain.tof_gap_scout import FRONT_TOF_SENSOR_RIG

DT = 1.0 / 60.0
RAYS = np.radians(np.linspace(-5.2, 5.2, 7))  # a zone reports the nearest hit over its width
OPEN_M = 3.0


def box(x, y, half=0.08):
    c = [(x - half, y - half), (x + half, y - half), (x + half, y + half), (x - half, y + half)]
    return [(*c[i], *c[(i + 1) % 4]) for i in range(4)]


def corridor(half=0.6, length=30.0):
    return [(-half, -2.0, -half, length), (half, -2.0, half, length)]


def curve(radius, half=0.5):
    """Walls of a left turn around (-radius, 0), which the car drives from (0, 0)."""
    a = np.linspace(-0.4, 3.0, 60)
    out = []
    for r in (radius - half, radius + half):
        p = np.stack([-radius + r * np.cos(a), r * np.sin(a)], axis=1)
        out += [(*p[i], *p[i + 1]) for i in range(len(p) - 1)]
    return out


def scan(pose, segs, rng):
    """16 zone ranges in metres, with noise like on the real car."""
    s = np.array(segs)
    c, sn = math.cos(pose[2]), math.sin(pose[2])
    out = []
    for _, ox, oy, a, *_rest in FRONT_TOF_SENSOR_RIG:
        wx, wy = pose[0] + c * ox - sn * oy, pose[1] + sn * ox + c * oy
        best = OPEN_M
        for ang in a + pose[2] + RAYS:
            dx, dy = math.cos(ang), math.sin(ang)
            ex, ey = s[:, 2] - s[:, 0], s[:, 3] - s[:, 1]
            den = dx * ey - dy * ex
            den = np.where(np.abs(den) < 1e-9, 1e-9, den)
            qx, qy = s[:, 0] - wx, s[:, 1] - wy
            t, u = (qx * ey - qy * ex) / den, (qx * dy - qy * dx) / den
            ok = (t > 0.01) & (u >= 0.0) & (u <= 1.0)
            if ok.any():
                best = min(best, float(t[ok].min()))
        if best < OPEN_M:
            best += rng.normal(0.0, 0.003 + 0.004 * best)
            if rng.random() < 0.01:
                best *= 1.0 + rng.choice((-1, 1)) * rng.uniform(0.15, 0.4)
        out.append(best)
    return out


def drive(world, v=1.5, yaw_rate=0.0, seconds=2.0, speed_error=1.0, seed=0, edit=None, start=(0.0, 0.0, 0.0)):
    """world(t) gives the wall segments. Returns every report as (t, Opponent, true pose)."""
    rng = np.random.default_rng(seed)
    det = OpponentDetector()
    x, y, yaw = start
    ex, ey = x, y  # where the car believes it is
    out = []
    for k in range(int(seconds / DT)):
        t = k * DT
        r = scan((x, y, yaw), world(t), rng)
        if edit is not None:
            r = edit(t, r)
        for o in det.update(r, (ex, ey, yaw), v * speed_error, DT):
            out.append((t, o, (x, y, yaw)))
        x, y = x - v * math.sin(yaw) * DT, y + v * math.cos(yaw) * DT
        ex, ey = ex - v * speed_error * math.sin(yaw) * DT, ey + v * speed_error * math.cos(yaw) * DT
        yaw += yaw_rate * DT
    return out


class FixedThingsAreNotOpponents(unittest.TestCase):
    def check_none(self, *args, **kw):
        for seed in range(4):
            for err in (0.85, 1.0, 1.1):
                got = drive(*args, seed=seed, speed_error=err, **kw)
                self.assertEqual([(round(t, 2), o) for t, o, _ in got], [], f"seed {seed}, speed error {err}")

    def test_corridor_and_wall_ahead(self):
        self.check_none(lambda t: corridor() + [(-0.6, 3.2, 0.6, 3.2)])

    def test_slanted_wall_ahead(self):
        self.check_none(lambda t: corridor() + [(-0.6, 2.6, 0.6, 3.6)])

    def test_curved_walls(self):
        for radius in (0.8, 1.2):
            self.check_none(lambda t: curve(radius), v=1.5, yaw_rate=1.5 / radius, seconds=1.4)

    def test_pillars(self):
        self.check_none(lambda t: corridor() + box(0.05, 1.8, 0.05) + box(-0.2, 3.3, 0.04))

    def test_stopped_robot(self):
        self.check_none(lambda t: corridor() + box(0.1, 2.5))

    def test_wheels_spinning_against_a_wall(self):
        world = corridor() + [(-0.6, 0.35, 0.6, 0.35)]
        got = drive(lambda t: world, v=0.001, speed_error=1500.0)
        self.assertEqual(got, [])

    def test_one_sensor_phantom_that_drives_along(self):
        """The bridge tunnel: the front-left sensor reads a constant distance, the other one sees past."""
        def phantom(t, r):
            return [r[0], 0.60, 0.58, 0.55] + r[4:]
        self.check_none(lambda t: corridor(half=1.2), v=2.0, edit=phantom)


class RealOpponents(unittest.TestCase):
    def check_found(self, path, oncoming, **kw):
        for seed in range(4):
            got = drive(lambda t: corridor() + box(*path(t)), seed=seed, **kw)
            self.assertTrue(got, f"seed {seed}: not found")
            for t, o, (x, y, yaw) in got:
                px, py = path(t)
                self.assertLess(math.hypot(o.x - (px - x), o.y - (py - y)), 0.25)
                self.assertEqual(o.oncoming, oncoming)

    def test_slower_robot_ahead(self):
        self.check_found(lambda t: (0.0, 1.0 + 0.9 * t), oncoming=False, v=1.5, seconds=1.2)

    def test_robot_pulling_away(self):
        self.check_found(lambda t: (0.1, 0.4 + 2.2 * t), oncoming=False, v=1.5, seconds=1.0)


class Following(unittest.TestCase):
    """A robot that was sure once is kept with looser rules."""

    V = 1.5

    def ahead(self, t):
        """Comes closer until 0.5 s, then keeps its distance."""
        return 1.0 + 0.9 * min(t, 0.5) + self.V * max(0.0, t - 0.5)

    def test_constant_distance_is_kept(self):
        for seed in range(4):
            got = drive(lambda t: corridor() + box(0.0, self.ahead(t)), v=self.V, seconds=2.5, seed=seed)
            late = [o for t, o, _ in got if t > 1.0]
            self.assertGreater(len(late), 0.8 * 1.5 / DT, f"seed {seed}")
            self.assertTrue(any(o.sure for o in late))

    def test_lost_for_a_moment(self):
        """While nobody sees it, it is reported at the expected place but never as sure."""
        def dropout(t, r):
            return [0.0] * 16 if 1.0 <= t < 1.2 else r
        for seed in range(4):
            got = drive(lambda t: corridor() + box(0.0, self.ahead(t)), v=self.V, seconds=2.0, seed=seed, edit=dropout)
            gap = [o for t, o, _ in got if 1.0 <= t < 1.2]
            self.assertTrue(gap, f"seed {seed}")
            self.assertFalse(any(o.sure for o in gap))
            self.assertEqual({o.track_id for o in gap}, {o.track_id for t, o, _ in got if t > 1.3})

    def test_robot_that_stops_is_dropped(self):
        for seed in range(4):
            got = drive(lambda t: corridor() + box(0.0, self.ahead(min(t, 0.8))), v=self.V, seconds=1.4, seed=seed)
            self.assertTrue(any(o.sure for t, o, _ in got if t < 0.8), f"seed {seed}")
            self.assertEqual([t for t, o, _ in got if t > 0.95 and o.sure], [], f"seed {seed}")
            self.assertEqual([t for t, o, _ in got if t > 1.2], [], f"seed {seed}")

    def test_does_not_slide_onto_a_wall(self):
        """The robot vanishes beside a wall corner or right in front of a wall: the wall must not take over."""
        for name, wall in (("corner", [(0.6, 2.2, 0.12, 2.2), (0.12, 2.2, 0.12, 2.4), (0.12, 2.4, 0.6, 2.4)]),
                           ("wall", [(-0.6, 2.35, 0.6, 2.35)])):
            for seed in range(4):
                def world(t):
                    return corridor() + wall + (box(0.0, self.ahead(t)) if t < 0.7 else [])
                got = drive(world, v=self.V, seconds=1.15, seed=seed)
                self.assertTrue(any(o.sure for t, o, _ in got if t < 0.7), f"{name}, seed {seed}")
                self.assertEqual([t for t, o, _ in got if t > 0.8 and o.sure], [], f"{name}, seed {seed}")

    def test_close_to_a_wall_counts_in_the_middle(self):
        """A wall right beside the robot hides that it stands out, but both pods see it move."""
        wall = [(0.6, 2.0, 0.1, 2.0), (0.1, 2.0, 0.1, 9.0)]
        for seed in range(4):
            got = drive(lambda t: corridor() + wall + box(0.0, self.ahead(t)), v=self.V, seconds=2.0, seed=seed)
            beside = [o for t, o, _ in got if t > 1.0 and o.sure]
            self.assertGreater(len(beside), 0.6 * 1.0 / DT, f"seed {seed}")

    def test_rival_is_sure_and_drives_our_way(self):
        det = OpponentDetector()

        def opp(dist, oncoming, sure):
            return Opponent(0.0, dist, dist, 0.0, 0.0, 1.5, oncoming, 1, 1.0, sure)
        det.opponents = [opp(0.3, False, False), opp(0.4, True, True), opp(0.6, False, True), opp(0.9, False, True)]
        self.assertEqual(det.rival().distance, 0.6)
        det.opponents = det.opponents[:2]
        self.assertIsNone(det.rival())


if __name__ == "__main__":
    unittest.main()
