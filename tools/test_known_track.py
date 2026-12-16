#!/usr/bin/env python3
"""
Known track (brain/known_track.py): finding the own place on the map and keeping quiet when the map is wrong.

Runs on a small ring track made here, with returns computed from the same map.
"""

import json
import math
import os
import sys
import tempfile
import unittest

import numpy as np

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if REPO_ROOT not in sys.path:
    sys.path.insert(0, REPO_ROOT)

from brain import known_track as kt_mod
from brain.autonomous_brain import AutonomousBrain
from brain.known_track import KnownTrack

DT, SPEED = 1.0 / 60.0, 1.5


def ring(path: str, straight: float = 2.0, radius: float = 1.0) -> None:
    """Two straights and two half circles, driven to the left, start in the middle of the lower straight."""
    n = int((2 * straight + 2 * math.pi * radius) / 0.05)
    s = np.arange(n) * (2 * straight + 2 * math.pi * radius) / n
    arc = math.pi * radius
    rows = []
    for d in s:
        d = (d + straight / 2) % (2 * straight + 2 * arc)
        if d < straight:
            x, y, h = d - straight / 2, -radius, 0.0
        elif d < straight + arc:
            h = (d - straight) / radius
            x, y = straight / 2 + radius * math.sin(h), -radius * math.cos(h)
        elif d < 2 * straight + arc:
            x, y, h = straight / 2 - (d - straight - arc), radius, math.pi
        else:
            h = math.pi + (d - 2 * straight - arc) / radius
            x, y = -straight / 2 + radius * math.sin(h), -radius * math.cos(h)
        rows.append((x, y, h))
    a = np.array(rows)
    nx, ny = -np.sin(a[:, 2]), np.cos(a[:, 2])
    places = np.stack([a[:, 0], a[:, 1], 0 * nx, a[:, 0] + 0.5 * nx, a[:, 1] + 0.5 * ny, a[:, 0] - 0.5 * nx, a[:, 1] - 0.5 * ny], 1)
    line = np.stack([a[:, 0], a[:, 1], np.where(np.abs(a[:, 1]) < radius - 1e-9, 1.0 / radius, 0.0), 0 * nx + 2.0, np.arange(n)], 1)
    with open(path, "w", encoding="utf-8") as f:
        json.dump({"places": places.tolist(), "line": line.tolist(), "pillars": [], "start": [0.0, -radius, 0.0]}, f)


class KnownTrackTest(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.path = os.path.join(self.tmp.name, "ring.json")
        ring(self.path)
        self.rng = np.random.default_rng(3)

    def tearDown(self) -> None:
        self.tmp.cleanup()

    def returns(self, world: KnownTrack, pose, place: int) -> np.ndarray:
        see = world._view(np.array([[*pose, 1.0]]), place, kt_mod._RAYS)[0][0]
        return np.minimum(see + self.rng.normal(0.0, 0.008, 16), 2.4)

    def drive(self, car: KnownTrack, world: KnownTrack, seconds: float, wheel: float = 1.0):
        """Round the middle of the ring from an inexact start. Returns distance errors while the place is sure."""
        x, y, yaw = 0.08, -1.1, -0.5 * math.pi + 0.08
        place = world._nearest_place(x, y, 0, world.n // 2)
        for _ in range(30):
            car.stand_still(self.returns(world, (x, y, yaw), place))
        errs, sure, ox, oy = [], 0, 0.0, 0.0
        steps = int(seconds / DT)
        for _ in range(steps):
            goal = world.mid[(place + 8) % world.n]
            want = math.atan2(-(goal[0] - x), goal[1] - y)
            turn = max(-0.06, min(0.06, kt_mod._wrap(want - yaw)))
            step = SPEED * DT
            x, y = x - step * math.sin(yaw + 0.5 * turn), y + step * math.cos(yaw + 0.5 * turn)
            ox, oy = ox - wheel * step * math.sin(yaw + 0.5 * turn), oy + wheel * step * math.cos(yaw + 0.5 * turn)
            yaw = kt_mod._wrap(yaw + turn)
            place = world._nearest_place(x, y, place, 12)
            car.update(self.returns(world, (x, y, yaw), place), (ox, oy, yaw), yaw, wheel * SPEED)
            if car.good:
                sure += 1
                errs.append(math.hypot(car.state[0] - x, car.state[1] - y))
        self.strikes = car.strikes
        return np.array(errs), sure / steps

    def test_finds_start_and_keeps_place_with_fast_wheels(self) -> None:
        errs, sure = self.drive(KnownTrack(self.path), KnownTrack(self.path), 15.0, wheel=1.1)
        self.assertGreater(sure, 0.95)
        self.assertLess(np.median(errs), 0.03)
        self.assertLess(errs.max(), 0.15)
        self.assertEqual(self.strikes, 0)

    def test_wrong_map_is_given_up(self) -> None:
        other = os.path.join(self.tmp.name, "other.json")
        ring(other, straight=1.0, radius=1.6)
        car = KnownTrack(self.path)
        self.drive(car, KnownTrack(other), 15.0)
        self.assertGreaterEqual(car.strikes, kt_mod.cfg.KNOWN_MAX_STRIKES)
        self.assertFalse(car.good)

    def test_unknown_thing_is_reported(self) -> None:
        car = KnownTrack(self.path)
        r = self.returns(car, car.start, 0)
        for _ in range(25):
            car.stand_still(r)
        self.assertEqual(len(car.unknown()[0]), 0)
        r = r.copy()
        r[[0, 8]] = 0.5
        for _ in range(2):
            car.stand_still(r)
        self.assertTrue((np.abs(np.hypot(*car.unknown()) - 0.55) < 0.12).all() and len(car.unknown()[0]) > 0)

    def test_waiting_on_the_pi(self) -> None:
        car = KnownTrack(self.path)
        car.search_while_driving = False
        place = car._nearest_place(car.start[0], car.start[1], 0, car.n // 2)
        away = (car.start[0], car.start[1] + 0.9, car.start[2] + 1.5)  # on the infield, turned
        seen = []

        def wait(pose, blocked=()) -> int:
            searches = 0
            for _ in range(60):
                r = self.returns(car, pose, place)
                r[list(blocked)] = 0.35
                searches += car.wait_at_start(r)
            seen.append((car.good, round(float(math.hypot(car.state[0] - pose[0], car.state[1] - pose[1])), 2)))
            return searches

        self.assertEqual(wait(away), 1)
        self.assertFalse(car.good)
        here = (car.start[0] + 0.1, car.start[1] - 0.08, car.start[2] + 0.05)
        self.assertGreaterEqual(wait(here), 1)  # carried to the start
        self.assertTrue(car.good and seen[-1][1] < 0.04, seen)
        wait(here, blocked=(0, 1, 2, 8, 9, 10))  # a rival stands in front
        self.assertTrue(car.good and seen[-1][1] < 0.06, seen)
        before = car.searches
        car.update([0.3] * 16, (0.0, 0.0, 0.0), 0.0, 1.0)
        for _ in range(200):
            car.update([0.3] * 16, (0.0, 0.0, 0.0), 0.0, 1.0)  # nothing fits any more
        self.assertFalse(car.good)
        self.assertEqual(car.searches, before)

    def test_stays_locked_when_spun_180_and_triggers_tier0_wrong_way(self) -> None:
        world = KnownTrack(self.path)
        car = KnownTrack(self.path)
        x, y, yaw = 0.05, -1.05, -0.5 * math.pi + 0.04
        place = world._nearest_place(x, y, 0, world.n // 2)
        for _ in range(30):
            car.stand_still(self.returns(world, (x, y, yaw), place))
        self.assertTrue(car.good)
        self.assertIsNotNone(car.heading_error())
        self.assertLess(abs(car.heading_error()), math.radians(20.0))

        # Spin 180 deg in place and drive backward along the ring for 2 s
        ox, oy = 0.0, 0.0
        for step in range(30):
            turn = math.pi / 30.0
            yaw = kt_mod._wrap(yaw + turn)
            car.update(self.returns(world, (x, y, yaw), place), (ox, oy, yaw), yaw, 0.0)
        good_rev = 0
        max_abs_err = 0.0
        for _ in range(90):
            goal = world.mid[(place - 8) % world.n]
            want = math.atan2(-(goal[0] - x), goal[1] - y)
            turn = max(-0.06, min(0.06, kt_mod._wrap(want - yaw)))
            step_d = SPEED * DT
            x, y = x - step_d * math.sin(yaw + 0.5 * turn), y + step_d * math.cos(yaw + 0.5 * turn)
            ox, oy = ox - step_d * math.sin(yaw + 0.5 * turn), oy + step_d * math.cos(yaw + 0.5 * turn)
            yaw = kt_mod._wrap(yaw + turn)
            place = world._nearest_place(x, y, place, 12)
            car.update(self.returns(world, (x, y, yaw), place), (ox, oy, yaw), yaw, SPEED)
            if car.good:
                good_rev += 1
                max_abs_err = max(max_abs_err, abs(car.heading_error()))
        self.assertGreater(good_rev, 75, f"KnownTrack lost lock when facing wrong way ({good_rev}/90)")
        self.assertGreater(max_abs_err, math.radians(150.0))

    def test_without_map_the_brain_has_no_line(self) -> None:
        brain = AutonomousBrain()
        brain.step([1.0] * 16, 0.0, 0.0, 0.0)
        self.assertIsNone(brain.known_track)
        self.assertNotIn("KNOWN_LINE", brain.mode_desc)


class MakeTrackMapTest(unittest.TestCase):
    def setUp(self) -> None:
        tools_dir = os.path.join(REPO_ROOT, "tools")
        if tools_dir not in sys.path:
            sys.path.insert(0, tools_dir)
        import make_track_map as mtm
        self.mtm = mtm

    def test_turn_in_signal_peaks_on_corner_entry(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            p = os.path.join(tmp, "ring.json")
            ring(p, straight=3.0, radius=1.0)
            d = json.load(open(p, encoding="utf-8"))
        places = np.array(d["places"])
        n = len(places)
        step = 0.05
        geo = {
            "s": np.arange(n) * step, "lap": n * step,
            "mid": places[:, :2], "rise": places[:, 2],
            "left": places[:, 3:5], "right": places[:, 5:7],
        }
        _, k_entry = self.mtm.track_turn_in_signal(geo)
        # Ring turns left (+kappa) after the lower straight: k_entry should be positive on entry and stronger
        # right before the turn starts than deep at mid-apex.
        entry_idx = int(round(1.0 / step))    # 0.5 m before left arc starts
        apex_idx = int(round((1.5 + 0.5 * math.pi) / step))
        self.assertGreater(k_entry[entry_idx], 0.3)
        self.assertGreater(k_entry[entry_idx], k_entry[apex_idx])

    def test_wall_clearance_includes_outer_bumper_sweep(self) -> None:
        # Point at exactly wall_gap=0.20 m from right wall: zero penalty straight, nonzero when turning left (right is outside)
        p = np.array([[[0.0, 0.0]]])
        walls_l = np.array([[[-0.80, 0.0]]])
        walls_r = np.array([[[0.20, 0.0]]])
        pen_straight = self.mtm.wall_clearance_penalty(p, np.array([[0.0]]), walls_l, walls_r, 0.20, 0.075, 0.1015)[0]
        pen_left = self.mtm.wall_clearance_penalty(p, np.array([[2.5]]), walls_l, walls_r, 0.20, 0.075, 0.1015)[0]
        pen_right = self.mtm.wall_clearance_penalty(p, np.array([[-2.5]]), walls_l, walls_r, 0.20, 0.075, 0.1015)[0]
        self.assertAlmostEqual(pen_straight, 0.0, places=9)
        self.assertGreater(pen_left, 0.0)
        self.assertAlmostEqual(pen_right, 0.0, places=9)

    def test_open_sides_ignores_raised_bridge_deck(self) -> None:
        # Two perpendicular segments crossing at (0,0): ground goes +Y (rise=0), bridge goes +X (rise=0.32)
        t = np.linspace(-1.0, 1.0, 41)
        mid = np.vstack([np.column_stack([np.zeros_like(t), t]), np.column_stack([t, np.zeros_like(t)])])
        rise = np.r_[np.zeros_like(t), np.full_like(t, 0.32)]
        left = np.vstack([np.column_stack([np.full_like(t, -0.5), t]), np.column_stack([t, np.full_like(t, 0.5)])])
        right = np.vstack([np.column_stack([np.full_like(t, 0.5), t]), np.column_stack([t, np.full_like(t, -0.5)])])
        geo = {"mid": mid, "rise": rise, "left": left, "right": right}
        args = type("A", (), {"wall_gap": 0.20, "pillar_gap": 0.26})()
        # Obstacle at x=-0.25, y=0.0 on the floor (left side of the +Y ground track -> only passing right (-1.0) fits)
        sides = self.mtm.open_sides(geo, [(-0.25, 0.0, 0.10)], args)
        self.assertEqual(sides, [-1.0])

    def test_speed_limits_respects_downhill_braking_reduction(self) -> None:
        n = 40
        ds = np.full((1, n), 0.05)
        k = np.zeros((1, n))
        k[0, 20:] = 2.5
        v_flat = np.full((1, n), 4.0)
        v_flat[0, 20:] = 1.6
        v_dn = v_flat.copy()
        self.mtm.speed_limits(v_flat, k, ds, np.zeros(n), np.ones(n), 6.6, 4.8, 6.0)
        slope = -0.30
        cos_s = 1.0 / math.sqrt(1.0 + slope * slope)
        self.mtm.speed_limits(v_dn, k, ds, np.full(n, 9.81 * slope * cos_s), np.full(n, cos_s), 6.6, 4.8, 6.0)
        self.assertLess(v_dn[0, 10], v_flat[0, 10])


if __name__ == "__main__":
    unittest.main()
