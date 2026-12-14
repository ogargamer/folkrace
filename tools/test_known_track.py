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


if __name__ == "__main__":
    unittest.main()
