#!/usr/bin/env python3
"""
Robots ahead (brain/robot_ahead.py): a wall is never taken for a moving thing, a robot is followed along the lap.

Runs in a made-up corridor and on the ring track of test_known_track.py.
"""

import math
import os
import sys
import tempfile
import unittest

import numpy as np

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for p in (REPO_ROOT, os.path.join(REPO_ROOT, "tools")):
    if p not in sys.path:
        sys.path.insert(0, p)

from brain import known_track as kt_mod
from brain.autonomous_brain import AutonomousBrain
from brain.known_track import KnownTrack
from brain.robot_ahead import _ZONES, LapRobot, MovingThingTest
from test_known_track import DT, ring


def corridor(car_y: float, front_y: float, half_front: float) -> list:
    """ToF ranges of a car in the middle of a 1 m corridor, with a flat thing across the way at front_y."""
    out = []
    for x0, y0, dx, dy, _ in _ZONES:
        r = min((math.copysign(0.5, dx) - x0) / dx if abs(dx) > 1e-9 else 9.0, 2.4)
        if dy > 1e-9:
            t = (front_y - car_y - y0) / dy
            if t > 0.0 and abs(x0 + t * dx) < half_front:
                r = min(r, t)
        out.append(r)
    return out


class MovingThingCase(unittest.TestCase):
    def drive(self, front_speed: float, half_front: float) -> float:
        """Towards the thing until it is 0.4 m ahead. Returns how long the car would then brake instead of reversing."""
        test, v = MovingThingTest(), 2.0
        for k in range(40):
            left = (40 - k) * DT
            car, front = -v * left, 0.45 - front_speed * left
            test.update(corridor(car, front, half_front), (0.0, car, 0.0), DT)
        n = 0
        while test.brake_instead(0.4, DT) and n < 1000:
            test._moves_s = 1.0
            n += 1
        return n * DT

    def test_wall_is_not_moving(self) -> None:
        self.assertEqual(self.drive(0.0, 0.6), 0.0)

    def test_robot_ahead_moves_but_not_for_ever(self) -> None:
        self.assertAlmostEqual(self.drive(1.2, 0.08), kt_mod.cfg.MOVING_MAX_BRAKE_S, delta=2 * DT)

    def test_switch(self) -> None:
        self.assertTrue(AutonomousBrain(genes={"v_cruise_min": 1.0}).brake_for_moving)
        off = AutonomousBrain(genes={"brake_for_moving": 0, "known_robot_moves": 0})
        self.assertFalse(off.brake_for_moving or off.known_robot_moves)


class LapRobotCase(unittest.TestCase):
    def test_speed_and_memory(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "ring.json")
            ring(path)
            track, robot = KnownTrack(path, "true"), LapRobot()
        place, see_robot = track._nearest_place(*track.start[:2], 0, track.n // 2), True
        v, gap = 1.2, 0.6  # both drive this fast, this far apart
        for k in range(120):
            way = k * DT * v / track.step_m
            me, other = (track.mid[int(place + way + d / track.step_m) % track.n] for d in (0.0, gap))
            yaw = track.heading[int(place + way) % track.n]
            track.true_pose = (me[0], me[1], yaw)
            r = track._view(np.array([[*track.true_pose, 1.0]]), int(place + way) % track.n, kt_mod._RAYS)[0][0]
            c, s = math.cos(yaw), math.sin(yaw)
            ox, oy = c * (other[0] - me[0]) + s * (other[1] - me[1]), -s * (other[0] - me[0]) + c * (other[1] - me[1])
            for z, (x0, y0, dx, dy, _) in enumerate(_ZONES):
                along = (ox - x0) * dx + (oy - y0) * dy
                off = abs((ox - x0) * dy - (oy - y0) * dx)
                if k < 100 and along > 0.0 and off < 0.08:
                    r[z] = min(r[z], along - math.sqrt(0.08 ** 2 - off ** 2))
            track.update(r, track.true_pose, yaw, v, odom_now=track.true_pose)
            robot.update(track, v, DT)
            if k == 99:
                self.assertTrue(robot.found)
                self.assertAlmostEqual(robot.speed, v, delta=0.35)
                self.assertGreater(robot.velocity()[1], 0.4)
        self.assertTrue(robot.found)                    # out of sight for a moment: still followed...
        self.assertEqual(robot.velocity(), (0.0, 0.0))  # ...but its speed is not used
        robot.update(None, v, DT)
        self.assertFalse(robot.found)


if __name__ == "__main__":
    unittest.main()
