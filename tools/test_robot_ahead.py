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

    def test_known_track_masks_walls_before_picking_nearest_spot(self) -> None:
        """On a localized KnownTrack, stationary walls never trigger MovingThingTest, while a moving robot behind
        a closer inner wall still triggers brake_instead()."""
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "ring.json")
            ring(path)
            track = KnownTrack(path, "true")
        place = track._nearest_place(*track.start[:2], 0, track.n // 2)
        v = 2.0

        # 1. Empty ring track: wall-explained rays are masked -> zero moving_s triggers
        test_empty = MovingThingTest()
        for k in range(80):
            way = k * DT * v / track.step_m
            pl = int(place + way) % track.n
            me = track.mid[pl]
            yaw = track.heading[pl]
            track.true_pose = (me[0], me[1], yaw)
            r = track._view(np.array([[*track.true_pose, 1.0]]), pl, kt_mod._RAYS)[0][0]
            track.update(r, track.true_pose, yaw, v, odom_now=track.true_pose)
            test_empty.update(r, track.true_pose, DT, known_track=track)
            self.assertEqual(test_empty._moves_s, 0.0, f"Empty KnownTrack wall triggered MovingThingTest at k={k}")

        # 2. Moving robot at ~0.55 m straight ahead while a closer known wall ray is at 0.35 m in the forward cone
        test_opp = MovingThingTest()
        for k in range(30):
            car_y = -2.0 * (30 - k) * DT
            opp_y = 0.55 - 1.2 * (30 - k) * DT
            r = corridor(car_y, opp_y, 0.08)
            # Pick a wall-explained zone inside the forward cone (|x| < half_w) and set it closer (0.35 m) than opp (0.55 m)
            wall_z = None
            for z, (x0, y0, dx, dy, _) in enumerate(_ZONES):
                if abs(x0 + 0.35 * dx) < kt_mod.cfg.MOVING_HALF_WIDTH_M and dy > 0.5 and r[z] > 0.70:
                    wall_z = z
                    break
            self.assertIsNotNone(wall_z)
            r[wall_z] = 0.35
            # Mock a localized KnownTrack whose off_map_zone_mask marks everything EXCEPT wall_z as off-map
            class _StubTrack:
                good = True
                def off_map_zone_mask(self) -> int:
                    return 0xFFFF & ~(1 << wall_z)
            test_opp.update(r, (0.0, car_y, 0.0), DT, known_track=_StubTrack())
        self.assertGreater(test_opp._moves_s, 0.0, "Closer known wall ray hid moving opponent behind it")
        self.assertTrue(test_opp.brake_instead(0.55, DT))

    def test_ignores_side_wall_grazes_and_ramp_pitch(self) -> None:
        """Close side-zone hits (6,7,14,15) during turns and steep ramp pitch returns must not trigger MovingThingTest."""
        test_side = MovingThingTest()
        for k in range(30):
            r = [2.4] * 16
            # Simulate a close side wall on side-looking zones that varies as the car turns
            r[7] = 0.14 + 0.04 * math.sin(0.5 * k)
            r[15] = 0.15 + 0.04 * math.cos(0.5 * k)
            yaw = 0.05 * k
            test_side.update(r, (0.0, k * 2.0 * DT, yaw), DT)
            self.assertEqual(test_side._moves_s, 0.0, f"Side-zone wall graze triggered MovingThingTest at k={k}")

        test_ramp = MovingThingTest()
        for k in range(30):
            r = [2.4] * 16
            r[1] = r[9] = 0.45 + 0.08 * (k % 3)
            test_ramp.update(r, (0.0, k * 2.0 * DT, 0.0), DT, pitch_rad=math.radians(12.0))
            self.assertEqual(test_ramp._moves_s, 0.0, f"Steep ramp pitch triggered MovingThingTest at k={k}")

        # Brief 2-frame forward ToF blip (shorter than _MOVING_CONFIRM_FRAMES=3) must not latch MovingThingTest
        test_blip = MovingThingTest()
        for k in range(30):
            r = [2.4] * 16
            if k in (14, 15):
                r[1] = r[9] = 0.55
            test_blip.update(r, (0.0, k * 1.8 * DT, 0.0), DT)
            self.assertEqual(test_blip._moves_s, 0.0, f"2-frame blip triggered MovingThingTest at k={k}")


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

    def test_empty_track_false_positives_suppressed(self) -> None:
        """Empty track with shifted side walls, ramp pitch, stationary wall corners, and noise blips
        must not cause LapRobot to latch onto phantom targets."""
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "ring.json")
            ring(path)
            track, robot = KnownTrack(path, "true"), LapRobot()
        place = track._nearest_place(*track.start[:2], 0, track.n // 2)
        v = 2.0
        found_frames = 0
        # 1. Shifted side walls (outer zones 4..7 read 0.14 m closer than map) + occasional 2-frame noise blips
        for k in range(180):
            way = k * DT * v / track.step_m
            pl = int(place + way) % track.n
            me = track.mid[pl]
            yaw = track.heading[pl]
            track.true_pose = (me[0], me[1], yaw)
            r = track._view(np.array([[*track.true_pose, 1.0]]), pl, kt_mod._RAYS)[0][0]
            # Simulate real track wall 14 cm closer on the right side (zones 4..7)
            for z in (4, 5, 6, 7):
                r[z] = max(0.18, r[z] - 0.14)
            # Simulate a 2-frame transient phantom in front zones
            if k in (40, 41, 100, 101):
                r[1] = min(r[1], 0.55)
                r[8] = min(r[8], 0.55)
            # Simulate a ramp pitch with short floor returns in front zones
            pitch = math.radians(10.0) if 120 <= k < 150 else 0.0
            if 120 <= k < 150:
                r[1] = r[2] = r[8] = r[9] = 0.50
            track.update(r, track.true_pose, yaw, v, pitch=pitch, odom_now=track.true_pose)
            robot.update(track, v, DT)
            if robot.found:
                found_frames += 1

        # 2. Stationary obstacle protruding into the track (does not move in lap coordinates)
        static_place = (place + int(180 * DT * v / track.step_m) + int(1.2 / track.step_m)) % track.n
        static_pt = track.mid[static_place]
        for k in range(180, 240):
            way = k * DT * v / track.step_m
            pl = int(place + way) % track.n
            me = track.mid[pl]
            yaw = track.heading[pl]
            track.true_pose = (me[0], me[1], yaw)
            r = track._view(np.array([[*track.true_pose, 1.0]]), pl, kt_mod._RAYS)[0][0]
            c, s = math.cos(yaw), math.sin(yaw)
            ox, oy = c * (static_pt[0] - me[0]) + s * (static_pt[1] - me[1]), -s * (static_pt[0] - me[0]) + c * (static_pt[1] - me[1])
            for z, (x0, y0, dx, dy, _) in enumerate(_ZONES):
                along = (ox - x0) * dx + (oy - y0) * dy
                off = abs((ox - x0) * dy - (oy - y0) * dx)
                if along > 0.15 and off < 0.08:
                    r[z] = min(r[z], along - math.sqrt(0.08 ** 2 - off ** 2))
            track.update(r, track.true_pose, yaw, v, odom_now=track.true_pose)
            robot.update(track, v, DT)
            if robot.found:
                found_frames += 1

        self.assertEqual(found_frames, 0, f"LapRobot false-tracked on {found_frames}/240 empty-track frames")

    def test_tracks_slower_and_offcenter_real_opponent(self) -> None:
        """A real moving robot (slower and offset laterally) is confirmed and tracked accurately."""
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "ring.json")
            ring(path)
            track, robot = KnownTrack(path, "true"), LapRobot()
        place = track._nearest_place(*track.start[:2], 0, track.n // 2)
        v_car, v_opp, gap0, lat_off = 1.6, 0.9, 1.1, 0.18
        confirmed_k = None
        for k in range(60):
            t = k * DT
            pl = int(place + t * v_car / track.step_m) % track.n
            me = track.mid[pl]
            yaw = track.heading[pl]
            opp_pl = int(place + (gap0 + t * v_opp) / track.step_m) % track.n
            opp_h = track.heading[opp_pl]
            # Left normal of heading h is (-cos(h), -sin(h))
            other = track.mid[opp_pl] + lat_off * np.array([-math.cos(opp_h), -math.sin(opp_h)])
            track.true_pose = (me[0], me[1], yaw)
            r = track._view(np.array([[*track.true_pose, 1.0]]), pl, kt_mod._RAYS)[0][0]
            c, s = math.cos(yaw), math.sin(yaw)
            ox, oy = c * (other[0] - me[0]) + s * (other[1] - me[1]), -s * (other[0] - me[0]) + c * (other[1] - me[1])
            for z, (x0, y0, dx, dy, _) in enumerate(_ZONES):
                along = (ox - x0) * dx + (oy - y0) * dy
                off = abs((ox - x0) * dy - (oy - y0) * dx)
                if along > 0.15 and off < 0.08:
                    r[z] = min(r[z], along - math.sqrt(0.08 ** 2 - off ** 2))
            track.update(r, track.true_pose, yaw, v_car, odom_now=track.true_pose)
            robot.update(track, v_car, DT)
            if robot.found and confirmed_k is None:
                confirmed_k = k
        self.assertIsNotNone(confirmed_k)
        self.assertLess(confirmed_k, 15)
        self.assertTrue(robot.found)
        self.assertAlmostEqual(robot.speed, v_opp, delta=0.35)
        self.assertGreater(robot.velocity()[1], 0.3)


if __name__ == "__main__":
    unittest.main()
