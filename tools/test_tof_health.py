#!/usr/bin/env python3
"""
ToF sensor-loss tests (brain level, no hardware):
  1. Offline sensor cone becomes blind space; a healthy rig has none
  2. The gap scout never reaches far into blind space (unknown is not open space)
  3. Health monitor: speed caps (both front 0, one front 2.5x, side 2.0x), side hold, front never holds
  4. Health monitor: a side sensor that looks blind is treated as offline, and is released when it sees again
  5. Brain: the speed caps hold end to end, and a healthy rig is not limited
  6. Path scout: steady target under noise, blind space, bad input, ray scout when switched off or not built
"""

import math
import os
import sys

import numpy as np

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if REPO_ROOT not in sys.path:
    sys.path.insert(0, REPO_ROOT)

import brain.cpp_smart_hybrid_costmap as costmap_module
from brain.autonomous_brain import AutonomousBrain
from brain.cpp_smart_hybrid_costmap import CppSmartHybridCostmap, SENSOR_NAMES
from brain.planner_config import PATH_SCOUT_PARAMS, WHEELBASE, MAX_STEERING_RAD
from brain.tof_gap_scout import ToFGapScout, FRONT_TOF_SENSOR_RIG
from brain.tof_health import ToFHealthMonitor, SENSOR_SLOTS

DT = 1.0 / 60.0
VMIN = 1.284


def rig(default=2.40, **sensor_ranges):
    """16 zones at `default`; sensor_ranges maps 's1'..'s4' to a value or a 4-list for that sensor's zones."""
    r = [float(default)] * 16
    for key, val in sensor_ranges.items():
        slots = SENSOR_SLOTS[int(key[1:])]
        vals = list(val) if isinstance(val, (list, tuple)) else [val] * 4
        for i, v in zip(slots, vals):
            r[i] = float(v)
    return r


def test_blind_mask():
    print("\n[Test 1] Offline sensor cone becomes blind space...")
    cm = CppSmartHybridCostmap()
    cm.process_tof_frame(dict(zip(SENSOR_NAMES, rig(1.2))))
    assert int(cm.get_blind_mask().sum()) == 0, "healthy rig must have no blind cells"

    cm.process_tof_frame(dict(zip(SENSOR_NAMES, rig(1.2, s2=0.0))))
    blind = cm.get_blind_mask()
    n = int(blind.sum())
    assert n > 200, f"offline front sensor should blind a cone, got {n} cells"
    rows, cols = np.nonzero(blind)
    xs = cm.x_min + cols * cm.res
    ys = cm.y_min + rows * cm.res
    # Sensor 2 (zones 0..3) fans from heading 62.6 to 96.3 deg (+/- half a zone) out of the left pod:
    # every blind cell must lie inside that fan
    dist = np.hypot(xs + 0.058 + cm.res / 2, ys - 0.092 + cm.res / 2)
    far = dist > 0.15  # cells next to the sensor are dominated by grid quantisation
    ang = np.degrees(np.arctan2(ys[far] + cm.res / 2 - 0.092, xs[far] + cm.res / 2 + 0.058))
    assert ang.min() > 62.6 - 5.6 - 1.0 and ang.max() < 96.3 + 5.6 + 1.0, (ang.min(), ang.max())
    assert dist.max() <= 2.41

    cm.process_tof_frame(dict(zip(SENSOR_NAMES, rig(1.2))))
    assert int(cm.get_blind_mask().sum()) == 0, "blind mask must clear when the sensor returns"
    print(f"  -> PASSED ({n} blind cells)")


def _scout(ranges):
    cm = CppSmartHybridCostmap()
    readings = dict(zip(SENSOR_NAMES, ranges))
    prob, haz, _ = cm.process_tof_frame(readings)
    scout = ToFGapScout()
    targets = scout.find_furthest_targets(
        tof_readings=readings, hazard_mask=haz, costmap_obj=cm, max_lookahead_m=2.30, top_k=2
    )
    return targets, cm


def test_scout_respects_blind_space():
    print("\n[Test 2] Gap scout does not run into blind space...")
    # Known space everywhere is a 1.2 m open pocket; the dead sensor's cone would otherwise
    # look like 2.3 m of free road.
    healthy, _ = _scout(rig(1.2))
    dead, cm = _scout(rig(1.2, s2=0.0))
    blind = cm.get_blind_mask()

    def into_blind(t):
        x, y = t[0], t[1]
        c = int(round((x - cm.x_min) / cm.res))
        r = int(round((y - cm.y_min) / cm.res))
        return 0 <= r < cm.height and 0 <= c < cm.width and blind[r, c] > 0

    far = [t for t in dead if math.hypot(t[0], t[1]) > 1.6]
    assert not far, f"scout aimed {far} far beyond known free space (1.2 m) with a dead sensor"
    for t in dead:
        # a target may sit at the edge of the blind cone, never deep inside it
        assert math.hypot(t[0], t[1]) < 1.7, f"target {t} too far"
    assert healthy, "healthy rig must still produce targets"
    print(f"  -> PASSED (healthy {[tuple(round(v,2) for v in t[:2]) for t in healthy]}, "
          f"dead {[tuple(round(v,2) for v in t[:2]) for t in dead]})")


def test_monitor_speed_caps():
    print("\n[Test 3] Health monitor speed caps and holds...")
    m = ToFHealthMonitor()
    h = m.update(rig(1.0), 1.0, DT, VMIN)
    assert h.speed_cap_mps is None and h.reason == "OK"

    m.reset()
    h = m.update(rig(1.0, s2=0.0), 1.0, DT, VMIN)
    assert h.dead_ids == (2,) and math.isclose(h.speed_cap_mps, 2.5 * VMIN), h
    m.reset()
    h = m.update(rig(1.0, s4=0.0), 1.0, DT, VMIN)
    assert h.dead_ids == (4,) and math.isclose(h.speed_cap_mps, 2.5 * VMIN), h
    m.reset()
    h = m.update(rig(1.0, s2=0.0, s4=0.0), 1.0, DT, VMIN)
    assert h.speed_cap_mps == 0.0 and h.reason.startswith("BOTH_FRONT"), h
    m.reset()
    h = m.update(rig(1.0, s1=0.0), 1.0, DT, VMIN)
    # Side sensor blinks: held for the first frames, offline once the hold expires
    assert h.dead_ids == () or h.speed_cap_mps is not None
    m.reset()
    m.update(rig(1.0), 1.0, DT, VMIN)
    h = m.update(rig(1.0, s1=0.0), 1.0, DT, VMIN)
    assert h.dead_ids == () and h.ranges[4:8] == [1.0] * 4, "side sensor must be held across one frame"
    for _ in range(10):
        h = m.update(rig(1.0, s1=0.0), 1.0, DT, VMIN)
    assert h.dead_ids == (1,) and h.ranges[4:8] == [0.0] * 4
    assert math.isclose(h.speed_cap_mps, 2.0 * VMIN), h
    m.reset()
    h = m.update(rig(1.0, s3=0.0), 1.0, DT, VMIN)
    for _ in range(10):
        h = m.update(rig(1.0, s3=0.0), 1.0, DT, VMIN)
    assert math.isclose(h.speed_cap_mps, 2.0 * VMIN)

    # Front sensors never hold: old front distances are never driven on
    m.reset()
    m.update(rig(1.0), 1.0, DT, VMIN)
    h = m.update(rig(1.0, s2=0.0), 1.0, DT, VMIN)
    assert h.dead_ids == (2,) and all(v > 0.0 for v in h.ranges[0:4]), "one dead front sensor is filled"

    # Front + side together: the lowest limit wins
    m.reset()
    for _ in range(10):
        h = m.update(rig(1.0, s2=0.0, s1=0.0), 1.0, DT, VMIN)
    assert math.isclose(h.speed_cap_mps, VMIN) and h.ranges[0:4][1:] == [0.0] * 3, "no side neighbour, no fill"
    print("  -> PASSED")


def test_front_fill_follows_wall():
    print("\n[Test 3b] A dead front sensor is filled along the wall its neighbours see...")
    for sid, sign in ((2, 1.0), (4, -1.0)):
        # Flat wall 0.25 m to the side the dead sensor looks at (FL looks right, FR looks left)
        true = []
        for _, x, _, heading, max_r in FRONT_TOF_SENSOR_RIG:
            t = (sign * 0.25 - x) / math.cos(heading) if abs(math.cos(heading)) > 1e-9 else -1.0
            true.append(min(t, max_r) if t > 0.0 else max_r)
        slots = SENSOR_SLOTS[sid]
        blanked = [0.0 if i in slots else v for i, v in enumerate(true)]
        h = ToFHealthMonitor().update(blanked, 1.0, DT, VMIN)
        for k in slots[1:]:
            assert math.isclose(h.ranges[k], true[k], abs_tol=0.05), (sid, k, h.ranges[k], true[k])
    print("  -> PASSED")


def test_monitor_suspect_side():
    print("\n[Test 4] Blind-looking side sensor is treated as offline...")
    m = ToFHealthMonitor()
    # Left side reads max range everywhere, right wall is 0.4 m away, car at 2 m/s
    scene = rig(1.0, s1=2.40, s3=0.40)
    h = None
    for _ in range(int(1.4 / DT)):
        h = m.update(scene, 2.0, DT, VMIN)
    assert h.suspect_ids == (), "must not trip before the timeout"
    for _ in range(int(0.3 / DT)):
        h = m.update(scene, 2.0, DT, VMIN)
    assert h.suspect_ids == (1,), h
    assert h.ranges[4:8] == [0.0] * 4 and math.isclose(h.speed_cap_mps, 2.0 * VMIN)

    # It sees a wall again: released after a few frames
    seen = rig(1.0, s1=1.0, s3=0.40)
    for _ in range(5):
        h = m.update(seen, 2.0, DT, VMIN)
    assert h.suspect_ids == () and h.speed_cap_mps is None, h

    # Open on one side with no wall on the other is just an open track
    m.reset()
    scene = rig(2.40)
    for _ in range(int(3.0 / DT)):
        h = m.update(scene, 2.0, DT, VMIN)
    assert h.suspect_ids == () and h.speed_cap_mps is None
    # Slow car: never suspect
    m.reset()
    scene = rig(1.0, s1=2.40, s3=0.40)
    for _ in range(int(3.0 / DT)):
        h = m.update(scene, 0.3, DT, VMIN)
    assert h.suspect_ids == ()
    print("  -> PASSED")


def _run_brain(ranges, steps=240, v0=1.0):
    b = AutonomousBrain()
    v = v0
    cmd = None
    for i in range(steps):
        cmd, _, tel = b.step(ranges, v, 0.0, 0.0, DT, i * DT)
        v = max(0.0, cmd)  # ideal drivetrain
    return cmd, b


def test_brain_speed_caps():
    print("\n[Test 5] Brain enforces the speed caps...")
    open_rig = rig(2.40)
    cmd_ok, b = _run_brain(open_rig)
    assert b.last_tof_health.speed_cap_mps is None
    assert cmd_ok > 1.5 * VMIN + 0.05, f"healthy open track should run fast, got {cmd_ok:.2f}"

    cmd_side, _ = _run_brain(rig(2.40, s1=0.0))
    assert cmd_side <= 2.0 * VMIN + 1e-6, cmd_side
    cmd_front, _ = _run_brain(rig(2.40, s2=0.0))
    assert cmd_front <= 2.5 * VMIN + 1e-6 and cmd_front > VMIN, cmd_front
    cmd_both, _ = _run_brain(rig(2.40, s2=0.0, s4=0.0))
    assert abs(cmd_both) < 1e-6, cmd_both
    print(f"  -> PASSED (healthy {cmd_ok:.2f}, side {cmd_side:.2f}, front {cmd_front:.2f}, both {cmd_both:.2f} m/s)")


def _path_scout(cm, ranges, speed=1.5, anchor_x=0.0):
    cm.process_tof_frame(dict(zip(SENSOR_NAMES, ranges)))
    return cm.scout_path_native(
        anchor=(anchor_x, 0.10, 0.0), pose=(0.0, 0.0, 0.0), speed=speed, steer=0.0, mu=0.80,
        wheelbase=WHEELBASE, max_steer=MAX_STEERING_RAD, dt=DT,
    )


def test_path_scout():
    print("\n[Test 6] Path scout...")
    cm = CppSmartHybridCostmap()
    assert cm.set_path_scout_params(list(PATH_SCOUT_PARAMS.values())), "weights do not match PathScoutParam in path_scout.hpp"
    assert not cm.set_path_scout_params([1.0]), "a wrong number of weights must be refused"

    # Two equally good openings left and right of a block: noise must not throw the target from one to the other
    rng = np.random.default_rng(0)
    fork = [1.6 if abs(math.degrees(s[3]) - 90.0) > 20.0 else 0.7 for s in FRONT_TOF_SENSOR_RIG]
    bearings = []
    for _ in range(120):
        t = _path_scout(cm, [r * (1.0 + rng.normal(0.0, 0.02)) for r in fork])
        assert t and all(math.isfinite(v) for v in t[0][:3]), t
        bearings.append(math.degrees(math.atan2(t[0][0], t[0][1])))
    flips = int((np.abs(np.diff(bearings[5:])) > 25.0).sum())
    assert flips <= 2, f"{flips} target flips in {len(bearings)} frames of a symmetric fork"

    cm.reset_path_scout()
    dead = _path_scout(cm, rig(1.2, s2=0.0))
    assert dead and all(math.hypot(t[0], t[1]) < 1.75 for t in dead), f"target deep in blind space: {dead}"
    assert _path_scout(cm, rig(1.2), speed=float("nan")) == [], "bad input must give no target"
    again = _path_scout(cm, rig(1.2))
    assert again and math.isfinite(again[0][0]), "bad input must not poison the next frame"

    _, on = _run_brain(rig(2.40))
    assert on.gap_scout.use_path_scout and on.planner.single_line
    genes = {"v_cruise_min": VMIN, "use_path_scout": 0}
    off = AutonomousBrain(genes=genes)
    assert not off.gap_scout.use_path_scout and not off.planner.single_line
    costmap_module.HAS_PATH_SCOUT = False
    try:
        old_lib = AutonomousBrain(genes={"v_cruise_min": VMIN})
        assert not old_lib.gap_scout.use_path_scout and not old_lib.planner.single_line
        old_lib.reset((0.0, 0.0, 0.0))
        cmd, _, _ = old_lib.step(rig(2.40), 1.0, 0.0, 0.0, DT, 0.0)
        assert cmd > 0.0
    finally:
        costmap_module.HAS_PATH_SCOUT = True
    print(f"  -> PASSED ({flips} flips on a symmetric fork)")


if __name__ == "__main__":
    test_blind_mask()
    test_scout_respects_blind_space()
    test_monitor_speed_caps()
    test_front_fill_follows_wall()
    test_monitor_suspect_side()
    test_brain_speed_caps()
    test_path_scout()
    print("\nAll ToF health tests passed.")
