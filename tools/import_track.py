#!/usr/bin/env python3
"""
Makes a Track Studio export (1_launchers/10_track_studio.py) the main track of all Webots tests.

Writes:
  worlds/track_main.wbt          the track with the three opponents of the GA and most tests
  worlds/track_main_rivals.wbt   the same track with three robots almost as fast as we are
  data/track_main_centerline.csv middle of the track, used to measure progress and laps and to place robots

The lap goes the way our robot faces, and so do the opponents.
The walls, bridge and obstacles are taken over unchanged; only the robots are replaced, so the importer can also
be run on track_main.wbt itself.

  python tools/import_track.py C:/Users/me/Downloads/track_world_123.wbt

With --name the track is added next to the main one, which stays as it is:
  worlds/<name>.wbt              the track with the three opponents
  data/<name>_centerline.csv     found by the controller through the name of the world
"""

import argparse
import itertools
import math
import os
import re
import sys
from typing import Any, Dict, List, Tuple

import numpy as np

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MY_PROJECT_DIR = os.path.join(REPO_ROOT, "5_webots", "simulation", "my_project")
WORLDS_DIR = os.path.join(MY_PROJECT_DIR, "worlds")
DATA_DIR = os.path.join(REPO_ROOT, "5_webots", "optimization", "ga_planner_optimizer", "data")
MAIN_NAME = "track_main"
Circle = Tuple[float, float, float]

STEP_M = 0.1                # distance between centerline points; the progress tracker searches by point count
BRIDGE_KEEP_OFF_M = 0.6     # no robot starts this close to a ramp, the deck or the track below it
OBSTACLE_KEEP_OFF_M = 0.16  # nor with its middle this close to the edge of an obstacle
BOX_MAX_CIRCLES = 4         # a box counts as a row of up to so many circles
ROBOT_Z = 0.0275
ROBOT_NODE = re.compile(r"^(?:DEF \w+ )?only_front_tofs \{.*?^\}\n?", re.S | re.M)

# (DEF, name and role, where on the lap, body kg, wheel kg, hull width and length, badge colour)
# Place: share of the lap ahead of our start. Order as in GA_SCENARIOS: fastest first.
OPPONENTS = [
    ("MOVING_OBSTACLE", "opponent_400g", 0.75, 0.24, 0.04, 0.12, 0.165, "1.0 0.35 0.10"),
    ("MOVING_OBSTACLE_2", "opponent_500g", 0.50, 0.30, 0.05, 0.135, 0.185, "1.0 0.85 0.10"),
    ("MOVING_OBSTACLE_3", "opponent_700g", 0.25, 0.42, 0.07, 0.15, 0.203, "0.8 0.15 0.95"),
]
RIVALS = [
    ("MOVING_OBSTACLE", "rival_400g", 0.36, 0.24, 0.04, 0.12, 0.165, "1.0 0.35 0.10"),
    ("MOVING_OBSTACLE_2", "rival_450g", 0.32, 0.27, 0.045, 0.1275, 0.175, "1.0 0.85 0.10"),
    ("MOVING_OBSTACLE_3", "rival_500g", 0.28, 0.30, 0.05, 0.135, 0.185, "0.8 0.15 0.95"),
]


def wall_top(text: str, name: str) -> np.ndarray:
    """Top edge (x, y, z) of a wall, in driving order. The bottom edge stays on the floor beside a ramp."""
    m = re.search(r'name "%s".*?point \[([^\]]*)\]' % name, text, re.S)
    if not m:
        raise SystemExit(f"No {name} in this world; is it a Track Studio export?")
    pts = np.array(m[1].replace(",", " ").split(), dtype=float).reshape(-1, 3)
    return pts[len(pts) // 2:]


def own_robot(text: str) -> Tuple[str, float, float, float]:
    """Our robot's node in the world file, its x and y, and the direction it drives in (x axis = 0)."""
    own = [m[0] for m in ROBOT_NODE.finditer(text) if '"Folkrace"' in m[0]]
    if len(own) != 1:
        raise SystemExit("Expected exactly one robot named Folkrace.")
    x, y = (float(v) for v in re.search(r"translation ([-\d.]+) ([-\d.]+)", own[0]).groups())
    return own[0], x, y, float(re.search(r"rotation 0 0 1 ([-\d.]+)", own[0])[1]) + 0.5 * math.pi


def lap_walls(text: str) -> Tuple[np.ndarray, np.ndarray]:
    """Top edges of the left and right wall in the direction our robot starts in, whichever way the track was drawn."""
    left, right = wall_top(text, "track_left_wall"), wall_top(text, "track_right_wall")
    if len(left) != len(right):
        raise SystemExit("The walls do not have the same number of points, so the middle is unknown.")
    mid = 0.5 * (left + right)
    if np.hypot(*(mid[0] - mid[-1])[:2]) > 0.1:
        raise SystemExit("The track is not a closed loop.")
    _, x, y, yaw = own_robot(text)
    off = np.hypot(mid[:, 0] - x, mid[:, 1] - y) + 100.0 * (mid[:, 2] > mid[:, 2].min() + 0.03)  # it starts on the floor
    i = int(np.argmin(off))
    if off[i] > 0.5 * np.hypot(*(left[i] - right[i])[:2]):
        raise SystemExit("The robot does not start on the track.")
    along = mid[min(i + 2, len(mid) - 1)] - mid[max(i - 2, 0)]
    facing = (along[0] * math.cos(yaw) + along[1] * math.sin(yaw)) / np.hypot(along[0], along[1])
    if abs(facing) < 0.8:
        raise SystemExit("The robot starts facing a wall. Turn it along the track.")
    return (left, right) if facing > 0 else (right[::-1], left[::-1])


def obstacles(text: str) -> List[List[Circle]]:
    """The circles (x, y, radius) that cover each obstacle: one for a pillar, a row of them along a box."""
    out = []
    for m in re.finditer(r'name "(slalom_pillar|obstacle_box)_\d+"(.*?)\n\}', text, re.S):
        x, y = (float(v) for v in re.search(r"^  translation ([-\d.]+) ([-\d.]+)", m[2], re.M).groups())
        if m[1] == "slalom_pillar":
            out.append([(x, y, float(re.search(r"radius ([\d.]+)", m[2])[1]))])
            continue
        w, h = (float(v) for v in re.search(r"size ([\d.]+) ([\d.]+)", m[2]).groups())
        length, thick = max(w, h), min(w, h)
        n = max(1, min(BOX_MAX_CIRCLES, int(round(length / max(thick, 1e-3)))))
        r = 0.5 * math.hypot(length / n, thick)
        along = [(k + 0.5) * length / n - 0.5 * length for k in range(n)]
        out.append([(x + a, y, r) if w >= h else (x, y + a, r) for a in along])
    return out


def centerline(text: str) -> np.ndarray:
    """Rows x, y, height of the wall tops above those on the floor, yaw, start_ok, distance; one every STEP_M."""
    left, right = lap_walls(text)
    width = np.hypot(*(left - right)[:, :2].T)
    if width.max() - width.min() > 0.02:
        raise SystemExit(f"The track is {width.min():.2f} to {width.max():.2f} m wide; the walls do not match up.")
    mid = 0.5 * (left + right)
    mid[:, 2] -= mid[:, 2].min()
    mid = np.vstack([mid, mid[:1]])
    step = np.hypot(*np.diff(mid, axis=0)[:, :2].T)
    mid, step = mid[np.r_[True, step > 1e-6]], step[step > 1e-6]
    s = np.r_[0.0, np.cumsum(step)]
    at = np.linspace(0.0, s[-1], int(round(s[-1] / STEP_M)), endpoint=False)
    p = np.column_stack([np.interp(at, s, mid[:, k]) for k in range(3)])
    d = np.roll(p, -1, axis=0) - np.roll(p, 1, axis=0)
    yaw = np.arctan2(d[:, 1], d[:, 0])

    ok = np.ones(len(p), dtype=bool)
    raised = p[p[:, 2] > 0.03]
    for q in raised:
        ok &= np.hypot(p[:, 0] - q[0], p[:, 1] - q[1]) > BRIDGE_KEEP_OFF_M
    for x, y, r in itertools.chain(*obstacles(text)):
        ok &= np.hypot(p[:, 0] - x, p[:, 1] - y) - r > OBSTACLE_KEEP_OFF_M
    return np.column_stack([p, yaw, ok, at])


def check_bridge(text: str) -> None:
    """The ToF masking in vehicle_harness.py expects the bridge at the origin, along x."""
    deck = re.search(r"DEF BRIDGE_DECK_PHYSICS.*?translation ([-\d.]+) ([-\d.]+) [-\d.]+ rotation 0 0 1 ([-\d.]+) "
                     r"children \[ Box", text, re.S)
    if "BRIDGE_DECK_PHYSICS" in text and not (deck and all(abs(float(v)) < 0.01 for v in deck.groups())):
        raise SystemExit("The bridge is not at the origin along x; adapt _update_bridge_tof_visibility in "
                         "vehicle_harness.py first.")


def robot(line: np.ndarray, s0: float, spec: Tuple[Any, ...]) -> str:
    def_name, role, share, body, wheel, width, length, colour = spec
    free = line[line[:, 4] > 0]
    lap = line[-1, 5] + STEP_M
    gap = np.abs((free[:, 5] - s0 - share * lap + 0.5 * lap) % lap - 0.5 * lap)
    x, y, _, yaw, _, _ = free[int(np.argmin(gap))]
    return f"""DEF {def_name} only_front_tofs {{
  translation {x:.4f} {y:.4f} {ROBOT_Z}
  rotation 0 0 1 {math.remainder(yaw - 0.5 * math.pi, 2.0 * math.pi):.4f}
  name "{role}"
  controller "tof_path_planner"
  controllerArgs [
    "{role}"
  ]
  supervisor FALSE
  bodyMass {body}
  wheelMass {wheel}
  hullWidth {width}
  hullLength {length}
  badgeColor {colour}
}}
"""


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("world", help="the exported .wbt")
    ap.add_argument("--name", default=MAIN_NAME, help="add it under this name instead of replacing the main track")
    args = ap.parse_args()
    if not re.fullmatch(r"[a-z0-9_]+", args.name):
        raise SystemExit("--name: only small letters, digits and _")
    with open(args.world, encoding="utf-8") as f:
        text = f.read()

    check_bridge(text)
    line = centerline(text)
    own, x, y, _ = own_robot(text)
    s0 = line[int(np.argmin(np.hypot(line[:, 0] - x, line[:, 1] - y))), 5]
    text = ROBOT_NODE.sub("", text)
    text = re.sub(r"optimalThreadCount \d+", "optimalThreadCount 1", text)  # many worlds run side by side
    text = text.rstrip("\n") + "\n"

    csv_out = os.path.join(DATA_DIR, f"{args.name}_centerline.csv")
    with open(csv_out, "w", encoding="utf-8", newline="\n") as f:
        f.write("x_m,y_m,rise_m,yaw_rad,start_ok,dist_m\n")
        for r in line:
            f.write(f"{r[0]:.5f},{r[1]:.5f},{r[2]:.5f},{r[3]:.5f},{int(r[4])},{r[5]:.5f}\n")
    if args.name == MAIN_NAME:
        worlds = [("track_main.wbt", "Folkrace Main Track", OPPONENTS),
                  ("track_main_rivals.wbt", "Folkrace Main Track, Rivals", RIVALS)]
    else:
        worlds = [(f"{args.name}.wbt", f"Folkrace {args.name}", OPPONENTS)]
    for name, title, others in worlds:
        world = re.sub(r'title "[^"]*"', f'title "{title}"', text)
        with open(os.path.join(WORLDS_DIR, name), "w", encoding="utf-8", newline="\n") as f:
            f.write(world + own.rstrip("\n") + "\n" + "".join(robot(line, s0, o) for o in others))
        print(f"Wrote {name}")
    print(f"Lap {line[-1, 5] + STEP_M:.1f} m, {len(obstacles(text))} obstacles, "
          f"{100 * line[:, 4].mean():.0f}% of it can be a start place. Wrote {os.path.basename(csv_out)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
