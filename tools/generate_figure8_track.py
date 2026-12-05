#!/usr/bin/env python3
"""
Generates a watertight Webots Figure-8 racing world (track_figure8.wbt) and its
matching centerline trajectory CSV (figure8_trajectory.csv) for multi-lap IMU
track-flow testing and GA validation.

Geometry:
  - 1.00 m corridor width, 0.12 m wall height (matches track_racing.wbt)
  - Central 90-degree X-intersection at (0.0, 0.0) traversed twice per lap:
      Pass 1: East (+X, heading 0 deg)
      Pass 2: South (-Y, heading -90 deg)
  - NE lobe: 3x Left 90-deg turns (+270 deg total)
  - SW lobe: 3x Right 90-deg turns (-270 deg total)
  - Net yaw change per lap = 0.0 deg (critical test for Figure-8 loop closure)
  - Total centerline lap length ~ 21.40 m
"""

import math
import os
from typing import List, Tuple
import numpy as np

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WORLD_OUT = os.path.join(
    REPO_ROOT, "5_webots", "simulation", "my_project", "worlds", "track_figure8.wbt"
)
CSV_OUT = os.path.join(
    REPO_ROOT, "5_webots", "optimization", "ga_planner_optimizer", "data", "figure8_trajectory.csv"
)


def _sample_line(p0: Tuple[float, float], p1: Tuple[float, float], ds: float = 0.04) -> List[Tuple[float, float]]:
    L = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
    n = max(2, int(math.ceil(L / ds)))
    return [
        (p0[0] + (p1[0] - p0[0]) * (i / n), p0[1] + (p1[1] - p0[1]) * (i / n))
        for i in range(1, n + 1)
    ]


def _sample_arc(
    cx: float, cy: float, r: float, a0: float, a1: float, ds: float = 0.04
) -> List[Tuple[float, float]]:
    arc_len = abs(a1 - a0) * r
    n = max(8, int(math.ceil(arc_len / ds)))
    return [
        (cx + r * math.cos(a0 + (a1 - a0) * (i / n)), cy + r * math.sin(a0 + (a1 - a0) * (i / n)))
        for i in range(1, n + 1)
    ]


def build_figure8_geometry() -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """
    Returns (centerline, outer_wall, island_ne, island_sw) as (N, 2) arrays.
    Parameters:
      half_w = 0.50 m (track width 1.00 m)
      R = 0.70 m (centerline turn radius; inner wall r=0.20 m, outer wall r=1.20 m)
      L_arm = 2.20 m (distance from origin to start of lobe turns)
    """
    hw = 0.50
    R = 0.70
    arm = 2.20
    # Lobe outer centerline coordinate: arm + R = 2.90 m
    far = arm + R  # 2.90
    r_in = R - hw   # 0.20
    r_out = R + hw  # 1.20

    # 1. Centerline starting at (-1.50, 0.0) heading East (+X)
    cl: List[Tuple[float, float]] = [(-1.50, 0.0)]
    cl += _sample_line((-1.50, 0.0), (arm, 0.0), ds=0.10)
    # NE lobe (3x Left 90-deg turns)
    cl += _sample_arc(arm, R, R, -math.pi / 2, 0.0, ds=0.10)
    cl += _sample_line((far, R), (far, arm), ds=0.10)
    cl += _sample_arc(arm, arm, R, 0.0, math.pi / 2, ds=0.10)
    cl += _sample_line((arm, far), (R, far), ds=0.10)
    cl += _sample_arc(R, arm, R, math.pi / 2, math.pi, ds=0.10)
    # Straight South through (0, 0)
    cl += _sample_line((0.0, arm), (0.0, -arm), ds=0.10)
    # SW lobe (3x Right 90-deg turns)
    cl += _sample_arc(-R, -arm, R, 0.0, -math.pi / 2, ds=0.10)
    cl += _sample_line((-R, -far), (-arm, -far), ds=0.10)
    cl += _sample_arc(-arm, -arm, R, -math.pi / 2, -math.pi, ds=0.10)
    cl += _sample_line((-far, -arm), (-far, -R), ds=0.10)
    cl += _sample_arc(-arm, -R, R, math.pi, math.pi / 2, ds=0.10)
    # Straight East back to (-1.50, 0.0)
    cl += _sample_line((-arm, 0.0), (-1.50, 0.0), ds=0.10)
    # Remove duplicate closing point
    cl_arr = np.array(cl[:-1], dtype=float)

    # 2. NE Inner Island (closed loop inside NE lobe: x in [0.5, 2.4], y in [0.5, 2.4])
    # Starts at (0.50, 0.50) and goes CCW around the island
    ne: List[Tuple[float, float]] = [(hw, hw)]
    ne += _sample_line((hw, hw), (arm, hw), ds=0.04)
    ne += _sample_arc(arm, R, r_in, -math.pi / 2, 0.0, ds=0.04)
    ne += _sample_line((arm + r_in, R), (arm + r_in, arm), ds=0.04)
    ne += _sample_arc(arm, arm, r_in, 0.0, math.pi / 2, ds=0.04)
    ne += _sample_line((arm, arm + r_in), (R, arm + r_in), ds=0.04)
    ne += _sample_arc(R, arm, r_in, math.pi / 2, math.pi, ds=0.04)
    ne += _sample_line((hw, arm), (hw, hw), ds=0.04)
    ne_arr = np.array(ne[:-1], dtype=float)

    # 3. SW Inner Island (mirrored: x in [-2.4, -0.5], y in [-2.4, -0.5])
    sw_arr = -ne_arr.copy()

    # 4. Outer Perimeter Wall (single closed loop wrapping both lobes)
    # Trace CCW starting at (+0.50, -0.50) -> East along y=-0.50 -> around NE lobe ->
    # down x=-0.50 to (-0.50, +0.50) -> West along y=+0.50 -> around SW lobe ->
    # up x=+0.50 back to (+0.50, -0.50)
    out: List[Tuple[float, float]] = [(hw, -hw)]
    out += _sample_line((hw, -hw), (arm, -hw), ds=0.04)
    out += _sample_arc(arm, R, r_out, -math.pi / 2, 0.0, ds=0.04)
    out += _sample_line((arm + r_out, R), (arm + r_out, arm), ds=0.04)
    out += _sample_arc(arm, arm, r_out, 0.0, math.pi / 2, ds=0.04)
    out += _sample_line((arm, arm + r_out), (R, arm + r_out), ds=0.04)
    out += _sample_arc(R, arm, r_out, math.pi / 2, math.pi, ds=0.04)
    out += _sample_line((-hw, arm), (-hw, hw), ds=0.04)
    out += _sample_line((-hw, hw), (-arm, hw), ds=0.04)
    out += _sample_arc(-arm, -R, r_out, math.pi / 2, math.pi, ds=0.04)
    out += _sample_line((-(arm + r_out), -R), (-(arm + r_out), -arm), ds=0.04)
    out += _sample_arc(-arm, -arm, r_out, math.pi, 1.5 * math.pi, ds=0.04)
    out += _sample_line((-arm, -(arm + r_out)), (-R, -(arm + r_out)), ds=0.04)
    out += _sample_arc(-R, -arm, r_out, 1.5 * math.pi, 2.0 * math.pi, ds=0.04)
    out += _sample_line((hw, -arm), (hw, -hw), ds=0.04)
    out_arr = np.array(out[:-1], dtype=float)

    return cl_arr, out_arr, ne_arr, sw_arr


def _build_multi_loop_wall(
    loops: List[np.ndarray], name: str, color_str: str, wall_height: float = 0.12
) -> str:
    """Builds a single IndexedFaceSet Solid containing one or more closed wall loops."""
    coords_bottom: List[str] = []
    coords_top: List[str] = []
    loop_offsets: List[Tuple[int, int]] = []
    total_pts = 0
    for pts in loops:
        n = len(pts)
        loop_offsets.append((total_pts, n))
        for p in pts:
            coords_bottom.append(f"{p[0]:.4f} {p[1]:.4f} 0.0000")
            coords_top.append(f"{p[0]:.4f} {p[1]:.4f} {wall_height:.4f}")
        total_pts += n

    coord_str = ", ".join(coords_bottom + coords_top)
    idx_lines: List[str] = []
    for off, n in loop_offsets:
        for i in range(n):
            i0 = off + i
            i1 = off + ((i + 1) % n)
            idx_lines.append(f"{i0}, {i1}, {i1 + total_pts}, {i0 + total_pts}, -1")
            idx_lines.append(f"{i0}, {i0 + total_pts}, {i1 + total_pts}, {i1}, -1")
    index_str = ", ".join(idx_lines)

    return f"""Solid {{
  children [
    Shape {{
      appearance PBRAppearance {{
        baseColor {color_str}
        roughness 0.5
        metalness 0.1
      }}
      geometry IndexedFaceSet {{
        coord Coordinate {{
          point [ {coord_str} ]
        }}
        coordIndex [ {index_str} ]
      }}
    }}
  ]
  name "{name}"
  contactMaterial "wall"
  boundingObject IndexedFaceSet {{
    coord Coordinate {{
      point [ {coord_str} ]
    }}
    coordIndex [ {index_str} ]
  }}
}}"""


def generate_all():
    cl, outer_wall, island_ne, island_sw = build_figure8_geometry()

    # Save trajectory CSV matching cyan_champion_trajectory.csv columns:
    # x,y,v,theta,omega,s,t,kappa
    diffs = np.diff(np.vstack([cl, cl[0:1]]), axis=0)
    seg_lens = np.hypot(diffs[:, 0], diffs[:, 1])
    s_cum = np.concatenate([[0.0], np.cumsum(seg_lens[:-1])])
    total_len = float(np.sum(seg_lens))
    thetas = np.arctan2(diffs[:, 1], diffs[:, 0])

    os.makedirs(os.path.dirname(CSV_OUT), exist_ok=True)
    with open(CSV_OUT, "w", encoding="utf-8") as f:
        f.write("x,y,v,theta,omega,s,t,kappa\n")
        for i in range(len(cl)):
            f.write(
                f"{cl[i, 0]:.5f},{cl[i, 1]:.5f},2.50000,{thetas[i]:.5f},0.00000,{s_cum[i]:.5f},{s_cum[i]/2.5:.5f},0.00000\n"
            )

    wall_outer_wbt = _build_multi_loop_wall([outer_wall], "track_left_wall", "0.95 0.15 0.35", 0.12)
    wall_islands_wbt = _build_multi_loop_wall([island_ne, island_sw], "track_right_wall", "0.20 0.60 0.95", 0.12)

    wbt = f"""#VRML_SIM R2025a utf8

EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/objects/backgrounds/protos/TexturedBackground.proto"
EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/objects/backgrounds/protos/TexturedBackgroundLight.proto"
EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/objects/floors/protos/RectangleArena.proto"
EXTERNPROTO "../protos/only_front_tofs.proto"

WorldInfo {{
  info [
    "Folkrace Figure-8 Track World (0 deg net yaw per lap, central X-crossing)"
    "Coordinate System: ENU (East-North-Up Standard, Z is Elevation)"
  ]
  title "Folkrace Figure-8 Track"
  basicTimeStep 8.333333
  optimalThreadCount 4
  contactProperties [
    ContactProperties {{
      material1 "tire"
      coulombFriction [
        0.8
      ]
      bounce 0
      softERP 0.35
    }}
    ContactProperties {{
      material1 "tire"
      material2 "wall"
      coulombFriction [
        0.6
      ]
      bounce 0
      softERP 0.3
      softCFM 0.0005
    }}
    ContactProperties {{
      material1 "chassis"
      material2 "wall"
      coulombFriction [
        0.25
      ]
      bounce 0
    }}
    ContactProperties {{
      material1 "chassis"
      coulombFriction [
        0.25
      ]
      bounce 0
    }}
    ContactProperties {{
      material1 "chassis"
      material2 "chassis"
      coulombFriction [
        0.15
      ]
      bounce 0.05
    }}
    ContactProperties {{
      material1 "tire"
      material2 "chassis"
      coulombFriction [
        0.25
      ]
      bounce 0.02
    }}
  ]
}}
Viewpoint {{
  orientation 0.0 0.0 1.0 0.0
  position 0.0 -7.5 8.5
}}
TexturedBackground {{
  texture "dusk"
}}
TexturedBackgroundLight {{
  luminosity 1.2
  castShadows FALSE
}}
RectangleArena {{
  floorSize 16 16
  floorTileSize 1 1
  floorAppearance PBRAppearance {{
    baseColor 0.08 0.1 0.15
    roughness 0.8
  }}
}}
{wall_outer_wbt}
{wall_islands_wbt}
Pose {{
  translation -1.50 0.00 0.002
  children [
    Shape {{
      appearance PBRAppearance {{
        baseColor 0 1 0.55
        roughness 0.4
      }}
      geometry Box {{
        size 0.08 1 0.003
      }}
    }}
  ]
}}
only_front_tofs {{
  translation -1.50 0.00 0.0275
  rotation 0 0 1 -1.5707953071795862
  name "Folkrace"
  controller "tof_path_planner"
  supervisor TRUE
}}
DEF MOVING_OBSTACLE only_front_tofs {{
  translation 2.90 1.45 0.0275
  rotation 0 0 1 0.0
  name "opponent_fast_light"
  controller "tof_path_planner"
  controllerArgs [
    "opponent_fast_light"
  ]
  supervisor FALSE
  bodyMass 0.24
  wheelMass 0.04
  motorMaxTorque 0.14
  motorMaxVel 125.0
  badgeColor 1.0 0.35 0.10
}}
DEF MOVING_OBSTACLE_2 only_front_tofs {{
  translation 0.00 -1.20 0.0275
  rotation 0 0 1 3.141592653589793
  name "opponent_reactive_light"
  controller "tof_path_planner"
  controllerArgs [
    "opponent_reactive_light"
  ]
  supervisor FALSE
  bodyMass 0.22
  wheelMass 0.04
  motorMaxTorque 0.12
  motorMaxVel 105.0
  badgeColor 1.0 0.85 0.10
}}
DEF MOVING_OBSTACLE_3 only_front_tofs {{
  translation -2.90 -1.45 0.0275
  rotation 0 0 1 0.0
  name "opponent_heavy_tank"
  controller "tof_path_planner"
  controllerArgs [
    "opponent_heavy_tank"
  ]
  supervisor FALSE
  bodyMass 0.6
  wheelMass 0.1
  motorMaxTorque 0.3
  motorMaxVel 65.0
  badgeColor 0.8 0.15 0.95
}}
"""

    os.makedirs(os.path.dirname(WORLD_OUT), exist_ok=True)
    with open(WORLD_OUT, "w", encoding="utf-8") as f:
        f.write(wbt)

    # Verify clearance along entire centerline against walls
    all_walls = np.vstack([outer_wall, island_ne, island_sw])
    min_clear = min(
        float(np.min(np.hypot(all_walls[:, 0] - p[0], all_walls[:, 1] - p[1])))
        for p in cl
    )
    print(f"[OK] Generated {WORLD_OUT}")
    print(f"[OK] Generated {CSV_OUT} ({len(cl)} pts, lap length = {total_len:.3f} m)")
    print(f"     Min centerline-to-wall clearance = {min_clear:.3f} m (expected ~0.500 m)")


if __name__ == "__main__":
    generate_all()
