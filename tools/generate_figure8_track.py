#!/usr/bin/env python3
"""
Generates a realistic 3D walled bridge-over-track Webots Figure-8 world
(track_figure8.wbt) and its matching centerline trajectory CSV
(figure8_trajectory.csv) strictly for IMU track-flow testing.

NOT VERIFIED:
  - This map was made by AI. Nobody has confirmed that the bridge and ramps are built correctly;
    the geometry below is the intent, not a checked result.
  - The simulated robot's suspension springs are not measured from the real car.
  - A triangle-mesh or box-chain collision deck made the car bounce on the ramp; the ramps now collide
    as heightfields. Checked with simulated IMU data over one lap, not against the real bridge.

Geometry:
  - Built from square track tiles (TILE); corridor width is 2 * HALF_W everywhere
  - Continuously walled off on BOTH sides along the entire lap (NO open X-crossing):
      * Red wall  = Left side of track throughout the entire lap
      * Blue wall = Right side of track throughout the entire lap
  - Pass 1 (Eastbound along y=0): flat tile -> ramp tile -> deck tile -> ramp tile -> flat tile.
      * Ramp: flat incline with a rounded foot and crest (bridge_z). The real ramp's shape and
        height have not been confirmed.
      * Ramp/bridge road surface is split into DEF BRIDGE_DECK_PHYSICS (collision-only,
        no visual Shape -> natively invisible to ToF Lidars) and DEF BRIDGE_DECK_VISUAL
        (visual-only, hidden from ToF Lidars via Supervisor setVisibility so ToFs always
        read clear max distance on ramps while remaining visible in Webots 3D GUI).
  - Pass 2 (Southbound along x=0):
      * Completely flat, continuously walled, passing beneath the bridge deck.
      * The crossing wall segment (x=+-HALF_W, y in [-HALF_W, +HALF_W]) is in
        DEF UNDERPASS_CROSSING_WALLS so horizontal ToFs on the invisible up-ramp cannot
        see through the ramp deck to hit the lower tunnel wall behind it.
  - NE lobe: 3x Left 90-deg turns (+270 deg total)
  - SW lobe: 3x Right 90-deg turns (-270 deg total)
  - Net yaw change per lap = 0.0 deg (critical test for Figure-8 loop closure)
  - Solo-only world (no opponents; strictly for track-flow testing)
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

# Bridge & corridor dimensions. The real track is built from square tiles, so every straight,
# corner, ramp and deck has to fit one.
TILE = 1.20
HALF_W = 0.50
TURN_R = TILE / 2.0  # a corner is one tile
ARM_LEN = 2.5 * TILE  # deck half-tile, ramp tile, flat tile; the corner tile starts here
BRIDGE_H = 0.32  # deck surface above the floor, as on the real track
DECK_THICK = 0.02
FLAT_HALF = TILE / 2.0  # deck is one tile
RAMP_LEN = TILE         # each ramp is one tile
RAMP_BLEND = 0.15       # length of the rounded foot and crest of a ramp
WALL_H_FLAT = 0.12
WALL_H_BRIDGE = 0.14
RAMP_END_X = FLAT_HALF + RAMP_LEN
START_X = -2.82


def bridge_z(x: float) -> float:
    """Elevation profile: a flat incline per ramp tile with a rounded foot and crest."""
    ax = abs(x)
    if ax <= FLAT_HALF:
        return BRIDGE_H
    if ax >= RAMP_END_X:
        return 0.0
    u = RAMP_END_X - ax  # distance from the foot of the ramp
    slope = BRIDGE_H / (RAMP_LEN - RAMP_BLEND)
    if u < RAMP_BLEND:
        return slope * u * u / (2.0 * RAMP_BLEND)
    if u > RAMP_LEN - RAMP_BLEND:
        return BRIDGE_H - slope * (RAMP_LEN - u) ** 2 / (2.0 * RAMP_BLEND)
    return slope * (u - RAMP_BLEND / 2.0)


def bridge_wall_height(x: float) -> float:
    """Wall height above track surface (smoothly 0.12 m flat -> 0.14 m on bridge)."""
    frac = bridge_z(x) / BRIDGE_H if BRIDGE_H > 0.0 else 0.0
    return WALL_H_FLAT + (WALL_H_BRIDGE - WALL_H_FLAT) * frac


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


def _flat_strip(pts_xy: List[Tuple[float, float]], z_bot: float = 0.0, z_top: float = WALL_H_FLAT) -> np.ndarray:
    """Converts a 2D polyline into an (N, 4) array of [x, y, z_bot, z_top] wall columns."""
    return np.array([[p[0], p[1], z_bot, z_top] for p in pts_xy], dtype=float)


def _eastbound_wall_strips(y_val: float, ds: float = 0.04) -> List[np.ndarray]:
    """
    Builds the 3 continuous wall strips along the Eastbound overpass straight at y = y_val:
      1. West approach + up-ramp  [-ARM_LEN, -FLAT_HALF]: solid embankment z in [0, z_road + h]
      2. Bridge deck span         [-FLAT_HALF, +FLAT_HALF]: parapet z in [H - thick, H + h_bridge]
      3. Down-ramp + East exit    [+FLAT_HALF, +ARM_LEN]: solid embankment z in [0, z_road + h]
    """
    strips: List[np.ndarray] = []

    # 1. West approach + up-ramp
    xs_w = np.linspace(-ARM_LEN, -FLAT_HALF, max(10, int(math.ceil((ARM_LEN - FLAT_HALF) / ds)) + 1))
    strips.append(np.array([[x, y_val, 0.0, bridge_z(x) + bridge_wall_height(x)] for x in xs_w], dtype=float))

    # 2. Bridge span parapet (leaves [0, BRIDGE_H - DECK_THICK] open tunnel underneath)
    xs_b = np.linspace(-FLAT_HALF, FLAT_HALF, max(8, int(math.ceil((2.0 * FLAT_HALF) / ds)) + 1))
    z_bot_b = BRIDGE_H - DECK_THICK
    z_top_b = BRIDGE_H + WALL_H_BRIDGE
    strips.append(np.array([[x, y_val, z_bot_b, z_top_b] for x in xs_b], dtype=float))

    # 3. Down-ramp + East exit
    xs_e = np.linspace(FLAT_HALF, ARM_LEN, max(10, int(math.ceil((ARM_LEN - FLAT_HALF) / ds)) + 1))
    strips.append(np.array([[x, y_val, 0.0, bridge_z(x) + bridge_wall_height(x)] for x in xs_e], dtype=float))

    return strips


def build_figure8_geometry() -> Tuple[np.ndarray, List[np.ndarray], List[np.ndarray], np.ndarray, np.ndarray]:
    """
    Returns:
      - centerline_3d: (N, 3) array of [x, y, z] along one closed lap
      - left_wall_strips: list of (M, 4) arrays [x, y, z_bot, z_top] (Red left wall)
      - right_wall_strips: list of (M, 4) arrays [x, y, z_bot, z_top] (Blue right wall)
      - underpass_east_strip: (K, 4) array (Red left wall of southbound underpass, x=+hw)
      - underpass_west_strip: (K, 4) array (Blue right wall of southbound underpass, x=-hw)
    """
    hw = HALF_W
    R = TURN_R
    arm = ARM_LEN
    far = arm + R
    r_in = R - hw
    r_out = R + hw

    # 1. Centerline starting at (START_X, 0.0) heading East (+X) over the bridge
    cl_xy: List[Tuple[float, float]] = [(START_X, 0.0)]
    cl_xy += _sample_line((START_X, 0.0), (arm, 0.0), ds=0.10)
    # NE lobe (3x Left 90-deg turns)
    cl_xy += _sample_arc(arm, R, R, -math.pi / 2, 0.0, ds=0.10)
    cl_xy += _sample_line((far, R), (far, arm), ds=0.10)
    cl_xy += _sample_arc(arm, arm, R, 0.0, math.pi / 2, ds=0.10)
    cl_xy += _sample_line((arm, far), (R, far), ds=0.10)
    cl_xy += _sample_arc(R, arm, R, math.pi / 2, math.pi, ds=0.10)
    # Straight South through underpass at z = 0
    n_pass1_and_ne = len(cl_xy)
    cl_xy += _sample_line((0.0, arm), (0.0, -arm), ds=0.10)
    # SW lobe (3x Right 90-deg turns)
    cl_xy += _sample_arc(-R, -arm, R, 0.0, -math.pi / 2, ds=0.10)
    cl_xy += _sample_line((-R, -far), (-arm, -far), ds=0.10)
    cl_xy += _sample_arc(-arm, -arm, R, -math.pi / 2, -math.pi, ds=0.10)
    cl_xy += _sample_line((-far, -arm), (-far, -R), ds=0.10)
    cl_xy += _sample_arc(-arm, -R, R, math.pi, math.pi / 2, ds=0.10)
    # Straight East back to (START_X, 0.0)
    cl_xy += _sample_line((-arm, 0.0), (START_X, 0.0), ds=0.10)
    cl_xy = cl_xy[:-1]  # remove duplicate closing point

    cl_3d = np.zeros((len(cl_xy), 3), dtype=float)
    for i, (px, py) in enumerate(cl_xy):
        # Only Pass 1 (Eastbound on y=0 before NE lobe) traverses the bridge;
        # Pass 2 (Southbound on x=0) is flat at z=0.
        if i < n_pass1_and_ne and abs(py) < 1e-4:
            pz = bridge_z(px)
        else:
            pz = 0.0
        cl_3d[i] = (px, py, pz)

    # 2. NE Lobe Inner Wall (Left wall / Red): (+arm, +hw) -> around NE inner -> (+hw, +hw)
    ne_in: List[Tuple[float, float]] = [(arm, hw)]
    ne_in += _sample_arc(arm, R, r_in, -math.pi / 2, 0.0, ds=0.04)
    ne_in += _sample_line((arm + r_in, R), (arm + r_in, arm), ds=0.04)
    ne_in += _sample_arc(arm, arm, r_in, 0.0, math.pi / 2, ds=0.04)
    ne_in += _sample_line((arm, arm + r_in), (R, arm + r_in), ds=0.04)
    ne_in += _sample_arc(R, arm, r_in, math.pi / 2, math.pi, ds=0.04)
    ne_in += _sample_line((hw, arm), (hw, hw), ds=0.04)

    # 3. NE Lobe Outer Wall (Right wall / Blue): (+arm, -hw) -> around NE outer -> (-hw, +hw)
    ne_out: List[Tuple[float, float]] = [(arm, -hw)]
    ne_out += _sample_arc(arm, R, r_out, -math.pi / 2, 0.0, ds=0.04)
    ne_out += _sample_line((arm + r_out, R), (arm + r_out, arm), ds=0.04)
    ne_out += _sample_arc(arm, arm, r_out, 0.0, math.pi / 2, ds=0.04)
    ne_out += _sample_line((arm, arm + r_out), (R, arm + r_out), ds=0.04)
    ne_out += _sample_arc(R, arm, r_out, math.pi / 2, math.pi, ds=0.04)
    ne_out += _sample_line((-hw, arm), (-hw, hw), ds=0.04)

    # 4. SW Lobe Outer Wall (Left wall / Red): (+hw, -hw) -> around SW outer -> (-arm, +hw)
    # Exact 180-deg point-reflection of ne_out, reversed to follow travel direction
    sw_out: List[Tuple[float, float]] = [(-p[0], -p[1]) for p in reversed(ne_out)]

    # 5. SW Lobe Inner Wall (Right wall / Blue): (-hw, -hw) -> around SW inner -> (-arm, -hw)
    # Exact 180-deg point-reflection of ne_in, reversed to follow travel direction
    sw_in: List[Tuple[float, float]] = [(-p[0], -p[1]) for p in reversed(ne_in)]

    # 6. Eastbound overpass walls (Left=Red at y=+hw, Right=Blue at y=-hw)
    eb_left = _eastbound_wall_strips(+hw, ds=0.04)
    eb_right = _eastbound_wall_strips(-hw, ds=0.04)

    left_wall_strips = eb_left + [_flat_strip(ne_in), _flat_strip(sw_out)]
    right_wall_strips = eb_right + [_flat_strip(ne_out), _flat_strip(sw_in)]

    # 7. Underpass crossing wall segments directly beneath the bridge span (x=+-hw, y in [-hw, +hw])
    up_east_xy: List[Tuple[float, float]] = [(hw, hw)] + _sample_line((hw, hw), (hw, -hw), ds=0.04)
    up_west_xy: List[Tuple[float, float]] = [(-hw, hw)] + _sample_line((-hw, hw), (-hw, -hw), ds=0.04)
    underpass_east_strip = _flat_strip(up_east_xy)
    underpass_west_strip = _flat_strip(up_west_xy)

    return cl_3d, left_wall_strips, right_wall_strips, underpass_east_strip, underpass_west_strip


def _build_wall_strips_geometry(strips: List[np.ndarray]) -> Tuple[str, str]:
    """Builds Coordinate point string and double-sided quad coordIndex for open 3D wall strips."""
    coords_bottom: List[str] = []
    coords_top: List[str] = []
    strip_offsets: List[Tuple[int, int]] = []
    total_pts = 0
    for pts in strips:
        n = len(pts)
        strip_offsets.append((total_pts, n))
        for p in pts:
            coords_bottom.append(f"{p[0]:.4f} {p[1]:.4f} {p[2]:.4f}")
            coords_top.append(f"{p[0]:.4f} {p[1]:.4f} {p[3]:.4f}")
        total_pts += n

    coord_str = ", ".join(coords_bottom + coords_top)
    idx_lines: List[str] = []
    for off, n in strip_offsets:
        for i in range(n - 1):
            i0 = off + i
            i1 = off + i + 1
            idx_lines.append(f"{i0}, {i1}, {i1 + total_pts}, {i0 + total_pts}, -1")
            idx_lines.append(f"{i0}, {i0 + total_pts}, {i1 + total_pts}, {i1}, -1")
    index_str = ", ".join(idx_lines)
    return coord_str, index_str


def _build_wall_solid(strips: List[np.ndarray], name: str, color_str: str, def_name: str = "") -> str:
    """Builds a single IndexedFaceSet Solid containing one or more 3D wall strips."""
    coord_str, index_str = _build_wall_strips_geometry(strips)
    prefix = f"DEF {def_name} " if def_name else ""
    return f"""{prefix}Solid {{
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


def _build_underpass_crossing_solid(east_strip: np.ndarray, west_strip: np.ndarray) -> str:
    """
    Builds DEF UNDERPASS_CROSSING_WALLS with matching Red (East/Left) and Blue (West/Right)
    visual shapes and unified boundingObject. Hidden from ToF Lidars only while on the
    upper bridge/ramp corridor so horizontal ToFs never see through the invisible ramp deck.
    """
    c_east, i_east = _build_wall_strips_geometry([east_strip])
    c_west, i_west = _build_wall_strips_geometry([west_strip])
    c_both, i_both = _build_wall_strips_geometry([east_strip, west_strip])
    return f"""DEF UNDERPASS_CROSSING_WALLS Solid {{
  children [
    Shape {{
      appearance PBRAppearance {{
        baseColor 0.95 0.15 0.35
        roughness 0.5
        metalness 0.1
      }}
      geometry IndexedFaceSet {{
        coord Coordinate {{
          point [ {c_east} ]
        }}
        coordIndex [ {i_east} ]
      }}
    }}
    Shape {{
      appearance PBRAppearance {{
        baseColor 0.20 0.60 0.95
        roughness 0.5
        metalness 0.1
      }}
      geometry IndexedFaceSet {{
        coord Coordinate {{
          point [ {c_west} ]
        }}
        coordIndex [ {i_west} ]
      }}
    }}
  ]
  name "underpass_crossing_walls"
  contactMaterial "wall"
  boundingObject IndexedFaceSet {{
    coord Coordinate {{
      point [ {c_both} ]
    }}
    coordIndex [ {i_both} ]
  }}
}}"""


def _build_bridge_deck_solids(dx: float = 0.04) -> Tuple[str, str]:
    """
    Builds the bridge + ramp surface from x = -RAMP_END_X to +RAMP_END_X:
      - DEF BRIDGE_DECK_PHYSICS: heightfields + box, boundingObject ONLY (no visual Shape -> 100% invisible to ToFs)
      - DEF BRIDGE_DECK_VISUAL:  visual Shape ONLY (no boundingObject; hidden from ToFs via
                                 Supervisor setVisibility while visible in Webots 3D GUI)
    """
    n_x = max(40, int(math.ceil((2.0 * RAMP_END_X) / dx)) + 1)
    xs = np.linspace(-RAMP_END_X, RAMP_END_X, n_x)
    y_min = -(HALF_W + 0.015)
    y_max = +(HALF_W + 0.015)

    # Vertex indexing per slice i in [0, n_x - 1]:
    #   4*i + 0: (x, y_min, z_top)
    #   4*i + 1: (x, y_max, z_top)
    #   4*i + 2: (x, y_min, z_bot)
    #   4*i + 3: (x, y_max, z_bot)
    pts: List[str] = []
    for x in xs:
        zt = bridge_z(float(x))
        zb = zt - DECK_THICK
        pts.append(f"{x:.4f} {y_min:.4f} {zt:.4f}")
        pts.append(f"{x:.4f} {y_max:.4f} {zt:.4f}")
        pts.append(f"{x:.4f} {y_min:.4f} {zb:.4f}")
        pts.append(f"{x:.4f} {y_max:.4f} {zb:.4f}")

    idxs: List[str] = []
    for i in range(n_x - 1):
        a = 4 * i
        b = 4 * (i + 1)
        # Top surface (+Z outward normal)
        idxs.append(f"{a + 0}, {b + 0}, {b + 1}, {a + 1}, -1")
        # Bottom surface (-Z outward normal)
        idxs.append(f"{a + 2}, {a + 3}, {b + 3}, {b + 2}, -1")
        # South side (-Y outward normal)
        idxs.append(f"{a + 2}, {b + 2}, {b + 0}, {a + 0}, -1")
        # North side (+Y outward normal)
        idxs.append(f"{a + 1}, {b + 1}, {b + 3}, {a + 3}, -1")

    # End caps (-X and +X)
    idxs.append("0, 1, 3, 2, -1")
    e = 4 * (n_x - 1)
    idxs.append(f"{e + 0}, {e + 2}, {e + 3}, {e + 1}, -1")

    coord_str = ", ".join(pts)
    index_str = ", ".join(idxs)

    # Collision surface: a heightfield per ramp and one box for the flat deck. A triangle mesh or a
    # chain of boxes makes the wheels catch on the joints and bounce.
    wall_to_wall = y_max - y_min
    n_ramp = int(round(RAMP_LEN / dx)) + 1
    ramp_dx = RAMP_LEN / (n_ramp - 1)
    ramps: List[str] = []
    for x0 in (-RAMP_END_X, FLAT_HALF):
        row = " ".join(f"{bridge_z(x0 + i * ramp_dx):.5f}" for i in range(n_ramp))
        ramps.append(
            f"Pose {{ translation {x0:.5f} {y_min:.4f} 0 children [ ElevationGrid {{ "
            f"xDimension {n_ramp} xSpacing {ramp_dx:.6f} yDimension 2 ySpacing {wall_to_wall:.4f} "
            f"height [ {row} {row} ] }} ] }}"
        )
    ramp_str = "\n      ".join(ramps)

    physics_solid = f"""DEF BRIDGE_DECK_PHYSICS Solid {{
  name "bridge_deck_physics"
  contactMaterial "default"
  boundingObject Group {{
    children [
      Pose {{ translation 0 0 {BRIDGE_H - DECK_THICK / 2.0:.4f} children [ Box {{ size {2.0 * FLAT_HALF:.4f} {wall_to_wall:.4f} {DECK_THICK:.4f} }} ] }}
      {ramp_str}
    ]
  }}
}}"""

    visual_solid = f"""DEF BRIDGE_DECK_VISUAL Solid {{
  children [
    Shape {{
      appearance PBRAppearance {{
        baseColor 0.14 0.18 0.26
        roughness 0.75
        metalness 0.15
      }}
      geometry IndexedFaceSet {{
        coord Coordinate {{
          point [ {coord_str} ]
        }}
        coordIndex [ {index_str} ]
      }}
    }}
  ]
  name "bridge_deck_visual"
}}"""
    return physics_solid, visual_solid


def generate_all():
    cl_3d, left_strips, right_strips, up_east, up_west = build_figure8_geometry()

    # Save trajectory CSV matching cyan_champion_trajectory.csv columns:
    # x,y,v,theta,omega,s,t,kappa
    diffs = np.diff(np.vstack([cl_3d, cl_3d[0:1]]), axis=0)
    seg_lens = np.sqrt(diffs[:, 0] ** 2 + diffs[:, 1] ** 2 + diffs[:, 2] ** 2)
    s_cum = np.concatenate([[0.0], np.cumsum(seg_lens[:-1])])
    total_len = float(np.sum(seg_lens))
    thetas = np.arctan2(diffs[:, 1], diffs[:, 0])

    os.makedirs(os.path.dirname(CSV_OUT), exist_ok=True)
    with open(CSV_OUT, "w", encoding="utf-8") as f:
        f.write("x,y,v,theta,omega,s,t,kappa\n")
        for i in range(len(cl_3d)):
            f.write(
                f"{cl_3d[i, 0]:.5f},{cl_3d[i, 1]:.5f},2.50000,{thetas[i]:.5f},0.00000,{s_cum[i]:.5f},{s_cum[i]/2.5:.5f},0.00000\n"
            )

    wall_left_wbt = _build_wall_solid(left_strips, "track_left_wall", "0.95 0.15 0.35")
    wall_right_wbt = _build_wall_solid(right_strips, "track_right_wall", "0.20 0.60 0.95")
    wall_underpass_wbt = _build_underpass_crossing_solid(up_east, up_west)
    bridge_phys_wbt, bridge_vis_wbt = _build_bridge_deck_solids(dx=0.04)

    wbt = f"""#VRML_SIM R2025a utf8

EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/objects/backgrounds/protos/TexturedBackground.proto"
EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/objects/backgrounds/protos/TexturedBackgroundLight.proto"
EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/objects/floors/protos/RectangleArena.proto"
EXTERNPROTO "../protos/only_front_tofs.proto"

WorldInfo {{
  info [
    "Folkrace 3D Bridge-Over-Track Figure-8 World (0 deg net yaw per lap, always walled off, track-flow testing only)"
    "Coordinate System: ENU (East-North-Up Standard, Z is Elevation)"
    "UNVERIFIED MAP: the bridge and ramps were built by AI and nobody has confirmed that they are correct"
    "Simulated suspension is not measured from the real car. Do not trust jumps or rollovers on the ramp"
  ]
  title "Folkrace Figure-8 Bridge Track"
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
  orientation -0.38 0.32 0.87 1.35
  position -4.2 -6.8 6.4
}}
TexturedBackground {{
  texture "dusk"
}}
TexturedBackgroundLight {{
  luminosity 1.2
  castShadows FALSE
}}
DEF TRACK_FLOOR RectangleArena {{
  floorSize 16 16
  floorTileSize 1 1
  floorAppearance PBRAppearance {{
    baseColor 0.08 0.1 0.15
    roughness 0.8
  }}
}}
{bridge_phys_wbt}
{bridge_vis_wbt}
{wall_left_wbt}
{wall_right_wbt}
{wall_underpass_wbt}
DEF START_FINISH_LINE Pose {{
  translation {START_X:.2f} 0.00 0.002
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
  translation {START_X:.2f} 0.00 0.0275
  rotation 0 0 1 -1.5707953071795862
  name "Folkrace"
  controller "tof_path_planner"
  supervisor TRUE
}}
"""

    os.makedirs(os.path.dirname(WORLD_OUT), exist_ok=True)
    with open(WORLD_OUT, "w", encoding="utf-8") as f:
        f.write(wbt)

    # Verify 3D Z-aware wall clearance along entire centerline
    all_wall_cols = np.vstack(left_strips + right_strips + [up_east, up_west])
    min_clear = 999.0
    for p in cl_3d:
        # Robot chassis occupies [p[2] + 0.0275, p[2] + 0.1225]
        z_lo = p[2] + 0.0275
        z_hi = p[2] + 0.1225
        mask = (all_wall_cols[:, 2] <= z_hi) & (all_wall_cols[:, 3] >= z_lo)
        d = float(np.min(np.hypot(all_wall_cols[mask, 0] - p[0], all_wall_cols[mask, 1] - p[1])))
        if d < min_clear:
            min_clear = d

    max_slope_deg = math.degrees(math.atan(BRIDGE_H / (RAMP_LEN - RAMP_BLEND)))
    min_r_vert = RAMP_BLEND * (RAMP_LEN - RAMP_BLEND) / BRIDGE_H
    print(f"[OK] Generated {WORLD_OUT}")
    print(f"[OK] Generated {CSV_OUT} ({len(cl_3d)} pts, lap length = {total_len:.3f} m)")
    print(f"     Bridge height = {BRIDGE_H:.2f} m (underside clearance = {BRIDGE_H - DECK_THICK:.2f} m)")
    print(f"     Max ramp pitch = {max_slope_deg:.2f} deg | Min vertical R = {min_r_vert:.2f} m")
    print(f"     Min 3D Z-aware centerline-to-wall clearance = {min_clear:.3f} m (expected ~0.500 m)")


if __name__ == "__main__":
    generate_all()
