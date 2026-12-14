"""
What the brain knows about other robots and the track, for the GUIs and the flight log.

race_state(): small numbers, every frame (the .flog needs them at the full rate). race_drawing(): points to draw, only
for a frame that is shown. Both only read: nothing here changes how the car drives.

Points are in the frame of the costmap: the car where the ToF frame was measured, +X right, +Y forward, metres.
"""

import math
from typing import Any, Dict, List, Optional

import numpy as np

try:
    from . import planner_config as cfg
    from .stuck_recovery_manager import StuckRecoveryState
except ImportError:
    import planner_config as cfg
    from stuck_recovery_manager import StuckRecoveryState

Points = List[Optional[List[float]]]  # None = a gap in the line
_LINE_STATES = {-1: "BLOCKED", -2: "SHIELD"}
_WALLS_BEHIND = int(round(cfg.STRIP_BEHIND_M / cfg.STRIP_STEP_M))
_WALLS_AHEAD = int(round(cfg.STRIP_AHEAD_M / cfg.STRIP_STEP_M))


def empty_race_state() -> Dict[str, Any]:
    """For frames in which the brain did not run."""
    return {"braking": False, "moving_s": 0.0, "braked_s": 0.0, "path_scout": None, "walls": None, "lap_robot": None,
            "map": None}


def _line_state(brain: Any) -> str:
    """GUIDES = the planner keeps to the known line, DRIVES = it drives the line itself, BLOCKED / SHIELD = why not."""
    if brain.line_use or brain.line_guide or not brain.known_track.good:
        return brain.line_use
    if brain.recovery_manager.state != StuckRecoveryState.NORMAL_DRIVE:
        return ""
    return _LINE_STATES.get(brain.planner.line_state, "")


def race_state(brain: Any) -> Dict[str, Any]:
    strip, robot, track = brain.opponent_detector.strip, brain.lap_robot, brain.known_track
    out = empty_race_state()
    out.update(
        braking=brain.braking_for_robot,
        moving_s=round(brain.moving_test._moves_s, 2),
        braked_s=round(brain.moving_test._braked_s, 2),
        path_scout=bool(brain.gap_scout.use_path_scout),
        walls={
            "located": bool(strip.located),
            "trusted": bool(strip.trusted),
            # laps that saw the walls around the car
            "laps": int(strip.laps_seen[max(0, strip.i - _WALLS_BEHIND):strip.i + _WALLS_AHEAD].max()) if strip.located else 0,
        },
    )
    if robot.found:
        out["lap_robot"] = {"gap": round(robot.gap, 2), "side": round(robot.side, 2), "speed": round(robot.speed, 2),
                            "unseen_s": round(robot.unseen_s, 2)}
    if track is not None:
        x, y, yaw, scale = track.state.tolist()
        out["map"] = {
            "located": bool(track.located), "good": bool(track.good), "fit": round(float(track.fit), 2),
            "strikes": int(track.strikes), "searches": int(track.searches), "place": int(track.place),
            "places": int(track.n), "pose": [round(x, 3), round(y, 3), round(yaw, 4)], "wheel_scale": round(scale, 4),
            "line": _line_state(brain), "true_place": bool(track.true_mode),
        }
    return out


def _seen_from(pts: np.ndarray, x: float, y: float, yaw: float) -> Points:
    """Points of a map in the frame of a car at x, y, yaw."""
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = pts[:, 0] - x, pts[:, 1] - y
    rows = np.round(np.stack([c * dx + s * dy, -s * dx + c * dy], 1), 3).tolist()
    return [None if math.isnan(p[0]) else p for p in rows]


def race_drawing(brain: Any) -> Dict[str, Any]:
    """Known racing line, known walls and pillars, learned walls, the followed robot. Only what there is."""
    out: Dict[str, Any] = {}
    strip, robot, track = brain.opponent_detector.strip, brain.lap_robot, brain.known_track
    if strip.trusted:
        a, b = max(0, strip.i - _WALLS_BEHIND), min(strip.n, strip.i + _WALLS_AHEAD)
        yaw = brain.pose_tracker.pose_history[0][2] - brain.pose_tracker.imu_frame_offset
        sides = [np.where(strip.laps_seen[a:b, k, None] >= cfg.STRIP_MIN_LAPS, strip._wall_pts[a:b, k], math.nan)
                 for k in (0, 1)]
        out["learned_walls"] = [_seen_from(p, strip.x, strip.y, yaw) for p in sides]
    if track is not None and track.located:
        x, y, yaw, _ = track.state.tolist()
        near = np.arange(track.place - cfg.LAP_ROBOT_PLACES_BEHIND, track.place + cfg.KNOWN_PLACES_AHEAD) % track.n
        ahead = np.arange(track.i_line - 1, track.i_line + cfg.KNOWN_LINE_POINTS) % len(track.line)
        out["known_walls"] = [_seen_from(side[near], x, y, yaw) for side in (track.left, track.right)]
        out["known_line"] = _seen_from(track.line[ahead, :2], x, y, yaw)
        if len(track.pillars):
            # Pillars of another level of the track (bridge) are left out: only those beside the places in view
            gap = np.hypot(track.pillars[:, None, 0] - track.mid[near, 0], track.pillars[:, None, 1] - track.mid[near, 1])
            shown = track.pillars[gap.min(1) < 0.5 * np.hypot(*(track.left[near] - track.right[near]).T).max()]
            out["known_pillars"] = [p + [round(r, 3)] for p, r in zip(_seen_from(shown, x, y, yaw), shown[:, 2].tolist())]
        if robot.found:
            i = int(round(robot.way / track.step_m)) % track.n
            at = track.mid[i] + robot.side * robot._left[i]
            out["lap_robot_at"] = _seen_from(at[None], x, y, yaw)[0]
    return out


def race_line(opponents: List[Dict[str, Any]], race: Dict[str, Any]) -> str:
    """One short line for overlays and terminals."""
    sure = sorted((o for o in opponents if o["sure"]), key=lambda o: o["dist"])
    parts = ["robot: none"]
    if sure:
        o = sure[0]
        parts = [f"robot: {o['dist']:.2f}m {'oncoming' if o['oncoming'] else format(o['speed'], '.1f') + 'm/s'}"
                 + (f" ({len(sure)} seen)" if len(sure) > 1 else "")]
    if race["braking"]:
        parts.append("BRAKING FOR ROBOT")
    if race["walls"] is not None:
        parts.append("learned walls: " + ("used" if race["walls"]["trusted"] else "no"))
    track = race["map"]
    if track is None:
        parts.append("no map")
    else:
        line = {"GUIDES": "line guides", "DRIVES": "on line", "BLOCKED": "line blocked", "SHIELD": "line blocked"}
        parts.append(f"map: {track['fit'] * 100:.0f}% " + (line.get(track["line"], "line off") if track["good"] else "place lost"))
    if race["lap_robot"] is not None:
        parts.append(f"next robot on the lap: {race['lap_robot']['gap']:.1f}m")
    return " | ".join(parts)
