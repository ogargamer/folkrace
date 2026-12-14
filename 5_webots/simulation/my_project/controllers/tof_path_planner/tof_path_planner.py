"""
================================================================================
  UNIFIED FOLKRACE PATH PLANNER & WEBOTS CONTROLLER DISPATCHER
================================================================================
  Acts as the single authoritative Webots robot controller for all worlds in worlds/.
  Dispatches cleanly between three operational modes via WEBOTS_CONTROLLER_MODE:
    1. 'racing'    (default): Interactive real-time studio with UDP telemetry & live sliders
    2. 'preview'   : Champion genome visual replay with ground-truth progress tracking
    3. 'ga_eval'   : High-throughput headless worker for genetic algorithm optimization
================================================================================
"""

import csv
import os
import sys
import time
import math
import json
import socket
from collections import deque
from typing import Dict, List, Optional, Tuple, Any
import numpy as np

# Ensure controller directories are on sys.path
CURR_DIR = os.path.dirname(os.path.abspath(__file__))
CONTROLLERS_DIR = os.path.dirname(CURR_DIR)
MY_PROJECT_DIR = os.path.dirname(CONTROLLERS_DIR)
WEBOTS_DIR = os.path.dirname(os.path.dirname(MY_PROJECT_DIR))
GA_OPTIMIZER_DIR = os.path.join(WEBOTS_DIR, "optimization", "ga_planner_optimizer")
DATA_DIR = os.path.join(GA_OPTIMIZER_DIR, "data")
WORKSPACE_ROOT = os.path.dirname(WEBOTS_DIR)

for p in [CURR_DIR, CONTROLLERS_DIR, MY_PROJECT_DIR, GA_OPTIMIZER_DIR, DATA_DIR, WORKSPACE_ROOT]:
    if p not in sys.path and os.path.exists(p):
        sys.path.insert(0, p)

try:
    from controller import Robot, Supervisor
    WEBOTS_AVAILABLE = True
except ImportError:
    WEBOTS_AVAILABLE = False

from vehicle_harness import SIM_TIRE_MU, SIM_TOF_NOISE_SEED, FolkraceVehicle, read_tof_multi_ray
from progress_tracker import WebotsTrackProgressTracker, load_track_walls_3d, min_wall_distance_3d
from obstacle_engine import ReverseObstacleEngine, MovingObstacleManager
from brain.race_telemetry import empty_race_state, race_line
from brain.planner_config import (
    TIME_STEP_MS,
    DT,
    SIM_HZ,
    PLANNER_HZ,
    DT_PLANNER,
    TOF_MAX_RANGE_M,
    MOVING_OBSTACLE_NAMES,
    MOVING_OBSTACLE_SPEED_MPS,
    MOVING_OBSTACLE_DIRECTION,
    MOVING_OBSTACLE_Z_ELEVATION,
    V_MIN_CRUISE,
    V_MAX_CRUISE,
)

STEP_MS_INT = int(round(TIME_STEP_MS))


# Line along the lap for each world that does not have the main track (written by tools/import_track.py)
LAP_LINES = {
    "test_wrong_way.wbt": "cyan_champion_trajectory.csv",
}


def _known_state(brain: Any) -> List[float]:
    """Trace columns: 1 = following the known line (below 0 = why not),  place sure, estimated x, y, yaw, wheel scale, share of fitting returns."""
    kt = brain.known_track
    if kt is None or not kt.located:
        return [0.0, 0.0, math.nan, math.nan, math.nan, 1.0, 0.0]
    pt = brain.pose_tracker
    pose = kt.pose_now((pt.x, pt.y, pt.yaw), pt.pose_history[0])
    on = 1 if "KNOWN_LINE" in brain.mode_desc else min(0, getattr(brain.planner, "line_state", 0))
    return [float(on), float(kt.good), *map(float, pose), float(kt.state[3]), float(kt.fit)]


def lap_line_csv(robot: any) -> str:
    """Line along the lap of the loaded world: progress, laps and start places are measured on it."""
    world = os.path.basename(robot.getWorldPath())
    own = f"{os.path.splitext(world)[0]}_centerline.csv"  # tools/import_track.py --name
    if world not in LAP_LINES and os.path.exists(os.path.join(DATA_DIR, own)):
        return os.path.join(DATA_DIR, own)
    return os.path.join(DATA_DIR, LAP_LINES.get(world, "track_main_centerline.csv"))


def world_start_pose(vehicle: FolkraceVehicle) -> Tuple[List[float], List[float]]:
    """Our start pose (translation, rotation) as set in the world file. Call before driving."""
    _, _, up, angle = vehicle._rot_field.getSFRotation()
    return [float(v) for v in vehicle._trans_field.getSFVec3f()], [0.0, 0.0, 1.0, math.copysign(angle, angle * up)]


def random_line_up(traj_csv: str, n_rivals: int, seed: int) -> List[Tuple[List[float], List[float]]]:
    """Start poses (translation, rotation) for our robot and then each rival, on the racing line.

    We start at a random place with the rivals ahead of us in random order and with random gaps, so that
    repeated runs are different races. The same seed gives the same line-up. Nobody starts where the lap line
    says no (start_ok: on or near the bridge, or at an obstacle).
    """
    rng = np.random.default_rng(seed)
    with open(traj_csv, "r", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    dist = np.array([float(r["dist_m"]) for r in rows])
    while True:
        s = [float(rng.uniform(0.0, dist[-1]))]
        for _ in range(n_rivals):
            s.append(s[-1] + float(rng.uniform(0.45, 1.3)))
        line_up = [rows[int(np.argmin(np.abs(dist - x % dist[-1])))] for x in s]
        if all(r.get("start_ok", "1") == "1" for r in line_up):
            break
    order = [0] + [1 + int(k) for k in rng.permutation(n_rivals)]
    poses = []
    for k in order:
        row = line_up[k]
        poses.append(([float(row["x_m"]), float(row["y_m"]), 0.0275],
                      [0.0, 0.0, 1.0, float(row["yaw_rad"]) - math.pi / 2.0]))
    return poses


RIVAL_MIN_AHEAD_M, RIVAL_MAX_AHEAD_M, RIVAL_SPACING_M = 0.6, 12.0, 0.5


def rivals_ahead(traj_csv: str, start_xy: List[float], n_rivals: int, seed: int, reverse: bool = False) -> List[Tuple[List[float], List[float]]]:
    """Start poses (translation, rotation) for the rivals at random places ahead of our start, in random order.
    The same seed gives the same places. reverse: we drive the lap the other way round, so ahead is the other way."""
    with open(traj_csv, "r", encoding="utf-8") as f:
        rows = [r for r in csv.DictReader(f)]
    length = float(rows[-1]["dist_m"])
    ours = min(rows, key=lambda r: math.hypot(float(r["x_m"]) - start_xy[0], float(r["y_m"]) - start_xy[1]))
    way = -1.0 if reverse else 1.0
    ahead = [(way * (float(r["dist_m"]) - float(ours["dist_m"]))) % length for r in rows]
    free = [k for k, a in enumerate(ahead) if RIVAL_MIN_AHEAD_M <= a <= RIVAL_MAX_AHEAD_M and rows[k].get("start_ok", "1") == "1"]
    rng = np.random.default_rng([seed, 78])
    while True:
        picked = [int(k) for k in rng.choice(free, n_rivals, replace=False)]
        at = sorted(ahead[k] for k in picked)
        if all(b - a >= RIVAL_SPACING_M for a, b in zip(at, at[1:])):
            break
    return [([float(rows[k]["x_m"]), float(rows[k]["y_m"]), 0.0275],
             [0.0, 0.0, 1.0, float(rows[k]["yaw_rad"]) - math.pi / 2.0]) for k in picked]


def _json_default(obj):
    """Fast JSON fallback serializer for NumPy scalar/array types without recursive cloning."""
    if isinstance(obj, (np.floating, float)):
        return float(obj)
    elif isinstance(obj, (np.integer, int)):
        return int(obj)
    elif isinstance(obj, np.ndarray):
        return obj.tolist()
    elif isinstance(obj, bytes):
        return obj.decode("ascii", errors="replace")
    elif hasattr(obj, "tolist"):
        return obj.tolist()
    raise TypeError(f"Object of type {type(obj)} is not JSON serializable")


def to_py(obj):
    if isinstance(obj, (np.floating, float)):
        return float(obj)
    elif isinstance(obj, (np.integer, int)):
        return int(obj)
    elif isinstance(obj, np.ndarray):
        return obj.tolist()
    elif isinstance(obj, dict):
        return {k: to_py(v) for k, v in obj.items()}
    elif isinstance(obj, (list, tuple)):
        return [to_py(v) for v in obj]
    return obj


# ==============================================================================
# MODE 1: INTERACTIVE RACING STUDIO (Default)
# ==============================================================================
def run_racing_studio(robot: any, vehicle: FolkraceVehicle) -> None:
    print("=" * 80, flush=True)
    print("  FOLKRACE AUTONOMOUS RACING STUDIO (120 Hz Dynamics / 60 Hz Planner)", flush=True)
    print("  Zero cheating: 16-ch ToF, IMU+Encoder Odometry, Curvilinear S-L MPC", flush=True)
    print("=" * 80, flush=True)

    traj_csv = lap_line_csv(robot)
    obs_engine = ReverseObstacleEngine(traj_csv, speed_mps=MOVING_OBSTACLE_SPEED_MPS)
    obs_manager = MovingObstacleManager(
        robot=robot,
        engine=obs_engine,
        obstacle_names=MOVING_OBSTACLE_NAMES,
        elevation_z=MOVING_OBSTACLE_Z_ELEVATION,
        speed_mps=MOVING_OBSTACLE_SPEED_MPS,
        direction=MOVING_OBSTACLE_DIRECTION,
    )

    # UDP Telemetry Broadcaster (Port 9876) & Command Receiver (Port 9877)
    gui_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    gui_sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)

    cmd_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    cmd_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        cmd_sock.bind(("127.0.0.1", 9877))
        cmd_sock.setblocking(False)
        print("[Racing Studio] Live GUI command receiver bound to port 9877", flush=True)
    except Exception as e:
        print(f"[Racing Studio] Note: Could not bind command port 9877: {e}", flush=True)

    track_tracker = WebotsTrackProgressTracker(traj_csv)
    start_pos, start_rot = world_start_pose(vehicle)
    track_tracker.reset(start_pos[:2])

    sim_paused = False
    sim_step_requested = False
    sim_speed_mult = 1.0
    sim_time = 0.0
    telemetry_hz = max(1, min(60, int(os.environ.get("WEBOTS_TELEMETRY_HZ", 60))))
    last_telemetry_time = -1.0

    # Discover Front and Back Pillars if present in the world (e.g. test_wrong_way.wbt)
    front_pillar_node = robot.getFromDef("FRONT_PILLAR") if (vehicle.is_supervisor and hasattr(robot, "getFromDef")) else None
    front_pillar_trans = front_pillar_node.getField("translation") if front_pillar_node else None
    front_pillar_active = True
    front_pillar_pos = [2.60, 0.40]

    back_pillar_node = robot.getFromDef("BACK_PILLAR") if (vehicle.is_supervisor and hasattr(robot, "getFromDef")) else None
    back_pillar_trans = back_pillar_node.getField("translation") if back_pillar_node else None
    back_pillar_active = True
    back_pillar_pos = [-0.2066, 0.39]

    def toggle_front_pillar():
        nonlocal front_pillar_active
        if not front_pillar_trans:
            return
        front_pillar_active = not front_pillar_active
        if front_pillar_active:
            front_pillar_trans.setSFVec3f([front_pillar_pos[0], front_pillar_pos[1], 0.06])
            print(f"\n>>> [PILLAR] FRONT PILLAR: RAISED (BLOCKING) at (2.60, 0.40, 0.06)", flush=True)
        else:
            front_pillar_trans.setSFVec3f([front_pillar_pos[0], front_pillar_pos[1], -5.0])
            print(f"\n>>> [PILLAR] FRONT PILLAR: LOWERED (CLEARED) at (2.60, 0.40, -5.00)", flush=True)

    def toggle_back_pillar():
        nonlocal back_pillar_active
        if not back_pillar_trans:
            return
        back_pillar_active = not back_pillar_active
        if back_pillar_active:
            back_pillar_trans.setSFVec3f([back_pillar_pos[0], back_pillar_pos[1], 0.06])
            print(f"\n>>> [PILLAR] BACK PILLAR: RAISED (BLOCKING) at (-0.21, 0.39, 0.06)", flush=True)
        else:
            back_pillar_trans.setSFVec3f([back_pillar_pos[0], back_pillar_pos[1], -5.0])
            print(f"\n>>> [PILLAR] BACK PILLAR: LOWERED (CLEARED) at (-0.21, 0.39, -5.00)", flush=True)

    keyboard = robot.getKeyboard() if hasattr(robot, "getKeyboard") else None
    if keyboard:
        try:
            keyboard.enable(STEP_MS_INT)
        except Exception:
            pass

    while robot.step(STEP_MS_INT) != -1:
        wall_start_t = time.perf_counter()
        sim_time += DT

        if keyboard:
            try:
                k = keyboard.getKey()
                while k > 0:
                    if k in (ord('F'), ord('f')):
                        toggle_front_pillar()
                    elif k in (ord('B'), ord('b')):
                        toggle_back_pillar()
                    elif k == ord('1'):
                        vehicle.watchdog.set_mode("OPTION_1_BREADCRUMB")
                        print("\n>>> [KEYBOARD] AWW WATCHDOG: OPTION_1_BREADCRUMB", flush=True)
                    elif k == ord('0'):
                        vehicle.watchdog.set_mode("DISABLED")
                        print("\n>>> [KEYBOARD] AWW WATCHDOG: DISABLED", flush=True)
                    elif k in (ord('R'), ord('r')):
                        vehicle.reset(start_pos=start_pos, start_rot=start_rot)
                        track_tracker.reset(start_pos[:2])
                        print("\n>>> [KEYBOARD] ROBOT POSE RESET", flush=True)
                    k = keyboard.getKey()
            except Exception:
                pass

        # 1. Check incoming live GUI commands on Port 9877
        try:
            while True:
                cmd_data, _ = cmd_sock.recvfrom(4096)
                cmd_pkt = json.loads(cmd_data.decode("utf-8"))
                c = cmd_pkt.get("cmd", "")
                if c == "pause":
                    sim_paused = True
                elif c == "play":
                    sim_paused = False
                elif c == "step":
                    sim_step_requested = True
                elif c == "set_speed":
                    sim_speed_mult = float(cmd_pkt.get("val", 1.0))
                    print(f"[Racing Studio] Live simulation speed set to: {sim_speed_mult:.2f}x", flush=True)
                    if vehicle.is_supervisor and hasattr(robot, "simulationSetMode"):
                        if sim_speed_mult > 1.05:
                            robot.simulationSetMode(Supervisor.SIMULATION_MODE_FAST)
                        else:
                            robot.simulationSetMode(Supervisor.SIMULATION_MODE_REAL_TIME)
                elif c == "set_telemetry_hz":
                    telemetry_hz = max(1, min(60, int(cmd_pkt.get("val", 60))))
                    print(f"[Racing Studio] Telemetry streaming rate set to: {telemetry_hz} Hz", flush=True)
                elif c == "toggle_front_pillar":
                    toggle_front_pillar()
                elif c == "toggle_back_pillar":
                    toggle_back_pillar()
                elif c == "set_watchdog_mode":
                    mode_name = cmd_pkt.get("mode", "OPTION_1_BREADCRUMB")
                    vehicle.watchdog.set_mode(mode_name)
                    print(f"[Racing Studio] Watchdog mode set to: {mode_name}", flush=True)
                elif c == "reset_robot":
                    vehicle.reset(start_pos=start_pos, start_rot=start_rot)
                    track_tracker.reset(start_pos[:2])
                    print("[Racing Studio] Robot reset requested by GUI", flush=True)
                elif c == "set_obstacle_speed":
                    spd = float(cmd_pkt.get("val", 1.0))
                    obs_manager.speed_mps = spd
                    obs_engine.speed_mps = spd
                    print(f"[Racing Studio] Moving obstacle speed set to: {obs_manager.speed_mps:.2f} m/s", flush=True)
                elif c == "set_obstacle_direction":
                    d = int(cmd_pkt.get("val", 1))
                    obs_manager.set_direction(d)
                    print(f"[Racing Studio] Moving obstacle direction set to: {'Forward (+)' if obs_manager.direction > 0 else 'Reverse (-)'}", flush=True)
                elif c == "toggle_obstacle_direction":
                    obs_manager.toggle_direction()
                    print(f"[Racing Studio] Moving obstacle direction toggled to: {'Forward (+)' if obs_manager.direction > 0 else 'Reverse (-)'}", flush=True)
                elif c == "reset_obstacles":
                    obs_manager.reset()
                    print("[Racing Studio] Moving obstacles reset to initial spacing", flush=True)
                elif c == "set_param":
                    p_name = cmd_pkt.get("name", "")
                    p_val = cmd_pkt.get("val", None)
                    if p_val is not None:
                        if p_name == "telemetry_hz":
                            telemetry_hz = max(1, min(60, int(p_val)))
                            print(f"[Racing Studio] Telemetry streaming rate set to: {telemetry_hz} Hz", flush=True)
                        elif p_name in ("obstacle_speed", "obstacle_speed_mps"):
                            spd = float(p_val)
                            obs_manager.speed_mps = spd
                            obs_engine.speed_mps = spd
                            print(f"[Racing Studio] Moving obstacle speed set to: {obs_manager.speed_mps:.2f} m/s", flush=True)
                        elif p_name in ("obstacle_direction", "obs_direction"):
                            d = int(p_val)
                            obs_manager.set_direction(d)
                            print(f"[Racing Studio] Moving obstacle direction set to: {'Forward (+)' if obs_manager.direction > 0 else 'Reverse (-)'}", flush=True)
                        elif p_name == "r_inflation_m":
                            vehicle.costmap.r_inflation_m = float(p_val)
                            vehicle.costmap._handle = vehicle.costmap._lib.costmap_create(
                                vehicle.costmap.x_min, vehicle.costmap.x_max, vehicle.costmap.y_min, vehicle.costmap.y_max, vehicle.costmap.res, vehicle.costmap.r_inflation_m
                            )
                        elif p_name == "target_speed":
                            val_f = float(p_val)
                            vehicle.planner.v_cruise_max = val_f
                        elif p_name == "alpha_peak":
                            vehicle.planner.alpha_peak = float(p_val)
                        elif p_name == "alt_switch_hysteresis" and hasattr(vehicle.planner, "alt_switch_hysteresis"):
                            vehicle.planner.alt_switch_hysteresis = float(p_val)
                        elif p_name in ("w_gap_clear", "alt_lookahead_depth_weight"):
                            val_f = float(p_val)
                            if hasattr(vehicle.planner, "w_gap_clear"):
                                vehicle.planner.w_gap_clear = val_f
                            if hasattr(vehicle.planner, "alt_lookahead_depth_weight"):
                                vehicle.planner.alt_lookahead_depth_weight = val_f
                        elif p_name == "alt_min_separation_m":
                            if hasattr(vehicle.gap_scout, "alt_min_separation_m"):
                                vehicle.gap_scout.alt_min_separation_m = float(p_val)
                            if hasattr(vehicle.planner, "alt_min_separation_m"):
                                vehicle.planner.alt_min_separation_m = float(p_val)
        except (BlockingIOError, socket.error):
            pass
        except Exception:
            pass

        if sim_paused and not sim_step_requested:
            for m in vehicle.motors.values():
                if m:
                    m.setVelocity(0.0)
            time.sleep(0.02)
            continue

        sim_step_requested = False

        # 2. Update Dynamic Obstacles
        obs_positions = obs_manager.update(sim_time)

        # 3. Vehicle Physics & Planner Step
        telemetry, planner_ran = vehicle.step(dt=DT)

        # 4. Broadcast Telemetry & Update Webots World HUD / Terminal based on telemetry_hz
        if planner_ran:
            gx, gy, _ = vehicle.get_ground_truth_pose()
            track_dist = track_tracker.update([gx, gy])

            telem_period = 1.0 / float(telemetry_hz)
            if (sim_time - last_telemetry_time) >= (telem_period - 0.001) or last_telemetry_time < 0:
                last_telemetry_time = sim_time

                telemetry["obstacles"] = [[round(ox, 3), round(oy, 3)] for (ox, oy) in obs_positions]
                telemetry["obstacle_speed"] = round(float(obs_manager.speed_mps), 2)
                telemetry["obstacle_direction"] = int(obs_manager.direction)
                telemetry["active_planner"] = "SL_MPC"
                telemetry["sim_time"] = round(sim_time, 2)
                telemetry["telemetry_hz"] = telemetry_hz
                telemetry["front_pillar"] = bool(front_pillar_active)
                telemetry["back_pillar"] = bool(back_pillar_active)
                telemetry["sim_speed"] = round(float(sim_speed_mult), 2)
                try:
                    pkt_bytes = json.dumps(telemetry, default=_json_default).encode("utf-8")
                    gui_sock.sendto(pkt_bytes, ("127.0.0.1", 9876))
                except Exception:
                    pass

                # HUD Overlay in Webots 3D World Viewport
                if hasattr(robot, "setLabel"):
                    v_real = telemetry.get("v_real", 0.0)
                    v_cmd = telemetry.get("v_cmd", 0.0)
                    v_plan = telemetry.get("v_plan", telemetry.get("v_tgt", v_cmd))
                    steer_cmd = telemetry.get("steer_cmd_deg", telemetry.get("steer_deg", 0.0))
                    steer_plan = telemetry.get("steer_plan_deg", steer_cmd)
                    steer_act = telemetry.get("steer_actual_deg", steer_cmd)
                    mode_str = telemetry.get("mode", "DRIVE")
                    plan_ms = telemetry.get("plan_ms", 0.0)
                    map_ms = telemetry.get("map_ms", 0.0)
                    scout_ms = telemetry.get("scout_ms", 0.0)
                    opt_prim_ms = telemetry.get("opt_prim_ms", 0.0)
                    opt_alt_ms = telemetry.get("opt_alt_ms", 0.0)
                    opt_shield_ms = telemetry.get("opt_shield_ms", 0.0)
                    iters_prim = telemetry.get("iters_prim", telemetry.get("osqp_iters", 0))
                    iters_alt = telemetry.get("iters_alt", telemetry.get("osqp_iters_alt", 0))
                    step_ms = telemetry.get("step_ms", 0.0)
                    step_cpu_ms = telemetry.get("step_cpu_ms", 0.0)
                    lap_num = getattr(track_tracker, "current_lap", 0)

                    color_mode = 0x00FF88 if not any(x in mode_str for x in ("PIVOT", "DECEL", "SPIN")) else 0xFF3333
                    f_tof_val = telemetry.get("f_tof", 0.0)
                    robot.setLabel(0, f"SL-MPC {telemetry_hz}Hz | Mode: {mode_str:16s} | t: {sim_time:5.1f} | Plan: {plan_ms:4.1f}ms", 0.01, 0.01, 0.06, 0x00E5FF, 0.0, "Arial")
                    robot.setLabel(1, f"v: {v_real:+4.2f} (cmd: {v_cmd:+4.2f}, plan: {v_plan:+4.2f}) | Steer: {steer_act:+5.1f} (cmd: {steer_cmd:+5.1f}, plan: {steer_plan:+5.1f})", 0.01, 0.04, 0.06, color_mode, 0.0, "Arial")
                    robot.setLabel(2, f"Track: {track_dist:5.1f}m | f_tof: {f_tof_val:4.2f} | map:{map_ms:.1f} p:{opt_prim_ms:.1f}({iters_prim}) a:{opt_alt_ms:.1f}({iters_alt}) step:{step_ms:.1f}ms cpu:{step_cpu_ms:.1f}ms", 0.01, 0.07, 0.05, 0xFFFFFF, 0.0, "Arial")
                    robot.setLabel(3, race_line(telemetry.get("opponents") or [], telemetry.get("race") or empty_race_state()), 0.01, 0.10, 0.05, 0xFF8ADC, 0.0, "Arial")

                # Terminal Telemetry Output (throttled to telemetry_hz)
                v_real_val = telemetry.get("v_real", 0.0)
                v_cmd_val = telemetry.get("v_cmd", 0.0)
                v_plan_val = telemetry.get("v_plan", telemetry.get("v_tgt", v_cmd_val))
                steer_cmd_val = telemetry.get("steer_cmd_deg", telemetry.get("steer_deg", 0.0))
                steer_plan_val = telemetry.get("steer_plan_deg", steer_cmd_val)
                steer_act_val = telemetry.get("steer_actual_deg", steer_cmd_val)
                f_tof_val = telemetry.get("f_tof", 0.0)
                plan_ms = telemetry.get("plan_ms", 0.0)
                map_ms = telemetry.get("map_ms", 0.0)
                scout_ms = telemetry.get("scout_ms", 0.0)
                opt_prim_ms = telemetry.get("opt_prim_ms", 0.0)
                opt_alt_ms = telemetry.get("opt_alt_ms", 0.0)
                opt_shield_ms = telemetry.get("opt_shield_ms", 0.0)
                iters_prim = telemetry.get("iters_prim", telemetry.get("osqp_iters", 0))
                iters_alt = telemetry.get("iters_alt", telemetry.get("osqp_iters_alt", 0))
                obs_ms = telemetry.get("obs_ms", 0.0)
                telem_ms = telemetry.get("telem_ms", 0.0)
                step_ms = telemetry.get("step_ms", 0.0)
                step_cpu_ms = telemetry.get("step_cpu_ms", 0.0)
                gc_ms = telemetry.get("gc_ms", 0.0)
                gc_str = f" gc:{gc_ms:3.1f}ms" if gc_ms > 0.0 else ""
                mp = telemetry.get("map_perf", ())
                map_detail = f"[{mp[3]:.1f}/{mp[4]:.1f}]" if (len(mp) >= 5 and map_ms > 4.0) else ""
                alt_str = f" alt:{opt_alt_ms:3.1f} it:{iters_prim}/{iters_alt}" if opt_alt_ms > 0.0 else f" it:{iters_prim}"
                obs_str = f" obs:{obs_ms:3.1f}" if obs_ms > 0.0 else ""
                perf_breakdown = (
                    f"Plan: {plan_ms:4.1f}ms (map:{map_ms:3.1f}{map_detail} sc:{scout_ms:3.1f} "
                    f"prim:{opt_prim_ms:3.1f}{alt_str} "
                    f"sh:{opt_shield_ms:3.1f}{obs_str} tlm:{telem_ms:3.1f} "
                    f"step:{step_ms:4.1f}ms cpu:{step_cpu_ms:4.1f}ms{gc_str})"
                )
                print(
                    f"Mode: {telemetry['mode']:20s} | t: {sim_time:5.2f} | f_tof: {f_tof_val:4.2f} | "
                    f"v: {v_real_val:+5.2f} (cmd: {v_cmd_val:+5.2f}, plan: {v_plan_val:+5.2f}) | "
                    f"Steer: {steer_act_val:+5.1f} (cmd: {steer_cmd_val:+5.1f}, plan: {steer_plan_val:+5.1f}) | "
                    f"{race_line(telemetry.get('opponents') or [], telemetry.get('race') or empty_race_state())} | "
                    f"{perf_breakdown}",
                    flush=True,
                )

        # 5. Simulation Speed Throttling (only active when slow-motion < 1.0x is explicitly requested)
        if sim_speed_mult < 0.99:
            target_step_dt = (TIME_STEP_MS / 1000.0) / max(0.01, sim_speed_mult)
            elapsed_wall = time.perf_counter() - wall_start_t
            if elapsed_wall < target_step_dt:
                time.sleep(target_step_dt - elapsed_wall)


# ==============================================================================
# MODE 2: CHAMPION GENOME LIVE PREVIEW
# ==============================================================================
def run_champion_preview(robot: any, vehicle: FolkraceVehicle) -> None:
    print("=" * 80, flush=True)
    print("  FOLKRACE CHAMPION PREVIEW REPLAY RUN", flush=True)
    print("=" * 80, flush=True)

    # 1. Load champion configuration directly from best_planner_genome.json
    best_path = os.path.join(GA_OPTIMIZER_DIR, "best_planner_genome.json")
    ckpt_path = os.path.join(GA_OPTIMIZER_DIR, "ga_checkpoint.json")
    genes: Dict[str, Any] = {}
    title = "Default SL-MPC"

    for candidate_path in [best_path, ckpt_path]:
        if os.path.exists(candidate_path):
            try:
                with open(candidate_path, "r", encoding="utf-8") as f:
                    cfg = json.load(f)
                genes = cfg.get("genes") or cfg.get("best_genome") or cfg
                title = cfg.get("title", cfg.get("meta", {}).get("title", os.path.basename(candidate_path)))
                print(f"[Champion Preview] Loaded genome from {os.path.basename(candidate_path)}: {title}", flush=True)
                break
            except Exception as e:
                print(f"[Champion Preview] Warning: Could not parse {candidate_path}: {e}", flush=True)

    vehicle.configure(genes)

    traj_csv = lap_line_csv(robot)
    try:
        obs_dir = int(os.environ.get("FOLKRACE_OBS_DIRECTION", MOVING_OBSTACLE_DIRECTION))
    except ValueError:
        obs_dir = MOVING_OBSTACLE_DIRECTION
    obs_engine = ReverseObstacleEngine(traj_csv, speed_mps=MOVING_OBSTACLE_SPEED_MPS)
    obs_manager = MovingObstacleManager(
        robot=robot,
        engine=obs_engine,
        obstacle_names=MOVING_OBSTACLE_NAMES,
        elevation_z=MOVING_OBSTACLE_Z_ELEVATION,
        speed_mps=MOVING_OBSTACLE_SPEED_MPS,
        direction=obs_dir,
    )

    track_tracker = WebotsTrackProgressTracker(traj_csv)

    start_pos, start_rot = world_start_pose(vehicle)
    vehicle.reset(start_pos=start_pos, start_rot=start_rot)
    obs_manager.reset()
    use_world_map(robot, vehicle)
    track_tracker.reset(start_pos[:2])

    gui_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    gui_sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)

    cmd_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    cmd_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        cmd_sock.bind(("127.0.0.1", 9877))
        cmd_sock.setblocking(False)
    except Exception:
        pass

    keyboard = robot.getKeyboard() if hasattr(robot, "getKeyboard") else None
    if keyboard:
        try:
            keyboard.enable(STEP_MS_INT)
        except Exception:
            pass

    sim_time = 0.0
    sim_paused = False
    sim_step_requested = False
    sim_speed_mult = 1.0
    sim_time = 0.0
    telemetry_hz = max(1, min(60, int(os.environ.get("WEBOTS_TELEMETRY_HZ", 60))))
    last_telemetry_time = -1.0

    while robot.step(STEP_MS_INT) != -1:
        wall_start_t = time.perf_counter()
        sim_time += DT

        if keyboard:
            try:
                k = keyboard.getKey()
                while k > 0:
                    if k in (ord('+'), ord('=')):
                        sim_speed_mult = min(5.0, round(sim_speed_mult + 0.10, 2))
                        print(f"\n>>> [KEYBOARD] SIM SPEED: {sim_speed_mult:.2f}x", flush=True)
                        if vehicle.is_supervisor and hasattr(robot, "simulationSetMode"):
                            if sim_speed_mult > 1.05:
                                robot.simulationSetMode(Supervisor.SIMULATION_MODE_FAST)
                            else:
                                robot.simulationSetMode(Supervisor.SIMULATION_MODE_REAL_TIME)
                    elif k in (ord('-'), ord('_')):
                        sim_speed_mult = max(0.05, round(sim_speed_mult - 0.10, 2))
                        print(f"\n>>> [KEYBOARD] SIM SPEED: {sim_speed_mult:.2f}x", flush=True)
                        if vehicle.is_supervisor and hasattr(robot, "simulationSetMode"):
                            if sim_speed_mult > 1.05:
                                robot.simulationSetMode(Supervisor.SIMULATION_MODE_FAST)
                            else:
                                robot.simulationSetMode(Supervisor.SIMULATION_MODE_REAL_TIME)
                    elif k in (ord('P'), ord('p'), ord(' ')):
                        sim_paused = not sim_paused
                        print(f"\n>>> [KEYBOARD] PAUSED: {sim_paused}", flush=True)
                    elif k in (ord('R'), ord('r')):
                        vehicle.reset(start_pos=start_pos, start_rot=start_rot)
                        obs_manager.reset()
                        if hasattr(robot, "simulationResetPhysics"):
                            robot.simulationResetPhysics()
                        for m in vehicle.motors.values():
                            if m:
                                m.setPosition(float("inf"))
                                m.setVelocity(0.0)
                        for s in vehicle.servos.values():
                            if s:
                                s.setPosition(0.0)
                        for _ in range(3):
                            robot.step(STEP_MS_INT)
                        track_tracker.reset(start_pos[:2])
                        print("\n>>> [KEYBOARD] ROBOT POSE RESET TO TRACK START", flush=True)
                    k = keyboard.getKey()
            except Exception:
                pass

        try:
            while True:
                cmd_data, _ = cmd_sock.recvfrom(4096)
                cmd_pkt = json.loads(cmd_data.decode("utf-8"))
                c = cmd_pkt.get("cmd", "")
                if c == "pause":
                    sim_paused = True
                    obs_manager.set_paused(True)
                elif c == "play":
                    sim_paused = False
                    obs_manager.set_paused(False)
                elif c == "step":
                    sim_step_requested = True
                elif c == "set_speed":
                    sim_speed_mult = float(cmd_pkt.get("val", 1.0))
                    print(f"[Champion Preview] Live simulation speed set to: {sim_speed_mult:.2f}x", flush=True)
                    if vehicle.is_supervisor and hasattr(robot, "simulationSetMode"):
                        if sim_speed_mult > 1.05:
                            robot.simulationSetMode(Supervisor.SIMULATION_MODE_FAST)
                        else:
                            robot.simulationSetMode(Supervisor.SIMULATION_MODE_REAL_TIME)
                elif c == "set_telemetry_hz":
                    telemetry_hz = max(1, min(60, int(cmd_pkt.get("val", 60))))
                    print(f"[Champion Preview] Telemetry streaming rate set to: {telemetry_hz} Hz", flush=True)
                elif c == "set_obstacle_speed":
                    spd = float(cmd_pkt.get("val", 1.0))
                    obs_manager.speed_mps = spd
                    obs_engine.speed_mps = spd
                    print(f"[Champion Preview] Moving obstacle speed set to: {obs_manager.speed_mps:.2f} m/s", flush=True)
                elif c == "set_obstacle_direction":
                    d = int(cmd_pkt.get("val", 1))
                    obs_manager.set_direction(d)
                    if obs_manager.is_physical_robots:
                        obs_manager.reset()
                        obs_manager.set_paused(sim_paused)
                    print(f"[Champion Preview] Moving obstacle direction set to: {'Forward (+)' if obs_manager.direction > 0 else 'Reverse (-)'}", flush=True)
                elif c == "toggle_obstacle_direction":
                    obs_manager.toggle_direction()
                    if obs_manager.is_physical_robots:
                        obs_manager.reset()
                        obs_manager.set_paused(sim_paused)
                    print(f"[Champion Preview] Moving obstacle direction toggled to: {'Forward (+)' if obs_manager.direction > 0 else 'Reverse (-)'}", flush=True)
                elif c == "reset_obstacles":
                    obs_manager.reset()
                    print("[Champion Preview] Moving obstacles reset to initial spacing", flush=True)
                elif c == "set_param":
                    p_name = cmd_pkt.get("name", "")
                    p_val = cmd_pkt.get("val", None)
                    if p_val is not None:
                        if p_name == "telemetry_hz":
                            telemetry_hz = max(1, min(60, int(p_val)))
                            print(f"[Champion Preview] Telemetry streaming rate set to: {telemetry_hz} Hz", flush=True)
                        elif p_name in ("obstacle_speed", "obstacle_speed_mps"):
                            spd = float(p_val)
                            obs_manager.speed_mps = spd
                            obs_engine.speed_mps = spd
                            print(f"[Champion Preview] Moving obstacle speed set to: {obs_manager.speed_mps:.2f} m/s", flush=True)
                        elif p_name in ("obstacle_direction", "obs_direction"):
                            d = int(p_val)
                            obs_manager.set_direction(d)
                            print(f"[Champion Preview] Moving obstacle direction set to: {'Forward (+)' if obs_manager.direction > 0 else 'Reverse (-)'}", flush=True)
                        elif p_name == "r_inflation_m":
                            vehicle.costmap.r_inflation_m = float(p_val)
                            vehicle.costmap._handle = vehicle.costmap._lib.costmap_create(
                                vehicle.costmap.x_min, vehicle.costmap.x_max, vehicle.costmap.y_min, vehicle.costmap.y_max, vehicle.costmap.res, vehicle.costmap.r_inflation_m
                            )
                        elif p_name == "target_speed":
                            val_f = float(p_val)
                            vehicle.planner.v_cruise_max = val_f
                        elif p_name == "alpha_peak":
                            vehicle.planner.alpha_peak = float(p_val)
                        elif p_name == "alt_switch_hysteresis" and hasattr(vehicle.planner, "alt_switch_hysteresis"):
                            vehicle.planner.alt_switch_hysteresis = float(p_val)
                        elif p_name in ("w_gap_clear", "alt_lookahead_depth_weight"):
                            val_f = float(p_val)
                            if hasattr(vehicle.planner, "w_gap_clear"):
                                vehicle.planner.w_gap_clear = val_f
                            if hasattr(vehicle.planner, "alt_lookahead_depth_weight"):
                                vehicle.planner.alt_lookahead_depth_weight = val_f
                        elif p_name == "alt_min_separation_m":
                            if hasattr(vehicle.gap_scout, "alt_min_separation_m"):
                                vehicle.gap_scout.alt_min_separation_m = float(p_val)
                            if hasattr(vehicle.planner, "alt_min_separation_m"):
                                vehicle.planner.alt_min_separation_m = float(p_val)
        except (BlockingIOError, socket.error):
            pass
        except Exception:
            pass

        if sim_paused and not sim_step_requested:
            for m in vehicle.motors.values():
                if m:
                    m.setVelocity(0.0)
            time.sleep(0.02)
            continue

        sim_step_requested = False

        obs_positions = obs_manager.update(sim_time)
        telemetry, planner_ran = vehicle.step(dt=DT)

        gx, gy, _ = vehicle.get_ground_truth_pose()
        track_dist = track_tracker.update([gx, gy])

        if planner_ran:
            telem_period = 1.0 / float(telemetry_hz)
            if (sim_time - last_telemetry_time) >= (telem_period - 0.001) or last_telemetry_time < 0:
                last_telemetry_time = sim_time

                telemetry["obstacles"] = [[round(ox, 3), round(oy, 3)] for (ox, oy) in obs_positions]
                telemetry["obstacle_speed"] = round(float(obs_manager.speed_mps), 2)
                telemetry["obstacle_direction"] = int(obs_manager.direction)
                telemetry["active_planner"] = "SL_MPC"
                telemetry["sim_time"] = round(sim_time, 2)
                telemetry["telemetry_hz"] = telemetry_hz
                telemetry["sim_speed"] = round(float(sim_speed_mult), 2)
                telemetry["metrics"] = {
                    "track_dist_m": round(track_dist, 2),
                    "laps": int(track_tracker.current_lap),
                    "speed_mps": round(telemetry.get("v_fused", 0.0), 2),
                    "title": title,
                }
                try:
                    pkt_bytes = json.dumps(telemetry, default=_json_default).encode("utf-8")
                    gui_sock.sendto(pkt_bytes, ("127.0.0.1", 9876))
                except Exception:
                    pass

                # HUD Overlay in Webots 3D World Viewport
                if hasattr(robot, "setLabel"):
                    v_real = telemetry.get("v_real", 0.0)
                    v_cmd = telemetry.get("v_cmd", 0.0)
                    v_plan = telemetry.get("v_plan", telemetry.get("v_tgt", v_cmd))
                    steer_cmd = telemetry.get("steer_cmd_deg", telemetry.get("steer_deg", 0.0))
                    steer_plan = telemetry.get("steer_plan_deg", steer_cmd)
                    steer_act = telemetry.get("steer_actual_deg", steer_cmd)
                    mode_str = telemetry.get("mode", "DRIVE")
                    plan_ms = telemetry.get("plan_ms", 0.0)
                    map_ms = telemetry.get("map_ms", 0.0)
                    scout_ms = telemetry.get("scout_ms", 0.0)
                    opt_prim_ms = telemetry.get("opt_prim_ms", 0.0)
                    opt_alt_ms = telemetry.get("opt_alt_ms", 0.0)
                    opt_shield_ms = telemetry.get("opt_shield_ms", 0.0)
                    iters_prim = telemetry.get("iters_prim", telemetry.get("osqp_iters", 0))
                    iters_alt = telemetry.get("iters_alt", telemetry.get("osqp_iters_alt", 0))
                    step_ms = telemetry.get("step_ms", 0.0)
                    step_cpu_ms = telemetry.get("step_cpu_ms", 0.0)
                    lap_num = getattr(track_tracker, "current_lap", 0)

                    color_mode = 0x00FF88 if not any(x in mode_str for x in ("PIVOT", "DECEL", "SPIN")) else 0xFF3333
                    f_tof_val = telemetry.get("f_tof", 0.0)
                    robot.setLabel(0, f"CHAMPION PREVIEW {telemetry_hz}Hz | Mode: {mode_str:16s} | t: {sim_time:5.1f} | Plan: {plan_ms:4.1f}ms", 0.01, 0.01, 0.06, 0x00E5FF, 0.0, "Arial")
                    robot.setLabel(1, f"v: {v_real:+4.2f} (cmd: {v_cmd:+4.2f}, plan: {v_plan:+4.2f}) | Steer: {steer_act:+5.1f} (cmd: {steer_cmd:+5.1f}, plan: {steer_plan:+5.1f})", 0.01, 0.04, 0.06, color_mode, 0.0, "Arial")
                    robot.setLabel(2, f"Track: {track_dist:5.1f}m | map:{map_ms:.1f} p:{opt_prim_ms:.1f}({iters_prim}) a:{opt_alt_ms:.1f}({iters_alt}) step:{step_ms:.1f}ms cpu:{step_cpu_ms:.1f}ms | {title[:25]}", 0.01, 0.07, 0.05, 0xFFFFFF, 0.0, "Arial")
                    robot.setLabel(3, race_line(telemetry.get("opponents") or [], telemetry.get("race") or empty_race_state()), 0.01, 0.10, 0.05, 0xFF8ADC, 0.0, "Arial")

                # Terminal Telemetry Output (throttled to telemetry_hz)
                v_real_val = telemetry.get("v_real", 0.0)
                v_cmd_val = telemetry.get("v_cmd", 0.0)
                v_plan_val = telemetry.get("v_plan", telemetry.get("v_tgt", v_cmd_val))
                steer_cmd_val = telemetry.get("steer_cmd_deg", telemetry.get("steer_deg", 0.0))
                steer_plan_val = telemetry.get("steer_plan_deg", steer_cmd_val)
                steer_act_val = telemetry.get("steer_actual_deg", steer_cmd_val)
                f_tof_val = telemetry.get("f_tof", 0.0)
                plan_ms = telemetry.get("plan_ms", 0.0)
                map_ms = telemetry.get("map_ms", 0.0)
                scout_ms = telemetry.get("scout_ms", 0.0)
                opt_prim_ms = telemetry.get("opt_prim_ms", 0.0)
                opt_alt_ms = telemetry.get("opt_alt_ms", 0.0)
                opt_shield_ms = telemetry.get("opt_shield_ms", 0.0)
                iters_prim = telemetry.get("iters_prim", telemetry.get("osqp_iters", 0))
                iters_alt = telemetry.get("iters_alt", telemetry.get("osqp_iters_alt", 0))
                obs_ms = telemetry.get("obs_ms", 0.0)
                telem_ms = telemetry.get("telem_ms", 0.0)
                step_ms = telemetry.get("step_ms", 0.0)
                step_cpu_ms = telemetry.get("step_cpu_ms", 0.0)
                gc_ms = telemetry.get("gc_ms", 0.0)
                gc_str = f" gc:{gc_ms:3.1f}ms" if gc_ms > 0.0 else ""
                mp = telemetry.get("map_perf", ())
                map_detail = f"[{mp[3]:.1f}/{mp[4]:.1f}]" if (len(mp) >= 5 and map_ms > 4.0) else ""
                alt_str = f" alt:{opt_alt_ms:3.1f} it:{iters_prim}/{iters_alt}" if opt_alt_ms > 0.0 else f" it:{iters_prim}"
                obs_str = f" obs:{obs_ms:3.1f}" if obs_ms > 0.0 else ""
                perf_breakdown = (
                    f"Plan: {plan_ms:4.1f}ms (map:{map_ms:3.1f}{map_detail} sc:{scout_ms:3.1f} "
                    f"prim:{opt_prim_ms:3.1f}{alt_str} "
                    f"sh:{opt_shield_ms:3.1f}{obs_str} tlm:{telem_ms:3.1f} "
                    f"step:{step_ms:4.1f}ms cpu:{step_cpu_ms:4.1f}ms{gc_str})"
                )
                print(
                    f"Mode: {telemetry['mode']:20s} | t: {sim_time:5.2f} | f_tof: {f_tof_val:4.2f} | "
                    f"v: {v_real_val:+5.2f} (cmd: {v_cmd_val:+5.2f}, plan: {v_plan_val:+5.2f}) | "
                    f"Steer: {steer_act_val:+5.1f} (cmd: {steer_cmd_val:+5.1f}, plan: {steer_plan_val:+5.1f}) | "
                    f"{race_line(telemetry.get('opponents') or [], telemetry.get('race') or empty_race_state())} | "
                    f"{perf_breakdown}",
                    flush=True,
                )

        # Simulation Speed Throttling (only active when slow-motion < 1.0x is explicitly requested)
        if sim_speed_mult < 0.99:
            target_step_dt = (TIME_STEP_MS / 1000.0) / max(0.01, sim_speed_mult)
            elapsed_wall = time.perf_counter() - wall_start_t
            if elapsed_wall < target_step_dt:
                time.sleep(target_step_dt - elapsed_wall)

# ==============================================================================
# MODE 2B: FAST CHAMPION PURE DRIVE (MAX REAL-TIME PERFORMANCE)
# ==============================================================================
def world_map_path(robot: any) -> str:
    """Where tools/make_track_map.py puts the map and racing line of the loaded world."""
    return os.path.join(DATA_DIR, f"{os.path.splitext(os.path.basename(robot.getWorldPath()))[0]}_map.json")


def use_world_map(robot: any, vehicle: FolkraceVehicle) -> None:
    """Gives the robot the map and racing line of the loaded world (tools/make_track_map.py), if there is one.
    FOLKRACE_MAP=0 drives without."""
    path = world_map_path(robot)
    use = os.environ.get("FOLKRACE_MAP", "1") != "0" and os.path.exists(path)
    vehicle.brain.use_known_track(path if use else None)
    print(f"[Map] {os.path.basename(path)}: the robot knows the track and the racing line." if use
          else "[Map] Driving without a map.", flush=True)


def run_fast_champion_drive(robot: any, vehicle: FolkraceVehicle) -> None:
    """
    Ultra-lean driving loop: full 3D simulation visualization with zero GUI/UDP/HUD overhead.
    Evaluates at maximum native speed while preserving physics and C++ SL-MPC planning.
    """
    print("=" * 80, flush=True)
    print("  FOLKRACE FAST CHAMPION PURE DRIVE (MAX PERFORMANCE)", flush=True)
    print("=" * 80, flush=True)

    # 1. Load champion configuration directly from best_planner_genome.json
    from brain.planner_config import BEST_GENOME_SOURCE_PATH
    best_path = os.path.join(GA_OPTIMIZER_DIR, "best_planner_genome.json")
    ckpt_path = os.path.join(GA_OPTIMIZER_DIR, "ga_checkpoint.json")
    genes: Dict[str, Any] = {}
    title = "Champion SL-MPC"
    loaded_path: Optional[str] = None

    for candidate_path in [best_path, ckpt_path]:
        if os.path.exists(candidate_path):
            try:
                with open(candidate_path, "r", encoding="utf-8") as f:
                    cfg = json.load(f)
                genes = cfg.get("genes") or cfg.get("best_genome") or cfg
                title = cfg.get("title", cfg.get("meta", {}).get("title", os.path.basename(candidate_path)))
                loaded_path = candidate_path
                print(f"[Fast Drive] Loaded champion genome from {os.path.basename(candidate_path)}: {title}", flush=True)
                break
            except Exception as e:
                print(f"[Fast Drive] Warning: Could not parse {candidate_path}: {e}", flush=True)

    already_configured = (
        loaded_path is not None
        and BEST_GENOME_SOURCE_PATH is not None
        and os.path.abspath(loaded_path) == os.path.abspath(BEST_GENOME_SOURCE_PATH)
    )
    if genes and not already_configured:
        vehicle.configure(genes)

    traj_csv = lap_line_csv(robot)
    try:
        obs_dir = int(os.environ.get("FOLKRACE_OBS_DIRECTION", MOVING_OBSTACLE_DIRECTION))
    except ValueError:
        obs_dir = MOVING_OBSTACLE_DIRECTION
    obs_engine = ReverseObstacleEngine(traj_csv, speed_mps=MOVING_OBSTACLE_SPEED_MPS)
    obs_manager = MovingObstacleManager(
        robot=robot,
        engine=obs_engine,
        obstacle_names=MOVING_OBSTACLE_NAMES,
        elevation_z=MOVING_OBSTACLE_Z_ELEVATION,
        speed_mps=MOVING_OBSTACLE_SPEED_MPS,
        direction=obs_dir,
    )

    start_pos, start_rot = world_start_pose(vehicle)
    vehicle.reset(start_pos=start_pos, start_rot=start_rot)
    obs_manager.reset()
    use_world_map(robot, vehicle)

    sim_time = 0.0
    last_print_time = 0.0
    last_wall_time = time.perf_counter()
    wb_ms_accum = 0.0
    ctrl_ms_accum = 0.0
    window_steps = 0

    print("[Fast Drive] Simulation started. Real-time driving active.", flush=True)

    while True:
        t_wb0 = time.perf_counter()
        if robot.step(STEP_MS_INT) == -1:
            break
        t_wb1 = time.perf_counter()
        wb_ms_accum += (t_wb1 - t_wb0) * 1000.0
        sim_time += DT
        if not obs_manager.is_physical_robots:
            obs_manager.update(sim_time)
        telemetry, planner_ran = vehicle.step(dt=DT, full_telemetry=False)
        ctrl_ms_accum += (time.perf_counter() - t_wb1) * 1000.0
        window_steps += 1

        # Throttle console telemetry to 1 Hz so stdout pipe never stalls physics
        if planner_ran and (sim_time - last_print_time >= 1.0):
            now_wall = time.perf_counter()
            wall_dt = max(1e-6, now_wall - last_wall_time)
            sim_dt_win = window_steps * DT
            rtf = sim_dt_win / wall_dt
            avg_wb_ms = wb_ms_accum / max(1, window_steps)
            avg_ctrl_ms = ctrl_ms_accum / max(1, window_steps)
            last_wall_time = now_wall
            wb_ms_accum = 0.0
            ctrl_ms_accum = 0.0
            window_steps = 0
            last_print_time = sim_time
            f_tof_val = telemetry.get("f_tof", 0.0)
            v_real_val = vehicle.get_ground_truth_velocity()
            v_cmd_val = telemetry.get("v_cmd", 0.0)
            v_plan_val = telemetry.get("v_plan", telemetry.get("v_tgt", v_cmd_val))
            steer_cmd_val = telemetry.get("steer_cmd_deg", telemetry.get("steer_deg", 0.0))
            steer_plan_val = telemetry.get("steer_plan_deg", steer_cmd_val)
            steer_act_val = telemetry.get("steer_actual_deg", steer_cmd_val)
            plan_ms = telemetry.get("plan_ms", 0.0)
            map_ms = telemetry.get("map_ms", 0.0)
            scout_ms = telemetry.get("scout_ms", 0.0)
            opt_prim_ms = telemetry.get("opt_prim_ms", 0.0)
            opt_alt_ms = telemetry.get("opt_alt_ms", 0.0)
            opt_shield_ms = telemetry.get("opt_shield_ms", 0.0)
            iters_prim = telemetry.get("iters_prim", telemetry.get("osqp_iters", 0))
            iters_alt = telemetry.get("iters_alt", telemetry.get("osqp_iters_alt", 0))
            obs_ms = telemetry.get("obs_ms", 0.0)
            telem_ms = telemetry.get("telem_ms", 0.0)
            step_ms = telemetry.get("step_ms", 0.0)
            step_cpu_ms = telemetry.get("step_cpu_ms", 0.0)
            gc_ms = telemetry.get("gc_ms", 0.0)
            gc_str = f" gc:{gc_ms:3.1f}ms" if gc_ms > 0.0 else ""
            mp = telemetry.get("map_perf", ())
            map_detail = f"[{mp[3]:.1f}/{mp[4]:.1f}]" if (len(mp) >= 5 and map_ms > 4.0) else ""
            alt_str = f" alt:{opt_alt_ms:3.1f} it:{iters_prim}/{iters_alt}" if opt_alt_ms > 0.0 else f" it:{iters_prim}"
            obs_str = f" obs:{obs_ms:3.1f}" if obs_ms > 0.0 else ""
            perf_breakdown = (
                f"RTF: {rtf:4.2f}x | wb:{avg_wb_ms:4.1f}ms ctrl:{avg_ctrl_ms:4.1f}ms | "
                f"Plan: {plan_ms:4.1f}ms (map:{map_ms:3.1f}{map_detail} sc:{scout_ms:3.1f} "
                f"prim:{opt_prim_ms:3.1f}{alt_str} "
                f"sh:{opt_shield_ms:3.1f}{obs_str} tlm:{telem_ms:3.1f} "
                f"step:{step_ms:4.1f}ms cpu:{step_cpu_ms:4.1f}ms{gc_str})"
            )
            print(
                f"Mode: {telemetry['mode']:20s} | t: {sim_time:5.2f} | f_tof: {f_tof_val:4.2f} | "
                f"v: {v_real_val:+5.2f} (cmd: {v_cmd_val:+5.2f}, plan: {v_plan_val:+5.2f}) | "
                f"Steer: {steer_act_val:+5.1f} (cmd: {steer_cmd_val:+5.1f}, plan: {steer_plan_val:+5.1f}) | "
                f"{race_line(telemetry.get('opponents') or [], telemetry.get('race') or empty_race_state())} | "
                f"{perf_breakdown}",
                flush=True,
            )



# ==============================================================================
# MODE 3B: AUTOMATED WRONG-WAY & RECOVERY EVALUATION (HEADLESS WEBOTS)
# ==============================================================================
def run_wrong_way_eval(robot: any, vehicle: FolkraceVehicle) -> None:
    """
    Runs automated wrong-way detection, discrimination, and recovery scenarios
    in real 3D Webots physics and writes a JSON report to AWW_EVAL_OUT.
    """
    world_tag = os.environ.get("AWW_EVAL_WORLD", "test_wrong_way").lower()
    req_scenarios = os.environ.get("AWW_EVAL_SCENARIOS", "all")
    out_path = os.environ.get("AWW_EVAL_OUT", "")
    params_raw = os.environ.get("AWW_EVAL_PARAMS_JSON", "").strip()
    eval_params: Dict[str, Any] = {}
    if params_raw:
        try:
            eval_params = json.loads(params_raw)
        except Exception as e:
            print(f"[WrongWayEval] Warning: Failed to parse AWW_EVAL_PARAMS_JSON: {e}", flush=True)

    def _apply_eval_params():
        if not eval_params:
            return
        wd = vehicle.watchdog
        bc = wd.breadcrumb_watchdog
        rm = vehicle.recovery_manager
        if "aww_duration_scale" in eval_params:
            wd.set_duration_scale(float(eval_params["aww_duration_scale"]))
        if "aww_max_detect_dist_m" in eval_params:
            bc.max_detect_dist_m = float(eval_params["aww_max_detect_dist_m"])
        if "aww_max_lat_xv_m" in eval_params:
            bc.max_lat_xv_m = float(eval_params["aww_max_lat_xv_m"])
        if "aww_min_confirmed" in eval_params:
            bc.min_confirmed = max(1, int(eval_params["aww_min_confirmed"]))
        if "aww_confirm_time_s" in eval_params:
            wd.confirm_time_s = float(eval_params["aww_confirm_time_s"])
        if "aww_post_cooldown_s" in eval_params:
            wd.post_recovery_cooldown_duration_s = float(eval_params["aww_post_cooldown_s"])
        if "rec_180_speed_mps" in eval_params:
            rm.corrective_forward_speed = float(eval_params["rec_180_speed_mps"])
        if "rec_180_rev_clear_m" in eval_params:
            rm.corrective_rev_clear_m = float(eval_params["rec_180_rev_clear_m"])
        if "rec_180_rev_min_s" in eval_params:
            rm.corrective_rev_min_s = float(eval_params["rec_180_rev_min_s"])
        if "rec_180_align_deg" in eval_params:
            rm.corrective_align_rad = math.radians(float(eval_params["rec_180_align_deg"]))
        if "rec_180_early_exit_turn_deg" in eval_params:
            rm.corrective_early_exit_turn_rad = math.radians(float(eval_params["rec_180_early_exit_turn_deg"]))
        if any(k.startswith("shield_") for k in eval_params):
            pl = vehicle.planner
            if hasattr(pl, "set_shield_params"):
                pl.set_shield_params(
                    shield_mode=int(eval_params.get("shield_mode", pl.shield_mode)),
                    check_horizon_s=float(eval_params.get("shield_check_horizon_s", pl.shield_check_horizon_s)),
                    speed_horizon_gain=float(eval_params.get("shield_speed_horizon_gain", pl.shield_speed_horizon_gain)),
                    evade_horizon_s=float(eval_params.get("shield_evade_horizon_s", pl.shield_evade_horizon_s)),
                    skip_s_m=float(eval_params.get("shield_skip_s_m", pl.shield_skip_s_m)),
                    mid_steer_frac=float(eval_params.get("shield_mid_steer_frac", pl.shield_mid_steer_frac)),
                    brake_scale=float(eval_params.get("shield_brake_scale", pl.shield_brake_scale)),
                    min_escape_frac=float(eval_params.get("shield_min_escape_frac", pl.shield_min_escape_frac)),
                    bumper_offset_m=float(eval_params.get("shield_bumper_offset_m", pl.shield_bumper_offset_m)),
                    max_check_dist_m=float(eval_params.get("shield_max_check_dist_m", pl.shield_max_check_dist_m)),
                    rev_dist_m=float(eval_params.get("shield_rev_dist_m", pl.shield_rev_dist_m)),
                    alt_arbitration=int(eval_params.get("shield_alt_arbitration", pl.shield_alt_arbitration)),
                )
            if "shield_rev_confirm_frames" in eval_params:
                vehicle.brain.shield_rev_confirm_frames = max(1, int(eval_params["shield_rev_confirm_frames"]))

    traj_csv = lap_line_csv(robot)
    on_race_track = world_tag != "test_wrong_way"

    obs_manager = None
    track_tracker = None
    if on_race_track:
        obs_engine = ReverseObstacleEngine(traj_csv, speed_mps=MOVING_OBSTACLE_SPEED_MPS)
        obs_manager = MovingObstacleManager(
            robot=robot,
            engine=obs_engine,
            obstacle_names=MOVING_OBSTACLE_NAMES,
            elevation_z=MOVING_OBSTACLE_Z_ELEVATION,
            speed_mps=MOVING_OBSTACLE_SPEED_MPS,
            direction=MOVING_OBSTACLE_DIRECTION,
        )
        track_tracker = WebotsTrackProgressTracker(traj_csv)

    start_pos, start_rot = world_start_pose(vehicle)

    front_pillar_node = robot.getFromDef("FRONT_PILLAR") if (vehicle.is_supervisor and hasattr(robot, "getFromDef")) else None
    front_pillar_trans = front_pillar_node.getField("translation") if front_pillar_node else None
    back_pillar_node = robot.getFromDef("BACK_PILLAR") if (vehicle.is_supervisor and hasattr(robot, "getFromDef")) else None
    back_pillar_trans = back_pillar_node.getField("translation") if back_pillar_node else None

    def _set_pillars(raised: bool):
        if front_pillar_trans:
            front_pillar_trans.setSFVec3f([2.60, 0.40, 0.06 if raised else -5.0])
        if back_pillar_trans:
            back_pillar_trans.setSFVec3f([-0.2066, 0.39, 0.06 if raised else -5.0])

    def _wrap_pi(a: float) -> float:
        return math.atan2(math.sin(a), math.cos(a))

    def _reset_world_robot(obs_speed_mps: Optional[float] = None):
        if obs_manager is not None:
            eff_obs_speed = float(obs_speed_mps) if obs_speed_mps is not None else float(MOVING_OBSTACLE_SPEED_MPS)
            obs_engine.speed_mps = eff_obs_speed
            obs_manager.speed_mps = eff_obs_speed
        vehicle.reset(start_pos=start_pos, start_rot=start_rot)
        _apply_eval_params()
        if obs_manager is not None:
            obs_manager.reset()
        if hasattr(robot, "simulationResetPhysics"):
            robot.simulationResetPhysics()
        for m in vehicle.motors.values():
            if m:
                m.setPosition(float("inf"))
                m.setVelocity(0.0)
        for s in vehicle.servos.values():
            if s:
                s.setPosition(0.0)
        for _ in range(10):
            robot.step(STEP_MS_INT)
        vehicle.fusion.reset()
        vehicle.ediff.reset()
        vehicle.pose_tracker.reset(start_pos[0], start_pos[1], 0.0)
        vehicle.v_est = 0.0
        if track_tracker is not None:
            track_tracker.reset(start_pos[:2])

    def _inject_perturbation(delta_yaw_rad: float, fwd_shove_m: float = 0.0, lat_shift_m: float = 0.0):
        gx, gy, gyaw = vehicle.get_ground_truth_pose()
        # Robot forward in Webots world: (-sin(gyaw), cos(gyaw)); Right: (cos(gyaw), sin(gyaw))
        nx = gx + (-math.sin(gyaw)) * fwd_shove_m + math.cos(gyaw) * lat_shift_m
        ny = gy + math.cos(gyaw) * fwd_shove_m + math.sin(gyaw) * lat_shift_m
        nyaw = _wrap_pi(gyaw + delta_yaw_rad)
        if vehicle._trans_field:
            vehicle._trans_field.setSFVec3f([float(nx), float(ny), 0.0275])
        if vehicle._rot_field:
            vehicle._rot_field.setSFRotation([0.0, 0.0, 1.0, float(nyaw)])
        if vehicle.robot_node:
            try:
                vehicle.robot_node.setVelocity([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
            except Exception:
                pass
        for wn in vehicle.wheel_nodes:
            try:
                wn.setVelocity([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
            except Exception:
                pass
        for m in vehicle.motors.values():
            if m:
                m.setVelocity(0.0)
        # Step 1 physics tick so IMU/sensors refresh at new pose without clearing breadcrumbs
        robot.step(STEP_MS_INT)
        vehicle.fusion.v_est = 0.0
        vehicle.fusion.v_wheels = 0.0
        vehicle.fusion.v_front = 0.0
        vehicle.fusion.v_rear = 0.0
        vehicle.v_est = 0.0
        return gyaw

    def _truly_wrong_way(gx: float, gy: float, gyaw: float) -> Optional[bool]:
        """Is the car really facing backwards? Known for the flat world only: an oval round one centre wall from
        (0, 0.6) to (2.4, 0.6), driven anticlockwise. None on other worlds."""
        if on_race_track:
            return None
        forward_yaw = math.atan2(gy - 0.6, gx - min(max(gx, 0.0), 2.4))
        return abs(_wrap_pi(gyaw - forward_yaw)) >= math.radians(90.0)

    def _run_spin_scenario(
        name: str,
        drive_s: float,
        delta_yaw_rad: float,
        fwd_shove_m: float = 0.0,
        lat_shift_m: float = 0.0,
        max_rec_s: float = 4.5,
        raise_pillars: bool = False,
        min_post_dist_m: float = 0.40,
        align_tol_deg: float = 45.0,
        at_lap_m: Optional[float] = None,
    ) -> Dict[str, Any]:
        """Drives for drive_s, or until that place on the lap (dist_m in the lap line), then turns the car round."""
        _set_pillars(raise_pillars)
        _reset_world_robot()
        sim_t = 0.0
        flipped = False
        pre_ww = 0

        steps_drive = int(round(drive_s / DT))
        for _ in range(steps_drive):
            if robot.step(STEP_MS_INT) == -1:
                break
            sim_t += DT
            if obs_manager is not None:
                obs_manager.update(sim_t)
            telem, _ = vehicle.step(dt=DT, full_telemetry=False)
            if telem.get("is_wrong_way"):
                pre_ww += 1
            if abs(vehicle.fusion.roll_deg) > 70.0 or abs(vehicle.fusion.pitch_deg) > 70.0:
                flipped = True
            if at_lap_m is not None:
                track_tracker.update(vehicle.get_ground_truth_pose()[:2])
                if 0.0 <= track_tracker.prev_s - at_lap_m < 0.5:
                    break

        pre_yaw = _inject_perturbation(delta_yaw_rad, fwd_shove_m=fwd_shove_m, lat_shift_m=lat_shift_m)
        pgx, pgy, pgyaw = vehicle.get_ground_truth_pose()
        n_bc = len(vehicle.watchdog.breadcrumb_watchdog.breadcrumbs)
        print(
            f"[WrongWayEval:{name}] Injected at gt=({pgx:.2f},{pgy:.2f},{math.degrees(pgyaw):.1f}deg) "
            f"pt=({vehicle.pose_tracker.x:.2f},{vehicle.pose_tracker.y:.2f},{math.degrees(vehicle.pose_tracker.yaw):.1f}deg) "
            f"pre_yaw={math.degrees(pre_yaw):.1f}deg bcs={n_bc}",
            flush=True,
        )
        t_spin = sim_t
        detect_lat = None
        rec_done_lat = None
        was_in_180 = False
        aligned_at_exit = False
        retriggers = 0
        post_rec_dist = 0.0
        prev_pos = vehicle.get_ground_truth_pose()[:2]

        steps_rec = int(round(max_rec_s / DT))
        for step_idx in range(steps_rec):
            if robot.step(STEP_MS_INT) == -1:
                break
            sim_t += DT
            if obs_manager is not None:
                obs_manager.update(sim_t)
            telem, planner_ran = vehicle.step(dt=DT, full_telemetry=False)
            gx, gy, gyaw = vehicle.get_ground_truth_pose()
            if abs(vehicle.fusion.roll_deg) > 70.0 or abs(vehicle.fusion.pitch_deg) > 70.0:
                flipped = True

            is_ww = bool(vehicle.last_aww_status and vehicle.last_aww_status.is_wrong_way)
            rec_state = str(vehicle.recovery_manager.state)
            in_180 = ("CORRECTIVE_180" in rec_state)

            if planner_ran and step_idx in (2, 12, 30, 45, 60, 90, 120, 150, 180):
                rays = vehicle.last_aww_status.sightline_rays if vehicle.last_aww_status else []
                n_clr_opp = sum(1 for r in rays if r.get("clear") and r.get("opposing"))
                n_opp = sum(1 for r in rays if r.get("opposing"))
                sub_s = getattr(vehicle.recovery_manager, "corrective_substate", "")
                print(
                    f"  [t+{sim_t-t_spin:.2f}s] gt=({gx:.2f},{gy:.2f},{math.degrees(gyaw):.1f}deg) pt_yaw={math.degrees(vehicle.pose_tracker.yaw):.1f}deg "
                    f"v={vehicle.v_est:.2f} vr={vehicle.get_ground_truth_velocity():.2f} f={vehicle.cached_f_tof:.2f} rec={rec_state}({sub_s}) dir={vehicle.recovery_manager.corrective_steer_dir:+.0f} "
                    f"cmd=({vehicle.recovery_manager.current_cmd_v:.2f},{vehicle.recovery_manager.current_cmd_steer:+.2f}) ww={is_ww} rays={len(rays)} opp={n_opp} clr_opp={n_clr_opp}",
                    flush=True,
                )

            if is_ww and detect_lat is None:
                detect_lat = sim_t - t_spin
            if rec_done_lat is None and was_in_180 and not in_180:
                rec_done_lat = sim_t - t_spin
                aligned_at_exit = abs(_wrap_pi(gyaw - pre_yaw)) <= math.radians(align_tol_deg)
            elif rec_done_lat is not None:
                if is_ww and _truly_wrong_way(gx, gy, gyaw) is not True:  # a right call is no retrigger
                    retriggers += 1
                post_rec_dist += math.hypot(gx - prev_pos[0], gy - prev_pos[1])
            prev_pos = (gx, gy)
            was_in_180 = in_180

        _, _, final_yaw = vehicle.get_ground_truth_pose()
        v_final = float(vehicle.v_est)
        passed = (
            (not flipped)
            and pre_ww == 0
            and detect_lat is not None and detect_lat <= 0.60
            and rec_done_lat is not None and rec_done_lat <= 3.6
            and aligned_at_exit
            and retriggers == 0
            and (post_rec_dist >= min_post_dist_m or v_final >= 0.50)
        )
        return {
            "name": name,
            "passed": bool(passed),
            "pre_ww": int(pre_ww),
            "detect_s": round(detect_lat, 3) if detect_lat is not None else None,
            "rec_done_s": round(rec_done_lat, 3) if rec_done_lat is not None else None,
            "aligned_at_exit": bool(aligned_at_exit),
            "retriggers": int(retriggers),
            "post_rec_dist_m": round(post_rec_dist, 2),
            "v_final": round(v_final, 2),
            "final_yaw_err_deg": round(math.degrees(_wrap_pi(final_yaw - pre_yaw)), 1),
            "flipped": bool(flipped),
        }

    def _run_clean_drive_scenario(
        name: str,
        duration_s: float,
        lower_pillars: bool = False,
        obs_speed_mps: Optional[float] = None,
        min_progress_m: float = 8.0,
        allow_off_track: bool = False,
    ) -> Dict[str, Any]:
        _set_pillars(not lower_pillars)
        _reset_world_robot(obs_speed_mps=obs_speed_mps)
        sim_t = 0.0
        ww_triggers = 0
        ww_fp = 0
        ww_tp = 0
        wrong_way_s = 0.0  # flat world only
        flipped = False
        dist = 0.0
        prev_pos = vehicle.get_ground_truth_pose()[:2]

        steps = int(round(duration_s / DT))
        for _ in range(steps):
            if robot.step(STEP_MS_INT) == -1:
                break
            sim_t += DT
            if obs_manager is not None:
                obs_manager.update(sim_t)
            telem, _ = vehicle.step(dt=DT, full_telemetry=False)
            gx, gy, gyaw_chk = vehicle.get_ground_truth_pose()
            dist += math.hypot(gx - prev_pos[0], gy - prev_pos[1])
            prev_pos = (gx, gy)
            if track_tracker is not None:
                track_tracker.update([gx, gy])
            truth = _truly_wrong_way(gx, gy, gyaw_chk)
            if truth:
                wrong_way_s += DT
            if telem.get("is_wrong_way"):
                ww_triggers += 1
                is_true_pos = bool(truth)
                if track_tracker is not None and track_tracker.n_pts >= 2:
                    i0 = track_tracker.last_idx
                    i1 = (i0 + 1) % track_tracker.n_pts
                    seg_dx = float(track_tracker.traj_pts[i1, 0] - track_tracker.traj_pts[i0, 0])
                    seg_dy = float(track_tracker.traj_pts[i1, 1] - track_tracker.traj_pts[i0, 1])
                    track_fwd_yaw = math.atan2(-seg_dx, seg_dy)
                    if abs(_wrap_pi(gyaw_chk - track_fwd_yaw)) >= math.radians(90.0):
                        is_true_pos = True
                if is_true_pos:
                    ww_tp += 1
                else:
                    ww_fp += 1
                if ww_triggers <= 3:
                    rays_w4 = vehicle.last_aww_status.sightline_rays if vehicle.last_aww_status else []
                    clr_opp = [r for r in rays_w4 if r.get("clear") and r.get("opposing")]
                    print(
                        f"  [W4 WW #{ww_triggers} ({'TP' if is_true_pos else 'FP'}) t={sim_t:.2f}s] gt=({gx:.2f},{gy:.2f},{math.degrees(gyaw_chk):.1f}deg) "
                        f"pt=({vehicle.pose_tracker.x:.2f},{vehicle.pose_tracker.y:.2f},{math.degrees(vehicle.pose_tracker.yaw):.1f}deg) "
                        f"clr_opp={len(clr_opp)} sample={clr_opp[0] if clr_opp else None}",
                        flush=True,
                    )
            if abs(vehicle.fusion.roll_deg) > 70.0 or abs(vehicle.fusion.pitch_deg) > 70.0:
                flipped = True

        prog = float(track_tracker.total_progress_m) if track_tracker is not None else dist
        off_track = bool(track_tracker.off_track) if track_tracker is not None else False
        # A clean drive must not turn the car round either, whether or not the watchdog noticed
        passed = (ww_fp == 0) and wrong_way_s <= 1.0 and (not flipped) and (allow_off_track or not off_track) and (prog >= min_progress_m)
        return {
            "name": name,
            "passed": bool(passed),
            "ww_fp": int(ww_fp),
            "ww_tp": int(ww_tp),
            "wrong_way_s": round(wrong_way_s, 2),
            "ww_triggers": int(ww_triggers),
            "progress_m": round(prog, 2),
            "off_track": bool(off_track),
            "flipped": bool(flipped),
        }

    if on_race_track:
        suite = {
            "T1_clean_fwd_opponents_25s": lambda: _run_clean_drive_scenario("T1_clean_fwd_opponents_25s", 25.0, obs_speed_mps=1.0, min_progress_m=45.0),
            "T2_clean_rev_opponents_25s": lambda: _run_clean_drive_scenario("T2_clean_rev_opponents_25s", 25.0, obs_speed_mps=-1.0, min_progress_m=15.0, allow_off_track=True),
            "T3_midrace_straight_180": lambda: _run_spin_scenario("T3_midrace_straight_180", 20.0, math.pi, at_lap_m=22.2, min_post_dist_m=0.50),
            "T4_midrace_corner_160": lambda: _run_spin_scenario("T4_midrace_corner_160", 20.0, math.radians(160.0), at_lap_m=17.0, min_post_dist_m=0.50, align_tol_deg=60.0),
            "T5_midrace_shoved_wall_180": lambda: _run_spin_scenario("T5_midrace_shoved_wall_180", 20.0, math.pi, at_lap_m=14.9, fwd_shove_m=0.55, lat_shift_m=0.10, min_post_dist_m=0.50),
        }
    else:
        suite = {
            "W1_straight_180": lambda: _run_spin_scenario("W1_straight_180", 1.25, math.pi),
            "W2_wall_hug_right_170": lambda: _run_spin_scenario("W2_wall_hug_right_170", 1.25, math.radians(170.0), lat_shift_m=0.22),
            "W3_wall_hug_left_170": lambda: _run_spin_scenario("W3_wall_hug_left_170", 1.25, math.radians(-170.0), lat_shift_m=-0.22),
            "W4_shoved_fwd_180": lambda: _run_spin_scenario("W4_shoved_fwd_180", 1.25, math.pi, fwd_shove_m=0.60),
            "W5_diagonal_135_spin": lambda: _run_spin_scenario("W5_diagonal_135_spin", 1.25, math.radians(135.0)),
            "W6_pillar_occluded_spin": lambda: _run_spin_scenario("W6_pillar_occluded_spin", 1.25, math.pi, max_rec_s=3.5, raise_pillars=True, min_post_dist_m=0.40),
            "W7_hairpin_clean_endurance": lambda: _run_clean_drive_scenario("W7_hairpin_clean_endurance", 15.0, lower_pillars=True, min_progress_m=18.0),
        }

    selected = list(suite.keys()) if req_scenarios == "all" else [s.strip() for s in req_scenarios.split(",") if s.strip() in suite]
    results = []
    for s_name in selected:
        print(f"[WrongWayEval] Running {s_name}...", flush=True)
        res = suite[s_name]()
        results.append(res)
        print(f"[WrongWayEval] {'PASS' if res['passed'] else 'FAIL'} {s_name}: {res}", flush=True)

    payload = {"world": world_tag, "results": results, "all_passed": all(r["passed"] for r in results),
               "suite": list(suite)}
    if out_path:
        os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
        with open(out_path, "w", encoding="utf-8") as f:
            json.dump(payload, f, indent=2)

    if hasattr(robot, "simulationQuit"):
        robot.simulationQuit(0 if payload["all_passed"] else 1)


# ==============================================================================
# MODE 3C: AUTOMATED ONLINE TRACTION (MU) ESTIMATOR EVALUATION (WEBOTS 3D)
# ==============================================================================
def run_traction_eval(robot: any, vehicle: FolkraceVehicle) -> None:
    """
    Runs 3D Webots physics tests for OnlineTractionEstimator on the loaded track:
      1. clean_tire_pace: High clean-silicone tire friction (0.95) — zero false decay.
      2. dusty_degrading_adaptive: Clean (0.95) -> dusty (0.50) mid-run friction drop,
         verifying smooth downward adaptation & improved stability vs fixed high mu.
      3. proximity_recovery_freeze: Verifies f_tof < 0.25 and recovery maneuvers
         freeze mu_est with zero corruption.
    """
    out_path = os.environ.get("TRAC_EVAL_OUT", "")
    req_scenarios = [
        s.strip().lower()
        for s in os.environ.get("TRAC_EVAL_SCENARIOS", "all").split(",")
        if s.strip()
    ]
    all_names = ["clean_tire_pace", "upward_clean_recovery", "dusty_degrading_adaptive", "proximity_recovery_freeze"]
    selected = all_names if ("all" in req_scenarios or not req_scenarios) else [
        n for n in all_names if n in req_scenarios
    ]

    traj_csv = lap_line_csv(robot)
    obs_engine = ReverseObstacleEngine(traj_csv, speed_mps=0.0)
    obs_manager = MovingObstacleManager(
        robot=robot,
        engine=obs_engine,
        obstacle_names=MOVING_OBSTACLE_NAMES,
        elevation_z=MOVING_OBSTACLE_Z_ELEVATION,
        speed_mps=0.0,
        direction=1,
    )
    track_tracker = WebotsTrackProgressTracker(traj_csv)
    track_walls_3d = load_track_walls_3d(robot.getWorldPath())
    start_pos, start_rot = world_start_pose(vehicle)

    # Discover WorldInfo -> contactProperties for material1=="tire" (tire-to-floor)
    tire_friction_field = None
    if vehicle.is_supervisor and hasattr(robot, "getRoot"):
        try:
            root = robot.getRoot()
            children = root.getField("children")
            for i in range(children.getCount()):
                node = children.getMFNode(i)
                if node and node.getTypeName() == "WorldInfo":
                    cp_list = node.getField("contactProperties")
                    for j in range(cp_list.getCount()):
                        cp = cp_list.getMFNode(j)
                        if not cp:
                            continue
                        m1 = cp.getField("material1").getSFString()
                        m2 = cp.getField("material2").getSFString()
                        if m1 == "tire" and m2 in ("default", ""):
                            tire_friction_field = cp.getField("coulombFriction")
                            break
                    break
        except Exception as e:
            print(f"[TractionEval] Warning: Could not locate tire ContactProperties: {e}", flush=True)

    def _set_tire_mu(mu_val: float) -> bool:
        if tire_friction_field is None:
            return False
        try:
            if tire_friction_field.getCount() > 0:
                tire_friction_field.setMFFloat(0, float(mu_val))
            else:
                tire_friction_field.insertMFFloat(0, float(mu_val))
            return True
        except Exception as e:
            print(f"[TractionEval] Warning: set tire friction failed: {e}", flush=True)
            return False

    def _reset_trial(tire_mu: float, est_enabled: bool, shadow_mode: bool = False, mu_clean: float = 0.92):
        _set_tire_mu(tire_mu)
        vehicle.reset(start_pos=start_pos, start_rot=start_rot)
        obs_manager.park()
        te = vehicle.brain.traction_estimator
        te.enabled = bool(est_enabled)
        te.shadow_mode = bool(shadow_mode)
        vehicle.brain.reset_traction_estimator(mu_clean=mu_clean)
        if not est_enabled:
            vehicle.brain.set_dynamic_mu(mu_clean)
        vehicle.mu_val = float(vehicle.brain.mu_val)
        if hasattr(robot, "simulationResetPhysics"):
            robot.simulationResetPhysics()
        for m in vehicle.motors.values():
            if m:
                m.setPosition(float("inf"))
                m.setVelocity(0.0)
        for s in vehicle.servos.values():
            if s:
                s.setPosition(0.0)
        for _ in range(10):
            robot.step(STEP_MS_INT)
        vehicle.fusion.reset()
        vehicle.ediff.reset()
        vehicle.pose_tracker.reset(start_pos[0], start_pos[1], 0.0)
        vehicle.v_est = 0.0
        track_tracker.reset(start_pos[:2])

    def _run_drive_loop(
        duration_s: float,
        drop_time_s: Optional[float] = None,
        drop_mu: float = 0.50,
        drop_ramp_s: float = 0.0,
        start_mu: float = 0.95,
    ) -> Dict[str, Any]:
        sim_t = 0.0
        dropped = False
        last_mu_set = float(start_mu)
        crashed = False
        crash_reason = "none"
        slip_frames = 0
        near_wall_frames = 0
        recovery_frames = 0
        freeze_violations = 0
        speeds = []
        corner_speeds_late = []
        mu_trace = []
        frz_counts: Dict[str, int] = {}
        sat_counts: Dict[str, int] = {}
        prev_mu_est = float(vehicle.brain.traction_estimator.mu_est)

        steps = int(round(duration_s / DT))
        for _ in range(steps):
            if robot.step(STEP_MS_INT) == -1:
                break
            sim_t += DT
            if drop_time_s is not None and sim_t >= drop_time_s:
                if drop_ramp_s > 0.0:
                    frac = min(1.0, (sim_t - drop_time_s) / drop_ramp_s)
                    cur_target_mu = start_mu + frac * (drop_mu - start_mu)
                    if abs(cur_target_mu - last_mu_set) >= 0.01 or (frac >= 1.0 and not dropped):
                        _set_tire_mu(cur_target_mu)
                        last_mu_set = cur_target_mu
                        if frac >= 1.0 and not dropped:
                            dropped = True
                            print(f"[TractionEval] Ramped Webots tire friction -> {drop_mu:.2f} by t={sim_t:.2f}s", flush=True)
                elif not dropped:
                    _set_tire_mu(drop_mu)
                    dropped = True
                    print(f"[TractionEval] Dropped Webots tire friction -> {drop_mu:.2f} at t={sim_t:.2f}s", flush=True)

            telem, planner_ran = vehicle.step(dt=DT, full_telemetry=False)
            gx, gy, _ = vehicle.get_ground_truth_pose()
            track_tracker.update([gx, gy])

            v_cur = float(vehicle.get_ground_truth_velocity())
            if sim_t >= 0.5:
                speeds.append(v_cur)
                if planner_ran:
                    trac = telem.get("traction") or vehicle.brain.last_traction_res
                    mu_cur = float(trac.get("mu_est", vehicle.brain.mu_val))
                    f_tof_cur = float(telem.get("f_tof", 2.4))
                    rec_cur = str(telem.get("recovery_state", "NORMAL_DRIVE")).upper()
                    is_rec = rec_cur not in ("NORMAL_DRIVE", "DRIVE", "STUCKRECOVERYSTATE.NORMAL_DRIVE")
                    if is_rec:
                        recovery_frames += 1
                    if (f_tof_cur < 0.25 or is_rec) and abs(mu_cur - prev_mu_est) > 1e-6:
                        freeze_violations += 1
                    prev_mu_est = mu_cur
                    mu_trace.append(mu_cur)
                    if drop_time_s is None or sim_t >= drop_time_s:
                        if trac.get("frozen"):
                            fr = str(trac.get("freeze_reason", "unknown"))
                            frz_counts[fr] = frz_counts.get(fr, 0) + 1
                        else:
                            st = str(trac.get("sat_state", "NONE"))
                            sat_counts[st] = sat_counts.get(st, 0) + 1
                    if abs(float(vehicle.cached_target_steer)) > 0.20 and (drop_time_s is None or sim_t > drop_time_s + 4.0):
                        corner_speeds_late.append(v_cur)

            if str(telem.get("slip_state", "NORMAL")) != "NORMAL":
                slip_frames += 1

            wall_d = min_wall_distance_3d(track_walls_3d, gx, gy, vehicle.get_ground_truth_z())
            if wall_d < 0.08:
                near_wall_frames += 1
            if wall_d < 0.045:
                crashed = True
                crash_reason = "wall_collision"
                break

            if abs(vehicle.fusion.roll_deg) > 70.0 or abs(vehicle.fusion.pitch_deg) > 70.0:
                crashed = True
                crash_reason = "flipped"
                break
            if track_tracker.off_track:
                crashed = True
                crash_reason = "off_track"
                break

        return {
            "duration_s": round(sim_t, 2),
            "distance_m": round(float(track_tracker.total_progress_m), 2),
            "laps": int(track_tracker.current_lap),
            "mean_speed_mps": round(float(np.mean(speeds)) if speeds else 0.0, 3),
            "late_corner_speed_mps": round(float(np.mean(corner_speeds_late)) if corner_speeds_late else 0.0, 3),
            "mu_start": round(mu_trace[0], 4) if mu_trace else 0.92,
            "mu_min": round(min(mu_trace), 4) if mu_trace else 0.92,
            "mu_end": round(mu_trace[-1], 4) if mu_trace else 0.92,
            "updates_down": int(vehicle.brain.traction_estimator.updates_down),
            "updates_up": int(vehicle.brain.traction_estimator.updates_up),
            "slip_frames": int(slip_frames),
            "near_wall_frames": int(near_wall_frames),
            "recovery_frames": int(recovery_frames),
            "freeze_violations": int(freeze_violations),
            "crashed": bool(crashed),
            "crash_reason": crash_reason,
            "frz_counts": frz_counts,
            "sat_counts": sat_counts,
        }

    results = []

    if "clean_tire_pace" in selected:
        _reset_trial(tire_mu=0.95, est_enabled=True, shadow_mode=False, mu_clean=0.92)
        m = _run_drive_loop(duration_s=18.0)
        passed = (
            (not m["crashed"])
            and m["mu_end"] >= SIM_TIRE_MU - 0.06  # the estimate starts at SIM_TIRE_MU and cannot go above it
            and m["distance_m"] >= 25.0
            and m["freeze_violations"] == 0
        )
        res = {"name": "clean_tire_pace", "passed": passed, **m}
        results.append(res)
        print(f"[TractionEval] {'PASS' if passed else 'FAIL'} clean_tire_pace: {res}", flush=True)

    if "upward_clean_recovery" in selected:
        # Start artificially low (0.55, matching Test 5) on clean 0.95 silicone floor -> verify upward floor correction
        _reset_trial(tire_mu=0.95, est_enabled=True, shadow_mode=False, mu_clean=0.55)
        m_up = _run_drive_loop(duration_s=16.0)
        passed = (
            (not m_up["crashed"])
            and m_up["mu_end"] >= m_up["mu_start"] + 0.05
            and m_up["updates_up"] >= 10
            and m_up["updates_up"] > m_up["updates_down"]
            and m_up["freeze_violations"] == 0
        )
        res = {"name": "upward_clean_recovery", "passed": passed, **m_up}
        results.append(res)
        print(f"[TractionEval] {'PASS' if passed else 'FAIL'} upward_clean_recovery: {res}", flush=True)

    if "dusty_degrading_adaptive" in selected:
        # Progressive dust accumulation: tire friction degrades 0.95 -> 0.50 over t=2.0..6.0s,
        # then runs 16s sustained dusty heat comparing fixed high mu=0.95 vs adaptive mu_est.
        _reset_trial(tire_mu=0.95, est_enabled=False, shadow_mode=False, mu_clean=0.95)
        m_fixed = _run_drive_loop(duration_s=22.0, drop_time_s=2.0, drop_mu=0.50, drop_ramp_s=4.0, start_mu=0.95)

        _reset_trial(tire_mu=0.95, est_enabled=True, shadow_mode=False, mu_clean=0.92)
        m_adapt = _run_drive_loop(duration_s=22.0, drop_time_s=2.0, drop_mu=0.50, drop_ramp_s=4.0, start_mu=0.95)

        adapted_down = (m_adapt["mu_end"] <= 0.78) and (m_adapt["updates_down"] >= 10)
        safer_or_clean = (not m_adapt["crashed"]) and (
            m_fixed["crashed"]
            or m_adapt["distance_m"] >= m_fixed["distance_m"]
            or m_adapt["slip_frames"] <= m_fixed["slip_frames"]
            or m_adapt["recovery_frames"] <= m_fixed["recovery_frames"]
        )
        passed = adapted_down and safer_or_clean and (m_adapt["freeze_violations"] == 0)
        res = {
            "name": "dusty_degrading_adaptive",
            "passed": passed,
            "adaptive": m_adapt,
            "fixed_high_mu": m_fixed,
        }
        results.append(res)
        print(f"[TractionEval] {'PASS' if passed else 'FAIL'} dusty_degrading_adaptive: {res}", flush=True)

    if "proximity_recovery_freeze" in selected:
        # Place the robot facing close to a wall to trigger f_tof < 0.25 and recovery
        _reset_trial(tire_mu=0.80, est_enabled=True, shadow_mode=False, mu_clean=0.92)
        if vehicle._rot_field:
            yaw = start_rot[3] + 0.5 * math.pi
            x, y = start_pos[0], start_pos[1]
            for _ in range(200):  # move up to the wall ahead, at most 2 m
                if min_wall_distance_3d(track_walls_3d, x, y, start_pos[2]) <= 0.15:
                    break
                x, y = x - 0.01 * math.sin(yaw), y + 0.01 * math.cos(yaw)
            vehicle._trans_field.setSFVec3f([x, y, start_pos[2]])
            vehicle._rot_field.setSFRotation([0.0, 0.0, 1.0, yaw])
            vehicle.pose_tracker.reset(x, y, yaw)
        m_prox = _run_drive_loop(duration_s=5.0)
        passed = (
            m_prox["freeze_violations"] == 0
            and abs(m_prox["mu_end"] - SIM_TIRE_MU) <= 0.03
            # otherwise the car never came near the wall and nothing was tested
            and (m_prox["recovery_frames"] > 0 or "close_tof" in m_prox["frz_counts"])
        )
        res = {"name": "proximity_recovery_freeze", "passed": passed, **m_prox}
        results.append(res)
        print(f"[TractionEval] {'PASS' if passed else 'FAIL'} proximity_recovery_freeze: {res}", flush=True)

    payload = {
        "world": os.path.basename(robot.getWorldPath()),
        "tire_contact_controlled": tire_friction_field is not None,
        "results": results,
        "all_passed": all(r["passed"] for r in results) if results else False,
        "suite": all_names,
    }
    if out_path:
        os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
        with open(out_path, "w", encoding="utf-8") as f:
            json.dump(payload, f, indent=2)

    if hasattr(robot, "simulationQuit"):
        robot.simulationQuit(0 if payload["all_passed"] else 1)


# ==============================================================================
# MODE 3: GA OPTIMIZER HEADLESS EVALUATION WORKER
# ==============================================================================
def run_ga_worker(robot: any, vehicle: FolkraceVehicle) -> None:
    from ga_planner_config import (
        BASE_WORKER_PORT,
        TRACK1_MOVING_OBSTACLE_SPEED_MPS,
        TRACK2_MOVING_OBSTACLE_SPEED_MPS,
        USE_TRACK2,
        GA_SCENARIOS,
        combine_scenario_fitness,
        compute_scalar_fitness,
        compute_efficiency_multiplier,
        race_start,
    )

    worker_port = int(os.environ.get("GA_WORKER_PORT", BASE_WORKER_PORT))
    opp_trace_dir = os.environ.get("FOLKRACE_OPP_TRACE_DIR", "").strip()
    print(f"[GA Worker] Initializing on TCP port {worker_port} (world={os.path.basename(robot.getWorldPath())})...", flush=True)

    traj_csv = lap_line_csv(robot)
    obs_engine = ReverseObstacleEngine(traj_csv, speed_mps=TRACK1_MOVING_OBSTACLE_SPEED_MPS)
    obs_manager = MovingObstacleManager(
        robot=robot,
        engine=obs_engine,
        obstacle_names=MOVING_OBSTACLE_NAMES,
        elevation_z=MOVING_OBSTACLE_Z_ELEVATION,
        speed_mps=TRACK1_MOVING_OBSTACLE_SPEED_MPS,
    )
    world_places = [(opp["spawn_pos"], opp["spawn_rot"]) for opp in obs_manager.opponent_robots]
    track_walls_3d = load_track_walls_3d(robot.getWorldPath())
    start_pos, start_rot = world_start_pose(vehicle)

    server_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server_sock.bind(("127.0.0.1", worker_port))
    server_sock.listen(5)
    server_sock.setblocking(False)

    print(f"[GA Worker {worker_port}] Ready for evaluation requests.", flush=True)

    pillar_homes: Dict[str, Tuple[Any, List[float]]] = {}

    def _move_pillars(shift: Optional[List[float]]) -> None:
        """Puts every pillar this far (x, y) from its place in the world file; None = back to it."""
        if shift is None and not pillar_homes:
            return
        if not pillar_homes:
            children = robot.getRoot().getField("children")
            for k in range(children.getCount()):
                node = children.getMFNode(k)
                name = node.getField("name").getSFString() if node.getField("name") else ""
                if name.startswith("slalom_pillar"):
                    pillar_homes[name] = (node, list(node.getField("translation").getSFVec3f()))
        dx, dy = shift or (0.0, 0.0)
        for node, (x, y, z) in pillar_homes.values():
            node.getField("translation").setSFVec3f([x + dx, y + dy, z])

    def _run_single_trial(
        gene_dict: Dict[str, Any],
        duration_s: float,
        obstacle_speed_mps: float,
        park_opponents: bool = False,
        scenario: Optional[Dict[str, Any]] = None,
    ) -> Dict[str, Any]:
        # Reset vehicle and obstacles with specific speed
        obs_engine.speed_mps = float(obstacle_speed_mps)
        obs_manager.speed_mps = float(obstacle_speed_mps)
        scenario = scenario or {}
        reverse_lap = bool(scenario.get("reverse_lap", False))
        trial_rot = [0.0, 0.0, 1.0, start_rot[3] + math.pi] if reverse_lap else start_rot
        trial_pos = start_pos
        for opp, (pos, rot) in zip(obs_manager.opponent_robots, world_places):  # an earlier trial may have moved them
            opp["spawn_pos"], opp["spawn_rot"] = pos, rot
        if "rivals_seed" in scenario:
            places = rivals_ahead(traj_csv, start_pos, len(obs_manager.opponent_robots), scenario["rivals_seed"], reverse_lap)
            for opp, (pos, rot) in zip(obs_manager.opponent_robots, places):
                opp["spawn_pos"], opp["spawn_rot"] = pos, rot
        if "line_up_seed" in scenario:
            poses = random_line_up(traj_csv, len(obs_manager.opponent_robots), scenario["line_up_seed"])
            trial_pos, trial_rot = poses[0]
            for opp, (pos, rot) in zip(obs_manager.opponent_robots, poses[1:]):
                opp["spawn_pos"], opp["spawn_rot"] = pos, rot

        if "start_offset" in scenario:  # not placed exactly: metres to the left, metres ahead, degrees to the left
            side, ahead, turn_deg = (float(v) for v in scenario["start_offset"])
            yaw = trial_rot[3]
            trial_pos = [trial_pos[0] - side * math.cos(yaw) - ahead * math.sin(yaw),
                         trial_pos[1] - side * math.sin(yaw) + ahead * math.cos(yaw), trial_pos[2]]
            trial_rot = [0.0, 0.0, 1.0, yaw + math.radians(turn_deg)]
        _move_pillars(scenario.get("pillar_shift"))

        vehicle.tof_seed = int(scenario.get("noise_seed", scenario.get("line_up_seed", SIM_TOF_NOISE_SEED)))
        obs_manager.restore()
        vehicle.reset(start_pos=trial_pos, start_rot=trial_rot)
        obs_manager.reset(scenario.get("opponent_dirs"), scenario.get("start_slots"))
        if park_opponents:
            obs_manager.park()
        if hasattr(robot, "simulationResetPhysics"):
            robot.simulationResetPhysics()
        vehicle.configure(gene_dict)
        known = scenario.get("known_track") or {}  # {"map": path, "position": "true" or "matched"}
        vehicle.brain.use_known_track(known.get("map"), known.get("position", "matched"))

        # Re-assert velocity mode and standstill after simulationResetPhysics
        for m in vehicle.motors.values():
            if m:
                m.setPosition(float("inf"))
                m.setVelocity(0.0)
        for s in vehicle.servos.values():
            if s:
                s.setPosition(0.0)

        # Step 3 frames to flush physics and settle contact points
        for _ in range(3):
            robot.step(STEP_MS_INT)

        track_tracker = WebotsTrackProgressTracker(traj_csv, reverse=reverse_lap)
        track_tracker.reset(trial_pos[:2])

        sim_time = 0.0
        crashed = False
        crash_reason = "none"
        stalled = False
        stall_duration_s = 0.0
        opponent_contacts = 0
        opp_travel_m: List[float] = []
        last_obs_positions: List[Tuple[float, float]] = []
        contact_wins = 0
        last_contact_t = -1.0
        pending_contacts: List[Tuple[float, float]] = []  # (time to judge, progress at contact)
        true_speeds = []
        lap_times_s: List[float] = []
        last_lap_num = 0
        last_lap_time_s = 0.50  # account for 0.50s physics warmup
        flow_confs: List[float] = []
        planner_steps = 0
        line_steps = 0  # on the known racing line
        shield_steps = 0
        shield_episodes = 0
        prev_shield_on = False
        shield_breakdown: Dict[str, int] = {}
        recovery_steps = 0
        near_wall_steps = 0
        trace_ring: Any = deque(maxlen=25)
        drive_trace: Any = [] if scenario.get("trace") else None
        opp_trace: Any = {"meta": [], "tof": [], "opp": [], "opp_z": [], "flow": []} if opp_trace_dir else None

        total_steps = int(math.ceil(duration_s / DT))

        for _ in range(total_steps):
            if robot.step(STEP_MS_INT) == -1:
                crashed = True
                crash_reason = "sim_terminated"
                break

            sim_time += DT
            obs_positions = [] if park_opponents else obs_manager.update(sim_time)
            telemetry, planner_ran = vehicle.step(dt=DT, full_telemetry=False)

            gx, gy, gyaw = vehicle.get_ground_truth_pose()
            gz = vehicle.get_ground_truth_z()
            v_cur = telemetry.get("v_fused", 0.0)
            true_speeds.append(v_cur)

            closest_wall_m = 9.99
            if len(track_walls_3d) > 0:
                closest_wall_m = min_wall_distance_3d(track_walls_3d, gx, gy, gz)
                if closest_wall_m < 0.08:
                    near_wall_steps += 1

            if len(opp_travel_m) == len(obs_positions):
                for k, (ox, oy) in enumerate(obs_positions):
                    opp_travel_m[k] += math.hypot(ox - last_obs_positions[k][0], oy - last_obs_positions[k][1])
            else:
                opp_travel_m = [0.0] * len(obs_positions)
            last_obs_positions = obs_positions

            min_opp_m = 9.99
            for ox, oy in obs_positions:
                d_obs = math.hypot(gx - ox, gy - oy)
                if d_obs < min_opp_m:
                    min_opp_m = d_obs

            if planner_ran and drive_trace is not None:
                drive_trace.append([sim_time, gx, gy, gyaw, gz, vehicle.get_ground_truth_velocity(), vehicle.v_est,
                                    vehicle.cached_target_speed, vehicle.cached_target_steer, vehicle.cached_yaw_rate,
                                    float(vehicle.was_recovering), float(telemetry.get("plan_ms", 0.0)),
                                    *_known_state(vehicle.brain), *[c for o in obs_positions for c in o]])
            if planner_ran:
                planner_steps += 1
                det_in = vehicle.brain.opponent_detector.last_input
                if opp_trace is not None and det_in is not None:
                    r_, p_, v_, dt_, pitch_, blocked_, _place = det_in
                    opp_trace["meta"].append([sim_time, *p_, v_, dt_, pitch_, float(blocked_), gx, gy, gyaw, gz])
                    opp_trace["tof"].append(list(r_))
                    opp_trace["opp"].append([c for o in obs_positions for c in o])
                    opp_trace["opp_z"].append(obs_manager.heights() if obs_positions else [])
                    opp_trace["flow"].append([float(a) for a in vehicle.brain.track_flow.last_input])
                if telemetry.get("track_flow_locked"):
                    flow_confs.append(float(telemetry.get("track_flow_conf", 0.0)))
                mode_s = str(telemetry.get("mode", ""))
                line_steps += "KNOWN_LINE" in mode_s
                sh_d = vehicle.brain.last_plan_res.get("shield") or {}
                sh_on = bool(sh_d.get("active") or sh_d.get("reverse_suggested") or ("SHIELD" in mode_s))
                if sh_on:
                    shield_steps += 1
                    c_name = str(sh_d.get("chosen_name") or "active")
                    shield_breakdown[c_name] = shield_breakdown.get(c_name, 0) + 1
                if sh_on and not prev_shield_on:
                    shield_episodes += 1
                prev_shield_on = sh_on
                if any(k in mode_s for k in ("PIVOT", "ESCAPE", "DECEL_CENTER")):
                    recovery_steps += 1

                sh_bits = (
                    ("S" if sh_d.get("straight_safe") else ".")
                    + ("Z" if sh_d.get("straight_zero_safe") else ".")
                    + ("L" if sh_d.get("k2_left_safe") else ".")
                    + ("R" if sh_d.get("k2_right_safe") else ".")
                    + ("l" if sh_d.get("k1_left_safe") else ".")
                    + ("r" if sh_d.get("k1_right_safe") else ".")
                )
                trace_ring.append({
                    "t": round(sim_time, 3),
                    "mode": mode_s,
                    "v": round(float(v_cur), 2),
                    "vc": round(float(telemetry.get("v_cmd", 0.0)), 2),
                    "st": round(float(telemetry.get("steer_deg", 0.0)), 1),
                    "ft": round(float(telemetry.get("f_tof", 0.0)), 2),
                    "wm": round(float(closest_wall_m), 3),
                    "om": round(float(min_opp_m), 2),
                    "sh": sh_d.get("chosen_name") if sh_on else None,
                    "sb": sh_bits,
                    "w": int(telemetry.get("winner_id", 0)),
                    "xy": [round(float(gx), 2), round(float(gy), 2)],
                })

            track_tracker.update([gx, gy])
            if track_tracker.current_lap > last_lap_num:
                lap_times_s.append(round(sim_time - last_lap_time_s, 3))
                last_lap_time_s = sim_time
                last_lap_num = track_tracker.current_lap

            # 1. Check Wall Collisions
            if closest_wall_m < 0.045:
                crashed = True
                crash_reason = "wall_collision"
                break

            # 2. Dynamic Opponent Contacts / Legacy Cylinder Collisions
            if obs_positions and min_opp_m < 0.27 and obs_manager.touches_opponent((gx, gy, gyaw), gz):
                if sim_time - last_contact_t > 0.30:
                    opponent_contacts += 1
                    pending_contacts.append((sim_time + 0.50, track_tracker.total_progress_m))
                last_contact_t = sim_time
            # A contact is won when we are at least 0.35 m further half a second later
            while pending_contacts and sim_time >= pending_contacts[0][0]:
                if track_tracker.total_progress_m - pending_contacts.pop(0)[1] >= 0.35:
                    contact_wins += 1
            for ox, oy in obs_positions:
                d_obs = math.hypot(gx - ox, gy - oy)
                if not obs_manager.is_physical_robots and d_obs < 0.12:
                    crashed = True
                    crash_reason = "obstacle_collision"
                    break
            if crashed:
                break

            # 2b. Check Flip / Rollover
            if abs(vehicle.fusion.roll_deg) > 70.0 or abs(vehicle.fusion.pitch_deg) > 70.0:
                crashed = True
                crash_reason = "flipped"
                break

            # 3. Check Off-Track
            if track_tracker.off_track:
                crashed = True
                crash_reason = "off_track"
                break

            # 4. Check Stalling
            if v_cur < 0.15 and sim_time > 1.5:
                stall_duration_s += DT
                if stall_duration_s > 3.0:
                    stalled = True
                    break
            else:
                stall_duration_s = max(0.0, stall_duration_s - DT)

        for m in vehicle.motors.values():
            if m:
                m.setVelocity(0.0)
        obs_manager.set_paused(True)

        total_dist = float(track_tracker.total_progress_m)
        mean_speed = float(np.mean(true_speeds)) if true_speeds else 0.0
        mean_speed = max(0.0, min(V_MAX_CRUISE, mean_speed))

        if math.isnan(total_dist) or total_dist <= 0.10:
            total_dist = 0.0
            if not crashed:
                crashed = True
                crash_reason = "negligible_distance"

        tf = getattr(vehicle.brain, "track_flow", None)
        flow_locked = bool(tf.locked) if tf is not None else False
        flow_lap_len = round(float(tf.lap_length_m), 2) if (tf is not None and tf.locked) else 0.0
        flow_lock_t = round(float(tf.closure_time_s), 2) if (tf is not None and tf.closure_time_s is not None) else None
        flow_mean_conf = round(float(np.mean(flow_confs)), 3) if flow_confs else 0.0

        trial_metrics = {
            "distance_m": round(total_dist, 3),
            "mean_speed_mps": round(mean_speed, 3),
            "laps_completed": int(track_tracker.current_lap),
            "lap_times_s": lap_times_s,
            "lap1_time_s": lap_times_s[0] if len(lap_times_s) >= 1 else None,
            "mean_lap2plus_s": round(float(np.mean(lap_times_s[1:])), 3) if len(lap_times_s) >= 2 else None,
            "duration_s": round(sim_time, 2),
            "eval_duration_s": round(duration_s, 2),
            "crashed": bool(crashed),
            "crash_reason": crash_reason,
            "stalled": bool(stalled),
            "opponent_contacts": int(opponent_contacts),
            "contact_wins": int(contact_wins),
            "opponent_speeds_mps": [round(d / max(0.1, sim_time), 2) for d in opp_travel_m],
            "planner_steps": int(planner_steps),
            "line_share": round(line_steps / max(1, planner_steps), 3),
            "shield_steps": int(shield_steps),
            "shield_episodes": int(shield_episodes),
            "shield_breakdown": shield_breakdown,
            "recovery_steps": int(recovery_steps),
            "near_wall_steps": int(near_wall_steps),
            "crash_trace": list(trace_ring) if (crashed or stalled) else [],
            "flow_locked": flow_locked,
            "flow_lock_time_s": flow_lock_t,
            "flow_lap_len_m": flow_lap_len,
            "flow_mean_conf": flow_mean_conf,
            "obstacle_speed_mps": float(obstacle_speed_mps),
        }
        if drive_trace:
            np.save(scenario["trace"], np.array(drive_trace, dtype=np.float64))
        if opp_trace is not None and opp_trace["meta"]:
            # Detector input and true positions, scored by tools/run_webots_opponent_tests.py
            path = os.path.join(opp_trace_dir, f"trace_{worker_port}_{time.time_ns()}.npz")
            np.savez_compressed(path, **{k: np.array(v, dtype=np.float64) for k, v in opp_trace.items()})
            trial_metrics["opp_trace"] = path
        trial_metrics["compute_multiplier"] = round(compute_efficiency_multiplier(gene_dict), 4)
        trial_metrics["fitness"] = round(compute_scalar_fitness(trial_metrics, gene_dict=gene_dict, eval_duration_s=duration_s), 2)
        return trial_metrics

    def evaluate_scenarios(
        gene_dict: Dict[str, Any], duration_s: float, names: List[str], line_up_seed: Optional[int] = None,
        race_seed: Optional[int] = None,
    ) -> Dict[str, Any]:
        """Drives the named GA scenarios and combines them into one result.

        line_up_seed: start from a random line-up instead of the poses in the world file.
        race_seed: a race of its own from the world's start (race_start). The map works only from there.
        """
        extra = {} if line_up_seed is None else {"line_up_seed": int(line_up_seed)}
        if race_seed is not None:
            extra.update(race_start(race_seed))
        on_map = {"known_track": {"map": world_map_path(robot)}}
        runs = {
            name: _run_single_trial(
                gene_dict, duration_s, TRACK1_MOVING_OBSTACLE_SPEED_MPS,
                scenario={**GA_SCENARIOS[name], **extra, **(on_map if GA_SCENARIOS[name].get("known_map") else {})},
            )
            for name in names
        }
        ms = list(runs.values())
        crashed_runs = [m for m in ms if m["crashed"]]
        return {
            "distance_m": round(float(np.mean([m["distance_m"] for m in ms])), 3),
            "mean_speed_mps": round(float(np.mean([m["mean_speed_mps"] for m in ms])), 3),
            "laps_completed": min(m["laps_completed"] for m in ms),
            "duration_s": round(sum(m["duration_s"] for m in ms), 2),
            "eval_duration_s": round(duration_s, 2),
            "crashed": bool(crashed_runs),
            "crash_reason": crashed_runs[0]["crash_reason"] if crashed_runs else "none",
            "stalled": any(m["stalled"] for m in ms),
            "opponent_contacts": sum(m["opponent_contacts"] for m in ms),
            "contact_wins": sum(m["contact_wins"] for m in ms),
            "fitness": round(combine_scenario_fitness({n: m["fitness"] for n, m in runs.items()}), 2),
            "scenario_metrics": runs,
        }

    def evaluate_candidate(
        gene_dict: Dict[str, Any],
        duration_s: float,
        use_track2: bool = USE_TRACK2,
        park_opponents: bool = False,
        line_up_seed: Optional[int] = None,
        trial: Optional[Dict[str, Any]] = None,
    ) -> Dict[str, Any]:
        # Track 1: Primary track with moving obstacles at 1.00 m/s
        m1 = _run_single_trial(
            gene_dict,
            duration_s,
            obstacle_speed_mps=TRACK1_MOVING_OBSTACLE_SPEED_MPS,
            park_opponents=park_opponents,
            scenario={**({} if line_up_seed is None else {"line_up_seed": int(line_up_seed)}), **(trial or {})},
        )
        fit1 = float(m1.get("fitness", -5000.0))

        if (not use_track2) or park_opponents:
            m1_out = dict(m1)
            m1_out["track1_metrics"] = dict(m1)
            m1_out["track2_metrics"] = None
            return m1_out

        # Track 2: Secondary track with moving obstacles the other way at 1.00 m/s (reverse)
        m2 = _run_single_trial(
            gene_dict,
            duration_s,
            obstacle_speed_mps=TRACK2_MOVING_OBSTACLE_SPEED_MPS,
            park_opponents=False,
        )
        fit2 = float(m2.get("fitness", -5000.0))

        # Smart asymmetric average: 65% realistic forward-traffic racing (Track 1) + 35% extreme
        # all-wrong-way stress test (Track 2), plus 15% min-floor so wrong-way crashes still hurt heavily
        composite_fitness = 0.85 * (0.65 * fit1 + 0.35 * fit2) + 0.15 * min(fit1, fit2)

        # Composite metrics reporting mean distance/speed across both tracks
        crashed = m1.get("crashed", False) or m2.get("crashed", False)
        stalled = m1.get("stalled", False) or m2.get("stalled", False)
        crash_reason = m1.get("crash_reason") if m1.get("crashed", False) else (m2.get("crash_reason") if m2.get("crashed", False) else "none")

        composite_metrics = {
            "distance_m": round(0.5 * (float(m1.get("distance_m", 0.0)) + float(m2.get("distance_m", 0.0))), 3),
            "mean_speed_mps": round(0.5 * (float(m1.get("mean_speed_mps", 0.0)) + float(m2.get("mean_speed_mps", 0.0))), 3),
            "laps_completed": int(min(int(m1.get("laps_completed", 0)), int(m2.get("laps_completed", 0)))),
            "duration_s": round(float(m1.get("duration_s", 0.0)) + float(m2.get("duration_s", 0.0)), 2),
            "eval_duration_s": round(duration_s, 2),
            "crashed": bool(crashed),
            "crash_reason": crash_reason,
            "stalled": bool(stalled),
            "compute_multiplier": round(min(float(m1.get("compute_multiplier", 1.0)), float(m2.get("compute_multiplier", 1.0))), 4),
            "fitness": round(composite_fitness, 2),
            "track1_metrics": m1,
            "track2_metrics": m2,
        }
        return composite_metrics

    while True:
        conn = None
        try:
            conn, _ = server_sock.accept()
        except (BlockingIOError, socket.error):
            if robot.step(STEP_MS_INT) == -1:
                break
            time.sleep(0.002)
            continue

        if conn is None:
            continue

        conn.setblocking(True)
        conn.settimeout(60.0)
        raw_req = ""
        while "\n" not in raw_req:
            try:
                chunk = conn.recv(4096).decode("utf-8")
                if not chunk:
                    break
                raw_req += chunk
            except Exception:
                break

        if not raw_req.strip():
            conn.close()
            continue

        try:
            req_data = json.loads(raw_req.strip())
            cmd = req_data.get("cmd", "EVAL")

            if cmd == "PING":
                resp = json.dumps({"status": "PONG"}) + "\n"
                conn.sendall(resp.encode("utf-8"))
            elif cmd == "SHUTDOWN":
                resp = json.dumps({"status": "SHUTDOWN_OK"}) + "\n"
                conn.sendall(resp.encode("utf-8"))
                conn.close()
                break
            elif cmd in ("EVAL", "EVALUATE"):
                genes = req_data.get("genes", {})
                duration_s = float(req_data.get("duration_s", 20.0))
                use_track2 = bool(req_data.get("use_track2", USE_TRACK2))
                park_opponents = bool(req_data.get("park_opponents", False))
                scenarios = req_data.get("scenarios")
                if scenarios:
                    metrics = evaluate_scenarios(genes, duration_s, list(scenarios), req_data.get("line_up_seed"),
                                                 req_data.get("race_seed"))
                else:
                    metrics = evaluate_candidate(
                        genes, duration_s, use_track2=use_track2, park_opponents=park_opponents,
                        line_up_seed=req_data.get("line_up_seed"), trial=req_data.get("trial"),
                    )
                resp = json.dumps({"status": "OK", "metrics": metrics}) + "\n"
                conn.sendall(resp.encode("utf-8"))
            else:
                resp = json.dumps({"status": "ERROR", "error": f"Unknown cmd: {cmd}"}) + "\n"
                conn.sendall(resp.encode("utf-8"))
        except Exception as e:
            err_resp = json.dumps({"status": "ERROR", "error": str(e)}) + "\n"
            try:
                conn.sendall(err_resp.encode("utf-8"))
            except Exception:
                pass
        finally:
            try:
                conn.close()
            except Exception:
                pass

    server_sock.close()


# ==============================================================================
# MODE 4: PHYSICAL OPPONENT ROBOT DRIVER (FROZEN RIVAL PROFILES)
# ==============================================================================
# Sizes and masses are in tools/import_track.py. All other genes come from data/opponent_genome.json, which
# the optimizer never writes, so the opponents stay the same during and between runs.
OPPONENT_PROFILES: Dict[str, Dict[str, Any]] = {
    "opponent_400g": {  # as fast as it can go
        "planner_decimation": 2,  # 60 Hz
        "planner_phase": 1,
        "genes": {"v_cruise_max": 4.00, "r_inflation_m": 0.065},
    },
    "opponent_500g": {  # slightly slower
        "planner_decimation": 4,  # 30 Hz
        "planner_phase": 1,
        "genes": {"v_cruise_max": 2.70, "r_inflation_m": 0.070},
    },
    "opponent_700g": {  # very slow
        "planner_decimation": 4,  # 30 Hz
        "planner_phase": 3,
        "genes": {"v_cruise_max": 0.90, "v_cruise_min": 0.60},
    },
    # track_main_rivals.wbt: almost as fast as we are, for overtaking. The factors are tuned so that they lap at about
    # 97, 91 and 85% of our speed; tools/run_webots_opponent_tests.py --solo-repeats 4 prints the real speeds.
    "rival_400g": {"planner_decimation": 2, "planner_phase": 1, "genes": {}, "speed_factor": 0.99},
    "rival_450g": {"planner_decimation": 2, "planner_phase": 1, "genes": {}, "speed_factor": 0.92},
    "rival_500g": {"planner_decimation": 2, "planner_phase": 1, "genes": {}, "speed_factor": 0.845},
}


def run_opponent_driver(robot: any, role: str) -> None:
    """Runs a frozen, lightweight autonomous controller for a physical opponent robot."""
    profile = OPPONENT_PROFILES[role]
    base_genes: Dict[str, Any] = {}
    best_path = os.path.join(GA_OPTIMIZER_DIR, "data", "opponent_genome.json")
    if os.path.exists(best_path):
        try:
            with open(best_path, "r", encoding="utf-8") as f:
                cfg = json.load(f)
            base_genes = dict(cfg.get("genes") or cfg.get("best_genome") or {})
        except Exception:
            base_genes = {}

    # They drive as they always did, so that results stay comparable
    frozen_genes = {**base_genes, "brake_for_moving": 0, **profile["genes"]}
    base_v_max = float(frozen_genes.get("v_cruise_max", 2.0))
    decim = int(profile.get("planner_decimation", 2))
    phase = int(profile.get("planner_phase", 0)) % max(1, decim)

    vehicle = FolkraceVehicle(
        robot,
        is_supervisor=False,
        genes=frozen_genes,
        planner_decimation=decim,
        planner_phase=phase,
        defer_tof_enable=(phase > 0),
        disable_alt_solver=True,
    )
    vehicle.speed_factor = float(profile.get("speed_factor", 1.0))
    print(
        f"[Opponent:{role}] Active (decim={decim}, phase={phase}, v_max={base_v_max:.2f} m/s, "
        f"mu={frozen_genes.get('mu_friction', 0.8):.2f})",
        flush=True,
    )

    if phase > 0:
        for _ in range(phase):
            if robot.step(STEP_MS_INT) == -1:
                return
        vehicle.enable_tof_sensors()

    last_custom = ""
    last_trial = -1
    paused = False

    while robot.step(STEP_MS_INT) != -1:
        raw_custom = ""
        if hasattr(robot, "getCustomData"):
            try:
                raw_custom = robot.getCustomData() or ""
            except Exception:
                raw_custom = ""

        if raw_custom and raw_custom != last_custom:
            last_custom = raw_custom
            try:
                msg = json.loads(raw_custom)
                paused = bool(msg.get("paused", False))
                trial_id = int(msg.get("trial", -1))
                speed_scale = max(0.2, min(1.5, float(msg.get("speed_scale", 1.0))))
                if trial_id != last_trial:
                    last_trial = trial_id
                    vehicle.reset()
                    for m in vehicle.motors.values():
                        if m:
                            m.setPosition(float("inf"))
                            m.setVelocity(0.0)
                    for s in vehicle.servos.values():
                        if s:
                            s.setPosition(0.0)
                    scaled_v = max(0.60, min(V_MAX_CRUISE, base_v_max * speed_scale))
                    vehicle.v_cruise_max = scaled_v
                    vehicle.brain.v_cruise_max = scaled_v
                    vehicle.planner.v_cruise_max = scaled_v
                    vehicle.watchdog.set_mode("OPTION_1_BREADCRUMB")
            except Exception:
                pass

        if paused:
            for m in vehicle.motors.values():
                if m:
                    m.setVelocity(0.0)
            continue

        vehicle.step(dt=DT, full_telemetry=False, build_telemetry=False)


# ==============================================================================
# ENTRY POINT
# ==============================================================================
def main():
    if not WEBOTS_AVAILABLE:
        print("[ToF Controller] Error: Webots Python API not found.", flush=True)
        return

    # Check controllerArgs BEFORE env vars: Webots passes worker env vars to all 4 robots!
    opp_role = None
    for arg in sys.argv[1:]:
        if arg in OPPONENT_PROFILES or arg.startswith("opponent_"):
            opp_role = arg
            break
    if opp_role is not None:
        robot = Robot()
        run_opponent_driver(robot, opp_role)
        return

    # Use Supervisor if available, falling back to Robot
    try:
        robot = Supervisor()
        is_supervisor = True
    except Exception:
        robot = Robot()
        is_supervisor = False

    vehicle = FolkraceVehicle(robot, is_supervisor=is_supervisor)

    # Determine mode: GA worker, Wrong-Way Eval, Champion preview, Fast champion drive, or Racing studio
    mode = os.environ.get("WEBOTS_CONTROLLER_MODE", "").lower()
    if os.environ.get("GA_WORKER_PORT") or mode in ("ga_eval", "eval", "ga"):
        run_ga_worker(robot, vehicle)
    elif mode in ("wrong_way_eval", "aww_eval"):
        run_wrong_way_eval(robot, vehicle)
    elif mode in ("traction_eval", "mu_eval"):
        run_traction_eval(robot, vehicle)
    elif mode in ("fast_drive", "pure_drive", "realtime_drive", "fast_preview"):
        run_fast_champion_drive(robot, vehicle)
    elif mode in ("preview", "champion_preview", "replay"):
        run_champion_preview(robot, vehicle)
    else:
        run_racing_studio(robot, vehicle)


if __name__ == "__main__":
    main()

