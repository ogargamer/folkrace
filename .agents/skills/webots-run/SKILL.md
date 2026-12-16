---
name: webots-run
description: Run and automate Webots simulations on Windows in the background with no window, plus vehicle coordinate frame and steering sign conventions.
---

# Webots Execution & Conventions

## 1. Launching Webots

### Automated runs: background, no window
Webots has no headless mode, and `--minimize` still shows its windows. `tools/webots_background.py` starts it on a separate, never-shown Windows desktop instead. Use it for every run the user did not ask to watch:

- **What to run**: follow `.agents/rules/testing.md`. Most changes need one test or none, not the whole set.
- **Ready-made runners** (already in the background): `tools/run_webots_traction_tests.py`, `tools/run_webots_wrong_way_tests.py`, `tools/run_webots_shield_tests.py`, `tools/run_webots_opponent_tests.py` (opponent detector: found, missed and false; `--replay` rescores the last recordings without Webots, `--compare` prints one line per set of settings, `--walls` checks the learned walls, `--logs` does the comparison on the real `.flog` runs), `tools/benchmark_track_flow.py`, `tools/run_webots_known_track_tests.py` (does a map and racing line made before the race help: no map / true position / matched position; the map comes from `tools/make_track_map.py`, its world `track_real_logs.wbt` is for this test only), and the GA (`ga_evaluator.py`).
- **Track**: all of them drive `track_main.wbt` (bridge, underpass, curves both ways, U-turns) or `track_main_rivals.wbt`; only the W tests use `test_wrong_way.wbt`. Do not add worlds for new tests. To change the track, run `python tools/import_track.py <Track Studio export.wbt>`. A world without its own line in `LAP_LINES` (`tof_path_planner.py`) is measured on the main track.
- **New script**:
  ```python
  from webots_background import BACKGROUND_FLAGS, WEBOTS_BIN, popen_background
  proc = popen_background([WEBOTS_BIN, f"--port={port}", *BACKGROUND_FLAGS, world], env=env, cwd=project_dir,
                          stdout=log, stderr=subprocess.STDOUT)
  ```
  It returns a normal `Popen`. `env` needs `WEBOTS_HOME`, `PATH`, `PYTHONPATH` and `WEBOTS_CONTROLLER_MODE` as set in `tools/run_webots_traction_tests.py`.
- **One-off from a terminal**: `python tools/webots_background.py <world.wbt>` (Ctrl+C stops it).
- **Cleanup**: Webots and its controllers stop when `proc` is killed and when the calling script exits or crashes.
- **Parallel runs**: give each instance its own `--port`.
- **Exit code 3221225477** (`0xC0000005`): Webots crashes on the hidden desktop without `--minimize`. `popen_background` adds the flag when it is missing, so this points to a launch that bypassed it.
- **Exit code 97**: the launcher itself failed; the reason is on stderr.

### Runs the user watches: visible window
Do not hide these, and start them only when the user asks:
- `python 1_launchers/1_champion_preview.py` (3D Webots + live 2D telemetry GUI)
- `python 1_launchers/2_fast_champion_drive.py` (3D drive without GUI/UDP overhead)
- `--render` on the traction and wrong-way runners, `--preview` on the GA

## 2. Automated Benchmarks & Troubleshooting
- **Clean exit**: Use the Webots `Supervisor` API (`robot.simulationQuit(0)`) when a target duration or lap count completes.
- **Controller hangs on start**: Verify the controller name in `.wbt` matches the directory name under `5_webots/simulation/my_project/controllers/`.
- **Empty logs on exit**: Use `flush=True` in `print()` and line-buffered file opens (`buffering=1`).
- **Moving obstacles not moving**: Ensure `.wbt` defines `DEF MOVING_OBSTACLE Solid { ... }`.

## 3. Coordinate Frame & Steering Conventions
- **Robot Body Frame**: `+Y` Forward, `-Y` Backward, `+X` Right, `-X` Left, `+Z` Up.
- **Steering (`cmd_steer_rad`, `steer_deg`) & Yaw (`yaw`, `gyro_z`)**:
  - Positive (`+`) = **Steer Left / CCW**
  - Negative (`-`) = **Steer Right / CW**
  - Steering limit: `max_steering_rad` in `brain/vehicle_config.json` (virtual center angle), used as `MAX_STEERING_RAD`.
- **Recovery Steering Rules** (`RECOVERY_STEER_ANGLE_RAD` in `brain/planner_config.py`, reduced at speed to stay within grip, see `brain/stuck_recovery_manager.py`):
  - Opening on **Left (`X < 0`)**: driving forward steer Left (`+`); reversing steer Right (`-`).
  - Opening on **Right (`X > 0`)**: driving forward steer Right (`-`); reversing steer Left (`+`).

## 4. Simulation Pitfalls & Disproven Planner Ideas
- **Sim realism & determinism:** Realistic steering delay and ToF noise were added 2026-12-13 (older GA scores/genomes are not comparable; the real car still has suspension and slightly higher steering delay). Supervisor `loadState()` undoes `setVisibility()`—keep `_hide_deck_from_tofs` in `vehicle_harness.py`. Always use our own seeded per-trial RNG, never Webots `noise` fields. Multi-run single-process runners accumulate `1e-16` drift, so compare averages. Benchmark timing-sensitive planner changes on an idle PC (time budget changes commands).
- **Do not re-try (disproven in Webots):**
  - Target hold frames / switch-back blocks (all slower; replaced by `path_scout.hpp`; on a Webots tie, prefer less switching).
  - Passing-side selection, shifting the racing line around rivals, pushing rivals, or shrinking unexplained-return clearance (`MovingThingTest` + `LapRobot` in `brain/robot_ahead.py` are on by default; rebuild `.so` on Pi to deploy).
  - ToF per-chip latency correction (`set_sensor_motion` / `tof_age_s`) for driving speed (no gain; 11-deg beam width dominates).
  - Artificial per-wheel back-EMF torque droop via `setAvailableTorque` in `vehicle_harness.py` (Webots default `motorMaxTorque` + ODE drag already sits close to real-car speed in `session_20261215_231123.flog`; throttling wheel torque starved pace and broke `T1` and `clean_tire_pace`).
