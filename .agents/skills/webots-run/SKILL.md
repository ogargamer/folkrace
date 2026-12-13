---
name: webots-run
description: Run and automate Webots simulations on Windows in the background with no window, plus vehicle coordinate frame and steering sign conventions.
---

# Webots Execution & Conventions

## 1. Launching Webots

### Automated runs: background, no window
Webots has no headless mode, and `--minimize` still shows its windows. `tools/webots_background.py` starts it on a separate, never-shown Windows desktop instead. Use it for every run the user did not ask to watch:

- **Ready-made runners** (already in the background): `tools/run_webots_traction_tests.py`, `tools/run_webots_wrong_way_tests.py`, `tools/run_webots_shield_tests.py`, `tools/benchmark_track_flow.py`, and the GA (`ga_evaluator.py`).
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
  - Steering limits: ±32.8° (±0.5725 rad) virtual center, from the V2 steering calibration (`max_steering_rad` in `brain/vehicle_config.json`).
- **Recovery Steering Rules** (full lock, `RECOVERY_STEER_ANGLE_RAD = MAX_STEERING_RAD`):
  - Opening on **Left (`X < 0`)**: forward (`v > 0.1 m/s`) steer `+32.8°` (Left); reverse (`v <= 0.1 m/s`) steer `-32.8°` (Right).
  - Opening on **Right (`X > 0`)**: forward (`v > 0.1 m/s`) steer `-32.8°` (Right); reverse (`v <= 0.1 m/s`) steer `+32.8°` (Left).
