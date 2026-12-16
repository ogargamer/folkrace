---
trigger: always_on
description: Automated Webots runs must run on the hidden Windows desktop via tools/webots_background.py.
---

# Webots Runs in the Background

Automated Webots runs must never open a window or taskbar entry on the user's desktop.

- **Agents, tests, benchmarks, GA:** start Webots only through `tools/webots_background.py` (`popen_background(...)` in Python, or `python tools/webots_background.py <world.wbt>`). The existing runners (`tools/run_webots_*.py`, `tools/benchmark_track_flow.py`, `ga_evaluator.py`) already do. Never call `webots.exe` directly; `--minimize` and `SW_HIDE` still show windows.
- **Windows the user watches stay visible:** `1_launchers/1_champion_preview.py`, `1_launchers/2_fast_champion_drive.py`, `--render` on the test runners, and the GA `--preview`. Do not hide these, and do not run them yourself unless the user asks to see a run.
- **Stopping:** kill only the process you started. Webots stops with it, and also when the script that started it exits. Never kill `webots*` by name: another session or the user may be running one.
