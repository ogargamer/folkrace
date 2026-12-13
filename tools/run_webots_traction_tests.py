#!/usr/bin/env python3
"""
================================================================================
  AUTOMATED WEBOTS 3D ONLINE TRACTION (MU) ESTIMATOR TEST RUNNER
================================================================================
  Launches Webots against track_main.wbt in the background (no window, see
  tools/webots_background.py) with WEBOTS_CONTROLLER_MODE=traction_eval.
  Pass --render to watch it in a normal window.

  Scenarios:
    1. clean_tire_pace           - High clean-silicone friction (0.95)
    2. upward_clean_recovery     - Low dusty start (0.55) on clean (0.95) floor
    3. dusty_degrading_adaptive  - Mid-run drop (0.95 -> 0.50) vs fixed high mu
    4. proximity_recovery_freeze - Wall proximity (f_tof < 0.25) & recovery freeze
================================================================================
"""

import argparse
import json
import os
import subprocess
import sys
import time
import uuid
from typing import Optional

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO_ROOT, "tools"))
from webots_background import BACKGROUND_FLAGS, popen_background

WEBOTS_DIR = os.path.join(REPO_ROOT, "5_webots")
MY_PROJECT_DIR = os.path.join(WEBOTS_DIR, "simulation", "my_project")
PLANNERS_DIR = os.path.join(MY_PROJECT_DIR, "controllers", "tof_path_planner")
GA_DIR = os.path.join(WEBOTS_DIR, "optimization", "ga_planner_optimizer")
WORLD_PATH = os.path.join(MY_PROJECT_DIR, "worlds", "track_main.wbt")
WEBOTS_BIN = os.environ.get(
    "WEBOTS_BIN",
    r"C:\Program Files\Webots\msys64\mingw64\bin\webots.exe",
)


# The controller's scenario names; a run fails when they no longer match
SCENARIOS = ["clean_tire_pace", "upward_clean_recovery", "dusty_degrading_adaptive", "proximity_recovery_freeze"]


def run_traction_suite(
    scenarios: str = "all",
    render: bool = False,
    timeout_s: float = 240.0,
    port: Optional[int] = None,
) -> dict:
    """Each scenario gets its own Webots: inside one, a result shifts with what ran before it."""
    if render:  # someone is watching: keep the one window
        return _run_webots(scenarios, render, timeout_s, port)

    wanted = [s.strip().lower() for s in scenarios.split(",")]
    names = [n for n in SCENARIOS if "all" in wanted or n in wanted]
    merged = {"world": "track_main", "all_passed": bool(names), "results": [], "stdout": "", "elapsed_s": 0.0}
    for name in names:
        data = _run_webots(name, render, timeout_s, port)
        results = data.get("results") or [{"name": name, "passed": False, "error": "no result"}]
        if data.get("suite", SCENARIOS) != SCENARIOS:
            results = results + [{"name": "scenario_list", "passed": False,
                                  "error": f"SCENARIOS in the runner is out of date: {data['suite']}"}]
        merged["results"] += results
        merged["elapsed_s"] = round(merged["elapsed_s"] + data.get("elapsed_s", 0.0), 2)
        if not all(r.get("passed") for r in results):
            merged["all_passed"] = False
            merged["stdout"] += data.get("stdout", "")
    return merged


def _run_webots(
    scenarios: str = "all",
    render: bool = False,
    timeout_s: float = 240.0,
    port: Optional[int] = None,
) -> dict:
    if not os.path.isfile(WORLD_PATH):
        raise FileNotFoundError(f"World not found: {WORLD_PATH}")
    if not os.path.isfile(WEBOTS_BIN):
        raise FileNotFoundError(f"Webots executable not found: {WEBOTS_BIN}")

    scratch_dir = os.path.join(REPO_ROOT, "scratch")
    os.makedirs(scratch_dir, exist_ok=True)
    out_json = os.path.join(scratch_dir, f"traction_eval_{uuid.uuid4().hex[:8]}.json")

    env = os.environ.copy()
    webots_home = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(WEBOTS_BIN))))
    webots_bin_dir = os.path.dirname(WEBOTS_BIN)
    py_dir = os.path.dirname(sys.executable)
    py_scripts = os.path.join(py_dir, "Scripts")
    env["WEBOTS_HOME"] = webots_home
    env["PATH"] = webots_bin_dir + os.pathsep + py_dir + os.pathsep + py_scripts + os.pathsep + env.get("PATH", "")
    env["PYTHONPATH"] = os.pathsep.join([
        PLANNERS_DIR,
        os.path.join(GA_DIR, "data"),
        GA_DIR,
        MY_PROJECT_DIR,
        REPO_ROOT,
    ])
    env["WEBOTS_CONTROLLER_MODE"] = "traction_eval"
    env["TRAC_EVAL_SCENARIOS"] = scenarios
    env["TRAC_EVAL_OUT"] = out_json
    env["PYTHONUNBUFFERED"] = "1"

    port_arg = [f"--port={port}"] if port is not None else []
    if render:
        cmd = [WEBOTS_BIN, *port_arg, "--mode=realtime", "--batch", "--stdout", "--stderr", WORLD_PATH]
        launch = subprocess.Popen
    else:
        cmd = [WEBOTS_BIN, *port_arg, *BACKGROUND_FLAGS, WORLD_PATH]
        launch = popen_background

    t0 = time.perf_counter()
    proc = launch(
        cmd,
        env=env,
        cwd=MY_PROJECT_DIR,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )
    try:
        stdout_txt, _ = proc.communicate(timeout=timeout_s)
    except subprocess.TimeoutExpired:
        if sys.platform == "win32":
            subprocess.run(["taskkill", "/F", "/T", "/PID", str(proc.pid)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        else:
            proc.kill()
        stdout_txt, _ = proc.communicate()
        return {
            "world": "track_main",
            "all_passed": False,
            "results": [{"name": "traction_eval_timeout", "passed": False, "error": f"Timed out after {timeout_s}s"}],
            "stdout": stdout_txt[-1500:],
        }
    finally:
        if os.path.exists(out_json):
            try:
                with open(out_json, "r", encoding="utf-8") as f:
                    data = json.load(f)
            except Exception as e:
                data = {"world": "track_main", "all_passed": False, "results": [], "error": str(e)}
            if not data.get("all_passed", False) and stdout_txt:
                data["stdout"] = stdout_txt[-2500:]
            try:
                os.remove(out_json)
            except OSError:
                pass
        else:
            data = {
                "world": "track_main",
                "all_passed": False,
                "results": [{"name": "traction_eval_no_output", "passed": False, "rc": proc.returncode}],
                "stdout": stdout_txt[-1500:] if stdout_txt else "",
            }

    data["elapsed_s"] = round(time.perf_counter() - t0, 2)
    return data


def main() -> int:
    parser = argparse.ArgumentParser(description="Run automated Webots 3D online traction estimator tests.")
    parser.add_argument("--scenario", default="all", help="Comma-separated scenario names or 'all'")
    parser.add_argument("--render", action="store_true", help="Launch Webots in real-time rendered mode")
    parser.add_argument("--timeout", type=float, default=240.0, help="Wall-clock timeout in seconds")
    parser.add_argument("--port", type=int, default=None, help="Optional Webots port")
    args = parser.parse_args()

    print("=" * 80, flush=True)
    print("  WEBOTS 3D ONLINE TRACTION (MU) ESTIMATOR TEST SUITE", flush=True)
    print("=" * 80, flush=True)

    res = run_traction_suite(
        scenarios=args.scenario,
        render=args.render,
        timeout_s=args.timeout,
        port=args.port,
    )
    for r in res.get("results", []):
        tag = "PASS" if r.get("passed") else "FAIL"
        detail = {k: v for k, v in r.items() if k not in ("name", "passed")}
        print(f"  [{tag}] {r.get('name', '?'):28s} | {detail}", flush=True)
    if not res.get("all_passed", False) and res.get("stdout"):
        print("  [Webots tail stdout]:\n" + res["stdout"], flush=True)
    print(f"  Elapsed: {res.get('elapsed_s', '?')}s", flush=True)

    print("=" * 80, flush=True)
    print(f"  OVERALL RESULT: {'ALL PASSED' if res.get('all_passed') else 'FAILED'}", flush=True)
    print("=" * 80, flush=True)
    return 0 if res.get("all_passed") else 1


if __name__ == "__main__":
    raise SystemExit(main())
