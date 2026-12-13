#!/usr/bin/env python3
"""
================================================================================
  AUTOMATED HEADLESS WEBOTS 3D WRONG-WAY & RECOVERY TEST RUNNER
================================================================================
  Launches headless Webots against test_wrong_way.wbt and track_main.wbt
  using WEBOTS_CONTROLLER_MODE=wrong_way_eval, collects structured JSON results,
  and prints a pass/fail summary table. Runs in the background with no window
  (tools/webots_background.py); pass --render to watch it.
  Each scenario gets its own Webots: inside one, a scenario's result shifts with what ran before it.
================================================================================
"""

import argparse
import json
import os
import subprocess
import sys
import time
from typing import Optional
import uuid

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO_ROOT, "tools"))
from webots_background import BACKGROUND_FLAGS, popen_background

WEBOTS_DIR = os.path.join(REPO_ROOT, "5_webots")
MY_PROJECT_DIR = os.path.join(WEBOTS_DIR, "simulation", "my_project")
PLANNERS_DIR = os.path.join(MY_PROJECT_DIR, "controllers", "tof_path_planner")
GA_DIR = os.path.join(WEBOTS_DIR, "optimization", "ga_planner_optimizer")
WEBOTS_BIN = r"C:\Program Files\Webots\msys64\mingw64\bin\webots.exe"

WORLDS = {
    "test_wrong_way": os.path.join(MY_PROJECT_DIR, "worlds", "test_wrong_way.wbt"),
    "track_main": os.path.join(MY_PROJECT_DIR, "worlds", "track_main.wbt"),
}


# The controller's scenario names; a run fails when they no longer match
SCENARIOS = {
    "test_wrong_way": [
        "W1_straight_180", "W2_wall_hug_right_170", "W3_wall_hug_left_170", "W4_shoved_fwd_180",
        "W5_diagonal_135_spin", "W6_pillar_occluded_spin", "W7_hairpin_clean_endurance",
    ],
    "track_main": [
        "T1_clean_fwd_opponents_25s", "T2_clean_rev_opponents_25s", "T3_midrace_straight_180",
        "T4_midrace_corner_160", "T5_midrace_shoved_wall_180",
    ],
}


def run_world_eval(
    world_key: str,
    scenarios: str,
    render: bool,
    timeout_s: float,
    params_json: str = "",
    port: Optional[int] = None,
) -> dict:
    """Runs the named scenarios of one world, one after another. timeout_s is per Webots run."""
    wanted = [s.strip() for s in scenarios.split(",")]
    names = [n for n in SCENARIOS[world_key] if scenarios == "all" or n in wanted]
    if render:  # someone is watching: keep the one window
        return _run_webots(world_key, ",".join(names), render, timeout_s, params_json, port)

    merged = {"world": world_key, "all_passed": True, "results": [], "stdout": "", "elapsed_s": 0.0}
    for name in names:
        data = _run_webots(world_key, name, render, timeout_s, params_json, port)
        results = data.get("results") or [{"name": name, "passed": False, "error": "no result"}]
        if data.get("suite", SCENARIOS[world_key]) != SCENARIOS[world_key]:
            results = results + [{"name": "scenario_list", "passed": False,
                                  "error": f"SCENARIOS in the runner is out of date: {data['suite']}"}]
        merged["results"] += results
        merged["elapsed_s"] = round(merged["elapsed_s"] + data.get("elapsed_s", 0.0), 2)
        if not all(r.get("passed") for r in results):
            merged["all_passed"] = False
            merged["stdout"] += data.get("stdout", "")
    return merged


def _run_webots(
    world_key: str,
    scenarios: str,
    render: bool,
    timeout_s: float,
    params_json: str = "",
    port: Optional[int] = None,
) -> dict:
    world_path = WORLDS[world_key]
    if not os.path.isfile(world_path):
        raise FileNotFoundError(f"World not found: {world_path}")
    if not os.path.isfile(WEBOTS_BIN):
        raise FileNotFoundError(f"Webots executable not found: {WEBOTS_BIN}")

    scratch_dir = os.path.join(REPO_ROOT, "scratch")
    os.makedirs(scratch_dir, exist_ok=True)
    out_json = os.path.join(scratch_dir, f"aww_eval_{world_key}_{uuid.uuid4().hex[:8]}.json")

    env = os.environ.copy()
    webots_home = r"C:\Program Files\Webots"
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
    env["WEBOTS_CONTROLLER_MODE"] = "wrong_way_eval"
    env["AWW_EVAL_WORLD"] = world_key
    env["AWW_EVAL_SCENARIOS"] = scenarios
    env["AWW_EVAL_OUT"] = out_json
    if params_json:
        env["AWW_EVAL_PARAMS_JSON"] = params_json
    env["PYTHONUNBUFFERED"] = "1"

    port_arg = [f"--port={port}"] if port is not None else []
    if render:
        cmd = [WEBOTS_BIN, *port_arg, "--mode=realtime", "--batch", "--stdout", "--stderr", world_path]
        launch = subprocess.Popen
    else:
        cmd = [WEBOTS_BIN, *port_arg, *BACKGROUND_FLAGS, world_path]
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
            "world": world_key,
            "all_passed": False,
            "results": [{"name": f"{world_key}_timeout", "passed": False, "error": f"Timed out after {timeout_s}s"}],
            "stdout": stdout_txt[-1500:],
        }
    finally:
        if os.path.exists(out_json):
            try:
                with open(out_json, "r", encoding="utf-8") as f:
                    data = json.load(f)
            except Exception as e:
                data = {"world": world_key, "all_passed": False, "results": [], "error": str(e)}
            if not data.get("all_passed", False) and stdout_txt:
                data["stdout"] = stdout_txt[-2500:]
            try:
                os.remove(out_json)
            except OSError:
                pass
        else:
            data = {
                "world": world_key,
                "all_passed": False,
                "results": [{"name": f"{world_key}_no_output", "passed": False, "rc": proc.returncode}],
                "stdout": stdout_txt[-1500:] if stdout_txt else "",
            }

    data["elapsed_s"] = round(time.perf_counter() - t0, 2)
    return data


def main() -> int:
    parser = argparse.ArgumentParser(description="Run automated Webots 3D wrong-way & recovery tests.")
    parser.add_argument("--world", choices=["test_wrong_way", "track_main", "all"], default="all")
    parser.add_argument("--scenario", default="all", help="Comma-separated scenario names or 'all'")
    parser.add_argument("--render", action="store_true", help="Launch Webots in real-time rendered mode")
    parser.add_argument("--timeout", type=float, default=240.0, help="Per-world wall-clock timeout in seconds")
    parser.add_argument("--params-json", default="", help="Optional JSON string of parameter overrides")
    parser.add_argument("--port", type=int, default=None, help="Optional Webots port")
    args = parser.parse_args()

    world_list = ["test_wrong_way", "track_main"] if args.world == "all" else [args.world]
    if args.scenario != "all":
        known = [n for wk in world_list for n in SCENARIOS[wk]]
        unknown = [s.strip() for s in args.scenario.split(",") if s.strip() not in known]
        if unknown:
            parser.error(f"unknown scenario {unknown}; choose from {known}")
        world_list = [wk for wk in world_list if any(s.strip() in SCENARIOS[wk] for s in args.scenario.split(","))]

    print("=" * 80)
    print("  HEADLESS WEBOTS 3D WRONG-WAY & RECOVERY TEST SUITE")
    print("=" * 80)

    overall_ok = True
    for wk in world_list:
        print(f"\n--- World: {wk} ---")
        res = run_world_eval(wk, args.scenario, args.render, args.timeout, params_json=args.params_json, port=args.port)
        for r in res.get("results", []):
            tag = "PASS" if r.get("passed") else "FAIL"
            detail = {k: v for k, v in r.items() if k not in ("name", "passed")}
            print(f"  [{tag}] {r.get('name', '?'):30s} | {detail}")
        if not res.get("all_passed", False):
            overall_ok = False
            if res.get("stdout"):
                print("  [Webots tail stdout]:\n" + res["stdout"])
        print(f"  World elapsed: {res.get('elapsed_s', '?')}s")

    print("\n" + "=" * 80)
    print(f"  OVERALL RESULT: {'ALL PASSED' if overall_ok else 'FAILED'}")
    print("=" * 80)
    return 0 if overall_ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
