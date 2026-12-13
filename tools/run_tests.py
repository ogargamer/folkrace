#!/usr/bin/env python3
"""
Runs the tests for the driving code and prints one pass/fail table.
Which of them a change needs: .agents/rules/testing.md

  python tools/run_tests.py              # offline tests, no Webots
  python tools/run_tests.py --webots     # offline and Webots (background, no window)
  python tools/run_tests.py shield       # only tests whose name contains "shield"

Full output of each test is in scratch/test_logs/<name>.log. Exit code 1 when anything fails.
Not run here: the scripts that need the Pi or spin real motors (2_pi4/benchmark_sl_mpc.py,
tools/esp_control_path_test.py, tools/stm32_foc_trace_test.py).
"""

import argparse
import glob
import os
import subprocess
import sys
import time

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOG_DIR = os.path.join(REPO_ROOT, "scratch", "test_logs")
PLANNER_DIR = "5_webots/simulation/my_project/controllers/tof_path_planner"
TIMEOUT_S = 900

OFFLINE_BENCHES = [
    "tools/shield_sim_bench.py",
    "5_webots/optimization/ga_planner_optimizer/test_ga_optimizer_offline.py",
]

# (name, arguments). Short runs: these check for breakage, they do not prove a tuning gain.
# The shield and track flow runners are left out: they have no pass mark.
WEBOTS_TESTS = [
    ("webots_wrong_way", ["tools/run_webots_wrong_way_tests.py"]),
    ("webots_traction", ["tools/run_webots_traction_tests.py"]),
    # own ports, so that a run started by hand or by another session can go on beside this one
    ("webots_opponent", ["tools/run_webots_opponent_tests.py", "--repeats", "6", "--base-port", "11700",
                         "--traces", "scratch/test_logs/opponent_traces"]),
]


def offline_tests():
    """Every test_*.py is picked up by itself; the benches are listed above."""
    files = sorted(glob.glob("tools/test_*.py", root_dir=REPO_ROOT))
    files += sorted(glob.glob(f"{PLANNER_DIR}/test_*.py", root_dir=REPO_ROOT))
    files += OFFLINE_BENCHES
    return [(os.path.splitext(os.path.basename(f))[0], [f]) for f in files]


def run(name, argv):
    log = os.path.join(LOG_DIR, name + ".log")
    t0 = time.perf_counter()
    with open(log, "w", encoding="utf-8") as out:
        try:
            code = subprocess.run([sys.executable, *argv], cwd=REPO_ROOT, stdout=out, stderr=subprocess.STDOUT,
                                  env={**os.environ, "PYTHONIOENCODING": "utf-8"}, timeout=TIMEOUT_S).returncode
        except subprocess.TimeoutExpired:
            code = "timeout"
    return code, time.perf_counter() - t0, log


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("only", nargs="*", help="run only tests whose name contains one of these")
    ap.add_argument("--webots", action="store_true", help="also run the Webots tests (several minutes)")
    args = ap.parse_args()

    tests = offline_tests() + (WEBOTS_TESTS if args.webots else [])
    if args.only:
        tests = [t for t in tests if any(o in t[0] for o in args.only)]
    if not tests:
        print("No test matches. Webots tests also need --webots.")
        return 1

    os.makedirs(LOG_DIR, exist_ok=True)
    failed = []
    for name, argv in tests:
        code, seconds, log = run(name, argv)
        verdict = "PASS" if code == 0 else "FAIL"
        print(f"{verdict:<7}{name:<34}{seconds:>6.0f} s", flush=True)
        if code != 0:
            failed.append((name, log))
    print(f"\n{len(tests) - len(failed)} of {len(tests)} passed.")
    for name, log in failed:
        print(f"  {name}: {os.path.relpath(log, REPO_ROOT)}")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
