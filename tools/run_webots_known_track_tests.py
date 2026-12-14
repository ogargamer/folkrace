#!/usr/bin/env python3
"""
Webots test: does the robot drive better when it knows the track before the start?

Three cases on the same track, from the same random start places (a little off to the side, ahead and in heading) and
with the same sensor noise, so they can be compared run by run:

  today     no map, as the car drives now
  true      the map and the racing line, with the true position from Webots: the upper limit
  matched   the same, but the place comes from the ToF, the IMU and the wheels (brain/known_track.py)

each alone on the track and with the three opponents. The map comes from tools/make_track_map.py.

  python tools/run_webots_known_track_tests.py                                  # all cases, 12 runs each
  python tools/run_webots_known_track_tests.py --cases today,matched --runs 4 --solo
  python tools/run_webots_known_track_tests.py --cases matched --pillar-shift 0.25,-0.2     # the map is wrong
  python tools/run_webots_known_track_tests.py --set line_speed_scale=1.0       # other line settings (genes)
"""

import argparse
import json
import math
import os
import queue
import shutil
import sys
from concurrent.futures import ThreadPoolExecutor
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
GA_DIR = os.path.join(REPO_ROOT, "5_webots", "optimization", "ga_planner_optimizer")
MY_PROJECT_DIR = os.path.join(REPO_ROOT, "5_webots", "simulation", "my_project")
for p in (REPO_ROOT, GA_DIR, MY_PROJECT_DIR, os.path.join(MY_PROJECT_DIR, "controllers", "tof_path_planner")):
    if p not in sys.path:
        sys.path.insert(0, p)

TRACE_DIR = os.path.join(REPO_ROOT, "scratch", "known_track_runs")
CASES = {"today": "", "true": "true", "matched": "matched"}
# How far off the start place can be: metres to the side, metres ahead or back, degrees
START_SIDE_M, START_AHEAD_M, START_TURN_DEG = 0.15, 0.10, 8.0
TOUCH_M = 0.004          # hull this close to a wall or pillar = touching
SAME_TOUCH_S = 0.30      # touches closer together than this are one

T, X, Y, YAW, Z, V_TRUE, V_EST, V_CMD, STEER, YAW_RATE, RECOVER, PLAN_MS, \
    ON_LINE, SURE, EST_X, EST_Y, EST_YAW, SCALE, FIT = range(19)  # columns of a trace


def start_offset(seed: int) -> List[float]:
    rng = np.random.default_rng([seed, 77])
    return [float(rng.uniform(-a, a)) for a in (START_SIDE_M, START_AHEAD_M, START_TURN_DEG)]


class Clearance:
    """Distance from the robot's hull to the walls of its own level and to the pillars."""

    def __init__(self, map_path: str, pillar_shift: Optional[List[float]] = None):
        from obstacle_engine import OWN_HULL_M

        with open(map_path, encoding="utf-8") as f:
            d = json.load(f)
        a = np.array(d["places"])
        self.mid, self.walls, self.n = a[:, :2], (a[:, 3:5], a[:, 5:7]), len(a)
        dx, dy = pillar_shift or (0.0, 0.0)
        self.pillars = [(x + dx, y + dy, r) for x, y, r in d["pillars"]]
        w, l = 0.5 * OWN_HULL_M[0], 0.5 * OWN_HULL_M[1]
        self.box = (w, l)

    def _hull_gap(self, pts: np.ndarray, x: float, y: float, yaw: float) -> np.ndarray:
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = pts[:, 0] - x, pts[:, 1] - y
        bx, by = np.abs(c * dx + s * dy) - self.box[0], np.abs(-s * dx + c * dy) - self.box[1]
        return np.hypot(np.maximum(bx, 0.0), np.maximum(by, 0.0))

    def run(self, t: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        """Gap to the nearest wall and to the nearest pillar in every frame."""
        wall, pillar = np.full(len(t), 9.9), np.full(len(t), 9.9)
        i = int(np.argmin(np.hypot(*(self.mid - t[0, [X, Y]]).T)))
        for k, row in enumerate(t):
            near = np.arange(i - 8, i + 25) % self.n
            i = int(near[np.argmin(np.hypot(*(self.mid[near] - row[[X, Y]]).T))])
            near = np.arange(i - 12, i + 13) % self.n
            wall[k] = min(float(self._hull_gap(w[near], row[X], row[Y], row[YAW]).min()) for w in self.walls)
            if row[Z] < 0.08:
                for x, y, r in self.pillars:
                    pillar[k] = min(pillar[k], float(self._hull_gap(np.array([[x, y]]), row[X], row[Y], row[YAW])[0]) - r)
        return wall, pillar


def place_error(t: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Estimated minus true place while it counts as sure: distance (m), heading (deg), rows."""
    rows = np.flatnonzero(t[:, SURE] > 0.5)
    q = t[rows]
    turn = np.degrees(np.arctan2(np.sin(q[:, EST_YAW] - q[:, YAW]), np.cos(q[:, EST_YAW] - q[:, YAW])))
    return np.hypot(q[:, EST_X] - q[:, X], q[:, EST_Y] - q[:, Y]), np.abs(turn), rows


def episodes(on: np.ndarray, t: np.ndarray) -> int:
    at = t[on]
    return int(len(at) > 0) + int((np.diff(at) > SAME_TOUCH_S).sum())


def drive(args: argparse.Namespace, jobs: List[Tuple[str, bool, int]]) -> List[Dict[str, Any]]:
    from brain.planner_config import load_best_genome_genes
    from ga_evaluator import HeadlessWebotsWorker
    from ga_planner_config import ACTIVE_PLANNER

    world = os.path.join(MY_PROJECT_DIR, "worlds", f"{args.world}.wbt")
    genes = dict(load_best_genome_genes()[0])
    shutil.rmtree(args.traces, ignore_errors=True)
    os.makedirs(args.traces)
    for item in args.set:
        k, v = item.split("=")
        genes[k] = float(v)
    workers: List[Any] = []
    pool: queue.Queue = queue.Queue()
    n = max(1, min(args.cores, len(jobs)))

    def spawn(i: int) -> None:
        w = HeadlessWebotsWorker(worker_id=i, base_port=args.base_port, world_path=world)
        workers.append(w)
        pool.put(w)

    def one(job: Tuple[str, bool, int]) -> Dict[str, Any]:
        case, solo, seed = job
        trace = os.path.join(args.traces, f"{case}_{'solo' if solo else 'traffic'}_{seed:03d}.npy")
        trial: Dict[str, Any] = {"trace": trace, "noise_seed": seed, "start_offset": start_offset(seed)}
        if CASES[case]:
            trial["known_track"] = {"map": os.path.abspath(args.map), "position": CASES[case]}
        if args.pillar_shift:
            trial["pillar_shift"] = args.pillar_shift
        w = pool.get()
        try:
            _, m = w.evaluate(ACTIVE_PLANNER, genes, duration_s=args.duration, use_track2=False, park_opponents=solo, trial=trial)
        finally:
            pool.put(w)
        return {"case": case, "solo": solo, "seed": seed, "trace": trace, **m}

    try:
        with ThreadPoolExecutor(max_workers=n) as ex:
            list(ex.map(spawn, range(n)))
            return list(ex.map(one, jobs))
    finally:
        for w in workers:
            w.stop_process()


def report(runs: List[Dict[str, Any]], clear: Clearance) -> None:
    print(f"{'case':16} {'runs':>4} {'dist m':>12} {'lap 1':>6} {'later laps':>12} {'best':>5} {'ended':>6} {'wall':>5} "
          f"{'pillar':>6} {'robots':>6} {'reversed':>8}")
    for r in runs:
        if not os.path.exists(r["trace"]):
            r["lost"] = True
            continue
        t = np.load(r["trace"])
        wall, pillar = clear.run(t)
        r["wall_touches"], r["pillar_touches"] = episodes(wall < TOUCH_M, t[:, T]), episodes(pillar < TOUCH_M, t[:, T])
        r["reversals"] = episodes(t[:, RECOVER] > 0.5, t[:, T])
        r["on_line"], r["sure"] = float((t[:, ON_LINE] > 0.5).mean()), float(t[:, SURE].mean())
        off, turn, rows = place_error(t)
        go = int(np.argmax(np.abs(t[:, V_EST]) > 0.05))
        r["start_err"] = [float(off[rows <= go][-1]), float(turn[rows <= go][-1])] if (rows <= go).any() else None
        r["_off"], r["_turn"] = off[rows > go], turn[rows > go]
        r["nearest_pillar"], r["plan_ms"] = float(pillar.min()), float(np.median(t[:, PLAN_MS]))
    for solo in (True, False):
        for case in dict.fromkeys(r["case"] for r in runs):
            g = [r for r in runs if r["case"] == case and r["solo"] == solo and not r.get("lost")]
            if not g:
                continue
            dist = np.array([r["distance_m"] for r in g])
            later = np.array([x for r in g for x in r["lap_times_s"][1:]])
            first = [r["lap_times_s"][0] for r in g if r["lap_times_s"]]
            ended = sum(bool(r["crashed"] or r["stalled"]) for r in g)
            err = dist.std(ddof=1) / math.sqrt(len(dist)) if len(dist) > 1 else 0.0
            print(f"{case + (' solo' if solo else ' +3'):16} {len(g):4d} {dist.mean():6.1f} ±{err:4.1f} "
                  f"{np.mean(first) if first else math.nan:6.2f} "
                  f"{later.mean() if len(later) else math.nan:6.2f} ±{later.std() if len(later) else 0:4.2f} "
                  f"{later.min() if len(later) else math.nan:5.2f} {ended:6d} "
                  f"{sum(r['wall_touches'] for r in g):5d} {sum(r['pillar_touches'] for r in g):6d} "
                  f"{sum(r['opponent_contacts'] for r in g):6d} {sum(r['reversals'] for r in g):8d}")
    print(f"\n{'case':16} {'on the line':>11} {'place sure':>10} {'start error':>16} {'driving error: median, 95%, worst':>34} {'plan ms':>8}")
    for solo in (True, False):
        for case in dict.fromkeys(r["case"] for r in runs):
            g = [r for r in runs if r["case"] == case and r["solo"] == solo and not r.get("lost")]
            if not g:
                continue
            start = [r["start_err"] for r in g if r["start_err"]]
            off, turn = np.concatenate([r["_off"] for r in g]), np.concatenate([r["_turn"] for r in g])
            line = f"{case + (' solo' if solo else ' +3'):16} {np.mean([r['on_line'] for r in g]):11.0%} {np.mean([r['sure'] for r in g]):10.0%} "
            if case == "matched" and len(off) and start:
                a, b = np.mean(start, axis=0), np.max(start, axis=0)
                line += (f"{a[0] * 100:4.1f} cm {a[1]:3.1f}° (worst {b[0] * 100:.1f} cm {b[1]:.1f}°, found {len(start)}/{len(g)}) "
                         f"{np.median(off) * 100:4.1f} {np.percentile(off, 95) * 100:4.1f} {off.max() * 100:5.1f} cm, "
                         f"{np.median(turn):.1f} {np.percentile(turn, 95):.1f}° ")
            print(line + f"{np.mean([r['plan_ms'] for r in g]):8.2f}")
    lost = sum(bool(r.get("lost")) for r in runs)
    if lost:
        print(f"{lost} runs gave no result")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--world", default="track_real_logs")
    ap.add_argument("--map", help="map given to the robot, default: the one of that world")
    ap.add_argument("--cases", default=",".join(CASES))
    ap.add_argument("--runs", type=int, default=12, help="per case, alone and with opponents")
    ap.add_argument("--duration", type=float, default=20.0)
    ap.add_argument("--seed", type=int, default=100, help="first seed; give another one to confirm a result")
    ap.add_argument("--solo", action="store_true", help="only alone on the track")
    ap.add_argument("--traffic", action="store_true", help="only with opponents")
    ap.add_argument("--pillar-shift", type=lambda s: [float(v) for v in s.split(",")], help="x,y metres: the pillars stand elsewhere than in the map")
    ap.add_argument("--set", action="append", default=[], metavar="GENE=VALUE")
    ap.add_argument("--cores", type=int, default=8)
    ap.add_argument("--base-port", type=int, default=10700)
    ap.add_argument("--traces", default=TRACE_DIR)
    ap.add_argument("--json", help="write all results here")
    args = ap.parse_args()
    args.traces = os.path.abspath(args.traces)  # the worker runs in another folder
    own_map = os.path.join(GA_DIR, "data", f"{args.world}_map.json")
    args.map = args.map or own_map

    modes = [m for m, skip in ((True, args.traffic), (False, args.solo)) if not skip]
    jobs = [(c, solo, args.seed + k) for solo in modes for k in range(args.runs) for c in args.cases.split(",")]
    runs = drive(args, jobs)
    report(runs, Clearance(own_map, args.pillar_shift))
    if args.json:
        with open(args.json, "w", encoding="utf-8") as f:
            json.dump([{k: v for k, v in r.items() if k not in ("track1_metrics", "crash_trace", "_off", "_turn")} for r in runs], f)
    return 0


if __name__ == "__main__":
    sys.exit(main())
