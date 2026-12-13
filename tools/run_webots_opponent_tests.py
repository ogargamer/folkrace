#!/usr/bin/env python3
"""
Webots test for the opponent detector (brain/opponent_detector.py).

Drives against three rivals that are almost as fast as we are (track_rivals.wbt) in the background, records
what the detector was given together with the true positions of all robots, then runs the detector over the
recordings and scores it. Every run starts from another random line-up (--seed):

  false detections   nothing but wall (or no robot at all) at the reported place
  sure               the same, counting only reports marked `sure`
  found encounters   times an opponent was in front and visible, and was reported at least once
  following          time behind a robot driving the same way, and how much of it the robot was reported

The recordings are kept, so settings can be compared in seconds without driving again:

  python tools/run_webots_opponent_tests.py                                  # drive, record, score
  python tools/run_webots_opponent_tests.py --replay                         # score the last recordings
  python tools/run_webots_opponent_tests.py --replay --set OPP_MIN_SPEED_MPS=0.8 --speed-error 1.1

Exit code 1 when there are more false detections than --max-false allows.
"""

import argparse
import glob
import math
import os
import queue
import shutil
import sys
from concurrent.futures import ThreadPoolExecutor
from typing import Any, Dict, List, Tuple

import numpy as np

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
GA_DIR = os.path.join(REPO_ROOT, "5_webots", "optimization", "ga_planner_optimizer")
MY_PROJECT_DIR = os.path.join(REPO_ROOT, "5_webots", "simulation", "my_project")
for p in (REPO_ROOT, GA_DIR, MY_PROJECT_DIR):
    if p not in sys.path:
        sys.path.insert(0, p)

TRACE_DIR = os.path.join(REPO_ROOT, "scratch", "opponent_traces")

MATCH_M = 0.30           # a report this close to the middle of a real robot is right
NEAR_M = 0.45            # a false one this close was still a robot, just placed badly
VISIBLE_RANGE_M = 1.2    # an encounter: a robot this near, ahead, and hit by some zone
VISIBLE_ANGLE_RAD = math.radians(45.0)
ENCOUNTER_GAP_S = 0.5
ENCOUNTER_MIN_S = 0.25
FOLLOW_MIN_MPS = 0.3     # following: the robot ahead drives our way at least this fast, and so do we
FOLLOW_GAP_S = 0.3


# ------------------------------------------------------------------------------ driving
def record(args: argparse.Namespace) -> None:
    from brain.planner_config import load_best_genome_genes
    from ga_evaluator import DEFAULT_WORLD_PATH, FIGURE8_WORLD_PATH, HeadlessWebotsWorker
    from ga_planner_config import ACTIVE_PLANNER

    shutil.rmtree(TRACE_DIR, ignore_errors=True)
    os.makedirs(TRACE_DIR)
    os.environ["FOLKRACE_OPP_TRACE_DIR"] = TRACE_DIR
    genes = dict(load_best_genome_genes()[0])

    # (label, world, scenario or None for a solo run)
    rivals_world = os.path.join(os.path.dirname(DEFAULT_WORLD_PATH), "track_rivals.wbt")
    jobs = [("rivals", rivals_world, "forward")] * args.repeats
    jobs += [("solo", rivals_world, None)] * args.solo_repeats
    jobs += [("solo_bridge", FIGURE8_WORLD_PATH, None)] * args.bridge_repeats
    n_bridge = min(args.bridge_repeats, max(1, args.cores // 4))
    worlds = [FIGURE8_WORLD_PATH] * n_bridge + [rivals_world] * max(1, args.cores - n_bridge)
    print(f"Driving {len(jobs)} runs of {args.duration:.0f} s with {len(worlds)} background workers...", flush=True)

    workers: List[Any] = []
    pools: Dict[str, queue.Queue] = {w: queue.Queue() for w in set(worlds)}

    def spawn(i: int) -> None:
        w = HeadlessWebotsWorker(worker_id=i, base_port=args.base_port, world_path=worlds[i])
        workers.append(w)
        pools[worlds[i]].put(w)

    def drive(k: int) -> None:
        label, world, scenario = jobs[k]
        w = pools[world].get()
        try:
            _, m = w.evaluate(ACTIVE_PLANNER, genes, duration_s=args.duration, use_track2=False,
                              park_opponents=scenario is None, scenarios=[scenario] if scenario else None,
                              line_up_seed=args.seed + k if scenario else None)
        finally:
            pools[world].put(w)
        m = (m.get("scenario_metrics") or {}).get(scenario, m)
        if m.get("opp_trace"):
            os.replace(m["opp_trace"], os.path.join(TRACE_DIR, f"{label}_{k:02d}.npz"))
        else:
            print(f"  {label}: no recording ({m.get('crash_reason', 'worker failed')})", flush=True)

    try:
        with ThreadPoolExecutor(max_workers=len(worlds)) as ex:
            list(ex.map(spawn, range(len(worlds))))
            list(ex.map(drive, range(len(jobs))))
    finally:
        for w in workers:
            w.stop_process()


# ------------------------------------------------------------------------------ scoring
def score(path: str, speed_error: float = 1.0) -> Dict[str, Any]:
    """Runs the detector over one recording. speed_error: 1.1 = the car believes it drives 10% too fast."""
    from brain.opponent_detector import OpponentDetector

    d = np.load(path)
    meta, tof, opp = d["meta"], d["tof"], d["opp"]
    n_opp = opp.shape[1] // 2 if opp.ndim == 2 else 0
    det = OpponentDetector()
    x = y = 0.0
    prev = meta[0]
    false: List[Tuple[float, Any]] = []
    false_wall: List[Tuple[float, Any]] = []  # those with no robot near
    hits: List[Tuple[float, int, Any]] = []
    wrong_way = direction_checks = 0
    near: List[List[float]] = [[] for _ in range(n_opp)]
    behind: List[List[Tuple[float, bool, bool]]] = [[] for _ in range(n_opp)]  # (t, reported, sure)
    for k in range(len(meta)):
        t, px, py, pyaw, v, dt, pitch, blocked, _, _, _, _ = meta[k]
        # Stretch the car's own path, as slipping wheels would
        x, y = x + (px - prev[1]) * speed_error, y + (py - prev[2]) * speed_error
        prev = meta[k]
        found = det.update(tof[k], (x, y, pyaw), v * speed_error, dt, pitch, bool(blocked))
        # The ToF frame is one planner step old, so compare with the true positions back then
        j = max(0, k - 1)
        gx, gy, gyaw = meta[j][8:11]
        c, s = math.cos(gyaw), math.sin(gyaw)
        rel = []
        for o in range(n_opp):
            wx, wy = opp[j][2 * o] - gx, opp[j][2 * o + 1] - gy
            rel.append((c * wx + s * wy, -s * wx + c * wy))
        for o, (rx, ry) in enumerate(rel):
            if math.hypot(rx, ry) < VISIBLE_RANGE_M and abs(math.atan2(rx, ry)) < VISIBLE_ANGLE_RAD and _is_seen(tof[k], rx, ry):
                near[o].append(t)
                if v > FOLLOW_MIN_MPS and _forward_speed(meta, opp, o, j) > FOLLOW_MIN_MPS:
                    here = [f for f in found if math.hypot(f.x - rx, f.y - ry) < MATCH_M]
                    behind[o].append((t, bool(here), any(f.sure for f in here)))
        for f in found:
            dist = [math.hypot(f.x - rx, f.y - ry) for rx, ry in rel]
            if dist and min(dist) < MATCH_M:
                o = int(np.argmin(dist))
                hits.append((t, o, f))
                v_fwd = _forward_speed(meta, opp, o, j)
                if abs(v_fwd) > 0.3:
                    direction_checks += 1
                    wrong_way += int((v_fwd < 0.0) != f.oncoming)
            else:
                false.append((t, f))
                if not dist or min(dist) >= NEAR_M:
                    false_wall.append((t, f))

    encounters = found_enc = sure_enc = 0
    delays = []
    for o in range(n_opp):
        for a, b in _groups(near[o]):
            if b - a < ENCOUNTER_MIN_S:
                continue
            encounters += 1
            first = [t for t, oo, _ in hits if oo == o and a - 0.1 <= t <= b + 0.3]
            if first:
                found_enc += 1
                delays.append(first[0] - a)
            sure_enc += any(oo == o and f.sure and a - 0.1 <= t <= b + 0.3 for t, oo, f in hits)
    false_groups = _groups([t for t, _ in false])
    return {
        "minutes": (meta[-1][0] - meta[0][0]) / 60.0, "false": len(false_groups), "false_frames": len(false),
        "false_list": [(a, next(f for t, f in false if t == a)) for a, _ in false_groups],
        "wall": len(_groups([t for t, _ in false_wall])), "sure_wall": len(_groups([t for t, f in false_wall if f.sure])),
        "right_frames": len(hits), "right": len(_groups([t for t, _, _ in hits])),
        "encounters": encounters, "found": found_enc, "sure": sure_enc,
        "sure_false": len(_groups([t for t, f in false if f.sure])), "delays": delays,
        "wrong_way": wrong_way, "direction_checks": direction_checks,
        "speeds": [_mean_speed(meta, meta[:, 8:10])] + [_mean_speed(meta, opp[:, 2 * o:2 * o + 2]) for o in range(n_opp)],
        "follows": [f for b in behind for f in _split(b, FOLLOW_GAP_S) if f[-1][0] - f[0][0] >= FOLLOW_GAP_S],
    }


def _mean_speed(meta: np.ndarray, xy: np.ndarray) -> float:
    return float(np.hypot(*np.diff(xy, axis=0).T).sum() / (meta[-1][0] - meta[0][0]))


def _forward_speed(meta: np.ndarray, opp: np.ndarray, o: int, j: int) -> float:
    """Speed of robot o along our heading."""
    i, yaw = max(0, j - 10), meta[j][10]
    vx, vy = opp[j][2 * o] - opp[i][2 * o], opp[j][2 * o + 1] - opp[i][2 * o + 1]
    return (-math.sin(yaw) * vx + math.cos(yaw) * vy) / max(1e-3, meta[j][0] - meta[i][0])


def _split(rows: List[tuple], gap: float) -> List[List[tuple]]:
    """Rows (time first) cut wherever the time jumps."""
    out: List[List[tuple]] = []
    for r in rows:
        if out and r[0] - out[-1][-1][0] < gap:
            out[-1].append(r)
        else:
            out.append([r])
    return out


def _is_seen(r: np.ndarray, x: float, y: float) -> bool:
    """Some zone ends on the robot, so no wall hides it."""
    from brain.tof_gap_scout import FRONT_TOF_SENSOR_RIG

    for k, (_, ox, oy, a, *_rest) in enumerate(FRONT_TOF_SENSOR_RIG):
        if 0.05 < r[k] < VISIBLE_RANGE_M + 0.2:
            if math.hypot(ox + r[k] * math.cos(a) - x, oy + r[k] * math.sin(a) - y) < 0.16:
                return True
    return False


def _groups(ts: List[float]) -> List[Tuple[float, float]]:
    out: List[Tuple[float, float]] = []
    for t in sorted(ts):
        if out and t - out[-1][1] < ENCOUNTER_GAP_S:
            out[-1] = (out[-1][0], t)
        else:
            out.append((t, t))
    return out


def report(speed_error: float, show: int) -> int:
    rows: Dict[str, List[Dict[str, Any]]] = {}
    for f in sorted(glob.glob(os.path.join(TRACE_DIR, "*.npz"))):
        label = os.path.basename(f).rsplit("_", 1)[0]
        rows.setdefault(label, []).append({**score(f, speed_error), "file": os.path.basename(f)})
    if not rows:
        print(f"No recordings in {TRACE_DIR}. Run without --replay first.")
        return 1
    if speed_error != 1.0:
        print(f"The car believes it drives {100 * (speed_error - 1):+.0f}% wrong.")
    print(f"{'runs':<14}{'minutes':>8}{'false':>7}{'(frames)':>9}{'right':>7}{'(frames)':>9}"
          f"{'found / seen':>14}{'delay s':>9}{'direction wrong':>17}{'sure: found':>13}{'false':>7}")
    rows["TOTAL"] = [r for rs in rows.values() for r in rs]
    for label, rs in rows.items():
        g = lambda k: sum(r[k] for r in rs)  # noqa: E731
        delays = [d for r in rs for d in r["delays"]]
        print(f"{label:<14}{g('minutes'):>8.1f}{g('false'):>7}{g('false_frames'):>9}{g('right'):>7}{g('right_frames'):>9}"
              f"{g('found'):>7} / {g('encounters'):<4}{(np.median(delays) if delays else float('nan')):>9.2f}"
              f"{g('wrong_way'):>10} / {g('direction_checks'):<4}{g('sure'):>13}{g('sure_false'):>7}")
    total = rows["TOTAL"]
    print(f"false with no robot near: {sum(r['wall'] for r in total)}, of these sure: {sum(r['sure_wall'] for r in total)}")
    for label, rs in rows.items():
        if label != "TOTAL":
            v = np.mean([r["speeds"] for r in rs], axis=0)
            print(f"mean speed, {label}: ours {v[0]:.2f} m/s" + (", others " + ", ".join(f"{x:.2f}" for x in v[1:]) if len(v) > 1 else ""))
    follows = [f for r in rows["TOTAL"] for f in r["follows"]]
    if follows:
        frames = [x for f in follows for x in f]
        # unbroken stretches of reports, 0.03 s = a frame more than one step later is a dropout
        runs = [s[-1][0] - s[0][0] for f in follows for s in _split([x for x in f if x[1]], 0.03)] or [0.0]
        print(f"following: {len(follows)} times, {sum(f[-1][0] - f[0][0] for f in follows):.0f} s; reported {100 * np.mean([x[1] for x in frames]):.0f}% "
              f"of it ({100 * np.mean([x[2] for x in frames]):.0f}% sure), at all in {sum(any(x[1] for x in f) for f in follows)}; "
              f"unbroken median {np.median(runs):.2f} s, longest {max(runs):.2f} s")
    shown = [(r["file"], t, f) for r in rows["TOTAL"] for t, f in r["false_list"]][:show]
    for name, t, f in shown:
        print(f"  false: {name} t={t:.2f} dist {f.distance:.2f} m, {math.degrees(f.bearing_rad):+.0f} deg, "
              f"speed {f.speed_mps:.1f}, closing {f.closing_mps:+.1f}{', oncoming' if f.oncoming else ''}{', SURE' if f.sure else ''}")
    return sum(r["false"] for r in rows["TOTAL"])


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--replay", action="store_true", help="score the recordings of the last drive")
    ap.add_argument("--set", action="append", default=[], metavar="OPP_X=VALUE", help="try another detector setting")
    ap.add_argument("--speed-error", type=float, default=1.0, help="1.1 = measured speed is 10%% too high")
    ap.add_argument("--max-false", type=int, default=0)
    ap.add_argument("--show", type=int, default=12, help="how many false detections to list")
    ap.add_argument("--repeats", type=int, default=24, help="runs against the rivals")
    ap.add_argument("--seed", type=int, default=0, help="line-ups of this drive; use a new one to check tuned settings")
    ap.add_argument("--solo-repeats", type=int, default=0, help="runs without other robots")
    ap.add_argument("--bridge-repeats", type=int, default=0, help="solo runs on the figure-8 bridge track")
    ap.add_argument("--duration", type=float, default=20.0, help="later the robots are spread out and seldom meet")
    ap.add_argument("--cores", type=int, default=8)
    ap.add_argument("--base-port", type=int, default=10700)
    args = ap.parse_args()

    from brain import planner_config as cfg

    if not args.replay:
        record(args)
    for item in args.set:  # before the detector is imported, which reads some of them at import
        name, value = item.split("=", 1)
        setattr(cfg, name, type(getattr(cfg, name))(float(value)))
    return 1 if report(args.speed_error, args.show) > args.max_false else 0


if __name__ == "__main__":
    sys.exit(main())
