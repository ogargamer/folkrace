#!/usr/bin/env python3
"""
Webots test for the opponent detector (brain/opponent_detector.py).

Drives against three rivals that are almost as fast as we are (track_main_rivals.wbt) in the background, records
what the detector was given together with the true positions of all robots, then runs the detector over the
recordings and scores it. Every run starts from another random line-up (--seed):

  false detections   nothing but wall (or no robot at all) at the reported place
  sure               the same, counting only reports marked `sure`
  found encounters   times an opponent was in front and visible, and was reported at least once
  following          time behind a robot driving the same way, and how much of it the robot was reported

A robot on the other level of the bridge counts as not there. The recordings are kept, so settings can be compared in seconds without driving again:

  python tools/run_webots_opponent_tests.py                                  # drive, record, score
  python tools/run_webots_opponent_tests.py --replay                         # score the last recordings
  python tools/run_webots_opponent_tests.py --logs --compare OPP_ROOM_M=0.2   # the same comparison on the real .flog runs
  python tools/run_webots_opponent_tests.py --walls                          # learned walls against the true ones
  python tools/run_webots_opponent_tests.py --compare OPP_ROOM_M=0.2          # without walls, with, and this
  python tools/run_webots_opponent_tests.py --replay --set OPP_MIN_SPEED_MPS=0.8 --speed-error 1.1

Exit code 1 when there are more `sure` false detections with no robot near (walls taken for robots)
than --max-false allows. The other false ones are only reported.
"""

import argparse
import glob
import math
import os
import queue
import re
import shutil
import sys
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor
from typing import Any, Dict, List, Tuple

import numpy as np

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
GA_DIR = os.path.join(REPO_ROOT, "5_webots", "optimization", "ga_planner_optimizer")
MY_PROJECT_DIR = os.path.join(REPO_ROOT, "5_webots", "simulation", "my_project")
for p in (REPO_ROOT, GA_DIR, MY_PROJECT_DIR):
    if p not in sys.path:
        sys.path.insert(0, p)

RIVALS_WORLD = os.path.join(MY_PROJECT_DIR, "worlds", "track_main_rivals.wbt")
TRACE_DIR = os.path.join(REPO_ROOT, "scratch", "opponent_traces")
LOG_DIR = os.path.join(REPO_ROOT, "scratch", "opponent_logs")  # real logs converted once; delete after changing the brain

MATCH_M = 0.30           # a report this close to the middle of a real robot is right
NEAR_M = 0.45            # a false one this close was still a robot, just placed badly
OTHER_LEVEL_M = 0.25     # this far apart in height: one is on the bridge, the other below it; less is a robot on a ramp
VISIBLE_RANGE_M = 1.2    # an encounter: a robot this near, ahead, and hit by some zone
VISIBLE_ANGLE_RAD = math.radians(45.0)
ENCOUNTER_GAP_S = 0.5
ENCOUNTER_MIN_S = 0.25
FOLLOW_MIN_MPS = 0.3     # following: the robot ahead drives our way at least this fast, and so do we
FOLLOW_GAP_S = 0.3


# ------------------------------------------------------------------------------ driving
def record(args: argparse.Namespace) -> None:
    from brain.planner_config import load_best_genome_genes
    from ga_evaluator import HeadlessWebotsWorker
    from ga_planner_config import ACTIVE_PLANNER

    shutil.rmtree(args.traces, ignore_errors=True)
    os.makedirs(args.traces)
    os.environ["FOLKRACE_OPP_TRACE_DIR"] = args.traces
    genes = dict(load_best_genome_genes()[0])

    # (label, scenario or None for a solo run)
    jobs = [("rivals", "forward")] * args.repeats + [("solo", None)] * args.solo_repeats
    n_workers = max(1, min(args.cores, len(jobs)))
    print(f"Driving {len(jobs)} runs of {args.duration:.0f} s with {n_workers} background workers...", flush=True)

    workers: List[Any] = []
    pool: queue.Queue = queue.Queue()

    def spawn(i: int) -> None:
        w = HeadlessWebotsWorker(worker_id=i, base_port=args.base_port, world_path=RIVALS_WORLD)
        workers.append(w)
        pool.put(w)

    def drive(k: int) -> None:
        label, scenario = jobs[k]
        w = pool.get()
        try:
            _, m = w.evaluate(ACTIVE_PLANNER, genes, duration_s=args.duration, use_track2=False,
                              park_opponents=scenario is None, scenarios=[scenario] if scenario else None,
                              line_up_seed=args.seed + k if scenario else None)
        finally:
            pool.put(w)
        m = (m.get("scenario_metrics") or {}).get(scenario, m)
        if m.get("opp_trace"):
            os.replace(m["opp_trace"], os.path.join(args.traces, f"{label}_{k:02d}.npz"))
        else:
            print(f"  {label}: no recording ({m.get('crash_reason', 'worker failed')})", flush=True)

    try:
        with ThreadPoolExecutor(max_workers=n_workers) as ex:
            list(ex.map(spawn, range(n_workers)))
            list(ex.map(drive, range(len(jobs))))
    finally:
        for w in workers:
            w.stop_process()


# ------------------------------------------------------------------------------ scoring
class Places:
    """Place on the lap for every frame of a recording, from what the brain gave the track-flow mapper."""

    def __init__(self, d: Any, speed_error: float = 1.0):
        from brain.track_flow_mapper import ImuTrackFlowMapper

        self.meta, self.flow, self.err = d["meta"], d["flow"] if "flow" in d else None, speed_error
        self.ready = d["place"] if "place" in d else None  # real logs: stored as the brain had it, pauses included
        if self.flow is not None:
            n = len(self.flow)
            self.mapper = ImuTrackFlowMapper()
            # The ToF frame belongs to a pose some steps back
            self.lag = min(range(6), key=lambda g: np.abs(self.meta[10:, 1:3] - self.flow[10 - g:n - g, 3:5]).sum())

    def at(self, k: int) -> Any:
        if self.ready is not None:
            return tuple(self.ready[k].tolist())
        if self.flow is None:
            return None
        f, e = self.flow[k], self.err
        q = self.mapper.update(f[0] * e, f[1], f[2], f[3] * e, f[4] * e, *f[5:8], bool(f[8]), bool(f[9]), f[10], f[11])
        since = math.hypot(f[3] - self.meta[k][1], f[4] - self.meta[k][2]) * e
        return float(self.flow[max(0, k - self.lag)][1]), q.s_m - since, q.confidence, q.lap_length_m


def score(path: str, speed_error: float = 1.0) -> Dict[str, Any]:
    """Runs the detector over one recording. speed_error: 1.1 = the car believes it drives 10% too fast."""
    from brain.opponent_detector import OpponentDetector
    from brain.wall_strip import WallStrip

    d = dict(np.load(path))
    meta, tof, opp, opp_z = d["meta"], d["tof"], d["opp"], d.get("opp_z")
    places = Places(d, speed_error)
    n_opp = opp.shape[1] // 2 if opp.ndim == 2 else 0
    det = OpponentDetector()
    strip = WallStrip()  # its own one, so that "walls known" means the same frames with and without using them
    x = y = 0.0
    prev = meta[0]
    false: List[Tuple[float, Any]] = []
    false_wall: List[Tuple[float, Any]] = []  # those with no robot near
    hits: List[Tuple[float, int, Any]] = []
    wrong_way = direction_checks = 0
    known: List[float] = []  # times at which the walls around the car are known
    rival_false: List[float] = []  # rival() picked something that is no robot
    rival_right = [set() for _ in range(n_opp)]  # times it picked this robot
    near: List[List[float]] = [[] for _ in range(n_opp)]
    behind: List[List[Tuple[float, bool, bool]]] = [[] for _ in range(n_opp)]  # (t, reported, sure)
    for k in range(len(meta)):
        t, px, py, pyaw, v, dt, pitch, blocked, _, _, _, _ = meta[k]
        # Stretch the car's own path, as slipping wheels would
        x, y = x + (px - prev[1]) * speed_error, y + (py - prev[2]) * speed_error
        prev = meta[k]
        place = places.at(k)
        found = det.update(tof[k], (x, y, pyaw), v * speed_error, dt, pitch, bool(blocked), place)
        if place is not None and strip.update(tof[k], (x, y, pyaw), *place, usable=not blocked and v >= 0.0):
            known.append(t)
        # The ToF frame is one planner step old, so compare with the true positions back then
        j = max(0, k - 1)
        gx, gy, gyaw = meta[j][8:11]
        c, s = math.cos(gyaw), math.sin(gyaw)
        rel = []
        for o in range(n_opp):
            if opp_z is not None and abs(opp_z[j][o] - meta[j][11]) > OTHER_LEVEL_M:
                rel.append((99.0, 99.0))
                continue
            wx, wy = opp[j][2 * o] - gx, opp[j][2 * o + 1] - gy
            rel.append((c * wx + s * wy, -s * wx + c * wy))
        for o, (rx, ry) in enumerate(rel):
            if math.hypot(rx, ry) < VISIBLE_RANGE_M and abs(math.atan2(rx, ry)) < VISIBLE_ANGLE_RAD and _is_seen(tof[k], rx, ry):
                near[o].append(t)
                if v > FOLLOW_MIN_MPS and _forward_speed(meta, opp, o, j) > FOLLOW_MIN_MPS:
                    here = [f for f in found if math.hypot(f.x - rx, f.y - ry) < MATCH_M]
                    behind[o].append((t, bool(here), any(f.sure for f in here)))
        rival = det.rival()
        if rival is not None and min([math.hypot(rival.x - rx, rival.y - ry) for rx, ry in rel], default=9.9) >= NEAR_M:
            rival_false.append(t)
        elif rival is not None:
            rival_right[int(np.argmin([math.hypot(rival.x - rx, rival.y - ry) for rx, ry in rel]))].add(t)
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

    encounters = found_enc = sure_enc = rival_enc = 0
    late = late_found = late_sure = 0  # those with the walls known for at least half of the time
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
            sure = any(oo == o and f.sure and a - 0.1 <= t <= b + 0.3 for t, oo, f in hits)
            sure_enc += sure
            rival_enc += any(a - 0.1 <= t <= b + 0.3 for t in rival_right[o])
            if np.searchsorted(known, b) - np.searchsorted(known, a) > 0.5 * np.sum((meta[:, 0] >= a) & (meta[:, 0] <= b)):
                late, late_found, late_sure = late + 1, late_found + bool(first), late_sure + sure
    false_groups = _groups([t for t, _ in false])
    return {
        "minutes": (meta[-1][0] - meta[0][0]) / 60.0, "false": len(false_groups), "false_frames": len(false),
        "false_list": [(a, next(f for t, f in false if t == a)) for a, _ in false_groups],
        "wall": len(_groups([t for t, _ in false_wall])), "sure_wall": len(_groups([t for t, f in false_wall if f.sure])),
        "right_frames": len(hits), "right": len(_groups([t for t, _, _ in hits])),
        "encounters": encounters, "found": found_enc, "sure": sure_enc,
        "sure_false": len(_groups([t for t, f in false if f.sure])), "delays": delays,
        "rival_wall": [b - a + 1.0 / 60.0 for a, b in _groups(rival_false)], "rival": rival_enc, "rival_s": sum(len(s) for s in rival_right) / 60.0,
         "known": len(known) / len(meta),
        "late": late, "late_found": late_found, "late_sure": late_sure,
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


def true_walls(world: str) -> np.ndarray:
    """Walls, boxes and pillars as segments (x1, y1, x2, y2, height of the track between them)."""
    sys.path.insert(0, os.path.join(MY_PROJECT_DIR, "controllers", "tof_path_planner"))
    from progress_tracker import load_track_walls_3d

    cols = load_track_walls_3d(world)  # all walls in one list; a jump is where the next wall starts
    p, top = cols[:, :2], cols[:, 3]
    joined = np.hypot(*np.diff(p, axis=0).T) < 0.2
    out = [np.column_stack([p[:-1], p[1:], top[:-1] - top.min()])[joined]]
    with open(world, encoding="utf-8") as fh:
        text = fh.read()
    for m in re.finditer(r'^Solid \{\n  name "(slalom_pillar|obstacle_box)_\d+"(.*?)\n\}', text, re.S | re.M):
        x, y = (float(v) for v in re.search(r"^  translation ([-\d.]+) ([-\d.]+)", m[2], re.M).groups())
        if m[1] == "slalom_pillar":
            r = float(re.search(r"radius ([\d.]+)", m[2])[1])
            a = np.linspace(0.0, 2.0 * math.pi, 13)
            c = np.stack([r * np.cos(a), r * np.sin(a)], axis=1)
        else:
            w, h = (0.5 * float(v) for v in re.search(r"size ([\d.]+) ([\d.]+)", m[2]).groups())
            rot = re.search(r"^  rotation 0 0 (-?1) ([-\d.]+)", m[2], re.M)
            a = float(rot[1]) * float(rot[2]) if rot else 0.0
            c = np.array([(-w, -h), (w, -h), (w, h), (-w, h), (-w, -h)]) @ np.array([[math.cos(a), math.sin(a)], [-math.sin(a), math.cos(a)]])
        c = c + (x, y)
        out.append(np.column_stack([c[:-1], c[1:], np.zeros(len(c) - 1)]))
    return np.vstack(out)


def _walls_job(job: Tuple[str, str]) -> Dict[str, List[float]]:
    """Compares the walls learned during one recording with the true ones."""
    from brain import planner_config as cfg
    from brain.wall_strip import WallStrip

    path, world = job
    d = dict(np.load(path))
    meta, tof, places, strip, segs = d["meta"], d["tof"], Places(d), WallStrip(), true_walls(world)
    out: Dict[str, List[float]] = {"off": [], "beyond": [], "along": [], "sideways": [], "ready": []}
    truth: Dict[int, np.ndarray] = {}  # true place and height at each point of the guide line
    for k in range(len(meta)):
        place = places.at(k)
        ok = strip.update(tof[k], tuple(meta[k][1:4]), *place, usable=not meta[k][7] and meta[k][4] >= 0.0)
        gx, gy, gyaw, gz = meta[max(0, k - 1)][8:12]
        turn = np.array([[math.cos(gyaw - place[0]), -math.sin(gyaw - place[0])], [math.sin(gyaw - place[0]), math.cos(gyaw - place[0])]])
        if strip.n <= 1:
            truth.clear()
        if strip.lap_n == 0 or strip.n < strip.lap_n:
            truth[strip.n - 1] = np.array([gx, gy, gz])
        if not ok:
            continue
        out["ready"] = out["ready"] or [meta[k][0]]
        left = strip._left[strip.i]
        fwd = np.array([left[1], -left[0]])
        if strip.i in truth:  # own place beside the guide line: believed minus true
            e = np.array([strip.x, strip.y]) - strip._line[strip.i] - turn.T @ (np.array([gx, gy]) - truth[strip.i][:2])
            out["along"].append(float(e @ fwd))
            out["sideways"].append(float(e @ left))
        if k % 12:
            continue
        for side, sign in ((0, 1.0), (1, -1.0)):
            for i in range(strip.i + 2, min(strip.n, strip.i + int(1.2 / cfg.STRIP_STEP_M)), 2):
                if strip.laps_seen[i, side] < cfg.STRIP_MIN_LAPS:
                    continue
                foot = turn @ (strip._line[i] - (strip.x, strip.y)) + (gx, gy)
                nrm = turn @ (sign * strip._left[i])
                w = foot + strip.walls[i, side] * nrm
                level = segs[np.abs(segs[:, 4] - (truth[i][2] if i in truth else gz)) < OTHER_LEVEL_M]
                a, e = level[:, :2], level[:, 2:4] - level[:, :2]
                u = np.clip(((w - a) * e).sum(1) / np.maximum((e * e).sum(1), 1e-12), 0.0, 1.0)
                out["off"].append(float(np.sqrt(((w - a - u[:, None] * e) ** 2).sum(1).min())))
                den = nrm[0] * e[:, 1] - nrm[1] * e[:, 0]
                den = np.where(np.abs(den) < 1e-9, 1e-9, den)
                t = ((a - foot)[:, 0] * e[:, 1] - (a - foot)[:, 1] * e[:, 0]) / den
                u = ((a - foot)[:, 0] * nrm[1] - (a - foot)[:, 1] * nrm[0]) / den
                t = t[(t > 0.0) & (u >= 0.0) & (u <= 1.0)]
                if len(t):
                    out["beyond"].append(float(strip.walls[i, side] - t.min()))
    return out


def _convert_log(job: Tuple[str, str]) -> None:
    """Replays a .flog through today's brain and keeps what the detector was given."""
    from brain.autonomous_brain import AutonomousBrain
    sys.path.insert(0, os.path.join(REPO_ROOT, "tools"))
    sys.path.insert(0, os.path.join(REPO_ROOT, "2_pi4"))
    from flog_logger import FlogReader, restore_state
    from reconstruct_flight import _reset_brain_idle

    path, out = job
    reader = FlogReader(path)
    info = reader.meta or {}
    brain = AutonomousBrain()
    brain.reset((0.0, 0.0, 0.0))
    state = (info.get("brain_state") or {}).get("track_flow")
    if state:
        restore_state(brain.track_flow, state)
    loop_dt = 1.0 / float(info.get("target_hz") or 60.0)
    rows: Dict[str, List[Any]] = {"meta": [], "tof": [], "opp": [], "place": []}
    prev = None
    for f in reader.iter_frames():
        if prev is not None and f["step_counter"] > prev + 1:
            _reset_brain_idle(brain)
        prev = f["step_counter"]
        flags = f["flags_dict"]
        if not flags["brain_stepped"]:
            _reset_brain_idle(brain)
            continue
        brain.step(
            tof_readings=f["tof_ranges_raw"], v_est=f["v_est"], steer_actual_rad=math.radians(f["steer_actual_deg"]),
            gyro_z_rad_s=f["gyro_z"], dt=float(f["dt"]) or loop_dt, sim_time_s=float(f["sim_time"]), full_telemetry=False,
            pitch_rad=math.radians(f["pitch_deg"]), roll_rad=math.radians(f["roll_deg"]),
            imu_yaw_rad=math.radians(f["yaw_deg"]) if flags["has_imu_yaw"] else None,
            accel_fwd=f["accel_fwd"], accel_lat=f["accel_lat"], slip_state=f["slip_state"])
        r, pose, v, dt, pitch, blocked, place = brain.opponent_detector.last_input
        rows["meta"].append([f["sim_time"], *pose, v, dt, pitch, float(blocked), 0.0, 0.0, 0.0, 0.0])
        rows["tof"].append(list(r))
        rows["opp"].append([])
        rows["place"].append(place)
    np.savez_compressed(out, **{k: np.array(v, dtype=np.float64) for k, v in rows.items()})


def _log_job(job: Tuple[str, Dict[str, Any]]) -> Dict[str, Any]:
    """Runs the detector over one converted log with its own settings."""
    from brain import planner_config as cfg

    path, settings = job
    for name, value in settings.items():
        setattr(cfg, name, value)
    from brain.opponent_detector import _RAYS, OpponentDetector

    d = dict(np.load(path))
    meta, places, det = d["meta"], Places(d), OpponentDetector()
    reports, rival, known = [], [], 0
    for k, m in enumerate(meta):
        place, r = places.at(k), d["tof"][k]
        reports += [m[0]] if det.update(r, tuple(m[1:4]), m[4], m[5], m[6], bool(m[7]), place) else []
        known += det.strip.trusted
        o = det.rival()
        if o is not None:
            zones = [i for i, (x, y, dx, dy, _) in enumerate(_RAYS) if r[i] > 0.0 and math.hypot(x + r[i] * dx - o.x, y + r[i] * dy - o.y) < 0.16]
            spot = (place[1] + o.y) % place[3] if place[3] > 0.0 and place[2] > 0.4 else math.nan
            rival.append((m[0], spot, bool(zones) and max(zones) < 4, o, place[3]))
    picks = []
    for g in _split(rival, ENCOUNTER_GAP_S):
        picks.append({"file": os.path.basename(path)[8:-4], "t": g[0][0], "s": g[-1][0] - g[0][0] + 1.0 / 60.0, "spot": float(np.median([x[1] for x in g])),
                      "lap": g[0][4], "left": float(np.mean([x[2] for x in g])) > 0.5, "o": g[len(g) // 2][3]})
    for p in picks:  # on how many other laps something was reported at this place
        p["again"] = sum(abs((p["spot"] - q["spot"] + 0.5 * p["lap"]) % p["lap"] - 0.5 * p["lap"]) < 0.4 and abs(p["t"] - q["t"]) > 3.0
                         for q in picks) if p["lap"] > 0.0 else 0
    return {"known": known / len(meta), "minutes": len(meta) / 3600.0, "reports": len(_groups(reports)), "picks": picks}


def check_logs(pattern: str, cores: int, show: int, variants: List[Dict[str, Any]]) -> None:
    """Real runs, one line per set of settings. There is no truth here. Signs of something that is no robot: it
    is reported at the same place on two or more other laps, or only the front-left sensor sees it (the phantom
    in the bridge tunnel)."""
    os.makedirs(LOG_DIR, exist_ok=True)
    logs = sorted(glob.glob(pattern))
    traces = [os.path.join(LOG_DIR, os.path.splitext(os.path.basename(p))[0] + ".npz") for p in logs]
    with ProcessPoolExecutor(max_workers=cores) as ex:
        list(ex.map(_convert_log, [(p, t) for p, t in zip(logs, traces) if not os.path.exists(t)]))
    print(f"{'reports':>8}{'| rival()':>11}{'time':>8}{'longest':>9}{'| same place on 2+ laps':>25}{'time':>7}{'| front-left only':>19}{'time':>7}{'longest':>9}  settings")
    before: List[Dict[str, Any]] = []
    for n, v in enumerate(variants):
        with ProcessPoolExecutor(max_workers=cores) as ex:
            rs = list(ex.map(_log_job, [(t, v) for t in traces]))
        picks = [p for r in rs for p in r["picks"]]
        again, left = [p["s"] for p in picks if p["again"] >= 2], [p["s"] for p in picks if p["left"]]
        print(f"{sum(r['reports'] for r in rs):>8}{len(picks):>11}{sum(p['s'] for p in picks):>7.1f}s{max([p['s'] for p in picks], default=0.0):>8.2f}s"
              f"{len(again):>25}{sum(again):>6.1f}s{len(left):>19}{sum(left):>6.2f}s{max(left, default=0.0):>8.2f}s  "
              + (" ".join(f"{k}={x}" for k, x in v.items()) or "as configured"), flush=True)
        if n == 0:
            before = picks
        elif n == 1:
            new = [p for p in picks if not any(p["file"] == q["file"] and p["t"] - 0.5 < q["t"] + q["s"] and q["t"] < p["t"] + p["s"] + 0.5 for q in before)]
    print(f"{len(logs)} logs, {sum(r['minutes'] for r in rs):.0f} minutes, walls known {100 * np.mean([r['known'] for r in rs]):.0f}% of the time; "
          f"as configured, {len(new)} picks are new with the walls:")
    for p in new[:show]:
        o = p["o"]
        print(f"  {p['file']} t={p['t']:.2f} for {p['s']:.2f} s, lap place {p['spot']:.1f} m, dist {o.distance:.2f} m, {math.degrees(o.bearing_rad):+.0f} deg, speed {o.speed_mps:.1f}, "
              f"closing {o.closing_mps:+.1f}{', front-left only' if p['left'] else ''}{', same place on ' + str(p['again']) + ' laps' if p['again'] else ''}")


def check_walls(trace_dir: str, world: str, cores: int) -> None:
    files = sorted(glob.glob(os.path.join(trace_dir, "*.npz")))
    with ProcessPoolExecutor(max_workers=cores) as ex:
        rs = list(ex.map(_walls_job, [(f, world) for f in files]))
    ready = [r["ready"][0] for r in rs if r["ready"]]
    if not any(r["off"] for r in rs):
        print(f"No walls were learned in the {len(files)} recordings in {trace_dir}; drive longer (--duration).")
        return
    print(f"{len(files)} recordings, walls known in {len(ready)}, from t = {np.median(ready):.0f} s (median), {max(ready):.0f} s (latest)")
    print(f"{'cm, share of cases below:':<52}{'50%':>7}{'80%':>7}{'90%':>7}{'95%':>7}")
    for key, name in (("off", "learned wall to the nearest true wall"), ("beyond", "learned too far away (- = too near, the safe side)"),
                      ("along", "own place, along the lap (either way)"), ("sideways", "own place, sideways (either way)")):
        v = 100.0 * np.concatenate([r[key] for r in rs])
        v = v if key in ("off", "beyond") else np.abs(v)
        print(f"{name:<52}" + "".join(f"{x:>7.1f}" for x in np.percentile(v, [50, 80, 90, 95])))


def _score_job(job: Tuple[str, float, Dict[str, Any]]) -> Dict[str, Any]:
    """One recording with its own settings; runs in a separate process."""
    from brain import planner_config as cfg

    path, speed_error, settings = job
    for name, value in settings.items():
        setattr(cfg, name, value)
    return {**score(path, speed_error), "file": os.path.basename(path)}


def compare(trace_dir: str, speed_error: float, variants: List[Dict[str, Any]], cores: int) -> None:
    """One line per set of settings, over all recordings."""
    files = sorted(glob.glob(os.path.join(trace_dir, "*.npz")))
    print(f"{len(files)} recordings, speed error {speed_error:g}")
    print(f"{'false':>6}{'wall':>6}{'found / seen':>14}"
          f"{'| rival(): robots':>18}{'time':>7}{'walls':>7}{'time':>7}{'longest':>9}{'| walls known: found / seen':>29}{'sure':>6}  settings")
    for v in variants:
        # A new pool each time: the detector reads some settings at import
        with ProcessPoolExecutor(max_workers=cores) as ex:
            rs = list(ex.map(_score_job, [(f, speed_error, v) for f in files]))
        g = lambda k: sum(r[k] for r in rs)  # noqa: E731
        wrong = [w for r in rs for w in r["rival_wall"]]
        print(f"{g('false'):>6}{g('wall'):>6}{g('found'):>7} / {g('encounters'):<4}{g('rival'):>18}{g('rival_s'):>6.1f}s{len(wrong):>7}{sum(wrong):>6.2f}s{max(wrong, default=0.0):>8.2f}s"
              f"{g('late_found'):>22} / {g('late'):<4}{g('late_sure'):>6}  "
              + (" ".join(f"{k}={x}" for k, x in v.items()) or "as configured"), flush=True)


def report(trace_dir: str, speed_error: float, show: int) -> int:
    rows: Dict[str, List[Dict[str, Any]]] = {}
    for f in sorted(glob.glob(os.path.join(trace_dir, "*.npz"))):
        label = os.path.basename(f).rsplit("_", 1)[0]
        rows.setdefault(label, []).append({**score(f, speed_error), "file": os.path.basename(f)})
    if not rows:
        print(f"No recordings in {trace_dir}. Run without --replay first.")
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
    return sum(r["sure_wall"] for r in total)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--replay", action="store_true", help="score the recordings of the last drive")
    ap.add_argument("--traces", type=os.path.abspath, default=TRACE_DIR, help="folder of the recordings; a new drive empties it")
    ap.add_argument("--set", action="append", default=[], metavar="OPP_X=VALUE", help="try another detector setting")
    ap.add_argument("--compare", nargs="*", metavar="A=1,B=2", help="score the last recordings without the learned walls, "
                    "with them, and with each of these sets of settings; one line each")
    ap.add_argument("--walls", action="store_true", help="compare the walls learned in the last recordings with the true ones")
    ap.add_argument("--logs", nargs="?", const=os.path.join(REPO_ROOT, "data", "recordings", "*.flog"), metavar="PATTERN",
                    help="replay real .flog runs without and with the learned walls")
    ap.add_argument("--speed-error", type=float, default=1.0, help="1.1 = measured speed is 10%% too high")
    ap.add_argument("--max-false", type=int, default=0, help="allowed `sure` detections with no robot near")
    ap.add_argument("--show", type=int, default=12, help="how many false detections to list")
    ap.add_argument("--repeats", type=int, default=24, help="runs against the rivals")
    ap.add_argument("--seed", type=int, default=0, help="line-ups of this drive; use a new one to check tuned settings")
    ap.add_argument("--solo-repeats", type=int, default=0, help="runs without other robots")
    ap.add_argument("--duration", type=float, default=40.0, help="the walls are only known after two laps")
    ap.add_argument("--cores", type=int, default=8)
    ap.add_argument("--base-port", type=int, default=10700)
    args = ap.parse_args()

    from brain import planner_config as cfg

    def parse(items: List[str]) -> Dict[str, Any]:
        pairs = [i.split("=", 1) for i in items if i]
        return {name: type(getattr(cfg, name))(float(value)) for name, value in pairs}

    variants: List[Dict[str, Any]] = [{"OPP_USE_WALL_STRIP": False}, {}] + [parse(v.split(",")) for v in args.compare or []]
    if args.logs:
        check_logs(args.logs, args.cores, args.show, variants)
        return 0
    if args.walls:
        check_walls(args.traces, RIVALS_WORLD, args.cores)
        return 0
    if args.compare is not None:
        compare(args.traces, args.speed_error, variants, args.cores)
        return 0
    if not args.replay:
        record(args)
    for name, value in parse(args.set).items():  # before the detector is imported, which reads some of them at import
        setattr(cfg, name, value)
    return 1 if report(args.traces, args.speed_error, args.show) > args.max_false else 0


if __name__ == "__main__":
    sys.exit(main())
