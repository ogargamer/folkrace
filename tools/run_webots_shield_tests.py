#!/usr/bin/env python3
"""
================================================================================
  AUTOMATED WEBOTS 3D MULTI-WORLD SHIELD BENCHMARK & FORENSIC PROFILER
================================================================================
  Evaluates shield configurations across Track 1 (forward traffic), Track 2
  (oncoming reverse traffic), and Track 1 Solo using parallel headless Webots
  workers. (Figure-8 is a 3D bridge-over-track world reserved for track-flow
  testing via tools/benchmark_track_flow.py and tools/test_track_flow.py.)

  Reports survival rates, fitness, distance, lap times, opponent contacts,
  near-wall grazes, shield activation breakdown by branch, recovery rates,
  and full pre-crash forensic frame traces for every crash/stall.
================================================================================
"""

import argparse
import json
import os
import queue
import sys
import time
from concurrent.futures import ThreadPoolExecutor, as_completed
from typing import Any, Dict, List, Optional, Tuple
import numpy as np

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
GA_DIR = os.path.join(REPO_ROOT, "5_webots", "optimization", "ga_planner_optimizer")
MY_PROJECT_DIR = os.path.join(REPO_ROOT, "5_webots", "simulation", "my_project")

for p in (REPO_ROOT, GA_DIR, MY_PROJECT_DIR):
    if p not in sys.path:
        sys.path.insert(0, p)

from brain.planner_config import load_best_genome_genes
from ga_evaluator import HeadlessWebotsWorker, DEFAULT_WORLD_PATH, FIGURE8_WORLD_PATH
from ga_planner_config import ACTIVE_PLANNER


def _aggregate_scenario(name: str, runs: List[Dict[str, Any]]) -> Dict[str, Any]:
    n = len(runs)
    if n == 0:
        return {"scenario": name, "n": 0}
    fits = [float(r.get("fitness", -5000.0)) for r in runs]
    dists = [float(r.get("distance_m", 0.0)) for r in runs]
    speeds = [float(r.get("mean_speed_mps", 0.0)) for r in runs]
    surv = sum(1 for r in runs if (not r.get("crashed", False) and not r.get("stalled", False)))
    crashes = [r for r in runs if (r.get("crashed", False) or r.get("stalled", False))]
    reasons: Dict[str, int] = {}
    for r in crashes:
        rs = "stalled" if r.get("stalled", False) and not r.get("crashed", False) else str(r.get("crash_reason", "unknown"))
        reasons[rs] = reasons.get(rs, 0) + 1

    p_steps = sum(int(r.get("planner_steps", 0)) for r in runs)
    sh_steps = sum(int(r.get("shield_steps", 0)) for r in runs)
    sh_eps = sum(int(r.get("shield_episodes", 0)) for r in runs)
    rec_steps = sum(int(r.get("recovery_steps", 0)) for r in runs)
    opp_c = sum(int(r.get("opponent_contacts", 0)) for r in runs)
    wall_g = sum(int(r.get("near_wall_steps", 0)) for r in runs)

    breakdown: Dict[str, int] = {}
    for r in runs:
        for k, v in (r.get("shield_breakdown") or {}).items():
            breakdown[k] = breakdown.get(k, 0) + int(v)

    lap1s = [float(r["lap1_time_s"]) for r in runs if r.get("lap1_time_s") is not None]
    lap2s = [float(r["mean_lap2plus_s"]) for r in runs if r.get("mean_lap2plus_s") is not None]

    return {
        "scenario": name,
        "n": n,
        "survived": surv,
        "survival_rate": round(100.0 * surv / n, 1),
        "fit_mean": round(float(np.mean(fits)), 2),
        "fit_min": round(float(np.min(fits)), 2),
        "fit_std": round(float(np.std(fits)), 2),
        "dist_mean": round(float(np.mean(dists)), 2),
        "speed_mean": round(float(np.mean(speeds)), 3),
        "lap1_mean": round(float(np.mean(lap1s)), 3) if lap1s else None,
        "lap2plus_mean": round(float(np.mean(lap2s)), 3) if lap2s else None,
        "shield_pct": round(100.0 * sh_steps / max(1, p_steps), 2),
        "shield_eps_per_run": round(sh_eps / n, 2),
        "shield_breakdown": breakdown,
        "recovery_pct": round(100.0 * rec_steps / max(1, p_steps), 2),
        "opp_contacts_per_run": round(opp_c / n, 1),
        "near_wall_per_run": round(wall_g / n, 1),
        "crash_reasons": reasons,
        "crash_traces": [
            {
                "run_idx": idx,
                "reason": "stalled" if r.get("stalled") and not r.get("crashed") else r.get("crash_reason"),
                "t_end": r.get("duration_s"),
                "dist_m": r.get("distance_m"),
                "fit": r.get("fitness"),
                "trace": r.get("crash_trace", []),
            }
            for idx, r in enumerate(runs)
            if (r.get("crashed", False) or r.get("stalled", False))
        ],
    }


def _print_summary(label: str, summaries: Dict[str, Dict[str, Any]], show_traces: int = 3) -> None:
    print("\n" + "=" * 110, flush=True)
    print(f"  SHIELD MULTI-WORLD REPORT: {label}", flush=True)
    print("=" * 110, flush=True)
    hdr = (
        f"  {'Scenario':<16} | {'Surv':>6} | {'FitMean':>8} | {'FitMin':>8} | {'Dist':>6} | {'Spd':>5} | "
        f"{'Sh%':>5} | {'ShEp':>5} | {'Rec%':>5} | {'OppC':>5} | {'WallG':>5} | Breakdown / Crashes"
    )
    print(hdr, flush=True)
    print("  " + "-" * 106, flush=True)

    for key in ("track1_traffic", "track2_traffic", "fig8_traffic", "track1_solo", "fig8_solo"):
        s = summaries.get(key)
        if not s or s.get("n", 0) == 0:
            continue
        bd = " ".join(f"{k}:{v}" for k, v in sorted((s.get("shield_breakdown") or {}).items()))
        cr = " ".join(f"{k}:{v}" for k, v in sorted((s.get("crash_reasons") or {}).items()))
        note = f"[{bd}]" if bd else "[-]"
        if cr:
            note += f" CRASH({cr})"
        print(
            f"  {key:<16} | {s['survived']:>2}/{s['n']:<3} | {s['fit_mean']:>8.1f} | {s['fit_min']:>8.1f} | "
            f"{s['dist_mean']:>6.2f} | {s['speed_mean']:>5.2f} | {s['shield_pct']:>5.2f} | "
            f"{s['shield_eps_per_run']:>5.1f} | {s['recovery_pct']:>5.2f} | {s['opp_contacts_per_run']:>5.1f} | "
            f"{s['near_wall_per_run']:>5.1f} | {note}",
            flush=True,
        )

    # Composite multi-world metrics matching best_planner_genome.json protocol
    t1 = summaries.get("track1_traffic", {})
    t2 = summaries.get("track2_traffic", {})
    f8 = summaries.get("fig8_traffic", {})
    s1 = summaries.get("track1_solo", {})
    sf8 = summaries.get("fig8_solo", {})
    parts = []
    if t1.get("n") and t2.get("n") and f8.get("n"):
        f1, f2, ff8 = t1["fit_mean"], t2["fit_mean"], f8["fit_mean"]
        avg_all = 0.48 * f1 + 0.22 * f2 + 0.30 * ff8
        comp_traffic = 0.85 * avg_all + 0.15 * min(f1, f2, ff8)
        tot_surv = t1["survived"] + t2["survived"] + f8["survived"]
        tot_n = t1["n"] + t2["n"] + f8["n"]
        parts.append(f"TrafficCompFit={comp_traffic:.2f} (Surv={tot_surv}/{tot_n}={100.0*tot_surv/tot_n:.1f}%)")
    elif t1.get("n") and t2.get("n"):
        f1, f2 = t1["fit_mean"], t2["fit_mean"]
        comp_traffic = 0.85 * (0.65 * f1 + 0.35 * f2) + 0.15 * min(f1, f2)
        tot_surv = t1["survived"] + t2["survived"]
        tot_n = t1["n"] + t2["n"]
        parts.append(f"RaceCompFit={comp_traffic:.2f} (Surv={tot_surv}/{tot_n}={100.0*tot_surv/tot_n:.1f}%)")
    if t1.get("n") and t2.get("n") and f8.get("n") and s1.get("n") and sf8.get("n"):
        race_fit = 0.5 * (t1["fit_mean"] + t2["fit_mean"])
        overall4 = 0.25 * (race_fit + f8["fit_mean"] + s1["fit_mean"] + sf8["fit_mean"])
        parts.append(f"Overall4Fit={overall4:.2f}")
    elif t1.get("n") and t2.get("n") and s1.get("n"):
        race_fit = 0.5 * (t1["fit_mean"] + t2["fit_mean"])
        parts.append(f"RaceAvgFit={race_fit:.2f} | SoloFit={s1['fit_mean']:.2f}")
    if parts:
        print("  " + "-" * 106, flush=True)
        print("  COMPOSITE: " + "  |  ".join(parts), flush=True)
    print("=" * 110, flush=True)

    if show_traces > 0:
        for key in ("track1_traffic", "track2_traffic", "fig8_traffic", "track1_solo", "fig8_solo"):
            s = summaries.get(key)
            if not s:
                continue
            traces = s.get("crash_traces") or []
            for ct in traces[:show_traces]:
                print(
                    f"\n  [CRASH FORENSICS] {key} run#{ct['run_idx']} reason={ct['reason']} "
                    f"t={ct['t_end']}s dist={ct['dist_m']}m fit={ct['fit']}",
                    flush=True,
                )
                for fr in ct["trace"][-14:]:
                    print(
                        f"    t={fr['t']:5.2f} mode={fr['mode']:<18} v={fr['v']:+4.2f} vc={fr['vc']:+4.2f} "
                        f"st={fr['st']:+5.1f} ft={fr['ft']:4.2f} wm={fr['wm']:.3f} om={fr['om']:4.2f} "
                        f"sb={fr['sb']} sh={str(fr['sh'] or '-'):<10} w={fr['w']} xy={fr['xy']}",
                        flush=True,
                    )


def evaluate_config_multiworld(
    main_workers: List[HeadlessWebotsWorker],
    fig8_workers: List[HeadlessWebotsWorker],
    genes: Dict[str, Any],
    repeats: int = 6,
    solo_repeats: int = 2,
    duration_s: float = 35.0,
    fig8_solo_duration_s: float = 40.0,
) -> Dict[str, Dict[str, Any]]:
    main_q: queue.Queue = queue.Queue()
    for w in main_workers:
        main_q.put(w)
    fig8_q: queue.Queue = queue.Queue()
    for w in fig8_workers:
        fig8_q.put(w)

    results: Dict[str, List[Dict[str, Any]]] = {
        "track1_traffic": [],
        "track2_traffic": [],
        "fig8_traffic": [],
        "track1_solo": [],
        "fig8_solo": [],
    }

    def run_main_pair(idx: int):
        w = main_q.get()
        try:
            _, m = w.evaluate(ACTIVE_PLANNER, genes, duration_s=duration_s, use_track2=True, park_opponents=False)
            return ("main_pair", idx, m)
        finally:
            main_q.put(w)

    def run_main_solo(idx: int):
        w = main_q.get()
        try:
            _, m = w.evaluate(ACTIVE_PLANNER, genes, duration_s=duration_s, use_track2=False, park_opponents=True)
            return ("track1_solo", idx, m)
        finally:
            main_q.put(w)

    def run_fig8_traffic(idx: int):
        w = fig8_q.get()
        try:
            _, m = w.evaluate(ACTIVE_PLANNER, genes, duration_s=duration_s, use_track2=False, park_opponents=False)
            return ("fig8_traffic", idx, m)
        finally:
            fig8_q.put(w)

    def run_fig8_solo(idx: int):
        w = fig8_q.get()
        try:
            _, m = w.evaluate(ACTIVE_PLANNER, genes, duration_s=fig8_solo_duration_s, use_track2=False, park_opponents=True)
            return ("fig8_solo", idx, m)
        finally:
            fig8_q.put(w)

    total_threads = len(main_workers) + len(fig8_workers)
    with ThreadPoolExecutor(max_workers=total_threads) as ex:
        futs = []
        for i in range(repeats):
            futs.append(ex.submit(run_main_pair, i))
            if fig8_workers:
                futs.append(ex.submit(run_fig8_traffic, i))
        for i in range(solo_repeats):
            futs.append(ex.submit(run_main_solo, i))
            if fig8_workers:
                futs.append(ex.submit(run_fig8_solo, i))

        for f in as_completed(futs):
            kind, idx, m = f.result()
            if kind == "main_pair":
                t1m = m.get("track1_metrics") or m
                t2m = m.get("track2_metrics")
                results["track1_traffic"].append(t1m)
                if t2m is not None:
                    results["track2_traffic"].append(t2m)
            elif kind == "track1_solo":
                results["track1_solo"].append(m.get("track1_metrics") or m)
            elif kind == "fig8_traffic":
                results["fig8_traffic"].append(m.get("track1_metrics") or m)
            elif kind == "fig8_solo":
                results["fig8_solo"].append(m.get("track1_metrics") or m)

    return {k: _aggregate_scenario(k, v) for k, v in results.items()}


def main() -> int:
    parser = argparse.ArgumentParser(description="Webots 3D Multi-World Shield Benchmark & Profiler")
    parser.add_argument("--repeats", type=int, default=6, help="Traffic repeats per world (default: 6)")
    parser.add_argument("--solo-repeats", type=int, default=2, help="Solo repeats per world (default: 2)")
    parser.add_argument("--duration", type=float, default=35.0, help="Traffic/Solo duration in sim seconds (default: 35)")
    parser.add_argument("--cores", type=int, default=10, help="Total parallel Webots workers (default: 10)")
    parser.add_argument("--base-port", type=int, default=10400, help="Base TCP port for workers")
    parser.add_argument("--label", type=str, default="baseline", help="Config label for display/output")
    parser.add_argument("--genome-file", type=str, default=None, help="Optional genome JSON path")
    parser.add_argument("--override-json", type=str, default="", help="Optional JSON dict of gene overrides")
    parser.add_argument("--compare-json", type=str, default="", help="Optional second JSON dict of gene overrides for A/B comparison on same pool")
    parser.add_argument("--compare-label", type=str, default="candidate", help="Label for second A/B config")
    parser.add_argument("--show-traces", type=int, default=3, help="Max crash traces to print per scenario")
    parser.add_argument("--out", type=str, default="", help="Optional JSON path to save full report")
    args = parser.parse_args()

    if args.genome_file and os.path.isfile(args.genome_file):
        with open(args.genome_file, "r", encoding="utf-8") as f:
            raw = json.load(f)
        base_genes = dict(raw.get("genes") or raw.get("best_genome") or raw)
    else:
        base_genes, _ = load_best_genome_genes()
        base_genes = dict(base_genes)

    configs: List[Tuple[str, Dict[str, Any]]] = []
    g1 = dict(base_genes)
    if args.override_json:
        g1.update(json.loads(args.override_json))
    configs.append((args.label, g1))

    if args.compare_json:
        g2 = dict(base_genes)
        g2.update(json.loads(args.compare_json))
        configs.append((args.compare_label, g2))

    # Shield benchmark runs exclusively on track_racing.wbt (Figure-8 is strictly for track-flow testing)
    n_fig8 = 0
    n_main = max(1, args.cores)

    print(f"[ShieldBench] Launching {n_main} track_racing Webots workers...", flush=True)
    t_init = time.perf_counter()
    main_workers: List[HeadlessWebotsWorker] = []
    fig8_workers: List[HeadlessWebotsWorker] = []

    def _spawn(wid: int, wpath: str) -> HeadlessWebotsWorker:
        return HeadlessWebotsWorker(worker_id=wid, base_port=args.base_port, world_path=wpath)

    try:
        with ThreadPoolExecutor(max_workers=n_main + n_fig8) as ex:
            mf = [ex.submit(_spawn, i, DEFAULT_WORLD_PATH) for i in range(n_main)]
            ff = [ex.submit(_spawn, n_main + j, FIGURE8_WORLD_PATH) for j in range(n_fig8)]
            main_workers = [f.result() for f in mf]
            fig8_workers = [f.result() for f in ff]

        print(f"[ShieldBench] Workers ready in {time.perf_counter() - t_init:.1f}s.", flush=True)

        all_reports: Dict[str, Any] = {}
        for cfg_label, cfg_genes in configs:
            t0 = time.perf_counter()
            print(f"\n[ShieldBench] Evaluating '{cfg_label}' ({args.repeats}x traffic + {args.solo_repeats}x solo)...", flush=True)
            summaries = evaluate_config_multiworld(
                main_workers=main_workers,
                fig8_workers=fig8_workers,
                genes=cfg_genes,
                repeats=args.repeats,
                solo_repeats=args.solo_repeats,
                duration_s=args.duration,
            )
            elapsed = round(time.perf_counter() - t0, 1)
            print(f"[ShieldBench] Finished '{cfg_label}' in {elapsed}s.", flush=True)
            _print_summary(cfg_label, summaries, show_traces=args.show_traces)
            all_reports[cfg_label] = {"elapsed_s": elapsed, "summaries": summaries}

        if args.out:
            os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
            with open(args.out, "w", encoding="utf-8") as f:
                json.dump(all_reports, f, indent=2)
            print(f"[ShieldBench] Saved report to {args.out}", flush=True)
    finally:
        for w in main_workers + fig8_workers:
            try:
                w.stop_process()
            except Exception:
                pass

    return 0


if __name__ == "__main__":
    sys.exit(main())
