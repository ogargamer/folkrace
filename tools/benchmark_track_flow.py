#!/usr/bin/env python3
"""
================================================================================
  MULTI-TRACK IMU TRACK FLOW BENCHMARK & METHOD ABLATION TOOL
================================================================================
  Evaluates candidate planner genomes across 4 real Webots scenarios in parallel:
    1. track_racing.wbt SOLO  (35s, ~6 laps, 0 opponent noise -> pure lap times)
    2. track_racing.wbt T1+T2 (30s each: forward & reverse physical opponents)
    3. track_figure8.wbt      (45s, 3D walled bridge-over-track solo, 0 deg net yaw)

  Reports per-lap split times (Lap 1 vs Lap 2+), loop-closure accuracy,
  flow confidence, shield/recovery counts, and multi-track aggregate fitness.
================================================================================
"""

import argparse
import json
import os
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from typing import Any, Dict, List, Tuple

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
GA_DIR = os.path.join(REPO_ROOT, "5_webots", "optimization", "ga_planner_optimizer")
WORLDS_DIR = os.path.join(REPO_ROOT, "5_webots", "simulation", "my_project", "worlds")
RACING_WBT = os.path.join(WORLDS_DIR, "track_racing.wbt")
FIG8_WBT = os.path.join(WORLDS_DIR, "track_figure8.wbt")

for p in (REPO_ROOT, GA_DIR):
    if p not in sys.path:
        sys.path.insert(0, p)

from ga_evaluator import HeadlessWebotsWorker
from ga_planner_config import load_best_planner_genome


def build_ablation_suite(base_genes: Dict[str, Any]) -> List[Tuple[str, Dict[str, Any]]]:
    """Returns named candidate gene dicts isolating each IMU track-flow method and combinations."""
    neutral = dict(base_genes)
    for k in (
        "flow_outer_setup_bias",
        "flow_apex_bias",
        "flow_gap_bias",
        "flow_alt_bias",
        "flow_speed_blend",
        "flow_exit_boost",
        "flow_tangent_gain",
    ):
        neutral[k] = 0.0
    neutral["flow_v_corner_scale"] = 0.90

    suite = [
        ("0_Baseline_NoFlow", dict(neutral)),
        (
            "1_M1_OutsideIn_Apex",
            {**neutral, "flow_outer_setup_bias": 0.45, "flow_apex_bias": 0.35},
        ),
        (
            "2_M1_OutsideOnly",
            {**neutral, "flow_outer_setup_bias": 0.55, "flow_apex_bias": 0.0},
        ),
        (
            "3_M2_GapScout_Alt",
            {**neutral, "flow_gap_bias": 2.2, "flow_alt_bias": 8.0},
        ),
        (
            "4_M3_PredBrake_Exit",
            {
                **neutral,
                "flow_speed_blend": 0.45,
                "flow_v_corner_scale": 0.95,
                "flow_exit_boost": 0.25,
            },
        ),
        (
            "5_M3_ExitBoostOnly",
            {**neutral, "flow_speed_blend": 0.0, "flow_exit_boost": 0.30},
        ),
        (
            "6_M4_SplineTangent",
            {**neutral, "flow_tangent_gain": 0.35},
        ),
        (
            "7_Combined_Gentle",
            {
                **neutral,
                "flow_outer_setup_bias": 0.40,
                "flow_apex_bias": 0.25,
                "flow_gap_bias": 1.8,
                "flow_alt_bias": 6.0,
                "flow_speed_blend": 0.25,
                "flow_v_corner_scale": 1.00,
                "flow_exit_boost": 0.22,
                "flow_tangent_gain": 0.20,
            },
        ),
        (
            "8_Combined_Aggressive",
            {
                **neutral,
                "flow_outer_setup_bias": 0.65,
                "flow_apex_bias": 0.45,
                "flow_gap_bias": 3.2,
                "flow_alt_bias": 10.0,
                "flow_speed_blend": 0.40,
                "flow_v_corner_scale": 1.08,
                "flow_exit_boost": 0.32,
                "flow_tangent_gain": 0.35,
            },
        ),
    ]
    return suite


def _fmt_splits(m: Dict[str, Any]) -> str:
    l1 = m.get("lap1_time_s")
    l2p = m.get("mean_lap2plus_s")
    s1 = f"{l1:.2f}s" if l1 is not None else "N/A"
    s2 = f"{l2p:.2f}s" if l2p is not None else "N/A"
    return f"L1={s1} L2+={s2}"


def evaluate_candidates(
    candidates: List[Tuple[str, Dict[str, Any]]],
    solo_s: float = 35.0,
    race_s: float = 30.0,
    fig8_s: float = 45.0,
    race_repeats: int = 1,
    base_port: int = 10310,
) -> List[Dict[str, Any]]:
    # Spin up persistent Webots workers in parallel:
    #   Worker 0: track_racing.wbt (Solo)
    #   Worker 1..race_repeats: track_racing.wbt (Track 1 + Track 2 opponents in parallel!)
    #   Last Worker: track_figure8.wbt (Figure-8)
    n_race = max(1, min(6, int(race_repeats)))
    n_total = n_race + 2
    print(
        f"[Benchmark] Launching {n_total} Webots workers (1 Solo, {n_race}x T1+T2 parallel, 1 Figure-8)...",
        flush=True,
    )
    with ThreadPoolExecutor(max_workers=n_total) as ex:
        f_solo = ex.submit(HeadlessWebotsWorker, 0, base_port, world_path=RACING_WBT)
        f_races = [
            ex.submit(HeadlessWebotsWorker, 1 + i, base_port, world_path=RACING_WBT)
            for i in range(n_race)
        ]
        f_fig8 = ex.submit(HeadlessWebotsWorker, 1 + n_race, base_port, world_path=FIG8_WBT)
        w_solo = f_solo.result()
        w_races = [f.result() for f in f_races]
        w_fig8 = f_fig8.result()

    rows: List[Dict[str, Any]] = []
    try:
        for name, genes in candidates:
            t0 = time.time()
            with ThreadPoolExecutor(max_workers=n_total) as ex:
                fut_solo = ex.submit(
                    w_solo.evaluate, "OPTION_2_SL_MPC", genes, solo_s, False, True
                )
                fut_races = [
                    ex.submit(w.evaluate, "OPTION_2_SL_MPC", genes, race_s, True, False)
                    for w in w_races
                ]
                fut_fig8 = ex.submit(
                    w_fig8.evaluate, "OPTION_2_SL_MPC", genes, fig8_s, False, True
                )
                fit_solo, m_solo = fut_solo.result()
                race_results = [f.result() for f in fut_races]
                fit_fig8, m_fig8 = fut_fig8.result()

            t1_list = [r[1].get("track1_metrics") or {} for r in race_results]
            t2_list = [r[1].get("track2_metrics") or {} for r in race_results]
            race_fits = [float(r[0]) for r in race_results]
            t1_fits = [float(m.get("fitness", -5000)) for m in t1_list]
            t2_fits = [float(m.get("fitness", -5000)) for m in t2_list]
            t1_dists = [float(m.get("distance_m", 0.0)) for m in t1_list]
            t2_dists = [float(m.get("distance_m", 0.0)) for m in t2_list]
            t1_surv = sum(1 for m in t1_list if not m.get("crashed", True) and not m.get("stalled", False))
            t2_surv = sum(1 for m in t2_list if not m.get("crashed", True) and not m.get("stalled", False))

            m_t1_avg = dict(t1_list[0])
            m_t1_avg["fitness"] = round(sum(t1_fits) / len(t1_fits), 1)
            m_t1_avg["distance_m"] = round(sum(t1_dists) / len(t1_dists), 2)
            m_t1_avg["mean_speed_mps"] = round(sum(float(m.get("mean_speed_mps", 0)) for m in t1_list) / len(t1_list), 3)
            m_t1_avg["surv_str"] = f"{t1_surv}/{len(t1_list)}"

            m_t2_avg = dict(t2_list[0])
            m_t2_avg["fitness"] = round(sum(t2_fits) / len(t2_fits), 1)
            m_t2_avg["distance_m"] = round(sum(t2_dists) / len(t2_dists), 2)
            m_t2_avg["mean_speed_mps"] = round(sum(float(m.get("mean_speed_mps", 0)) for m in t2_list) / len(t2_list), 3)
            m_t2_avg["surv_str"] = f"{t2_surv}/{len(t2_list)}"

            fit_race = sum(race_fits) / len(race_fits)
            elapsed = time.time() - t0

            row = {
                "name": name,
                "wall_s": round(elapsed, 1),
                "solo": m_solo,
                "t1": m_t1_avg,
                "t2": m_t2_avg,
                "t1_all": t1_list,
                "t2_all": t2_list,
                "race_fit": round(float(fit_race), 1),
                "fig8": m_fig8,
                "overall_avg_fit": round(
                    (float(fit_solo) + float(m_t1_avg["fitness"]) + float(m_t2_avg["fitness"]) + float(fit_fig8)) / 4.0,
                    1,
                ),
            }
            rows.append(row)

            print(
                f"\n[{name}] ({elapsed:.1f}s) Overall4={row['overall_avg_fit']:.1f} | RaceFit({n_race}x)={fit_race:.1f}",
                flush=True,
            )
            print(
                f"  SOLO ({solo_s:.0f}s): dist={m_solo.get('distance_m',0):5.1f}m v={m_solo.get('mean_speed_mps',0):.2f} "
                f"{_fmt_splits(m_solo)} crash={m_solo.get('crashed')} sh={m_solo.get('shield_steps',0)} "
                f"lock={m_solo.get('flow_locked')}@{m_solo.get('flow_lock_time_s')}s(L={m_solo.get('flow_lap_len_m')}m c={m_solo.get('flow_mean_conf')})",
                flush=True,
            )
            print(
                f"  T1   ({n_race}x{race_s:.0f}s): dist={m_t1_avg['distance_m']:5.1f}m v={m_t1_avg['mean_speed_mps']:.2f} "
                f"fit={m_t1_avg['fitness']:.1f} surv={m_t1_avg['surv_str']} "
                f"lock={m_t1_avg.get('flow_locked')}@{m_t1_avg.get('flow_lock_time_s')}s(L={m_t1_avg.get('flow_lap_len_m')}m c={m_t1_avg.get('flow_mean_conf')})",
                flush=True,
            )
            print(
                f"  T2   ({n_race}x{race_s:.0f}s): dist={m_t2_avg['distance_m']:5.1f}m v={m_t2_avg['mean_speed_mps']:.2f} "
                f"fit={m_t2_avg['fitness']:.1f} surv={m_t2_avg['surv_str']} "
                f"lock={m_t2_avg.get('flow_locked')}@{m_t2_avg.get('flow_lock_time_s')}s(L={m_t2_avg.get('flow_lap_len_m')}m c={m_t2_avg.get('flow_mean_conf')})",
                flush=True,
            )
            print(
                f"  FIG8 ({fig8_s:.0f}s): dist={m_fig8.get('distance_m',0):5.1f}m v={m_fig8.get('mean_speed_mps',0):.2f} "
                f"{_fmt_splits(m_fig8)} fit={m_fig8.get('fitness',0):.1f} crash={m_fig8.get('crashed')} "
                f"lock={m_fig8.get('flow_locked')}@{m_fig8.get('flow_lock_time_s')}s(L={m_fig8.get('flow_lap_len_m')}m c={m_fig8.get('flow_mean_conf')})",
                flush=True,
            )
    finally:
        w_solo.stop_process()
        for w in w_races:
            w.stop_process()
        w_fig8.stop_process()

    return rows


def main():
    parser = argparse.ArgumentParser(description="Multi-Track IMU Track Flow Benchmark & Ablation")
    parser.add_argument("--genome", type=str, default=None, help="Path to genome JSON (default: best_planner_genome.json)")
    parser.add_argument("--compare", nargs="+", default=None, help="List of 'Label=path/to/genome.json' pairs to compare head-to-head")
    parser.add_argument("--single", action="store_true", help="Evaluate only the specified genome (no ablation suite)")
    parser.add_argument("--solo-s", type=float, default=35.0)
    parser.add_argument("--race-s", type=float, default=30.0)
    parser.add_argument("--fig8-s", type=float, default=45.0)
    parser.add_argument("--repeats", type=int, default=1, help="Parallel repeats of T1+T2 traffic trials (1-6)")
    parser.add_argument("--quick", action="store_true", help="Run compact 4-config suite (Baseline, M1, CombGentle, CombAggr)")
    parser.add_argument("--out", type=str, default=None, help="Optional JSON output report path")
    args = parser.parse_args()

    if args.compare:
        candidates = []
        for item in args.compare:
            if "=" in item:
                label, path = item.split("=", 1)
            else:
                label, path = os.path.basename(item), item
            with open(path, "r", encoding="utf-8") as f:
                data = json.load(f)
            genes = data.get("genes") or data.get("best_genome") or data
            candidates.append((label, genes))
    else:
        genome, fit, _ = load_best_planner_genome(args.genome)
        if genome is None:
            print("[Error] Could not load genome!", flush=True)
            sys.exit(1)
        base_genes = genome.to_dict()

        if args.single:
            candidates = [(os.path.basename(args.genome or "best_planner_genome.json"), base_genes)]
        elif args.quick:
            full = build_ablation_suite(base_genes)
            candidates = [full[0], full[1], full[7], full[8]]
        else:
            candidates = build_ablation_suite(base_genes)

    rows = evaluate_candidates(
        candidates,
        solo_s=args.solo_s,
        race_s=args.race_s,
        fig8_s=args.fig8_s,
        race_repeats=args.repeats,
    )

    print("\n" + "=" * 110)
    print(f"{'Candidate':<24} {'Overall4':>8} {'SoloDist':>8} {'SoloL1/L2+':>13} {'T1Fit':>8} {'T2Fit':>8} {'Fig8Dist':>8} {'Fig8L1/L2+':>13}")
    print("-" * 110)
    for r in rows:
        s_l1 = r["solo"].get("lap1_time_s")
        s_l2 = r["solo"].get("mean_lap2plus_s")
        f_l1 = r["fig8"].get("lap1_time_s")
        f_l2 = r["fig8"].get("mean_lap2plus_s")
        s_sp = f"{s_l1:.2f}/{s_l2:.2f}" if (s_l1 and s_l2) else "N/A"
        f_sp = f"{f_l1:.2f}/{f_l2:.2f}" if (f_l1 and f_l2) else "N/A"
        print(
            f"{r['name']:<24} {r['overall_avg_fit']:8.1f} {r['solo'].get('distance_m',0):8.2f} {s_sp:>13} "
            f"{r['t1'].get('fitness',0):8.1f} {r['t2'].get('fitness',0):8.1f} {r['fig8'].get('distance_m',0):8.2f} {f_sp:>13}"
        )
    print("=" * 110)

    if args.out:
        os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
        with open(args.out, "w", encoding="utf-8") as f:
            json.dump(rows, f, indent=2)
        print(f"[Saved] {args.out}")


if __name__ == "__main__":
    main()
