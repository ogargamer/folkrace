"""
================================================================================
  HIGH-THROUGHPUT PARALLEL GENETIC ALGORITHM (GA) OPTIMIZER
================================================================================
  Optimizes autonomous ToF path planner parameters in headless Webots.
  Features:
    - Multi-core parallel simulation across CPU cores (20s duration)
    - Moving obstacles traveling against robot heading at 0.50 m/s
    - Tournament selection, arithmetic crossover, Gaussian mutation, elitism
    - Real-time checkpointing (ga_checkpoint.json, ga_history.csv, best_genome.json)
================================================================================
"""

import os
import sys
import time
import json
import csv
import signal
import pickle
import argparse
from typing import Dict, List, Tuple, Optional, Any
import numpy as np

try:
    import cma
except ImportError:
    cma = None

CURR_DIR = os.path.dirname(os.path.abspath(__file__))

def _find_optimizer_dir(start_dir: str) -> str:
    if os.path.exists(os.path.join(start_dir, "worlds", "Cyan_Champion_GA.wbt")):
        return start_dir
    p = start_dir
    for _ in range(6):
        cand = os.path.join(p, "5_webots", "optimization", "ga_planner_optimizer")
        if os.path.exists(os.path.join(cand, "worlds", "Cyan_Champion_GA.wbt")):
            return cand
        cand2 = os.path.join(p, "optimization", "ga_planner_optimizer")
        if os.path.exists(os.path.join(cand2, "worlds", "Cyan_Champion_GA.wbt")):
            return cand2
        parent = os.path.dirname(p)
        if parent == p:
            break
        p = parent
    return start_dir

OPTIMIZER_PROJECT_DIR = CURR_DIR
GA_OPTIMIZER_DIR = OPTIMIZER_PROJECT_DIR
WEBOTS_DIR = os.path.dirname(os.path.dirname(GA_OPTIMIZER_DIR))
MY_PROJECT_DIR = os.path.join(WEBOTS_DIR, "simulation", "my_project")
WORKSPACE_ROOT = os.path.dirname(WEBOTS_DIR)

for p in [
    CURR_DIR,
    OPTIMIZER_PROJECT_DIR,
    os.path.join(MY_PROJECT_DIR, "controllers", "tof_path_planner"),
    os.path.join(OPTIMIZER_PROJECT_DIR, "data"),
    WORKSPACE_ROOT,
]:
    if p not in sys.path and os.path.exists(p):
        sys.path.insert(0, p)

from ga_planner_config import (
    NUM_CPU_CORES,
    POPULATION_SIZE,
    NUM_GENERATIONS,
    EVALUATION_DURATION_S,
    AUTO_SCALE_EVAL_DURATION,
    EVAL_DURATION_HOURLY_GROWTH_S,
    EVAL_DURATION_MAX_S,
    CROSSOVER_RATE,
    MUTATION_RATE,
    MUTATION_SCALE,
    ELITISM_COUNT,
    TOURNAMENT_SIZE,
    ACTIVE_PLANNER,
    ALGORITHM,
    CMA_SIGMA0,
    CMA_RESTART_ON_CONVERGENCE,
    SEED_FROM_BEST_GENOME_DEFAULT,
    BEST_GENOME_PATH,
    get_genome_class,
    generate_logical_initial_population,
    load_best_planner_genome,
    CHECK_RACE_SEED,
    GA_FORWARD_SCENARIOS,
    GA_TRAINING_SCENARIOS,
    VARY_RACES,
    BasePlannerGenome,
    USE_TRACK2,
)
from ga_evaluator import ParallelWorkerPool, run_rendered_preview, BASE_WORKER_PORT

CHECKPOINT_FILE = os.path.join(CURR_DIR, "ga_checkpoint.json")
HISTORY_CSV_FILE = os.path.join(CURR_DIR, "ga_history.csv")
BEST_GENOME_FILE = os.path.join(CURR_DIR, "best_planner_genome.json")


FLOW_FOCUSED_GENES: Tuple[str, ...] = (
    "flow_outer_setup_bias",
    "flow_apex_bias",
    "flow_gap_bias",
    "flow_alt_bias",
    "flow_speed_blend",
    "flow_v_corner_scale",
    "flow_exit_boost",
    "flow_known_grip_boost",
    "flow_tangent_gain",
    "flow_lead_s",
    "v_corner_factor",
    "blind_turn_kappa",
    "corner_outer_bias",
    "brake_decel_scale",
    "center_bias",
    "q_cte",
)

SHIELD_FOCUSED_GENES: Tuple[str, ...] = (
    "shield_check_horizon_s",
    "shield_speed_horizon_gain",
    "shield_evade_horizon_s",
    "shield_skip_s_m",
    "shield_mid_steer_frac",
    "shield_brake_scale",
    "shield_min_escape_frac",
    "shield_bumper_offset_m",
    "shield_max_check_dist_m",
    "shield_rev_dist_m",
    "shield_alt_arbitration",
    "shield_rev_confirm_frames",
)

# Short runs: few evaluations, so only the genes that decide corner speed, steering and contact
QUICK_GENES: Tuple[str, ...] = (
    "v_cruise_min",
    "v_corner_factor",
    "flow_v_corner_scale",
    "flow_speed_blend",
    "brake_decel_scale",
    "blind_turn_kappa",
    "q_cte",
    "r_steer",
    "r_steer_rate",
    "shield_mid_steer_frac",
    "shield_rev_dist_m",
    "contact_push_s",
    "wall_turn_room_m",
)

# Racing on a known track among robots going our way: the line, the solver, robots ahead and the shield, plus the
# genes that matter most while there is no map. Switches and hardly used genes stay as they are.
RACE_GENES: Tuple[str, ...] = (
    "line_speed_scale", "line_lat_accel", "line_speed_lead_s", "line_speed_tau_s", "line_cte_gain",
    "line_heading_gain", "line_margin_m", "line_blocked_speed", "line_costmap_m",
    "line_steer_rate_gain", "line_horizon_exp", "line_straight_cte_floor", "line_curv_scan_m", "line_kappa_lead_s",
    "line_lookahead_1_m", "line_lookahead_2_m", "line_lookahead_3_m",
    "line_lookahead_w1", "line_lookahead_w2", "line_lookahead_w3",
    "q_cte", "q_heading", "r_steer", "r_steer_rate", "r_accel",
    "v_cruise_min", "v_corner_factor", "brake_decel_scale", "blind_turn_kappa",
    "flow_speed_blend", "flow_v_corner_scale", "wall_turn_room_m", "wall_turn_radius_m",
    "path_w_depth", "path_w_side", "path_w_center", "path_w_last_path",
    "contact_push_s", "moving_stop_gap_m", "moving_min_speed_mps", "moving_max_brake_s", "recovery_reverse_dist_m",
    "shield_check_horizon_s", "shield_speed_horizon_gain", "shield_skip_s_m", "shield_brake_scale",
    "shield_max_check_dist_m", "shield_rev_dist_m",
)
# Only the genes that act while the map is in use; how the robot drives without one stays nearly as it is
MAP_GENES: Tuple[str, ...] = tuple(g for g in RACE_GENES if g not in (
    "q_cte", "q_heading", "r_accel", "v_corner_factor", "blind_turn_kappa", "flow_speed_blend", "flow_v_corner_scale",
    "wall_turn_room_m", "wall_turn_radius_m", "path_w_depth", "path_w_side", "path_w_center", "path_w_last_path",
))
GENE_SETS: Dict[str, Tuple[str, ...]] = {
    "race": RACE_GENES, "map": MAP_GENES, "quick": QUICK_GENES, "flow": FLOW_FOCUSED_GENES, "shield": SHIELD_FOCUSED_GENES,
}


def final_check(
    pool: ParallelWorkerPool,
    planner: str,
    finalists: List[Tuple[str, BasePlannerGenome]],
    repeats: int,
    duration_s: float,
    scenarios: List[str],
    controller: Optional[Any] = None,
) -> Tuple[BasePlannerGenome, float, Dict[str, Any]]:
    """Drives every finalist several times and returns the one with the best mean.

    One run varies by about 4%, so the best single run of a search is mostly luck.
    """
    print(f"\n[Final Check] {len(finalists)} genomes x {repeats} runs each...", flush=True)
    jobs = [g for _ in range(repeats) for _, g in finalists]
    seeds = [CHECK_RACE_SEED + k for k in range(repeats) for _ in finalists] if VARY_RACES else None
    results = pool.evaluate_population(
        planner, jobs, duration_s, controller=controller, scenarios=scenarios, race_seeds=seeds
    )
    if len(results) != len(jobs):
        raise RuntimeError("final check was interrupted")
    best = None
    for i, (name, genome) in enumerate(finalists):
        runs = results[i::len(finalists)]
        fits = [fit for fit, _ in runs]
        crashes = sum(1 for _, m in runs if m.get("crashed"))
        mean = float(np.mean(fits))
        print(f"  {name:<16s} mean {mean:8.1f}  spread {np.std(fits):6.1f}  crashes {crashes}/{repeats}", flush=True)
        for scenario in scenarios:
            scen = [m["scenario_metrics"][scenario] for _, m in runs if scenario in (m.get("scenario_metrics") or {})]
            laps = [t for sm in scen for t in sm["lap_times_s"][1:]]  # the first lap starts from standstill
            if scen:
                print(
                    f"      {scenario:<14s} dist {np.mean([sm['distance_m'] for sm in scen]):5.2f} m  "
                    f"lap {np.median(laps) if laps else 0.0:5.2f} s  "
                    f"crashed or stalled {sum(bool(sm['crashed'] or sm['stalled']) for sm in scen)}/{len(scen)}",
                    flush=True,
                )
        if best is None or mean > best[1]:
            median_run = sorted(runs, key=lambda r: r[0])[len(runs) // 2][1]
            best = (genome, mean, {**median_run, "check_mean": round(mean, 2), "check_runs": repeats, "check_crashes": crashes})
            best_name = name
    print(f"  -> Winner: {best_name}", flush=True)
    return best


class CMAESOptimizerAdapter:
    """
    Adapter bridging Covariance Matrix Adaptation Evolution Strategy (CMA-ES)
    with bounded, mixed-type path planner genome parameter vectors.
    Supports optional subspace optimization (`active_gene_names`) so CMA-ES can
    rapidly optimize a focused subset (e.g. IMU track-flow + cornering genes)
    while keeping all other genes anchored to `initial_genome`.
    """

    def __init__(
        self,
        genome_cls,
        pop_size: int,
        sigma0: float = CMA_SIGMA0,
        initial_genome: Optional[BasePlannerGenome] = None,
        active_gene_names: Optional[List[str]] = None,
    ):
        if cma is None:
            raise ImportError("The 'cma' package is required for CMA-ES optimization. Install via: pip install cma")

        self.genome_cls = genome_cls
        self.pop_size = pop_size
        self.sigma0 = float(sigma0)

        sample = genome_cls()
        self.lower, self.upper = sample.get_bounds()
        self.span = self.upper - self.lower
        self.spec_names = [s[0] for s in sample.specs]

        # Determine active indices (exclude fixed physical constants where span <= 1e-9)
        if active_gene_names:
            wanted = set(active_gene_names)
            self.active_indices = [
                i for i, name in enumerate(self.spec_names)
                if name in wanted and self.span[i] > 1e-9
            ]
        else:
            self.active_indices = [
                i for i in range(len(self.spec_names))
                if self.span[i] > 1e-9
            ]
        self.active_idx_arr = np.array(self.active_indices, dtype=np.int32)
        self.D = len(self.active_indices)

        # Guard against zero span
        self.span_safe = np.where(self.span <= 1e-9, 1.0, self.span)
        self.initial_genome = initial_genome

        # Baseline anchor vector
        if initial_genome is not None:
            self.anchor_x = initial_genome.to_array()
        else:
            seeds = generate_logical_initial_population(genome_cls, 1)
            self.anchor_x = seeds[0].to_array() if seeds else sample.to_array()

        u0_full = np.clip((self.anchor_x - self.lower) / self.span_safe, 0.0, 1.0)
        u0 = u0_full[self.active_idx_arr]

        self.opts = {
            "bounds": [[0.0] * self.D, [1.0] * self.D],
            "popsize": self.pop_size,
            "verbose": -9,
        }
        self.es = cma.CMAEvolutionStrategy(u0.tolist(), self.sigma0, self.opts)
        self.last_candidates_u: Optional[List[List[float]]] = None

    def _u_to_genome(self, u: List[float]) -> BasePlannerGenome:
        base_x = self.initial_genome.to_array() if self.initial_genome is not None else self.anchor_x.copy()
        x = base_x.copy()
        u_arr = np.asarray(u, dtype=np.float64)
        x[self.active_idx_arr] = self.lower[self.active_idx_arr] + u_arr * self.span_safe[self.active_idx_arr]
        g = self.genome_cls()
        g.from_array(x)
        return g

    def _genome_to_u(self, g: BasePlannerGenome) -> List[float]:
        x = g.to_array()
        u_full = np.clip((x - self.lower) / self.span_safe, 0.0, 1.0)
        return u_full[self.active_idx_arr].tolist()

    def ask(self, inject_baseline: bool = False) -> List[BasePlannerGenome]:
        """Samples next population of candidate genomes from CMA-ES distribution."""
        self.last_candidates_u = self.es.ask()
        if inject_baseline and len(self.last_candidates_u) > 0:
            if self.initial_genome is not None:
                self.last_candidates_u[0] = self._genome_to_u(self.initial_genome)
            else:
                seeds = generate_logical_initial_population(self.genome_cls, 1)
                if seeds:
                    self.last_candidates_u[0] = self._genome_to_u(seeds[0])

        return [self._u_to_genome(u) for u in self.last_candidates_u]

    def mean_genome(self) -> BasePlannerGenome:
        """Centre of the current search distribution: the estimate least affected by noisy runs."""
        return self._u_to_genome(list(np.clip(self.es.result.xfavorite, 0.0, 1.0)))

    def search_window(self) -> Dict[str, Any]:
        """Where the search looks now. Per gene: centre, centre -/+ one spread (about two thirds of the candidates),
        allowed minimum and maximum. `width` is the middle spread as a share of the allowed range."""
        centre = np.clip(self.es.result.xfavorite, 0.0, 1.0)
        spread = np.asarray(self.es.stds, dtype=float)
        genes = {}
        for i, c, s in zip(self.active_indices, centre, spread):
            lo, span = float(self.lower[i]), float(self.span_safe[i])
            u = (c, max(0.0, c - s), min(1.0, c + s), 0.0, 1.0)
            genes[self.spec_names[i]] = [round(lo + float(v) * span, 5) for v in u]
        return {"width": round(float(np.median(spread)), 4), "genes": genes}

    def tell(self, fitnesses: List[float]):
        """Feeds scalar fitness scores back to CMA-ES (minimizing negative fitness)."""
        if self.last_candidates_u is None or len(self.last_candidates_u) != len(fitnesses):
            return

        losses = [-float(f) for f in fitnesses]
        try:
            self.es.tell(self.last_candidates_u, losses)
        except RuntimeError as e:
            if "tell can currently only be called once" in str(e):
                print(f"[CMA-ES] Warning: {e}. Re-synchronizing iteration cycle...", flush=True)
                _ = self.es.ask()
                self.es.tell(self.last_candidates_u, losses)
            else:
                raise

        if CMA_RESTART_ON_CONVERGENCE and bool(self.es.stop()):
            print(
                f"[CMA-ES] Stopping criteria triggered: {self.es.stop()}. "
                f"Auto-restarting search distribution around top solution with sigma0={self.sigma0:.2f}...",
                flush=True,
            )
            if self.initial_genome is not None:
                anchor_u = self._genome_to_u(self.initial_genome)
            elif self.es.result.xbest is not None:
                anchor_u = list(self.es.result.xbest)
            else:
                anchor_u = list(self.es.mean)
            self.es = cma.CMAEvolutionStrategy(anchor_u, self.sigma0, self.opts)
            self.last_candidates_u = None

    def restart_around_champion(self, champion_genome: BasePlannerGenome, sigma_scale: float = 0.2):
        """Forces immediate re-centering of CMA-ES around the known best champion with a tight neighborhood."""
        self.initial_genome = champion_genome
        self.anchor_x = champion_genome.to_array()
        u0 = self._genome_to_u(champion_genome)
        new_sigma = max(0.02, float(self.sigma0 * sigma_scale))
        print(f"[CMA-ES] Forcing distribution re-seed around champion with tight sigma={new_sigma:.3f}...", flush=True)
        self.es = cma.CMAEvolutionStrategy(u0, new_sigma, self.opts)
        self.last_candidates_u = None

    def set_current_population(self, pop: List[BasePlannerGenome]):
        """Projects an existing population into normalized space for resume operations."""
        self.last_candidates_u = [self._genome_to_u(g) for g in pop]

    def save_state(self, filepath: str):
        """Pickles the full covariance matrix adaptation state."""
        try:
            with open(filepath, "wb") as f:
                pickle.dump({
                    "es": self.es,
                    "last_candidates_u": self.last_candidates_u,
                    "active_indices": self.active_indices,
                }, f)
        except Exception as e:
            print(f"[CMA-ES] Failed to save state to {filepath}: {e}", flush=True)

    def load_state(self, filepath: str) -> bool:
        """Restores covariance matrix adaptation state from pickle."""
        if not os.path.exists(filepath):
            return False
        try:
            with open(filepath, "rb") as f:
                data = pickle.load(f)
                loaded_es = data["es"]
                if hasattr(loaded_es, "N") and loaded_es.N != self.D:
                    print(
                        f"[CMA-ES] Pickled state dimension ({loaded_es.N}) does not match current active specs ({self.D}). "
                        f"Re-initializing fresh CMA-ES search from champion...",
                        flush=True,
                    )
                    return False
                self.es = loaded_es
                self.last_candidates_u = data.get("last_candidates_u", None)
            return True
        except Exception as e:
            print(f"[CMA-ES] Failed to load state from {filepath}: {e}", flush=True)
            return False


class GAController:
    """Thread-safe controller to pause, resume, stop-and-save, or abort GA execution with callbacks."""

    def __init__(self):
        import threading
        self.pause_event = threading.Event()
        self.pause_event.set()  # Unpaused by default
        self.stop_requested = False
        self.abort_requested = False
        self._pool = None  # Active ParallelWorkerPool
        self._preview_worker = None  # Active rendered preview worker
        self.on_generation_done = None  # callback(gen, planner, metrics, genome, fitnesses, elapsed_s, crashes, search_window)
        self.on_status_change = None    # callback(status_str)

    def pause(self):
        self.pause_event.clear()
        if self.on_status_change:
            self.on_status_change("PAUSED")

    def resume(self):
        self.pause_event.set()
        if self.on_status_change:
            self.on_status_change("RUNNING")

    def stop_and_save(self):
        """Finishes current generation/evaluations smoothly, saves checkpoints & champions, and stops."""
        self.stop_requested = True
        self.pause_event.set()  # Unblock if paused to allow smooth completion
        if self.on_status_change:
            self.on_status_change("STOPPING (Finishing Run)...")

    def stop(self):
        """Alias for stop_and_save."""
        self.stop_and_save()

    def abort(self):
        """Immediately halts everything, kills all Webots processes, does NOT save, and exits."""
        self.abort_requested = True
        self.stop_requested = True
        self.pause_event.set()  # Unblock if paused
        if self._preview_worker is not None:
            try:
                self._preview_worker.stop_process()
            except Exception as e:
                print(f"[GAController] Error stopping preview worker on abort: {e}", flush=True)
            self._preview_worker = None
        if self._pool is not None:
            try:
                self._pool.shutdown()
            except Exception as e:
                print(f"[GAController] Error shutting down pool on abort: {e}", flush=True)
            self._pool = None
        if self.on_status_change:
            self.on_status_change("ABORTED")

    @property
    def is_paused(self) -> bool:
        return not self.pause_event.is_set()


def initialize_population(genome_cls, pop_size: int, seed_genome: Optional[Any] = None) -> List[BasePlannerGenome]:
    """Generates initial population using physically logical archetypes and stratified sampling."""
    return generate_logical_initial_population(genome_cls, pop_size, seed_genome=seed_genome)


def tournament_select(pop: List[BasePlannerGenome], fitnesses: List[float], k: int = TOURNAMENT_SIZE) -> BasePlannerGenome:
    """Selects best parent from k randomly chosen candidates."""
    idxs = np.random.choice(len(pop), size=k, replace=False)
    best_idx = idxs[0]
    best_fit = fitnesses[best_idx]
    for idx in idxs[1:]:
        if fitnesses[idx] > best_fit:
            best_fit = fitnesses[idx]
            best_idx = idx

    selected = pop[best_idx].__class__()
    selected.from_array(pop[best_idx].to_array())
    return selected


def crossover_arithmetic(p1: BasePlannerGenome, p2: BasePlannerGenome, cr: float = CROSSOVER_RATE) -> Tuple[BasePlannerGenome, BasePlannerGenome]:
    """Arithmetic blend crossover between two parent chromosomes."""
    a1 = p1.to_array()
    a2 = p2.to_array()

    if np.random.random() < cr:
        alpha = np.random.uniform(0.1, 0.9, size=a1.shape)
        c1_arr = alpha * a1 + (1.0 - alpha) * a2
        c2_arr = (1.0 - alpha) * a1 + alpha * a2
    else:
        c1_arr = np.copy(a1)
        c2_arr = np.copy(a2)

    c1 = p1.__class__()
    c1.from_array(c1_arr)
    c2 = p2.__class__()
    c2.from_array(c2_arr)
    return c1, c2


def mutate_gaussian(genome: BasePlannerGenome, mr: float = MUTATION_RATE, scale: float = MUTATION_SCALE) -> BasePlannerGenome:
    """Applies Gaussian mutation within gene boundary spans."""
    arr = genome.to_array()
    lower, upper = genome.get_bounds()
    span = upper - lower

    for i in range(len(arr)):
        if np.random.random() < mr:
            delta = np.random.normal(0.0, scale) * span[i]
            arr[i] = np.clip(arr[i] + delta, lower[i], upper[i])

    genome.from_array(arr)
    return genome


def run_genetic_algorithm(
    planner_name: str = ACTIVE_PLANNER,
    num_cores: int = NUM_CPU_CORES,
    pop_size: int = POPULATION_SIZE,
    num_generations: int = NUM_GENERATIONS,
    eval_duration_s: float = EVALUATION_DURATION_S,
    resume: bool = False,
    preview_rendered: bool = False,
    controller: Optional[GAController] = None,
    algorithm: str = ALGORITHM,
    use_best_genome: bool = SEED_FROM_BEST_GENOME_DEFAULT,
    seed_genome_file: Optional[str] = None,
    use_track2: bool = USE_TRACK2,
    sigma0: float = CMA_SIGMA0,
    active_genes: Optional[List[str]] = None,
    save_dir: Optional[str] = None,
    fixed_duration: bool = False,
    scenarios: Optional[List[str]] = None,
    max_minutes: Optional[float] = None,
    check_repeats: int = 6,
):
    """
    Executes the optimization pipeline (Single Planner or All Planners Interleaved).
    Supports either CMA-ES (Covariance Matrix Adaptation Evolution Strategy) or Standard GA.
    """
    planners_to_run = ["OPTION_2_SL_MPC"]
    is_cma = str(algorithm).upper().startswith("CMA")
    is_multi = False
    out_dir = os.path.abspath(save_dir) if save_dir else CURR_DIR
    os.makedirs(out_dir, exist_ok=True)
    ckpt_file_default = os.path.join(out_dir, "ga_checkpoint.json")
    hist_csv_file = os.path.join(out_dir, "ga_history.csv")
    best_genome_out = os.path.join(out_dir, "best_planner_genome.json")
    cma_state_default = os.path.join(out_dir, "cma_state.pkl")

    scenarios = list(scenarios) if scenarios else list(GA_TRAINING_SCENARIOS if use_track2 else GA_FORWARD_SCENARIOS)
    print(f"  Scenarios: {', '.join(scenarios)}", flush=True)
    print(f"  Save Directory: {out_dir}", flush=True)

    # --------------------------------------------------------------------------
    # Optional 20-Second Rendered Visual Preview (Real-Time Webots Window)
    # --------------------------------------------------------------------------
    if preview_rendered:
        print("=" * 80, flush=True)
        print("  LAUNCHING 20.0s RENDERED VISUAL PREVIEW RUNS (Real-Time Webots Window)", flush=True)
        print("=" * 80, flush=True)
        for p in planners_to_run:
            if controller and (controller.abort_requested or controller.stop_requested):
                print("[GA Optimizer] Abort/Stop requested during preview. Exiting.", flush=True)
                return
            if controller and controller.on_status_change:
                controller.on_status_change(f"PREVIEW: {p} (20s Rendered)")

            # Use best available champion genome from checkpoint or best genome file, else Candidate 0
            genome_cls = get_genome_class(p)
            preview_genes = None
            ckpt_path = os.path.join(GA_OPTIMIZER_DIR, f"ga_checkpoint_{p.lower()}.json") if is_multi else CHECKPOINT_FILE
            if os.path.exists(ckpt_path):
                try:
                    with open(ckpt_path, "r", encoding="utf-8") as f:
                        preview_genes = json.load(f).get("best_genome")
                except Exception:
                    pass

            if preview_genes is None:
                target_bg = seed_genome_file or (os.path.join(GA_OPTIMIZER_DIR, f"best_genome_{p.lower()}.json") if is_multi else BEST_GENOME_FILE)
                if os.path.exists(target_bg):
                    try:
                        with open(target_bg, "r", encoding="utf-8") as f:
                            d = json.load(f)
                            preview_genes = d.get("genes") or d.get("best_genome")
                    except Exception:
                        pass

            if preview_genes is None:
                seeds = generate_logical_initial_population(genome_cls, 1)
                preview_genes = seeds[0].to_dict()

            fit_prev, metrics_prev = run_rendered_preview(
                planner_name=p,
                gene_dict=preview_genes,
                duration_s=20.0,
                port=BASE_WORKER_PORT + 99,
                controller=controller,
            )
            print(f"[Preview Complete: {p}] Fitness: {fit_prev:.1f} | Dist: {metrics_prev.get('distance_m', 0.0):.2f}m | Speed: {metrics_prev.get('mean_speed_mps', 0.0):.2f}m/s | Crashed: {metrics_prev.get('crashed', False)}", flush=True)

        if controller and (controller.abort_requested or controller.stop_requested):
            print("[GA Optimizer] Abort/Stop requested after preview. Exiting.", flush=True)
            return

    if controller and (controller.abort_requested or controller.stop_requested):
        print("[GA Optimizer] Abort/Stop requested before worker pool initialization. Exiting.", flush=True)
        return

    if controller and controller.on_status_change:
        controller.on_status_change("RUNNING")

    pool = ParallelWorkerPool(num_workers=num_cores, controller=controller)

    # Wire pool into controller
    if controller is not None:
        controller._pool = pool

    # Clean shutdown on Ctrl+C (only if in main thread)
    try:
        import threading
        if threading.current_thread() is threading.main_thread():
            def sig_handler(sig, frame):
                print("\n[Optimizer] Interrupted by user. Shutting down worker pool...", flush=True)
                pool.shutdown()
                sys.exit(0)

            signal.signal(signal.SIGINT, sig_handler)
            signal.signal(signal.SIGTERM, sig_handler)
    except Exception:
        pass

    # State per planner
    populations: Dict[str, List[BasePlannerGenome]] = {}
    best_fitnesses: Dict[str, float] = {}
    best_genomes: Dict[str, Optional[BasePlannerGenome]] = {}
    best_metrics_map: Dict[str, Dict[str, Any]] = {}
    start_gens: Dict[str, int] = {}
    cma_adapters: Dict[str, Optional[CMAESOptimizerAdapter]] = {}
    consecutive_crashes: Dict[str, int] = {}

    # Wall-clock tracking for adaptive duration scaling (+5s every 2h)
    opt_start_wall_time = time.time()
    top_runs: Dict[str, List[Tuple[float, BasePlannerGenome]]] = {p: [] for p in planners_to_run}
    seed_genomes: Dict[str, Optional[BasePlannerGenome]] = {}
    last_gen_time_s = 0.0
    prior_elapsed_wall_s = 0.0

    for p in planners_to_run:
        genome_cls = get_genome_class(p)
        populations[p] = []
        best_fitnesses[p] = -1e9
        best_genomes[p] = None
        best_metrics_map[p] = {}
        start_gens[p] = 0
        cma_adapters[p] = None
        consecutive_crashes[p] = 0

        # Checkpoint file specific to planner
        ckpt_path = ckpt_file_default
        cma_path = cma_state_default

        if resume and os.path.exists(ckpt_path):
            try:
                with open(ckpt_path, "r", encoding="utf-8") as f:
                    ckpt = json.load(f)
                    ckpt_p = ckpt.get("planner", "")
                    if ckpt_p and ckpt_p != p:
                        print(f"[Optimizer] Checkpoint in {ckpt_path} is for {ckpt_p}, not {p}. Starting fresh for {p}.", flush=True)
                        populations[p] = []
                    else:
                        start_gens[p] = ckpt.get("generation", 0) + 1
                        pop_dicts = ckpt.get("population", [])
                        populations[p] = [genome_cls(d) for d in pop_dicts]
                        best_fitnesses[p] = float(ckpt.get("best_fitness", -1e9))
                        best_genomes[p] = genome_cls(ckpt.get("best_genome", {}))
                        best_metrics_map[p] = ckpt.get("best_metrics", {})
                        prior_elapsed_wall_s = float(ckpt.get("total_elapsed_s", 0.0))
                        print(f"[Optimizer] Resuming {p} from Generation {start_gens[p]} (Best Fitness: {best_fitnesses[p]:.1f}, Prior Run Time: {prior_elapsed_wall_s/3600.0:.2f}h).", flush=True)
            except Exception as e:
                print(f"[Optimizer] Checkpoint load failed for {p} ({e}), starting fresh.", flush=True)
                populations[p] = []

        if not populations[p] and (use_best_genome or seed_genome_file):
            target_seed_path = seed_genome_file or BEST_GENOME_FILE
            loaded_g, loaded_fit, loaded_met = load_best_planner_genome(target_seed_path, genome_cls)
            if loaded_g is not None:
                best_genomes[p] = loaded_g
                # Fresh run: evaluate seed on current multi-track scoring scale as Candidate 0 instead of assuming stale JSON fitness
                best_fitnesses[p] = -1e9
                best_metrics_map[p] = loaded_met
                print(f"[Optimizer] Seeding {p} from {os.path.basename(target_seed_path)} (prior fit={loaded_fit:.1f}; re-scoring on active multi-track metric).", flush=True)

        if is_cma:
            init_g = best_genomes[p]
            if init_g is None:
                seeds = generate_logical_initial_population(genome_cls, 1)
                init_g = seeds[0] if seeds else genome_cls()

            adapter = CMAESOptimizerAdapter(
                genome_cls=genome_cls,
                pop_size=pop_size,
                sigma0=float(sigma0),
                initial_genome=init_g,
                active_gene_names=active_genes,
            )
            cma_loaded = False
            if resume and os.path.exists(cma_path):
                cma_loaded = adapter.load_state(cma_path)
                if cma_loaded:
                    print(f"[CMA-ES] Loaded covariance matrix state from {cma_path}", flush=True)

            if not populations[p] or not cma_loaded:
                populations[p] = adapter.ask(inject_baseline=True)
            elif cma_loaded and not populations[p]:
                populations[p] = adapter.ask(inject_baseline=True)
            elif cma_loaded and adapter.last_candidates_u is None and populations[p]:
                adapter.set_current_population(populations[p])

            cma_adapters[p] = adapter
        else:
            if not populations[p]:
                populations[p] = initialize_population(genome_cls, pop_size, seed_genome=best_genomes[p])

    seed_genomes = dict(best_genomes)

    # Initialize CSV Log
    if not resume or not os.path.exists(hist_csv_file):
        with open(hist_csv_file, "w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow([
                "Generation",
                "Planner",
                "Best_Fitness",
                "Mean_Fitness",
                "Best_Distance_m",
                "Best_Speed_mps",
                "Best_Laps",
                "Crash_Count",
                "Gen_Time_s",
                "Search_Width",
            ])

    algo_name = "CMA-ES (Covariance Matrix Adaptation)" if is_cma else "GENETIC ALGORITHM"
    print("=" * 80, flush=True)
    print(f"  STARTING {algo_name} OPTIMIZATION", flush=True)
    print(f"  - Planners: {', '.join(planners_to_run)}")
    print(f"  - Population: {pop_size} candidates per planner | Generations: {num_generations}")
    print(f"  - Workers: {num_cores} CPU Cores | Eval Timeframe: {eval_duration_s:.1f} s")
    seed_str = f"Best Genome ({os.path.basename(seed_genome_file or BEST_GENOME_FILE)})" if (use_best_genome or seed_genome_file) else "Planner Config Defaults"
    print(f"  - Seed Baseline: {seed_str}")
    if is_cma:
        d_active = cma_adapters[planners_to_run[0]].D if cma_adapters.get(planners_to_run[0]) else 0
        print(f"  - CMA-ES Sigma0: {float(sigma0):.2f} | Active Dims: {d_active} | Restart on Convergence: {CMA_RESTART_ON_CONVERGENCE}")
    else:
        print(f"  - Elitism: {ELITISM_COUNT} | Crossover: {CROSSOVER_RATE} | Mutation: {MUTATION_RATE}")
    print("=" * 80, flush=True)

    min_start_gen = min(start_gens.values())

    try:
        for gen in range(min_start_gen, num_generations):
            if controller and controller.abort_requested:
                print("[Optimizer] Abort requested. Skipping saving and exiting immediately.", flush=True)
                break
            if controller and controller.stop_requested:
                print("[Optimizer] Stop requested. Previous generation saved. Closing smoothly...", flush=True)
                break
            if max_minutes and time.time() - opt_start_wall_time + last_gen_time_s > max_minutes * 60.0:
                print(f"[Optimizer] Time limit of {max_minutes:.0f} min reached.", flush=True)
                break

            print(f"\n================================================================================", flush=True)
            print(f"  GENERATION {gen + 1} / {num_generations}  [{algo_name}]", flush=True)
            print(f"================================================================================", flush=True)

            for p in planners_to_run:
                if controller and controller.abort_requested:
                    print("[Optimizer] Abort requested. Exiting without save.", flush=True)
                    break
                if controller and controller.stop_requested:
                    print("[Optimizer] Stop requested before starting next planner.", flush=True)
                    break

                # Handle Pause Event
                if controller:
                    controller.pause_event.wait()

                if gen < start_gens[p]:
                    continue

                genome_cls = get_genome_class(p)
                t_p_start = time.time()

                # Dynamic Wall-Clock Linear Duration Auto-Scaling (+2.5s/h = +5s every 2h smoothly)
                total_elapsed_s = prior_elapsed_wall_s + (time.time() - opt_start_wall_time)
                total_elapsed_h = total_elapsed_s / 3600.0
                if AUTO_SCALE_EVAL_DURATION and not fixed_duration:
                    current_eval_duration_s = min(
                        EVAL_DURATION_MAX_S,
                        round(eval_duration_s + (total_elapsed_h * EVAL_DURATION_HOURLY_GROWTH_S), 2),
                    )
                else:
                    current_eval_duration_s = eval_duration_s

                print(
                    f"\n--- [{p}] Evaluating {pop_size} Candidates on {num_cores} Workers | "
                    f"Duration: {current_eval_duration_s:.2f}s (Elapsed: {total_elapsed_h:.2f}h) ---",
                    flush=True,
                )

                # 1. Parallel Evaluation of Generation
                results = pool.evaluate_population(
                    planner_name=p,
                    population_genomes=populations[p],
                    duration_s=current_eval_duration_s,
                    controller=controller,
                    scenarios=scenarios,
                    race_seeds=[gen + 1] * len(populations[p]) if VARY_RACES else None,
                )

                if controller and controller.abort_requested:
                    print("[Optimizer] Abort requested during evaluation. Skipping save.", flush=True)
                    break

                fitnesses = [r[0] for r in results]
                metrics_list = [r[1] for r in results]

                # 2. Analyze Generation Performance
                best_idx = int(np.argmax(fitnesses))
                gen_best_fit = float(fitnesses[best_idx])
                gen_mean_fit = float(np.mean(fitnesses))
                gen_best_metrics = metrics_list[best_idx]
                gen_crashes = sum(1 for m in metrics_list if m.get("crashed", False))
                t_p_elapsed = time.time() - t_p_start

                last_gen_time_s = t_p_elapsed
                if VARY_RACES:  # scores of different races cannot be compared, so the best of each late generation
                    top_runs[p] = [(gen_best_fit, populations[p][best_idx])] + top_runs[p][:2]
                else:
                    top_runs[p] = sorted(
                        top_runs[p] + list(zip(fitnesses, populations[p])), key=lambda r: r[0], reverse=True
                    )[:3]

                extra_s = " | " + " ".join(
                    f"{n}:{m['fitness']:.0f}" for n, m in (gen_best_metrics.get("scenario_metrics") or {}).items()
                )

                print(
                    f"[{p} Gen {gen + 1:02d}] Best Fit: {gen_best_fit:7.1f} | Mean Fit: {gen_mean_fit:7.1f} | "
                    f"Dist: {gen_best_metrics.get('distance_m', 0.0):5.2f}m | "
                    f"Speed: {gen_best_metrics.get('mean_speed_mps', 0.0):4.2f}m/s | "
                    f"Laps: {gen_best_metrics.get('laps_completed', 0)} | "
                    f"Crashes: {gen_crashes:2d}/{pop_size} | Time: {t_p_elapsed:4.1f}s{extra_s}",
                    flush=True,
                )

                # Update Planner Champion
                if gen_best_fit > best_fitnesses[p]:
                    best_fitnesses[p] = gen_best_fit
                    best_genomes[p] = populations[p][best_idx]
                    best_metrics_map[p] = gen_best_metrics
                    # Keep CMA-ES adapter locked to the active all-time champion
                    if is_cma and cma_adapters[p] is not None:
                        cma_adapters[p].initial_genome = best_genomes[p]
                    print(f"  *** NEW CHAMPION FOR {p}! Dist: {best_metrics_map[p].get('distance_m', 0.0):.2f}m, Fit: {gen_best_fit:.1f} ***", flush=True)

                    # Save Planner Champion JSON
                    with open(best_genome_out, "w", encoding="utf-8") as f:
                        json.dump({
                            "planner": p,
                            "fitness": round(best_fitnesses[p], 2),
                            "metrics": best_metrics_map[p],
                            "genes": best_genomes[p].to_dict(),
                            "timestamp": time.strftime("%Y-%m-%d %H:%M:%S"),
                        }, f, indent=2)

                # Append to History CSV
                search_window = cma_adapters[p].search_window() if is_cma and cma_adapters[p] is not None else {}
                with open(hist_csv_file, "a", newline="", encoding="utf-8") as f:
                    writer = csv.writer(f)
                    writer.writerow([
                        gen + 1,
                        p,
                        round(gen_best_fit, 2),
                        round(gen_mean_fit, 2),
                        gen_best_metrics.get("distance_m", 0.0),
                        gen_best_metrics.get("mean_speed_mps", 0.0),
                        gen_best_metrics.get("laps_completed", 0),
                        gen_crashes,
                        round(t_p_elapsed, 2),
                        search_window.get("width", ""),
                    ])

                # Trigger GUI / Listener Callback
                if controller and controller.on_generation_done:
                    try:
                        controller.on_generation_done(
                            gen + 1,
                            p,
                            gen_best_metrics,
                            best_genomes[p].to_dict() if best_genomes[p] else {},
                            fitnesses,
                            t_p_elapsed,
                            gen_crashes,
                            search_window,
                        )
                    except Exception as cb_err:
                        print(f"[Optimizer] Callback error: {cb_err}", flush=True)

                # 3. Form Next Generation
                if is_cma and cma_adapters[p] is not None:
                    adapter = cma_adapters[p]
                    adapter.tell(fitnesses)

                    # Watchdog: detect true generation collapse (all candidates failed to drive >1m or negative fitness)
                    is_collapse = (gen_best_fit <= 0.0) or (gen_best_metrics.get("distance_m", 0.0) < 1.0)
                    if is_collapse:
                        consecutive_crashes[p] = consecutive_crashes.get(p, 0) + 1
                    else:
                        consecutive_crashes[p] = 0

                    if consecutive_crashes.get(p, 0) >= 5:
                        print(
                            f"\n[Optimizer Watchdog] Detected {consecutive_crashes[p]} consecutive generation collapses for {p}!\n"
                            f"  -> Verifying parallel worker pool responsiveness...",
                            flush=True,
                        )
                        healthy_workers = pool.health_check()
                        print(f"  -> Worker pool health check: {healthy_workers}/{pool.num_workers} responsive.", flush=True)

                        champ_to_restore = best_genomes[p]
                        if champ_to_restore is None:
                            loaded_champ, loaded_fit, loaded_met = load_best_planner_genome(BEST_GENOME_FILE, genome_cls)
                            if loaded_champ is not None:
                                best_genomes[p] = loaded_champ
                                best_fitnesses[p] = loaded_fit
                                best_metrics_map[p] = loaded_met
                                champ_to_restore = loaded_champ

                        if champ_to_restore is not None:
                            print(
                                f"  -> Rescuing CMA distribution: force-restarting around top champion (Best Fit: {best_fitnesses[p]:.1f}) with tight sigma.",
                                flush=True,
                            )
                            adapter.restart_around_champion(champ_to_restore, sigma_scale=0.2)
                        consecutive_crashes[p] = 0

                    if gen < num_generations - 1:
                        populations[p] = adapter.ask(inject_baseline=False)
                    # Save CMA-ES state (after ask so that iteration counter and candidates are aligned)
                    adapter.save_state(cma_state_default)
                else:
                    if gen < num_generations - 1:
                        sorted_indices = np.argsort(fitnesses)[::-1]
                        next_population: List[BasePlannerGenome] = []

                        # Elitism: retain top N candidates
                        for e in range(min(ELITISM_COUNT, pop_size)):
                            elite_idx = sorted_indices[e]
                            elite_copy = genome_cls()
                            if gen_crashes >= pop_size and best_genomes[p] is not None and e == 0:
                                # When whole generation crashed, inject known champion as elite 0
                                elite_copy.from_array(best_genomes[p].to_array())
                            else:
                                elite_copy.from_array(populations[p][elite_idx].to_array())
                            next_population.append(elite_copy)

                        # Fill remainder via Tournament Selection + Crossover + Mutation
                        while len(next_population) < pop_size:
                            p1 = tournament_select(populations[p], fitnesses)
                            p2 = tournament_select(populations[p], fitnesses)
                            c1, c2 = crossover_arithmetic(p1, p2)
                            c1 = mutate_gaussian(c1)
                            c2 = mutate_gaussian(c2)

                            next_population.append(c1)
                            if len(next_population) < pop_size:
                                next_population.append(c2)

                        populations[p] = next_population

                # 4. Save Planner Checkpoint for Next Generation
                with open(ckpt_file_default, "w", encoding="utf-8") as f:
                    json.dump({
                        "generation": gen,
                        "planner": p,
                        "algorithm": "CMA_ES" if is_cma else "GA",
                        "best_fitness": round(best_fitnesses[p], 2),
                        "best_metrics": best_metrics_map[p],
                        "best_genome": best_genomes[p].to_dict() if best_genomes[p] else {},
                        "population": [g.to_dict() for g in populations[p]],
                        "search_window": search_window,
                        "total_elapsed_s": round(total_elapsed_s, 1),
                        "eval_duration_s": round(current_eval_duration_s, 1),
                    }, f, indent=2)

        # Re-drive the best candidates and the seed, so that a lucky run cannot become champion
        if check_repeats > 0 and not (controller and controller.abort_requested):
            for p in planners_to_run:
                finalists = [("seed", seed_genomes[p])] if seed_genomes.get(p) is not None else []
                if cma_adapters.get(p) is not None and top_runs[p]:
                    finalists.append(("search mean", cma_adapters[p].mean_genome()))
                finalists += [(f"top run {k + 1}", g) for k, (_, g) in enumerate(top_runs[p])]
                if not finalists:
                    continue
                best_genomes[p], best_fitnesses[p], best_metrics_map[p] = final_check(
                    pool, p, finalists, check_repeats, eval_duration_s, scenarios, controller
                )
                with open(best_genome_out, "w", encoding="utf-8") as f:
                    json.dump({
                        "planner": p,
                        "fitness": round(best_fitnesses[p], 2),
                        "metrics": best_metrics_map[p],
                        "genes": best_genomes[p].to_dict(),
                        "timestamp": time.strftime("%Y-%m-%d %H:%M:%S"),
                    }, f, indent=2)

    finally:
        # Shut down pool unconditionally
        if pool is not None:
            pool.shutdown()
        if controller is not None:
            controller._pool = None

    if controller and controller.abort_requested:
        print("\n[Optimizer] Optimization aborted by user. Nothing saved.", flush=True)
    else:
        print("\n" + "=" * 80, flush=True)
        print(f"  ALL OPTIMIZATIONS COMPLETE / FINISHED! [{algo_name}]", flush=True)
        for p in planners_to_run:
            print(f"  [{p}] Best Fit: {best_fitnesses[p]:.1f} | Dist: {best_metrics_map[p].get('distance_m', 0.0):.2f} m | Speed: {best_metrics_map[p].get('mean_speed_mps', 0.0):.2f} m/s", flush=True)
        print("=" * 80, flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Headless Optimizer for ToF Path Planners")
    parser.add_argument("--planner", type=str, default=ACTIVE_PLANNER, help="Target planner (default: OPTION_2_SL_MPC)")
    parser.add_argument("--algorithm", type=str, default=ALGORITHM, choices=["CMA_ES", "cma_es", "cma", "GA", "ga", "genetic_algorithm"], help="Optimization algorithm: CMA_ES or GA")
    parser.add_argument("--cores", type=int, default=NUM_CPU_CORES, help="Number of parallel Webots worker processes")
    parser.add_argument("--pop-size", type=int, default=POPULATION_SIZE, help="Population size per generation")
    parser.add_argument("--generations", type=int, default=NUM_GENERATIONS, help="Total number of generations")
    parser.add_argument("--duration", type=float, default=EVALUATION_DURATION_S, help="Simulation evaluation duration (s)")
    parser.add_argument("--resume", action="store_true", help="Resume from last checkpoint if available")
    parser.add_argument("--preview", action="store_true", help="Run 1 rendered 20s preview per planner in real-time Webots GUI before optimization")
    parser.add_argument("--use-best-genome", "--use-best", "--seed-from-best", dest="use_best_genome", action="store_true", help="Seed optimizer using 5_webots/optimization/ga_planner_optimizer/best_planner_genome.json instead of planner defaults")
    parser.add_argument("--seed-file", "--genome-file", dest="seed_file", type=str, default=None, help="Custom path to best genome JSON file to seed from")
    parser.add_argument("--no-track2", dest="use_track2", action="store_false", default=USE_TRACK2, help="Train only with all robots going the right way")
    parser.add_argument("--use-track2", dest="use_track2", action="store_true", help="Train on all weighted scenarios (default)")
    parser.add_argument("--sigma0", type=float, default=CMA_SIGMA0, help="Initial CMA-ES step size in normalized [0, 1] space")
    parser.add_argument("--active-genes", type=str, default="all", help="Gene subset to evolve: 'all', a name in GENE_SETS ('race', 'map', 'quick', 'flow', 'shield'), or comma-separated list")
    parser.add_argument("--save-dir", type=str, default=None, help="Directory to store checkpoint, history CSV, and best_planner_genome.json")
    parser.add_argument("--scenarios", type=str, default=None, help="Comma-separated GA_SCENARIOS names (default: all with a weight)")
    parser.add_argument("--max-minutes", type=float, default=None, help="Stop the search after this many minutes; the final check runs afterwards")
    parser.add_argument("--check-repeats", type=int, default=6, help="Runs per finalist in the final check (0 = off)")
    parser.add_argument("--fixed-duration", action="store_true", help="Disable hourly eval-duration auto-scaling so fitness stays stationary across generations")

    args = parser.parse_args()

    active_gene_list = None
    if args.active_genes and args.active_genes.lower() != "all":
        active_gene_list = list(GENE_SETS.get(args.active_genes.lower()) or
                                [g.strip() for g in args.active_genes.split(",") if g.strip()])

    run_genetic_algorithm(
        planner_name=args.planner,
        num_cores=args.cores,
        pop_size=args.pop_size,
        num_generations=args.generations,
        eval_duration_s=args.duration,
        resume=args.resume,
        preview_rendered=args.preview,
        algorithm=args.algorithm,
        use_best_genome=args.use_best_genome,
        seed_genome_file=args.seed_file,
        use_track2=args.use_track2,
        sigma0=args.sigma0,
        active_genes=active_gene_list,
        save_dir=args.save_dir,
        fixed_duration=args.fixed_duration,
        scenarios=args.scenarios.split(",") if args.scenarios else None,
        max_minutes=args.max_minutes,
        check_repeats=args.check_repeats,
    )
