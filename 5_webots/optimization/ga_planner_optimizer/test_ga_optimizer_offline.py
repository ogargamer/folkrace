"""
Offline unit and validation tests for GA planner config, chromosome codecs, and reverse obstacle engine.
"""

import os
import sys
import numpy as np

CURR_DIR = os.path.dirname(os.path.abspath(__file__))
GA_DIR = CURR_DIR
WEBOTS_DIR = os.path.dirname(os.path.dirname(GA_DIR))
MY_PROJECT_DIR = os.path.join(WEBOTS_DIR, "simulation", "my_project")
PLANNER_DIR = os.path.join(MY_PROJECT_DIR, "controllers", "tof_path_planner")
WORKSPACE_ROOT = os.path.dirname(WEBOTS_DIR)

for p in [GA_DIR, PLANNER_DIR, WORKSPACE_ROOT]:
    if p not in sys.path and os.path.exists(p):
        sys.path.insert(0, p)

from ga_planner_config import (
    Option2SLMPCGenome,
    get_genome_class,
    compute_scalar_fitness,
    OPTION_2_SL_MPC_GENE_SPECS,
    load_best_planner_genome,
    generate_logical_initial_population,
    BEST_GENOME_PATH,
)
from obstacle_engine import ReverseObstacleEngine


def test_genome_codecs():
    print("Testing Genome Codecs...")
    g2 = Option2SLMPCGenome()
    arr2 = g2.to_array()
    assert len(arr2) == len(OPTION_2_SL_MPC_GENE_SPECS)
    g2.from_array(arr2)
    g2_dict = g2.to_dict()
    assert "horizon_N" in g2_dict
    assert isinstance(g2_dict["horizon_N"], int)
    print(f"  -> Option 2 C++ SL-MPC: {len(arr2)} genes verified.")


def test_reverse_obstacle_engine():
    print("Testing Reverse Obstacle Engine...")
    csv_path = os.path.join(GA_DIR, "data", "track_main_centerline.csv")
    engine = ReverseObstacleEngine(csv_path, speed_mps=0.50)
    assert engine.total_length > 10.0
    print(f"  -> Track total length: {engine.total_length:.3f} m")

    p0 = engine.get_position_at_s(0.0)
    p5 = engine.get_position_at_s(5.0)
    p10 = engine.get_position_at_s(10.0)
    assert isinstance(p0, tuple) and len(p0) == 2
    assert isinstance(p5, tuple) and len(p5) == 2
    assert isinstance(p10, tuple) and len(p10) == 2
    print(f"  -> Pose at s=0m:  ({p0[0]:.3f}, {p0[1]:.3f})")
    print(f"  -> Pose at s=5m:  ({p5[0]:.3f}, {p5[1]:.3f})")
    print(f"  -> Pose at s=10m: ({p10[0]:.3f}, {p10[1]:.3f})")

    dt = 0.016
    n_obs = 3
    for step in range(5):
        sim_t = step * dt
        for k in range(n_obs):
            obs_s = (k * (engine.total_length / n_obs) - 0.50 * sim_t) % engine.total_length
            x, y = engine.get_position_at_s(obs_s)
            assert not np.isnan(x) and not np.isnan(y)

    # Verify start/finish line (s=0) continuity without teleportation jump
    p_pos = engine.get_position_at_s(0.001)
    p_neg = engine.get_position_at_s(-0.001)
    gap_across_start = np.hypot(p_pos[0] - p_neg[0], p_pos[1] - p_neg[1])
    assert gap_across_start < 0.005, f"Discontinuity at start line: {gap_across_start:.4f} m"
    print(f"  -> Start line s=0 continuity verified (gap for 2mm ds = {gap_across_start*1000:.3f} mm).")
    print("  -> Reverse progression test passed.")


def test_fitness_computation():
    print("Testing Fitness Function & Duration Scaling...")
    clean_metrics = {"distance_m": 22.5, "mean_speed_mps": 2.2, "laps_completed": 1, "crashed": False, "stalled": False}
    fit_clean = compute_scalar_fitness(clean_metrics)
    assert fit_clean > 2000.0
    print(f"  -> Clean run fitness (22.5m, 1 lap, default 25s): {fit_clean:.1f}")

    crash_metrics = {"distance_m": 5.0, "mean_speed_mps": 1.5, "laps_completed": 0, "crashed": True, "stalled": False}
    fit_crash = compute_scalar_fitness(crash_metrics)
    print(f"  -> Crashed run fitness (5.0m): {fit_crash:.1f}")
    assert fit_crash < fit_clean and fit_crash > 0.0

    # 1. Verify duration normalization: longer sim without crashing doesn't inflate ~2.4x, but gets ~10% bonus
    # Baseline 25s run at 2.5 m/s
    m_25s = {"distance_m": 62.5, "mean_speed_mps": 2.5, "laps_completed": 4, "crashed": False, "stalled": False, "eval_duration_s": 25.0}
    f_25s = compute_scalar_fitness(m_25s)

    # 60s run at identical speed (2.5 m/s) -> 2.4x distance and laps (150m, 10 laps)
    m_60s = {"distance_m": 150.0, "mean_speed_mps": 2.5, "laps_completed": 10, "crashed": False, "stalled": False, "eval_duration_s": 60.0}
    f_60s = compute_scalar_fitness(m_60s)

    # Without normalization f_60s would be ~24,000 (+140% inflation).
    # With normalization + 10% bonus: f_60s should be ~1.10x of f_25s!
    ratio = f_60s / f_25s
    print(f"  -> Duration Scaling: 25s clean = {f_25s:.1f}, 60s clean = {f_60s:.1f} (Ratio: {ratio:.3f}x, expected ~1.100x)")
    assert 1.09 <= ratio <= 1.11, f"Expected ~1.10x ratio, got {ratio:.4f}"

    # 50s run at identical speed -> 2.0x distance and laps (125m, 8 laps)
    m_50s = {"distance_m": 125.0, "mean_speed_mps": 2.5, "laps_completed": 8, "crashed": False, "stalled": False, "eval_duration_s": 50.0}
    f_50s = compute_scalar_fitness(m_50s)
    ratio_50 = f_50s / f_25s
    print(f"  -> Duration Scaling: 50s clean = {f_50s:.1f} (Ratio: {ratio_50:.3f}x, expected ~1.071x)")
    assert 1.06 <= ratio_50 <= 1.08, f"Expected ~1.071x ratio, got {ratio_50:.4f}"

    # 2. Verify crashed runs: no survival bonus awarded, normalized distance stays consistent
    m_crash_25s = {"distance_m": 31.25, "mean_speed_mps": 2.5, "laps_completed": 2, "crashed": True, "stalled": False, "eval_duration_s": 25.0}
    m_crash_60s = {"distance_m": 75.0, "mean_speed_mps": 2.5, "laps_completed": 5, "crashed": True, "stalled": False, "eval_duration_s": 60.0}
    f_crash_25s = compute_scalar_fitness(m_crash_25s)
    f_crash_60s = compute_scalar_fitness(m_crash_60s)
    diff_crash = abs(f_crash_60s - f_crash_25s)
    print(f"  -> Halfway crash: 25s trial = {f_crash_25s:.1f}, 60s trial = {f_crash_60s:.1f} (Difference: {diff_crash:.2f})")
    assert diff_crash <= 20.0, "Normalized crashed fitness across different durations should closely match within lap rounding!"



def test_load_best_genome_and_seeding():
    print("Testing Best Genome Loading & Initial Population Seeding...")
    assert os.path.exists(BEST_GENOME_PATH), f"File {BEST_GENOME_PATH} not found"
    loaded_g, fit, metrics = load_best_planner_genome(BEST_GENOME_PATH)
    assert loaded_g is not None, "Failed to load genome from best_planner_genome.json"
    assert fit > 0.0, f"Expected positive fitness, got {fit}"
    print(f"  -> Successfully loaded best genome: Fitness={fit:.2f}, Dist={metrics.get('distance_m', 0):.2f}m")

    # Generate population seeded from best genome
    pop = generate_logical_initial_population(Option2SLMPCGenome, pop_size=10, seed_genome=loaded_g)
    assert len(pop) == 10
    # Candidate 0 must match loaded genome
    loaded_dict = loaded_g.to_dict()
    cand0_dict = pop[0].to_dict()
    for k in ["q_progress", "q_cte", "r_steer", "v_corner_factor"]:
        assert math.isclose(cand0_dict[k], loaded_dict[k], rel_tol=1e-3), f"Mismatch in gene {k}: {cand0_dict[k]} vs {loaded_dict[k]}"
    print("  -> Verified Candidate 0 accurately seeded with best_planner_genome.json parameters.")


def test_genes_reach_the_brain():
    print("Testing that new genes are searched and used...")
    from brain.autonomous_brain import AutonomousBrain
    from brain.known_track import guide_params, line_params
    from ga_optimizer import GENE_SETS

    specs = {s[0]: s for s in OPTION_2_SL_MPC_GENE_SPECS}
    for set_name, names in GENE_SETS.items():
        assert set(names) <= set(specs), f"{set_name}: unknown genes {set(names) - set(specs)}"
    assert all(specs[n][2] > specs[n][1] for n in GENE_SETS["race"]), "a fixed gene cannot be searched"

    low, high = ({n: float(s[k]) for n, s in specs.items()} for k in (1, 2))
    for n in (n for n in specs if n.startswith("line_")):
        one = {**low, n: high[n]}
        assert any((f(one) != f(low)).any() for f in (guide_params, line_params)), f"{n} does nothing"
    brain = AutonomousBrain(genes={**low, "wall_turn_radius_m": 0.5, "moving_stop_gap_m": 0.2, "moving_min_speed_mps": 0.9,
                                   "moving_max_brake_s": 1.5, "recovery_reverse_dist_m": 0.25})
    got = (brain.wall_turn_radius_m, brain.moving_stop_gap_m, brain.moving_min_speed, brain.moving_test.max_brake_s,
           brain.recovery_manager.reverse_dist_m)
    assert got == (0.5, 0.2, 0.9, 1.5, 0.25), got
    print(f"  -> {len(GENE_SETS['race'])} race genes, all known and free.")


if __name__ == "__main__":
    import math
    test_genome_codecs()
    test_reverse_obstacle_engine()
    test_fitness_computation()
    test_load_best_genome_and_seeding()
    test_genes_reach_the_brain()
    print("\nALL GA OPTIMIZER OFFLINE TESTS PASSED!")
