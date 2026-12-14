# Headless Genetic Algorithm (GA) Optimizer for Autonomous ToF Racing

A dedicated high-throughput multi-core Genetic Algorithm framework designed specifically for optimizing autonomous ToF path planners in Webots without MPPI.

---

## 1. Quick Start

### Launch GA Optimization (1-Click)
```bash
# Optimize Option 1 (BVP Dynamic State Lattice)
python launch_ga_optimization.py --planner option1

# Optimize Option 2 (Curvilinear Frenet SL-MPC)
python launch_ga_optimization.py --planner option2

# Optimize Option 3 (7th-Order Septic Spline) with custom cores and generations
python launch_ga_optimization.py --planner option3 --cores 6 --generations 40 --pop-size 24
```

### Resume an Interrupted Run
```bash
python launch_ga_optimization.py --planner option1 --resume
```

### Plot Convergence Progress
```bash
python plot_ga_results.py
```

---

## 2. Configuration & Parameter Tuning: `ga_planner_config.py`

All GA hyperparameters, worker allocations, evaluation horizons, and path planner gene tables are centralized in [ga_planner_config.py](file:///c:/Users/nurmi/Documents/Folkrace/5_5_webots/optimization/ga_planner_optimizer/ga_planner_config.py).

### Scenarios (`GA_SCENARIOS`)
Every candidate drives each scenario with a weight above 0. The score is the weighted average plus a share (`SCENARIO_MIN_SHARE`) for the worst scenario, see `combine_scenario_fitness`. Weights are in `GA_SCENARIOS`; a weight of 0 means the scenario is only driven as a check.

| Scenario | What happens |
|---|---|
| `forward_map` | All opponents going our way, and we know the map and racing line of the world, like the champion drive |
| `forward` | The same without a map, like the car today |
| `reverse_lap` | The same track driven the other way, without a map |
| `one_oncoming` | Normal lap, one robot (`opponent_dirs`) comes towards us |
| `all_oncoming` | All three come towards us |

### Races (`VARY_RACES`)
Every generation drives another race, the same one for all its candidates: sensor noise, our place at the start (`race_start`) and the places of the opponents ahead of us (`rivals_ahead` in `tof_path_planner.py`). Scores of different generations therefore cannot be compared. The final check drives races that the search has not seen.

### Genes
`--active-genes` takes a name from `GENE_SETS` in `ga_optimizer.py` or a list of genes. `race` holds the genes for racing with and without a map among robots going our way. The `line_*` genes only act with a map, the `flow_*`, `path_*` and `wall_turn_*` genes only without one or while the place on it is lost. A new parameter needs a line in `OPTION_2_SL_MPC_GENE_SPECS`, a `genes.get` in the brain and a place in a gene set.

### Opponents (`track_main.wbt`, `OPPONENT_PROFILES` in `tof_path_planner.py`)

| Robot | Speed |
|---|---|
| `opponent_400g` | As fast as it can go |
| `opponent_500g` | Slightly slower |
| `opponent_700g` | Very slow |

`track_main_rivals.wbt` is the same track with three robots that are almost as fast as we are (`rival_*` in `OPPONENT_PROFILES`), all going our way. It is for overtaking and the opponent detector (`tools/run_webots_opponent_tests.py`); the optimizer does not use it.

Sizes, masses and start places are set in `tools/import_track.py`, which writes the world files; speed limits are in `OPPONENT_PROFILES`. Their other genes are in `data/opponent_genome.json`. The optimizer never writes that file, so the opponents do not change during a run.

### Tyre grip
The simulator's planner assumes `SIM_TIRE_MU` in `vehicle_harness.py`, the same as the Webots floor (`coulombFriction` in the world file), which never changes. The real car starts from `tire_mu` in `brain/vehicle_config.json` and the grip estimator lowers it as the tyres get dusty. The `mu_friction` gene has no effect in either case.

### Fitness
Distance, speed and laps, normalized to `FITNESS_BASE_DURATION_S`. A wall crash costs `FITNESS_COLLISION_PENALTY` and ends the run, a stall costs `FITNESS_STALL_PENALTY`. Each contact that we drive clear of shortly after (`pending_contacts` in `tof_path_planner.py`) gives `FITNESS_CONTACT_WIN_BONUS`, up to `FITNESS_CONTACT_WIN_MAX` per run.

Scores from before 2026-12-14 come from another track and cannot be compared.

### Noise and the final check
One run of the same genome varies by about 4%. After the search, the seed, the centre of the search and the best candidates of the last three generations are each driven `--check-repeats` times, and the best mean becomes `best_planner_genome.json`.

### Typical run
```bash
python ga_optimizer.py --use-best-genome --active-genes race --duration 20 --sigma0 0.15 --no-track2 --max-minutes 240 --check-repeats 16 --save-dir <folder>
```
`--no-track2` drives only the scenarios with all robots going our way. With `--save-dir` the live genome is not touched. `--resume` goes on from the folder's last generation. On the 5800H laptop 10 workers simulate about 8 s per real second.

The GA lets the planner solve in full (`time_limited` in `brain/autonomous_brain.py`), so a busy PC does not change the scores.

---

## 3. Directory Layout

```
5_webots/optimization/ga_planner_optimizer/
├── ga_planner_config.py         # All exposed GA parameters and gene bounds
├── ga_optimizer.py              # Parallel GA engine (tournament selection, elitism, checkpointing)
├── ga_evaluator.py              # Webots worker pool manager (no windows, via tools/webots_background.py)
├── test_ga_optimizer_offline.py # Offline verification tests
└── data/
    ├── track_main_centerline.csv    # Lap line of the main track, measures progress (tools/import_track.py)
    ├── cyan_champion_trajectory.csv # The same for the flat track of test_wrong_way.wbt
    └── opponent_genome.json         # Frozen genes for the opponent robots
```

---

## 4. Output Artifacts & Checkpoints
- `best_planner_genome.json`: JSON file containing the highest-fitness champion chromosome and metrics.
- `ga_checkpoint.json`: Checkpoint saved after each generation to allow resuming anytime.
- `ga_history.csv`: Generational progression table (best and average fitness, distance, speed, crashes, search window width).
- `ga_convergence_summary.png`: Visual plots generated by `plot_ga_results.py`.
