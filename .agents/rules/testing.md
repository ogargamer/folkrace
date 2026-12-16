---
trigger: always_on
description: Minimal testing scope, statistical repeat threshold, and evaluation criteria for driving and GA code.
---

# Testing Driving Code

Test as little as proves the change. Test once, when the change is finished, not after each edit.

| What changed | What to run |
|---|---|
| Docs, rules, GUI, launchers, comments | Nothing |
| One part (ToF, phone start, steering calibration, chassis, flight log, traction, opponent detector, lap mapping, GA) | That part's `test_*.py` only |
| Planner, recovery, wrong-way watchdog or driving config | `python tools/run_tests.py shield` and one Webots scenario for what changed |
| The user asks, or before uploading a big driving change to the Pi | `python tools/run_tests.py --webots` |

- **Filter by name:** `python tools/run_tests.py <name part>` runs only the matching tests. The test files are `tools/test_*.py` and `test_*.py` next to the planner controller.
- **One Webots scenario:** `python tools/run_webots_wrong_way_tests.py --world track_main --scenario T1_clean_fwd_opponents_25s` checks that the robot still drives. Traction and opponent detection have their own runners (`tools/run_webots_*_tests.py`).
- **Compare one scenario:** the wrong-way and traction runners give each scenario its own Webots, so it gives the same result alone and in a full run. To judge a change, run that scenario with and without it. One run is still one noise sequence: it shows breakage, not a tuning gain.
- **No repeat runs** to confirm a pass. Repeats are for proving a tuning gain: 15 s Webots runs scatter significantly, so require 12+ repeats per scenario before claiming a gain.
- **Metrics:** Report distance, lap time, and run length in seconds rather than fitness points. Judge rival changes by distance, lap time, wall touches, and wrong-way turn-arounds—not contact counts (1 kg car vs ~400 g rivals; never trade speed for fewer contacts).
- **Determinism & GA:** Webots runs are not bit-identical across runs; prove "unchanged" by replaying a real `.flog` through old vs new brain. Judge GA winners by `[Final Check]` against the seed and live `best_planner_genome.json` on unseen races, not training fitness; never replace `best_planner_genome.json` without asking.
