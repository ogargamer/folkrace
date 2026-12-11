# Webots 3D Testing & Refinement Handoff — Online Traction (`mu_est`) Estimator

Continue the online tire-friction (`mu_est`) estimator work from commit `135f7571` on branch `main`.

First run `git pull origin main` and inspect commit `135f7571` (`git show --stat 135f7571`). Then execute the following end-to-end without pausing for approval:

## 1. Run Existing Automated Tests & Webots 3D Physics Benchmarks
Follow `.agents/skills/webots-run/SKILL.md` (desktop-attached session with `--mode=fast --batch`, `flush=True`, clean `simulationQuit(0)`).

1. Run host-native tests to verify environment parity:
   - `python tools/test_traction_estimator.py`
2. Run the new 3D Webots traction suite on `track_racing.wbt`:
   - `python tools/run_webots_traction_tests.py`
   - Inspect all 3 scenarios: `clean_tire_pace` (high tire friction), `dusty_degrading_adaptive` (comparing adaptive `mu_est` vs fixed high `mu` when Supervisor `WorldInfo.contactProperties` friction drops from clean to dusty), and `proximity_recovery_freeze`.
   - Verify whether `WorldInfo.contactProperties` runtime friction mutation actually alters Webots ODE tire grip live during a run (check `track_racing.wbt` and `only_front_tofs.proto` `contactMaterial` names — `"tire"` vs floor/asphalt material — and fix `set_world_tire_friction()` in `5_webots/simulation/my_project/controllers/tof_path_planner/tof_path_planner.py` if Webots needs specific `contactProperties` matching or world-reload between phases).
3. Run Webots regression suites to confirm zero regressions and check whether starting at `TRACTION_EST_MU_CLEAN = 0.92` helps or hurts standard `0.80` Webots worlds:
   - `python tools/run_webots_shield_tests.py`
   - `python tools/run_webots_wrong_way_tests.py`
4. Check for real Pi 4 flight logs on this machine:
   - Run `python tools/ai_debug_suite.py list`
   - If `.db` recordings exist, replay them with `python tools/test_traction_estimator.py --replay-db latest` (and any dusty/high-speed runs) to measure real BNO086 noise, freeze-gate duty cycle, false-drop rate, and actual `mu_obs` distribution.

## 2. Audit & Improve Implementation Based on 3D Physics & Log Evidence
Investigate and fix any real-world or 3D physics flaws uncovered above, specifically checking:

1. **Webots Accelerometer Gravity Projection:** `5_webots/simulation/my_project/controllers/tof_path_planner/imu_encoder_fusion.py` reads raw Webots `Accelerometer` (specific force including gravity on chassis pitch/roll), whereas ESP32 BNO086 sends gravity-removed `LINEAR_ACCELERATION`. Check if chassis pitch/roll below the freeze thresholds (`5 deg` pitch / `10 deg` roll) leaks gravity into `a_planar` in Webots and biases `mu_obs` high; if so, subtract `g * sin(pitch)` / `g * sin(roll)` in `imu_encoder_fusion.py` (or inside `vehicle_harness.py`) so Webots matches real BNO086 linear acceleration.
2. **Steering-Cap / Ackermann Mismatch:** `AutonomousBrain` feeds raw pre-gyro `cached_target_steer` into `OnlineTractionEstimator`, whereas `electronic_diff.cpp` / `electronic_diff_4wd.py` applies speed-dependent `steer_cap_rad` (`atan(L * 1.15 * mu * g / v^2)`). Verify in Webots whether clamping the estimator's `steer_cmd` by the same effective steering cap (or reading actual applied/capped steer angle) prevents false understeer triggers when high-speed `steer_cap_rad` clips commanded steer.
3. **3D Tire Contact Tuning & Convergence Speed:** Evaluate in Webots whether `TRACTION_EST_MU_CLEAN` (`0.92`), `US_MIN_STEER_RAD` (`0.08`), `US_DEFICIT_ABS_RAD_S` (`0.80`), `US_DEFICIT_REL_FRAC` (`0.38`), `TRACTION_EST_MAX_DOWN_RATE` (`0.12`), and `TRACTION_EST_MAX_UP_RATE` (`0.03`) produce:
   - Zero false decay on clean tires (and clean upward correction if started low),
   - Fast, smooth convergence on dusty tires (`mu` `0.45–0.55`) with fewer wall contacts/spinouts and higher net lap progress than fixed high `mu`,
   - Stable behavior on the standard `0.80` `track_racing.wbt` solo/traffic benchmarks (zero lap-time or crash regressions).
4. **ESP32 Oversteer Coupling Check:** Evaluate whether ESP32 `MU <val>` in `3_esp32/ESP32_Main/src/main.cpp` should also dynamically scale or softly track `mu_os_cap_` (`OS_MU`) so oversteer countersteer triggers earlier on dusty floors, or remain decoupled.
5. **Rebuild & Re-verify:** If any C++ changes are made to `curvilinear_sl_mpc.cpp`, rebuild `brain/curvilinear_sl_mpc.dll` via `python 5_webots/simulation/my_project/controllers/tof_path_planner/cpp/build_dlls.py --sl-mpc-only`. Keep `tools/test_traction_estimator.py`, `tools/run_webots_traction_tests.py`, and all regression suites passing, follow `.agents/rules/file_hygiene.md` (clean up `scratch/`, and delete this handoff file when finished if no longer needed), and summarize measured before/after Webots 3D metrics and any flight-log findings.
