---
name: ai-flight-debug
description: Analyze Folkrace Pi 4 flight recordings (binary .flog or SQLite .db) for crashes, anomalies, planner/ToF/MCU diagnostics, A/B run comparisons, and ML/AI data export.
---

# AI Flight Debugging Suite

Use `tools/ai_debug_suite.py` instead of writing ad-hoc SQLite/zlib/struct scripts. It reads `.flog` (what the Pi records now) and v1/v2 `.db` files in `Downloads/` and `data/recordings/`.

Every `[db]` argument accepts a `.flog` or `.db` path, filename, `list` index, or `latest`. A `.flog` is replayed through the planner once (~20 s per minute of driving) into `data/recordings/<stem>.db`, and that cache is reused until the `.flog` changes (it is the same cache the Pi 4 Debug Studio replay uses). The replay runs the code the Pi ran, from the git snapshot the upload saved (`tools/deploy_snapshot.py`); the reconstruction line says which code was used and lists any files that differed on the Pi. Progress prints to stderr, so `--json` stays clean. Put `--rebuild` before the subcommand to force a fresh replay, or `--current-code` to replay with today's `brain/` (testing a planner change against a recording); labels from `tag` survive rebuilds. `list` shows `flog+` for already-reconstructed recordings. The reconstruction line also reports Pi-vs-replay command divergences: many of them means the planner code or state differed from the recorded run, so check the ones you care about before trusting replayed planner internals (costmaps, candidate lines).

## Workflow
1. Run `digest` first as a triage index (diagnostics, KPIs, top episodes, deduplicated MCU logs).
2. Drill into incidents with `episodes`, then `window` starting **1–2s before** the episode to see upstream cause, then `frame` for full sensors + 2D ASCII ToF/MPC radar.
3. Use `compare` for A/B run regressions, `query` for custom filters, `tag` to label frame ranges (stored in the reconstructed `.db`), and `export` for `report.md`/`digest.json`/`frames.csv`/`arrays.npz`.

## Commands
```powershell
python tools/ai_debug_suite.py [--rebuild|--current-code] <command> ...   # flags go before the subcommand
python tools/ai_debug_suite.py list
python tools/ai_debug_suite.py digest [db]                 # omit [db] for latest
python tools/ai_debug_suite.py episodes [db] [--category SHIELD|STALL|LINK_DROP]
python tools/ai_debug_suite.py window [db] <start> <end> [--by-time] [--stride N]
python tools/ai_debug_suite.py mcu400 [db] <start> <end> [--by-time] [--stride N]   # ESP32 control-loop ticks (driver/actual steer, delta_gyro, gyro_z, omega_ref, 4-wheel RPM, ABS/CS)
python tools/ai_debug_suite.py frame [db] <frame_id>       # full state + ASCII radar + nested MCU ticks
python tools/ai_debug_suite.py query [db] --shield --max-tof 0.25 --limit 20
python tools/ai_debug_suite.py query [db] --robot            # also --robot-brake, --known-line
python tools/ai_debug_suite.py compare <db_a> <db_b>
python tools/ai_debug_suite.py export [db] [--formats md,json,csv,npz]
python tools/ai_debug_suite.py tag [db] <start> <end> <tag> --note "..."
python tools/ai_debug_suite.py pull --digest               # download the Pi 4 recording (.flog) + digest
```

## Folkrace Telemetry & Verification Guardrails
- **Cross-eyed ToF pods**: `tof_front_left_*` (ch 0..7) points right; `tof_front_right_*` (ch 8..15) points left (`0.0` = invalid/offline, open/saturated = the `tof_act >=` check in `tools/flight_analyzer.py`, set from the range limit `TOF_MAX_RANGE_M` the recording was driven with, else the one in `brain/planner_config.py`). ASCII radar is coarsely quantized and omits `candidate_lines`/costmap inflation; use `frame --json` for exact coordinates.
- **`slip_ratio` is not trustworthy** (pegged at 1.00 on ~70% of frames, so `SEVERE_SLIP` episodes are noise). Use `slip_state`, and for `.flog` v2+ recordings (ESP32 firmware with `SlipDiagPacket`) read the raw inputs it is built from via `frame` (`[raw terms: ...]`) or the `slip_diff_err` / `slip_axle_disc` / `slip_accel_mismatch` columns in `export` (csv/npz): rear-diff-vs-gyro (rad/s), front-vs-rear axle speed (m/s), `(v_wheel_ref - v_est)/dt - accel_fwd` (m/s^2). They are NaN/None for v1 `.flog` or older firmware.
- **Do not trust `digest` blindly**:
  - Check **wheel tracking MAE (`cmd - act`)**, not just raw RPM lag (track turn direction creates Ackermann speed differences).
  - `override_active` means a manual CLI/GUI drive took over. It needs ESP32 Main firmware that sends `FLAG_MANUAL_OVERRIDE`; `.flog` recordings before v3 always report it as false, meaning unknown.
  - From `.flog` v3 on: `mcu_logs` holds ESP32 messages, MCU bridge link events and planner failsafe/stop events, `frame` shows an `MCU status` line (STM32 axle status, ToF sensors, e-stop, drive stopped), and both ToF targets per zone are recorded. Each Start begins a new file (a learned track map is carried over in its header), and each frame has the age of the ESP32 data and the Pi's temperature and throttle flags, which `digest` checks along with motor faults, stalls, e-stops and offline ToF sensors. Earlier recordings have none of these, so an empty `mcu_logs` there says nothing about faults.
  - From `.flog` v4 on, each frame has the other robots the detector saw, learned walls, braking for a moving robot, and the place and line on the known track (`brain/race_telemetry.py` says what each value is). They are in the `digest` rows "Other robots" and "Track knowledge", the `robot` column of `window`/`query` (`?` = not sure, `BRK` = braking for it), `frame`, the radar (`R`, `w`, `o`, `L`), `export`, `ROBOT_BRAKE` episodes and the events table. In older recordings these are what the replay found with the code it ran, or empty if that code did not have them. The known line and known walls themselves are not recorded, only the place on them.
  - High-rate ESP32 control ticks (`MCU400_SYNC` records in `2_pi4/flog_logger.py`, reconstructed into the `mcu_400hz` table by `tools/reconstruct_flight.py`) capture every control tick (`MSG_ID_MCU_400HZ_BATCH` in `3_esp32/ESP32_Main/include/mcu_telemetry_protocol.h`). When present, `digest` adds true-resolution lag, E-Diff `delta_gyro`, Smart ABS, and wobble KPIs, `mcu400` / `frame` inspect raw ticks, `export` also writes `mcu_400hz.csv` / `mcu_400hz.npz`, and `tools/sim_vs_real.py` uses `mcu_400hz` automatically. Older `.flog`/`.db` files simply omit this table and fall back cleanly.
  - The detector can be wrong for a moment, and recordings hold no truth about where the other robots were.
  - Check `pitch_deg` directly if `is_on_ramp` stays high (an IMU pitch offset above the `mean_abs_pitch` limit in `tools/flight_analyzer.py` bypasses the flat-floor warning; the ramp detector uses `RAMP_ENTER_PITCH_DEG` / `RAMP_EXIT_PITCH_DEG` in `brain/planner_config.py`).
  - **Bridge tunnel phantom & opponent detector:** Real logs show a front-left ToF phantom in the bridge tunnel absent in Webots—always validate `brain/opponent_detector.py` / `brain/wall_strip.py` changes on real `.flog` runs too, and keep motion-proof + multi-zone consensus. Rare 1-frame false `rival()` picks are acceptable if real detections jump; lasting false picks are not.
  - **Known-rivals logs & run videos:** `session_20261212_160908` to `_164928` had 3 real rivals (no ground truth). Run videos live on the user's Android phone in `Internal shared storage\Download\Quick Share` (`yyyymmdd_hhmmss.mp4`, landscape only; our car has a grey front, exposed wiring, blue wheels).
  - Silent tuning issues (slow lap, mild oscillation, poor line choice) may trigger zero anomalies—verify with `window` and `compare`.
