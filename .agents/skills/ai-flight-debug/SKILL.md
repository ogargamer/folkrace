---
name: ai-flight-debug
description: Analyze Folkrace Pi 4 flight recordings (binary .flog or SQLite .db) for crashes, anomalies, planner/ToF/MCU diagnostics, A/B run comparisons, and ML/AI data export.
---

# AI Flight Debugging Suite

Use `tools/ai_debug_suite.py` instead of writing ad-hoc SQLite/zlib/struct scripts. It reads `.flog` (what the Pi records now) and v1/v2 `.db` files in `Downloads/` and `data/recordings/`.

Every `[db]` argument accepts a `.flog` or `.db` path, filename, `list` index, or `latest`. A `.flog` is replayed through the planner once (~20 s per minute of driving) into `data/recordings/<stem>.db`, and that cache is reused until the `.flog` changes (it is the same cache the Pi 4 Debug Studio replay uses). Progress prints to stderr, so `--json` stays clean. Put `--rebuild` before the subcommand to force a fresh replay, e.g. after planner code changes; labels from `tag` survive rebuilds. `list` shows `flog+` for already-reconstructed recordings. The reconstruction line also reports Pi-vs-replay command divergences: many of them means the planner code or state differed from the recorded run, so check the ones you care about before trusting replayed planner internals (costmaps, candidate lines).

## Workflow
1. Run `digest` first as a triage index (diagnostics, KPIs, top episodes, deduplicated MCU logs).
2. Drill into incidents with `episodes`, then `window` starting **1–2s before** the episode to see upstream cause, then `frame` for full sensors + 2D ASCII ToF/MPC radar.
3. Use `compare` for A/B run regressions, `query` for custom filters, `tag` to label frame ranges (stored in the reconstructed `.db`), and `export` for `report.md`/`digest.json`/`frames.csv`/`arrays.npz`.

## Commands
```powershell
python tools/ai_debug_suite.py [--rebuild] <command> ...   # flag goes before the subcommand
python tools/ai_debug_suite.py list
python tools/ai_debug_suite.py digest [db]                 # omit [db] for latest
python tools/ai_debug_suite.py episodes [db] [--category SHIELD|STALL|LINK_DROP]
python tools/ai_debug_suite.py window [db] <start> <end> [--by-time] [--stride N]
python tools/ai_debug_suite.py frame [db] <frame_id>       # full state + ASCII radar
python tools/ai_debug_suite.py query [db] --shield --max-tof 0.25 --limit 20
python tools/ai_debug_suite.py compare <db_a> <db_b>
python tools/ai_debug_suite.py export [db] [--formats md,json,csv,npz]
python tools/ai_debug_suite.py tag [db] <start> <end> <tag> --note "..."
python tools/ai_debug_suite.py pull --digest               # download the Pi 4 recording (.flog) + digest
```

## Folkrace Telemetry & Verification Guardrails
- **Cross-eyed ToF pods**: `tof_front_left_*` (ch 0..7) points right; `tof_front_right_*` (ch 8..15) points left (`0.0` = invalid/offline, open/saturated = the `tof_act >=` check in `tools/flight_analyzer.py`; the planner's own range limit is `TOF_MAX_RANGE_M` in `brain/planner_config.py`). ASCII radar is coarsely quantized and omits `candidate_lines`/costmap inflation; use `frame --json` for exact coordinates.
- **`slip_ratio` is not trustworthy** (pegged at 1.00 on ~70% of frames, so `SEVERE_SLIP` episodes are noise). Use `slip_state`, and for `.flog` v2 recordings (ESP32 firmware with `SlipDiagPacket`) read the raw inputs it is built from via `frame` (`[raw terms: ...]`) or the `slip_diff_err` / `slip_axle_disc` / `slip_accel_mismatch` columns in `export` (csv/npz): rear-diff-vs-gyro (rad/s), front-vs-rear axle speed (m/s), `(v_wheel_ref - v_est)/dt - accel_fwd` (m/s^2). They are NaN/None for v1 `.flog` or older firmware.
- **Do not trust `digest` blindly**:
  - Check **wheel tracking MAE (`cmd - act`)**, not just raw RPM lag (track turn direction creates Ackermann speed differences).
  - Check **`override_active`** and **`mcu_logs`** before calling `LINK_DROP`/`EMERGENCY` a crash—manual GUI/bench stops also trigger them.
  - Check `pitch_deg` directly if `is_on_ramp` stays high (an IMU pitch offset above the `mean_abs_pitch` limit in `tools/flight_analyzer.py` bypasses the flat-floor warning; the ramp detector uses `RAMP_ENTER_PITCH_DEG` / `RAMP_EXIT_PITCH_DEG` in `brain/planner_config.py`).
  - Silent tuning issues (slow lap, mild oscillation, poor line choice) may trigger zero anomalies—verify with `window` and `compare`.
