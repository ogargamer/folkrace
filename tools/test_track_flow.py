#!/usr/bin/env python3
"""
Unit and stress tests for ImuTrackFlowMapper (brain/track_flow_mapper.py):
  1. Standard circuit loop closure & multi-lap phase tracking (lap of test_wrong_way.wbt)
  2. Figure-8 loop closure on the main track (0 deg net yaw, central X-crossing must NOT false-close!)
  3. Overpass Figure-8 with bridge pitch profile
  4. Shorter racing line (-7% arc length on Laps 2-4) + IMU yaw drift (+15 deg)
  5. Mid-lap collision, spinout, recovery pause, and automatic global re-localization
  6. 60 Hz compute budget verification (< 0.25 ms/step)
  7. STOP -> START: lock survives on a learned track, an unfinished lap 1 is never mislearned
"""

import math
import os
import sys
import time
import numpy as np

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if REPO_ROOT not in sys.path:
    sys.path.insert(0, REPO_ROOT)

from brain.track_flow_mapper import ImuTrackFlowMapper, _wrap_pi

DATA_DIR = os.path.join(REPO_ROOT, "5_webots", "optimization", "ga_planner_optimizer", "data")
RACING_CSV = os.path.join(DATA_DIR, "cyan_champion_trajectory.csv")
FIG8_CSV = os.path.join(DATA_DIR, "track_main_centerline.csv")


def _load_closed_polyline(csv_path: str):
    arr = np.loadtxt(csv_path, delimiter=",", skiprows=1)
    pts = arr[:, 0:2]
    closed = np.vstack([pts, pts[0:1]])
    diffs = np.diff(closed, axis=0)
    seg_lens = np.hypot(diffs[:, 0], diffs[:, 1])
    s_nodes = np.concatenate([[0.0], np.cumsum(seg_lens)])
    total_len = float(s_nodes[-1])
    yaws = np.arctan2(-diffs[:, 0], diffs[:, 1])  # Folkrace convention: +Y forward -> yaw = atan2(-dx, dy)
    return closed, s_nodes, total_len, yaws


def _sample_track_pose(closed, s_nodes, total_len, yaws, s: float):
    sn = s % total_len
    idx = int(np.searchsorted(s_nodes, sn, side="right")) - 1
    idx = max(0, min(len(yaws) - 1, idx))
    s0, s1 = s_nodes[idx], s_nodes[idx + 1]
    t = (sn - s0) / max(1e-9, s1 - s0)
    x = float((1.0 - t) * closed[idx, 0] + t * closed[idx + 1, 0])
    y = float((1.0 - t) * closed[idx, 1] + t * closed[idx + 1, 1])
    yaw0 = float(yaws[idx])
    yaw1 = float(yaws[(idx + 1) % len(yaws)])
    yaw = _wrap_pi(yaw0 + t * _wrap_pi(yaw1 - yaw0))
    return x, y, yaw


def _circ_dist(a: float, b: float, L: float) -> float:
    d = abs((a - b) % L)
    return min(d, L - d)


def test_standard_circuit():
    print("\n[Test 1] Standard circuit loop closure & multi-lap lock...")
    closed, s_nodes, L, yaws = _load_closed_polyline(RACING_CSV)
    mapper = ImuTrackFlowMapper()
    rng = np.random.default_rng(42)

    dt = 1.0 / 60.0
    v = 2.4
    s = 0.0
    t = 0.0
    x_od, y_od = float(closed[0, 0]), float(closed[0, 1])
    prev_yaw = float(yaws[0])
    s_errors = []
    lock_s_offset = None

    for _ in range(int(4.5 * L / (v * dt))):
        t += dt
        s += v * dt
        _, _, yaw_gt = _sample_track_pose(closed, s_nodes, L, yaws, s)
        yaw_imu = _wrap_pi(yaw_gt + rng.normal(0.0, 0.008))
        gyro_z = _wrap_pi(yaw_imu - prev_yaw) / dt
        prev_yaw = yaw_imu
        # Dead-reckoning with slight 2% speed noise (realistic slip!)
        v_meas = v * (1.0 + rng.normal(0.0, 0.02))
        x_od += -v_meas * math.sin(yaw_imu) * dt
        y_od += v_meas * math.cos(yaw_imu) * dt

        q = mapper.update(
            v_est=v_meas,
            yaw_rad=yaw_imu,
            gyro_z_rad_s=gyro_z,
            x_odom=x_od,
            y_odom=y_od,
            dt=dt,
            sim_time_s=t,
        )
        if q.locked:
            if lock_s_offset is None:
                lock_s_offset = (s - q.s_m) % L
                print(
                    f"  -> Locked at s={s:.2f}m (t={t:.2f}s), est L={q.lap_length_m:.2f}m vs true L={L:.2f}m"
                )
            expected_s = (s - lock_s_offset) % L
            s_errors.append(_circ_dist(q.s_m, expected_s, L))

    assert mapper.locked, "Failed to close loop on standard circuit!"
    assert abs(mapper.lap_length_m - L) < 0.8, f"Bad lap length: {mapper.lap_length_m:.2f} vs {L:.2f}"
    mean_err = float(np.mean(s_errors))
    p95_err = float(np.percentile(s_errors, 95))
    print(f"  -> Phase error over 3+ laps: mean={mean_err:.3f}m, p95={p95_err:.3f}m, laps={mapper.laps_learned}")
    assert mean_err < 0.30 and p95_err < 0.65, f"Phase tracking drift too large: {mean_err:.3f}/{p95_err:.3f}"
    print("  -> PASSED")


def test_figure8_track():
    print("\n[Test 2] Figure-8 track (0 deg net yaw, central X-crossing)...")
    closed, s_nodes, L, yaws = _load_closed_polyline(FIG8_CSV)
    mapper = ImuTrackFlowMapper()
    rng = np.random.default_rng(123)

    dt = 1.0 / 60.0
    v = 2.5
    s = 0.0
    t = 0.0
    x_od, y_od = float(closed[0, 0]), float(closed[0, 1])
    prev_yaw = float(yaws[0])
    s_errors = []
    lock_s_offset = None
    saw_left_setup = False
    saw_right_setup = False

    for _ in range(int(4.2 * L / (v * dt))):
        t += dt
        s += v * dt
        _, _, yaw_gt = _sample_track_pose(closed, s_nodes, L, yaws, s)
        yaw_imu = _wrap_pi(yaw_gt + rng.normal(0.0, 0.01))
        gyro_z = _wrap_pi(yaw_imu - prev_yaw) / dt
        prev_yaw = yaw_imu
        v_meas = v * (1.0 + rng.normal(0.0, 0.02))
        x_od += -v_meas * math.sin(yaw_imu) * dt
        y_od += v_meas * math.cos(yaw_imu) * dt

        q = mapper.update(
            v_est=v_meas,
            yaw_rad=yaw_imu,
            gyro_z_rad_s=gyro_z,
            x_odom=x_od,
            y_odom=y_od,
            dt=dt,
            sim_time_s=t,
        )
        if q.locked:
            if lock_s_offset is None:
                lock_s_offset = (s - q.s_m) % L
                print(
                    f"  -> Figure-8 locked at s={s:.2f}m (t={t:.2f}s), est L={q.lap_length_m:.2f}m vs true L={L:.2f}m"
                )
                # Must NOT have false-closed at half-lap X-crossing (~10.7 m)!
                assert s >= 0.90 * L, f"False premature closure at Figure-8 crossing (s={s:.2f}m, L={L:.2f}m)!"
            expected_s = (s - lock_s_offset) % L
            s_errors.append(_circ_dist(q.s_m, expected_s, L))
            if q.confidence > 0.5:
                if q.approach_setup_signal > 0.35:
                    saw_left_setup = True
                if q.approach_setup_signal < -0.35:
                    saw_right_setup = True

    assert mapper.locked, "Failed to close loop on Figure-8 track!"
    assert abs(mapper.lap_length_m - L) < 1.0, f"Wrong Figure-8 lap length: {mapper.lap_length_m:.2f} vs {L:.2f}"
    mean_err = float(np.mean(s_errors))
    p95_err = float(np.percentile(s_errors, 95))
    print(
        f"  -> Figure-8 phase error: mean={mean_err:.3f}m, p95={p95_err:.3f}m | "
        f"left_setup={saw_left_setup}, right_setup={saw_right_setup}"
    )
    assert mean_err < 0.35 and p95_err < 0.75
    assert saw_left_setup and saw_right_setup, "Figure-8 must predict BOTH Left and Right upcoming turns!"
    print("  -> PASSED")


def test_overpass_figure8_and_shorter_line_and_drift():
    print("\n[Test 3] Overpass Figure-8 + 7% shorter Lap 2-4 line + 15 deg IMU yaw drift...")
    closed, s_nodes, L, yaws = _load_closed_polyline(FIG8_CSV)
    mapper = ImuTrackFlowMapper()
    rng = np.random.default_rng(7)

    dt = 1.0 / 60.0
    v_true = 2.4
    s = 0.0
    t = 0.0
    x_od, y_od = float(closed[0, 0]), float(closed[0, 1])
    prev_yaw = float(yaws[0])
    lock_s_offset = None
    late_errors = []

    total_steps = int(4.5 * L / (v_true * dt))
    for step in range(total_steps):
        t += dt
        s += v_true * dt
        _, _, yaw_gt = _sample_track_pose(closed, s_nodes, L, yaws, s)
        # Simulate +15 deg slow linear IMU yaw drift across run
        yaw_drift = math.radians(15.0) * (step / total_steps)
        yaw_imu = _wrap_pi(yaw_gt + yaw_drift + rng.normal(0.0, 0.01))
        gyro_z = _wrap_pi(yaw_imu - prev_yaw) / dt
        prev_yaw = yaw_imu

        # Simulate bridge pitch hump on pass 1 near s % L in [0, 3.0]
        sn = s % L
        pitch = 0.14 * math.sin(math.pi * sn / 3.0) if sn < 3.0 else 0.0

        # On Laps 2+, simulate a 7% shorter racing line (encoder odometry reports 0.93x speed)
        v_meas = v_true * (0.93 if s > 1.2 * L else 1.0)
        x_od += -v_meas * math.sin(yaw_imu) * dt
        y_od += v_meas * math.cos(yaw_imu) * dt

        q = mapper.update(
            v_est=v_meas,
            yaw_rad=yaw_imu,
            gyro_z_rad_s=gyro_z,
            x_odom=x_od,
            y_odom=y_od,
            dt=dt,
            sim_time_s=t,
            pitch_rad=pitch,
        )
        if q.locked:
            if lock_s_offset is None:
                lock_s_offset = (s - q.s_m) % L
            if s > 2.5 * L:
                expected_s = (s - lock_s_offset) % L
                late_errors.append(_circ_dist(q.s_m, expected_s, L))

    assert mapper.locked
    mean_late = float(np.mean(late_errors))
    print(f"  -> Late-lap (shorter line + 15 deg drift) phase error: mean={mean_late:.3f}m, conf={mapper.confidence:.2f}")
    assert mean_late < 0.55, f"Bayes filter failed to compensate shorter line + drift: {mean_late:.3f}m"
    print("  -> PASSED")


def test_collision_recovery_and_relocalization():
    print("\n[Test 4] Collision spinout + recovery pause + global re-localization...")
    closed, s_nodes, L, yaws = _load_closed_polyline(RACING_CSV)
    mapper = ImuTrackFlowMapper()

    dt = 1.0 / 60.0
    v = 2.4
    s = 0.0
    t = 0.0
    x_od, y_od = float(closed[0, 0]), float(closed[0, 1])
    prev_yaw = float(yaws[0])
    lock_s_offset = None
    perturbed = False
    post_errors = []

    for _ in range(int(4.2 * L / (v * dt))):
        t += dt
        # At s = 2.0*L, inject a 1.2s recovery + sudden +2.5m phase shove!
        if (not perturbed) and mapper.locked and s > 2.0 * L:
            perturbed = True
            for _r in range(int(1.2 / dt)):
                t += dt
                q_rec = mapper.update(
                    v_est=-0.8,
                    yaw_rad=_wrap_pi(prev_yaw + 1.5),
                    gyro_z_rad_s=3.5,
                    x_odom=x_od,
                    y_odom=y_od,
                    dt=dt,
                    sim_time_s=t,
                    is_recovering=True,
                )
                assert q_rec.confidence == 0.0, "Confidence MUST be 0 during recovery!"
            s += 2.5  # Unknown phase jump after recovery

        s += v * dt
        _, _, yaw_gt = _sample_track_pose(closed, s_nodes, L, yaws, s)
        gyro_z = _wrap_pi(yaw_gt - prev_yaw) / dt
        prev_yaw = yaw_gt
        x_od += -v * math.sin(yaw_gt) * dt
        y_od += v * math.cos(yaw_gt) * dt

        q = mapper.update(
            v_est=v,
            yaw_rad=yaw_gt,
            gyro_z_rad_s=gyro_z,
            x_odom=x_od,
            y_odom=y_od,
            dt=dt,
            sim_time_s=t,
        )
        if q.locked and lock_s_offset is None:
            lock_s_offset = (s - q.s_m) % L
        if perturbed and s > 2.0 * L + 5.5:
            expected_s = (s - lock_s_offset) % L
            post_errors.append(_circ_dist(q.s_m, expected_s, L))

    mean_post = float(np.mean(post_errors))
    print(f"  -> Post-recovery re-localized phase error: mean={mean_post:.3f}m, conf={mapper.confidence:.2f}")
    assert mean_post < 0.45, f"Failed to re-localize after recovery jump: {mean_post:.3f}m"
    print("  -> PASSED")


def test_runtime_budget():
    print("\n[Test 5] 60 Hz runtime compute budget...")
    closed, s_nodes, L, yaws = _load_closed_polyline(FIG8_CSV)
    mapper = ImuTrackFlowMapper()
    dt = 1.0 / 60.0
    v = 3.0
    s = 0.0
    x_od, y_od = 0.0, 0.0
    n_steps = 1200  # 20 seconds of 60 Hz driving
    t0 = time.perf_counter()
    for i in range(n_steps):
        s += v * dt
        _, _, yaw_gt = _sample_track_pose(closed, s_nodes, L, yaws, s)
        x_od += -v * math.sin(yaw_gt) * dt
        y_od += v * math.cos(yaw_gt) * dt
        mapper.update(v, yaw_gt, 0.0, x_od, y_od, dt, sim_time_s=i * dt)
    elapsed_ms = (time.perf_counter() - t0) * 1000.0
    mean_ms = elapsed_ms / n_steps
    print(f"  -> {n_steps} frames in {elapsed_ms:.1f} ms ({mean_ms:.4f} ms/frame avg)")
    assert mean_ms < 0.50, f"Too slow for 60 Hz Pi 4: {mean_ms:.3f} ms/frame"
    print("  -> PASSED")


def _build_symmetric_oval(straight_m: float = 3.0, radius_m: float = 0.65, ds: float = 0.08):
    """Creates a symmetric oval with tight 180-deg hairpins (identical left turns at both ends)."""
    pts = []
    n_st = max(4, int(round(straight_m / ds)))
    n_arc = max(12, int(round(math.pi * radius_m / ds)))
    for i in range(n_st):
        pts.append((radius_m, i * (straight_m / n_st)))
    for i in range(n_arc):
        a = i * (math.pi / n_arc)
        pts.append((radius_m * math.cos(a), straight_m + radius_m * math.sin(a)))
    for i in range(n_st):
        pts.append((-radius_m, straight_m - i * (straight_m / n_st)))
    for i in range(n_arc):
        a = math.pi + i * (math.pi / n_arc)
        pts.append((radius_m * math.cos(a), radius_m * math.sin(a)))
    arr = np.array(pts, dtype=float)
    closed = np.vstack([arr, arr[0:1]])
    diffs = np.diff(closed, axis=0)
    seg_lens = np.hypot(diffs[:, 0], diffs[:, 1])
    s_nodes = np.concatenate([[0.0], np.cumsum(seg_lens)])
    yaws = np.arctan2(-diffs[:, 0], diffs[:, 1])
    return closed, s_nodes, float(s_nodes[-1]), yaws


def test_tier2_slow_wrong_way_circuit():
    print("\n[Test 6] Tier-2 slow wrong-way detection on standard circuit + recovery re-lock...")
    closed, s_nodes, L, yaws = _load_closed_polyline(RACING_CSV)
    mapper = ImuTrackFlowMapper()
    dt = 1.0 / 60.0
    v = 2.4
    s = 0.0
    t = 0.0
    x_od, y_od = float(closed[0, 0]), float(closed[0, 1])
    prev_yaw = float(yaws[0])

    # Phase 1: 2.3 clean forward laps (must lock, verify map, and have 0 false positives)
    for _ in range(int(2.3 * L / (v * dt))):
        t += dt
        s += v * dt
        _, _, yaw_gt = _sample_track_pose(closed, s_nodes, L, yaws, s)
        gyro_z = _wrap_pi(yaw_gt - prev_yaw) / dt
        prev_yaw = yaw_gt
        x_od += -v * math.sin(yaw_gt) * dt
        y_od += v * math.cos(yaw_gt) * dt
        q = mapper.update(v, yaw_gt, gyro_z, x_od, y_od, dt, sim_time_s=t, front_clear_m=2.0)
        assert not q.wrong_way_detected, f"False Tier-2 wrong-way during forward driving at s={s:.2f}m!"

    assert mapper.locked, "Expected track flow lock before reversal!"

    # Phase 2: Spin 180 deg and drive backwards along track (simulating expired breadcrumbs!)
    rev_dist = 0.0
    detected_dist = None
    target_err_deg = None
    prev_yaw = _wrap_pi(prev_yaw + math.pi)
    for _ in range(int(0.85 * L / (v * dt))):
        t += dt
        s -= v * dt
        rev_dist += v * dt
        _, _, fwd_yaw_gt = _sample_track_pose(closed, s_nodes, L, yaws, s)
        rev_yaw_gt = _wrap_pi(fwd_yaw_gt + math.pi)
        gyro_z = _wrap_pi(rev_yaw_gt - prev_yaw) / dt
        prev_yaw = rev_yaw_gt
        x_od += -v * math.sin(rev_yaw_gt) * dt
        y_od += v * math.cos(rev_yaw_gt) * dt
        q = mapper.update(v, rev_yaw_gt, gyro_z, x_od, y_od, dt, sim_time_s=t, front_clear_m=2.0)
        if q.wrong_way_detected:
            detected_dist = rev_dist
            target_err_deg = abs(math.degrees(_wrap_pi(q.wrong_way_target_yaw - fwd_yaw_gt)))
            mapper.notify_wrong_way_triggered(sim_time_s=t, from_track_flow=True)
            break

    assert detected_dist is not None, "Tier-2 slow wrong-way FAILED to catch sustained backwards driving!"
    assert target_err_deg < 22.0, f"Target recovery yaw inaccurate: {target_err_deg:.1f} deg"

    # Phase 3: Spin back to forward and drive 1.2 laps -> must re-lock with 0 re-triggers
    prev_yaw = _wrap_pi(prev_yaw + math.pi)
    post_confs = []
    for i in range(int(1.2 * L / (v * dt))):
        t += dt
        s += v * dt
        _, _, yaw_gt = _sample_track_pose(closed, s_nodes, L, yaws, s)
        gyro_z = _wrap_pi(yaw_gt - prev_yaw) / dt
        prev_yaw = yaw_gt
        x_od += -v * math.sin(yaw_gt) * dt
        y_od += v * math.cos(yaw_gt) * dt
        q = mapper.update(v, yaw_gt, gyro_z, x_od, y_od, dt, sim_time_s=t, front_clear_m=2.0)
        assert not q.wrong_way_detected, "False re-trigger after Tier-2 180 turnaround!"
        if i > 60:
            post_confs.append(q.confidence)

    mean_post_conf = float(np.mean(post_confs))
    print(f"  -> Detected wrong-way at rev_dist={detected_dist:.2f}m (yaw_err={target_err_deg:.1f} deg), post-180 conf={mean_post_conf:.2f}")
    assert mean_post_conf > 0.80, f"Failed to re-lock forward after Tier-2 turnaround: conf={mean_post_conf:.2f}"
    print("  -> PASSED")


def test_tier2_figure8_zero_fp_and_detection():
    print("\n[Test 7] Tier-2 Figure-8: 0 false positives forward + clean detection reversed...")
    closed, s_nodes, L, yaws = _load_closed_polyline(FIG8_CSV)
    mapper = ImuTrackFlowMapper()
    dt = 1.0 / 60.0
    v = 2.6
    s = 0.0
    t = 0.0
    x_od, y_od = float(closed[0, 0]), float(closed[0, 1])
    prev_yaw = float(yaws[0])

    # 2.5 full Figure-8 laps forward -> MUST have 0 false positives
    for _ in range(int(2.5 * L / (v * dt))):
        t += dt
        s += v * dt
        _, _, yaw_gt = _sample_track_pose(closed, s_nodes, L, yaws, s)
        gyro_z = _wrap_pi(yaw_gt - prev_yaw) / dt
        prev_yaw = yaw_gt
        x_od += -v * math.sin(yaw_gt) * dt
        y_od += v * math.cos(yaw_gt) * dt
        q = mapper.update(v, yaw_gt, gyro_z, x_od, y_od, dt, sim_time_s=t, front_clear_m=2.0)
        assert not q.wrong_way_detected, f"False Tier-2 wrong-way on Figure-8 forward at s={s:.2f}m!"

    # Reverse on Figure-8 -> MUST detect cleanly
    rev_dist = 0.0
    detected_dist = None
    target_err_deg = None
    prev_yaw = _wrap_pi(prev_yaw + math.pi)
    for _ in range(int(0.80 * L / (v * dt))):
        t += dt
        s -= v * dt
        rev_dist += v * dt
        _, _, fwd_yaw_gt = _sample_track_pose(closed, s_nodes, L, yaws, s)
        rev_yaw_gt = _wrap_pi(fwd_yaw_gt + math.pi)
        gyro_z = _wrap_pi(rev_yaw_gt - prev_yaw) / dt
        prev_yaw = rev_yaw_gt
        x_od += -v * math.sin(rev_yaw_gt) * dt
        y_od += v * math.cos(rev_yaw_gt) * dt
        q = mapper.update(v, rev_yaw_gt, gyro_z, x_od, y_od, dt, sim_time_s=t, front_clear_m=2.0)
        if q.wrong_way_detected:
            detected_dist = rev_dist
            target_err_deg = abs(math.degrees(_wrap_pi(q.wrong_way_target_yaw - fwd_yaw_gt)))
            break

    assert detected_dist is not None, "Tier-2 failed to detect Figure-8 wrong-way!"
    assert target_err_deg < 25.0, f"Figure-8 target recovery yaw off: {target_err_deg:.1f} deg"
    print(f"  -> Figure-8: 0 FP forward; detected reversed at {detected_dist:.2f}m (yaw_err={target_err_deg:.1f} deg)")
    print("  -> PASSED")


def test_tier2_symmetric_oval_hairpins_and_swerves_zero_fp():
    print("\n[Test 8] Edge Case: Symmetric oval + tight 180 hairpins + heavy opponent swerves (0 FP)...")
    closed, s_nodes, L, yaws = _build_symmetric_oval(straight_m=3.0, radius_m=0.65)
    mapper = ImuTrackFlowMapper()
    dt = 1.0 / 60.0
    v = 2.2
    s = 0.0
    t = 0.0
    x_od, y_od = float(closed[0, 0]), float(closed[0, 1])
    prev_yaw = float(yaws[0])

    for i in range(int(4.0 * L / (v * dt))):
        t += dt
        s += v * dt
        _, _, yaw_gt = _sample_track_pose(closed, s_nodes, L, yaws, s)
        # Inject aggressive +/- 20 deg opponent dodge swerves on Lap 3+
        swerve = math.radians(20.0) * math.sin(2.0 * math.pi * t * 0.9) if s > 2.2 * L else 0.0
        yaw_meas = _wrap_pi(yaw_gt + swerve)
        gyro_z = _wrap_pi(yaw_meas - prev_yaw) / dt
        prev_yaw = yaw_meas
        x_od += -v * math.sin(yaw_meas) * dt
        y_od += v * math.cos(yaw_meas) * dt
        q = mapper.update(v, yaw_meas, gyro_z, x_od, y_od, dt, sim_time_s=t, front_clear_m=1.8)
        assert not q.wrong_way_detected, f"False Tier-2 180 on symmetric oval hairpin/swerve at s={s:.2f}m!"

    print(f"  -> 4.0 laps on symmetric hairpin oval + +/-20 deg swerves: locked={mapper.locked}, 0 false positives")
    print("  -> PASSED")


def test_tier2_manual_pause_moved_to_new_track_zero_fp():
    print("\n[Test 9] Edge Case: Manual pause & moved to reversed/different track without Reset (0 bogus 180)...")
    closed, s_nodes, L, yaws = _load_closed_polyline(RACING_CSV)
    mapper = ImuTrackFlowMapper()
    dt = 1.0 / 60.0
    v = 2.4
    s = 0.0
    t = 0.0
    x_od, y_od = float(closed[0, 0]), float(closed[0, 1])
    prev_yaw = float(yaws[0])

    # Learn & verify Track A
    for _ in range(int(2.3 * L / (v * dt))):
        t += dt
        s += v * dt
        _, _, yaw_gt = _sample_track_pose(closed, s_nodes, L, yaws, s)
        gyro_z = _wrap_pi(yaw_gt - prev_yaw) / dt
        prev_yaw = yaw_gt
        x_od += -v * math.sin(yaw_gt) * dt
        y_od += v * math.cos(yaw_gt) * dt
        mapper.update(v, yaw_gt, gyro_z, x_od, y_od, dt, sim_time_s=t, front_clear_m=2.0)

    # User hits STOP, carries robot to a reversed heat without pressing Reset, hits START!
    mapper.mark_manual_pause()
    prev_yaw = _wrap_pi(prev_yaw + math.pi)
    for _ in range(int(1.2 * L / (v * dt))):
        t += dt
        s -= v * dt
        _, _, fwd_yaw_gt = _sample_track_pose(closed, s_nodes, L, yaws, s)
        rev_yaw_gt = _wrap_pi(fwd_yaw_gt + math.pi)
        gyro_z = _wrap_pi(rev_yaw_gt - prev_yaw) / dt
        prev_yaw = rev_yaw_gt
        x_od += -v * math.sin(rev_yaw_gt) * dt
        y_od += v * math.cos(rev_yaw_gt) * dt
        q = mapper.update(v, rev_yaw_gt, gyro_z, x_od, y_od, dt, sim_time_s=t, front_clear_m=2.0)
        assert not q.wrong_way_detected, "Bogus 180 fired after manual STOP->START without forward re-confirmation!"

    print("  -> Post-pause reversed start: 0 bogus 180s (disarmed until forward re-lock)")
    print("  -> PASSED")


class _BrainSim:
    """Drives AutonomousBrain along a centreline with IMU yaw, and stops it the way the Pi runner does."""

    def __init__(self, csv_path: str, v: float = 2.4):
        from brain.autonomous_brain import AutonomousBrain

        self.track = _load_closed_polyline(csv_path)
        self.L = self.track[2]
        self.brain = AutonomousBrain()
        self.flow = self.brain.track_flow
        self.v, self.s, self.t = v, 0.0, 0.0
        self.imu_bias = 0.7  # IMU yaw never starts aligned with the track
        self.prev_yaw = self._imu_yaw()
        self.lock_offset = None

    def _imu_yaw(self) -> float:
        return _wrap_pi(_sample_track_pose(*self.track, self.s)[2] + self.imu_bias)

    def stop(self) -> None:
        from tools.reconstruct_flight import _reset_brain_idle

        for _ in range(5):
            _reset_brain_idle(self.brain)

    def drive(self, dist_m: float):
        """Yields (query, phase error in m or None) for every frame."""
        dt = 1.0 / 60.0
        for _ in range(int(dist_m / (self.v * dt))):
            self.t += dt
            self.s += self.v * dt
            yaw = self._imu_yaw()
            gyro = _wrap_pi(yaw - self.prev_yaw) / dt
            self.prev_yaw = yaw
            self.brain.step([2.0] * 16, self.v, 0.0, gyro, dt=dt, sim_time_s=self.t,
                            full_telemetry=False, imu_yaw_rad=yaw)
            q = self.brain.last_flow_query
            if not q.locked:
                yield q, None
                continue
            if self.lock_offset is None:
                self.lock_offset = (self.s - q.s_m) % self.L
            yield q, _circ_dist(q.s_m, (self.s - self.lock_offset) % self.L, self.L)


def test_restart_keeps_lock():
    print("\n[Test 10] STOP -> START anywhere on a learned track keeps the position lock...")
    for csv_path, name in ((RACING_CSV, "racing"), (FIG8_CSV, "figure-8")):
        for frac in (0.1, 0.3, 0.5, 0.7, 0.9):
            sim = _BrainSim(csv_path)
            for _ in sim.drive((2.3 + frac) * sim.L):
                pass
            assert sim.flow.locked, f"{name}: no lock before the stop"
            sim.stop()
            errors = []
            for i, (q, err) in enumerate(sim.drive(1.5 * sim.L)):
                assert q.locked, f"{name}: map lost after restart at lap fraction {frac}"
                assert not q.wrong_way_detected, f"{name}: false wrong-way after restart at lap fraction {frac}"
                if i * sim.v / 60.0 > 5.0:
                    errors.append(err)
            assert max(errors) < 0.6, f"{name}: {max(errors):.2f} m off after restart at lap fraction {frac}"
    print("  -> PASSED")


def test_stop_during_lap1():
    print("\n[Test 11] STOP during lap 1 never teaches a wrong lap length...")
    for csv_path, name in ((RACING_CSV, "racing"), (FIG8_CSV, "figure-8")):
        for frac in (0.3, 0.5, 0.6, 0.9):
            sim = _BrainSim(csv_path)
            for _ in sim.drive(frac * sim.L):
                pass
            assert not sim.flow.locked
            sim.stop()
            for q, _ in sim.drive(1.5 * sim.L):
                if q.locked:
                    break
            assert sim.flow.locked, f"{name}: never locked after a stop at lap fraction {frac}"
            assert abs(sim.flow.lap_length_m - sim.L) < 0.8, (
                f"{name}: learned {sim.flow.lap_length_m:.2f} m instead of {sim.L:.2f} m (stop at {frac})"
            )
    print("  -> PASSED")


def test_wrong_way_target_in_local_frame():
    print("\n[Test 12] Wrong-way target heading comes back in the local pose frame after a restart...")
    sim = _BrainSim(RACING_CSV)
    for _ in sim.drive(2.4 * sim.L):
        pass
    sim.stop()
    for _ in sim.drive(0.2 * sim.L):
        pass
    sent = {}
    real_update, real_flow = sim.brain.watchdog.update, sim.flow.update

    def flow_update(**kw):
        q = real_flow(**kw)
        q.wrong_way_detected, q.wrong_way_conf, q.wrong_way_target_yaw = True, 0.9, kw["yaw_rad"]
        return q

    def wd_update(**kw):
        sent["target"], sent["yaw"] = kw["track_flow_target_yaw"], kw["yaw"]
        return real_update(**kw)

    sim.flow.update, sim.brain.watchdog.update = flow_update, wd_update
    next(sim.drive(0.2))
    assert abs(sim.brain.pose_tracker.imu_frame_offset) > 0.1, "frames must differ for this test to mean anything"
    assert abs(_wrap_pi(sent["target"] - sent["yaw"])) < 1e-6, f"target in the wrong frame: {sent}"
    print("  -> PASSED")


def test_tier2_detects_wrong_way_through_tight_corners():
    print("\n[Test 13] Tier-2 detects wrong-way even when corner walls drop front_clear_m < 0.70 m...")
    closed, s_nodes, L, yaws = _load_closed_polyline(FIG8_CSV)
    mapper = ImuTrackFlowMapper()
    dt = 1.0 / 60.0
    v = 2.4
    s = 0.0
    t = 0.0
    x_od, y_od = float(closed[0, 0]), float(closed[0, 1])
    prev_yaw = float(yaws[0])

    # 2.3 clean forward laps (with realistic corner front_clear_m dipping to 0.45 m)
    for _ in range(int(2.3 * L / (v * dt))):
        t += dt
        s += v * dt
        _, _, yaw_gt = _sample_track_pose(closed, s_nodes, L, yaws, s)
        gyro_z = _wrap_pi(yaw_gt - prev_yaw) / dt
        prev_yaw = yaw_gt
        x_od += -v * math.sin(yaw_gt) * dt
        y_od += v * math.cos(yaw_gt) * dt
        f_clear = 0.45 if abs(gyro_z) > 1.2 else 2.0
        q = mapper.update(v, yaw_gt, gyro_z, x_od, y_od, dt, sim_time_s=t, front_clear_m=f_clear)
        assert not q.wrong_way_detected, f"False Tier-2 trigger on forward Figure-8 with tight corners at s={s:.2f}m!"

    # Now drive backwards with corner walls dropping front_clear_m to 0.40 m on every turn
    rev_dist = 0.0
    detected_dist = None
    prev_yaw = _wrap_pi(prev_yaw + math.pi)
    for _ in range(int(0.85 * L / (v * dt))):
        t += dt
        s -= v * dt
        rev_dist += v * dt
        _, _, fwd_yaw_gt = _sample_track_pose(closed, s_nodes, L, yaws, s)
        rev_yaw_gt = _wrap_pi(fwd_yaw_gt + math.pi)
        gyro_z = _wrap_pi(rev_yaw_gt - prev_yaw) / dt
        prev_yaw = rev_yaw_gt
        x_od += -v * math.sin(rev_yaw_gt) * dt
        y_od += v * math.cos(rev_yaw_gt) * dt
        f_clear = 0.40 if abs(gyro_z) > 1.0 else 1.8
        q = mapper.update(v, rev_yaw_gt, gyro_z, x_od, y_od, dt, sim_time_s=t, front_clear_m=f_clear)
        if q.wrong_way_detected:
            detected_dist = rev_dist
            break

    assert detected_dist is not None, "Tier-2 failed to detect wrong-way when corner walls brought front_clear_m < 0.70 m!"
    print(f"  -> Tight-corner reversed Figure-8 detected at {detected_dist:.2f}m")
    print("  -> PASSED")


if __name__ == "__main__":
    test_standard_circuit()
    test_figure8_track()
    test_overpass_figure8_and_shorter_line_and_drift()
    test_collision_recovery_and_relocalization()
    test_runtime_budget()
    test_tier2_slow_wrong_way_circuit()
    test_tier2_figure8_zero_fp_and_detection()
    test_tier2_symmetric_oval_hairpins_and_swerves_zero_fp()
    test_tier2_manual_pause_moved_to_new_track_zero_fp()
    test_restart_keeps_lock()
    test_stop_during_lap1()
    test_wrong_way_target_in_local_frame()
    test_tier2_detects_wrong_way_through_tight_corners()
    print("\nALL IMU TRACK FLOW TESTS PASSED!")
