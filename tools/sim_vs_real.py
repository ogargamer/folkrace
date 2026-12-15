#!/usr/bin/env python3
"""
How far is the Webots simulation from the real car? Compares the steering of a real flight log with Webots traces.

  python tools/sim_vs_real.py --real session_20261215_170749.flog --sim scratch/known_track_runs

--sim is the trace folder of tools/run_webots_known_track_tests.py (--traces). --real is a .flog or .db the
ai_debug_suite can open. Only the frames where the car followed the known line are compared. Both sides print:

  lag        steering command -> gyro yaw rate (ms)
  reversals  steering command crossing +-5 deg, per second
  rate       mean |change| of the steering command (deg/s)
  peak       strongest steering frequency between 0.3 and 10 Hz

A sim that matches the car gives the same numbers for the same gains. Run the real log and the sim with the
gains the car had in that log (--set in the runner), not today's.
"""
import argparse
import glob
import os
import sqlite3
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools"))

T_COL, STEER_COL, YAW_RATE_COL, ON_LINE_COL = 0, 8, 9, 12  # columns of a trace, see run_webots_known_track_tests.py
HYSTERESIS_DEG = 5.0


def stats(t: np.ndarray, steer_deg: np.ndarray, gyro: np.ndarray) -> dict:
    fs = 1.0 / float(np.median(np.diff(t)))
    flips, last = 0, 0
    for v in steer_deg:
        if last <= 0 and v > HYSTERESIS_DEG:
            flips, last = flips + 1, 1
        elif last >= 0 and v < -HYSTERESIS_DEG:
            flips, last = flips + 1, -1
    win = max(3, int(round(fs)))
    hp = lambda x: x - np.convolve(x, np.ones(win) / win, "same")
    a, b = hp(steer_deg), hp(gyro)
    lags = [(k, np.corrcoef(a[:len(a) - k], b[k:])[0, 1]) for k in range(int(0.4 * fs))]
    lag = max(lags, key=lambda p: p[1])[0]
    spec = np.abs(np.fft.rfft(steer_deg - steer_deg.mean())) ** 2
    freq = np.fft.rfftfreq(len(steer_deg), 1.0 / fs)
    band = (freq > 0.3) & (freq < 10.0)
    return {"lag_ms": 1000.0 * lag / fs, "reversals_s": flips * fs / len(steer_deg),
            "rate_deg_s": float(np.abs(np.diff(steer_deg)).mean() * fs), "peak_hz": float(freq[np.argmax(spec * band)]),
            "frames": len(steer_deg)}


def real_stats(path: str) -> dict:
    if not path.endswith(".db"):
        from ai_debug_suite import resolve_db_path as resolve_db  # reconstructs a .flog into data/recordings once
        path = str(resolve_db(path))
    con = sqlite3.connect(path)
    rows = np.array(con.execute("SELECT timestamp, steer_cmd_deg, gyro_z FROM frames "
                                "WHERE is_driving=1 AND mode LIKE '%KNOWN_LINE%' ORDER BY frame_id").fetchall(), float)
    return stats(rows[:, 0], rows[:, 1], rows[:, 2])


def sim_stats(folder: str) -> list:
    out = []
    for f in sorted(glob.glob(os.path.join(folder, "*.npy"))):
        tr = np.load(f)
        tr = tr[tr[:, T_COL] > tr[0, T_COL] + 2.0]  # the start is not part of the comparison
        steer = np.degrees(tr[:, STEER_COL]) if np.abs(tr[:, STEER_COL]).max() < 1.5 else tr[:, STEER_COL]
        out.append(stats(tr[:, T_COL], steer, tr[:, YAW_RATE_COL]))
    return out


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--real", required=True)
    ap.add_argument("--sim", required=True)
    args = ap.parse_args()
    rows = [("real", real_stats(args.real))] + [(f"sim {i}", s) for i, s in enumerate(sim_stats(args.sim))]
    print(f"{'':8}{'frames':>8}{'lag ms':>8}{'reversals/s':>13}{'rate deg/s':>12}{'peak Hz':>9}")
    for name, s in rows:
        print(f"{name:8}{s['frames']:8d}{s['lag_ms']:8.0f}{s['reversals_s']:13.2f}{s['rate_deg_s']:12.0f}{s['peak_hz']:9.2f}")


if __name__ == "__main__":
    main()
