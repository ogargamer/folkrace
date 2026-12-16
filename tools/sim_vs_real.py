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

T_COL, V_TRUE_COL, V_CMD_COL, STEER_COL, YAW_RATE_COL, ON_LINE_COL = 0, 5, 7, 8, 9, 12  # columns of a trace, see run_webots_known_track_tests.py
HYSTERESIS_DEG = 5.0


def _xcorr_lag_ms(a: np.ndarray, b: np.ndarray, fs: float, max_s: float = 0.4) -> float:
    win = max(3, int(round(fs)))
    hp = lambda x: x - np.convolve(x, np.ones(win) / win, "same")
    ah, bh = hp(a), hp(b)
    if np.std(ah) < 1e-9 or np.std(bh) < 1e-9:
        return 0.0
    lags = [(k, float(np.corrcoef(ah[:len(ah) - k], bh[k:])[0, 1])) for k in range(int(max_s * fs))]
    return 1000.0 * max(lags, key=lambda p: p[1])[0] / fs


def stats(t: np.ndarray, steer_deg: np.ndarray, gyro: np.ndarray,
          v_cmd: np.ndarray = None, v_real: np.ndarray = None) -> dict:
    fs = 1.0 / float(np.median(np.diff(t)))
    flips, last = 0, 0
    for v in steer_deg:
        if last <= 0 and v > HYSTERESIS_DEG:
            flips, last = flips + 1, 1
        elif last >= 0 and v < -HYSTERESIS_DEG:
            flips, last = flips + 1, -1
    spec = np.abs(np.fft.rfft(steer_deg - steer_deg.mean())) ** 2
    freq = np.fft.rfftfreq(len(steer_deg), 1.0 / fs)
    band = (freq > 0.3) & (freq < 10.0)
    wob_pct = float(100.0 * np.sum(spec[(freq >= 1.5) & (freq < 6.0)]) / (np.sum(spec) + 1e-12))
    v_lag = _xcorr_lag_ms(v_cmd, v_real, fs) if (v_cmd is not None and v_real is not None) else 0.0
    v_mean = float(np.mean(v_real)) if v_real is not None else 0.0
    return {"lag_ms": _xcorr_lag_ms(steer_deg, gyro, fs), "reversals_s": flips * fs / len(steer_deg),
            "rate_deg_s": float(np.abs(np.diff(steer_deg)).mean() * fs), "peak_hz": float(freq[np.argmax(spec * band)]),
            "wob_pct": wob_pct, "v_lag_ms": v_lag, "v_mean": v_mean, "frames": len(steer_deg)}


def _unwrap_us_to_s(ts_us: np.ndarray) -> np.ndarray:
    """Unwraps uint32 ESP32 microsecond timestamps into monotonic seconds starting at 0."""
    if len(ts_us) == 0:
        return np.zeros(0, dtype=np.float64)
    u = ts_us.astype(np.int64) & 0xFFFFFFFF
    diffs = (np.diff(u) & 0xFFFFFFFF).astype(np.float64) * 1e-6
    return np.concatenate(([0.0], np.cumsum(diffs)))


def real_stats(path: str) -> dict:
    if not path.endswith(".db"):
        from ai_debug_suite import resolve_db_path as resolve_db  # reconstructs a .flog into data/recordings once
        path = str(resolve_db(path))
    con = sqlite3.connect(path)
    try:
        has_400 = con.execute(
            "SELECT 1 FROM sqlite_master WHERE type='table' AND name='mcu_400hz' LIMIT 1"
        ).fetchone()
        if has_400:
            rows400 = con.execute(
                "SELECT m.mcu_ts_us, m.driver_steer_deg, m.gyro_z, m.v_cmd, m.v_est "
                "FROM mcu_400hz m JOIN frames f ON f.frame_id = m.frame_id "
                "WHERE f.is_driving=1 AND f.mode LIKE '%KNOWN_LINE%' ORDER BY m.sample_id"
            ).fetchall()
            if len(rows400) >= 200:
                arr = np.array(rows400, dtype=np.float64)
                t_s = _unwrap_us_to_s(arr[:, 0])
                out = stats(t_s, arr[:, 1], arr[:, 2], arr[:, 3], arr[:, 4])
                out["source"] = "mcu_400hz"
                return out
        rows = np.array(con.execute("SELECT timestamp, steer_cmd_deg, gyro_z, v_cmd, v_real FROM frames "
                                    "WHERE is_driving=1 AND mode LIKE '%KNOWN_LINE%' ORDER BY frame_id").fetchall(), float)
        out = stats(rows[:, 0], rows[:, 1], rows[:, 2], rows[:, 3], rows[:, 4])
        out["source"] = "frames_60hz"
        return out
    finally:
        con.close()


def sim_stats(folder: str) -> list:
    out = []
    for f in sorted(glob.glob(os.path.join(folder, "*.npy"))):
        tr = np.load(f)
        tr = tr[tr[:, T_COL] > tr[0, T_COL] + 2.0]  # the start is not part of the comparison
        steer = np.degrees(tr[:, STEER_COL]) if np.abs(tr[:, STEER_COL]).max() < 1.5 else tr[:, STEER_COL]
        out.append(stats(tr[:, T_COL], steer, tr[:, YAW_RATE_COL], tr[:, V_CMD_COL], tr[:, V_TRUE_COL]))
    return out


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--real", required=True)
    ap.add_argument("--sim", required=True)
    args = ap.parse_args()
    real = real_stats(args.real)
    real_label = "real400" if real.get("source") == "mcu_400hz" else "real"
    rows = [(real_label, real)] + [(f"sim {i}", s) for i, s in enumerate(sim_stats(args.sim))]
    print(f"{'':8}{'frames':>8}{'lag ms':>8}{'reversals/s':>13}{'rate deg/s':>12}{'peak Hz':>9}{'wob%':>7}{'vLag ms':>9}{'vMean':>7}")
    for name, s in rows:
        print(f"{name:8}{s['frames']:8d}{s['lag_ms']:8.0f}{s['reversals_s']:13.2f}{s['rate_deg_s']:12.0f}{s['peak_hz']:9.2f}{s['wob_pct']:7.1f}{s['v_lag_ms']:9.0f}{s['v_mean']:7.2f}")


if __name__ == "__main__":
    main()
