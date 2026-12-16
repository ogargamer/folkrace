#!/usr/bin/env python3
"""
Computes the known map of a track on the PC: its walls, pillars, start place and the fastest line round it.

The line is searched as a sideways shift for every place along the lap. Each place only knows its own piece of track,
so a lap that crosses itself on a bridge needs no special case. What is made small is the lap
time itself, from a speed profile with the grip circle, the motor and brake limits, the slope and the speed limits on
the bridge. A pillar is passed on whichever side is faster; a side with no room for the car is not tried. The searches
for the different side choices run in parallel.

Writes 5_webots/optimization/ga_planner_optimizer/data/<world name>_map.json (read by brain/known_track.py) and,
with --picture, a picture of the line on the track.

  python tools/make_track_map.py 5_webots/simulation/my_project/worlds/track_real_logs.wbt --picture scratch/line.png
"""

import argparse
import itertools
import json
import math
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from typing import Any, Dict, List, Optional, Tuple

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.ndimage import gaussian_filter1d
from scipy.optimize import minimize

try:
    from numba import njit
    jit = njit(cache=True)
except ImportError:  # only slower, many times
    def jit(f):
        return f

for v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS"):  # for the worker processes: there are enough of them
    os.environ.setdefault(v, "1")

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for p in (REPO_ROOT, os.path.join(REPO_ROOT, "tools")):
    if p not in sys.path:
        sys.path.insert(0, p)

from brain import planner_config as cfg  # noqa: E402
from import_track import DATA_DIR, Circle, lap_walls, obstacles, own_robot  # noqa: E402

STEP_M = 0.05             # places along the lap
CONTROL_M = 0.30          # distance between the free points of the line
SLOPE_MIN = 0.04          # rise per metre from which a place counts as incline
ALL_SIDES_UP_TO = 4       # pillars with two usable sides: up to here every combination, above one change at a time
G = 9.81


@jit
def speed_limits(v: np.ndarray, k: np.ndarray, ds: np.ndarray, g_slope: np.ndarray,
                 lat_accel: float, brake: float, accel: float) -> None:
    """Lowers the speeds [line, point] to what braking and accelerating allow, twice round the lap."""
    n = v.shape[1]
    for b in range(v.shape[0]):
        for i in range(2 * n - 1, -1, -1):
            i %= n
            j = (i + 1) % n
            side = min(1.0, v[b, j] ** 2 * k[b, j] / lat_accel)
            dec = max(0.3, brake * math.sqrt(1.0 - side ** 2) + g_slope[i])
            v[b, i] = min(v[b, i], math.sqrt(v[b, j] ** 2 + 2.0 * dec * ds[b, i]))
        for i in range(2 * n):
            i %= n
            j = (i - 1) % n
            side = min(1.0, v[b, j] ** 2 * k[b, j] / lat_accel)
            acc = max(0.3, accel * math.sqrt(1.0 - side ** 2) - g_slope[j])
            v[b, i] = min(v[b, i], math.sqrt(v[b, j] ** 2 + 2.0 * acc * ds[b, j]))


@jit
def line_path(ref: np.ndarray, normal: np.ndarray, off: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """LineSolver.path(): points, length of each piece and curvature of lines given by their shifts [line, point]."""
    m, n = off.shape
    p, ds, kappa = np.empty((m, n, 2)), np.empty((m, n)), np.empty((m, n))
    for b in range(m):
        for i in range(n):
            p[b, i, 0] = ref[i, 0] + off[b, i] * normal[i, 0]
            p[b, i, 1] = ref[i, 1] + off[b, i] * normal[i, 1]
        for i in range(n):
            j = (i + 1) % n
            ds[b, i] = math.hypot(p[b, j, 0] - p[b, i, 0], p[b, j, 1] - p[b, i, 1])
        for i in range(n):
            h, j = (i - 1) % n, (i + 1) % n
            bx, by = p[b, i, 0] - p[b, h, 0], p[b, i, 1] - p[b, h, 1]
            fx, fy = p[b, j, 0] - p[b, i, 0], p[b, j, 1] - p[b, i, 1]
            kappa[b, i] = math.atan2(bx * fy - by * fx, bx * fx + by * fy) / (0.5 * (ds[b, i] + ds[b, h]))
    return p, ds, kappa


def lap_geometry(text: str) -> Dict[str, np.ndarray]:
    """Middle of the track and both walls, one row every STEP_M, in driving order."""
    left, right = lap_walls(text)
    mid = 0.5 * (left + right)
    seg = np.hypot(*np.diff(np.vstack([mid, mid[:1]]), axis=0)[:, :2].T)
    keep = seg > 1e-6
    left, right, mid, seg = left[keep], right[keep], mid[keep], seg[keep]
    s = np.r_[0.0, np.cumsum(seg)]
    n = int(round(s[-1] / STEP_M))
    at = np.linspace(0.0, s[-1], n, endpoint=False)

    def sample(a: np.ndarray) -> np.ndarray:
        a = np.vstack([a, a[:1]])
        return np.column_stack([np.interp(at, s, a[:, k]) for k in range(a.shape[1])])

    rise = mid[:, 2:] - mid[:, 2].min()
    return {"s": at, "lap": s[-1], "mid": sample(mid[:, :2]), "left": sample(left[:, :2]), "right": sample(right[:, :2]),
            "rise": sample(rise)[:, 0]}


class LineSolver:
    """Fastest closed line. All lines of a batch are computed together: the search needs many at once.

    A line is a sideways shift from a smooth reference line. The middle of the track is no good for that: it is made of
    straights and arcs, and the jumps in its curvature would end up in every line. So the reference starts as the rounded
    middle and is replaced by the best line found, a few times.
    """

    def __init__(self, geo: Dict[str, Any], pillars: List[Tuple[float, float, float]], a: argparse.Namespace):
        self.a, self.geo, self.pillars = a, geo, pillars
        self.half = 0.5 * np.hypot(*(geo["left"] - geo["right"]).T)
        # What the car meets along the middle of the track: slope and speed limit
        step = geo["lap"] / len(geo["s"])
        self.lap_slope = (np.roll(geo["rise"], -1) - np.roll(geo["rise"], 1)) / (2.0 * step)
        steep_up = self.lap_slope > SLOPE_MIN
        steep_dn = self.lap_slope < -SLOPE_MIN
        self.lap_vmax = np.where(steep_up, min(a.v_max, cfg.RAMP_SPEED_LIMIT_MPS), a.v_max)
        # Keep descent capped at min(ramp, bridge) so the line never accelerates downhill past the crest limit
        self.lap_vmax[steep_dn] = min(a.v_max, cfg.RAMP_SPEED_LIMIT_MPS, cfg.BRIDGE_SPEED_LIMIT_MPS)
        top = geo["rise"].max()
        self.lap_vmax[~steep_up & ~steep_dn & (geo["rise"] > max(0.05, 0.8 * top))] = min(a.v_max, cfg.BRIDGE_SPEED_LIMIT_MPS)
        self.set_reference(gaussian_filter1d(geo["mid"], 0.22 / STEP_M, axis=0, mode="wrap"))

    def set_reference(self, line: np.ndarray) -> None:
        closed = np.vstack([line, line[:1]])
        d = np.r_[0.0, np.cumsum(np.hypot(*np.diff(closed, axis=0).T))]
        spline = CubicSpline(d, closed, bc_type="periodic")
        self.n = int(round(d[-1] / STEP_M))
        at = np.linspace(0.0, d[-1], self.n, endpoint=False)
        self.ref, along = spline(at), spline(at, 1)
        along /= np.hypot(*along.T)[:, None]
        self.normal = np.column_stack([-along[:, 1], along[:, 0]])  # to the left
        self.m = int(round(d[-1] / CONTROL_M))
        knots = np.linspace(0.0, d[-1], self.m + 1)
        self.basis = np.column_stack([CubicSpline(knots, np.r_[e, e[0]], bc_type="periodic")(at) for e in np.eye(self.m)])
        # Nearest place of the lap for every point, found step by step so that it never changes level at the bridge
        lap_n = len(self.geo["s"])
        self.place = np.zeros(self.n, dtype=int)
        i = int(np.argmin(np.hypot(*(self.geo["mid"] - self.ref[0]).T)))
        for k in range(self.n):
            near = np.arange(i - 4, i + 10) % lap_n
            i = int(near[np.argmin(np.hypot(*(self.geo["mid"][near] - self.ref[k]).T))])
            self.place[k] = i
        self.slope, self.vmax = self.lap_slope[self.place], self.lap_vmax[self.place]
        near = (self.place[:, None] + np.arange(-9, 10)) % lap_n
        self.walls = np.concatenate([self.geo["left"][near], self.geo["right"][near]], axis=1)  # [point, wall point, xy]
        self.set_room()

    def set_room(self) -> None:
        """How far each point may be shifted right (lo) and left (hi): to the wall along the normal, less the gap.
        The search goes by these alone. Measuring the distance to the walls for every line costs far more, and does not
        tell a line that has gone through a wall; it is only used to check the result."""
        a, b = self.walls[:, :-1], self.walls[:, 1:]
        same = np.ones(a.shape[1], dtype=bool)
        same[a.shape[1] // 2] = False  # the piece that would join the left wall to the right one
        a, b = a[:, same], b[:, same]
        edge, to = b - a, a - self.ref[:, None]
        n = self.normal[:, None]
        cross = n[..., 0] * edge[..., 1] - n[..., 1] * edge[..., 0]
        cross = np.where(np.abs(cross) < 1e-12, 1e-12, cross)
        t = (to[..., 0] * edge[..., 1] - to[..., 1] * edge[..., 0]) / cross  # along the normal
        u = (to[..., 0] * n[..., 1] - to[..., 1] * n[..., 0]) / cross  # along the wall piece
        hit = (u >= -1e-6) & (u <= 1 + 1e-6)
        half = self.half[self.place]
        left = np.where(hit & (t > 0), t, np.inf).min(1)
        right = np.where(hit & (t < 0), t, -np.inf).max(1)
        left, right = np.where(np.isfinite(left), left, half), np.where(np.isfinite(right), right, -half)
        self.hi, self.lo = left - self.a.wall_gap, right + self.a.wall_gap

    def path(self, off: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Points, length of each piece and curvature (+ = left) of lines given by their shifts [batch, point]."""
        return line_path(self.ref, self.normal, np.ascontiguousarray(off))

    def wall_distance(self, p: np.ndarray) -> np.ndarray:
        d = p[..., None, :] - self.walls
        return np.sqrt((d * d).sum(-1).min(-1))

    def speed(self, ds: np.ndarray, kappa: np.ndarray) -> np.ndarray:
        a = self.a
        k = np.abs(kappa)
        for shift in (1,):  # the car is longer than one step: the tightest place nearby counts
            k = np.maximum(k, np.maximum(np.roll(np.abs(kappa), shift, -1), np.roll(np.abs(kappa), -shift, -1)))
        v = np.minimum(self.vmax, np.sqrt(a.lat_accel / np.maximum(k, 1e-3)))
        g_slope = G * self.slope / np.sqrt(1.0 + self.slope ** 2)
        speed_limits(v, k, ds, g_slope, a.lat_accel, a.brake, a.accel)
        return v

    def lap_time(self, ds: np.ndarray, v: np.ndarray) -> np.ndarray:
        return (2.0 * ds / (v + np.roll(v, -1, -1))).sum(-1)

    def cost(self, ctrl: np.ndarray, sides: Tuple[float, ...]) -> np.ndarray:
        off = ctrl @ self.basis.T
        p, ds, kappa = self.path(off)
        t = self.lap_time(ds, self.speed(ds, kappa))
        return t + self.a.smooth * ((np.roll(kappa, -1, -1) - kappa) ** 2 / ds).sum(-1) + self.penalty(p, kappa, sides)

    def penalty(self, p: np.ndarray, kappa: np.ndarray, sides: Tuple[float, ...]) -> np.ndarray:
        """Too close to walls and pillars, or tighter than the car can turn."""
        off = ((p - self.ref) * self.normal).sum(-1)
        c = 400.0 * (np.maximum(0.0, off - self.hi) ** 2 + np.maximum(0.0, self.lo - off) ** 2).sum(-1)
        c = c + 0.5 * (np.maximum(0.0, np.abs(kappa) - 1.0 / self.a.min_radius) ** 2).mean(-1)
        for (x, y, r), side in zip(self.pillars, sides):
            i = int(np.argmin(np.hypot(*(self.geo["mid"] - (x, y)).T)))
            k = int(np.argmin(np.abs(self.place - i)))  # beside the pillar, on its own level
            near = np.arange(k - 12, k + 13) % self.n
            d = np.hypot(p[..., near, 0] - x, p[..., near, 1] - y)
            c = c + 400.0 * (np.maximum(0.0, r + self.a.pillar_gap - d) ** 2).sum(-1)
            left_of_it = (p[..., k, :] - (x, y)) @ self.normal[k]
            c = c + 400.0 * np.maximum(0.0, r + self.a.pillar_gap - side * left_of_it) ** 2
        return c

    def solve(self, sides: Tuple[float, ...]) -> float:
        """First a short line with gentle bends, then the search for the lap time itself."""
        for w in (0.1, 0.03):
            self.set_reference(self.path((self.basis @ self._smooth_line(sides, w))[None])[0][0])
        for k in range(self.a.renew):
            ctrl, cost = self._search(np.zeros(self.m), sides)
            self.set_reference(self.path((self.basis @ ctrl)[None])[0][0])
        return float(self.cost(np.zeros((1, self.m)), sides)[0])

    def _smooth_line(self, sides: Tuple[float, ...], bend_weight: float) -> np.ndarray:
        eps = 1e-4

        def value(c: np.ndarray) -> np.ndarray:
            off = c @ self.basis.T
            p, ds, kappa = self.path(off)
            return ds.sum(-1) + bend_weight * (kappa ** 2 * ds).sum(-1) + self.penalty(p, kappa, sides)

        def value_and_slope(c: np.ndarray) -> Tuple[float, np.ndarray]:
            f = value(np.vstack([c, c + eps * np.eye(self.m), c - eps * np.eye(self.m)]))
            return float(f[0]), (f[1:self.m + 1] - f[self.m + 1:]) / (2.0 * eps)

        return minimize(value_and_slope, np.zeros(self.m), jac=True, method="L-BFGS-B", options={"maxiter": 300}).x

    def _search(self, x: np.ndarray, sides: Tuple[float, ...]) -> Tuple[np.ndarray, float]:
        """CMA-ES. The lap time has kinks (grip, speed limits) on which a search by slope stops early."""
        n, lam = self.m, self.a.population
        rng = np.random.default_rng(0)
        mu = lam // 2
        w = np.log(mu + 0.5) - np.log(np.arange(1, mu + 1))
        w /= w.sum()
        mueff = 1.0 / (w ** 2).sum()
        cc, cs = (4 + mueff / n) / (n + 4 + 2 * mueff / n), (mueff + 2) / (n + mueff + 5)
        c1 = 2 / ((n + 1.3) ** 2 + mueff)
        cmu = min(1 - c1, 2 * (mueff - 2 + 1 / mueff) / ((n + 2) ** 2 + mueff))
        damp, chi = 1 + 2 * max(0.0, math.sqrt((mueff - 1) / (n + 1)) - 1) + cs, math.sqrt(n) * (1 - 1 / (4 * n))
        # Neighbouring points move together at first: single ones only make kinks
        gap = np.abs(np.arange(n)[:, None] - np.arange(n))
        cov = np.exp(-0.5 * (np.minimum(gap, n - gap) / 1.2) ** 2) + 1e-3 * np.eye(n)
        sigma, pc, ps = 0.03, np.zeros(n), np.zeros(n)
        best, best_f = x.copy(), float(self.cost(x[None], sides)[0])
        for _ in range(self.a.rounds):
            val, vec = np.linalg.eigh(0.5 * (cov + cov.T))
            root = np.sqrt(np.maximum(val, 1e-12))
            y = (rng.standard_normal((lam, n)) * root) @ vec.T
            f = self.cost(x + sigma * y, sides)
            order = np.argsort(f)
            if f[order[0]] < best_f:
                best, best_f = x + sigma * y[order[0]], float(f[order[0]])
            top = y[order[:mu]]
            step = w @ top
            x = x + sigma * step
            ps = (1 - cs) * ps + math.sqrt(cs * (2 - cs) * mueff) * (vec @ ((vec.T @ step) / root))
            pc = (1 - cc) * pc + math.sqrt(cc * (2 - cc) * mueff) * step
            cov = (1 - c1 - cmu) * cov + c1 * np.outer(pc, pc) + cmu * (top.T * w) @ top
            sigma *= math.exp(min(0.3, (cs / damp) * (np.linalg.norm(ps) / chi - 1)))
            if sigma * math.sqrt(cov.diagonal().max()) < 1e-4:
                break
        return best, best_f

    def outside(self, p: np.ndarray) -> int:
        """Points of a line that are not between the walls of their own part of the lap."""
        mid, lap_n = self.geo["mid"], len(self.geo["s"])
        near = (self.place[:, None] + np.arange(-12, 13)) % lap_n
        a, b = mid[near], mid[(near + 1) % lap_n]
        edge = b - a
        u = np.clip(((p[:, None] - a) * edge).sum(-1) / np.maximum((edge * edge).sum(-1), 1e-12), 0.0, 1.0)
        d = np.linalg.norm(a + u[..., None] * edge - p[:, None], axis=-1).min(1)
        return int((d > self.half[self.place]).sum())

    def result(self) -> Dict[str, Any]:
        """The reference line itself, with the speed for every point."""
        p, ds, kappa = self.path(np.zeros((1, self.n)))
        v = self.speed(ds, kappa)
        return {"xy": p[0], "ds": ds[0], "kappa": kappa[0], "v": v[0], "place": self.place.copy(),
                "wall": self.wall_distance(p)[0], "outside": self.outside(p[0]), "time": float(self.lap_time(ds, v)[0])}


def open_sides(geo: Dict[str, Any], obstacle: List[Circle], a: argparse.Namespace) -> List[float]:
    """Sides of an obstacle the car fits past, the roomier first. +1 = the line goes left of it."""
    mid = geo["mid"]
    room = {1.0: math.inf, -1.0: math.inf}
    for x, y, r in obstacle:
        i = int(np.argmin(np.hypot(*(mid - (x, y)).T)))
        along = mid[(i + 2) % len(mid)] - mid[i - 2]
        along = along / np.hypot(*along)
        off = along[0] * (y - mid[i, 1]) - along[1] * (x - mid[i, 0])  # obstacle left of the middle: positive
        half = 0.5 * np.hypot(*(geo["left"][i] - geo["right"][i]))
        room = {1.0: min(room[1.0], half - off - r), -1.0: min(room[-1.0], half + off - r)}
    order = sorted(room, key=room.get, reverse=True)
    return [side for side in order if room[side] >= a.pillar_gap + a.wall_gap] or order[:1]


def solve_sides(job: Tuple[Any, ...]) -> Tuple[float, Tuple[float, ...], Dict[str, Any]]:
    geo, pillars, a, sides = job
    solver = LineSolver(geo, list(itertools.chain(*pillars)), a)
    cost = solver.solve(tuple(side for obstacle, side in zip(pillars, sides) for _ in obstacle))
    return cost, sides, solver.result()


def best_line(geo: Dict[str, Any], pillars: List[List[Circle]], a: argparse.Namespace) -> Dict[str, Any]:
    choices = [open_sides(geo, p, a) for p in pillars]
    free = [k for k, c in enumerate(choices) if len(c) > 1]
    print(f"{len(pillars)} obstacles, {len(free)} with room on both sides")

    with ProcessPoolExecutor() as pool:
        def run(combos: List[Tuple[float, ...]]) -> List[Tuple[float, Tuple[float, ...], Dict[str, Any]]]:
            done = list(pool.map(solve_sides, [(geo, pillars, a, sides) for sides in combos]))
            for cost, sides, r in done:
                print(f"obstacles passed {['left' if s > 0 else 'right' for s in sides]}: lap {r['time']:.2f} s, "
                      f"cost {cost:.2f}, {r['ds'].sum():.1f} m")
            return done

        if len(free) <= ALL_SIDES_UP_TO:
            results = run(list(itertools.product(*choices)))
        else:  # pillars are mostly far apart: change one at a time, then all changes that helped together
            first = tuple(c[0] for c in choices)
            flipped = [first[:k] + (choices[k][1],) + first[k + 1:] for k in free]
            results = run([first] + flipped)
            better = [k for k, res in zip(free, results[1:]) if res[0] < results[0][0]]
            if len(better) > 1:
                results += run([tuple(choices[k][1] if k in better else first[k] for k in range(len(first)))])
    return min(results, key=lambda res: res[0])[2]


def rows(*columns: np.ndarray) -> List[List[float]]:
    return [[round(float(v), 4) for v in row] for row in np.column_stack(columns)]


def draw(path: str, geo: Dict[str, Any], line: Dict[str, Any], pillars: Any, start: Any, title: str) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(figsize=(9, 7.4))
    under = geo["rise"] < 0.02
    for side in ("left", "right"):
        w = np.vstack([geo[side], geo[side][:1]])
        up = np.r_[~under, ~under[:1]]
        ax.plot(*np.where(up[:, None], np.nan, w).T, color="0.35", lw=2)
        ax.plot(*np.where(up[:, None], w, np.nan).T, color="0.65", lw=2, ls="--")
    mid = np.vstack([geo["mid"], geo["mid"][:1]])
    ax.plot(*mid.T, color="0.8", lw=1, ls=":")
    sc = ax.scatter(*line["xy"].T, c=line["v"], cmap="viridis", s=16, zorder=3)
    for x, y, r in pillars:
        ax.add_patch(plt.Circle((x, y), r, color="darkorange", zorder=4))
        ax.plot(x, y, "o", ms=14, mfc="none", mec="darkorange", mew=1.5, zorder=4)  # thin ones are hard to see
    ax.annotate("", xy=(start[0] + 0.35 * math.cos(start[2]), start[1] + 0.35 * math.sin(start[2])), xytext=start[:2],
                arrowprops={"arrowstyle": "-|>", "lw": 2.5, "color": "crimson"}, zorder=5)
    ax.text(start[0], start[1] - 0.22, "start", color="crimson", ha="center")
    fig.colorbar(sc, label="planned speed, m/s", shrink=0.8)
    ax.set_aspect("equal")
    ax.set_xlabel("m")
    ax.set_title(title)
    fig.savefig(path, dpi=110, bbox_inches="tight")
    plt.close(fig)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("world")
    ap.add_argument("--out", help="map file (default: data/<world name>_map.json)")
    ap.add_argument("--picture")
    ap.add_argument("--wall-gap", type=float, default=0.20, help="middle of the car to the wall, m")
    ap.add_argument("--pillar-gap", type=float, default=0.26, help="middle of the car to the edge of a pillar, m")
    ap.add_argument("--lat-accel", type=float, default=6.6, help="cornering, m/s2")
    ap.add_argument("--accel", type=float, default=6.0, help="m/s2")
    ap.add_argument("--brake", type=float, default=4.8, help="m/s2")
    ap.add_argument("--v-max", type=float, default=cfg.V_MAX_CRUISE)
    ap.add_argument("--min-radius", type=float, default=0.25, help="tightest turn, m")
    ap.add_argument("--smooth", type=float, default=2e-5, help="weight against fast changes of curvature")
    ap.add_argument("--population", type=int, default=48)
    ap.add_argument("--rounds", type=int, default=250)
    ap.add_argument("--renew", type=int, default=3, help="times the search starts again from its best line")
    args = ap.parse_args()

    with open(args.world, encoding="utf-8") as f:
        text = f.read()
    geo, groups = lap_geometry(text), obstacles(text)
    pillars = list(itertools.chain(*groups))
    _, sx, sy, heading = own_robot(text)
    middle = LineSolver(geo, pillars, args).result()
    began = time.time()
    name = os.path.splitext(os.path.basename(args.world))[0]
    start = [sx, sy, round(math.remainder(heading, 2 * math.pi), 5)]  # yaw: driving direction, x axis = 0
    line = best_line(geo, groups, args)
    clear = min([float(np.hypot(line["xy"][:, 0] - x, line["xy"][:, 1] - y).min()) - r for x, y, r in pillars], default=None)
    print(f"Searched in {time.time() - began:.0f} s. Middle of the car stays {line['wall'].min():.2f} m from the walls"
          + (f", {clear:.2f} m from the obstacles" if clear is not None else ""))
    tight = 1 / np.abs(line["kappa"]).max()
    if line["outside"] or line["wall"].min() < 0.5 * args.wall_gap or tight < 0.6 * args.min_radius:
        print(f"BAD LINE: {line['outside']} points outside the track, nearest wall {line['wall'].min():.2f} m, "
              f"tightest radius {tight:.2f} m. No map written.")
        if args.picture:
            draw(args.picture, geo, line, pillars, start, f"{name}: BAD LINE")
        return 1
    print(f"Rounded middle of the track: {middle['time']:.2f} s. Line: {line['time']:.2f} s, "
          f"speed {line['v'].min():.2f}-{line['v'].max():.2f} m/s, tightest radius {1 / np.abs(line['kappa']).max():.2f} m")

    out = args.out or os.path.join(DATA_DIR, f"{name}_map.json")
    data = {
        "name": name, "lap_m": round(float(geo["lap"]), 4), "lap_time_s": round(line["time"], 3),
        "start": start,
        "pillars": [[round(v, 4) for v in p] for p in pillars],
        "columns": ["mid_x", "mid_y", "rise", "left_x", "left_y", "right_x", "right_y"],
        "places": rows(geo["mid"], geo["rise"], geo["left"], geo["right"]),
        "line_columns": ["x", "y", "curvature", "speed", "place"],
        "line": rows(line["xy"], line["kappa"], line["v"], line["place"]),
    }
    with open(out, "w", encoding="utf-8", newline="\n") as f:
        json.dump(data, f)
    print(f"Wrote {out}")
    if args.picture:
        draw(args.picture, geo, line, pillars, start,
             f"{name}: {line['time']:.2f} s expected (middle of the track: {middle['time']:.2f} s)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
