"""Error and consistency statistics of an estimator run against a reference."""

from __future__ import annotations

import numpy as np
from scipy.stats import chi2, norm

from .replay import ReplayResult

STATES = {"psi": 2, "vx": 3, "vy": 4, "r": 5, "mu": 6}


def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


def at_times(ref: dict[str, np.ndarray], t: np.ndarray) -> dict[str, np.ndarray]:
    """Reference signals at the estimator's time stamps (linear interpolation, heading unwrapped first)."""
    out = {}
    for k, v in ref.items():
        out[k] = np.interp(t, ref["t"], np.unwrap(v) if k == "psi" else v)
    return out


def nees(run: ReplayResult, ref: dict[str, np.ndarray], rows=(3, 4, 5)) -> np.ndarray:
    """Normalised estimation error squared of [v_x, v_y, r] at every estimate. Expected value: len(rows)."""
    names = {v: k for k, v in STATES.items()}
    q = at_times(ref, run.t)
    e = run.x[:, list(rows)] - np.column_stack([q[names[i]] for i in rows])
    P = run.P[np.ix_(range(len(run.t)), rows, rows)]
    return np.einsum("ni,ni->n", e, np.linalg.solve(P, e[:, :, None])[:, :, 0])


def errors(run: ReplayResult, ref: dict[str, np.ndarray], start: float = 0.0, end: float = np.inf) -> dict[str, float]:
    """RMSE and bias in SI units, angles in degrees. Coverage: share of errors inside the 95 % interval of the filter."""
    w = (run.t >= start) & (run.t < end)
    q = at_times(ref, run.t)
    z95 = norm.ppf(0.975)
    e = {k: run.x[:, i] - q[k] for k, i in STATES.items() if k in q and k != "psi"}
    e["beta"] = run.beta - q["beta"]
    if "X" in q:
        e["position"] = np.hypot(run.x[:, 0] - q["X"], run.x[:, 1] - q["Y"])
    deg = {"beta", "r"}
    out: dict[str, float] = {}
    for k, v in e.items():
        f = np.degrees(1.0) if k in deg else 1.0
        out[f"{k}_rmse"] = float(f * np.sqrt(np.mean(v[w] ** 2)))
        if k != "position":
            out[f"{k}_bias"] = float(f * np.mean(v[w]))
        if k in STATES:
            sd = np.sqrt(np.maximum(run.P[w, STATES[k], STATES[k]], 1e-18))
            out[f"{k}_coverage95"] = float(np.mean(np.abs(v[w]) <= z95 * sd))
    # sideslip variance by first-order propagation from v_x and v_y
    vx, vy = run.x[w, 3], run.x[w, 4]
    J = np.column_stack([-vy, vx]) / (vx**2 + vy**2)[:, None]
    var = np.einsum("ni,nij,nj->n", J, run.P[w][:, 3:5, 3:5], J)
    out["beta_coverage95"] = float(np.mean(np.abs(e["beta"][w]) <= z95 * np.sqrt(np.maximum(var, 1e-18))))
    out["beta_interval_halfwidth"] = float(np.degrees(z95 * np.mean(np.sqrt(np.maximum(var, 1e-18)))))
    out["beta_max"] = float(np.degrees(np.max(np.abs(e["beta"][w]))))
    return out


def settle_time(t: np.ndarray, error: np.ndarray, limit: float, start: float = 0.0, hold: float = 1.0) -> float:
    """Time after ``start`` from which |error| stays below ``limit`` for ``hold`` seconds. Infinite if it never does."""
    w = t >= start
    tt, bad = t[w], np.abs(error[w]) > limit
    if len(tt) == 0:
        return float("inf")
    ok_since: float | None = None
    for ti, b in zip(tt, bad):
        if b:
            ok_since = None
        else:
            ok_since = ti if ok_since is None else ok_since
            if ti - ok_since >= hold:
                return float(ok_since - start)
    return float("inf")


def average_bounds(dim: int, runs: int, level: float = 0.95) -> tuple[float, float]:
    """Bounds for the mean of ``runs`` independent chi-square values. Valid at one point in time over independent runs."""
    a = (1 - level) / 2
    return float(chi2.ppf(a, dim * runs) / runs), float(chi2.ppf(1 - a, dim * runs) / runs)


def effective_samples(x: np.ndarray) -> float:
    """Number of independent samples in a correlated series (initial positive sequence of the autocorrelation)."""
    x = np.asarray(x, float) - np.mean(x)
    n = len(x)
    var = float(x @ x) / n
    if n < 3 or var == 0:
        return float(n)
    f = np.fft.rfft(x, 2 * n)
    rho = np.fft.irfft(f * np.conj(f))[:n] / (n * var)
    stop = np.flatnonzero(rho < 0.05)
    return float(n / (1 + 2 * rho[1 : (stop[0] if len(stop) else n)].sum()))
