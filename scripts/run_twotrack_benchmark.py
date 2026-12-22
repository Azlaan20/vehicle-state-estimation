"""Monte Carlo benchmark of the estimators on the independent two-track truth model.

    python scripts/run_twotrack_benchmark.py --split development --out out/dev.json
    python scripts/run_twotrack_benchmark.py --split heldout --out results/twotrack_heldout.json

Regimes, seeds and estimator settings: configs/twotrack_benchmark.json. Definitions: docs/PROTOCOL.md.
"""

from __future__ import annotations

import os

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from vse.consistency import at_times, average_bounds, effective_samples, errors, nees, settle_time, wrap
from vse.filters import FilterTuning
from vse.model import G, VehicleParams
from vse.replay import ReplayResult, integrate_vy, run_log
from vse.scenarios import Sensors, sense, simulate
from vse.twotrack import params_for

ROOT = Path(__file__).resolve().parents[1]
START = 3.0  # [s] the first seconds are scored separately (convergence)


def tuning(d: dict) -> FilterTuning:
    d = dict(d)
    if "init_std" in d:
        d["init_std"] = np.array(d["init_std"], float)
    return FilterTuning(**d)


def truth_params(regime: dict, seeds: list[int]):
    """Random vehicle parameters of the truth. The estimator never sees them."""
    spread, changes = regime.get("vehicle_spread", {}), {}
    base = params_for(len(seeds))
    for i, name in enumerate(sorted(spread)):
        lo, hi = spread[name]
        u = np.array([np.random.default_rng([s, 3, i]).uniform(lo, hi) for s in seeds])
        if name == "cog_shift":
            changes["lf"], changes["lr"] = base.lf + u, base.lr - u
        else:
            changes[name] = getattr(base, name) * u
    return params_for(len(seeds), base, **changes)


def one_run(name: str, est: dict, regime: dict, drive, car: int) -> tuple[dict, dict]:
    """Metrics of one estimator on one drive, and the time series for ensemble statistics."""
    ref, log = drive.reference(car), sense(drive, car, Sensors(**regime.get("sensors", {})))
    if est["kind"] == "integration":
        t, vx, vy = integrate_vy(log)
        q, w = at_times(ref, t), t >= START
        beta = np.arctan2(vy, vx)
        rmse = float(np.degrees(np.sqrt(np.mean((beta - q["beta"])[w] ** 2))))
        return {"beta_rmse": rmse, "vy_rmse": float(np.sqrt(np.mean((vy - q["vy"])[w] ** 2)))}, {}
    x0 = None
    if "start_error" in regime:
        x0 = np.zeros(8)
        x0[3] = log.wheel.z[0, 0]
        x0 += np.array(regime["start_error"], float)
    try:
        run: ReplayResult = run_log(est["kind"], log, VehicleParams(**est["vehicle"]), tuning(est["tuning"]), x0)
    except (FloatingPointError, np.linalg.LinAlgError):
        return {"failed": 1.0}, {}
    q = at_times(ref, run.t)
    m = errors(run, ref, START)
    m["failed"] = 0.0
    m["invalid_steps"] = float(run.failures)
    e_beta, e_n = np.degrees(run.beta - q["beta"]), nees(run, ref)
    m["nees"] = float(np.mean(e_n[run.t >= START]))
    m["nees_effective_samples"] = effective_samples(e_n[run.t >= START])
    m["late_samples"], m["gated"] = float(run.late), float(sum(run.rejected.values()))
    for s, v in run.nis.items():
        if len(v):
            m[f"nis_{s}"] = float(np.mean(v[v[:, 0] >= START, 1]) / v[0, 2])
    loaded = (run.t >= START) & (np.abs(q["ay"]) > 0.3 * G)
    if loaded.any() and est["tuning"].get("estimate_mu", True):
        m["mu_mae_loaded"] = float(np.mean(np.abs(run.x[loaded, 6] - q["mu"][loaded])))
    if "start_error" in regime:
        m["settle_beta_s"] = settle_time(run.t, e_beta, 1.0)
        m["settle_heading_s"] = settle_time(run.t, np.degrees(wrap(run.x[:, 2] - q["psi"])), 2.0)
    outage = regime.get("sensors", {}).get("outage")
    if outage:
        m["outage_beta_rmse"] = errors(run, ref, *outage)["beta_rmse"]
        dist = np.hypot(run.x[:, 0] - q["X"], run.x[:, 1] - q["Y"])
        m["outage_position_end"] = float(np.interp(outage[1] - 0.01, run.t, dist))
        m["recovery_position_s"] = settle_time(run.t, dist, 0.2, start=outage[1])
    m["step_us_median"], m["step_us_p95"] = (float(v) for v in np.percentile(run.step_us[10:], [50, 95]))
    grid = np.arange(0, drive.t[-1], 0.05)
    return m, {"nees": np.interp(grid, run.t, e_n)}


def summarise(runs: list[dict], series: list[dict]) -> dict:
    """Mean over the seeds with a 95 % bootstrap interval over seeds for the main numbers."""
    rng, out = np.random.default_rng(0), {"runs": len(runs), "failed": int(sum(r.get("failed", 0) for r in runs))}
    good = [r for r in runs if not r.get("failed")]
    for k in sorted({k for r in good for k in r} - {"failed"}):
        v = np.array([r.get(k, np.nan) for r in good], float)
        fin = v[np.isfinite(v)]
        if k.startswith(("settle", "recovery")):
            out[k] = {"median": float(np.median(v)), "never": int(np.isinf(v).sum())}
        elif len(fin):
            out[k] = float(np.mean(fin))
        if k in ("beta_rmse", "vy_rmse", "nees") and len(fin):
            boot = fin[rng.integers(0, len(fin), (2000, len(fin)))].mean(axis=1)
            out[f"{k}_interval"] = [float(x) for x in np.percentile(boot, [2.5, 97.5])]
            out[f"{k}_worst"] = float(fin.max())
    ens = [s["nees"] for s in series if "nees" in s]
    if ens:
        mean = np.mean(ens, axis=0)
        lo, hi = average_bounds(3, len(ens))
        w = np.arange(len(mean)) * 0.05 >= START
        out["ensemble_nees_inside_95"] = float(np.mean((mean[w] >= lo) & (mean[w] <= hi)))
        out["ensemble_nees_above"] = float(np.mean(mean[w] > hi))
        out["ensemble_nees"] = [round(float(x), 2) for x in mean[::4]]  # every 0.2 s
    return out


def run_block(args) -> tuple[str, dict[str, list], dict[str, list]]:
    name, conf, seeds, only = args
    regime = conf["regimes"][name]
    opt = {k: tuple(regime[k]) for k in ("mu_range", "mu_step", "kinds", "level") if k in regime}
    drive = simulate(seeds, conf["duration_s"], params=truth_params(regime, seeds), dt=conf["dt_s"], **opt)
    beta = np.abs(np.arctan2(drive.x[:, 4], drive.x[:, 3])).max(axis=0)
    runs: dict[str, list] = {"_drive": [{"beta_max_true": float(np.degrees(b))} for b in beta]}
    series: dict[str, list] = {}
    for e in only or regime.get("estimators", conf["default_estimators"]):
        res = [one_run(e, conf["estimators"][e], regime, drive, c) for c in range(len(seeds))]
        runs[e], series[e] = [r[0] for r in res], [r[1] for r in res]
    return name, runs, series


def benchmark(conf: dict, seeds: list[int], workers: int, regimes=None, only=None) -> dict:
    names = regimes or list(conf["regimes"])
    size = 6
    jobs = [(n, conf, seeds[i : i + size], only) for n in names for i in range(0, len(seeds), size)]
    runs: dict = {n: {} for n in names}
    series: dict = {n: {} for n in names}
    with ProcessPoolExecutor(workers) as pool:
        for name, r, s in pool.map(run_block, jobs):
            for e in r:
                runs[name].setdefault(e, []).extend(r[e])
                series[name].setdefault(e, []).extend(s.get(e, []))
    out = {}
    for n in names:
        worst = runs[n].pop("_drive")
        out[n] = {e: summarise(runs[n][e], series[n][e]) for e in runs[n]}
        out[n]["largest_true_sideslip_deg"] = [round(w["beta_max_true"], 1) for w in worst]
    return out


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", type=Path, default=ROOT / "configs" / "twotrack_benchmark.json")
    ap.add_argument("--split", choices=["development", "heldout"], required=True)
    ap.add_argument("--seeds", type=int, help="use only the first N seeds of the split")
    ap.add_argument("--regimes", nargs="*")
    ap.add_argument("--out", type=Path)
    ap.add_argument("--workers", type=int, default=8)
    a = ap.parse_args()
    conf = json.loads(a.config.read_text())
    first, count = conf["seeds"][a.split]
    seeds = list(range(first, first + (a.seeds or count)))
    res = {"split": a.split, "seeds": seeds, "regimes": benchmark(conf, seeds, a.workers, a.regimes)}
    if a.out:
        a.out.parent.mkdir(parents=True, exist_ok=True)
        a.out.write_text(json.dumps(res, indent=1) + "\n", newline="\n")
    for n, r in res["regimes"].items():
        for e, m in r.items():
            if isinstance(m, dict):
                keys = ("beta_rmse", "vy_rmse", "vx_rmse", "r_rmse", "nees", "beta_coverage95", "mu_mae_loaded")
                print(n, e, {k: round(m[k], 3) for k in keys if k in m}, "failed", m["failed"])


if __name__ == "__main__":
    main()
