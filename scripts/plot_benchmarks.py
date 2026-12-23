"""Figures of both benchmarks: from the stored result files, one simulated drive and one held-out recorded drive.

python scripts/plot_benchmarks.py --data-dir data/revs --out docs/figures/benchmarks
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from run_revs_benchmark import CARS
from run_twotrack_benchmark import ROOT, START, truth_params, tuning

from vse.consistency import at_times, average_bounds, nees
from vse.datasets.revs import RevsOuting, cut, driving_segments
from vse.model import VehicleParams
from vse.replay import run_log
from vse.scenarios import Sensors, sense, simulate

plt.rcParams.update({"figure.dpi": 120, "font.size": 9, "axes.grid": True, "grid.alpha": 0.3})
plt.rcParams.update({"axes.spines.top": False, "axes.spines.right": False, "legend.frameon": False})
BLUE, ORANGE, GREEN, GREY = "#0072B2", "#D55E00", "#009E73", "0.55"
SHORT = {
    "nominal": "nominal",
    "low_friction": "low friction",
    "friction_step": "friction step",
    "vehicle_mismatch": "wrong vehicle data",
    "sensor_errors": "sensor bias and scale",
    "brake_and_drive_in_corners": "braking in corners",
    "low_excitation": "little excitation",
    "gnss_outage": "GNSS outage 10 s",
    "lost_samples": "lost samples",
    "late_and_jittered": "late, jittered",
    "gnss_outliers": "GNSS outliers",
    "wrong_start": "wrong start",
}


def save(fig, out: Path, name: str) -> None:
    fig.tight_layout()
    fig.savefig(out / f"{name}.png")
    plt.close(fig)


def fig_second_version(res: dict, out: Path) -> None:
    """Coverage and error of the first and the second version on the same held-out drives."""
    names = [*SHORT, "vehicle_mismatch_strong"]
    y = np.arange(len(names))[::-1]
    fig, ax = plt.subplots(1, 2, figsize=(9.4, 4.4), sharey=True)
    for key, a in (("beta_coverage95", ax[0]), ("beta_rmse", ax[1])):
        old, new = ([res[n][e][key] for n in names] for e in ("ekf_v1", "ekf"))
        a.hlines(y, old, new, color="0.75", lw=2, zorder=1)
        a.plot(old, y, "s", color=ORANGE, label="first version", zorder=2)
        a.plot(new, y, "o", color=BLUE, label="vehicle data uncertain", zorder=3)
    ax[0].axvline(0.80, color=GREY, ls="--", lw=1)
    ax[0].text(0.803, y[0] + 0.45, "limit", color=GREY, fontsize=8)
    ax[0].axvline(0.95, color=GREEN, ls=":", lw=1)
    ax[0].text(0.953, y[0] + 0.45, "ideal", color=GREEN, fontsize=8)
    ax[0].set_xlabel("coverage of the 95 % interval")
    ax[1].set_xlabel("sideslip RMSE [deg]")
    ax[1].set_xlim(left=0)
    ax[0].set_yticks(y, [SHORT.get(n, "vehicle data far off") for n in names])
    ax[1].legend(loc="lower left", bbox_to_anchor=(0, 1.0), ncols=2)
    save(fig, out, "second_version")


def fig_six_drives(res: dict, out: Path) -> None:
    """Error of each new race car drive, without and with GNSS."""
    rows = (
        ("zero", "always zero", GREY, "D"),
        ("ekf", "without GNSS", ORANGE, "s"),
        ("ekf_gnss", "with GNSS", BLUE, "o"),
    )
    names = list(res["variants"]["ekf"]["beta_rmse_deg_per_outing"])
    fig, ax = plt.subplots(figsize=(7.4, 3.5))
    for key, label, color, mark in rows:
        v = res["variants"][key]["beta_rmse_deg_per_outing"]
        ax.plot([v[n] for n in names], range(len(names)), mark, color=color, ms=7, label=label)
    ax.axvline(0.3, color="0.3", ls="--", lw=1)
    ax.text(0.29, len(names) - 0.45, "limit 0.30°", fontsize=8, color="0.3", ha="right")
    ax.set_yticks(range(len(names)), [f"{n[6:8]} Aug, drive {n[9:11]}" for n in names])
    ax.set(xlabel="sideslip RMSE [deg]", xlim=(0, 1.5), ylim=(len(names) - 0.2, -0.6))
    ax.legend(loc="lower left", bbox_to_anchor=(0, 1.0), ncols=3)
    save(fig, out, "six_drives")


def fig_regimes(res: dict, out: Path) -> None:
    names = [n for n in SHORT if n in res]
    y = np.arange(len(names))[::-1]
    fig, ax = plt.subplots(1, 2, figsize=(9.4, 4.2), sharey=True)
    for est, label, c, dy, mark in (
        ("ekf", "EKF, friction estimated", BLUE, 0.12, "o"),
        ("ekf_fixed_friction", "EKF, friction fixed", ORANGE, -0.12, "s"),
    ):
        rows = [(yy, res[n][est]) for yy, n in zip(y, names) if est in res[n]]
        yy = np.array([r[0] for r in rows]) + dy
        v = np.array([r[1]["beta_rmse"] for r in rows])
        iv = np.array([r[1]["beta_rmse_interval"] for r in rows]).T
        ax[0].errorbar(v, yy, xerr=np.abs(iv - v), fmt=mark, ms=5, lw=1.2, color=c, label=label)
        ax[1].plot([r[1]["beta_coverage95"] for r in rows], yy, mark, ms=5, color=c, label=label)
    ax[0].set(xlabel="sideslip RMSE [deg], mean and 95 % interval over 30 seeds", xlim=(0, None))
    ax[0].set_yticks(y, [SHORT[n] for n in names])
    ax[1].axvline(0.95, color="k", lw=1, ls="--")
    ax[1].text(0.935, y[0] + 0.35, "ideal 0.95", fontsize=7, ha="right")
    ax[1].set(xlabel="coverage of the 95 % interval", xlim=(0.2, 1.02))
    ax[0].legend(fontsize=8, loc="lower right")
    save(fig, out, "regimes")


def fig_nees(res: dict, conf: dict, out: Path) -> None:
    lo, hi = average_bounds(3, res["nominal"]["ekf"]["runs"])
    fig, ax = plt.subplots(1, 2, figsize=(9.4, 3.3), sharey=True)
    for a, name in zip(ax, ("nominal", "vehicle_mismatch")):
        e = np.array(res[name]["ekf"]["ensemble_nees"])
        t = 0.2 * np.arange(len(e))
        run, ref, _ = simulated_run(conf, name, 1000)
        one = nees(run, ref)
        a.plot(run.t, one, color=GREY, lw=0.6, label="one run (seed 1000)")
        a.plot(t, e, color=BLUE, lw=1.8, label="mean over 30 runs")
        a.axhspan(lo, hi, color=GREEN, alpha=0.25, lw=0, label="95 % range for a mean of 30 runs")
        a.axvspan(0, START, color="0.93", lw=0)
        a.set(yscale="log", ylim=(0.1, 60), xlim=(0, 30), xlabel="time [s]", title=SHORT[name])
    ax[0].set_ylabel("NEES of (vx, vy, yaw rate)")
    ax[1].legend(fontsize=7, loc="lower right")
    save(fig, out, "nees_over_time")


def simulated_run(conf: dict, regime: str, seed: int, est: str = "ekf"):
    r = conf["regimes"][regime]
    opt = {k: tuple(r[k]) for k in ("mu_range", "mu_step", "kinds", "level") if k in r}
    d = simulate([seed], conf["duration_s"], params=truth_params(r, [seed]), dt=conf["dt_s"], **opt)
    log, e = sense(d, 0, Sensors(**r.get("sensors", {}))), conf["estimators"][est]
    return run_log(e["kind"], log, VehicleParams(**e["vehicle"]), tuning(e["tuning"])), d.reference(0), log


def fig_outage(conf: dict, out: Path, seed: int = 1000) -> None:
    run, ref, _ = simulated_run(conf, "gnss_outage", seed)
    q = at_times(ref, run.t)
    a, b = conf["regimes"]["gnss_outage"]["sensors"]["outage"]
    fig, ax = plt.subplots(3, 1, figsize=(8, 5.6), sharex=True)
    ax[0].plot(run.t, np.degrees(q["beta"]), color="k", lw=1.4, label="truth (two-track model)")
    ax[0].plot(run.t, np.degrees(run.beta), "--", color=BLUE, lw=1.2, label="EKF")
    ax[0].set_ylabel("sideslip [deg]")
    ax[0].legend(fontsize=7, loc="upper left")
    ax[1].plot(run.t, np.hypot(run.x[:, 0] - q["X"], run.x[:, 1] - q["Y"]), color=BLUE, lw=1.2, label="error")
    ax[1].plot(run.t, 2 * np.sqrt(run.P[:, 0, 0] + run.P[:, 1, 1]), ":", color=GREY, lw=1.4, label="estimated, 2 sigma")
    ax[1].set_ylabel("position [m]")
    ax[1].legend(fontsize=7, loc="upper left")
    n = run.nis["imu"]
    ax[2].plot(n[:, 0], n[:, 1] / n[:, 2], color=GREY, lw=0.5)
    ax[2].set(ylabel="NIS / components, IMU", xlabel="time [s]", xlim=(0, 30))
    for s in ax:
        s.axvspan(a, b, color=ORANGE, alpha=0.12, lw=0)
    ax[0].set_title(f"Simulated drive, seed {seed}: no GNSS from {a:.0f} s to {b:.0f} s (shaded)", fontsize=9)
    save(fig, out, "outage")


def fig_recorded(conf: dict, data_dir: Path, out: Path) -> None:
    name = conf["splits"]["heldout"][0]
    o = RevsOuting(data_dir / f"{name}.mat")
    full, ref = o.sensors(conf["wheel_circumference_m"]), o.reference()
    start, end = max(driving_segments(full, conf["min_speed_mps"], conf["min_length_s"]), key=lambda s: s[1] - s[0])
    end = min(end, start + 90)
    log = cut(full, start, end).without("gnss_pos", "gnss_vel")
    runs = {}
    for v in ("ekf", "ekf_friction_from_3mps2"):
        x0 = np.zeros(8)
        x0[3] = log.wheel.z[0, 0]
        t = tuning(dict(conf["tuning"], **conf["variants"][v].get("tuning", {})))
        runs[v] = run_log("ekf", log, CARS["corvette"](**conf["tyres"]), t, x0)
    run = runs["ekf"]
    q, t = at_times(ref, run.t), run.t - start
    vx, vy = run.x[:, 3], run.x[:, 4]
    J = np.column_stack([-vy, vx]) / (vx**2 + vy**2)[:, None]
    sd = np.degrees(np.sqrt(np.einsum("ni,nij,nj->n", J, run.P[:, 3:5, 3:5], J)))
    est, true = np.degrees(run.beta), np.degrees(q["beta"])
    fig, ax = plt.subplots(3, 1, figsize=(9, 6.2), sharex=True, gridspec_kw={"height_ratios": [1, 1.5, 1.2]})
    ax[0].plot(t, q["ay"], color=GREY, lw=1)
    ax[0].set_ylabel("lateral acc. [m/s²]")
    ax[1].fill_between(t, est - 1.96 * sd, est + 1.96 * sd, color=BLUE, alpha=0.15, lw=0, label="EKF, 95 % interval")
    ax[1].plot(t, true, color="k", lw=1.3, label="reference (GNSS/INS)")
    ax[1].plot(t, est, "--", color=BLUE, lw=1.1, label="EKF, fixed friction")
    ax[1].set_ylabel("sideslip [deg]")
    ax[1].legend(fontsize=7, ncol=3, loc="upper right")
    ax[2].plot(t, est - true, color=BLUE, lw=1, label="fixed friction")
    r2 = runs["ekf_friction_from_3mps2"]
    e2 = np.degrees(r2.beta - at_times(ref, r2.t)["beta"])
    ax[2].plot(r2.t - start, e2, color=ORANGE, lw=1, label="friction estimated from 3 m/s²")
    ax[2].set(ylabel="error [deg]", xlabel="time [s]", xlim=(0, t[-1]))
    ax[2].legend(fontsize=7, ncol=2, loc="upper right")
    ax[0].set_title(f"Recorded drive {name[:14]} (held out), no GNSS used by the filter", fontsize=9)
    save(fig, out, "recorded_drive")


def fig_recorded_summary(dev: dict, held: dict, out: Path) -> None:
    rows = [
        ("ekf_gnss", "EKF with GNSS"),
        ("ekf", "EKF without GNSS"),
        ("ukf", "UKF without GNSS"),
        ("ekf_friction_near_limit", "friction estimated above 8 m/s²"),
        ("ekf_friction_from_3mps2", "friction estimated above 3 m/s²"),
        ("zero", "always zero"),
    ]
    y = np.arange(len(rows))[::-1]
    fig, ax = plt.subplots(figsize=(7.6, 3.2))
    for res, c, dy, mark, label in ((dev, GREY, 0.1, "s", "development"), (held, BLUE, -0.1, "o", "held out")):
        for i, (k, _) in enumerate(rows):
            v = list(res["variants"][k]["beta_rmse_deg_per_outing"].values())
            ax.plot(v, np.full(len(v), y[i] + dy), mark, ms=6, color=c, label=label if i == 0 else None)
    ax.axvline(0.30, color="k", lw=1, ls="--")
    ax.text(0.305, y[0] + 0.3, "limit 0.30 (all outings together)", fontsize=7)
    ax.set_yticks(y, [r[1] for r in rows])
    ax.set(xlabel="sideslip RMSE per outing [deg]", xlim=(0, None), ylim=(-0.5, len(rows) - 0.3))
    ax.legend(fontsize=8, loc="lower right")
    save(fig, out, "recorded_summary")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--data-dir", type=Path, default=ROOT / "data" / "revs")
    ap.add_argument("--out", type=Path, default=ROOT / "docs" / "figures" / "benchmarks")
    a = ap.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    read = lambda p: json.loads((ROOT / p).read_text())
    sim, conf = read("results/twotrack_heldout.json")["regimes"], read("configs/twotrack_benchmark.json")
    fig_regimes(sim, a.out)
    fig_second_version(read("results/twotrack_v2_heldout.json")["regimes"], a.out)
    fig_six_drives(read("results/monterey_v3_heldout.json"), a.out)
    fig_nees(sim, conf, a.out)
    fig_outage(conf, a.out)
    fig_recorded_summary(read("results/revs_development.json"), read("results/revs_heldout.json"), a.out)
    if a.data_dir.exists():
        fig_recorded(read("configs/revs_benchmark.json"), a.data_dir, a.out)
    else:
        print(f"{a.data_dir} not found: the figure of the recorded drive is skipped")


if __name__ == "__main__":
    main()
