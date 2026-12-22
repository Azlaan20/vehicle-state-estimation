"""Reproduce every figure and number in the README.

    python scripts/run_experiments.py --out docs/figures [--mc 25]

About three minutes on a laptop CPU.
"""

from __future__ import annotations

import argparse
import json
from dataclasses import replace
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.stats import chi2

from vse import FilterTuning, VehicleParams, kinematic_beta, make_measurements, run_filter, simulate_truth

plt.rcParams.update({"figure.dpi": 120, "font.size": 9, "axes.grid": True, "grid.alpha": 0.3})
DRY, WET = (3.0, 31.0), (31.0, 62.0)
OUTAGE = (40.0, 50.0)


def rmse_deg(est, ref, mask):
    return float(np.sqrt(np.mean((np.rad2deg(est[mask]) - np.rad2deg(ref[mask])) ** 2)))


def window(t, w):
    return (t >= w[0]) & (t < w[1])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="docs/figures")
    ap.add_argument("--mc", type=int, default=25)
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    res = {}

    truth = simulate_truth()
    meas = make_measurements(truth, seed=0)
    ti = np.searchsorted(truth.t, meas.t)
    beta_true, mu_true, ay_true = truth.beta[ti], truth.mu[ti], truth.ay[ti]
    t = meas.t

    logs = {
        "EKF (mu estimated)": run_filter("ekf", meas, truth),
        "UKF (mu estimated)": run_filter("ukf", meas, truth),
        "EKF (mu fixed = 1.5)": run_filter("ekf", meas, truth, tuning=FilterTuning(estimate_mu=False, mu0=1.5)),
    }
    kin = kinematic_beta(meas)

    # ---- Figure 1: sideslip and friction -----------------------------------------
    fig, ax = plt.subplots(3, 1, figsize=(8, 7.2), sharex=True, gridspec_kw={"height_ratios": [2, 2, 1]})
    ax[0].plot(t, np.rad2deg(beta_true), "k", lw=1.6, label="ground truth")
    for (name, lg), st in zip(logs.items(), ["-", "--", ":"]):
        ax[0].plot(t, np.rad2deg(lg.beta), st, lw=1.1, label=name)
    ax[0].plot(t, np.clip(np.rad2deg(kin), -8, 8), color="0.6", lw=0.8, label="kinematic integration (clipped)")
    ax[0].set_ylabel("sideslip angle β [deg]")
    ax[0].set_ylim(-8, 8)
    ax[0].legend(fontsize=7, ncol=3, loc="lower left")
    ax[0].axvspan(*WET, color="tab:blue", alpha=0.06)
    ax[0].text(45, 6.5, "wet (μ = 0.9)", fontsize=8)
    ax[0].text(14, 6.5, "dry (μ = 1.5)", fontsize=8)

    lg = logs["EKF (mu estimated)"]
    sd = np.sqrt(lg.P_diag[:, 6])
    ax[1].plot(t, mu_true, "k", lw=1.6, label="true μ")
    ax[1].plot(t, lg.x[:, 6], color="tab:blue", lw=1.1, label="EKF estimate")
    ax[1].fill_between(t, lg.x[:, 6] - 2 * sd, lg.x[:, 6] + 2 * sd, color="tab:blue", alpha=0.2, label="±2σ")
    ax[1].plot(t, logs["UKF (mu estimated)"].x[:, 6], "--", color="tab:orange", lw=1.0, label="UKF estimate")
    ax[1].set_ylabel("friction coefficient μ")
    ax[1].set_ylim(0, 2.2)
    ax[1].legend(fontsize=7, ncol=4)
    ax[2].plot(t, ay_true / 9.81, color="0.3", lw=0.9)
    ax[2].set_ylabel("a_y [g]")
    ax[2].set_xlabel("time [s]")
    fig.suptitle("Sideslip and road-friction estimation, dry → wet transition at t = 31 s", fontsize=10)
    fig.tight_layout()
    fig.savefig(out / "beta_mu_timeseries.png")
    plt.close(fig)

    single = {}
    for name, lg in logs.items():
        single[name] = {
            "beta_rmse_deg_dry": round(rmse_deg(lg.beta, beta_true, window(t, DRY)), 3),
            "beta_rmse_deg_wet": round(rmse_deg(lg.beta, beta_true, window(t, WET)), 3),
            "runtime_us_per_cycle": round(lg.runtime_us),
        }
    single["kinematic integration"] = {
        "beta_rmse_deg_dry": round(rmse_deg(kin, beta_true, window(t, DRY)), 2),
        "beta_rmse_deg_wet": round(rmse_deg(kin, beta_true, window(t, WET)), 2),
    }
    res["single_run"] = single

    # friction: accuracy while the tyres are excited, and reaction to the step
    exc = np.abs(ay_true) > 0.3 * 9.81
    for name in ("EKF (mu estimated)", "UKF (mu estimated)"):
        x = logs[name].x[:, 6]
        err = np.abs(x - mu_true)
        first_manoeuvre = 37.0  # first wet slalom starts 6 s after the friction step
        conv = t[(t > first_manoeuvre) & (err < 0.1)][0]
        res.setdefault("friction", {})[name] = {
            "mae_when_ay_gt_0.3g_dry": round(float(err[exc & window(t, DRY)].mean()), 3),
            "mae_when_ay_gt_0.3g_wet": round(float(err[exc & window(t, WET)].mean()), 3),
            "seconds_to_within_0.1_after_first_wet_manoeuvre_starts": round(float(conv - first_manoeuvre), 2),
        }

    # ---- Monte Carlo consistency ------------------------------------------------
    n_mc = args.mc
    nees = {"ekf": [], "ukf": []}
    rm = {"ekf": [], "ukf": []}
    for s in range(n_mc):
        m = make_measurements(truth, seed=100 + s)
        for k in ("ekf", "ukf"):
            lgk = run_filter(k, m, truth)
            nees[k].append(lgk.nees)
            rm[k].append(rmse_deg(lgk.beta, beta_true, window(t, (3.0, 62.0))))
    lo, hi = chi2.ppf([0.025, 0.975], 3 * n_mc) / n_mc
    fig, ax = plt.subplots(figsize=(7.5, 3.0))
    for k, c in (("ekf", "tab:blue"), ("ukf", "tab:orange")):
        anees = np.mean(nees[k], axis=0)
        ax.plot(t, anees, color=c, lw=0.8, label=f"{k.upper()} average NEES")
        frac = float(np.mean((anees[t > 3] >= lo) & (anees[t > 3] <= hi)))
        res.setdefault("monte_carlo", {})[k] = {
            "runs": n_mc,
            "beta_rmse_deg_mean": round(float(np.mean(rm[k])), 3),
            "beta_rmse_deg_std": round(float(np.std(rm[k])), 3),
            "time_avg_nees_vx_vy_r": round(float(anees[t > 3].mean()), 2),
            "fraction_of_time_inside_95pct_bounds": round(frac, 3),
        }
    ax.axhline(3, color="k", lw=0.8, label="expected value (3)")
    ax.axhspan(lo, hi, color="g", alpha=0.12, label="95 % bounds")
    ax.set_yscale("log")
    ax.set_ylim(0.3, 30)
    ax.set_xlabel("time [s]")
    ax.set_ylabel("NEES on [v_x, v_y, r]")
    ax.set_title(f"Filter consistency over {n_mc} Monte Carlo runs")
    ax.legend(fontsize=7, ncol=4, loc="upper left")
    fig.tight_layout()
    fig.savefig(out / "nees_consistency.png")
    plt.close(fig)

    # ---- GNSS outage -------------------------------------------------------------
    w = window(t, OUTAGE)
    out_logs = {
        "EKF, mu estimated": run_filter("ekf", meas, truth, gnss_outage=OUTAGE),
        "EKF, mu fixed 1.5": run_filter(
            "ekf", meas, truth, tuning=FilterTuning(estimate_mu=False, mu0=1.5), gnss_outage=OUTAGE
        ),
    }
    res["gnss_outage_40_50s"] = {k: round(rmse_deg(v.beta, beta_true, w), 3) for k, v in out_logs.items()}
    res["gnss_outage_40_50s"]["kinematic integration (reset at outage start)"] = round(
        rmse_deg(_kin_from(meas, out_logs["EKF, mu estimated"], OUTAGE), beta_true, w), 3
    )
    fig, ax = plt.subplots(figsize=(7.5, 2.8))
    ax.plot(t[w], np.rad2deg(beta_true[w]), "k", lw=1.6, label="ground truth")
    for name, lgo in out_logs.items():
        ax.plot(t[w], np.rad2deg(lgo.beta[w]), lw=1.1, label=name)
    ax.plot(
        t[w],
        np.rad2deg(_kin_from(meas, out_logs["EKF, mu estimated"], OUTAGE)[w]),
        color="0.6",
        lw=0.9,
        label="kinematic integration",
    )
    ax.set_xlabel("time [s]")
    ax.set_ylabel("β [deg]")
    ax.set_title("10 s GNSS outage on the wet surface")
    ax.legend(fontsize=7, ncol=2)
    fig.tight_layout()
    fig.savefig(out / "gnss_outage.png")
    plt.close(fig)

    # ---- tyre model mismatch -----------------------------------------------------
    nominal = VehicleParams()
    mism = {}
    for scale in (0.8, 1.2):
        p_true = replace(nominal, Bf=nominal.Bf * scale, Br=nominal.Br * scale)
        tr2 = simulate_truth(p_true)
        m2 = make_measurements(tr2, seed=7)
        b2 = tr2.beta[np.searchsorted(tr2.t, m2.t)]
        lg2 = run_filter("ekf", m2, tr2, p=nominal)
        mism[f"cornering_stiffness_x{scale}"] = {
            "beta_rmse_deg_dry": round(rmse_deg(lg2.beta, b2, window(t, DRY)), 3),
            "beta_rmse_deg_wet": round(rmse_deg(lg2.beta, b2, window(t, WET)), 3),
        }
    res["tyre_model_mismatch_ekf"] = mism

    (out / "results.json").write_text(json.dumps(res, indent=2))
    print(json.dumps(res, indent=2))


def _kin_from(meas, ref_log, window_):
    """Kinematic integration started from the filter's estimate at the outage start."""
    dt = meas.t[1] - meas.t[0]
    out = np.full(len(meas.t), np.nan)
    k0 = int(np.searchsorted(meas.t, window_[0]))
    vy = ref_log.x[k0, 4]
    bias = ref_log.x[k0, 7]
    for k in range(k0, len(meas.t)):
        vx = max(meas.vx_wheel[k], 0.5)
        vy += dt * (meas.acc_y[k] - vx * (meas.gyro_z[k] - bias))
        out[k] = np.arctan2(vy, vx)
    return out


if __name__ == "__main__":
    main()
