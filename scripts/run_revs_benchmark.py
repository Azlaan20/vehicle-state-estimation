"""Replay of recorded drives (Revs dataset) through the estimators.

    python scripts/run_revs_benchmark.py --data-dir data/revs --split development --out out/revs_dev.json
    python scripts/run_revs_benchmark.py --data-dir data/revs --split heldout --out results/revs_heldout.json

Settings and split: configs/revs_benchmark.json. Definitions: docs/PROTOCOL.md.
"""

from __future__ import annotations

import os

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path

import numpy as np

from vse.consistency import STATES, at_times
from vse.datasets.revs import CARS, RevsOuting, cut, driving_segments
from vse.filters import FilterTuning
from vse.replay import SensorLog, Stream, integrate_vy, run_log

ROOT = Path(__file__).resolve().parents[1]
STRAIGHT = {"yaw_rate": 0.02, "ay": 0.6, "speed": 12.0}  # [rad/s, m/s², m/s] limits for "driving straight"
WARMUP = 3.0  # [s] at the start of every segment, not scored


def spoil(log: SensorLog, fault: dict, start: float) -> SensorLog:
    """Synthetic faults on recorded signals. The recording itself is not changed."""
    rng = np.random.default_rng(0)
    imu, gp, gv = log.imu, log.gnss_pos, log.gnss_vel
    if "gyro_bias_deg_s" in fault:
        imu = replace(imu, z=imu.z + np.radians(fault["gyro_bias_deg_s"]) * np.array([1.0, 0, 0]))
    if "acc_y_bias" in fault:
        imu = replace(imu, z=imu.z + fault["acc_y_bias"] * np.array([0, 0, 1.0]))
    if "imu_loss" in fault:
        k = rng.random(len(imu.t)) >= fault["imu_loss"]
        k[0] = True
        imu = Stream(imu.t[k], imu.z[k])
    if "gnss_delay" in fault and gp is not None and gv is not None:
        gp, gv = (Stream(s.t, s.z, s.t + fault["gnss_delay"]) for s in (gp, gv))
    if "outage_every_s" in fault and gp is not None and gv is not None:
        k = (gp.t - start) % fault["outage_every_s"] < fault["outage_every_s"] - fault["outage_s"]
        gp, gv = Stream(gp.t[k], gp.z[k]), Stream(gv.t[k], gv.z[k])
    return SensorLog(log.steer, imu, log.wheel, gp, gv)


def reference_offset(ref: dict[str, np.ndarray]) -> float:
    """Mean reference sideslip while driving straight [rad]. It should be about zero, so this is an error of the reference
    (alignment of its two antennas in the car). Used for a second, clearly labelled score only."""
    w = (
        (np.abs(ref["r"]) < STRAIGHT["yaw_rate"])
        & (np.abs(ref["ay"]) < STRAIGHT["ay"])
        & (ref["vx"] > STRAIGHT["speed"])
    )
    return float(ref["beta"][w].mean()) if w.any() else 0.0


def run_outing(job) -> tuple[str, dict[str, list]]:
    """Error samples of every variant for one outing."""
    name, path, conf = job
    outing = RevsOuting(path)
    ref, full = outing.reference(), outing.sensors(conf["wheel_circumference_m"])
    offset = reference_offset(ref)
    out: dict[str, list] = {}
    for start, end in driving_segments(full, conf["min_speed_mps"], conf["min_length_s"]):
        base = cut(full, start, end)
        for variant, v in conf["variants"].items():
            log = spoil(base, v.get("fault", {}), start)
            if not v.get("gnss", False):
                log = log.without("gnss_pos", "gnss_vel")
            if v["kind"] in ("integration", "zero"):
                t, vx, vy = integrate_vy(log)
                q = at_times(ref, t)
                beta = np.arctan2(vy, vx) if v["kind"] == "integration" else np.zeros_like(t)
                w = t >= start + WARMUP
                row = {"beta": beta - q["beta"], "ay": q["ay"], "speed": q["vx"]}
                row["offset"] = np.full(len(t), offset)
                out.setdefault(variant, []).append({k: x[w] for k, x in row.items()})
                continue
            tune = dict(conf["tuning"], **v.get("tuning", {}))
            tune["init_std"] = np.array(tune["init_std"], float)
            x0 = np.zeros(8)
            x0[3] = log.wheel.z[0, 0]
            if log.gnss_pos is not None and log.gnss_vel is not None:
                x0[:2] = log.gnss_pos.z[0]
                x0[2] = np.arctan2(log.gnss_vel.z[0, 1], log.gnss_vel.z[0, 0])  # course, not the true heading
            run = run_log(v["kind"], log, CARS[conf.get("car", "corvette")](**conf["tyres"]), FilterTuning(**tune), x0)
            q = at_times(ref, run.t)
            w = run.t >= start + WARMUP
            vx, vy = run.x[:, 3], run.x[:, 4]
            J = np.column_stack([-vy, vx]) / (vx**2 + vy**2)[:, None]
            var = np.einsum("ni,nij,nj->n", J, run.P[:, 3:5, 3:5], J)
            row = {"beta": run.beta - q["beta"], "beta_sd": np.sqrt(var), "ay": q["ay"], "speed": q["vx"]}
            row |= {k: run.x[:, STATES[k]] - q[k] for k in ("vx", "vy")}
            row["mu"] = run.x[:, 6]
            if log.gnss_pos is not None:
                row["psi"] = (run.x[:, 2] - q["psi"] + np.pi) % (2 * np.pi) - np.pi
                row["position"] = np.hypot(run.x[:, 0] - q["X"], run.x[:, 1] - q["Y"])
                every = v.get("fault", {}).get("outage_every_s")
                if every:
                    row["in_outage"] = ((run.t - start) % every >= every - v["fault"]["outage_s"]).astype(float)
            for s in ("imu", "wheel", "gnss_vel"):
                if len(run.nis[s]):
                    n = run.nis[s]
                    row[f"nis_{s}"] = np.interp(run.t, n[:, 0], n[:, 1] / n[:, 2])
            row["gated"] = np.full(len(run.t), sum(run.rejected.values()) / len(run.t))
            row["invalid"] = np.full(len(run.t), run.failures / len(run.t))
            row["step_us"] = run.step_us
            row["offset"] = np.full(len(run.t), offset)
            out.setdefault(variant, []).append({k: x[w] for k, x in row.items()})
    return name, out


def score(parts: list[dict[str, np.ndarray]]) -> dict[str, float]:
    a = {k: np.concatenate([p[k] for p in parts]) for k in parts[0]}
    rms = lambda x: float(np.sqrt(np.mean(np.square(x))))
    b = np.degrees(a["beta"])
    m = {
        "samples": len(b),
        "beta_rmse_deg": rms(b),
        "beta_bias_deg": float(b.mean()),
        "beta_rmse_deg_reference_offset_removed": rms(b + np.degrees(a["offset"])),
        "beta_p95_abs_deg": float(np.percentile(np.abs(b), 95)),
        "beta_max_abs_deg": float(np.abs(b).max()),
    }
    for lo, hi in ((0, 3), (3, 7), (7, 99)):
        w = (np.abs(a["ay"]) >= lo) & (np.abs(a["ay"]) < hi)
        if w.any():
            m[f"beta_rmse_deg_ay_{lo}_{hi}"] = rms(b[w])
    if "vx" in a:
        m["vx_rmse"], m["vx_bias"], m["vy_rmse"] = rms(a["vx"]), float(a["vx"].mean()), rms(a["vy"])
        m["beta_coverage95"] = float(np.mean(np.abs(a["beta"]) <= 1.96 * a["beta_sd"]))
        m["friction_estimate_percentiles_5_50_95"] = [float(x) for x in np.percentile(a["mu"], [5, 50, 95])]
        m["gated_share"], m["invalid_share"] = float(a["gated"].mean()), float(a["invalid"].mean())
        m["step_us_median"], m["step_us_p95"] = (float(x) for x in np.percentile(a["step_us"], [50, 95]))
        m |= {k: float(a[k].mean()) for k in a if k.startswith("nis_")}
    if "psi" in a:
        m["heading_rmse_deg"], m["position_rmse_m"] = rms(np.degrees(a["psi"])), rms(a["position"])
    if "in_outage" in a and a["in_outage"].any():
        w = a["in_outage"] > 0
        m["beta_rmse_deg_in_outage"], m["position_max_in_outage_m"] = rms(b[w]), float(a["position"][w].max())
    return m


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--data-dir", type=Path, default=ROOT / "data" / "revs")
    ap.add_argument("--config", type=Path, default=ROOT / "configs" / "revs_benchmark.json")
    ap.add_argument("--split", choices=["development", "heldout"], required=True)
    ap.add_argument("--variants", nargs="*")
    ap.add_argument("--out", type=Path)
    ap.add_argument("--workers", type=int, default=6)
    a = ap.parse_args()
    conf = json.loads(a.config.read_text())
    if a.variants:
        conf["variants"] = {k: conf["variants"][k] for k in a.variants}
    # one job per outing and group of variants
    keys = list(conf["variants"])
    groups = [keys[i::3] for i in range(3) if keys[i::3]]
    jobs = [
        (n, a.data_dir / f"{n}.mat", {**conf, "variants": {k: conf["variants"][k] for k in g}})
        for n in conf["splits"][a.split]
        for g in groups
    ]
    data: dict[str, dict[str, list]] = {k: {} for k in keys}
    with ProcessPoolExecutor(a.workers) as pool:
        for name, out in pool.map(run_outing, jobs):
            for k, parts in out.items():
                data[k].setdefault(name, []).extend(parts)
    res: dict = {"split": a.split, "variants": {}}
    for k, by_outing in data.items():
        res["variants"][k] = score([p for parts in by_outing.values() for p in parts])
        res["variants"][k]["beta_rmse_deg_per_outing"] = {
            n: score(parts)["beta_rmse_deg"] for n, parts in by_outing.items()
        }
    first = next(iter(data.values()))
    res["reference_offset_deg"] = {n: float(np.degrees(p[0]["offset"][0])) for n, p in first.items()}
    res["segments"] = {n: len(p) for n, p in first.items()}
    if a.out:
        a.out.parent.mkdir(parents=True, exist_ok=True)
        a.out.write_text(json.dumps(res, indent=1) + "\n", newline="\n")
    show = ("beta_rmse_deg", "beta_rmse_deg_ay_7_99", "beta_bias_deg", "beta_coverage95", "vx_rmse", "nis_imu")
    for k, m in res["variants"].items():
        print(f"{k:28s}", {s: round(m[s], 3) for s in show if s in m})


if __name__ == "__main__":
    main()
