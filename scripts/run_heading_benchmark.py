"""Sideslip from GNSS course and a heading calibrated on straights, on recorded drives.

    python scripts/run_heading_benchmark.py --config configs/heading_benchmark.json --split heldout --out results/heading_heldout.json

Protocol: docs/PROTOCOL_V4.md. The same samples are scored as in run_revs_benchmark.py.
"""

from __future__ import annotations

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path

import numpy as np
from run_revs_benchmark import WARMUP, reference_offset

from vse.consistency import at_times
from vse.datasets.revs import CARS, RevsOuting, cut, driving_segments
from vse.heading import HeadingTuning, run_heading
from vse.replay import SensorLog, Stream

ROOT = Path(__file__).resolve().parents[1]


def spoil(log: SensorLog, noise: float, seed: int) -> SensorLog:
    """Independent noise on the GNSS velocity, as a separate receiver would have."""
    assert log.gnss_vel is not None
    v = log.gnss_vel
    z = v.z + np.random.default_rng(seed).normal(0, noise, v.z.shape)
    return replace(log, gnss_vel=Stream(v.t, z, v.arrival))


def run_drive(job) -> tuple[str, str, float, dict[str, np.ndarray]]:
    group, name, path, conf, variants = job
    outing = RevsOuting(path)
    ref, log = outing.reference(), outing.sensors(conf["wheel_circumference_m"])
    segments = driving_segments(log, conf["min_speed_mps"], conf["min_length_s"])
    car = CARS[conf["car"]](**conf["tyres"])
    out = {}
    for variant, v in variants.items():
        tuning = HeadingTuning(**v.get("tuning", {}))
        used = spoil(log, v["gnss_noise"], 1) if "gnss_noise" in v else log
        if v.get("restart"):  # the old way: start again in every segment
            runs = [(run_heading(cut(used, a, b), car, tuning), a, b) for a, b in segments]
        else:
            runs = [(run_heading(used, car, tuning), a, b) for a, b in segments[:1]]
            runs = [(runs[0][0], a, b) for a, b in segments]
        parts = []
        for r, a, b in runs:
            w = (r.t >= a + WARMUP) & (r.t < b)
            q = at_times(ref, r.t[w])
            parts.append(np.column_stack([r.beta[w] - q["beta"], r.beta_sd[w], q["ay"]]))
        out[variant] = np.concatenate(parts)
    return group, name, reference_offset(ref), out


def score(rows: np.ndarray, offset: np.ndarray) -> dict[str, float]:
    e, sd, ay = np.degrees(rows[:, 0]), np.degrees(rows[:, 1]), np.abs(rows[:, 2])
    rms = lambda x: float(np.sqrt(np.mean(x**2)))
    out = {
        "samples": len(e),
        "beta_rmse_deg": rms(e),
        "beta_bias_deg": float(e.mean()),
        "beta_rmse_deg_reference_offset_removed": rms(e + np.degrees(offset)),
        "beta_p95_abs_deg": float(np.percentile(np.abs(e), 95)),
        "beta_max_abs_deg": float(np.abs(e).max()),
        "beta_coverage95": float(np.mean(np.abs(e) <= 1.96 * sd)),
        "half_width95_deg": float(np.mean(1.96 * sd)),
        "normalised_error_squared": float(np.mean((e / sd) ** 2)),
    }
    return out | {
        f"beta_rmse_deg_ay_{a}_{b}": rms(e[(ay >= a) & (ay < b)])
        for a, b in ((0, 3), (3, 7), (7, 99))
        if ((ay >= a) & (ay < b)).any()
    }


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", type=Path, default=ROOT / "configs" / "heading_benchmark.json")
    ap.add_argument("--data-dir", type=Path, default=ROOT / "data", help="contains one folder per group")
    ap.add_argument("--split", choices=["development", "heldout"], required=True)
    ap.add_argument("--out", type=Path)
    ap.add_argument("--workers", type=int, default=4)
    a = ap.parse_args()
    conf = json.loads(a.config.read_text())
    jobs = []
    for group, g in conf["groups"].items():
        base = json.loads((ROOT / "configs" / g["settings"]).read_text())
        base["car"] = base.get("car", "corvette")
        jobs += [(group, n, a.data_dir / g["folder"] / f"{n}.mat", base, conf["variants"]) for n in g[a.split]]
    res: dict = {"split": a.split, "groups": {}}
    with ProcessPoolExecutor(a.workers) as pool:
        done = list(pool.map(run_drive, jobs))
    for group in conf["groups"]:
        mine = [d for d in done if d[0] == group]
        if not mine:
            continue
        res["groups"][group] = {}
        for v in conf["variants"]:
            offsets = np.concatenate([np.full(len(d[3][v]), d[2]) for d in mine])
            m = score(np.concatenate([d[3][v] for d in mine]), offsets)
            m["per_drive"] = {
                d[1]: {
                    k: x
                    for k, x in score(d[3][v], np.full(len(d[3][v]), d[2])).items()
                    if k in ("beta_rmse_deg", "beta_bias_deg", "beta_coverage95")
                }
                for d in mine
            }
            res["groups"][group][v] = m
            show = ("beta_rmse_deg", "beta_bias_deg", "beta_coverage95", "half_width95_deg", "beta_rmse_deg_ay_7_99")
            print(f"{group:10s} {v:22s}", {k: round(m[k], 3) for k in show if k in m})
    if a.out:
        a.out.parent.mkdir(parents=True, exist_ok=True)
        a.out.write_text(json.dumps(res, indent=1) + "\n", newline="\n")


if __name__ == "__main__":
    main()
