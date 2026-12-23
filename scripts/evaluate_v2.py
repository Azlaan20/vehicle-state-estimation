"""Check the criteria of docs/PROTOCOL_V2.md and PROTOCOL_V3.md against the stored results.

python scripts/evaluate_v2.py --out results/criteria_v2.json
python scripts/evaluate_v2.py --protocol 3 --out results/criteria_v3.json
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PROTOCOLS = {
    2: ("twotrack_v2", {"C1 Ferrari": "ferrari", "C2 Laguna Seca": "monterey"}),
    3: ("twotrack_v3", {"C3 Laguna Seca, six new drives": "monterey_v3"}),
}


def simulation(r: dict, est: str) -> dict:
    def g(regime, key):
        return r[regime][est][key]

    nominal, out = g("nominal", "beta_rmse"), r["gnss_outage"][est]
    cover = {n: g(n, "beta_coverage95") for n in ("vehicle_mismatch", "sensor_errors", "brake_and_drive_in_corners")}
    step = {n: g(n, "beta_rmse") for n in ("low_friction", "friction_step")}
    late = {n: g(n, "beta_rmse") / nominal for n in ("lost_samples", "late_and_jittered")}
    nees, cov = g("nominal", "nees"), g("nominal", "beta_coverage95")
    never = out["recovery_position_s"]["never"]
    failed = sum(x[est]["failed"] for x in r.values() if est in x)
    res = {
        "A1": (nominal <= 0.25, {"rmse_deg": nominal}),
        "A2": (2 <= nees <= 4 and cov >= 0.9, {"nees": nees, "coverage": cov}),
        "A3": (max(step.values()) <= 0.25, step),
        "A4": (min(cover.values()) >= 0.8, cover),
        "A5": (
            out["outage_beta_rmse"] <= 0.3 and out["outage_position_end"] <= 2 and never == 0,
            {"rmse_deg": out["outage_beta_rmse"], "position_m": out["outage_position_end"], "never": never},
        ),
        "A6": (max(late.values()) <= 1.1, late),
        "A8": (failed == 0, {"failed": failed}),
        "V1": (g("vehicle_mismatch_strong", "beta_coverage95") >= 0.8, {"coverage": g("vehicle_mismatch_strong", "beta_coverage95")}),
        "V2": (g("nominal", "beta_interval_halfwidth") <= 0.5, {"half_width_deg": g("nominal", "beta_interval_halfwidth")}),
    }  # fmt: skip
    if est == "ekf":
        ratio = g("gnss_outliers", "beta_rmse") / r["gnss_outliers"]["ekf_no_gate"]["beta_rmse"]
        new, old = (r["vehicle_mismatch"][e]["beta_rmse"] for e in ("ekf", "ekf_v1"))
        res["A7"] = (ratio <= 0.75, {"ratio": ratio})
        res["V3"] = (new <= old, {"new_deg": new, "old_deg": old})
    return {k: {"met": bool(ok), **v} for k, (ok, v) in sorted(res.items())}


def recordings(data: dict[str, dict], est: str) -> dict:
    pairs = {(c, e): v["variants"][e] for c, v in data.items() for e in (est, f"{est}_gnss")}
    rmse = {f"{c}, {e}": m["beta_rmse_deg"] for (c, e), m in pairs.items()}
    cover = {f"{c}, {e}": m["beta_coverage95"] for (c, e), m in pairs.items()}
    worse = [
        f"{c}, {e}, {outing}"
        for (c, e), m in pairs.items()
        for outing, x in m["beta_rmse_deg_per_outing"].items()
        if x >= min(data[c]["variants"][b]["beta_rmse_deg_per_outing"][outing] for b in ("zero", "integration"))
    ]
    invalid = {f"{c}, {e}": m["invalid_share"] for (c, e), m in pairs.items()}
    return {
        "B1": {"met": max(rmse.values()) <= 0.3, "rmse_deg": rmse},
        "B2": {"met": not worse, "worse_than_a_baseline": worse},
        "B3": {"met": min(cover.values()) >= 0.75, "coverage": cover},
        "B5": {"met": max(invalid.values()) == 0, "invalid_share": invalid},
    }


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--results", type=Path, default=ROOT / "results")
    ap.add_argument("--out", type=Path)
    ap.add_argument("--protocol", type=int, choices=PROTOCOLS, default=2)
    a = ap.parse_args()
    simulated, recorded = PROTOCOLS[a.protocol]
    sim = json.loads((a.results / f"{simulated}_heldout.json").read_text())["regimes"]
    data = {c: json.loads((a.results / f"{f}_heldout.json").read_text()) for c, f in recorded.items()}
    if a.protocol == 3:
        report: dict = {
            "ekf": {**simulation(sim, "ekf"), **recordings(data, "ekf")},
            "ekf_v1": simulation(sim, "ekf_v1"),
        }
        text = json.dumps(report, indent=1)
        if a.out:
            a.out.write_text(text + "\n", newline="\n")
        print(text)
        return
    report = {e: {**simulation(sim, e), **recordings(data, e)} for e in ("ekf", "ekf_v1")}
    h7 = {}
    for c, d in data.items():
        for s in ("", "_gnss"):
            new, old = d["variants"][f"ekf{s}"], d["variants"][f"ekf_v1{s}"]
            h7[f"{c}{s}"] = {
                "coverage_change": new["beta_coverage95"] - old["beta_coverage95"],
                "rmse_change_deg": new["beta_rmse_deg"] - old["beta_rmse_deg"],
            }
    ok = all(x["coverage_change"] > 0 and abs(x["rmse_change_deg"]) < 0.03 for x in h7.values())
    report["H7"] = {"supported": ok, **h7}
    text = json.dumps(report, indent=1)
    if a.out:
        a.out.write_text(text + "\n", newline="\n")
    print(text)


if __name__ == "__main__":
    main()
