"""Criteria H1 to H4 of docs/PROTOCOL_V4.md.

python scripts/evaluate_heading.py results/heading_heldout.json --out results/criteria_v4.json
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OLD = {"monterey": "monterey_v3_heldout.json", "ferrari": "ferrari_heldout.json"}


def criteria(result: dict, old: dict[str, dict]) -> dict:
    cars = {k: v["heading"] for k, v in result["groups"].items()}
    better = {
        drive: (m["beta_rmse_deg"], old[car]["variants"]["ekf_gnss"]["beta_rmse_deg_per_outing"][drive])
        for car, c in cars.items()
        for drive, m in c["per_drive"].items()
    }
    values = lambda key: {car: c[key] for car, c in cars.items()}
    rmse, cover, width = values("beta_rmse_deg"), values("beta_coverage95"), values("half_width95_deg")
    wins = sum(new < before for new, before in better.values())
    return {
        "H1": {"met": max(rmse.values()) <= 0.30, "rmse_deg": rmse},
        "H2": {"met": min(cover.values()) >= 0.75, "coverage": cover},
        "H3": {"met": max(width.values()) <= 1.0, "half_width_deg": width},
        "H4": {"met": wins >= 6, "better_in": wins, "drives_new_and_eight_state": better},
    }


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("result", type=Path)
    ap.add_argument("--out", type=Path)
    a = ap.parse_args()
    old = {k: json.loads((ROOT / "results" / f).read_text()) for k, f in OLD.items()}
    res = criteria(json.loads(a.result.read_text()), old)
    text = json.dumps(res, indent=1) + "\n"
    if a.out:
        a.out.write_text(text, newline="\n")
    print(text)


if __name__ == "__main__":
    main()
