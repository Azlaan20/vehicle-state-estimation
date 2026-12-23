"""Fetch recorded outings of the Revs Vehicle Dynamics Database and check them.

    python scripts/download_revs.py --data-dir data/revs                                        # 2013 Targa, 540 MB
    python scripts/download_revs.py --event revs_2014 --data-dir data/targa2014                 # Ferrari, 1.3 GB
    python scripts/download_revs.py --event revs_monterey --data-dir data/monterey              # Laguna Seca, 590 MB
    python scripts/download_revs.py --event revs_monterey_2 --data-dir data/monterey            # six more drives, 2.7 GB

Sources: the addresses in configs/revs*_manifest.json, Open Data Commons Attribution License 1.0.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        while block := f.read(1 << 20):
            h.update(block)
    return h.hexdigest()


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--data-dir", type=Path, default=ROOT / "data" / "revs")
    ap.add_argument("--verify-only", action="store_true")
    ap.add_argument("--event", choices=["revs", "revs_2014", "revs_monterey", "revs_monterey_2"], default="revs")
    a = ap.parse_args()
    manifest = json.loads((ROOT / "configs" / f"{a.event}_manifest.json").read_text())
    a.data_dir.mkdir(parents=True, exist_ok=True)
    bad = []
    for name, info in manifest["files"].items():
        target = a.data_dir / name
        if not a.verify_only and not (target.exists() and target.stat().st_size == info["bytes"]):
            part = target.with_suffix(".part")
            request = urllib.request.Request(manifest["base_url"] + name, headers={"User-Agent": "dataset-download"})
            with urllib.request.urlopen(request, timeout=60) as r, part.open("wb") as f:
                while block := r.read(1 << 20):
                    f.write(block)
            part.replace(target)
        ok = target.exists() and sha256(target) == info["sha256"]
        print(f"{name}: {'ok' if ok else 'MISSING OR CHANGED'}")
        if not ok:
            bad.append(name)
    if bad:
        raise SystemExit(f"checksum failed: {', '.join(bad)}")


if __name__ == "__main__":
    main()
