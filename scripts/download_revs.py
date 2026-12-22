"""Fetch the five recorded outings of the Revs dataset "2013 Targa Sixty-Six" and check them.

    python scripts/download_revs.py --data-dir data/revs

Source: https://purl.stanford.edu/yf219gg2055, Open Data Commons Attribution License 1.0, about 540 MB.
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
    manifest = json.loads((ROOT / "configs" / "revs_manifest.json").read_text())
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--data-dir", type=Path, default=ROOT / "data" / "revs")
    ap.add_argument("--verify-only", action="store_true")
    a = ap.parse_args()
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
