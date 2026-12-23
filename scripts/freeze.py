"""Fingerprint of everything that decides a held-out result: code, settings, protocol, data and locked packages.

python scripts/freeze.py --write     before the held-out run
python scripts/freeze.py             afterwards: fails if one of the files is no longer the same
"""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
LATER = {"src/vse/heading.py"}  # added after the third protocol, not used by it
V4 = (
    "docs/PROTOCOL_V4.md",
    "configs/heading_benchmark.json",
    "configs/revs_*.json",
    "requirements-lock.txt",
    "scripts/run_heading_benchmark.py",
    "scripts/evaluate_heading.py",
    "src/vse/datasets/*.py",
    "src/vse/heading.py",
    "src/vse/replay.py",
    "src/vse/model.py",
)
V3 = (
    "docs/PROTOCOL_V3.md",
    "configs/twotrack_benchmark_v3.json",
    "configs/revs_monterey_v3.json",
    "configs/revs_monterey_2_manifest.json",
    "requirements-lock.txt",
    "scripts/run_twotrack_benchmark.py",
    "scripts/run_revs_benchmark.py",
    "src/vse/**/*.py",
)


# The release number was raised after the run. It is the only accepted difference.
RELEASE = (b'__version__ = "0.4.0"', b'__version__ = "0.3.0"')


def fingerprint(files: tuple[str, ...], leave_out: set[str]) -> dict[str, str]:
    found = {p for pattern in files for p in ROOT.glob(pattern)}
    paths = sorted(p for p in found if p.relative_to(ROOT).as_posix() not in leave_out)
    # line endings are normalised, so a Windows checkout gives the same values
    return {
        p.relative_to(ROOT).as_posix(): hashlib.sha256(
            p.read_bytes().replace(b"\r\n", b"\n").replace(*RELEASE)
        ).hexdigest()
        for p in paths
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--write", action="store_true")
    ap.add_argument("--protocol", type=int, choices=[3, 4], default=3)
    a = ap.parse_args()
    now = fingerprint(V4, set()) if a.protocol == 4 else fingerprint(V3, LATER)
    target = ROOT / "configs" / f"freeze_v{a.protocol}.json"
    if a.write:
        target.write_text(json.dumps(now, indent=1) + "\n", newline="\n")
        return 0
    old = json.loads(target.read_text())
    changed = sorted(k for k in old.keys() | now.keys() if old.get(k) != now.get(k))
    print("\n".join(f"changed since the freeze: {k}" for k in changed) or f"{len(old)} files as frozen")
    return 1 if changed else 0


if __name__ == "__main__":
    sys.exit(main())
