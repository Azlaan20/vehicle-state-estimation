# Security

This is offline research software. It opens no network port and processes local files.

- **Untrusted data.** MAT files are read with SciPy, and shapes and values are checked. Only read recordings from a source you trust, and compare the checksums in `configs/revs_manifest.json`.
- **Network.** Only `scripts/download_revs.py` uses the network. It reads one public archive and checks SHA-256.
- **Dependencies.** `requirements-lock.txt` pins versions with hashes. CI runs `pip-audit` on it. GitHub Actions are pinned to commits.
- **Accepted finding (22 December 2026).** CVE-2026-137940 in Pillow (a dependency of Matplotlib): a crafted image can crash `ImageMath` division.
  The fix is merged and planned for Pillow 13.1.0 (2 January 2027), which was not released on 28 December 2026. This project does not use `ImageMath`, which CI checks, and does not open images. The audit ignores only this entry. Remove the exception once a fix is out.
- **Confidential data.** The project holds no team, employer or personal data.
- **Safety.** The code is not meant for use in a vehicle. With wrong vehicle data the stated uncertainty is too small, see [EVALUATION.md](docs/EVALUATION.md).

Please report a problem through GitHub's private vulnerability reporting for this repository, or open an issue if it is not sensitive.
