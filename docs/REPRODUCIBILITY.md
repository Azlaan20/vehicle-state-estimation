# Reproducibility

Tested with Python 3.11 and 3.12 on Ubuntu (CI) and 3.11 on Windows 11.

```bash
git clone https://github.com/Azlaan20/vehicle-state-estimation.git
cd vehicle-state-estimation
pip install -r requirements-lock.txt && pip install --no-deps -e .   # exact versions
pytest -q
```

| Part | Command | Time on the test laptop |
|---|---|---|
| Original results | `python scripts/run_experiments.py --out out` | 2 minutes |
| compare | `python scripts/check_results.py out/results.json docs/figures/results.json --rel 0.02 --abs 0.002 --skip runtime` | - |
| Independent truth, held out | `python scripts/run_twotrack_benchmark.py --split heldout --out out/tt.json` | about 13 minutes, 11 processes |
| the same, small | add `--seeds 6 --regimes nominal` | about a minute |
| Recorded drives | `python scripts/download_revs.py`, then `python scripts/run_revs_benchmark.py --split heldout --out out/revs.json` | download 540 MB, then a few minutes |
| compare | `python scripts/check_results.py out/revs.json results/revs_heldout.json --skip step_us` | - |
| Second protocol | the commands at the end of [PROTOCOL_V2.md](PROTOCOL_V2.md), `python scripts/freeze.py` checks the frozen files | about 20 minutes, 9 processes |
| Fourth protocol | `python scripts/run_heading_benchmark.py --split heldout --out out/heading.json`. At commit `bf2133e` it gives `results/heading_heldout.json`. Now add `--config configs/heading_after_the_fact.json` for both versions | 1 minute, 5 processes |
| Figures | `python scripts/plot_benchmarks.py` | 1 minute |

CI runs the tests (with 25 s of recorded data), the original results, and a small part of the independent-truth benchmark. The full benchmarks run locally.

All random numbers come from the seed of the drive. Repeating a run reproduces the stored result. It is not a new held-out test, because these data have now been seen.

*Troubleshooting:* if a file is not found, pass `--data-dir`. If a checksum differs, delete the file and download it again. If memory is short, reduce `--workers`.
