# Evaluation protocol (written before the held-out runs)

This file was committed before any held-out result existed. The held-out sets are scored **once**; the result is kept whatever it is. If a result leads to a change, that set counts as development data from then on.

## Two separate questions

| | Part A: simulation study | Part B: recorded drives |
|---|---|---|
| Question | Is the filter correct and consistent when the vehicle is not the one it assumes? | Does it estimate sideslip on a real car? |
| Truth | Two-track model with 16 states, combined slip, load transfer, tyre relaxation (`vse.twotrack`). The estimator uses a single-track model with 3 dynamic states and does not see this code. | Sideslip of a dual-antenna GNSS/INS unit in the car. Measured, but not free of error |
| Development | seeds 0–11 | the three outings of 22 February 2013 |
| Held out | **seeds 1000–1029** (30 drives per regime) | **the two outings of 23 February 2013** |
| Settings | `configs/twotrack_benchmark.json` | `configs/revs_benchmark.json` |

All tyre parameters, noise settings and gates were chosen on development data only.

**What was already seen of the held-out recordings:** when the dataset was chosen, the duration, speed range, lateral acceleration and the percentiles of the reference sideslip of all five files were listed. No estimator was run on the two held-out files.

## Metrics

* Sideslip angle RMSE [deg] from 3 s after the start (Part A) and in the driving segments (Part B). This is the main metric.
* Errors of longitudinal and lateral speed and of yaw rate. In Part B the yaw rate is **not** scored, because the reference and the filter input come from the same unit.
* NEES of (vx, vy, yaw rate): for a consistent filter the mean is 3. The mean over the ensemble is compared at each time with the two-sided 95 % chi-square interval for the number of runs. A single run is never judged with these limits. Errors are correlated in time, so the number of effectively independent samples is reported too.
* NIS per sensor, divided by its number of components: 1 is ideal.
* Coverage: share of time in which the true sideslip lies inside the estimated 95 % interval.
* Friction error only while the lateral acceleration is high enough to identify friction, and only in Part A. The recordings have no friction reference.

## Hypotheses

* **H1** With independent truth, the tuning of the first version is overconfident: mean NEES above 9 in the nominal regime. The new settings bring it below 4.
* **H2** On low or changing friction, estimating friction at least halves the sideslip error of the filter with fixed friction.
* **H3** With wrong vehicle data (mass, centre of gravity, tyres) the filter with estimated friction is overconfident: coverage below 0.80.
* **H4** EKF and UKF differ by less than 0.05° in the nominal regime. The UKF brings no useful gain.
* **H5** On the recorded drives (dry asphalt, one tyre set), a fixed friction value gives a lower sideslip error than friction estimated from 3 m/s² lateral acceleration.
* **H6** On the recorded drives, integrating the accelerometer without a tyre model is worse than always reporting zero sideslip.

## Acceptance criteria

| | Criterion | Threshold |
|---|---|---|
| A1 | Nominal: sideslip RMSE, EKF, mean over seeds | ≤ 0.25° |
| A2 | Nominal: mean NEES and coverage, EKF | 2 to 4, and ≥ 0.90 |
| A3 | Low friction and friction step: sideslip RMSE, EKF | ≤ 0.25° each |
| A4 | Vehicle mismatch, sensor errors, braking in corners: coverage, EKF | ≥ 0.80 each |
| A5 | GNSS outage of 10 s: sideslip RMSE in the outage, position error at its end, position recovers in every run | ≤ 0.30°, ≤ 2 m, yes |
| A6 | Lost samples; late and jittered samples: sideslip RMSE | ≤ 1.10 × nominal |
| A7 | GNSS outliers: sideslip RMSE with gate / without gate | ≤ 0.75 |
| A8 | Runs with NaN or an invalid covariance | 0 |
| B1 | Sideslip RMSE, EKF without GNSS and with GNSS | ≤ 0.30° each |
| B2 | Sideslip RMSE below both simple baselines (always zero, integration), in each held-out outing | yes |
| B3 | Coverage, EKF without and with GNSS | ≥ 0.75 each |
| B4 | Sideslip RMSE with outages, 150 ms delay, sensor bias, 30 % IMU loss | ≤ 0.35° each |
| B5 | Steps with NaN or an invalid covariance | 0 |

A4 is **expected to be missed** for the vehicle mismatch: development showed a coverage of about 0.62 there. The criterion stays, because this is what a user of the estimate would need.

## Commands

```bash
python scripts/run_twotrack_benchmark.py --split heldout --out results/twotrack_heldout.json
python scripts/run_revs_benchmark.py --split heldout --out results/revs_heldout.json
```
