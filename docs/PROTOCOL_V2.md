# Second protocol: uncertain vehicle data, a second car and a second track

Written and committed before any estimator was run on the held-out sets named below. The [first protocol](PROTOCOL.md) and its result stay as they are: **A4 was missed** (coverage 0.72 instead of 0.80 with wrong vehicle data).

## What changed in the filter

Mass, yaw inertia, tyre stiffness, centre of gravity and steering offset can be declared uncertain (`FilterTuning.consider`). This is a Schmidt-Kalman filter: the uncertain values are part of the covariance and change the gain, but they are never estimated. The filter then knows that its vehicle model can be wrong. The equations of motion are the same, and without the option the filter gives the old result.

| | Standard deviation |
|---|---|
| mass, yaw inertia | 10 %, 13 % |
| tyre stiffness front, rear | 16 %, 14 % |
| centre of gravity, steering offset | 3.5 cm, 0.002 rad |

These values are about the standard deviations of the ranges in the regime "vehicle mismatch". **A filter that is told how wrong its data are has an advantage.** The new regime V1 therefore uses errors about 1.7 times as large as assumed.

In the simulation the assumed accelerometer noise also rises from 0.7 to 1.0 m/s². For the recordings all other settings stay.

Tried on development data and dropped: more process noise without the new states (coverage 0.80, but no real knowledge of the cause), smaller uncertainties, less accelerometer noise, faster friction.

## Data

| | Part A, simulation | Part B, recordings |
|---|---|---|
| Development | seeds 0–11 and 200–211; the old held-out seeds 1000–1029 have been seen as well | 2013 Corvette recordings; **Ferrari 250 LM, seven outings of 21 February 2014**, used for its tyre values |
| **Held out** | **seeds 3000–3029**, 30 drives per regime | **C1: Ferrari 250 LM, two outings of 22 February 2014.** **C2: Corvette at Laguna Seca, two outings of August 2013** |
| Settings | `configs/twotrack_benchmark_v2.json` | `configs/revs_ferrari.json`, `configs/revs_monterey.json` |

C1 is another car on the known track. C2 is the known car on another track, half a year later, with hills. For C2 **nothing was adjusted**, tyres and settings are those of 2013. *Already seen of the held-out files:* names of the signals, duration, and top speed.

## Acceptance criteria

A1 to A8 and B1 to B5 are the criteria and limits of the first protocol. V1 to V3 are new.

| | Criterion, EKF with uncertain vehicle data | Threshold |
|---|---|---|
| A1 | nominal: sideslip RMSE, mean over seeds | ≤ 0.25° |
| A2 | nominal: mean NEES; coverage | 2 to 4; ≥ 0.90 |
| A3 | low friction, friction step: sideslip RMSE | ≤ 0.25° each |
| A4 | vehicle mismatch, sensor errors, braking in corners: coverage | ≥ 0.80 each |
| A5 | GNSS outage of 10 s: RMSE in the outage; position error at its end; recovery | ≤ 0.30°; ≤ 2 m; every run |
| A6 | lost samples; late samples: RMSE | ≤ 1.10 × nominal |
| A7 | GNSS outliers: RMSE with gate / without | ≤ 0.75 |
| A8 | invalid steps | 0 |
| V1 | vehicle data further off than assumed: coverage | ≥ 0.80 |
| V2 | sharpness: mean half width of the 95 % interval, nominal | ≤ 0.50° |
| V3 | vehicle mismatch: sideslip RMSE not worse than the old filter on the same drives | yes |
| B1 | recordings: sideslip RMSE without and with GNSS, C1 and C2 | ≤ 0.30° each |
| B2 | better than "always zero" and integration in each outing | yes |
| B3 | coverage without and with GNSS, C1 and C2 | ≥ 0.75 each |
| B5 | invalid steps | 0 |

B4 (added faults) is not repeated.

V2 is there because an interval can always be made to cover by making it wide.

**Hypothesis H7.** On the recordings the new filter covers more than the old one, and its RMSE differs by less than 0.03°.

**Expected weaknesses, from development data.**

- **B1 will probably be missed for the Ferrari.** The development drives give 0.43° without GNSS, most of it from hard cornering, whatever tyre values are used. Outings differ from 0.3° to 0.5°. The limit stays.
- With correct vehicle data the filter becomes less accurate, because it trusts its model less: 0.18° instead of 0.13° in the nominal case, single drives up to 0.5°.
- With larger sensor errors the mean error grows from 0.30° to 0.47°, and one drive reached 2.8°. The coverage there is only just above the limit (0.84). Uncertain vehicle data do not help against wrong sensors.

## Commands

```bash
python scripts/download_revs.py --event revs_2014 --data-dir data/targa2014
python scripts/download_revs.py --event revs_monterey --data-dir data/monterey
python scripts/run_twotrack_benchmark.py --config configs/twotrack_benchmark_v2.json --split heldout --out results/twotrack_v2_heldout.json
python scripts/run_revs_benchmark.py --config configs/revs_ferrari.json --data-dir data/targa2014 --split heldout --out results/ferrari_heldout.json
python scripts/run_revs_benchmark.py --config configs/revs_monterey.json --data-dir data/monterey --split heldout --out results/monterey_heldout.json
python scripts/evaluate_v2.py
```
