# Evaluation

| Evidence | What it can show | Section |
|---|---|---|
| Original simulation, same model in truth and filter | the code does what the theory says | 1 |
| Independent two-track truth, 30 held-out seeds per regime | consistency and limits when the model is wrong, still a simulation | 2 |
| Recorded drives of a real car | sideslip accuracy against a GNSS/INS unit | 3 |

Splits, hypotheses and thresholds were committed first ([protocol](PROTOCOL.md)). Each held-out set was scored once, and nothing was changed afterwards.

## 1. Original simulation

Unchanged and reproduced exactly: [`results.json`](figures/results.json). These numbers (0.08° to 0.11° sideslip error) come from a filter that knows the structure of the truth. **They are not a forecast for a real car.**

## 2. Independent truth

[`twotrack_heldout.json`](../results/twotrack_heldout.json), seeds 1000 to 1029, mean over 30 drives of 30 s, EKF with estimated friction.

| Regime | Sideslip RMSE | 95 % interval over seeds | Fixed friction | NEES (ideal 3) | Coverage |
|---|---|---|---|---|---|
| nominal | 0.13° | 0.12 to 0.15 | 0.12° | 2.1 | 0.96 |
| low friction (0.5 to 0.9) | 0.17° | 0.15 to 0.19 | 0.81° | 1.8 | 0.98 |
| friction step | 0.17° | 0.15 to 0.19 | 0.51° | 2.4 | 0.95 |
| **wrong mass, inertia, centre of gravity, tyres** | **0.32°** | 0.25 to 0.40 | 0.21° | **5.0** | **0.72** |
| larger sensor bias and scale errors | 0.29° | 0.20 to 0.43 | 0.16° | 8.2 | 0.82 |
| braking and accelerating in corners | 0.19° | 0.17 to 0.21 | 0.14° | 3.3 | 0.94 |
| little excitation | 0.05° | 0.05 to 0.06 | 0.05° | 1.2 | 1.00 |
| GNSS outage of 10 s | 0.17° | 0.14 to 0.20 | 0.12° | 2.8 | 0.97 |
| 30 % of IMU and GNSS samples lost | 0.13° | 0.12 to 0.14 | 0.12° | 2.0 | 0.97 |
| 2 ms jitter, GNSS 150 ms late | 0.14° | 0.12 to 0.15 | 0.12° | 2.5 | 0.97 |
| 5 % GNSS outliers | 0.16° | 0.12 to 0.23 | - | 2.3 | 0.96 |
| wrong start (2 m/s, 20°, 1.4 m) | 0.14° | 0.12 to 0.16 | - | 2.2 | 0.96 |

<p align="center"><img src="figures/benchmarks/regimes.png" width="820"></p>

*Held-out seeds. With the right friction value, fixing it is as good or better. With a wrong one it fails.*

<p align="center"><img src="figures/benchmarks/nees_over_time.png" width="820"></p>

*NEES over time. The green band is valid only for the mean over the 30 runs. Left: mostly inside or below, so the filter is a little too cautious. Right: above, so it is too confident.*

<p align="center"><img src="figures/benchmarks/outage.png" width="720"></p>

*One simulated drive with a GNSS outage. The IMU innovations stay far below 1, because the assumed accelerometer noise also covers roll and model errors.*

**Worst cases.** The mean hides single drives: with larger sensor errors one drive reached 2.1° sideslip RMSE, with GNSS outliers one reached 1.0°.

## 3. Recorded drives

[`revs_heldout.json`](../results/revs_heldout.json): two outings of 23 February 2013, four parts, **115 s in total**, 1963 Corvette Grand Sport.

| Estimator | Held out | Development | Held-out coverage |
|---|---|---|---|
| **EKF, fixed friction, no GNSS (primary)** | **0.153°** | 0.224° | 0.93 |
| EKF, fixed friction, with GNSS | 0.147° | 0.209° | 0.94 |
| UKF, fixed friction, no GNSS | 0.155° | 0.227° | 0.93 |
| friction estimated above 8 m/s², no GNSS | 0.155° | 0.251° | 0.95 |
| friction estimated above 3 m/s², no GNSS | 0.498° | 0.663° | 0.98 |
| always zero | 0.318° | 0.381° | - |
| integration of the accelerometer | 6.40° | 6.52° | - |

<p align="center"><img src="figures/benchmarks/recorded_drive.png" width="780"></p>
<p align="center"><img src="figures/benchmarks/recorded_summary.png" width="640"></p>

Read this with care:

- **The sideslip was small,** at most 1.3° in the held-out parts. Always answering "zero" already gives 0.32°. The filter halves that error, but behaviour at large sideslip is not shown.
- The held-out set was easier than the development set: every estimator is better there. That is not a sign of generalisation.
- The tyre parameters were identified on the same car one day earlier. Another car needs its own identification.
- The reference shares its yaw rate and accelerations with the filter input ([DATASET.md](DATASET.md)).

**Faults added to the recordings** (EKF, held out): GNSS outages of 10 s every 40 s 0.150° (position up to 1.7 m off), GNSS 150 ms late 0.152°, gyro bias 0.5°/s 0.153°, accelerometer bias 0.3 m/s² 0.158°, 30 % IMU loss 0.157°.

## 4. Hypotheses

| | Result |
|---|---|
| H1 the original tuning is overconfident on independent truth | supported: NEES 92 against 2.1 with the new settings |
| H2 estimating friction halves the error on low or changing friction | supported: 0.17° against 0.81° and 0.51° |
| H3 wrong vehicle data makes the filter overconfident | supported: coverage 0.72 |
| H4 EKF and UKF differ by less than 0.05° | supported: 0.132° and 0.133°. **No reason to prefer the UKF for accuracy** |
| H5 on the recordings, fixed friction beats friction estimated from 3 m/s² | supported: 0.15° against 0.50° |
| H6 on the recordings, integration is worse than "zero" | supported: 6.4° against 0.32° |

**H2 and H5 belong together.** Friction estimation pays off when friction really changes *and* the tyre curve is known. On the real car the friction estimate fell to 0.22 (5th percentile) on dry
asphalt, because the filter used friction to explain small errors of the tyre model.

## 5. Acceptance criteria

| | Criterion | Result | Met |
|---|---|---|---|
| A1 | nominal sideslip RMSE ≤ 0.25° | 0.132° | yes |
| A2 | nominal NEES 2 to 4, coverage ≥ 0.90 | 2.14, 0.96 | yes, close to the lower limit |
| A3 | low friction, friction step ≤ 0.25° | 0.166°, 0.171° | yes |
| **A4** | coverage ≥ 0.80 for wrong vehicle data, sensor errors, braking | **0.72**, 0.82, 0.94 | **no** |
| A5 | outage: ≤ 0.30°, ≤ 2 m, recovers | 0.19°, 0.87 m, always | yes |
| A6 | lost and late samples ≤ 1.10 × nominal | 0.95, 1.03 | yes |
| A7 | outliers: with gate ≤ 0.75 × without | 0.24 | yes |
| A8 | invalid steps | 0 | yes |
| B1 | recorded RMSE ≤ 0.30° without and with GNSS | 0.153°, 0.147° | yes |
| B2 | better than both baselines in each outing | yes | yes |
| B3 | coverage ≥ 0.75 | 0.93, 0.94 | yes |
| B4 | added faults ≤ 0.35° | at most 0.158° | yes |
| B5 | invalid steps | 0 | yes |

A4 was expected to fail. The filter does not know that its vehicle data can be wrong, so its uncertainty must not be used as a safety margin when mass or tyres have changed.

## 6. Run time

About 0.96 ms (EKF) and 0.76 ms (UKF) per filter step in Python on a laptop, while several processes ran at the same time. A step is 10 ms in the simulation and 5 to 10 ms for the
recordings. The 95th percentile reached 5 ms under this load. No embedded target was tested.

## 7. Not validated with measured data

Friction estimate, yaw inertia, tyre forces, wheel loads, large sideslip, wet road, asynchronous behaviour of real sensors, and a Formula Student car.

No independent person has reviewed the protocol, the code or the interpretation yet.
