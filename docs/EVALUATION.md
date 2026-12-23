# Evaluation

| Evidence | What it can show | Section |
|---|---|---|
| Original simulation, same model in truth and filter | the code does what the theory says | 1 |
| Independent two-track truth, 30 held-out seeds per regime | consistency and limits when the model is wrong, still a simulation | 2 |
| Recorded drives of a real car | sideslip accuracy against a GNSS/INS unit | 3 |
| Second version, new seeds, another car and another track | whether the first result carries over | 8 |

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

## 8. Second protocol: uncertain vehicle data, a second car, a second track

[Protocol](PROTOCOL_V2.md), committed before scoring. Everything above stays as it was scored, including the missed criterion A4.

**The cause of A4.** The filter treated mass, centre of gravity and tyres as exact. When they were wrong, it explained the difference with its states and stayed certain. Now the filter carries the uncertainty of these data in its covariance without estimating them (a Schmidt-Kalman or "consider" filter).

[`criteria_v2.json`](../results/criteria_v2.json): **14 of 15 criteria met.**

| | Criterion | First version, new seeds | **Second version** | Met |
|---|---|---|---|---|
| A1 | nominal RMSE ≤ 0.25° | 0.15° | 0.22° | yes |
| A2 | nominal NEES 2 to 4, coverage ≥ 0.90 | 2.40, 0.94 | 2.33, 0.96 | yes |
| A3 | low friction, friction step ≤ 0.25° | 0.16°, 0.17° | 0.18°, 0.20° | yes |
| **A4** | coverage ≥ 0.80: wrong vehicle data, sensor errors, braking | **0.77**, **0.78**, 0.91 | 0.95, 0.85, 0.94 | **yes** |
| A5 | outage ≤ 0.30°, ≤ 2 m, recovers | 0.22°, 0.86 m, always | 0.29°, 0.84 m, always | yes, just |
| A6 | lost, late samples ≤ 1.10 × nominal | 0.95, 1.03 | 0.98, 1.04 | yes |
| A7 | outliers: with gate ≤ 0.75 × without | - | 0.19 | yes |
| A8 | invalid steps | 0 | 0 | yes |
| V1 | vehicle data further off than assumed: coverage ≥ 0.80 | 0.68 | 0.92 | yes |
| V2 | half width of the interval, nominal ≤ 0.50° | 0.30° | 0.41° | yes |
| V3 | wrong vehicle data: not worse than the first version | 0.33° | 0.22° | yes |
| **B1** | recordings ≤ 0.30° without and with GNSS | see below | see below | **no** |
| B2 | better than both baselines in each outing | yes | yes | yes |
| B3 | recordings: coverage ≥ 0.75 | **0.68** to 0.86 | 0.76 to 0.94 | yes, just |
| B5 | invalid steps | 0 | 0 | yes |

<p align="center"><img src="figures/benchmarks/second_version.png" width="820"></p>

*30 held-out seeds per regime. The price of honest intervals is a larger error when the vehicle data happen to be right.*

### Recorded drives

| | Ferrari 250 LM, Palm Beach, 22 Feb 2014 | Corvette Grand Sport, Laguna Seca, Aug 2013 |
|---|---|---|
| driven time above 10 m/s | 18 minutes in 2 outings | 16 minutes in 2 outings |
| always zero | 1.63° | 1.00° |
| **no GNSS, second version** | **0.53°** | **0.50°** |
| with GNSS, second version | 0.29° | 0.33° |
| no GNSS, first version | 0.56° | 0.50° |
| coverage, no GNSS | 0.93 | 0.76 |
| no GNSS, below 3 m/s² / above 7 m/s² | 0.32° / 0.77° | 0.25° / 0.87° |

**B1 is missed, and clearly.** The 0.15° of the first test came from 115 s with little sideslip. On harder and longer drives the error is three times as large, most of it above 7 m/s². The tyre curve is the likely reason: two parameters per axle cannot describe a 1960s race tyre near its limit. The Corvette used the tyre values identified on another track half a year earlier.

**H7 is not supported as written.** Coverage rises by 0.07 to 0.10 on both cars. The error changes by less than 0.03° in three cases and by 0.032° in the fourth, where it gets better.

### What this version does worse

- Without wrong vehicle data the error grows by 40 % (0.15° to 0.22°), and single drives reach 0.65°.
- Larger sensor errors are not covered by this method. The error grows from 0.42° to 0.48° and one drive reaches 2.6°.
- An outage of GNSS is only just inside the limit.
- On Laguna Seca one error in four still lies outside an interval that should hold 95 %.

## 9. Third protocol: six new drives, new seeds

[Protocol](PROTOCOL_V3.md), frozen before the files were read, scored once: [`criteria_v3.json`](../results/criteria_v3.json). **13 of 15 criteria met. B1 and B3 are missed.**

**Simulation, seeds 5000 to 5029:** all 11 criteria met. Nominal 0.21°, coverage 0.97. With wrong vehicle data 0.25° and coverage 0.93, the first version had 0.41° and 0.69.

**Corvette at Laguna Seca, six drives of 10 to 17 August 2013, 422,000 scored samples (70 minutes):**

| | Without GNSS | With GNSS | With GNSS, setting of version 2 | Limit |
|---|---|---|---|---|
| RMSE | **0.58°** (0.46° to 0.72° per drive) | **0.39°** (0.33° to 0.47°) | 0.42° | 0.30° |
| Coverage of the 95 % interval | **0.62** | **0.74** | 0.62 | 0.75 |
| RMSE with the reference offset of each drive removed | 0.55° | 0.34° | 0.37° | none |
| below 3 m/s² / above 7 m/s² | 0.32° / 0.95° | | | |
| always zero | 1.16° | | | |

<p align="center"><img src="figures/benchmarks/six_drives.png" width="700"></p>

- **B1 was expected to be missed without GNSS.** The [protocol](PROTOCOL_V3.md#what-was-learned-about-the-miss-on-drives-that-had-been-seen) gives the reason: even a direct fit of sideslip to the sensor signals reaches only 0.46° to 0.57° on unseen drives. A tuning that meets 0.30° on these files would be fitted to them.
- **B3 was met in the second test and is missed now.** Two drives gave 0.76, six give 0.62. The intervals describe errors of mass, centre of gravity and tyre stiffness. They do not describe a tyre curve of the wrong shape near the limit, and the bias of 0.25° shows such an error.
- **B2 is met:** better than always zero and than integration in all six drives.
- **The only change helped:** less weight for the lateral acceleration with GNSS lowers the error in all six drives, 0.42° to 0.39°, and lifts the coverage from 0.62 to 0.74.
- **Friction:** estimated from 3 m/s² upwards the error is 1.64°, held near the limit only 0.69°, fixed 0.58°. On this car friction must not be estimated.
- **EKF, UKF and the first version** differ by less than 0.01°.

**What follows.** The method works in simulation and is better than simple alternatives on a real car. The accuracy that was set as a goal is not reached with these sensors, and the stated uncertainty is too small on real data. Both stay open.

## 10. Review

No independent person has reviewed the protocol, the code or the interpretation yet.

## Fourth test: heading calibrated on straights

[Protocol](PROTOCOL_V4.md), committed before the run (`bf2133e`). Six drives of the Corvette and two of the Ferrari, all with GNSS. They had been scored before with other filters, so this is **not a fresh test**.

| | Criterion | Corvette, 6 drives | Ferrari, 2 drives | Met |
|---|---|---|---|---|
| H1 | RMSE ≤ 0.30° | **0.50°** (before: 0.39°) | 0.27° (before: 0.29°) | **no** |
| H2 | coverage ≥ 0.75 | 0.94 (before: 0.74) | 0.99 | yes |
| H3 | half width ≤ 1.0° | 0.65° | 0.75° | yes |
| H4 | better than the eight-state filter in ≥ 6 of 8 drives | 5 of 6 | 2 of 2 | yes |

| Drive | Eight-state filter | New estimator | With the later spin check |
|---|---|---|---|
| 10 August, 1 | 0.37° | 0.29° | 0.29° |
| 10 August, 2 | 0.34° | 0.30° | 0.30° |
| 11 August, 2 | 0.47° | 0.38° | 0.38° |
| 16 August | 0.39° | 0.37° | 0.37° |
| **17 August, 1** | 0.33° | **0.94°** | 0.28° |
| 17 August, 2 | 0.46° | 0.38° | 0.38° |
| Together | 0.39° | **0.50°** | 0.33° |

**What went wrong.** On 17 August the car spun and rolled backwards at up to 9 m/s. The course then points against the heading. The estimator took this for a wrong heading and changed its gyro scale to explain it.
Every corner afterwards was off. A check now leaves out such samples (`gate` in `HeadingTuning`), and two tests cover it. The right column was calculated **after the fact**, because one of these drives led to the check.
`gate=None` gives the scored values exactly.

**What still separates 0.33° from 0.30°.** The reference itself is off by about 0.1° in five of the six drives, seen while driving straight. Without this offset the error is 0.28°. Above 7 m/s² it is 0.44°, and the gyro
integrated over 35 s moves against the reference by 0.1° to 0.2°.

| Variant, Corvette, scored run | RMSE |
|---|---|
| Start again in every segment | 0.38° |
| No gyro scale | 0.37° |
| Same model noise everywhere | 0.50°, Ferrari 0.76° |
| Published tyre slope | 0.52° |
| 0.05 m/s of independent noise on the GNSS velocity | 0.51° |

The gyro scale helped on the development drives and did harm here. No further change was made, because every recording with a reference has now been used. **B1 stays missed**: 0.58° without GNSS and 0.39° with it for
the eight-state filter, 0.50° for the new one.
