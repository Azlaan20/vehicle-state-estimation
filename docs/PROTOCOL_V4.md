# Fourth protocol: heading calibrated on straights

Written and committed before the new estimator read any drive marked "held out" below. The [first](PROTOCOL.md), [second](PROTOCOL_V2.md) and [third protocol](PROTOCOL_V3.md) and their results stay as they are: **B1 was missed in all three.**

## What was learned, on development drives

1. With GNSS the sideslip error of the filter is its heading error. The eight-state filter lets the tyre model pull on the heading everywhere, also in hard corners, where the model is wrong by up to 2°.
2. The gyro alone keeps the heading within 0.1° to 0.24° over a segment of about 35 s, once a constant drift is removed. So the heading only has to be calibrated where the model is good.
3. The yaw rate is measured with an error that grows with the turning of the car (roll in corners, scale of the gyro). A scale state helps at Laguna Seca and not at Palm Beach.

The new estimator (`src/vse/heading.py`) has three states: heading minus integrated gyro, gyro bias and gyro scale. The tyre model's sideslip is a measurement whose noise grows with lateral acceleration and yaw rate.
It is an addition. The EKF and the UKF are unchanged, and only they work without GNSS and through a GNSS outage.

Its settings were chosen by random search (about 130 combinations) on the two development drives of Laguna Seca and the five of Palm Beach, then all noise terms were scaled together until the stated
interval fitted the errors. Four Ferrari drives were looked at as a check.

| Development drives | Eight-state filter with GNSS | New estimator |
|---|---|---|
| Corvette, Laguna Seca, 2 drives | 0.335° | 0.248° |
| Corvette, Palm Beach, 5 drives | 0.209° and 0.147° (3 and 2 drives) | 0.204° |
| Ferrari, Targa Sixty-Six, 7 drives | not run on these; 0.294° on the two held-out drives | 0.293° |

## Held out

Six drives of the Corvette at Laguna Seca and two of the Ferrari. **They are not fresh.** Earlier versions of the EKF were scored on them, and their results were known. Nothing in the new estimator was
chosen on them, but the idea came after seeing that B1 failed there. No further recording with a sideslip reference is freely available from this source.

| | Criterion | Limit |
|---|---|---|
| H1 | Sideslip RMSE with GNSS, per car | ≤ 0.30° (limit of B1) |
| H2 | Coverage of the 95 % interval, per car | ≥ 0.75 (limit of B3) |
| H3 | Mean half width of the interval, per car | ≤ 1.0° |
| H4 | Lower error than the eight-state filter with GNSS on the same samples, in at least 6 of the 8 drives | yes |

H1 and H2 are the GNSS halves of B1 and B3. **B1 and B3 without GNSS are not touched by this and stay missed.**

Reported without a limit: start again in every segment, the same noise everywhere, no gyro scale, the published tyre slope, and 0.05 m/s of independent noise on the GNSS velocity.

## Shared instruments

GNSS velocity, yaw rate and reference come from one GNSS/INS unit. The course is therefore almost the reference's own, and only the heading is estimated. With a separate receiver the result would be worse.

## Commands

```bash
python scripts/freeze.py --protocol 4
python scripts/run_heading_benchmark.py --split heldout --out results/heading_heldout.json
python scripts/evaluate_heading.py results/heading_heldout.json --out results/criteria_v4.json
```
