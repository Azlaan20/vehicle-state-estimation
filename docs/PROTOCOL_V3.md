# Third protocol: six new drives and new simulation seeds

Written and committed before any estimator, and any program of this project, read the six files named below. [First](PROTOCOL.md) and [second protocol](PROTOCOL_V2.md) and their results stay as they are: **B1 was missed there on both cars.**

## What was learned about the miss, on drives that had been seen

1. **Without GNSS the sensors do not carry enough information for 0.30°.** Slip of the rear axle was fitted to lateral and longitudinal acceleration, yaw rate, speed and steering, with up to 16 free terms, on all drives of a car but one, and tested on the one left out. The error stays at 0.48° (Ferrari, 9 drives) and 0.56° (Corvette, 7 drives). Adding short integration of the acceleration gives 0.46° and 0.57°. The filter has 0.53° and 0.50°. A better tyre curve therefore cannot reach the limit. **B1 without GNSS is expected to be missed again.**
2. **The reference has an error of its own.** When the car drives straight, the reference sideslip should be close to zero. It is between -0.18° and +0.11°, constant within a drive and different from drive to drive. The likely cause is how the two antennas are aligned in the car. With a limit of 0.30° this matters.
3. **With GNSS the filter trusted its tyre model too much.** Weighting the lateral acceleration less (6 instead of 1.4 m/s²) gave 0.37° instead of 0.39° on one Corvette drive and 0.29° instead of 0.31° on two Ferrari drives. This is the only change in this version, and only for use with GNSS.

Tried and dropped: more process noise on the lateral speed, less noise on the GNSS velocity, a correction for body roll.

## Data

| | Part A, simulation | Part B, recordings |
|---|---|---|
| Development | all seeds used before | all recordings used before |
| **Held out** | **seeds 5000-5029**, 30 drives per regime | **six drives of the Corvette Grand Sport at Laguna Seca, 10 to 17 August 2013** |
| Settings | `configs/twotrack_benchmark_v3.json` | `configs/revs_monterey_v3.json` |

The filter for Part A is unchanged, so Part A is a repetition on new seeds. The drives of Part B are the remaining ones of the event of which two drives were used in the second protocol: same car, same track, same week. *Already seen of the new files:* names and sizes.

## Acceptance criteria

A1 to A8, V1 to V3, B1, B2, B3 and B5 with the limits of the [second protocol](PROTOCOL_V2.md#acceptance-criteria). For V3 the first version runs on the same drives. No limit was changed.

Reported in addition, without a limit:

- B1 with the reference offset of each drive removed. **This does not replace B1.**
- Friction held fixed, estimated above 3 m/s² or above 8 m/s² lateral acceleration, and in the simulation estimated always.
- The first version of the filter and the UKF.

## Shared instruments

Yaw rate, accelerations, GNSS position and velocity and the reference come from one GNSS/INS unit. With GNSS the filter receives a velocity that the reference also uses, only the heading is its own. So B1 with GNSS says little about a car with a separate, cheaper receiver. Steering and wheel speed have their own sensors.

## Commands

```bash
python scripts/download_revs.py --event revs_monterey_2 --data-dir data/monterey
python scripts/run_twotrack_benchmark.py --config configs/twotrack_benchmark_v3.json --split heldout --out results/twotrack_v3_heldout.json
python scripts/run_revs_benchmark.py --config configs/revs_monterey_v3.json --data-dir data/monterey --split heldout --out results/monterey_v3_heldout.json
python scripts/evaluate_v2.py --protocol 3 --out results/criteria_v3.json
```
