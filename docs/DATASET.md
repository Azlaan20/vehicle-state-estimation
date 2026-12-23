# Data

## Recorded drives: Revs Vehicle Dynamics Database

| | |
|---|---|
| Publisher | J. C. Kegelman, L. K. Harbott, J. C. Gerdes (2016), Revs Program at Stanford |
| Title | 2013 Targa Sixty-Six, Revs Vehicle Dynamics Database, Stanford Digital Repository |
| Identifier | [purl.stanford.edu/yf219gg2055](https://purl.stanford.edu/yf219gg2055) |
| Paper | J. C. Kegelman, L. K. Harbott, J. C. Gerdes, "Insights into vehicle trajectories at the handling limits: analysing open data from race car drivers", *Vehicle System Dynamics* 55(2), 191–207, 2017, [doi:10.1080/00423114.2016.1249893](https://doi.org/10.1080/00423114.2016.1249893) |
| Licence | [ODC-By 1.0](https://opendatacommons.org/licenses/by/1-0/), use and redistribution with attribution |
| Used here | all 5 files, 540 MB, downloaded 22 December 2026 |
| Checksums | SHA-256 and size in [`configs/revs_manifest.json`](../configs/revs_manifest.json) |

**Vehicle.** A 1963 Corvette Grand Sport race car, driven at Palm Beach International Raceway. It is not a Formula Student car. No Formula Student or team data is used in this project.

| Signal | Used as | Source in the car |
|---|---|---|
| steering angle | input | sensor on the steering |
| wheel pulses, rear right and front left | speed measurement | one pulse per revolution |
| yaw rate, longitudinal and lateral acceleration | measurement | GNSS/INS unit |
| position, velocity | optional measurement, reduced to 10 Hz | GNSS/INS unit |
| sideslip, heading, velocity | **reference** | the same GNSS/INS unit |

**The reference is measured, but not independent of every input.** Sideslip and the inertial signals come from one dual-antenna unit. A common error, for example of its mounting angle,
would stay hidden. Without GNSS input the filter shares only yaw rate and accelerations with the reference, and that is the main result. With GNSS input the comparison is weaker.
The heading accuracy of such units is about 0.06°, so sideslip differences near 0.1° are at the limit of what the reference can show.

**Findings in the data**

- The front right wheel signal has no usable pulses.
- The dataset states a tyre circumference of 1.87 m. The pulses fit 1.967 m, and that value is used.
- Lateral acceleration contains gravity from roll and road bank, like a sensor fixed to the body.
- The yaw inertia is not published. $I_z = m\,l_f\,l_r$ is an assumption.
- Friction, wheel loads and tyre forces were not measured.

**Split.** Development: three outings of 22 February 2013. Held out: two outings of 23 February 2013. Only parts of at least 20 s above 10 m/s are scored: 319 s in development and
**only 115 s in the held-out set**. Same car, same track, dry road, one driver team.

## Second protocol: two more events of the same database

| | 2014 Targa Sixty-Six | 2013 Monterey Motorsports Reunion |
|---|---|---|
| Publisher | J. C. Kegelman, L. K. Harbott, J. C. Gerdes (2016), Revs Program at Stanford | the same |
| Identifier | [purl.stanford.edu/hd122pw0365](https://purl.stanford.edu/hd122pw0365) | [purl.stanford.edu/tt103jr6546](https://purl.stanford.edu/tt103jr6546) |
| Licence | ODC-By 1.0 | ODC-By 1.0 |
| Car | 1965 Ferrari 250 LM | 1963 Corvette Grand Sport |
| Track | Palm Beach International Raceway | Laguna Seca |
| Checksums | [`revs_2014_manifest.json`](../configs/revs_2014_manifest.json) | [`revs_monterey_manifest.json`](../configs/revs_monterey_manifest.json) |
| Development | 7 outings of 21 February 2014 | none, settings of 2013 |
| Held out | 2 outings of 22 February 2014 | 2 outings, 11 and 15 August 2013 |

The Ferrari has a continuous wheel speed signal at the front left. Its tyre values were identified on the development day only.

**Third protocol:** the six other Corvette files of the same 2013 event, 10 to 17 August, all held out ([`revs_monterey_2_manifest.json`](../configs/revs_monterey_2_manifest.json)). The settings were not changed for them.

`tests/fixtures/revs_25s.mat` is a 25 s extract of a development outing for the tests, see its [README](../tests/fixtures/README.md).

```bash
python scripts/download_revs.py --data-dir data/revs
```

## Simulated drives

| | Original (`simulate.py`) | Independent truth (`twotrack.py`) |
|---|---|---|
| Structure | the same single-track model as the estimator | two-track, 16 states |
| Use | theory check, results of version 0.1.0 | consistency, mismatch and fault tests |
| Randomness | sensor noise | manoeuvres, friction, vehicle parameters, sensor errors |

All vehicle parameters are generic values for a car of Formula Student size. They do not describe a real car.
