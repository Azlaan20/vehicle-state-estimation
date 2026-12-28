# Vehicle State & Road-Friction Estimation for a Formula Student Car

[![CI](https://github.com/Azlaan20/vehicle-state-estimation/actions/workflows/ci.yml/badge.svg)](https://github.com/Azlaan20/vehicle-state-estimation/actions/workflows/ci.yml)
![python](https://img.shields.io/badge/python-3.11%2B-blue) ![license](https://img.shields.io/badge/license-MIT-green)

The sideslip angle β tells a vehicle controller how close the car is to the limit, but no affordable sensor measures it.
This project estimates **β, yaw rate, gyro bias and the tyre–road friction coefficient μ** jointly from the sensors
a Formula Student car actually carries: IMU (100 Hz), wheel speeds, steering angle and GNSS (10 Hz).

It compares an **Extended Kalman Filter** and an **Unscented Kalman Filter** built on a nonlinear single-track model with
**Pacejka Magic-Formula tyres**, and checks them with **Monte Carlo NEES consistency tests**, a **GNSS outage** and
**tyre-model mismatch**.

The filters are also tested against an independent two-track truth model and on recorded drives of two real cars. The results are less flattering than the
first simulation, and they show where the method stops working.

**New in 0.3:** the filter knows that its vehicle data can be wrong. Its intervals now hold what they promise in simulation, and a second car and a second track show that the error on real drives is larger than first measured.

**New in 0.5:** a second estimator for cars with GNSS. It lowers the error in 7 of 8 recorded drives, but the limit on the race car is [missed again](docs/EVALUATION.md#fourth-test-heading-calibrated-on-straights).

## At a glance

| | |
|---|---|
| **Goal** | Estimate how much a car slides and how slippery the road is, using only standard car sensors |
| **My role** | Solo project, developed with AI-assisted programming tools |
| **Result** | All limits met in simulation. On six drives of a real race car the sideslip error was 0.58° without GNSS and 0.39° with it, the target of 0.30° was missed. The newer estimator reached 0.27° on a second car, but 0.50° on the first |
| **What I learned** | The unscented Kalman filter, and how it compares with the extended one on the same data |
| **Technology stack** | Python, NumPy, SciPy, GitHub Actions |

## Third test: six new drives

[Protocol](docs/PROTOCOL_V3.md) committed before scoring, scored once: **13 of 15 criteria met**. Details: [evaluation](docs/EVALUATION.md#9-third-protocol-six-new-drives-new-seeds).

| Corvette, Laguna Seca, 70 minutes in 6 drives | Without GNSS | With GNSS | Limit |
|---|---|---|---|
| sideslip RMSE (always zero: 1.16°) | **0.58°, missed** | **0.39°, missed** | 0.30° |
| the 95 % interval holds | **62 %, missed** | **74 %, missed** | 75 % |

In simulation all 11 criteria are met again on new seeds. On the real car the filter is better than both simple methods in each drive, but it is neither as accurate nor as sure as it says. Better tyre curves would not reach the limit without GNSS: a direct fit of sideslip to the sensor signals still had 0.46° to 0.57° error on drives it had not seen.

<p align="center"><img src="docs/figures/benchmarks/six_drives.png" width="700"></p>

## Results of the second version

[Protocol](docs/PROTOCOL_V2.md) committed before scoring, scored once: **14 of 15 criteria met**. Details: [evaluation](docs/EVALUATION.md#8-second-protocol-uncertain-vehicle-data-a-second-car-a-second-track).

| Held-out test | First version | **Second version** | Limit |
|---|---|---|---|
| Wrong mass, centre of gravity and tyres: coverage of the 95 % interval | 0.77 | **0.95** | 0.80 |
| the same: sideslip RMSE | 0.33° | **0.22°** | - |
| Correct vehicle data: sideslip RMSE | **0.15°** | 0.22° | 0.25° |
| **Ferrari 250 LM on track, no GNSS** (always zero: 1.63°) | 0.56° | **0.53°: limit missed** | 0.30° |
| **Corvette on a second track, no GNSS** (always zero: 1.00°) | 0.50° | **0.50°: limit missed** | 0.30° |
| both with GNSS | 0.32°, 0.36° | 0.29°, 0.33° | 0.30° |

<p align="center"><img src="docs/figures/benchmarks/second_version.png" width="760"></p>

The 0.15° on recorded drives in the next table came from 115 s with little sideslip. It does not carry over to harder driving.

## Results of the first version on independent truth and on recorded drives

Settings and thresholds were committed before scoring ([protocol](docs/PROTOCOL.md)). Each held-out set was scored once. Details: [evaluation](docs/EVALUATION.md).

| Held-out test | Result | Limit |
|---|---|---|
| Recorded drives, 1963 Corvette race car, sideslip RMSE without GNSS | **0.15°** (always zero: 0.32°, integration: 6.4°) | 0.30° |
| Two-track truth, 30 seeds, nominal | 0.13°, NEES 2.1, coverage 0.96 | 0.25°, 2 to 4, 0.90 |
| Friction step | 0.17° (fixed friction: 0.51°) | 0.25° |
| **Wrong mass, centre of gravity and tyres** | 0.32°, **coverage 0.72: limit missed** | coverage 0.80 |
| Original tuning on the new truth | 0.71°, NEES 92 instead of 3 | - |

- **Estimating friction can hurt.** It helps when friction changes and the tyre curve is known. On the recorded drives it made sideslip worse (0.50° instead of 0.15°) unless it was limited to more than 8 m/s² lateral acceleration.
- **EKF and UKF are equally accurate** in all these tests.
- **Limits of the evidence.** The held-out recordings are 115 s long, on dry road, with at most 1.3° sideslip. The reference is a GNSS/INS unit that also supplies the inertial signals. There is no friction reference.

<p align="center"><img src="docs/figures/benchmarks/recorded_drive.png" width="760"></p>

*Held-out recorded drive. Reference: GNSS/INS unit. Data: J. C. Kegelman, L. K. Harbott, J. C. Gerdes, *2013 Targa Sixty-Six*, Revs Vehicle Dynamics Database, ODC-By 1.0 ([DATASET.md](docs/DATASET.md)).*

<p align="center"><img src="docs/figures/beta_mu_timeseries.png" width="760"></p>

## Results of the original simulation

Here the filter and the simulated car share the same model structure. This checks the code, not the accuracy on a real car.

All numbers come from `python scripts/run_experiments.py` (see [`docs/figures/results.json`](docs/figures/results.json)).
The test programme (launch, slalom, steady-state circle, sine sweep) is driven on dry asphalt (μ = 1.5),
then repeated after a switch to a wet surface (μ = 0.9).

| Estimator | β RMSE dry | β RMSE wet | Notes |
|---|---|---|---|
| Kinematic integration (`v̇_y = a_y − v_x r`) | 25.3° | 46.4° | gyro/accelerometer bias and roll are integrated, so β drifts without bound |
| EKF, μ fixed at the dry value | **0.03°** | 1.44° | perfect while the model is right, biased and over-confident (NEES ≫ 3) once the road gets wet |
| **EKF, μ estimated** | 0.08° | **0.11°** | μ error 0.02 on wet once the tyres are loaded; converges 0.2 s into the first wet manoeuvre |
| **UKF, μ estimated** | 0.08° | 0.11° | same accuracy here; no Jacobians needed |

| Robustness check | Result |
|---|---|
| Monte Carlo, 25 runs | β RMSE 0.103° ± 0.010° (EKF), 0.105° ± 0.010° (UKF); time-averaged NEES 2.76 (expected 3) |
| 10 s GNSS outage on the wet track | β RMSE 0.30° (adaptive EKF) vs. 2.09° (fixed μ) vs. 2.57° (integration from a correct start) |
| Tyre cornering stiffness ±20 % off | β RMSE stays ≤ 0.18° |
| Run time per 100 Hz cycle (Python, laptop) | ~0.2 ms (UKF) – 0.26 ms (EKF) |

## How it works

**Vehicle model** (`src/vse/model.py`): a nonlinear single-track model with states `[X, Y, ψ, v_x, v_y, r]`,
axle loads that include aerodynamic downforce, and a simplified Magic Formula
`F_y = μ F_z sin(C atan(Bα − E(Bα − atan Bα)))` per axle. A unit test checks that the model reproduces the analytic
steady-state yaw gain `r/δ = v / (L + K_us v²)` of the linear bicycle model.

**Sensors** (`src/vse/simulate.py`): gyro with bias, accelerometer with bias **and the gravity component from body roll**
(1.2°/g), noisy wheel-speed velocity and steering angle, and RTK-GNSS position and velocity. The roll term is the
reason pure integration fails on real cars, so leaving it out would make the baseline look better than it is.

**Filters** (`src/vse/filters.py`): state `[X, Y, ψ, v_x, v_y, r, μ, b_gyro]`.

- The longitudinal acceleration and the steering angle enter as inputs, and the lateral acceleration enters as a
  *measurement* through the tyre model. That measurement is what makes μ and v_y observable.
- GNSS velocity in the world frame ties β to the heading.
- **Excitation-gated friction update.** μ only changes the tyre forces when the tyres are loaded. On straights the μ
  row of the Kalman gain is set to zero (a "consider" state), so μ holds its last value while its variance keeps
  growing. Without this, accelerometer bias drags μ towards the lower bound on every straight. The gain is no longer
  optimal after this change, so the covariance update uses forms that stay valid for any gain (Joseph form in the
  EKF, the general cross-covariance form in the UKF).
- Process and measurement functions are vectorised over columns. The UKF propagates all 17 sigma points in one call,
  and the EKF builds its Jacobians from one batched central difference.

**Tuning.** I tuned the process noise with Monte Carlo NEES: the average normalised estimation error squared on
`[v_x, v_y, r]` should equal 3. The first tuning gave a NEES of 1.5, so the filter was too pessimistic. After tuning it
is 2.76.

<p align="center"><img src="docs/figures/nees_consistency.png" width="640"></p>
<p align="center"><img src="docs/figures/gnss_outage.png" width="640"></p>

## Quick start

```bash
git clone https://github.com/Azlaan20/vehicle-state-estimation.git
cd vehicle-state-estimation
pip install -e ".[dev]"
pytest -q                                  # about 1 min
python scripts/run_experiments.py          # all figures + results.json (~1.5 min)
```

```python
from vse import simulate_truth, make_measurements, run_filter

truth = simulate_truth()  # 62 s dry → wet test programme
meas = make_measurements(truth, seed=0)
log = run_filter("ukf", meas, truth)  # or "ekf"
print(log.beta[-5:], log.x[-1, 6])  # sideslip [rad], friction estimate
```

## Repository layout

```
src/vse/
  model.py      single-track model, Magic Formula, RK4 integration
  simulate.py   test programme, friction profile, sensor models (bias, noise, roll, GNSS)
  filters.py    EKF and UKF with friction and gyro-bias states, excitation gating
  run.py        runs a filter over a log, records NEES/NIS and run time; kinematic baseline
  twotrack.py, scenarios.py   independent truth model, drives and sensor errors
  replay.py     asynchronous, late and lost samples
  consistency.py              errors, NEES, coverage, effective samples
  datasets/     reader for the recorded drives
scripts/run_experiments.py   original simulation results
scripts/run_twotrack_benchmark.py, run_revs_benchmark.py, plot_benchmarks.py
configs/, results/           frozen settings, checksums, stored results
docs/                        protocol, evaluation, methodology, dataset, architecture, reproducibility
tests/                       physics, Jacobian, replay, dataset, accuracy and consistency tests
```

## Limitations and next steps

- The estimator has no load transfer and no combined slip. The two-track truth has both, so their effect is part of the results above.
- The error on recorded drives is 0.5° to 0.6° without GNSS and grows above 7 m/s² lateral acceleration. The sensor signals do not hold enough information for 0.30°. A sensor for the speed over ground or a second GNSS antenna would.
- On recorded drives the stated 95 % interval holds only 62 to 93 % of the values. It must not be used for safety decisions.
- Uncertain vehicle data do not protect against wrong sensors.
- The recorded cars are not Formula Student cars, and friction was not measured. A skidpad test with a sideslip sensor would close this gap.
- Tyre parameters have to be identified for each car first. The files `configs/revs_*.json` show the values for the recorded ones.
- Research code in Python, not made for use in a vehicle.

## References

- H. B. Pacejka, *Tire and Vehicle Dynamics*, 3rd ed., Butterworth-Heinemann, 2012.
- R. Rajamani, *Vehicle Dynamics and Control*, 2nd ed., Springer, 2012. (single-track model, sideslip estimation)
- E. A. Wan, R. van der Merwe, "The unscented Kalman filter for nonlinear estimation", IEEE AS-SPCC, 2000.
- Y. Bar-Shalom, X. R. Li, T. Kirubarajan, *Estimation with Applications to Tracking and Navigation*, Wiley, 2001. (NEES/NIS tests)
- L. R. Ray, "Nonlinear tire force estimation and road friction identification", *Automatica* 33(10), 1997.

## License

MIT © Azlaan Ranjha
