# Vehicle State & Road-Friction Estimation for a Formula Student Car

[![CI](https://github.com/Azlaan20/vehicle-state-estimation/actions/workflows/ci.yml/badge.svg)](https://github.com/Azlaan20/vehicle-state-estimation/actions/workflows/ci.yml)
![python](https://img.shields.io/badge/python-3.10%2B-blue) ![license](https://img.shields.io/badge/license-MIT-green)

The sideslip angle β tells a vehicle controller how close the car is to the limit, but no affordable sensor measures it.
This project estimates **β, yaw rate, gyro bias and the tyre–road friction coefficient μ** jointly from the sensors
a Formula Student car actually carries: IMU (100 Hz), wheel speeds, steering angle and GNSS (10 Hz).

It compares an **Extended Kalman Filter** and an **Unscented Kalman Filter** built on a nonlinear single-track model with
**Pacejka Magic-Formula tyres**, and checks them with **Monte Carlo NEES consistency tests**, a **GNSS outage** and
**tyre-model mismatch**.

<p align="center"><img src="docs/figures/beta_mu_timeseries.png" width="760"></p>

## Key results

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
pytest -q                                  # 8 tests, ~10 s
python scripts/run_experiments.py          # all figures + results.json (~1.5 min)
```

```python
from vse import simulate_truth, make_measurements, run_filter

truth = simulate_truth()                   # 62 s dry → wet test programme
meas = make_measurements(truth, seed=0)
log = run_filter("ukf", meas, truth)       # or "ekf"
print(log.beta[-5:], log.x[-1, 6])         # sideslip [rad], friction estimate
```

## Repository layout

```
src/vse/
  model.py      single-track model, Magic Formula, RK4 integration
  simulate.py   test programme, friction profile, sensor models (bias, noise, roll, GNSS)
  filters.py    EKF and UKF with friction and gyro-bias states, excitation gating
  run.py        runs a filter over a log, records NEES/NIS and run time; kinematic baseline
scripts/run_experiments.py   every figure and number in this README
tests/                       physics, Jacobian, accuracy and consistency tests
```

## Limitations and next steps

- The model has no load transfer and no combined slip. Under hard braking in a corner, μ would be underestimated. The
  next step is a two-track model with combined-slip tyres.
- In this simulation the filter uses the same tyre-model structure as the truth, and only the parameters are
  mismatched. On real data I would identify B, C, E from skidpad logs first.
- The roll-induced accelerometer error is absorbed by the measurement noise. An explicit roll state, or a 6-DoF IMU
  with attitude estimation, would remove that bias.
- Logged ROS 2 bags from a test day could be replayed through `run_filter` with a small adapter.

## References

- H. B. Pacejka, *Tire and Vehicle Dynamics*, 3rd ed., Butterworth-Heinemann, 2012.
- R. Rajamani, *Vehicle Dynamics and Control*, 2nd ed., Springer, 2012. (single-track model, sideslip estimation)
- E. A. Wan, R. van der Merwe, "The unscented Kalman filter for nonlinear estimation", IEEE AS-SPCC, 2000.
- Y. Bar-Shalom, X. R. Li, T. Kirubarajan, *Estimation with Applications to Tracking and Navigation*, Wiley, 2001. (NEES/NIS tests)
- L. R. Ray, "Nonlinear tire force estimation and road friction identification", *Automatica* 33(10), 1997.

## License

MIT © Azlaan Ranjha
