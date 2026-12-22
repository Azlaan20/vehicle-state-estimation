# Methodology

Axes: x forward, y left, yaw rate $r$ positive to the left. Sideslip $\beta = \arctan(v_y / v_x)$ at the centre of gravity.

## Estimator model

State $[X, Y, \psi, v_x, v_y, r, \mu, b_g]$ with friction $\mu$ and gyro bias $b_g$ as random walks.

$$\dot v_y = \frac{F_{yf}\cos\delta + F_{yr}}{m} - v_x r,\qquad \dot r = \frac{l_f F_{yf}\cos\delta - l_r F_{yr}}{I_z}$$

$$F_y = \mu D F_z \sin\big(C\arctan(B\alpha - E(B\alpha-\arctan B\alpha))\big)$$

per axle, with $B$, $C$, $D$, $E$ constant. Yaw rate and lateral acceleration are measurements, steering angle and longitudinal acceleration are inputs.
With `ax_is_accelerometer=True` the input is what a sensor in the car reads, and the model adds the part $v_y r$ and does not count the front lateral force twice.
The original version treats it as a pure drive force. The default is still the original one, so the old results stay reproducible.

**Observability.** $\beta$ is seen only through the tyre model and, with GNSS, through heading and course. Friction changes the force only when the tyre leaves its linear
range. Below that, $\mu$ and cornering stiffness cannot be told apart, and an error of the stiffness is written into $\mu$. That is why $\mu$ is updated only
above a lateral acceleration (`mu_excitation`), and why this limit decides about success on the recorded drives.

### Vehicle data that may be wrong

Option `consider` of the EKF, used in the [second protocol](PROTOCOL_V2.md). Mass, centre of gravity and tyre stiffness $p$ are not estimated, but their uncertainty $P_{pp}$ stays in the filter as a covariance $P_{xp}$ with the states (Schmidt-Kalman filter):

$$P_{xp}^- = F P_{xp} + F_p P_{pp}, \qquad S = H P H^\top + H P_{xp} H_p^\top + H_p P_{px} H^\top + H_p P_{pp} H_p^\top + R$$

$F_p$ and $H_p$ are the derivatives of the motion and of the measurement with respect to $p$. The gain is $K = (P H^\top + P_{xp} H_p^\top) S^{-1}$ and the rows of $p$ in the gain are zero. The filter trusts its tyre model less, which costs accuracy when the data are right.

## Independent truth

The two-track model has 16 states: position, heading, $v_x$, $v_y$, $r$, 4 wheel speeds, 4 relaxed lateral slips, and filtered accelerations for the load transfer.

- Wheel load: static load, downforce, and longitudinal and lateral transfer with a first-order lag of 0.05 s. The front axle carries 58 % of the lateral part.
- Tyre force from the combined slip $s = \sqrt{(k\kappa)^2 + \tan^2\alpha}$, shared between the directions, with friction falling by 12 % per doubling of the load.
- Relaxation $\dot s_y = |v_x|(\tan\alpha - s_y)/\sigma$ with $\sigma = 0.25$ m.
- Integration with Runge-Kutta 4 and 2 ms. A test compares 1 ms and 2 ms.

What stays common with the estimator: a rigid body on a flat road and a tyre curve of the same family. Road bank, compliance, temperature and wear are in neither.

**Accelerometer sign.** In a left turn the body rolls to the right. A sensor fixed to the body then reads *more* lateral acceleration, by $g\sin\varphi$. The recorded
drives show the same. The simulation of version 0.1.0 *subtracts* this part. It is kept for reproducibility, and the new sensor model adds it.

## Consistency

For the error $e$ of $(v_x, v_y, r)$ with covariance $P$, NEES is $e^T P^{-1} e$ and has the mean 3 for a correct Gaussian filter.

- **Ensemble:** at a fixed time, $N$ times the mean over $N$ independent runs follows $\chi^2_{3N}$. For $N=30$ the 95 % range of the mean is 2.2 to 3.9.
- **Single run:** the values of one run are correlated in time. The range above is not valid for its time average. The effective number of samples follows from the
  autocorrelation of the NEES (`effective_samples`): 24 to 60 for 27 s at 100 Hz in most regimes.
- **NIS** needs no truth and can be computed on a real car. It does not replace NEES: with wrong vehicle data the NIS stays small although the sideslip coverage falls to 0.72.
- **Coverage** is the share of time in which the truth lies inside the 95 % interval.

## Numerical details

The EKF uses central differences for the Jacobians and the Joseph form. The covariance is made symmetric after each update. Each step is checked for finite values and
non-negative variances. Angles are wrapped in the innovation and in all errors.

## References

- H. B. Pacejka, *Tire and Vehicle Dynamics*, 3rd ed., Butterworth-Heinemann, 2012.
- R. Rajamani, *Vehicle Dynamics and Control*, 2nd ed., Springer, 2012.
- Y. Bar-Shalom, X. R. Li, T. Kirubarajan, *Estimation with Applications to Tracking and Navigation*, Wiley, 2001.
- Dataset and paper: see [DATASET.md](DATASET.md).
