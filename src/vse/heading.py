"""Sideslip from the course of a GNSS receiver and a heading that is calibrated where the tyre model is reliable.

Sideslip is course minus heading. The receiver gives the course, the gyro gives changes of the heading, and only the
start value, the gyro bias and the gyro scale are unknown. The tyre model gives a sideslip of its own, which is good when the
car drives almost straight and poor in corners. So it calibrates the heading, with a noise that grows with lateral
acceleration and yaw rate. The filter must run through the whole drive: one lap has only a few seconds of straight driving.

Filter state: heading minus integrated gyro [rad], gyro bias [rad/s], gyro scale error [-].
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .model import G, VehicleParams
from .replay import SensorLog


@dataclass(frozen=True)
class HeadingTuning:
    """Standard deviations. The model noise is that of one sample. ``correlation`` [s] makes repeated samples count less."""

    r_model: float = 0.0014  # sideslip of the tyre model on a straight [rad]
    r_model_ay: float = 0.0175  # added per g of lateral acceleration [rad]
    r_model_yaw: float = 0.105  # added per rad/s of yaw rate [rad]
    correlation: float = 0.5
    q_heading: float = 0.0028  # [rad/sqrt(s)]
    q_bias: float = 1.05e-5  # [rad/s/sqrt(s)]
    q_scale: float = 3.5e-6
    init_heading: float = 0.035
    init_bias: float = 0.00105
    init_scale: float = 0.0035
    r_beta: float = 0.002  # what remains when the heading is known [rad]
    rear_stiffness: float = 0.75  # factor on the slope of the rear tyre curve
    min_speed: float = 6.0  # below this speed the tyre model is not used [m/s]
    # A car that spins or rolls backwards has a course far from its heading. Such samples are left out, but after
    # ``gate_reset`` of them in a row the heading starts again. None switches the check off (as in the scored run).
    gate: float | None = 5.0  # in standard deviations
    gate_reset: int = 50

    def __post_init__(self) -> None:
        if self.min_speed <= 0 or self.rear_stiffness <= 0 or min(self.r_model, self.r_beta) <= 0:
            raise ValueError("speeds, stiffness and noise must be positive")


def model_sideslip(p: VehicleParams, speed: float, yaw_rate: float, ay: float, stiffness: float = 1.0) -> float:
    """Steady-state sideslip at the centre of gravity: the rear axle carries its share of the lateral force."""
    grip = np.clip(ay / (G * p.Dr), -0.97, 0.97)
    slip = np.tan(np.arcsin(grip) / p.Cr) / (p.Br * stiffness)  # inverse of the tyre curve for E = 0
    return float(p.lr * yaw_rate / speed - slip)


def wrap(angle):
    return (angle + np.pi) % (2 * np.pi) - np.pi


@dataclass
class HeadingResult:
    """Values at every IMU sample. Not a number before the first usable GNSS velocity."""

    t: np.ndarray
    beta: np.ndarray
    beta_sd: np.ndarray
    heading: np.ndarray
    since_gnss: np.ndarray  # age of the last GNSS velocity [s]


def run_heading(log: SensorLog, p: VehicleParams, tuning: HeadingTuning | None = None) -> HeadingResult:
    """Causal: every value uses samples that arrived up to its time. Late GNSS samples are not moved back in time."""
    tu = tuning or HeadingTuning()
    if p.Er != 0.0:
        raise ValueError("the inverse tyre curve needs Er = 0")
    if log.gnss_vel is None:
        raise ValueError("a GNSS velocity is needed")
    n = len(log.imu.t)
    out = np.full((5, n), np.nan)
    out[0] = log.imu.t
    x, P = np.zeros(3), np.diag([tu.init_heading, tu.init_bias, tu.init_scale]) ** 2
    Q = np.array([tu.q_heading, tu.q_bias, tu.q_scale]) ** 2
    F = np.eye(3)
    gyro = turned = 0.0  # integrated yaw rate, total and since the last prediction
    last = last_gnss = course = speed = yaw_rate = ay = float("nan")
    predicted = float("nan")
    k = refused = 0
    for _, t, stream, z in log.events():
        if stream == "imu":
            if np.isfinite(last):
                dt = t - last
                step = dt * (z[0] + yaw_rate) / 2
                gyro, turned = gyro + step, turned + step
                course += dt * (z[2] + ay) / 2 / max(speed, 1.0)  # the course turns with a_y / v
            last, yaw_rate, ay = t, float(z[0]), float(z[2])
            if np.isfinite(course):
                ahead = t - predicted
                drift = -ahead * x[1] + turned * x[2]
                var = P[0, 0] + Q[0] * ahead + tu.r_beta**2
                out[1:, k] = wrap(course - gyro - x[0] - drift), np.sqrt(var), wrap(gyro + x[0] + drift), t - last_gnss
            k += 1
        elif stream == "gnss_vel" and np.isfinite(last):
            new = float(np.hypot(z[0], z[1]))
            if new < 1.0:
                continue  # no course at standstill
            course, speed, last_gnss = float(np.arctan2(z[1], z[0])), new, t
            first = not np.isfinite(predicted)
            dt = 0.0 if first else t - predicted
            F[0, 1], F[0, 2] = -dt, 0.0 if first else turned
            x, P = F @ x, F @ P @ F.T + np.diag(Q * dt)
            predicted, turned = t, 0.0
            if speed < tu.min_speed and not first:
                continue
            y = course - model_sideslip(p, max(speed, tu.min_speed), yaw_rate, ay, tu.rear_stiffness) - gyro - x[0]
            if first:
                x[0], y = y, 0.0
            sd = tu.r_model + tu.r_model_ay * abs(ay) / G + tu.r_model_yaw * abs(yaw_rate)
            y, S = wrap(y), P[0, 0] + sd**2 * max(1.0, 2 * tu.correlation / max(dt, 1e-3))
            if tu.gate is not None and abs(y) > tu.gate * np.sqrt(S):
                refused += 1
                if refused < tu.gate_reset:
                    continue
                x[0], y = x[0] + y, 0.0  # really lost: keep bias and scale, start the heading again
                P[0], P[:, 0] = 0.0, 0.0
                P[0, 0] = tu.init_heading**2
                S = P[0, 0] + sd**2
            refused = 0
            gain = P[:, 0] / S
            x = x + gain * y
            P = P - np.outer(gain, P[0])
            P = (P + P.T) / 2
    return HeadingResult(*out[:, :k])
