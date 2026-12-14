"""Ground-truth driving scenario and noisy sensor generation."""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from .model import VehicleParams, lateral_acceleration, rk4_step


@dataclass
class Truth:
    t: np.ndarray            # (N,)
    state: np.ndarray        # (N, 6): X, Y, psi, vx, vy, r
    delta: np.ndarray        # steering angle at the wheels [rad]
    ax: np.ndarray           # longitudinal acceleration input [m/s^2]
    mu: np.ndarray           # road friction coefficient
    ay: np.ndarray           # true lateral acceleration [m/s^2]

    @property
    def beta(self) -> np.ndarray:
        return np.arctan2(self.state[:, 4], self.state[:, 3])


@dataclass
class SensorSpec:
    imu_rate: float = 100.0
    gnss_rate: float = 10.0
    gyro_noise: float = np.deg2rad(0.3)      # [rad/s]
    gyro_bias: float = np.deg2rad(1.5)       # constant bias [rad/s]
    acc_noise: float = 0.15                  # [m/s^2]
    acc_bias_x: float = 0.05
    acc_bias_y: float = 0.10                 # [m/s^2]
    roll_gradient: float = np.deg2rad(1.2)   # body roll per g of lateral acceleration [rad/g]
    wheel_noise: float = 0.08                # [m/s] wheel-speed derived vx
    steer_noise: float = np.deg2rad(0.1)
    gnss_pos_noise: float = 0.03             # [m] (RTK fix)
    gnss_vel_noise: float = 0.05             # [m/s]


@dataclass
class Measurements:
    t: np.ndarray                 # IMU time stamps
    gyro_z: np.ndarray
    acc_x: np.ndarray
    acc_y: np.ndarray
    vx_wheel: np.ndarray
    delta: np.ndarray
    gnss_idx: np.ndarray          # indices into t where a GNSS fix is available
    gnss_pos: np.ndarray          # (K, 2)
    gnss_vel: np.ndarray          # (K, 2) world-frame velocity
    spec: SensorSpec = field(default_factory=SensorSpec)


def driver_inputs(t: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Steering and longitudinal acceleration profile resembling an FS test day:
    launch, slalom, steady-state circle, sine-sweep, repeated after a wet patch."""
    delta = np.zeros_like(t)
    ax = np.zeros_like(t)
    for t0 in (0.0, 32.0):                                  # same programme on dry then wet
        tt = t - t0
        ax += np.where((tt >= 0) & (tt < 4), 2.5, 0.0)      # launch to ~12 m/s
        ax += np.where((tt >= 27) & (tt < 30), -1.5, 0.0)
        sl = (tt >= 5) & (tt < 13)                          # slalom
        delta += np.where(sl, np.deg2rad(5.0) * np.sin(2 * np.pi * 0.5 * (tt - 5)), 0.0)
        ss = (tt >= 14) & (tt < 21)                         # ramp into steady circle
        delta += np.where(ss, np.deg2rad(7.0) * np.clip((tt - 14) / 2.0, 0, 1), 0.0)
        sw = (tt >= 22) & (tt < 27)                         # sine sweep 0.3 -> 1.5 Hz
        f = 0.3 + 0.24 * (tt - 22)
        delta += np.where(sw, np.deg2rad(4.0) * np.sin(2 * np.pi * f * (tt - 22)), 0.0)
    return delta, ax


def friction_profile(t: np.ndarray, mu_dry=1.5, mu_wet=0.9, t_switch=31.0) -> np.ndarray:
    return np.where(t < t_switch, mu_dry, mu_wet)


def simulate_truth(p: VehicleParams | None = None, duration=62.0, dt=1e-3, v0=4.0) -> Truth:
    p = p or VehicleParams()
    t = np.arange(0.0, duration, dt)
    delta, ax = driver_inputs(t)
    mu = friction_profile(t)
    x = np.array([0.0, 0.0, 0.0, v0, 0.0, 0.0])
    states = np.empty((len(t), 6))
    for k in range(len(t)):
        states[k] = x
        x = rk4_step(p, x, delta[k], ax[k], mu[k], dt)
    ay = lateral_acceleration(p, states[:, 3], states[:, 4], states[:, 5], delta, mu)
    return Truth(t, states, delta, ax, mu, ay)


def make_measurements(truth: Truth, spec: SensorSpec | None = None, seed: int = 0) -> Measurements:
    spec = spec or SensorSpec()
    rng = np.random.default_rng(seed)
    dt_true = truth.t[1] - truth.t[0]
    step = round(1.0 / (spec.imu_rate * dt_true))
    idx = np.arange(0, len(truth.t), step)
    s = truth.state[idx]
    n = len(idx)
    gyro = s[:, 5] + spec.gyro_bias + rng.normal(0, spec.gyro_noise, n)
    acc_x = truth.ax[idx] + spec.acc_bias_x + rng.normal(0, spec.acc_noise, n)
    # the body rolls in corners, so the accelerometer also sees a component of gravity
    roll = spec.roll_gradient * truth.ay[idx] / 9.81
    acc_y = truth.ay[idx] - 9.81 * np.sin(roll) + spec.acc_bias_y + rng.normal(0, spec.acc_noise, n)
    vx_w = s[:, 3] + rng.normal(0, spec.wheel_noise, n)
    delta = truth.delta[idx] + rng.normal(0, spec.steer_noise, n)

    g_step = round(spec.imu_rate / spec.gnss_rate)
    gidx = np.arange(0, n, g_step)
    gs = s[gidx]
    c, sn = np.cos(gs[:, 2]), np.sin(gs[:, 2])
    vel_w = np.stack([gs[:, 3] * c - gs[:, 4] * sn, gs[:, 3] * sn + gs[:, 4] * c], axis=1)
    pos = gs[:, :2] + rng.normal(0, spec.gnss_pos_noise, (len(gidx), 2))
    vel = vel_w + rng.normal(0, spec.gnss_vel_noise, (len(gidx), 2))
    return Measurements(truth.t[idx], gyro, acc_x, acc_y, vx_w, delta, gidx, pos, vel, spec)
