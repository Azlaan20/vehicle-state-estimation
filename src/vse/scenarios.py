"""Random test drives on the two-track truth model, and the sensor signals of these drives.

A drive is a chain of manoeuvres (slalom, circle, sine sweep, straight, brake or accelerate in a corner) with random
strength and length. The steering comes from a requested lateral acceleration, the drive force from a speed controller.
Neither the manoeuvres nor the sensor code uses the estimator's model.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from .replay import SensorLog, Stream
from .twotrack import N_STATE, G, TwoTrackParams, derivatives, initial_state, params_for, rk4_step

KINDS = ("slalom", "circle", "sweep", "straight", "corner_brake", "corner_drive")


@dataclass
class Drive:
    """Truth of a batch of drives, sampled every ``dt`` seconds. Arrays: (time, car)."""

    t: np.ndarray
    x: np.ndarray  # (time, state, car)
    ax: np.ndarray
    ay: np.ndarray
    steer: np.ndarray  # commanded steering angle at the wheels, without the constant steering error
    mu: np.ndarray
    params: TwoTrackParams
    seeds: list[int]

    def reference(self, car: int) -> dict[str, np.ndarray]:
        s = self.x[:, :, car]
        return {
            "t": self.t,
            "X": s[:, 0],
            "Y": s[:, 1],
            "psi": s[:, 2],
            "vx": s[:, 3],
            "vy": s[:, 4],
            "r": s[:, 5],
            "beta": np.arctan2(s[:, 4], s[:, 3]),
            "mu": self.mu[:, car],
            "ay": self.ay[:, car],
        }


def plan(rng: np.random.Generator, t: np.ndarray, mu: np.ndarray, kinds=KINDS, level=(0.4, 0.75)):
    """Requested lateral acceleration, speed and extra longitudinal acceleration over time for one car."""
    ay, v, extra = np.zeros_like(t), np.zeros_like(t), np.zeros_like(t)
    start, speed = 0.0, rng.uniform(9, 13)
    first = True
    while start < t[-1]:
        kind = "straight" if first else str(rng.choice(kinds))
        length = 3.0 if first else rng.uniform(4, 8)
        first = False
        w = (t >= start) & (t < start + length)
        tt = t[w] - start
        ramp = np.clip(tt / 0.8, 0, 1) * np.clip((length - tt) / 0.6, 0, 1)
        side = rng.choice([-1.0, 1.0])
        speed = float(np.clip(speed + rng.uniform(-3, 3), 8, 16))
        # strength relative to the friction limit, but never a corner tighter than 9 m radius
        amp = min(rng.uniform(*level) * G * np.min(mu[w]), speed**2 / 9.0) if w.any() else 0.0
        if kind == "slalom":
            ay[w] = amp * ramp * np.sin(2 * np.pi * rng.uniform(0.3, 0.7) * tt)
        elif kind == "sweep":
            f0, f1 = 0.3, rng.uniform(1.0, 1.6)
            ay[w] = 0.8 * amp * ramp * np.sin(2 * np.pi * (f0 * tt + (f1 - f0) * tt**2 / (2 * length)))
        elif kind != "straight":
            ay[w] = side * amp * ramp
        if kind in ("corner_brake", "corner_drive"):
            pulse = (tt > 0.4 * length) & (tt < 0.4 * length + 1.2)
            extra[w] = np.where(pulse, (-0.35 if kind == "corner_brake" else 0.25) * G * np.min(mu[w]), 0.0)
        v[w] = speed
        start += length
    return ay, v, extra


def simulate(
    seeds: list[int],
    duration: float = 40.0,
    mu_range=(1.3, 1.5),
    mu_step: tuple[float, float] | None = None,
    params: TwoTrackParams | None = None,
    kinds=KINDS,
    level=(0.4, 0.75),
    dt: float = 0.001,
    out_dt: float = 0.01,
) -> Drive:
    """Integrate one drive per seed. ``mu_step`` multiplies the friction by a random factor at half time."""
    n = len(seeds)
    p = params if params is not None else params_for(n)
    every = round(out_dt / dt)
    steps = round(duration / dt)
    t = np.arange(steps) * dt
    mu, ay_req, v_req, extra = (np.empty((steps, n)) for _ in range(4))
    for i, s in enumerate(seeds):
        rng = np.random.default_rng([s, 1])
        level_mu = rng.uniform(*mu_range)
        factor = rng.uniform(*mu_step) if mu_step else 1.0
        mu[:, i] = np.where(t < duration / 2, level_mu, level_mu * factor)
        ay_req[:, i], v_req[:, i], extra[:, i] = plan(rng, t, mu[:, i], kinds, level)
    x = initial_state(p, v_req[0])
    keep = steps // every
    xs = np.empty((keep, N_STATE, n))
    ax_o, ay_o, st_o = (np.empty((keep, n)) for _ in range(3))
    L = p.lf + p.lr
    steer = np.zeros(n)
    for k in range(steps):
        vx = np.maximum(x[3], 3.0)
        # driver: steering for the requested lateral acceleration, correction by yaw rate, slow steering actuator
        want = np.clip(ay_req[k], -(vx**2) / 8.0, vx**2 / 8.0)
        target = L * want / vx**2 + 0.03 * want / (mu[k] * G) + 0.12 * (want / vx - x[5])
        target = np.clip(target, -0.35, 0.35)
        steer = steer + dt / 0.06 * (target - steer)
        spare = mu[k] * G * np.sqrt(np.clip(1 - (x[15] / (0.95 * mu[k] * G)) ** 2, 0.01, 1))  # friction left over
        a_cmd = np.clip(1.5 * (v_req[k] - x[3]), -4, 4)
        a_cmd = np.where((extra[k] > 0) | ((extra[k] < 0) & (x[3] > 7)), extra[k], a_cmd)
        a_cmd = np.clip(a_cmd, -0.6 * spare, 0.45 * spare)
        force = p.m * a_cmd + p.c_drag * x[3] ** 2
        if k % every == 0:
            j = k // every
            _, ax_o[j], ay_o[j] = derivatives(p, x, steer, force, mu[k])
            xs[j], st_o[j] = x, steer
        x = rk4_step(p, x, steer, force, mu[k], dt)
    return Drive(t[::every][:keep], xs, ax_o, ay_o, st_o, mu[::every][:keep], p, list(seeds))


@dataclass(frozen=True)
class Sensors:
    """Sensor errors. Random constants are drawn once per drive from normal distributions."""

    gyro_noise: float = np.deg2rad(0.3)  # [rad/s]
    gyro_bias: float = np.deg2rad(1.0)  # standard deviation of the constant bias [rad/s]
    gyro_scale: float = 0.003  # standard deviation of the scale error [-]
    acc_noise: float = 0.15  # [m/s^2]
    acc_bias: float = 0.08  # [m/s^2]
    acc_scale: float = 0.003
    roll_per_g: float = np.deg2rad(1.2)  # body roll per g of lateral acceleration
    pitch_per_g: float = np.deg2rad(0.8)
    wheel_noise: float = 0.05  # [m/s]
    wheel_scale: float = 0.005  # error of the assumed rolling radius [-]
    steer_noise: float = np.deg2rad(0.1)
    steer_bias: float = np.deg2rad(0.1)
    gnss_pos_noise: float = 0.03  # [m]
    gnss_vel_noise: float = 0.05  # [m/s]
    imu_rate: float = 100.0
    gnss_rate: float = 10.0
    gnss_delay: float = 0.0  # time between measurement and arrival [s]
    jitter: float = 0.0  # random shift of every sampling time [s]
    imu_loss: float = 0.0  # share of lost IMU samples
    gnss_loss: float = 0.0
    outliers: float = 0.0  # share of GNSS velocity samples with a gross error of about 3 m/s
    outage: tuple[float, float] | None = field(default=None)  # no GNSS in this interval [s]


def sense(drive: Drive, car: int, spec: Sensors | None = None) -> SensorLog:
    """Sensor log of one drive, with every stream on its own time base."""
    s = spec or Sensors()
    rng = np.random.default_rng([drive.seeds[car], 2])
    ref, t = drive.reference(car), drive.t
    end = t[-1]

    def times(rate: float, loss: float) -> np.ndarray:
        # random numbers are always drawn, so a change of one fault leaves the other errors as they are
        base = np.arange(0.0, end, 1 / rate)
        shift, keep = rng.normal(0, 1, len(base)), rng.random(len(base))
        out = np.clip(base + s.jitter * shift, 0, end)
        return np.sort(out)[keep >= loss] if loss else np.sort(out)

    def at(tt, name):
        return np.interp(tt, t, name)

    const = rng.normal(0, 1, 8)
    ti = times(s.imu_rate, s.imu_loss)
    ax, ay = at(ti, drive.ax[:, car]), at(ti, drive.ay[:, car])
    noise = rng.normal(0, 1, (len(np.arange(0.0, end, 1 / s.imu_rate)) + 1, 5))[: len(ti)]
    gyro = (1 + s.gyro_scale * const[0]) * at(ti, ref["r"]) + s.gyro_bias * const[1] + s.gyro_noise * noise[:, 0]
    f_x = ax + G * np.sin(s.pitch_per_g * ax / G)
    f_y = ay + G * np.sin(s.roll_per_g * ay / G)
    acc_x = (1 + s.acc_scale * const[2]) * f_x + s.acc_bias * const[3] + s.acc_noise * noise[:, 1]
    acc_y = (1 + s.acc_scale * const[4]) * f_y + s.acc_bias * const[5] + s.acc_noise * noise[:, 2]
    steer = at(ti, drive.steer[:, car]) + s.steer_bias * const[6] + s.steer_noise * noise[:, 3]
    rw = np.broadcast_to(drive.params.Rw, (len(drive.seeds),))[car]
    front = drive.x[:, 6:8, car].mean(axis=1) * rw * np.cos(drive.steer[:, car])
    wheel = (1 + s.wheel_scale * const[7]) * at(ti, front) + s.wheel_noise * noise[:, 4]

    tg = times(s.gnss_rate, s.gnss_loss)
    if s.outage:
        tg = tg[(tg < s.outage[0]) | (tg >= s.outage[1])]
    c, sn = np.cos(at(tg, ref["psi"])), np.sin(at(tg, ref["psi"]))
    vx, vy = at(tg, ref["vx"]), at(tg, ref["vy"])
    pos = np.column_stack([at(tg, ref["X"]), at(tg, ref["Y"])]) + rng.normal(0, s.gnss_pos_noise, (len(tg), 2))
    vel = np.column_stack([vx * c - vy * sn, vx * sn + vy * c]) + rng.normal(0, s.gnss_vel_noise, (len(tg), 2))
    if s.outliers:
        bad = rng.random(len(tg)) < s.outliers
        vel[bad] += rng.normal(0, 3.0, (int(bad.sum()), 2))
    return SensorLog(
        steer=Stream(ti, steer[:, None]),
        imu=Stream(ti, np.column_stack([gyro, acc_x, acc_y])),
        wheel=Stream(ti, wheel[:, None]),
        gnss_pos=Stream(tg, pos, tg + s.gnss_delay),
        gnss_vel=Stream(tg, vel, tg + s.gnss_delay),
    )
