"""Truth model that differs in structure from the estimator: two-track car with combined-slip tyres.

What it has and the single-track estimator does not: four wheels with their own load, longitudinal and lateral
load transfer, load-dependent friction, combined longitudinal and lateral slip, tyre relaxation, wheel speeds, drive and
brake torque, drag, and accelerometers that see roll, pitch and all tyre forces. Equations: docs/METHODOLOGY.md.

All functions work on arrays with one column per simulated car, so a set of seeds is integrated in one call.
Axes: x forward, y left, yaw rate positive counter-clockwise. Wheel order: front left, front right, rear left, rear right.
"""

from __future__ import annotations

from dataclasses import dataclass, fields, replace

import numpy as np

from .model import G

FL, FR, RL, RR = range(4)
N_STATE = 16
# state rows: X, Y, psi, vx, vy, r, 4 wheel speeds, 4 lateral slips, filtered ax and ay (load transfer)
_W, _S, _A = slice(6, 10), slice(10, 14), slice(14, 16)


@dataclass(frozen=True)
class TwoTrackParams:
    """Generic Formula-Student-sized car. Every value may be a scalar or one value per simulated car."""

    m: float | np.ndarray = 280.0  # mass with driver [kg]
    Iz: float | np.ndarray = 130.0  # yaw inertia [kg m^2]
    lf: float | np.ndarray = 0.80  # centre of gravity to front axle [m]
    lr: float | np.ndarray = 0.75  # centre of gravity to rear axle [m]
    tf: float | np.ndarray = 1.22  # track width front [m]
    tr: float | np.ndarray = 1.18  # track width rear [m]
    h: float | np.ndarray = 0.30  # height of the centre of gravity [m]
    roll_front: float | np.ndarray = 0.58  # share of the lateral load transfer carried by the front axle [-]
    tau_load: float | np.ndarray = 0.05  # lag of the load transfer (suspension) [s]
    Iw: float | np.ndarray = 0.35  # wheel inertia with drivetrain share [kg m^2]
    Rw: float | np.ndarray = 0.23  # rolling radius [m]
    c_down: float | np.ndarray = 1.2  # downforce 0.5 rho Cl A [N s^2/m^2]
    c_drag: float | np.ndarray = 0.7  # drag 0.5 rho Cd A [N s^2/m^2]
    brake_front: float | np.ndarray = 0.60  # share of the brake torque on the front axle [-]
    # tyre: F = mu D(Fz) Fz sin(C atan(B s - E (B s - atan(B s)))), s = combined slip
    Bf: float | np.ndarray = 10.5
    Br: float | np.ndarray = 13.5
    C: float | np.ndarray = 1.60
    E: float | np.ndarray = -0.30
    k_long: float | np.ndarray = 1.3  # longitudinal slip counts k_long times (stiffer in that direction) [-]
    load_sens: float | np.ndarray = 0.12  # loss of friction per doubling of the static load [-]
    relax: float | np.ndarray = 0.25  # relaxation length [m]
    toe_free_play: float | np.ndarray = 0.0  # constant steering error at the wheel [rad]


def params_for(n: int, base: TwoTrackParams | None = None, **changes) -> TwoTrackParams:
    """Broadcast every parameter to ``n`` cars and apply ``changes`` (scalars or arrays of length n)."""
    base = replace(base or TwoTrackParams(), **changes)
    return TwoTrackParams(
        **{f.name: np.broadcast_to(np.asarray(getattr(base, f.name), float), (n,)) for f in fields(base)}
    )


def wheel_loads(p: TwoTrackParams, vx, ax, ay) -> np.ndarray:
    """Vertical tyre loads (4, n) [N] from weight, downforce, and quasi-static load transfer. Never negative."""
    L = p.lf + p.lr
    total = p.m * G + p.c_down * vx**2
    front, rear = total * p.lr / L, total * p.lf / L
    d_long = p.m * p.h * ax / L
    d_f = p.m * p.h * ay * p.roll_front / p.tf
    d_r = p.m * p.h * ay * (1 - p.roll_front) / p.tr
    f, r = (front - d_long) / 2, (rear + d_long) / 2
    return np.maximum(np.stack([f - d_f, f + d_f, r - d_r, r + d_r]), 0.0)


def combined_slip_force(p: TwoTrackParams, kappa, tan_alpha, fz, mu) -> tuple[np.ndarray, np.ndarray]:
    """Tyre forces (Fx, Fy) in the wheel frame for longitudinal slip and lateral slip, similarity method."""
    B = np.stack([p.Bf, p.Bf, p.Br, p.Br])
    sx, sy = p.k_long * kappa, tan_alpha
    s = np.sqrt(sx**2 + sy**2) + 1e-9
    fz0 = p.m * G / 4
    peak = mu * fz * np.clip(1.0 - p.load_sens * (fz / fz0 - 1.0), 0.3, 1.5)
    bs = B * s
    f = peak * np.sin(p.C * np.arctan(bs - p.E * (bs - np.arctan(bs))))
    return f * sx / s, f * sy / s


def _wheel_velocity(p: TwoTrackParams, vx, vy, r, delta) -> tuple[np.ndarray, np.ndarray]:
    """Velocity of each contact patch in the frame of its wheel."""
    px = np.stack([p.lf, p.lf, -p.lr, -p.lr])
    py = np.stack([p.tf / 2, -p.tf / 2, p.tr / 2, -p.tr / 2])
    ux, uy = vx - r * py, vy + r * px
    d = np.stack([delta, delta, 0 * delta, 0 * delta])
    return ux * np.cos(d) + uy * np.sin(d), -ux * np.sin(d) + uy * np.cos(d)


def derivatives(p: TwoTrackParams, x: np.ndarray, steer, force, mu) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """State derivative and the accelerations (ax, ay) of the centre of gravity in body axes.

    ``force`` [N] is the longitudinal force requested from drive (rear wheels) or brakes (all wheels).
    """
    psi, vx, vy, r = x[2], x[3], x[4], x[5]
    omega, slip_y, acc = x[_W], x[_S], x[_A]
    delta = steer + p.toe_free_play
    ul, ut = _wheel_velocity(p, vx, vy, r, delta)
    speed = np.maximum(np.abs(ul), 1.0)
    kappa = (omega * p.Rw - ul) / speed
    fz = wheel_loads(p, vx, acc[0], acc[1])
    fx_w, fy_w = combined_slip_force(p, kappa, slip_y, fz, mu)
    d = np.stack([delta, delta, 0 * delta, 0 * delta])
    fx = fx_w * np.cos(d) - fy_w * np.sin(d)
    fy = fx_w * np.sin(d) + fy_w * np.cos(d)

    ax = (fx.sum(0) - p.c_drag * vx**2) / p.m
    ay = fy.sum(0) / p.m
    mz = p.lf * (fy[FL] + fy[FR]) - p.lr * (fy[RL] + fy[RR])
    mz = mz + p.tf / 2 * (fx[FR] - fx[FL]) + p.tr / 2 * (fx[RR] - fx[RL])

    drive, brake = np.maximum(force, 0.0), np.minimum(force, 0.0)
    torque = p.Rw * np.stack(
        [
            brake * p.brake_front / 2,
            brake * p.brake_front / 2,
            brake * (1 - p.brake_front) / 2 + drive / 2,
            brake * (1 - p.brake_front) / 2 + drive / 2,
        ]
    )
    dx = np.empty_like(x)
    dx[0] = vx * np.cos(psi) - vy * np.sin(psi)
    dx[1] = vx * np.sin(psi) + vy * np.cos(psi)
    dx[2] = r
    dx[3] = ax + vy * r
    dx[4] = ay - vx * r
    dx[5] = mz / p.Iz
    dx[_W] = (torque - p.Rw * fx_w) / p.Iw
    dx[_S] = speed / p.relax * (-ut / speed - slip_y)
    dx[_A] = (np.stack([ax, ay]) - acc) / p.tau_load
    return dx, ax, ay


def initial_state(p: TwoTrackParams, v0) -> np.ndarray:
    n = np.size(p.m)
    x = np.zeros((N_STATE, n))
    x[3] = v0
    x[_W] = x[3] / p.Rw
    return x


def rk4_step(p: TwoTrackParams, x, steer, force, mu, dt: float) -> np.ndarray:
    k1 = derivatives(p, x, steer, force, mu)[0]
    k2 = derivatives(p, x + 0.5 * dt * k1, steer, force, mu)[0]
    k3 = derivatives(p, x + 0.5 * dt * k2, steer, force, mu)[0]
    k4 = derivatives(p, x + dt * k3, steer, force, mu)[0]
    return x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
