"""Nonlinear single-track (bicycle) model of a Formula Student car with Pacejka tyres.

Body frame: x forward, y left, yaw rate r positive counter-clockwise.
State used by the simulator: [X, Y, psi, vx, vy, r].
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

G = 9.81


@dataclass(frozen=True)
class VehicleParams:
    """Order-of-magnitude values for a combustion/electric FS car with driver."""

    m: float = 280.0  # mass [kg]
    Iz: float = 130.0  # yaw inertia [kg m^2]
    lf: float = 0.80  # CoG to front axle [m]
    lr: float = 0.75  # CoG to rear axle [m]
    # simplified Magic Formula per axle: Fy = mu * Fz * sin(C * atan(B*a - E*(B*a - atan(B*a))))
    Bf: float = 11.0
    Cf: float = 1.45
    Ef: float = 0.10
    Br: float = 12.0
    Cr: float = 1.45
    Er: float = 0.10
    # friction of each axle relative to mu (different tyres front and rear, load sensitivity)
    Df: float = 1.0
    Dr: float = 1.0
    c_down: float = 1.2  # aerodynamic downforce coefficient 0.5*rho*Cl*A [N s^2/m^2]

    @property
    def L(self) -> float:
        return self.lf + self.lr

    def axle_loads(self, vx: float) -> tuple[float, float]:
        """Static axle loads plus downforce split by the static distribution."""
        fz = self.m * G + self.c_down * vx * vx
        return fz * self.lr / self.L, fz * self.lf / self.L

    def cornering_stiffness(self, mu: float = 1.0, vx: float = 0.0) -> tuple[float, float]:
        fzf, fzr = self.axle_loads(vx)
        return self.Bf * self.Cf * mu * self.Df * fzf, self.Br * self.Cr * mu * self.Dr * fzr


def magic_formula(alpha, mu, fz, B, C, E):
    ba = B * alpha
    return mu * fz * np.sin(C * np.arctan(ba - E * (ba - np.arctan(ba))))


def slip_angles(p: VehicleParams, vx, vy, r, delta):
    vx_s = np.maximum(vx, 1.0)  # avoid the singularity at standstill
    af = delta - np.arctan2(vy + p.lf * r, vx_s)
    ar = -np.arctan2(vy - p.lr * r, vx_s)
    return af, ar


def lateral_forces(p: VehicleParams, vx, vy, r, delta, mu):
    af, ar = slip_angles(p, vx, vy, r, delta)
    fzf, fzr = p.axle_loads(vx)
    fyf = magic_formula(af, mu * p.Df, fzf, p.Bf, p.Cf, p.Ef)
    fyr = magic_formula(ar, mu * p.Dr, fzr, p.Br, p.Cr, p.Er)
    return fyf, fyr


def derivatives(p: VehicleParams, state: np.ndarray, delta: float, ax: float, mu: float) -> np.ndarray:
    """Time derivative of [X, Y, psi, vx, vy, r]. ``ax`` is the longitudinal
    acceleration produced by drive/brake torque (what an IMU measures along x)."""
    _X, _Y, psi, vx, vy, r = state
    fyf, fyr = lateral_forces(p, vx, vy, r, delta, mu)
    dvx = ax + vy * r - fyf * np.sin(delta) / p.m
    dvy = (fyf * np.cos(delta) + fyr) / p.m - vx * r
    dr = (p.lf * fyf * np.cos(delta) - p.lr * fyr) / p.Iz
    c, s = np.cos(psi), np.sin(psi)
    return np.array([vx * c - vy * s, vx * s + vy * c, r, dvx, dvy, dr])


def lateral_acceleration(p: VehicleParams, vx, vy, r, delta, mu):
    """What a body-fixed accelerometer measures in y (ignoring roll and gravity)."""
    fyf, fyr = lateral_forces(p, vx, vy, r, delta, mu)
    return (fyf * np.cos(delta) + fyr) / p.m


def rk4_step(p: VehicleParams, state, delta, ax, mu, dt):
    k1 = derivatives(p, state, delta, ax, mu)
    k2 = derivatives(p, state + 0.5 * dt * k1, delta, ax, mu)
    k3 = derivatives(p, state + 0.5 * dt * k2, delta, ax, mu)
    k4 = derivatives(p, state + dt * k3, delta, ax, mu)
    return state + dt / 6.0 * (k1 + 2 * k2 + 2 * k3 + k4)
