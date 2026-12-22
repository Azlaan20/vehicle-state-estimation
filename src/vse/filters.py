"""EKF and UKF for joint vehicle-state, road-friction and gyro-bias estimation.

Filter state (n = 8):  [X, Y, psi, vx, vy, r, mu, b_gyro]
Inputs:                 steering angle (measured), longitudinal acceleration (IMU x)
100 Hz measurements:    gyro_z = r + b_gyro, acc_y = a_y(vx, vy, r, delta, mu), vx_wheel = vx
10 Hz GNSS:             X, Y, v_East, v_North

Process and measurement functions are vectorised over columns, so the UKF
propagates all sigma points with a single call and the EKF builds its
Jacobians with one batched central-difference evaluation.
"""

from __future__ import annotations

from dataclasses import dataclass, field, replace
from functools import lru_cache
from typing import Any

import numpy as np
from scipy.stats import chi2

from .model import VehicleParams, lateral_acceleration, lateral_forces

N_X = 8
IDX = {"X": 0, "Y": 1, "psi": 2, "vx": 3, "vy": 4, "r": 5, "mu": 6, "bg": 7}
# Vehicle data that can be declared uncertain. Relative errors, except cog [m, towards the front axle shorter] and steer [rad].
CONSIDER = ("m", "Iz", "Bf", "Br", "cog", "steer")


@dataclass
class FilterTuning:
    # process noise standard deviations (per sqrt(s)); tuned with Monte Carlo NEES (see README)
    q_pos: float = 0.02
    q_psi: float = 1e-3
    q_vx: float = 0.04
    q_vy: float = 0.06
    q_r: float = 0.03
    q_mu: float = 0.08  # random walk of the friction coefficient
    q_bg: float = 1e-4
    # measurement noise standard deviations
    r_gyro: float = np.deg2rad(0.3)
    r_acc: float = 0.35  # covers roll-induced gravity, bias and tyre-model mismatch, not only noise
    r_wheel: float = 0.08
    r_gnss_pos: float = 0.05
    r_gnss_vel: float = 0.05
    mu0: float = 1.2
    estimate_mu: bool = True
    mu_bounds: tuple = (0.2, 2.0)
    mu_excitation: float = 3.0  # only update mu when |a_y| exceeds this [m/s^2]
    # An accelerometer already contains the longitudinal part of the front lateral force. False keeps the original
    # model, in which the input is the drive and brake acceleration alone. Recorded data needs True.
    ax_is_accelerometer: bool = False
    # Innovation gate: reject a measurement above this chi-square quantile. After ``gate_reset`` rejections in a row
    # of the same sensor the next one is accepted, so a wrong state can recover. None switches the gate off.
    gate: float | None = None
    gate_reset: int = 5
    # Schmidt-Kalman ("consider") filter: standard deviations of wrong vehicle data, keys from CONSIDER. They widen the
    # covariance and change the gain, but are never estimated. Empty: the vehicle data count as exact.
    consider: dict[str, float] = field(default_factory=dict)
    init_std: np.ndarray = field(default_factory=lambda: np.array([0.1, 0.1, 0.05, 0.5, 0.3, 0.05, 0.4, 0.05]))


def _uncertain(p: VehicleParams, X: np.ndarray, delta) -> tuple[VehicleParams, Any]:
    """Vehicle data and steering angle with the errors in the rows after the state, one car per column."""
    if len(X) == N_X:
        return p, delta
    m, iz, bf, br, cog, steer = X[N_X:]
    changed = {
        "m": p.m * (1 + m),
        "Iz": p.Iz * (1 + iz),
        "Bf": p.Bf * (1 + bf),
        "Br": p.Br * (1 + br),
        "lf": p.lf - cog,
        "lr": p.lr + cog,
    }
    return replace(p, **changed), delta + steer


def process(
    p: VehicleParams, X: np.ndarray, delta: float, ax: float, dt: float, ax_is_accelerometer: bool = False
) -> np.ndarray:
    """One RK2 step of the filter's motion model. X has shape (8, k), or (14, k) with errors of the vehicle data."""
    p, delta = _uncertain(p, X, delta)

    def deriv(S):
        psi, vx, vy, r, mu = S[2], S[3], S[4], S[5], S[6]
        fyf, fyr = lateral_forces(p, vx, vy, r, delta, mu)
        d = np.zeros_like(S)
        d[0] = vx * np.cos(psi) - vy * np.sin(psi)
        d[1] = vx * np.sin(psi) + vy * np.cos(psi)
        d[2] = r
        d[3] = ax + vy * r - (0.0 if ax_is_accelerometer else fyf * np.sin(delta) / p.m)
        d[4] = (fyf * np.cos(delta) + fyr) / p.m - vx * r
        d[5] = (p.lf * fyf * np.cos(delta) - p.lr * fyr) / p.Iz
        return d

    k1 = deriv(X)
    return X + dt * deriv(X + 0.5 * dt * k1)


def h_imu(p: VehicleParams, X: np.ndarray, delta: float) -> np.ndarray:
    p, delta = _uncertain(p, X, delta)
    vx, vy, r, mu, bg = X[3], X[4], X[5], X[6], X[7]
    return np.vstack([r + bg, lateral_acceleration(p, vx, vy, r, delta, mu), vx])


def h_gnss(X: np.ndarray) -> np.ndarray:
    psi, vx, vy = X[2], X[3], X[4]
    return np.vstack([X[0], X[1], vx * np.cos(psi) - vy * np.sin(psi), vx * np.sin(psi) + vy * np.cos(psi)])


@lru_cache
def _gate_limit(level: float, dim: int) -> float:
    return float(chi2.ppf(level, dim))


class _Base:
    def __init__(self, p: VehicleParams, tuning: FilterTuning, x0: np.ndarray):
        self.p, self.tu = p, tuning
        self.x = x0.astype(float).copy()
        self.x[IDX["mu"]] = tuning.mu0
        self.P = np.diag(tuning.init_std**2)
        if not tuning.estimate_mu:
            self.P[6, 6] = 0.0
        self._fixed: tuple[int, ...] = ()
        if tuning.consider:
            if unknown := set(tuning.consider) - set(CONSIDER):
                raise ValueError(f"unknown vehicle data {sorted(unknown)}, known are {CONSIDER}")
            sd = np.array([tuning.consider.get(k, 0.0) for k in CONSIDER])
            self.x = np.concatenate([self.x, np.zeros(len(sd))])
            self.P = np.diag(np.concatenate([np.diag(self.P), sd**2]))
            self._fixed = tuple(range(N_X, len(self.x)))
        self.rejected: dict[str, int] = {}  # number of measurements refused by the gate, per sensor
        self._streak: dict[str, int] = {}

    def _refuse(self, sensor: str, y: np.ndarray, S: np.ndarray) -> bool:
        """Innovation gate. True if the measurement must not be used."""
        if self.tu.gate is None:
            return False
        nis = float(y @ np.linalg.solve(S, y))
        streak = self._streak.get(sensor, 0)
        if nis <= _gate_limit(self.tu.gate, len(y)) or streak >= self.tu.gate_reset:
            self._streak[sensor] = 0
            return False
        self._streak[sensor] = streak + 1
        self.rejected[sensor] = self.rejected.get(sensor, 0) + 1
        return True

    def healthy(self) -> bool:
        """Finite state, symmetric and positive semidefinite covariance (up to rounding)."""
        if not (np.all(np.isfinite(self.x)) and np.all(np.isfinite(self.P))):
            return False
        scale = float(np.max(np.abs(np.diag(self.P)))) + 1e-300
        return bool(
            np.max(np.abs(self.P - self.P.T)) <= 1e-9 * scale and np.linalg.eigvalsh(self.P)[0] >= -1e-9 * scale
        )

    def Q(self, dt):
        t = self.tu
        q = (
            np.array([t.q_pos, t.q_pos, t.q_psi, t.q_vx, t.q_vy, t.q_r, t.q_mu if t.estimate_mu else 0.0, t.q_bg]) ** 2
            * dt
        )
        return np.diag(np.concatenate([q, np.zeros(len(self.x) - N_X)]))

    @property
    def R_imu(self):
        return np.diag([self.tu.r_gyro, self.tu.r_acc, self.tu.r_wheel]) ** 2

    @property
    def R_gnss(self):
        t = self.tu
        return np.diag([t.r_gnss_pos, t.r_gnss_pos, t.r_gnss_vel, t.r_gnss_vel]) ** 2

    def _frozen(self, z_imu):
        """Friction is only observable when the tyres carry lateral force, so it is
        held constant (its variance still grows) while |a_y| is small."""
        return (IDX["mu"],) if abs(z_imu[1]) < self.tu.mu_excitation else ()

    def _clip(self):
        lo, hi = self.tu.mu_bounds
        self.x[6] = np.clip(self.x[6], lo, hi)
        self.x[3] = max(self.x[3], 0.5)


def _num_jacobian(fun, x: np.ndarray, eps: np.ndarray) -> np.ndarray:
    """Central differences, all 2n perturbations evaluated in one vectorised call."""
    n = len(x)
    E = np.diag(eps[:n])
    cols = np.hstack([x[:, None] + E, x[:, None] - E])
    Y = fun(cols)
    eps = eps[:n]
    return (Y[:, :n] - Y[:, n:]) / (2 * eps[None, :])


_EPS = np.array([1e-3, 1e-3, 1e-5, 1e-4, 1e-4, 1e-5, 1e-4, 1e-6, *[1e-4] * 5, 1e-6])


class EKF(_Base):
    def predict(self, delta, ax, dt):
        f = lambda S: process(self.p, S, delta, ax, dt, self.tu.ax_is_accelerometer)
        F = _num_jacobian(f, self.x, _EPS)
        self.x = f(self.x[:, None])[:, 0]
        self.P = F @ self.P @ F.T + self.Q(dt)
        self._clip()

    def _update(self, z, hfun, R, freeze=(), sensor=""):
        H = _num_jacobian(hfun, self.x, _EPS)
        y = z - hfun(self.x[:, None])[:, 0]
        S = H @ self.P @ H.T + R
        if self._refuse(sensor, y, S):
            return y, S
        K = self.P @ H.T @ np.linalg.inv(S)
        K[[*freeze, *self._fixed]] = 0.0  # "consider" states: keep them, don't update them
        self.x = self.x + K @ y
        I_KH = np.eye(len(self.x)) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T  # Joseph form is valid for any gain
        self._clip()
        return y, S

    def update_imu(self, z, delta):
        return self._update(z, lambda S: h_imu(self.p, S, delta), self.R_imu, self._frozen(z))

    def update_gnss(self, z):
        return self._update(z, h_gnss, self.R_gnss)


class UKF(_Base):
    """Unscented Kalman filter with scaled sigma points (Van der Merwe)."""

    def __init__(self, p, tuning, x0, alpha=0.5, beta=2.0, kappa=0.0):
        super().__init__(p, tuning, x0)
        if tuning.consider:
            raise ValueError("uncertain vehicle data are only supported by the EKF")
        n = N_X
        self.lam = alpha**2 * (n + kappa) - n
        self.Wm = np.full(2 * n + 1, 1.0 / (2 * (n + self.lam)))
        self.Wc = self.Wm.copy()
        self.Wm[0] = self.lam / (n + self.lam)
        self.Wc[0] = self.Wm[0] + (1 - alpha**2 + beta)

    def _sigma(self):
        n = N_X
        P = 0.5 * (self.P + self.P.T) + 1e-12 * np.eye(n)
        try:
            L = np.linalg.cholesky((n + self.lam) * P)
        except np.linalg.LinAlgError:  # fall back to eigen-decomposition
            w, V = np.linalg.eigh((n + self.lam) * P)
            L = V @ np.diag(np.sqrt(np.clip(w, 0, None)))
        return np.hstack([self.x[:, None], self.x[:, None] + L, self.x[:, None] - L])

    def predict(self, delta, ax, dt):
        X = process(self.p, self._sigma(), delta, ax, dt, self.tu.ax_is_accelerometer)
        self.x = X @ self.Wm
        D = X - self.x[:, None]
        self.P = (self.Wc * D) @ D.T + self.Q(dt)
        self._clip()

    def _update(self, z, hfun, R, freeze=(), sensor=""):
        X = self._sigma()
        Z = hfun(X)
        zm = Z @ self.Wm
        Dz, Dx = Z - zm[:, None], X - self.x[:, None]
        S = (self.Wc * Dz) @ Dz.T + R
        Pxz = (self.Wc * Dx) @ Dz.T
        K = Pxz @ np.linalg.inv(S)
        K[list(freeze)] = 0.0
        y = z - zm
        if self._refuse(sensor, y, S):
            return y, S
        self.x = self.x + K @ y
        # general covariance update, valid also for the sub-optimal (partly frozen) gain
        self.P = self.P - K @ Pxz.T - Pxz @ K.T + K @ S @ K.T
        self.P = 0.5 * (self.P + self.P.T)
        self._clip()
        return y, S

    def update_imu(self, z, delta):
        return self._update(z, lambda S: h_imu(self.p, S, delta), self.R_imu, self._frozen(z))

    def update_gnss(self, z):
        return self._update(z, h_gnss, self.R_gnss)
