"""Run an estimator over a measurement log and collect estimates and statistics."""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .filters import EKF, UKF, FilterTuning
from .model import VehicleParams
from .simulate import Measurements, Truth


@dataclass
class EstimateLog:
    t: np.ndarray
    x: np.ndarray          # (N, 8)
    P_diag: np.ndarray     # (N, 8)
    nees: np.ndarray       # NEES on [vx, vy, r] per step
    nis_imu: np.ndarray    # NIS of the 100 Hz update per step
    runtime_us: float      # mean wall time per 100 Hz cycle

    @property
    def beta(self) -> np.ndarray:
        return np.arctan2(self.x[:, 4], self.x[:, 3])


def run_filter(kind: str, meas: Measurements, truth: Truth, p: VehicleParams | None = None,
               tuning: FilterTuning | None = None, gnss_outage: tuple | None = None) -> EstimateLog:
    import time

    p = p or VehicleParams()
    tuning = tuning or FilterTuning()
    x0 = np.zeros(8)
    x0[3] = meas.vx_wheel[0]
    x0[2] = 0.0
    flt = {"ekf": EKF, "ukf": UKF}[kind](p, tuning, x0)

    n = len(meas.t)
    dt = meas.t[1] - meas.t[0]
    xs, Ps, nees, nis = np.zeros((n, 8)), np.zeros((n, 8)), np.zeros(n), np.zeros(n)
    gnss_at = {int(i): k for k, i in enumerate(meas.gnss_idx)}
    t_idx = np.searchsorted(truth.t, meas.t)
    t0 = time.perf_counter()
    for k in range(n):
        if k > 0:
            flt.predict(meas.delta[k - 1], meas.acc_x[k - 1], dt)
        z = np.array([meas.gyro_z[k], meas.acc_y[k], meas.vx_wheel[k]])
        y, S = flt.update_imu(z, meas.delta[k])
        nis[k] = float(y @ np.linalg.solve(S, y))
        if k in gnss_at and not (gnss_outage and gnss_outage[0] <= meas.t[k] < gnss_outage[1]):
            j = gnss_at[k]
            flt.update_gnss(np.concatenate([meas.gnss_pos[j], meas.gnss_vel[j]]))
        xs[k], Ps[k] = flt.x, np.diag(flt.P)
        e = flt.x[3:6] - truth.state[t_idx[k], 3:6]
        nees[k] = float(e @ np.linalg.solve(flt.P[3:6, 3:6], e))
    runtime = (time.perf_counter() - t0) / n * 1e6
    return EstimateLog(meas.t, xs, Ps, nees, nis, runtime)


def kinematic_beta(meas: Measurements) -> np.ndarray:
    """Baseline: integrate v_y' = a_y - v_x * r with raw sensors (no model, no GNSS).

    This is what you get without a vehicle model: the gyro bias and accelerometer
    noise are integrated and beta drifts without bound.
    """
    dt = meas.t[1] - meas.t[0]
    vy = 0.0
    out = np.zeros(len(meas.t))
    for k in range(len(meas.t)):
        vx = max(meas.vx_wheel[k], 0.5)
        vy += dt * (meas.acc_y[k] - vx * meas.gyro_z[k])
        out[k] = np.arctan2(vy, vx)
    return out
