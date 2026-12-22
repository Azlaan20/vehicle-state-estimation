"""Run an estimator on time-stamped sensor streams: different rates, gaps, jitter and late arrival.

Units: seconds, metres, radians. Axes: x forward, y left, yaw rate positive counter-clockwise.
World frame: any right-handed plane (for recorded data x east, y north), heading measured from its x axis.
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field, replace
from typing import Any

import numpy as np

from .filters import EKF, UKF, FilterTuning, h_gnss, h_imu
from .model import VehicleParams

KINDS = {"ekf": EKF, "ukf": UKF}
STREAMS = {"steer": 1, "imu": 3, "wheel": 1, "gnss_pos": 2, "gnss_vel": 2}
MAX_STEP = 0.02  # longest integration step of the motion model [s]


@dataclass
class Stream:
    """Samples of one sensor. ``t`` is the time of measurement, ``arrival`` the time the estimator gets it."""

    t: np.ndarray
    z: np.ndarray  # (N, dimension)
    arrival: np.ndarray | None = None

    def __post_init__(self) -> None:
        self.t, self.z = np.asarray(self.t, float), np.asarray(self.z, float)
        if self.z.ndim != 2 or self.t.shape != (len(self.z),):
            raise ValueError(f"need t of shape (N,) and z of shape (N, d), got {self.t.shape} and {self.z.shape}")
        if len(self.t) and (not np.all(np.isfinite(self.t)) or np.any(np.diff(self.t) < 0)):
            raise ValueError("time stamps must be finite and must not decrease")
        if self.arrival is None:
            self.arrival = self.t
        elif np.any(self.arrival < self.t):
            raise ValueError("a sample cannot arrive before it was measured")

    def between(self, start: float, end: float) -> Stream:
        assert self.arrival is not None
        w = (self.t >= start) & (self.t < end)
        return Stream(self.t[w], self.z[w], self.arrival[w])


@dataclass
class SensorLog:
    """steer [rad]; imu [yaw rate rad/s, a_x, a_y m/s^2]; wheel: v_x [m/s]; gnss_pos [m]; gnss_vel [m/s], world frame."""

    steer: Stream
    imu: Stream
    wheel: Stream
    gnss_pos: Stream | None = None
    gnss_vel: Stream | None = None

    def __post_init__(self) -> None:
        for name, dim in STREAMS.items():
            s = getattr(self, name)
            if s is not None and s.z.shape[1] != dim:
                raise ValueError(f"stream {name} needs {dim} columns, got {s.z.shape[1]}")

    def events(self) -> list[tuple[float, float, str, np.ndarray]]:
        """(arrival, time, stream, value), sorted by arrival. Non-finite samples are missing samples."""
        out, order = [], {n: i for i, n in enumerate(STREAMS)}
        for name in STREAMS:
            s = getattr(self, name)
            if s is not None:
                good = np.all(np.isfinite(s.z), axis=1)
                out += [(a, t, name, z) for a, t, z, g in zip(s.arrival, s.t, s.z, good) if g]
        return sorted(out, key=lambda e: (e[0], e[1], order[e[2]]))

    def without(self, *names: str) -> SensorLog:
        gone: dict[str, Any] = dict.fromkeys(names)
        return replace(self, **gone)


@dataclass
class ReplayResult:
    """Estimates after every IMU sample. State columns: X, Y, psi, vx, vy, r, mu, gyro bias."""

    t: np.ndarray
    x: np.ndarray
    P: np.ndarray  # (N, 8, 8)
    nis: dict[str, np.ndarray]  # per stream: columns time, NIS, dimension
    rejected: dict[str, int]
    late: int  # samples older than the stored history
    failures: int  # steps with an invalid state or covariance
    step_us: np.ndarray = field(repr=False)  # computing time per IMU sample [us]

    @property
    def beta(self) -> np.ndarray:
        return np.arctan2(self.x[:, 4], self.x[:, 3])


class Replay:
    """Feeds events to a filter. A late sample is inserted at its own time, and the later samples are applied again."""

    def __init__(self, flt: EKF | UKF, history: float = 0.5):
        self.f, self.history = flt, history
        self.t: float | None = None
        self.steer = self.ax = 0.0
        self.log: list[tuple] = []  # (time, x, P, steer, ax, stream, value) before each event
        self.late = 0

    def _advance(self, t: float) -> None:
        if self.t is None:
            self.t = t
        gap = t - self.t
        n = int(np.ceil(gap / MAX_STEP - 1e-9))
        for _ in range(n):
            self.f.predict(self.steer, self.ax, gap / n)
        self.t = t

    def _apply(self, t: float, stream: str, z: np.ndarray) -> tuple[np.ndarray, np.ndarray] | None:
        f, p, steer = self.f, self.f.p, self.steer
        self._advance(t)
        self.log.append((t, f.x.copy(), f.P.copy(), self.steer, self.ax, stream, z))
        if stream == "steer":
            self.steer = float(z[0])
            return None
        if stream == "imu":
            self.ax = float(z[1])
            R = f.R_imu[:2, :2]
            return f._update(z[[0, 2]], lambda S: h_imu(p, S, steer)[:2], R, f._frozen([z[0], z[2]]), "imu")
        if stream == "wheel":
            return f._update(z, lambda S: S[3:4], f.R_imu[2:, 2:], (), "wheel")
        rows = slice(0, 2) if stream == "gnss_pos" else slice(2, 4)
        return f._update(z, lambda S: h_gnss(S)[rows], f.R_gnss[rows, rows], (), stream)

    def feed(self, t: float, stream: str, z: np.ndarray) -> tuple[np.ndarray, np.ndarray] | None:
        """Process one sample. Returns innovation and its covariance, or None for inputs and dropped samples."""
        if stream not in STREAMS:
            raise ValueError(f"unknown stream {stream}")
        if self.t is None or t >= self.t:
            out = self._apply(t, stream, z)
            while self.log and self.log[0][0] < t - self.history:
                self.log.pop(0)
            return out
        k = next((i for i, e in enumerate(self.log) if e[0] > t), len(self.log))
        if k == 0:  # older than the history: no safe place to insert it
            self.late += 1
            return None
        redo = [(e[0], e[5], e[6]) for e in self.log[k:]]
        # go back to the last stored state at or before t, which is the state before event k - 1
        base = self.log[k - 1]
        redo.insert(0, (t, stream, z))
        redo.insert(0, (base[0], base[5], base[6]))
        del self.log[k - 1 :]
        self.t, self.f.x, self.f.P, self.steer, self.ax = base[0], base[1].copy(), base[2].copy(), base[3], base[4]
        out = None
        for i, e in enumerate(redo):
            res = self._apply(*e)
            out = res if i == 1 else out
        return out


def run_log(
    kind: str,
    log: SensorLog,
    params: VehicleParams | None = None,
    tuning: FilterTuning | None = None,
    x0: np.ndarray | None = None,
    history: float = 0.5,
) -> ReplayResult:
    """Run ``kind`` ("ekf" or "ukf") over a log. Without ``x0`` the start is position 0, heading 0, first wheel speed."""
    if kind not in KINDS:
        raise ValueError(f"unknown filter {kind}")
    if len(log.imu.t) == 0 or len(log.wheel.t) == 0:
        raise ValueError("the log needs IMU and wheel-speed samples")
    tuning = tuning or FilterTuning(ax_is_accelerometer=True)
    if x0 is None:
        x0 = np.zeros(8)
        x0[3] = log.wheel.z[0, 0]
    rep = Replay(KINDS[kind](params or VehicleParams(), tuning, x0), history)
    n = len(log.imu.t)
    ts, xs, Ps, cost = np.empty(n), np.empty((n, 8)), np.empty((n, 8, 8)), np.zeros(n)
    nis: dict[str, list] = {s: [] for s in STREAMS if s != "steer"}
    k = failures = 0
    clock = time.perf_counter()
    for _, t, stream, z in log.events():
        out = rep.feed(t, stream, z)
        if out is not None:
            y, S = out
            nis[stream].append((t, float(y @ np.linalg.solve(S, y)), len(y)))
        if stream == "imu" and (k == 0 or t >= ts[k - 1]):
            ts[k], xs[k], Ps[k] = t, rep.f.x[:8], rep.f.P[:8, :8]
            now = time.perf_counter()
            cost[k] = (now - clock) * 1e6
            if not rep.f.healthy():
                failures += 1
                if not np.all(np.isfinite(rep.f.x)):
                    raise FloatingPointError(f"{kind}: state is not finite at t = {t:.2f} s")
            k += 1
            clock = time.perf_counter()
    stats = {s: np.array(v, float).reshape(-1, 3) for s, v in nis.items()}
    return ReplayResult(ts[:k], xs[:k], Ps[:k], stats, dict(rep.f.rejected), rep.late, failures, cost[:k])


def integrate_vy(log: SensorLog, vy0: float = 0.0) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Baseline without vehicle model: v_y' = a_y - v_x r with raw signals. Returns time, v_x, v_y."""
    t, z = log.imu.t, log.imu.z
    vx = np.interp(t, log.wheel.t, log.wheel.z[:, 0])
    dt = np.diff(t, append=t[-1])
    rate = np.nan_to_num(z[:, 2] - vx * z[:, 0])
    vy = vy0 + np.concatenate([[0.0], np.cumsum(rate * dt)[:-1]])
    return t, vx, vy
