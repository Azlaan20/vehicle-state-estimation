"""Adapter for the Revs Vehicle Dynamics Database: 1963 Corvette Grand Sport (Palm Beach and Monterey) and 1964
Ferrari 250 LM.

Sources: https://purl.stanford.edu/yf219gg2055, hd122pw0365 and tt103jr6546, Open Data Commons Attribution License 1.0. See docs/DATASET.md.

Conventions of the files, checked by the tests: x forward, y left, yaw rate positive counter-clockwise, angles in degrees,
yawAngle counter-clockwise from north. The lateral accelerometer signal contains gravity from roll and bank.
Here: SI units, radians, world frame x east and y north, heading counter-clockwise from east.

What is independent of what: steering angle and wheel pulses come from their own sensors. Yaw rate, accelerations,
velocity, position and sideslip all come from one dual-antenna GNSS/INS unit. The sideslip reference is therefore
not independent of the yaw rate and acceleration that the estimator uses.
"""

from __future__ import annotations

import zlib
from pathlib import Path
from typing import Any

import numpy as np
from scipy.io import loadmat

from ..model import VehicleParams
from ..replay import SensorLog, Stream

WHEELBASE_FRONT, WHEELBASE_REAR, MASS = 1.20, 1.29, 1014.0  # from the parameter file of the dataset
WHEEL_PERIOD = 0.05  # [s] samples taken from a continuous wheel speed signal
PULSE_LEVEL = 3.0  # [V] logic threshold of the wheel sensors, one pulse per revolution


def corvette(**changes) -> VehicleParams:
    """Published mass and geometry. The yaw inertia is not published: m a b is an assumption (dynamic index 1)."""
    base = {
        "m": MASS,
        "Iz": MASS * WHEELBASE_FRONT * WHEELBASE_REAR,
        "lf": WHEELBASE_FRONT,
        "lr": WHEELBASE_REAR,
        "c_down": 0.0,
    }
    return VehicleParams(**{**base, **changes})


def ferrari_250lm(**changes) -> VehicleParams:
    """Published mass and geometry of the parameter file, yaw inertia m a b as for the Corvette."""
    m, a, b = 982.0, 1.33, 1.07
    return VehicleParams(**{"m": m, "Iz": m * a * b, "lf": a, "lr": b, "c_down": 0.0, **changes})


CARS = {"corvette": corvette, "ferrari_250lm": ferrari_250lm}


def pulse_speed(t: np.ndarray, volts: np.ndarray, circumference: float, max_period: float = 0.5):
    """Speed from the time between falling edges. The value belongs to the middle of the interval and is known at its end.

    Returns (time of measurement, speed, time of arrival). Gaps longer than ``max_period`` give no value.
    """
    high = volts > PULSE_LEVEL
    edge = t[1:][high[:-1] & ~high[1:]]
    period = np.diff(edge)
    ok = (period > 0.01) & (period < max_period)
    return ((edge[1:] + edge[:-1]) / 2)[ok], circumference / period[ok], edge[1:][ok]


class RevsOuting:
    """One outing (MAT file). Missing groups or signals raise an error that names them."""

    def __init__(self, path: str | Path):
        self.path = Path(path)
        if not self.path.exists():
            raise FileNotFoundError(f"{self.path} not found; run scripts/download_revs.py first")
        try:
            data = loadmat(self.path, squeeze_me=True, struct_as_record=False)
        except (ValueError, TypeError, OSError, EOFError, zlib.error, NotImplementedError) as e:
            raise ValueError(f"{self.path.name}: unreadable MAT file ({e})") from e
        for group in ("insData", "tireData"):
            if group not in data:
                raise ValueError(f"{self.path.name}: group {group} is missing")
        self._data = data
        self.t = self.signal("insData", "vxCG")[0]

    def signal(self, group: str, name: str) -> tuple[np.ndarray, np.ndarray]:
        s = getattr(self._data[group], name, None)
        if s is None:
            raise ValueError(f"{self.path.name}: signal {group}.{name} is missing")
        t, v = np.asarray(s.time, float), np.asarray(s.value, float)
        if t.shape != v.shape or np.any(np.diff(t) <= 0):
            raise ValueError(f"{self.path.name}: time stamps of {group}.{name} are not valid")
        return t, v

    def _ins(self, name: str) -> np.ndarray:
        return self.signal("insData", name)[1]

    def reference(self) -> dict[str, np.ndarray]:
        """Reference from the GNSS/INS unit. Friction has no reference and is not included."""
        return {
            "t": self.t,
            "X": self._ins("posE"),
            "Y": self._ins("posN"),
            "psi": np.radians(90.0 + self._ins("yawAngle")),
            "vx": self._ins("vxCG"),
            "vy": self._ins("vyCG"),
            "r": np.radians(self._ins("yawRate")),
            "beta": np.radians(self._ins("sideSlip")),
            "ay": self._ins("ayCG"),
        }

    def sensors(self, circumference: float, gnss_rate: float = 10.0) -> SensorLog:
        """Sensor streams for the estimator. GNSS position and velocity are samples of the INS solution."""
        ts, steer = self.signal("tireData", "roadWheelAngle")
        if hasattr(self._data["tireData"], "wheelTicksFL"):
            tw, volts = self.signal("tireData", "wheelTicksFL")
            t_v, v, arrival = pulse_speed(tw, volts, circumference)
        else:  # recordings with a speed signal instead of pulses, calculated by the authors with their circumference
            tw, speed = self.signal("tireData", "wheelSpeedFL")
            step = max(1, round(WHEEL_PERIOD / float(np.median(np.diff(tw)))))
            t_v, v = tw[::step], speed[::step]
            arrival = t_v
        delta = np.radians(np.interp(t_v, ts, steer))
        step = round(100.0 / gnss_rate)
        g = slice(None, None, step)
        return SensorLog(
            steer=Stream(ts[::10], np.radians(steer[::10])[:, None]),
            imu=Stream(
                self.t, np.column_stack([np.radians(self._ins("yawRate")), self._ins("axCG"), self._ins("ayCG")])
            ),
            wheel=Stream(t_v, (v * np.cos(delta))[:, None], arrival),
            gnss_pos=Stream(self.t[g], np.column_stack([self._ins("posE"), self._ins("posN")])[g]),
            gnss_vel=Stream(self.t[g], np.column_stack([self._ins("vEast"), self._ins("vNorth")])[g]),
        )


def driving_segments(log: SensorLog, min_speed: float = 10.0, min_length: float = 20.0) -> list[tuple[float, float]]:
    """Intervals in which the measured wheel speed stays above ``min_speed``. Uses no reference signal."""
    t, v = log.wheel.t, log.wheel.z[:, 0]
    smooth = np.convolve(np.pad(v, 2, mode="edge"), np.ones(5) / 5, "valid")
    fast = smooth > min_speed
    out, start = [], None
    for i in range(len(t)):
        gap = i > 0 and t[i] - t[i - 1] > 0.6
        if start is not None and (not fast[i] or gap):
            if t[i - 1] - start >= min_length:
                out.append((float(start), float(t[i - 1])))
            start = None
        if start is None and fast[i]:
            start = t[i]
    if start is not None and t[-1] - start >= min_length:
        out.append((float(start), float(t[-1])))
    return out


def cut(log: SensorLog, start: float, end: float) -> SensorLog:
    parts: dict[str, Any] = {n: getattr(log, n) for n in ("steer", "imu", "wheel", "gnss_pos", "gnss_vel")}
    parts = {n: s.between(start, end) if s is not None else None for n, s in parts.items()}
    return SensorLog(**parts)
