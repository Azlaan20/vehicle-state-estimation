"""Heading filter of the fourth protocol, on made-up drives with a known answer."""

import numpy as np
import pytest

from vse.datasets.revs import corvette
from vse.heading import HeadingTuning, model_sideslip, run_heading, wrap
from vse.model import G, magic_formula
from vse.replay import SensorLog, Stream

CAR = corvette(Bf=19.7, Cf=1.3, Ef=0.0, Df=1.063, Br=22.2, Cr=1.3, Er=0.0, Dr=1.166)
SLOPE = HeadingTuning().rear_stiffness


def drive(bias=0.0, scale=0.0, model_error=0.0, seconds=120.0):
    """Straights and corners at 30 m/s. In corners the true sideslip is off the model by ``model_error``."""
    t = np.arange(0, seconds, 0.01)
    r = 0.25 * np.clip(np.sin(2 * np.pi * t / 20) * 2, 0, 1)
    ay = 30.0 * r
    beta = (
        np.array([model_sideslip(CAR, 30.0, a, b, SLOPE) for a, b in zip(r, ay, strict=True)]) + model_error * r / 0.25
    )
    psi = 1.0 + np.concatenate([[0], np.cumsum((r[1:] + r[:-1]) / 2 * 0.01)])
    g = slice(None, None, 10)
    course = (psi + beta)[g]
    log = SensorLog(
        Stream(t, np.zeros((len(t), 1))),
        Stream(t, np.column_stack([r * (1 + scale) + bias, np.zeros_like(t), ay])),
        Stream(t[g], np.full((len(t[g]), 1), 30.0)),
        None,
        Stream(t[g], 30.0 * np.column_stack([np.cos(course), np.sin(course)])),
    )
    return log, beta


def test_tyre_curve_is_inverted():
    ay = 6.0
    slip = CAR.lr * 0.2 / 30 - model_sideslip(CAR, 30.0, 0.2, ay)
    load = CAR.m * G * CAR.lf / CAR.L
    assert magic_formula(slip, CAR.Dr, load, CAR.Br, CAR.Cr, 0.0) == pytest.approx(
        CAR.m * ay * CAR.lf / CAR.L, rel=1e-6
    )


def test_wrong_tyre_model_in_corners_hardly_matters():
    log, beta = drive(model_error=np.radians(1.5))
    r = run_heading(log, CAR)
    late = r.t > 20
    error = np.degrees(r.beta - beta)[late]
    assert np.sqrt(np.mean(error**2)) < 0.4  # the model alone is off by 1.5 degrees in every corner


def test_gyro_bias_and_scale_are_found():
    log, beta = drive(bias=5e-4, scale=0.004)
    r = run_heading(log, CAR)
    late = r.t > 60
    assert np.sqrt(np.mean(np.degrees(r.beta - beta)[late] ** 2)) < 0.1
    assert np.mean(np.abs(r.beta - beta)[late] < 1.96 * r.beta_sd[late]) > 0.95


def test_causal_and_uncertainty_grows_without_gnss():
    log, _ = drive()
    full = run_heading(log, CAR)
    v = log.gnss_vel
    keep = v.t < 60
    cut = SensorLog(log.steer, log.imu, log.wheel, None, Stream(v.t[keep], v.z[keep]))
    part = run_heading(cut, CAR)
    before = part.t < 59.9
    np.testing.assert_array_equal(full.beta[before], part.beta[before])
    assert part.beta_sd[-1] > 2 * part.beta_sd[5900] and part.since_gnss[-1] > 59


def test_rolling_backwards_does_not_spoil_the_heading():
    """Found on a recorded drive: after a spin the course points against the heading for some seconds."""
    log, beta = drive()
    v = log.gnss_vel
    z = v.z.copy()
    z[(v.t > 60) & (v.t < 63)] *= -1
    turned = SensorLog(log.steer, log.imu, log.wheel, None, Stream(v.t, z))
    late = log.imu.t > 64
    rms = lambda tuning: np.sqrt(np.mean(np.degrees(run_heading(turned, CAR, tuning).beta - beta)[late] ** 2))
    assert rms(HeadingTuning()) < 0.1 < rms(HeadingTuning(gate=None))


def test_lost_heading_starts_again():
    log, beta = drive()
    imu = log.imu.z.copy()
    imu[5000:5010, 0] += 20.0  # one wrong gyro burst turns the integrated heading by about 115 degrees
    r = run_heading(SensorLog(log.steer, Stream(log.imu.t, imu), log.wheel, None, log.gnss_vel), CAR)
    late = r.t > 80
    assert np.sqrt(np.mean(np.degrees(r.beta - beta)[late] ** 2)) < 0.5


def test_needs_gnss_and_sensible_settings():
    log, _ = drive(seconds=5)
    with pytest.raises(ValueError, match="GNSS"):
        run_heading(log.without("gnss_vel"), CAR)
    with pytest.raises(ValueError):
        HeadingTuning(min_speed=0)
    assert wrap(np.pi + 0.1) == pytest.approx(-np.pi + 0.1)
