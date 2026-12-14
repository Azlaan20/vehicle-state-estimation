import numpy as np
import pytest

from vse import FilterTuning, VehicleParams, make_measurements, run_filter, simulate_truth
from vse.filters import _EPS, EKF, _num_jacobian, h_gnss
from vse.model import magic_formula, rk4_step

P = VehicleParams()


@pytest.fixture(scope="module")
def short_run():
    truth = simulate_truth(duration=25.0)
    meas = make_measurements(truth, seed=1)
    return truth, meas


def test_magic_formula_is_odd_and_saturates_at_mu_fz():
    a = np.linspace(-0.3, 0.3, 601)
    fy = magic_formula(a, 1.3, 1000.0, P.Bf, P.Cf, P.Ef)
    assert np.allclose(fy, -fy[::-1])
    assert np.max(fy) == pytest.approx(1300.0, rel=0.01)


def test_steady_state_yaw_gain_matches_linear_bicycle_model():
    """Small steering at constant speed must reproduce r = v * delta / (L + K_us v^2)."""
    v, delta, mu = 10.0, np.deg2rad(0.5), 1.5
    x = np.array([0, 0, 0, v, 0, 0], float)
    for _ in range(6000):                       # 6 s at 1 ms
        x = rk4_step(P, x, delta, 0.0, mu, 1e-3)
        x[3] = v                                # hold speed (cruise control)
    cf, cr = P.cornering_stiffness(mu, v)
    k_us = P.m / P.L * (P.lr / cf - P.lf / cr)
    r_lin = v * delta / (P.L + k_us * v * v)
    assert x[5] == pytest.approx(r_lin, rel=0.02)


def test_numerical_jacobian_matches_analytic_gnss_jacobian():
    x = np.array([1.0, 2.0, 0.3, 12.0, 0.4, 0.2, 1.2, 0.01])
    J = _num_jacobian(h_gnss, x, _EPS)
    psi, vx, vy = x[2], x[3], x[4]
    c, s = np.cos(psi), np.sin(psi)
    assert J[2, 2] == pytest.approx(-vx * s - vy * c, rel=1e-4)
    assert J[3, 3] == pytest.approx(s, rel=1e-4)
    assert J[0, 0] == pytest.approx(1.0) and J[0, 1] == pytest.approx(0.0, abs=1e-9)


@pytest.mark.parametrize("kind", ["ekf", "ukf"])
def test_filters_estimate_sideslip_and_gyro_bias(short_run, kind):
    truth, meas = short_run
    log = run_filter(kind, meas, truth)
    ti = np.searchsorted(truth.t, meas.t)
    m = meas.t > 3
    rmse = np.sqrt(np.mean(np.rad2deg(log.beta[m] - truth.beta[ti][m]) ** 2))
    assert rmse < 0.2
    assert abs(log.x[-1, 7] - meas.spec.gyro_bias) < np.deg2rad(0.1)


def test_friction_converges_under_lateral_excitation(short_run):
    truth, meas = short_run
    log = run_filter("ekf", meas, truth, tuning=FilterTuning(mu0=1.0))
    ti = np.searchsorted(truth.t, meas.t)
    excited = (np.abs(truth.ay[ti]) > 0.5 * 9.81) & (meas.t > 8)
    assert np.mean(np.abs(log.x[excited, 6] - 1.5)) < 0.12


def test_friction_is_frozen_without_excitation():
    f = EKF(P, FilterTuning(), np.array([0, 0, 0, 10.0, 0, 0, 0, 0]))
    mu_before = f.x[6]
    f.update_imu(np.array([0.0, 0.5, 10.0]), 0.0)     # |a_y| below the excitation threshold
    assert f.x[6] == mu_before


def test_fixed_mu_filter_breaks_on_wet_surface():
    """Guards the main argument of the project: a wrong friction value biases beta."""
    truth = simulate_truth(duration=50.0)
    meas = make_measurements(truth, seed=2)
    ti = np.searchsorted(truth.t, meas.t)
    wet = (meas.t > 37) & (meas.t < 50)
    errs = {}
    for name, tu in {"adaptive": FilterTuning(), "fixed": FilterTuning(estimate_mu=False, mu0=1.5)}.items():
        lg = run_filter("ekf", meas, truth, tuning=tu)
        errs[name] = np.sqrt(np.mean(np.rad2deg(lg.beta[wet] - truth.beta[ti][wet]) ** 2))
    assert errs["fixed"] > 5 * errs["adaptive"]
