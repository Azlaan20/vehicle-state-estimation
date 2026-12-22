import numpy as np
import pytest

from vse import twotrack as tt
from vse.model import G
from vse.scenarios import Sensors, sense, simulate

P = tt.params_for(1)


def settle(steer, v, mu=1.4, seconds=2.0, dt=0.002, force=0.0, p=P):
    x = tt.initial_state(p, v)
    for _ in range(round(seconds / dt)):
        x = tt.rk4_step(p, x, np.full(1, steer), np.full(1, force), np.full(1, mu), dt)
        x[3] = v
    return x


def test_wheel_loads_add_up_and_balance_the_roll_and_pitch_moment():
    vx, ax, ay = 12.0, 2.0, 6.0
    fz = tt.wheel_loads(P, vx, ax, ay)[:, 0]
    assert fz.sum() == pytest.approx(280 * G + 1.2 * vx**2)
    roll = (fz[1] - fz[0]) * 1.22 / 2 + (fz[3] - fz[2]) * 1.18 / 2  # left turn (ay > 0) loads the right wheels
    assert roll == pytest.approx(280 * 0.30 * ay)
    static = tt.wheel_loads(P, vx, 0.0, 0.0)[:, 0]
    assert (fz - static)[2:].sum() == pytest.approx(280 * 0.30 * ax / 1.55)


def test_combined_slip_never_exceeds_the_friction_circle():
    rng = np.random.default_rng(0)
    fz = np.full((4, 500), 700.0)
    fx, fy = tt.combined_slip_force(
        tt.params_for(500), rng.normal(0, 0.3, (4, 500)), rng.normal(0, 0.3, (4, 500)), fz, 1.2
    )
    limit = 1.2 * 700 * (1 - 0.12 * (700 / (280 * G / 4) - 1))
    assert np.hypot(fx, fy).max() <= limit * (1 + 1e-9)


def test_longitudinal_slip_costs_lateral_force():
    fz, slip = np.full((4, 1), 700.0), np.full((4, 1), 0.06)
    pure = tt.combined_slip_force(P, 0 * slip, slip, fz, 1.2)[1]
    mixed = tt.combined_slip_force(P, 2 * slip, slip, fz, 1.2)[1]
    assert np.all(mixed < 0.8 * pure)


def test_small_steering_matches_the_linear_yaw_gain():
    v, steer = 10.0, 0.004
    x = settle(steer, v)
    fz = tt.wheel_loads(P, v, 0, 0)[:, 0]
    fz0 = 280 * G / 4
    c = [1.4 * f * (1 - 0.12 * (f / fz0 - 1)) * P.C[0] * b for f, b in zip(fz, (P.Bf[0], P.Bf[0], P.Br[0], P.Br[0]))]
    k_us = 280 / 1.55 * (0.75 / (c[0] + c[1]) - 0.80 / (c[2] + c[3]))
    assert x[5, 0] == pytest.approx(v * steer / (1.55 + k_us * v**2), rel=0.03)


def test_left_and_right_turns_are_mirror_images():
    a, b = settle(0.05, 10.0, seconds=1.5), settle(-0.05, 10.0, seconds=1.5)
    assert a[4, 0] == pytest.approx(-b[4, 0], rel=1e-9)
    assert a[5, 0] == pytest.approx(-b[5, 0], rel=1e-9)
    assert a[3, 0] == pytest.approx(b[3, 0])


def test_step_size_is_small_enough():
    kw = {"duration": 8.0, "kinds": ("slalom", "corner_brake")}
    fine, used = simulate([3], dt=0.001, **kw), simulate([3], dt=0.002, **kw)
    beta = [np.degrees(np.arctan2(d.x[:, 4, 0], d.x[:, 3, 0])) for d in (fine, used)]
    assert np.max(np.abs(beta[0] - beta[1])) < 0.05


def test_drives_are_reproducible_and_seeds_differ():
    a, b = simulate([5, 6], duration=6.0, dt=0.002), simulate([5, 6], duration=6.0, dt=0.002)
    assert np.array_equal(a.x, b.x)
    assert not np.allclose(a.ay[:, 0], a.ay[:, 1])


def test_accelerometers_see_all_tyre_forces_and_gravity():
    d = simulate([1], duration=8.0, dt=0.002, kinds=("circle",))
    quiet = {
        n: 0.0 for n in ("gyro_noise", "gyro_bias", "gyro_scale", "acc_noise", "acc_bias", "acc_scale", "wheel_noise")
    }
    log = sense(d, 0, Sensors(**quiet, wheel_scale=0.0, steer_noise=0.0, steer_bias=0.0))
    r = d.reference(0)
    n = len(log.imu.t)
    # the integral of the accelerometer has to reproduce the change of speed (a difference quotient fails at force steps)
    acc = log.imu.z[:, 1] / (1 + np.deg2rad(0.8)) + (r["vy"] * r["r"])[:n]
    speed = r["vx"][0] + np.concatenate([[0.0], np.cumsum((acc[1:] + acc[:-1]) / 2 * 0.01)])
    assert np.max(np.abs(speed - r["vx"][:n])) < 0.03
    assert np.allclose(log.imu.z[:, 2], d.ay[:n, 0] * (1 + np.deg2rad(1.2)), atol=2e-3)


def test_a_fault_does_not_change_the_other_errors():
    d = simulate([2], duration=6.0, dt=0.002)
    a, b = sense(d, 0), sense(d, 0, Sensors(outage=(2.0, 4.0)))
    assert np.array_equal(a.imu.z, b.imu.z)
    assert not np.any((b.gnss_pos.t >= 2) & (b.gnss_pos.t < 4))
