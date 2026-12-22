from dataclasses import replace

import numpy as np
import pytest

from vse.consistency import at_times, average_bounds, effective_samples, errors, nees, settle_time
from vse.filters import EKF, UKF, FilterTuning
from vse.model import VehicleParams
from vse.replay import Replay, SensorLog, Stream, integrate_vy, run_log
from vse.scenarios import Sensors, sense, simulate

T = FilterTuning(
    ax_is_accelerometer=True, r_acc=0.7, r_gyro=0.0075, r_wheel=0.25, q_vy=0.2, q_r=0.2, q_vx=0.1, gate=0.9999
)
VEH = VehicleParams(Bf=11.8, Df=0.97, Br=13.7, Dr=1.06)


@pytest.fixture(scope="module")
def drive():
    return simulate([11], duration=12.0, dt=0.002)


def test_late_samples_give_the_same_estimate_as_samples_in_time(drive):
    now = run_log("ekf", sense(drive, 0), VEH, T)
    late = run_log("ekf", sense(drive, 0, Sensors(gnss_delay=0.15)), VEH, T)
    # after the last late sample has arrived both filters have used the same information
    assert late.late == 0
    k = np.searchsorted(now.t, 11.0)
    assert np.any(np.abs(now.x[:k] - late.x[:k]) > 1e-4)  # until then the late filter knows less
    f = [Replay(EKF(VEH, T, np.array([0, 0, 0, 10.0, 0, 0, 0, 0]))) for _ in range(2)]
    ev = sorted((e[1], e[2], e[3]) for e in sense(drive, 0).events() if e[1] < 1.0 and e[2] != "gnss_pos")
    gnss = [e for e in ev if e[1] == "gnss_vel"][5]
    rest = [e for e in ev if e is not gnss and e[0] != gnss[0]]
    order = sorted([*rest, gnss], key=lambda e: e[0])
    for e in order:
        f[0].feed(*e)
    shuffled = [e for e in rest if e[0] < gnss[0] + 0.12] + [gnss] + [e for e in rest if e[0] >= gnss[0] + 0.12]
    for e in shuffled:
        f[1].feed(*e)
    assert np.allclose(f[0].f.x, f[1].f.x, atol=1e-12) and np.allclose(f[0].f.P, f[1].f.P, atol=1e-12)


def test_samples_older_than_the_history_are_counted_and_ignored():
    rep = Replay(EKF(VEH, T, np.array([0, 0, 0, 10.0, 0, 0, 0, 0])), history=0.2)
    for t in np.arange(0, 1, 0.01):
        rep.feed(t, "wheel", np.array([10.0]))
    x = rep.f.x.copy()
    assert rep.feed(0.3, "wheel", np.array([99.0])) is None
    assert rep.late == 1 and np.array_equal(x, rep.f.x)


def test_missing_and_invalid_samples(drive):
    log = sense(drive, 0, Sensors(imu_loss=0.4, gnss_loss=0.5))
    log.imu.z[50:55] = np.nan
    run = run_log("ukf", log, VEH, T)
    assert len(run.t) == len(log.imu.t) - 5
    assert errors(run, drive.reference(0), 3.0)["beta_rmse"] < 1.0
    assert run.failures == 0


def test_gate_refuses_outliers_but_recovers_from_a_wrong_state():
    f = EKF(VEH, T, np.array([0, 0, 0, 10.0, 0, 0, 0, 0]))
    R, h = np.array([[0.01]]), lambda s: s[3:4]
    f._update(np.array([10.0]), h, R, sensor="wheel")
    f._update(np.array([25.0]), h, R, sensor="wheel")
    assert f.x[3] == pytest.approx(10.0) and f.rejected == {"wheel": 1}
    for _ in range(12):  # the change is real: accepted after gate_reset refusals
        f._update(np.array([25.0]), h, R, sensor="wheel")
        f.P[3, 3] += 0.01
    assert f.x[3] > 15


def test_covariance_stays_valid_during_an_outage_and_the_filter_recovers(drive):
    ref = drive.reference(0)
    out = run_log("ekf", sense(drive, 0, Sensors(outage=(4.0, 8.0))), VEH, T)
    assert out.failures == 0
    assert np.all(np.linalg.eigvalsh(out.P[::50]) > -1e-12)
    dist = np.hypot(*(out.x[:, :2] - np.column_stack([at_times(ref, out.t)[k] for k in "XY"])).T)
    assert settle_time(out.t, dist, 0.2, start=8.0) < 1.0
    sd = np.sqrt(out.P[:, 0, 0])
    assert sd[np.searchsorted(out.t, 7.9)] > 3 * sd[np.searchsorted(out.t, 3.9)]


def test_model_filter_beats_plain_integration(drive):
    ref, log = drive.reference(0), sense(drive, 0)
    t, vx, vy = integrate_vy(log)
    drift = np.sqrt(np.mean((np.arctan2(vy, vx) - at_times(ref, t)["beta"]) ** 2))
    assert np.degrees(drift) > 3 * errors(run_log("ekf", log, VEH, T), ref, 3.0)["beta_rmse"]


def test_known_failure_wrong_tyre_stiffness_makes_the_filter_overconfident(drive):
    soft = replace(VEH, Bf=0.6 * VEH.Bf, Br=0.6 * VEH.Br)
    ref, log = drive.reference(0), sense(drive, 0)
    good, bad = (nees(run_log("ekf", log, v, T), ref)[300:].mean() for v in (VEH, soft))
    assert bad > 2 * good and bad > 4.5


def test_invalid_logs_are_refused():
    ok = Stream([0.0, 1.0], [[1.0], [1.0]])
    with pytest.raises(ValueError, match="must not decrease"):
        Stream([1.0, 0.5], [[1.0], [1.0]])
    with pytest.raises(ValueError, match="shape"):
        Stream([0.0], [1.0])
    with pytest.raises(ValueError, match="before it was measured"):
        Stream([1.0], [[1.0]], np.array([0.5]))
    with pytest.raises(ValueError, match="needs 3 columns"):
        SensorLog(steer=ok, imu=ok, wheel=ok)
    log = SensorLog(ok, Stream([0.0, 1.0], np.zeros((2, 3))), ok)
    with pytest.raises(ValueError, match="unknown filter"):
        run_log("pf", log)
    with pytest.raises(ValueError, match="unknown stream"):
        Replay(EKF(VEH, T, np.zeros(8))).feed(0.0, "lidar", np.zeros(1))


def test_consistency_statistics():
    rng = np.random.default_rng(0)
    lo, hi = average_bounds(3, 30)
    means = rng.chisquare(3, (4000, 30)).mean(axis=1)
    assert np.mean((means > lo) & (means < hi)) == pytest.approx(0.95, abs=0.012)
    white = rng.normal(size=4000)
    slow = np.convolve(white, np.ones(50) / 50, "valid")
    assert effective_samples(white) > 3000 and effective_samples(slow) < 250
    t = np.arange(0, 10, 0.1)
    assert settle_time(t, np.where(t < 3, 5.0, 0.0), 1.0) == pytest.approx(3.0)
    assert settle_time(t, np.full(100, 5.0), 1.0) == np.inf


WRONG = {"m": 0.1, "Iz": 0.13, "Bf": 0.16, "Br": 0.14, "cog": 0.035, "steer": 0.002}


def test_declared_uncertainty_of_the_vehicle_data_widens_the_interval(drive):
    soft = replace(VEH, Bf=0.75 * VEH.Bf, Br=0.8 * VEH.Br)
    ref, log = drive.reference(0), sense(drive, 0)
    exact, honest = (errors(run_log("ekf", log, soft, t), ref, 3.0) for t in (T, replace(T, consider=WRONG)))
    assert honest["beta_interval_halfwidth"] > 1.05 * exact["beta_interval_halfwidth"]
    assert honest["beta_coverage95"] >= exact["beta_coverage95"]


def test_vehicle_data_are_never_estimated_and_the_covariance_stays_valid(drive):
    f = EKF(VEH, replace(T, consider=WRONG), np.array([0, 0, 0, 15.0, 0, 0, 1.0, 0]))
    before = f.P[8:, 8:].copy()
    for k in range(200):
        f.predict(0.03, 0.2, 0.01)
        f.update_imu(np.array([0.1 + 0.01 * (k % 5), 2.0, 15.0]), 0.03)
    assert np.all(f.x[8:] == 0) and np.allclose(f.P[8:, 8:], before)
    assert np.linalg.eigvalsh((f.P + f.P.T) / 2).min() > -1e-12


def test_zero_uncertainty_gives_the_plain_filter(drive):
    log = sense(drive, 0)
    plain, zero = (run_log("ekf", log, VEH, t) for t in (T, replace(T, consider=dict.fromkeys(WRONG, 0.0))))
    assert np.allclose(plain.x, zero.x, atol=1e-6) and np.allclose(plain.P, zero.P, atol=1e-6)


def test_unsupported_uncertainty_is_refused():
    with pytest.raises(ValueError, match="unknown vehicle data"):
        EKF(VEH, FilterTuning(consider={"colour": 1.0}), np.zeros(8))
    with pytest.raises(ValueError, match="only supported by the EKF"):
        UKF(VEH, FilterTuning(consider={"m": 0.1}), np.zeros(8))
