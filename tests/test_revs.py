from pathlib import Path

import numpy as np
import pytest
from scipy.io import savemat

from vse.consistency import at_times
from vse.datasets.revs import CARS, RevsOuting, corvette, cut, driving_segments, pulse_speed
from vse.filters import FilterTuning
from vse.replay import SensorLog, Stream, run_log

FIXTURE = Path(__file__).parent / "fixtures" / "revs_25s.mat"
TYRES = {"Bf": 19.7, "Cf": 1.3, "Ef": 0.0, "Df": 1.063, "Br": 22.2, "Cr": 1.3, "Er": 0.0, "Dr": 1.166}
C = 1.967


@pytest.fixture(scope="module")
def outing():
    return RevsOuting(FIXTURE)


def test_reference_uses_one_consistent_frame(outing):
    r, log = outing.reference(), outing.sensors(C)
    east = r["vx"] * np.cos(r["psi"]) - r["vy"] * np.sin(r["psi"])
    north = r["vx"] * np.sin(r["psi"]) + r["vy"] * np.cos(r["psi"])
    v = at_times({"t": r["t"], "e": east, "n": north}, log.gnss_vel.t)
    assert np.abs(v["e"] - log.gnss_vel.z[:, 0]).max() < 0.1
    assert np.abs(v["n"] - log.gnss_vel.z[:, 1]).max() < 0.1
    assert np.allclose(r["beta"], np.arctan2(r["vy"], r["vx"]), atol=1e-3)
    turn = np.degrees(np.unwrap(r["psi"])[-1] - r["psi"][0])
    assert turn == pytest.approx(
        np.degrees(np.trapezoid(r["r"], r["t"]) if hasattr(np, "trapezoid") else np.trapz(r["r"], r["t"])), abs=2
    )


def test_wheel_pulses_give_the_speed(outing):
    log, r = outing.sensors(C), outing.reference()
    v = np.interp(log.wheel.t, r["t"], r["vx"])
    assert np.median(np.abs(log.wheel.z[:, 0] / v - 1)) < 0.02
    assert np.all(log.wheel.arrival > log.wheel.t)


def test_pulse_speed_on_an_artificial_signal():
    t = np.arange(0, 5, 0.001)
    volts = 4.0 * ((t * 10.0) % 1 < 0.5)
    tm, v, arrival = pulse_speed(t, volts, 2.0)
    assert np.allclose(v, 20.0, rtol=0.02)
    assert np.all(arrival - tm > 0.04)
    assert len(pulse_speed(t, 0 * t, 2.0)[0]) == 0


def test_replay_estimates_sideslip(outing):
    log = outing.sensors(C).without("gnss_pos", "gnss_vel")
    tune = FilterTuning(ax_is_accelerometer=True, estimate_mu=False, mu0=1.0, r_acc=1.4, r_gyro=0.0075, r_wheel=0.6,
                        q_vy=0.4, q_r=0.2, q_vx=0.3, q_bg=1e-5)  # fmt: skip
    run = run_log("ekf", log, corvette(**TYRES), tune)
    ref = at_times(outing.reference(), run.t)
    w = run.t > run.t[0] + 3
    error = np.degrees(np.sqrt(np.mean((run.beta - ref["beta"])[w] ** 2)))
    assert error < 0.5
    assert run.failures == 0


def test_segments_split_at_slow_parts_and_gaps():
    t = np.arange(0, 100, 0.1)
    v = np.where((t > 40) & (t < 45), 3.0, 30.0)
    keep = (t < 70) | (t > 72)
    s = Stream(t[keep], v[keep][:, None])
    log = SensorLog(steer=s, imu=Stream(t, np.zeros((1000, 3))), wheel=s)
    parts = driving_segments(log)
    assert len(parts) == 3
    assert cut(log, *parts[1]).imu.t[0] >= parts[1][0]


def test_unusable_files_are_named(tmp_path):
    with pytest.raises(FileNotFoundError, match="download_revs"):
        RevsOuting(tmp_path / "none.mat")
    bad = tmp_path / "bad.mat"
    bad.write_bytes(b"not a mat file" * 20)
    with pytest.raises(ValueError, match="unreadable"):
        RevsOuting(bad)
    savemat(tmp_path / "part.mat", {"insData": {"vxCG": {"time": [0.0, 1.0], "value": [1.0, 1.0]}}})
    with pytest.raises(ValueError, match="tireData is missing"):
        RevsOuting(tmp_path / "part.mat")


def test_recordings_with_a_speed_signal_instead_of_pulses(tmp_path):
    t, tf = np.arange(0, 10, 0.01), np.arange(0, 10, 0.001)
    ins = {n: {"time": t, "value": np.full(len(t), 20.0 if n in ("vxCG", "vNorth") else 0.0)}
           for n in ("vxCG", "yawRate", "axCG", "ayCG", "posE", "posN", "vEast", "vNorth")}  # fmt: skip
    tyre = {"wheelSpeedFL": {"time": tf, "value": 20.0 + tf}, "roadWheelAngle": {"time": tf, "value": 60.0 * (tf > 5)}}
    savemat(tmp_path / "speed.mat", {"insData": ins, "tireData": tyre})
    wheel = RevsOuting(tmp_path / "speed.mat").sensors(C).wheel
    assert np.allclose(np.diff(wheel.t), 0.05)
    assert wheel.z[10, 0] == pytest.approx(20.5)  # speed along the wheel
    assert wheel.z[-1, 0] == pytest.approx(0.5 * (20 + wheel.t[-1]), rel=1e-3)  # turned by 60 degrees


def test_cars_have_the_published_data():
    f = CARS["ferrari_250lm"]()
    assert f.m == 982 and f.lf + f.lr == pytest.approx(2.40)
    assert CARS["corvette"]().m == 1014
