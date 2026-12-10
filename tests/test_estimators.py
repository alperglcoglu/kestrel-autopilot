"""Estimators: do they converge, use only real sensors, and fly the vehicle?"""

import numpy as np
import pytest

import kestrel.simulate as simulate_mod
from kestrel import simulate
from kestrel.fc.ekf import Ekf
from kestrel.fc.estimator import ESTIMATORS, make_estimator
from kestrel.fc.gains import EstimatorParams
from kestrel.fc.interfaces import FCConfig, SensorData
from kestrel.rotations import euler_to_q, q_to_euler, q_to_R
from kestrel.scenarios import SCENARIOS
from kestrel.sim.sensors import RealisticSensors, make_sensors
from kestrel.tools import metrics
from kestrel.tools.overrides import RunConfig, apply_overrides, parse_assignment, parse_change

DT = 0.001
REAL = ("complementary", "mahony", "ekf")


def at_rest(roll, pitch, yaw, t, gyro_bias=(0, 0, 0), pos=(0, 0, 1)):
    """What perfect sensors read on a vehicle hanging still with this attitude."""
    cfg = FCConfig()
    R = q_to_R(euler_to_q(roll, pitch, yaw))
    return SensorData(t=t, gyro=np.array(gyro_bias, float), accel=R.T @ [0, 0, cfg.gravity],
                      mag=R.T @ cfg.mag_field, baro_alt=pos[2], gps_pos=np.array(pos, float),
                      gps_vel=np.zeros(3), ahrs_q=np.full(4, np.nan), baro_t=t, gps_t=t, mag_t=t)


@pytest.mark.parametrize("name", REAL)
def test_finds_a_still_attitude_without_the_truth(name):
    est = make_estimator(name, FCConfig(), EstimatorParams())
    target = np.radians([10, -5, 60])
    for k in range(2000):
        e = est.update(DT, at_rest(*target, k * DT))
    np.testing.assert_allclose(q_to_euler(e.attitude), target, atol=np.radians(0.5))
    assert np.all(np.isfinite(e.attitude))          # ahrs_q (NaN here) was never used
    np.testing.assert_allclose(e.position, (0, 0, 1), atol=0.05)


@pytest.mark.parametrize("name, seconds", [("mahony", 60.0), ("ekf", 20.0)])
def test_learns_a_constant_gyro_bias(name, seconds):
    bias = np.array([0.01, -0.02, 0.015])            # rad/s
    est = make_estimator(name, FCConfig(), EstimatorParams())
    for k in range(int(seconds / DT)):
        e = est.update(DT, at_rest(0.1, 0.0, 1.0, k * DT, gyro_bias=bias))
    np.testing.assert_allclose(e.gyro_bias, bias, atol=0.002)
    np.testing.assert_allclose(e.rate, 0, atol=0.002)


def test_ekf_covariance_stays_symmetric_positive_and_shrinks():
    ekf = Ekf(FCConfig(), EstimatorParams())
    s0 = ekf.sigma().copy()
    for k in range(5000):
        ekf.update(DT, at_rest(0.0, 0.0, 0.0, k * DT))
    P = ekf.Pm
    np.testing.assert_allclose(P, P.T, atol=1e-12)
    assert np.linalg.eigvalsh(P).min() > 0
    assert np.all(ekf.sigma()[:9] < s0[:9])          # position, velocity, attitude


def test_ekf_rejects_an_outlier():
    ekf = Ekf(FCConfig(), EstimatorParams())
    for k in range(3000):
        ekf.update(DT, at_rest(0.0, 0.0, 0.0, k * DT))
    s = at_rest(0.0, 0.0, 0.0, 3.0)
    s.gps_pos = np.array([50.0, 0.0, 1.0])            # a GPS glitch
    e = ekf.update(DT, s)
    assert ekf.rejected >= 1 and abs(e.position[0]) < 0.05


def test_no_real_estimator_reads_the_true_attitude(monkeypatch):
    """Fly with ahrs_q = NaN: only the ideal estimator would notice."""
    class Blindfolded(RealisticSensors):
        def read(self, quad, t):
            s = super().read(quad, t)
            s.ahrs_q = np.full(4, np.nan)
            return s

    monkeypatch.setattr(simulate_mod, "make_sensors",
                        lambda p: Blindfolded(p) if p.model == "realistic" else make_sensors(p))
    for name in REAL:
        cfg = apply_overrides(RunConfig(), ["sensors.model=realistic", f"fc.estimator={name}"])
        log = simulate.run(SCENARIOS["hover_hold"], cfg)
        assert np.all(np.isfinite(log["pos"])), name


def test_ekf_flies_the_square_with_realistic_sensors():
    cfg = apply_overrides(RunConfig(), ["sensors.model=realistic", "fc.estimator=ekf"])
    res = metrics.evaluate(SCENARIOS["square_route"], simulate.run(SCENARIOS["square_route"], cfg))
    assert res["Square 2 m"].completed
    assert res["Square 2 m"].max_cross_track < 0.2      # 10.8 cm today; 94 cm on raw sensors
    assert res["Estimation"].pos_rms < 0.15


def test_accelerometer_is_not_gravity_on_a_multirotor():
    """The step-6 finding: tilt from the accelerometer reads ~level while the vehicle tilts.
    Plain filters (acc_comp=0) suffer even with perfect sensors; the EKF does not."""
    sc = SCENARIOS["position_steps"]
    errs = {}
    for name in ("complementary", "ekf"):
        cfg = apply_overrides(RunConfig(), [f"fc.estimator={name}", "estimator.acc_comp=0"])
        errs[name] = metrics.evaluate(sc, simulate.run(sc, cfg))["Estimation"].att_max[0]
    assert errs["complementary"] > 4.0               # deg (6.9 measured)
    assert errs["ekf"] < 0.2


def test_estimator_keys():
    assert parse_assignment("fc.estimator=ekf") == ("fc.estimator", "ekf")
    with pytest.raises(ValueError):
        parse_assignment("fc.estimator=kalman")
    with pytest.raises(ValueError):
        parse_change("3:fc.estimator=ekf")
    assert parse_change("3:estimator.mahony_kp=2").value == 2.0
    with pytest.raises(ValueError):
        make_estimator("kalman", FCConfig(), EstimatorParams())
    assert set(ESTIMATORS) == {"ideal", *REAL}


def test_estimation_report_only_when_something_is_not_ideal():
    sc = SCENARIOS["basic_steps"]
    assert "Estimation" not in metrics.evaluate(sc, simulate.run(sc))
    log = simulate.run(sc, apply_overrides(RunConfig(), ["fc.estimator=ekf"]))
    est = metrics.evaluate(sc, log)["Estimation"]
    assert max(est.att_rms) < 0.1                    # ideal sensors: EKF ~ the truth
