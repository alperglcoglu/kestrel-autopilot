"""Sensor models: does each one produce the statistics, rates and delays it claims?"""

from dataclasses import replace

import numpy as np
import pytest

from kestrel import simulate
from kestrel.scenarios import SCENARIOS
from kestrel.sim.dynamics import Quadrotor
from kestrel.sim.environment import Environment
from kestrel.sim.params import SensorParams, VehicleParams
from kestrel.sim.sensors import IdealSensors, RealisticSensors, make_sensors
from kestrel.tools import metrics
from kestrel.tools.overrides import RunConfig, apply_overrides, parse_assignment, parse_change

DT = 0.001
QUIET = dict(gyro_noise_density=0, gyro_bias_rw=0, gyro_bias_init=0, accel_noise_density=0,
             accel_bias_rw=0, accel_bias_init=0, baro_noise=0, gps_pos_noise_xy=0,
             gps_pos_noise_z=0, gps_vel_noise=0, mag_noise=0, gps_delay=0)


def realistic(**kw):
    return SensorParams(**{"model": "realistic", **QUIET, **kw})


def resting_quad():
    """On the ground, motors off: the true rates are 0 and the true specific force is +g."""
    quad = Quadrotor(VehicleParams(), Environment())
    quad.step(np.zeros(4), DT, 0.0)
    return quad


def samples(sensors, quad, seconds, field):
    return np.array([getattr(sensors.read(quad, k * DT), field)
                     for k in range(int(round(seconds / DT)))])


def test_resting_accelerometer_reads_plus_g():
    quad = resting_quad()
    s = IdealSensors().read(quad, 0.0)
    np.testing.assert_allclose(s.accel, (0, 0, 9.81), atol=1e-12)
    np.testing.assert_allclose(s.gyro, 0)


@pytest.mark.parametrize("field, key, density", [
    ("gyro", "gyro_noise_density", 3.394e-4),
    ("accel", "accel_noise_density", 4.0e-3),
])
def test_imu_white_noise_has_the_specified_sigma(field, key, density):
    x = samples(RealisticSensors(realistic(**{key: density})), resting_quad(), 10.0, field)
    expected = density * np.sqrt(1000.0)          # sigma of one sample = density * sqrt(rate)
    np.testing.assert_allclose(x.std(axis=0), expected, rtol=0.05)


def test_gyro_bias_random_walk_grows_like_sqrt_time():
    rw, T = 1e-3, 1.0
    quad = resting_quad()
    ends = [samples(RealisticSensors(realistic(gyro_bias_rw=rw, seed=s)), quad, T, "gyro")[-1]
            for s in range(100)]
    assert np.std(ends) == pytest.approx(rw * np.sqrt(T), rel=0.15)   # 300 values


def test_turn_on_bias_is_constant_and_seeded():
    quad = resting_quad()
    a = samples(RealisticSensors(realistic(gyro_bias_init=0.01, seed=3)), quad, 0.5, "gyro")
    b = samples(RealisticSensors(realistic(gyro_bias_init=0.01, seed=3)), quad, 0.5, "gyro")
    c = samples(RealisticSensors(realistic(gyro_bias_init=0.01, seed=4)), quad, 0.5, "gyro")
    assert np.all(a == a[0]) and np.array_equal(a, b) and not np.array_equal(a, c)


def test_sample_rates_and_hold():
    quad = resting_quad()
    sens = RealisticSensors(realistic(baro_noise=0.1, gps_pos_noise_xy=0.3))
    reads = [sens.read(quad, k * DT) for k in range(2000)]
    assert len({r.baro_t for r in reads}) == 100           # 50 Hz over 2 s
    assert len({r.mag_t for r in reads}) == 200            # 100 Hz
    assert len({r.gps_t for r in reads}) == 20             # 10 Hz
    assert len({r.baro_alt for r in reads}) == 100         # held between samples


def test_gps_arrives_late_with_the_measurement_time():
    quad = Quadrotor(VehicleParams(), Environment())
    sens = RealisticSensors(realistic(gps_delay=0.15))
    v = 2.0
    for k in range(3000):
        t = k * DT
        quad.pos[:] = (v * t, 0, 1)                         # moving at 2 m/s along x
        s = sens.read(quad, t)
        if t < 0.15 - 1e-9:
            assert s.gps_t == -1.0                         # no fix has arrived yet
        else:
            assert 0.15 - 1e-9 <= t - s.gps_t < 0.25       # delay + up to one period
            assert s.gps_pos[0] == pytest.approx(v * s.gps_t)


def test_ideal_model_is_selectable_and_unchanged():
    assert isinstance(make_sensors(SensorParams()), IdealSensors)
    with pytest.raises(ValueError):
        make_sensors(SensorParams(model="perfect"))


def test_override_keys():
    assert parse_assignment("sensors.model=realistic") == ("sensors.model", "realistic")
    assert parse_assignment("sensors.seed=0") == ("sensors.seed", 0)
    with pytest.raises(ValueError):
        parse_assignment("sensors.model=perfect")
    with pytest.raises(ValueError):
        parse_change("5:sensors.model=realistic")          # start-only
    change = parse_change("5:sensors.gps_delay=0.3")      # allowed in flight
    assert change.label == "sensors.gps_delay=0.3"


def test_in_flight_sensor_change_is_applied():
    cfg = apply_overrides(RunConfig(), ["sensors.model=realistic"])
    sc = replace(SCENARIOS["hover_hold"], duration=3.0)
    log = simulate.run(sc, cfg, (parse_change("1.0:sensors.baro_noise=0", cfg),))
    t, baro, z = log["t"], log["baro"], log["pos"][:, 2]
    assert np.std((baro - z)[t < 1.0]) > 0.05
    # after the change the baro is exact again, up to its 20 ms sample-and-hold
    late = (t > 1.05)
    assert np.max(np.abs(baro[late] - z[late])) < 0.03


def test_realistic_run_is_reproducible_and_flies():
    cfg = apply_overrides(RunConfig(), ["sensors.model=realistic"])
    sc = SCENARIOS["hover_hold"]
    a, b = simulate.run(sc, cfg), simulate.run(sc, cfg)
    np.testing.assert_array_equal(a["pos"], b["pos"])
    # the FC uses the raw sensors (no estimator yet): poor, but it must not crash or diverge
    res = metrics.evaluate(sc, a)
    assert res["Gust"].max_error < 2.0
    assert np.all(np.abs(a["pos"]) < 5)
