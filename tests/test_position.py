"""POSITION mode: the position -> velocity -> attitude cascade."""

import numpy as np
import pytest

from kestrel import simulate
from kestrel.rotations import R_to_q, attitude_from_thrust, euler_to_q, q_to_euler, q_to_R
from kestrel.scenarios import SCENARIOS
from kestrel.sim.environment import ForcePulse
from kestrel.tools import metrics
from kestrel.tools.overrides import RunConfig, apply_overrides


@pytest.fixture(scope="module")
def hover():
    sc = SCENARIOS["hover_hold"]
    return metrics.evaluate(sc, simulate.run(sc))


@pytest.fixture(scope="module")
def steps():
    sc = SCENARIOS["position_steps"]
    return metrics.evaluate(sc, simulate.run(sc))


def test_hover_drift_goes_to_zero(hover):
    assert hover["Torque kick"].max_error < 0.05
    assert hover["Gust"].max_error < 0.30
    assert hover["Gust"].final_error < 0.01          # back on the spot 5.5 s after the gust


@pytest.mark.parametrize("name", ["x +1 m", "y +1 m", "z +1 m"])
def test_position_steps(steps, name):
    r = steps[name]
    assert r.overshoot < 5.0
    assert r.settling < 3.0                         # inside 2 cm within 3 s


def test_yaw_does_not_move_the_vehicle_sideways():
    sc = SCENARIOS["position_steps"]
    log = simulate.run(sc)
    m = log["t"] >= 19.0
    xy_err = np.linalg.norm(log["pos"][m, :2] - log["pos_sp"][m, :2], axis=1)
    assert xy_err.max() < 0.01


def test_mass_error_removed_in_position_mode():
    sc = SCENARIOS["hover_hold"]
    log = simulate.run(sc, apply_overrides(RunConfig(), ["fc.mass=1.2"]))
    z = log["pos"][:, 2]
    assert z.max() < 1.3                            # the z velocity integrator limits the climb
    assert abs(z[-1] - 1.0) < 0.01                  # and removes the error (slowly, ~10 s)


def test_R_to_q_roundtrip():
    rng = np.random.default_rng(0)
    for _ in range(200):
        q = rng.normal(size=4)
        q /= np.linalg.norm(q)
        q2 = R_to_q(q_to_R(q))
        assert np.allclose(q2, q) or np.allclose(q2, -q)


def test_attitude_from_thrust():
    q = attitude_from_thrust(np.array([0.0, 0.0, 1.0]), np.radians(30))
    assert np.allclose(q_to_euler(q), np.radians([0, 0, 30]))
    b3 = np.array([0.3, -0.2, 1.0])
    b3 /= np.linalg.norm(b3)
    q = attitude_from_thrust(b3, 0.7)
    assert np.allclose(q_to_R(q)[:, 2], b3)
    # same convention as euler_to_q: positive pitch tilts thrust towards +x
    assert q_to_R(euler_to_q(0, 0.2, 0))[0, 2] > 0


def test_force_pulse_window():
    p = ForcePulse(1.0, 1.5, (0.0, 2.0, 0.0))
    assert p.force_at(0.99)[1] == 0.0 and p.force_at(1.0)[1] == 2.0 and p.force_at(1.5)[1] == 0.0
    assert not p.torque_at(1.2).any()
