"""Scenario profile semantics and gain overrides."""

import numpy as np
import pytest

from kestrel import simulate
from kestrel.scenarios import SCENARIOS, Scenario, SetpointChange
from kestrel.sim.environment import TorquePulse
from kestrel.tools.overrides import RunConfig, apply_overrides


def test_setpoints_hold_until_changed():
    sc = Scenario("t", "", 3.0, profile=(SetpointChange(1.0, altitude=2.0, roll_deg=10),
                                         SetpointChange(2.0, roll_deg=0)))
    assert sc.setpoint(0.999).altitude == 0.0
    sp = sc.setpoint(1.0)                                          # change applies at t >= t0
    assert sp.altitude == 2.0 and np.degrees(sp.attitude[0]) == pytest.approx(10)
    sp = sc.setpoint(2.5)
    assert sp.altitude == 2.0 and sp.attitude[0] == 0.0           # altitude kept, roll reset


def test_unsorted_profile_rejected():
    with pytest.raises(ValueError):
        Scenario("t", "", 1.0, profile=(SetpointChange(1.0), SetpointChange(0.5)))


def test_events_include_disturbances():
    events = SCENARIOS["basic_steps"].events()
    assert events[0] == (0.5, "Take-off to 1 m")
    assert (9.0, "Disturbance (roll torque)") in events


def test_torque_pulse_window():
    p = TorquePulse(1.0, 1.1, (0.2, 0.0, 0.0))
    assert p.torque_at(0.999)[0] == 0.0
    assert p.torque_at(1.0)[0] == 0.2
    assert p.torque_at(1.1)[0] == 0.0


def test_overrides():
    cfg = apply_overrides(RunConfig(), ["rate.kp=20,21,9", "altitude.kd=2.5", "attitude.kp=7",
                                        "fc.mass=1.2", "fc.outer_div=20", "vehicle.mass=1.3"])
    assert cfg.gains.rate.kp == (20.0, 21.0, 9.0)
    assert cfg.gains.altitude.kd == 2.5
    assert cfg.gains.attitude.kp == (7.0, 7.0, 7.0)               # one value -> all axes
    assert (cfg.fc_mass, cfg.fc_outer_div, cfg.vehicle.mass) == (1.2, 20, 1.3)
    assert RunConfig().gains.rate.kp == (18.0, 18.0, 8.0)         # default untouched


@pytest.mark.parametrize("bad", ["rate.kx=1", "rate.kp=1,2", "altitude.kp=1,2", "rate.kp",
                                 "fc.outer_div=2.5", "fc.outer_div=0", "vehicle.inertia=1"])
def test_bad_overrides_rejected(bad):
    with pytest.raises(ValueError):
        apply_overrides(RunConfig(), [bad])


def test_gains_change_the_flight():
    sc = Scenario("short", "", 1.0, profile=(SetpointChange(0.0, altitude=1.0),))
    z_default = simulate.run(sc)["pos"][-1, 2]
    z_soft = simulate.run(sc, apply_overrides(RunConfig(), ["altitude.kp=1"]))["pos"][-1, 2]
    assert z_soft < z_default
