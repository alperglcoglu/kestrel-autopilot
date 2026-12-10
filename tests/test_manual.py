"""Pilot sticks -> setpoint: signs, deadband, leash and take-off."""

import numpy as np
import pytest

from kestrel.fc.estimator import StateEstimate
from kestrel.fc.interfaces import Mode
from kestrel.fc.manual import ManualControl, ManualMode, ManualParams, Sticks
from kestrel.rotations import euler_to_q

DT = 0.001


def hovering(x=0.0, y=0.0, z=1.0, yaw=0.0):
    est = StateEstimate()
    est.position[:] = (x, y, z)
    est.attitude[:] = euler_to_q(0.0, 0.0, yaw)
    return est


def fly(mc, sticks, mode, est, seconds):
    sp = None
    for _ in range(int(round(seconds / DT))):
        sp = mc.update(DT, sticks, mode, est)
    return sp


def test_centred_sticks_hold_where_the_vehicle_is():
    mc = ManualControl(ManualParams())
    sp = fly(mc, Sticks(roll=0.03, pitch=-0.04), ManualMode.POSITION, hovering(2, 3, 1.5), 1.0)
    assert sp.mode == Mode.POSITION
    np.testing.assert_allclose(sp.position, (2, 3, 1.5))      # inside the deadband
    np.testing.assert_allclose(sp.velocity, 0)


def test_takes_off_when_started_on_the_ground():
    mc = ManualControl(ManualParams(takeoff_altitude=1.2))
    sp = mc.update(DT, Sticks(), ManualMode.POSITION, hovering(z=0.0))
    assert sp.position[2] == pytest.approx(1.2)


def test_angle_mode_signs():
    mc = ManualControl(ManualParams(max_tilt_deg=30))
    sp = mc.update(DT, Sticks(roll=1, pitch=1), ManualMode.ANGLE, hovering())
    assert sp.mode == Mode.ATTITUDE
    # right stick -> positive roll (thrust tilts to -y, the right); forward -> positive pitch
    np.testing.assert_allclose(np.degrees(sp.attitude[:2]), (30, 30))


def test_yaw_stick_right_turns_clockwise():
    mc = ManualControl(ManualParams(max_yaw_rate_dps=120))
    sp = fly(mc, Sticks(yaw=1), ManualMode.POSITION, hovering(), 0.5)
    assert np.degrees(sp.attitude[2]) == pytest.approx(-60, abs=0.2)


@pytest.mark.parametrize("yaw_deg, sticks, direction", [
    (0, Sticks(pitch=1), (1, 0)),       # forward = +x when facing +x
    (0, Sticks(roll=1), (0, -1)),       # right = -y (y points left)
    (90, Sticks(pitch=1), (0, 1)),      # facing +y, forward = +y
])
def test_position_mode_moves_in_the_heading_frame(yaw_deg, sticks, direction):
    mc = ManualControl(ManualParams(leash=100))
    est = hovering(yaw=np.radians(yaw_deg))
    sp = fly(mc, sticks, ManualMode.POSITION, est, 0.5)
    d = sp.position[:2] / np.linalg.norm(sp.position[:2])
    np.testing.assert_allclose(d, direction, atol=1e-6)
    np.testing.assert_allclose(sp.velocity[:2] / np.linalg.norm(sp.velocity[:2]), direction,
                               atol=1e-6)


def test_speed_ramps_with_limited_acceleration():
    p = ManualParams(max_speed_xy=2.5, max_accel_xy=3.0, leash=100)
    mc = ManualControl(p)
    est = hovering()
    sp = fly(mc, Sticks(pitch=1), ManualMode.POSITION, est, 0.5)
    assert sp.velocity[0] == pytest.approx(1.5, rel=0.01)     # 3 m/s^2 * 0.5 s
    assert sp.acceleration[0] == pytest.approx(3.0)
    sp = fly(mc, Sticks(pitch=1), ManualMode.POSITION, est, 1.0)
    assert sp.velocity[0] == pytest.approx(2.5)
    assert sp.acceleration[0] == pytest.approx(0.0)


def test_leash_keeps_the_setpoint_near_a_vehicle_that_does_not_follow():
    mc = ManualControl(ManualParams(leash=1.0))
    est = hovering()                                           # never moves
    sp = fly(mc, Sticks(pitch=1, throttle=1), ManualMode.POSITION, est, 5.0)
    assert sp.position[0] == pytest.approx(1.0)
    assert sp.position[2] == pytest.approx(2.0)
    assert sp.velocity[0] == pytest.approx(0.0)                # held by the leash: no feed-forward


def test_mode_change_restarts_from_the_vehicle():
    mc = ManualControl(ManualParams(leash=100))
    fly(mc, Sticks(pitch=1), ManualMode.POSITION, hovering(), 1.0)
    sp = mc.update(DT, Sticks(), ManualMode.ANGLE, hovering(x=0.4, z=1.3))
    assert sp.mode == Mode.ATTITUDE and sp.position[2] == pytest.approx(1.3)
    sp = mc.update(DT, Sticks(), ManualMode.POSITION, hovering(x=0.7, z=1.3))
    np.testing.assert_allclose(sp.position, (0.7, 0, 1.3))
