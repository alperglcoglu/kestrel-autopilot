"""Lab 1 (altitude only): the world, the grader and the reference solution."""

import numpy as np
import pytest

from kestrel.lab import altitude as A
from kestrel.lab.reference import RefAltitudeController
from kestrel.student.altitude import AltitudeController

KNOWN = dict(mass=1.0, g=A.G, max_thrust=24.0)


class Constant:
    def __init__(self, thrust):
        self.thrust = thrust

    def update(self, dt, target, alt, vel):
        return self.thrust


def test_world_hovers_at_weight_and_rests_on_the_ground():
    w = A.AltitudeWorld(z=1.0, thrust=A.G)
    for _ in range(2000):
        w.step(A.DT_PHYS, A.G)
    assert abs(w.z - 1.0) < 1e-9
    w = A.AltitudeWorld()
    for _ in range(1000):
        w.step(A.DT_PHYS, 5.0)                       # less than the weight: stays down
    assert w.z == 0.0 and w.vz == 0.0


def test_reference_passes_every_check_with_and_without_noise():
    for noise in (False, True):
        checks = A.grade(A.run(RefAltitudeController(**KNOWN), noise=noise))
        assert all(c.passed for c in checks), A.format_grade(checks)


def test_grader_fails_a_vehicle_that_does_not_fly():
    checks = A.grade(A.run(Constant(0.0)))
    assert not any(c.passed for c in checks)


def test_a_plain_pid_hits_the_windup_wall():
    """The lab is built so that one PID on the altitude error is not enough."""
    class Pid:
        def __init__(self):
            self.i = 0.0

        def update(self, dt, target, alt, vel):
            e = target - alt
            self.i = min(max(self.i + e * dt, -0.67), 0.67)
            return 9.81 + 12 * e + 6 * self.i - 7 * vel
    checks = {c.name: c.passed for c in A.grade(A.run(Pid()))}
    assert not checks["0 m -> 1 m: overshoot < 10 %"]
    assert checks["back to 1 m after the payload (< 2 cm)"]


def test_student_template_runs():
    A.run(AltitudeController(**KNOWN))               # whatever it returns, it must not crash


def test_bad_output_is_reported():
    with pytest.raises(ValueError, match="update"):
        A.run(Constant(float("nan")))
    assert np.isfinite(A.run(Constant(1e9))["z"]).all()   # clamped to the motors' limit


# --- lab 2: the test stand

def test_stand_physics_signs_and_balance():
    from kestrel.lab import stand as S
    w = S.StandWorld()
    for _ in range(2000):
        w.step(S.DT_PHYS, 5.0, 5.0)                   # equal sides: no torque
    assert w.phi == 0.0
    w = S.StandWorld()
    for _ in range(400):
        w.step(S.DT_PHYS, 5.5, 4.5)                   # left stronger: left side up
    assert w.phi > 0 and w.p > 0


def test_stand_reference_passes_every_check_with_and_without_noise():
    from kestrel.lab import stand as S
    from kestrel.lab.reference import RefStandController
    for noise in (False, True):
        checks = S.grade(S.run(RefStandController(**S.known()), noise=noise))
        assert all(c.passed for c in checks), S.format_grade(checks)


def test_stand_template_runs_and_fails():
    from kestrel.lab import stand as S
    from kestrel.student.stand import StandController
    checks = S.grade(S.run(StandController(**S.known())))
    assert sum(c.passed for c in checks) <= 1         # at most "total thrust stays at hover"


def test_stand_total_thrust_rule_catches_a_lopsided_mixer():
    from kestrel.lab import stand as S

    class OneSided:                                   # only ever pushes one side
        def update(self, dt, target, angle, rate):
            tau = 0.011 * (400 * (target - angle) - 40 * rate)
            d = tau / (2 * 0.159)
            return max(d, 0.0), max(-d, 0.0)
    checks = {c.name: c.passed for c in S.grade(S.run(OneSided()))}
    assert not checks["total thrust stays at hover (mean error < 0.5 N)"]


def test_stand_bad_output_is_reported():
    from kestrel.lab import stand as S
    with pytest.raises(ValueError, match="two numbers"):
        S.run(Constant(3.0))
