"""Regression test: the basic step scenario must keep its reference step-response metrics.

The reference values were measured on the original single-file prototype before
the refactor into kestrel.sim / kestrel.fc. Changes must reproduce them within +-2 %.
"""

import pytest

from kestrel import simulate
from kestrel.scenarios import basic_steps

# name: (rise time to 90 % [s], overshoot [%])
REFERENCE = {
    "Altitude 1 m": (1.204, 18.9),
    "Roll 15°": (0.261, 3.8),
    "Pitch −10°": (0.261, 3.8),
    "Yaw 45°": (0.664, 1.2),
}
REL_TOL = 0.02


@pytest.fixture(scope="module")
def metrics():
    return basic_steps.step_tests(simulate.run(basic_steps))


def test_all_reference_tests_reported(metrics):
    assert set(metrics) == set(REFERENCE)


@pytest.mark.parametrize("name", REFERENCE)
def test_step_metrics_match_reference(metrics, name):
    rise, overshoot = metrics[name]
    ref_rise, ref_overshoot = REFERENCE[name]
    assert rise == pytest.approx(ref_rise, rel=REL_TOL)
    assert overshoot == pytest.approx(ref_overshoot, rel=REL_TOL)
