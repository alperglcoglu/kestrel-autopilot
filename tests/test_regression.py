"""Regression test: the basic step scenario must keep its reference step-response metrics.

The reference values were measured on the original single-file prototype
(quad_sim.py). Any refactor must reproduce them within +-2 %.
"""

import numpy as np
import pytest

import quad_sim

# name: (rise time to 90 % [s], overshoot [%])
REFERENCE = {
    "altitude_1m": (1.204, 18.9),
    "roll_15deg": (0.261, 3.8),
    "pitch_-10deg": (0.261, 3.8),
    "yaw_45deg": (0.664, 1.2),
}
REL_TOL = 0.02


@pytest.fixture(scope="module")
def metrics():
    log = quad_sim.run()
    t, pos, eul, eul_sp = log["t"], log["pos"], log["eul"], log["eul_sp"]
    sm = quad_sim.step_metrics
    return {
        "altitude_1m": sm(t, pos[:, 2], np.full_like(t, 1.0), 0.5, 3.0),
        "roll_15deg": sm(t, eul[:, 0], eul_sp[:, 0], 3.0, 4.0),
        "pitch_-10deg": sm(t, -eul[:, 1], -eul_sp[:, 1], 5.0, 6.0),
        "yaw_45deg": sm(t, eul[:, 2], eul_sp[:, 2], 7.0, 11.0),
    }


@pytest.mark.parametrize("name", REFERENCE)
def test_step_metrics_match_reference(metrics, name):
    rise, overshoot = metrics[name]
    ref_rise, ref_overshoot = REFERENCE[name]
    assert rise == pytest.approx(ref_rise, rel=REL_TOL)
    assert overshoot == pytest.approx(ref_overshoot, rel=REL_TOL)
