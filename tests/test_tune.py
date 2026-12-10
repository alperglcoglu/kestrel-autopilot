"""The tuning window, driven headless: move sliders programmatically and re-run."""

import matplotlib

matplotlib.use("Agg")

import numpy as np  # noqa: E402
import pytest  # noqa: E402
from matplotlib.figure import Figure  # noqa: E402

from kestrel.scenarios import Scenario, SetpointChange  # noqa: E402
from kestrel.scenarios.scenario import StepCheck  # noqa: E402
from kestrel.tools.overrides import RunConfig, all_keys  # noqa: E402
from kestrel.tools.tune import KNOBS, Tuner, set_args  # noqa: E402

SHORT = Scenario("short", "", 2.0,
                 profile=(SetpointChange(0.2, altitude=1.0), SetpointChange(1.0, roll_deg=10)),
                 checks=(StepCheck("Altitude", "altitude", 0.2, 1.0),
                         StepCheck("Roll", "roll", 1.0, 2.0)))


def test_knob_roundtrip():
    cfg = RunConfig()
    for k in KNOBS:
        assert all_keys(k.set(cfg, k.get(cfg))) == all_keys(cfg)   # sliders start at defaults


def test_rp_knob_keeps_yaw():
    knob = next(k for k in KNOBS if k.key == "rate.kp" and k.axes == (0, 1))
    assert knob.set(RunConfig(), 25).gains.rate.kp == (25.0, 25.0, 8.0)


def test_set_args():
    assert set_args(RunConfig()) == []
    cfg = next(k for k in KNOBS if k.key == "fc.outer_div").set(RunConfig(), 10.2)
    assert set_args(cfg) == ["fc.outer_div=10"]


def test_slider_change_reruns():
    tuner = Tuner(SHORT, Figure())
    z_before = tuner.l_z.get_ydata().copy()
    alt_kp = KNOBS.index(next(k for k in KNOBS if k.key == "altitude.kp"))
    tuner.sliders[alt_kp].set_val(1.0)
    tuner.rerun()                                       # the debounce timer does this in the GUI
    assert tuner.cfg.gains.altitude.kp == pytest.approx(1.0)
    assert not np.allclose(tuner.l_z.get_ydata(), z_before)
    assert "altitude.kp=1" in tuner.status.get_text()
    tuner._reset(None)
    tuner.rerun()
    assert np.allclose(tuner.l_z.get_ydata(), z_before)


def test_tuner_with_mission():
    from kestrel.scenarios import SCENARIOS
    tuner = Tuner(SCENARIOS["square_route"], Figure())
    assert "lap s" in tuner.metrics_text.get_text()
