"""Parameter changes applied in flight with --at."""

import numpy as np
import pytest

from kestrel import simulate
from kestrel.scenarios import SCENARIOS, Scenario, SetpointChange
from kestrel.tools.overrides import RunConfig, apply_overrides, parse_change

# Long enough for the slow altitude integrator to remove a 20 % mass error (~12 s).
HOVER = Scenario("hover", "", 20.0, profile=(SetpointChange(0.0, altitude=1.0),))


def test_parse_change():
    c = parse_change("4.5:rate.kd=0")
    assert (c.t, c.key, c.value) == (4.5, "rate.kd", (0.0, 0.0, 0.0))
    assert c.label == "rate.kd=0,0,0"
    for bad in ["rate.kd=0", "x:rate.kd=0", "1:nope=1"]:
        with pytest.raises(ValueError):
            parse_change(bad)


def test_change_at_t_equals_change_from_start_before_t():
    """Nothing happens before the change time: the run matches the default until then."""
    sc = SCENARIOS["basic_steps"]
    base = simulate.run(sc)
    changed = simulate.run(sc, changes=(parse_change("4.5:rate.kd=0"),))
    before = base["t"] < 4.5
    assert np.array_equal(base["eul"][before], changed["eul"][before])
    assert not np.allclose(base["eul"][~before], changed["eul"][~before])


def test_change_at_zero_equals_set():
    sc = SCENARIOS["basic_steps"]
    a = simulate.run(sc, apply_overrides(RunConfig(), ["rate.kd=0"]))
    b = simulate.run(sc, changes=(parse_change("0:rate.kd=0"),))
    assert np.array_equal(a["eul"], b["eul"])


def test_payload_drop_climbs_then_integrator_recovers():
    """True mass drops in flight and the FC is not told: altitude jumps, the I term recovers."""
    log = simulate.run(HOVER, changes=(parse_change("3:vehicle.mass=0.8"),))
    z, t = log["pos"][:, 2], log["t"]
    assert z[(t > 3) & (t < 6)].max() > 1.3
    assert abs(z[-1] - 1.0) < 0.02


def test_fc_mass_mismatch_is_removed_by_integrator():
    log = simulate.run(HOVER, apply_overrides(RunConfig(), ["fc.mass=1.2"]))
    z, t = log["pos"][:, 2], log["t"]
    base = simulate.run(HOVER)["pos"][:, 2]
    assert z[(t > 0.5) & (t < 3)].max() > base[(t > 0.5) & (t < 3)].max()  # more overshoot
    assert abs(z[-1] - 1.0) < 0.02                                         # but no offset
