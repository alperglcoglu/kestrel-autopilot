"""MISSION mode: waypoint follower and the square route."""

import json

import numpy as np
import pytest

from kestrel import simulate
from kestrel.fc.gains import GuidanceParams
from kestrel.fc.guidance import MAX_WAYPOINTS, WaypointFollower
from kestrel.scenarios import SCENARIOS
from kestrel.tools import export_viewer, metrics
from kestrel.tools.overrides import RunConfig, apply_overrides

DT = 0.004


def fly_carrot(f, steps, follow=True):
    """Run the follower with a vehicle that sits exactly on the carrot."""
    carrots, idx = [], []
    for _ in range(steps):
        c, v, a = f.update(DT, f.carrot.copy() if follow else np.full(3, 99.0))
        carrots.append(c.copy())
        idx.append(f.index)
    return np.array(carrots), np.array(idx)


def test_carrot_respects_speed_and_acceleration():
    p = GuidanceParams(cruise_speed=1.5, max_accel=2.0)
    f = WaypointFollower(p)
    f.load([(3.0, 0.0, 1.0), (3.0, 3.0, 1.0)])
    f.start(np.array([0.0, 0.0, 1.0]))
    c, idx = fly_carrot(f, 2000)
    v = np.linalg.norm(np.diff(c, axis=0), axis=1) / DT
    assert v.max() <= 1.5 + 1e-9
    acc = np.abs(np.diff(v) / DT)
    acc = np.sort(acc[v[1:] > 0])                         # skip the step that parks the carrot
    # every braking step is exactly a, except one per segment where the remaining distance
    # does not fall on the dt grid and absorbs a fraction of a * dt
    assert acc[-3] <= 2.0 + 1e-6 and acc[-1] <= 3.0
    assert list(dict.fromkeys(idx)) == [0, 1, 2]          # visited in order, then done
    assert f.done and np.allclose(c[-1], (3.0, 3.0, 1.0))


def test_waits_for_the_vehicle():
    f = WaypointFollower(GuidanceParams())
    f.load([(1.0, 0.0, 1.0)])
    f.start(np.zeros(3))
    _, idx = fly_carrot(f, 1000, follow=False)              # vehicle far away
    assert idx.max() == 0 and not f.done


def test_capacity():
    f = WaypointFollower(GuidanceParams())
    with pytest.raises(ValueError):
        f.load(np.zeros((MAX_WAYPOINTS + 1, 3)))


@pytest.fixture(scope="module")
def square():
    sc = SCENARIOS["square_route"]
    log = simulate.run(sc)
    return log, metrics.evaluate(sc, log)


def test_square_route(square):
    _, r = square
    m = r["Square 2 m"]
    assert m.completed and len(m.arrivals) == 4
    assert m.lap_time < 9.0
    assert m.max_cross_track < 0.10
    assert r["Hold at the end"].final_error < 0.01


def test_braking_matters():
    """Without the braking profile the vehicle overshoots the corners badly."""
    sc = SCENARIOS["square_route"]
    no_brake = apply_overrides(RunConfig(), ["guidance.max_accel=100"])
    r = metrics.evaluate(sc, simulate.run(sc, no_brake))["Square 2 m"]
    assert r.max_cross_track > 0.3


def test_viewer_export_with_mission(square):
    log, _ = square
    data = export_viewer.log_to_viewer_data(log)
    assert data["cols"].split()[18:] == ["sp_x", "sp_y", "sp_z", "wp"]
    assert all(len(r) == 22 for r in data["rows"])
    assert data["waypoints"][0] == [2.0, 0.0, 1.5]
    text = json.dumps(data, allow_nan=False)             # must be strict JSON
    assert "NaN" not in text


def test_viewer_export_attitude_mode_uses_null():
    log = simulate.run(SCENARIOS["basic_steps"])
    data = export_viewer.log_to_viewer_data(log)
    assert data["rows"][100][18] is None and data["rows"][100][21] == -1
    assert "waypoints" not in data
    # the first 18 columns keep the original layout, so old viewers / logs still work
    assert data["cols"].split()[:18] == (
        "t x y z qw qx qy qz f1 f2 f3 f4 roll pitch yaw roll_sp pitch_sp yaw_sp".split())
