"""Live mode: the simulation driven by sticks, and the local HTTP server around it."""

import http.client
import json

import numpy as np
import pytest

from kestrel.app import AppServer
from kestrel.live import KNOBS, LiveSim
from kestrel.tools.export_viewer import COLUMNS
from kestrel.tools.overrides import RunConfig


def test_takes_off_and_holds():
    sim = LiveSim()
    sim.step(5000)
    np.testing.assert_allclose(sim.quad.pos, (0, 0, 1.0), atol=0.02)


def test_stick_flight_stops_cleanly_on_release():
    sim = LiveSim()
    sim.step(4000)
    sim.set_sticks(pitch=1)
    sim.step(2000)
    assert sim.quad.vel[0] > 2.3
    sim.set_sticks()
    xs = []
    for _ in range(5000):
        sim.step()
        xs.append(sim.quad.pos[0])
    stop = sim.fc.manual.sp.position[0]
    assert max(xs) - stop < 0.10           # 5 cm today; was 26 cm without acceleration ff
    assert abs(xs[-1] - stop) < 0.02


def test_inputs_are_sanitised():
    sim = LiveSim()
    sim.set_sticks(roll=5, pitch=float("nan"), yaw=-3, throttle="0.5")
    assert (sim.sticks.roll, sim.sticks.pitch, sim.sticks.yaw, sim.sticks.throttle) == \
        (1.0, 0.0, -1.0, 0.5)
    with pytest.raises(ValueError):
        sim.set_mode("acro")
    with pytest.raises(ValueError):
        sim.disturb("earthquake")
    with pytest.raises(ValueError):
        sim.set_knob(len(KNOBS), 1.0)


def test_knob_reaches_the_flight_controller_and_is_clamped():
    sim = LiveSim()
    i = next(n for n, k in enumerate(KNOBS) if k.key == "rate.kp" and k.axes == (0, 1))
    assert sim.set_knob(i, 25.0) == 25.0
    np.testing.assert_allclose(sim.fc.rate_ctrl.pid.kp[:2], 25.0)
    assert sim.set_knob(i, 1e6) == KNOBS[i].vmax
    sim.reset()                                    # a restart keeps the tuning
    np.testing.assert_allclose(sim.fc.rate_ctrl.pid.kp[:2], KNOBS[i].vmax)


def test_frames_match_the_viewer_format():
    sim = LiveSim()
    sim.set_mode("angle")
    sim.step(100)
    row = sim.frame()
    assert len(row) == len(COLUMNS.split())
    assert row[18] is None and row[19] is None     # no x/y setpoint in angle mode
    json.dumps(row, allow_nan=False)


@pytest.fixture
def server(tmp_path):
    s = AppServer(port=0, out=tmp_path)            # any free port
    s.start()
    yield s
    s.shutdown()


def request(server, method, path, body=None, headers=None):
    c = http.client.HTTPConnection("127.0.0.1", server.port, timeout=5)
    h = {"Host": f"127.0.0.1:{server.port}"}
    if body is not None:
        h["Content-Type"] = "application/json"
    h.update(headers or {})
    c.request(method, path, json.dumps(body) if body is not None else None, h)
    r = c.getresponse()
    return r.status, r.read()


def test_server_page_and_controls(server):
    status, page = request(server, "GET", "/live")
    assert status == 200 and b'"stream":"/live/stream"' in page
    assert request(server, "POST", "/live/input", {"pitch": 0.5})[0] == 200
    assert request(server, "POST", "/live/mode", {"mode": "angle"})[0] == 200
    assert request(server, "POST", "/live/mode", {"mode": "acro"})[0] == 400
    status, body = request(server, "POST", "/live/knob", {"index": 0, "value": 1.0})
    assert status == 200 and json.loads(body)["value"] == 1.0
    assert request(server, "POST", "/live/disturb", {"kind": "gust"})[0] == 200
    assert request(server, "POST", "/live/sensors", {"model": "realistic"})[0] == 200
    assert request(server, "POST", "/live/sensors", {"model": "perfect"})[0] == 400
    assert request(server, "POST", "/live/reset", {})[0] == 200
    assert request(server, "POST", "/live/nowhere", {})[0] == 404


def test_server_refuses_other_sites(server):
    # another host name (DNS rebinding) and a non-JSON form post (cross-site request)
    assert request(server, "GET", "/", headers={"Host": "evil.example:80"})[0] == 403
    status, _ = request(server, "POST", "/live/input", headers={"Content-Type": "text/plain"})
    assert status == 415


def test_stream_sends_hello_then_rows(server):
    c = http.client.HTTPConnection("127.0.0.1", server.port, timeout=5)
    c.request("GET", "/live/stream", headers={"Host": f"127.0.0.1:{server.port}"})
    r = c.getresponse()
    assert r.status == 200 and r.getheader("Content-Type") == "text/event-stream"
    events = []
    while len(events) < 3:
        line = r.fp.readline().decode().strip()
        if line.startswith("event:"):
            events.append(line.split(":", 1)[1].strip())
        elif line.startswith("data:") and events[-1] == "row":
            assert len(json.loads(line[5:])) == 22
    assert events[0] == "hello" and events[1:] == ["row", "row"]
    c.close()


def test_sensor_switch_restarts_with_noisy_sensors():
    sim = LiveSim()
    sim.step(500)
    sim.set_sensors("realistic")
    assert sim.t == 0 and sim.cfg.sensors.model == "realistic"
    sim.step(2000)
    assert sim.info()["sensors"] == "realistic"
    assert abs(sim.sensors.read(sim.quad, sim.t).baro_alt - sim.quad.pos[2]) > 0
    with pytest.raises(ValueError):
        sim.set_sensors("perfect")


def test_live_flies_on_the_ekf_with_realistic_sensors():
    from kestrel.tools.overrides import apply_overrides
    sim = LiveSim(apply_overrides(RunConfig(), ["sensors.model=realistic", "fc.estimator=ekf"]))
    sim.step(6000)
    assert abs(sim.quad.pos[2] - 1.0) < 0.2 and np.hypot(*sim.quad.pos[:2]) < 0.3
