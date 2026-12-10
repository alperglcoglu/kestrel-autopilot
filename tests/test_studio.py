"""The studio: every parameter is editable from the browser, and runs give back their files."""

import http.client
import json

import pytest

from kestrel.app import PRESETS, AppServer, param_schema
from kestrel.scenarios import SCENARIOS
from kestrel.tools.overrides import RunConfig, all_keys, apply_overrides, parse_change
from kestrel.tools.param_help import GROUPS, HELP


def test_every_parameter_is_described_and_offered():
    keys = set(all_keys())
    assert set(HELP) == keys
    assert all(len(text) > 10 for text in HELP.values())
    schema = param_schema()
    assert {p["key"] for p in schema} == keys
    assert {p["group"] for p in schema} <= set(GROUPS)
    # the studio sends defaults back as text: each one must parse as its own value
    apply_overrides(RunConfig(), [f"{p['key']}={p['default'].replace(' ', '')}" for p in schema])


def test_presets_are_valid():
    for p in PRESETS:
        assert p["kind"] in ("run", "compare", "estimators") and p["scenario"] in SCENARIOS
        cfg = apply_overrides(RunConfig(), [f"{k}={v}" for k, v in p["set"].items()])
        for c in p["at"]:
            parse_change(f"{c['t']}:{c['key']}={c['value']}", cfg)


@pytest.fixture
def server(tmp_path):
    s = AppServer(port=0, out=tmp_path)
    s.start()
    yield s
    s.shutdown()


def request(server, method, path, body=None):
    c = http.client.HTTPConnection("127.0.0.1", server.port, timeout=60)
    h = {"Host": f"127.0.0.1:{server.port}"}
    if body is not None:
        h["Content-Type"] = "application/json"
    c.request(method, path, json.dumps(body) if body is not None else None, h)
    r = c.getresponse()
    return r.status, r.read()


def test_studio_page_and_state(server):
    status, page = request(server, "GET", "/")
    assert status == 200 and b"Kestrel studio" in page
    status, body = request(server, "GET", "/api/state")
    state = json.loads(body)
    assert status == 200 and len(state["params"]) == len(all_keys())
    assert {s["name"] for s in state["scenarios"]} == set(SCENARIOS)


def test_run_returns_report_and_fetchable_files(server):
    status, body = request(server, "POST", "/api/run", {
        "kind": "run", "scenario": "hover_hold", "set": {"rate.kd": "0.1, 0.1, 0"},
        "at": [{"t": 3, "key": "vehicle.mass", "value": "1.2"}]})
    res = json.loads(body)
    assert status == 200 and res["ok"] and "|" in res["report"]
    assert res["command"].startswith("uv run kestrel run --scenario hover_hold")
    assert "--set rate.kd=0.1,0.1,0" in res["command"]
    assert "--at 3:vehicle.mass=1.2" in res["command"]
    types = {f["type"] for f in res["files"]}
    assert {"png", "html", "json"} <= types
    for f in res["files"]:
        assert request(server, "GET", f["url"])[0] == 200


def test_bad_input_is_a_readable_400(server):
    status, body = request(server, "POST", "/api/run",
                           {"kind": "run", "scenario": "hover_hold", "set": {"rate.kq": "1"}})
    assert status == 400 and "rate.kq" in json.loads(body)["error"]
    assert request(server, "POST", "/api/run", {"kind": "run", "scenario": "moon"})[0] == 400
    assert request(server, "POST", "/api/run", {"kind": "compare", "scenario": "hover_hold"})[0] \
        == 400                                     # compare with nothing changed


def test_files_stay_inside_the_studio_folder(server):
    for path in ("/files/../pyproject.toml", "/files/%2e%2e/pyproject.toml",
                 "/files//etc/passwd", "/files/nothing.png"):
        assert request(server, "GET", path)[0] == 404


def test_live_start_takes_the_studio_settings(server):
    status, _ = request(server, "POST", "/live/start",
                        {"set": {"sensors.model": "realistic", "rate.kp": "20"}})
    assert status == 200
    assert server.sim.cfg.sensors.model == "realistic"
    assert server.sim.fc.rate_ctrl.pid.kp[0] == 20
