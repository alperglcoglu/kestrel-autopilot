"""The viewer log keeps its column layout and the HTML gets the data embedded."""

import json

from kestrel import simulate
from kestrel.scenarios import SCENARIOS
from kestrel.tools import export_viewer


def test_viewer_export(tmp_path):
    scenario = SCENARIOS["basic_steps"]
    log = simulate.run(scenario)
    data = export_viewer.log_to_viewer_data(log)
    assert data["cols"].split()[:4] == ["t", "x", "y", "z"]
    assert all(len(r) == 18 for r in data["rows"])
    assert data["rows"][1][0] - data["rows"][0][0] == 0.02          # 50 Hz
    assert data["f_max"] == 6.0

    html = export_viewer.write_viewer(data, tmp_path / "viewer.html",
                                      events=scenario.events()).read_text(encoding="utf-8")
    assert "/*DATA*/null" not in html and "/*EVENTS*/null" not in html
    embedded = html.split("const DEFAULT = ", 1)[1].split(";\n", 1)[0]
    assert json.loads(embedded)["rows"][0] == data["rows"][0]
