"""Export a run for the three.js viewer: a 50 Hz JSON log and a self-contained HTML page."""

import json
from pathlib import Path

import numpy as np

TEMPLATE = Path(__file__).with_name("viewer_template.html")
# Columns 0..17 are the original format; viewers must keep accepting 18-column logs.
# 18..21 (added in step 4): position setpoint and the waypoint index (-1 = no mission).
COLUMNS = ("t x y z qw qx qy qz f1 f2 f3 f4 roll pitch yaw roll_sp pitch_sp yaw_sp "
           "sp_x sp_y sp_z wp")


def _num(v):
    v = float(v)
    return None if np.isnan(v) else round(v, 4)      # JSON has no NaN: use null


def log_to_viewer_data(log, hz=50):
    """Downsample to ``hz`` and pack rows as [t, x, y, z, qw, qx, qy, qz, f1..f4,
    roll, pitch, yaw, roll_sp, pitch_sp, yaw_sp, sp_x, sp_y, sp_z, wp]
    (angles in degrees, null where a value does not exist)."""
    dt = log["t"][1] - log["t"][0]
    step = max(1, int(round(1 / (hz * dt))))
    rows = []
    for i in range(0, len(log["t"]), step):
        r = [log["t"][i], *log["pos"][i], *log["q"][i], *log["f"][i],
             *np.degrees(log["eul"][i]), *np.degrees(log["eul_sp"][i]),
             *log["pos_sp"][i], log["wp_idx"][i]]
        rows.append([_num(v) for v in r])
    data = {"cols": COLUMNS, "f_max": float(log["f_max"]), "rows": rows}
    if len(log.get("waypoints", ())):
        data["waypoints"] = [[round(float(v), 4) for v in w] for w in log["waypoints"]]
        data["acceptance_radius"] = float(log["acceptance_radius"])
    return data


def write_json(data, fname):
    Path(fname).write_text(json.dumps(data, separators=(",", ":"), allow_nan=False))
    return fname


def _js(value):
    # "</" would end the <script> block early if it ever appeared in a string.
    return json.dumps(value, separators=(",", ":"), ensure_ascii=False,
                      allow_nan=False).replace("</", "<\\/")


def write_viewer(data, fname, events=None):
    """Embed the data (and optional [(t, label)] timeline events) into the viewer page."""
    html = TEMPLATE.read_text(encoding="utf-8")
    html = html.replace("/*DATA*/null", _js(data), 1)
    html = html.replace("/*EVENTS*/null", _js([list(e) for e in events] if events else None), 1)
    Path(fname).write_text(html, encoding="utf-8")
    return fname
