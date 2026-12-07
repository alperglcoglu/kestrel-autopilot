"""Basic step scenario: take-off to 1 m, then roll, pitch and yaw steps and a torque kick.

    t = 0.5 s        altitude setpoint 0 -> 1 m
    t = 3 .. 4 s     roll  15 deg
    t = 5 .. 6 s     pitch -10 deg
    t >= 7 s         yaw   45 deg
    t = 9 .. 9.1 s   0.15 N m roll torque disturbance (gust / bump)
"""

import numpy as np

from kestrel.fc.interfaces import Setpoint
from kestrel.tools.metrics import step_metrics

DURATION = 11.0

# (time [s], label) markers for the viewer timeline
EVENTS = [
    (0.5, "Take-off to 1 m"), (3.0, "Roll 15°"), (4.0, "Roll 0°"), (5.0, "Pitch −10°"),
    (6.0, "Pitch 0°"), (7.0, "Yaw 45°"), (9.0, "Disturbance (roll torque)"),
]
DISTURBANCE_TIMES = [9.0]


def setpoint(t: float) -> Setpoint:
    altitude = 1.0 if t > 0.5 else 0.0
    roll = np.radians(15) if 3.0 <= t < 4.0 else 0.0
    pitch = np.radians(-10) if 5.0 <= t < 6.0 else 0.0
    yaw = np.radians(45) if t >= 7.0 else 0.0
    return Setpoint(altitude=altitude, attitude=np.array([roll, pitch, yaw]))


def disturbance_torque(t: float) -> np.ndarray:
    return np.array([0.15, 0, 0]) if 9.0 <= t < 9.1 else np.zeros(3)


def step_tests(log) -> dict:
    """Step-response metrics: {name: (rise time to 90 % [s], overshoot [%])}."""
    t, pos, eul, eul_sp = log["t"], log["pos"], log["eul"], log["eul_sp"]
    return {
        "Altitude 1 m": step_metrics(t, pos[:, 2], np.full_like(t, 1.0), 0.5, 3.0),
        "Roll 15°": step_metrics(t, eul[:, 0], eul_sp[:, 0], 3.0, 4.0),
        "Pitch −10°": step_metrics(t, -eul[:, 1], -eul_sp[:, 1], 5.0, 6.0),
        "Yaw 45°": step_metrics(t, eul[:, 2], eul_sp[:, 2], 7.0, 11.0),
    }
