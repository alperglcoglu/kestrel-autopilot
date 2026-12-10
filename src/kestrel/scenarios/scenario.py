"""A scenario = setpoint profile + disturbances + duration + the checks to report.

The setpoint profile is piecewise constant: each ``SetpointChange`` sets some
fields at time ``t`` and they hold until changed again. Fields left as ``None``
keep their previous value.
"""

from dataclasses import dataclass, field

import numpy as np

from kestrel.fc.interfaces import Setpoint


@dataclass(frozen=True)
class SetpointChange:
    t: float
    altitude: float | None = None           # m
    roll_deg: float | None = None
    pitch_deg: float | None = None
    yaw_deg: float | None = None
    label: str = ""                         # timeline label; generated when empty

    def describe(self) -> str:
        if self.label:
            return self.label
        parts = [f"Altitude {self.altitude:g} m"] if self.altitude is not None else []
        for name, v in (("Roll", self.roll_deg), ("Pitch", self.pitch_deg),
                        ("Yaw", self.yaw_deg)):
            if v is not None:
                parts.append(f"{name} {v:g}°".replace("-", "−"))
        return ", ".join(parts)


@dataclass(frozen=True)
class StepCheck:
    """Step-response metrics for one signal over [t0, t1).

    signal: "altitude", "roll", "pitch" or "yaw". The step goes from the setpoint
    just before t0 to the setpoint at t0.
    """

    name: str
    signal: str
    t0: float
    t1: float


@dataclass(frozen=True)
class Scenario:
    name: str
    description: str
    duration: float                         # s
    profile: tuple[SetpointChange, ...]
    disturbances: tuple = ()
    checks: tuple[StepCheck, ...] = ()
    initial: Setpoint = field(default_factory=Setpoint)

    def __post_init__(self):
        times = [c.t for c in self.profile]
        if times != sorted(times):
            raise ValueError(f"{self.name}: setpoint changes must be sorted by time")

    def setpoint(self, t: float) -> Setpoint:
        alt = self.initial.altitude
        att = np.degrees(self.initial.attitude)
        roll, pitch, yaw = att[0], att[1], att[2]
        for c in self.profile:              # profile is sorted by t
            if t < c.t:
                break
            alt = c.altitude if c.altitude is not None else alt
            roll = c.roll_deg if c.roll_deg is not None else roll
            pitch = c.pitch_deg if c.pitch_deg is not None else pitch
            yaw = c.yaw_deg if c.yaw_deg is not None else yaw
        return Setpoint(altitude=alt, attitude=np.radians([roll, pitch, yaw]))

    def events(self):
        """[(t, label)] for the viewer timeline: setpoint changes and disturbances."""
        ev = [(c.t, c.describe()) for c in self.profile]
        ev += [(d.t_start, d.label) for d in self.disturbances]
        return sorted(ev)

    def disturbance_times(self):
        return [d.t_start for d in self.disturbances]
