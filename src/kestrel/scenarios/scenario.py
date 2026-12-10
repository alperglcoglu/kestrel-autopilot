"""A scenario = setpoint profile + disturbances + duration + the checks to report.

The setpoint profile is piecewise constant: each ``SetpointChange`` sets some
fields at time ``t`` and they hold until changed again. Fields left as ``None``
keep their previous value.
"""

from dataclasses import dataclass, field

import numpy as np

from kestrel.fc.interfaces import Mode, Setpoint


@dataclass(frozen=True)
class SetpointChange:
    t: float
    mode: Mode | None = None                # ATTITUDE or POSITION
    x: float | None = None                  # m, POSITION mode
    y: float | None = None                  # m, POSITION mode
    altitude: float | None = None           # m (z), both modes
    roll_deg: float | None = None
    pitch_deg: float | None = None
    yaw_deg: float | None = None
    label: str = ""                         # timeline label; generated when empty

    def describe(self) -> str:
        if self.label:
            return self.label
        parts = [f"{Mode(self.mode).name.lower()} mode"] if self.mode is not None else []
        for name, v in (("x", self.x), ("y", self.y)):
            if v is not None:
                parts.append(f"{name} {v:g} m".replace("-", "−"))
        if self.altitude is not None:
            parts.append(f"Altitude {self.altitude:g} m")
        for name, v in (("Roll", self.roll_deg), ("Pitch", self.pitch_deg),
                        ("Yaw", self.yaw_deg)):
            if v is not None:
                parts.append(f"{name} {v:g}°".replace("-", "−"))
        return ", ".join(parts)


@dataclass(frozen=True)
class StepCheck:
    """Step-response metrics for one signal over [t0, t1).

    signal: "x", "y", "altitude", "roll", "pitch" or "yaw". The step goes from the
    setpoint just before t0 to the setpoint at t0.
    """

    name: str
    signal: str
    t0: float
    t1: float


@dataclass(frozen=True)
class HoldCheck:
    """How well the position setpoint is held over [t0, t1) (POSITION mode)."""

    name: str
    t0: float
    t1: float


@dataclass(frozen=True)
class MissionCheck:
    """Waypoint mission: lap time, arrival times and cross-track error from the route."""

    name: str


@dataclass(frozen=True)
class Scenario:
    name: str
    description: str
    duration: float                         # s
    profile: tuple[SetpointChange, ...]
    disturbances: tuple = ()
    checks: tuple[StepCheck, ...] = ()
    initial: Setpoint = field(default_factory=Setpoint)
    mission: tuple[tuple[float, float, float], ...] = ()     # waypoints uploaded to the FC

    def __post_init__(self):
        times = [c.t for c in self.profile]
        if times != sorted(times):
            raise ValueError(f"{self.name}: setpoint changes must be sorted by time")

    def setpoint(self, t: float) -> Setpoint:
        mode = self.initial.mode
        x, y, alt = self.initial.position
        att = np.degrees(self.initial.attitude)
        roll, pitch, yaw = att[0], att[1], att[2]
        for c in self.profile:              # profile is sorted by t
            if t < c.t:
                break
            mode = c.mode if c.mode is not None else mode
            x = c.x if c.x is not None else x
            y = c.y if c.y is not None else y
            alt = c.altitude if c.altitude is not None else alt
            roll = c.roll_deg if c.roll_deg is not None else roll
            pitch = c.pitch_deg if c.pitch_deg is not None else pitch
            yaw = c.yaw_deg if c.yaw_deg is not None else yaw
        return Setpoint(mode=mode, position=np.array([x, y, alt]),
                        attitude=np.radians([roll, pitch, yaw]))

    @property
    def uses_position_mode(self) -> bool:
        modes = {self.initial.mode} | {c.mode for c in self.profile}
        return bool(modes & {Mode.POSITION, Mode.MISSION})

    def events(self):
        """[(t, label)] for the viewer timeline: setpoint changes and disturbances."""
        ev = [(c.t, c.describe()) for c in self.profile]
        ev += [(d.t_start, d.label) for d in self.disturbances]
        return sorted(ev)

    def disturbance_times(self):
        return [d.t_start for d in self.disturbances]
