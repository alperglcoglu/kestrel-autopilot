"""Parameter overrides: ``key=value`` from the start, ``T:key=value`` in flight.

Keys:
  rate.* / attitude.* / altitude.*   controller gains (see kestrel.fc.gains)
  fc.mass                            mass the flight controller believes in (kg)
  fc.outer_div                       outer loops run every N rate-loop ticks (4 -> 250 Hz)
  vehicle.*                          the TRUE vehicle (mass, drag, tau_motor, f_max, ...).
                                     The FC is not told: this creates a model mismatch.

Vectors are written roll,pitch,yaw (position.*: x,y,z); one value applies to all three.
"""

from dataclasses import dataclass, fields, replace

import numpy as np

from kestrel.fc.gains import Gains
from kestrel.sim.params import VehicleParams


@dataclass(frozen=True)
class RunConfig:
    """Everything a run can be tuned with, at its starting values."""

    gains: Gains = Gains()
    vehicle: VehicleParams = VehicleParams()   # true vehicle
    fc_mass: float = VehicleParams().mass      # FC's belief
    fc_outer_div: int = 4


@dataclass(frozen=True)
class ParamChange:
    t: float
    key: str
    value: object

    @property
    def label(self) -> str:
        v = ",".join(f"{x:g}" for x in self.value) if isinstance(self.value, tuple) \
            else f"{self.value:g}"
        return f"{self.key}={v}"


def all_keys(cfg: RunConfig | None = None) -> dict[str, object]:
    """Every overridable key with its current value."""
    cfg = cfg or RunConfig()
    keys = {f"{loop.name}.{f.name}": getattr(getattr(cfg.gains, loop.name), f.name)
            for loop in fields(cfg.gains) for f in fields(getattr(cfg.gains, loop.name))}
    keys["fc.mass"] = cfg.fc_mass
    keys["fc.outer_div"] = cfg.fc_outer_div
    for f in fields(cfg.vehicle):
        value = getattr(cfg.vehicle, f.name)
        if not isinstance(value, np.ndarray):          # scalars only (not the inertia matrix)
            keys[f"vehicle.{f.name}"] = value
    return keys


def _parse_value(key, text, current):
    try:
        values = [float(v) for v in text.split(",")]
    except ValueError:
        raise ValueError(f"{key}: '{text}' is not a number or a comma-separated list") from None
    if isinstance(current, tuple):
        if len(values) == 1:
            values = values * len(current)
        if len(values) != len(current):
            raise ValueError(f"{key} needs {len(current)} comma-separated values, "
                             f"got {len(values)}")
        return tuple(values)
    if len(values) != 1:
        raise ValueError(f"{key} takes a single value")
    if isinstance(current, int):
        if values[0] < 1 or values[0] != int(values[0]):
            raise ValueError(f"{key} must be a positive integer")
        return int(values[0])
    return values[0]


def parse_assignment(item: str, cfg: RunConfig | None = None) -> tuple[str, object]:
    """'rate.kp=20,20,8' -> ('rate.kp', (20.0, 20.0, 8.0)), type-checked against cfg."""
    valid = all_keys(cfg)
    key, sep, text = item.partition("=")
    key = key.strip()
    if not sep:
        raise ValueError(f"'{item}': expected key=value")
    if key not in valid:
        raise ValueError(f"unknown key '{key}'. Valid keys: {', '.join(valid)}")
    return key, _parse_value(key, text.strip(), valid[key])


def parse_change(item: str, cfg: RunConfig | None = None) -> ParamChange:
    """'5:rate.kd=0' -> ParamChange(5.0, 'rate.kd', (0.0, 0.0, 0.0))."""
    t_text, sep, rest = item.partition(":")
    if not sep:
        raise ValueError(f"'{item}': expected TIME:key=value, e.g. 5:rate.kd=0")
    try:
        t = float(t_text)
    except ValueError:
        raise ValueError(f"'{item}': '{t_text}' is not a time in seconds") from None
    key, value = parse_assignment(rest, cfg)
    return ParamChange(t, key, value)


def with_value(cfg: RunConfig, key: str, value) -> RunConfig:
    """Copy of cfg with one key changed."""
    group, name = key.split(".", 1)
    if group == "fc":
        return replace(cfg, **{f"fc_{name}": value})
    if group == "vehicle":
        return replace(cfg, vehicle=replace(cfg.vehicle, **{name: value}))
    loop = getattr(cfg.gains, group)
    return replace(cfg, gains=replace(cfg.gains, **{group: replace(loop, **{name: value})}))


def apply_overrides(cfg: RunConfig, items: list[str]) -> RunConfig:
    for item in items:
        cfg = with_value(cfg, *parse_assignment(item, cfg))
    return cfg
