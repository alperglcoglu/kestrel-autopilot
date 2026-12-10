"""Parse ``loop.field=value`` gain overrides, e.g. ``rate.kp=20,20,8`` or ``altitude.kd=2.5``."""

from dataclasses import fields, replace

from kestrel.fc.gains import Gains


def gain_keys(gains: Gains | None = None) -> dict[str, object]:
    """All overridable keys with their current values."""
    gains = gains or Gains()
    return {f"{loop.name}.{f.name}": getattr(getattr(gains, loop.name), f.name)
            for loop in fields(gains) for f in fields(getattr(gains, loop.name))}


def _parse_value(key, text, current):
    try:
        values = [float(v) for v in text.split(",")]
    except ValueError:
        raise ValueError(f"{key}: '{text}' is not a number or a comma-separated list") from None
    if isinstance(current, tuple):
        if len(values) == 1:                # one value for all axes
            values = values * len(current)
        if len(values) != len(current):
            raise ValueError(f"{key} needs {len(current)} values (roll,pitch,yaw), "
                             f"got {len(values)}")
        return tuple(values)
    if len(values) != 1:
        raise ValueError(f"{key} takes a single value")
    return values[0]


def apply_overrides(gains: Gains, overrides: list[str]) -> Gains:
    """Return a copy of ``gains`` with each ``loop.field=value`` applied."""
    valid = gain_keys(gains)
    for item in overrides:
        key, sep, text = item.partition("=")
        key = key.strip()
        if not sep:
            raise ValueError(f"'{item}': expected loop.field=value")
        if key not in valid:
            raise ValueError(f"unknown gain '{key}'. Valid keys: {', '.join(valid)}")
        loop, name = key.split(".")
        group = getattr(gains, loop)
        value = _parse_value(key, text.strip(), getattr(group, name))
        gains = replace(gains, **{loop: replace(group, **{name: value})})
        valid = gain_keys(gains)
    return gains
