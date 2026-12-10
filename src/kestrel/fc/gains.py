"""Controller gains, grouped per loop.

Kept apart from the controllers so the same scenario can be re-run with different
tuning without touching code. Vectors are fixed-length tuples (roll, pitch, yaw),
which map directly to fixed-size arrays in C.
"""

from dataclasses import dataclass, field


@dataclass(frozen=True)
class RateGains:
    """Body-rate PID. Output is angular acceleration (rad/s^2) per rad/s of error."""

    kp: tuple[float, float, float] = (18.0, 18.0, 8.0)
    ki: tuple[float, float, float] = (8.0, 8.0, 2.0)
    kd: tuple[float, float, float] = (0.25, 0.25, 0.0)
    i_limit: float = 0.5                    # integrator clamp (rad/s * s)


@dataclass(frozen=True)
class AttitudeGains:
    """Quaternion-error P controller -> body-rate setpoint."""

    kp: tuple[float, float, float] = (6.5, 6.5, 2.8)              # 1/s
    rate_limit_dps: tuple[float, float, float] = (220.0, 220.0, 120.0)  # deg/s


@dataclass(frozen=True)
class AltitudeGains:
    """Altitude PID. Output is vertical acceleration (m/s^2)."""

    kp: float = 4.0
    ki: float = 1.0
    kd: float = 3.0
    i_limit: float = 2.0                    # integrator clamp (m * s)


@dataclass(frozen=True)
class Gains:
    rate: RateGains = field(default_factory=RateGains)
    attitude: AttitudeGains = field(default_factory=AttitudeGains)
    altitude: AltitudeGains = field(default_factory=AltitudeGains)
