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
class PositionGains:
    """Position P -> velocity PID -> acceleration. Vectors are (x, y, z), world frame."""

    pos_kp: tuple[float, float, float] = (1.3, 1.3, 1.3)        # (m/s) per m
    vel_kp: tuple[float, float, float] = (4.0, 4.0, 3.0)        # (m/s^2) per (m/s)
    vel_ki: tuple[float, float, float] = (0.2, 0.2, 1.0)        # low xy ki: short gust tail
    vel_kd: tuple[float, float, float] = (0.0, 0.0, 0.0)
    vel_i_limit: float = 2.0                # integrator clamp (m/s * s)
    max_vel_xy: float = 3.0                 # m/s
    max_vel_up: float = 2.0                 # m/s
    max_vel_down: float = 1.5               # m/s
    max_tilt_deg: float = 30.0              # limit on the commanded tilt


@dataclass(frozen=True)
class GuidanceParams:
    """Waypoint following (MISSION mode)."""

    cruise_speed: float = 1.5               # m/s, speed of the moving setpoint
    max_accel: float = 2.0                  # m/s^2, setpoint speeds up / brakes with this
    acceptance_radius: float = 0.2          # m, waypoint counts as reached inside this


@dataclass(frozen=True)
class Gains:
    rate: RateGains = field(default_factory=RateGains)
    attitude: AttitudeGains = field(default_factory=AttitudeGains)
    altitude: AltitudeGains = field(default_factory=AltitudeGains)
    position: PositionGains = field(default_factory=PositionGains)
    guidance: GuidanceParams = field(default_factory=GuidanceParams)
