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
class EstimatorParams:
    """Tuning of the estimators (fc.estimator chooses which one runs).

    The EKF noise values start from the sensor datasheet numbers: what you would
    know about a real IMU, baro and GPS. The FC does not read the simulator's values.
    """

    # complementary attitude filter: below cf_tau trust the gyro, above it accel + mag
    cf_tau: float = 1.0                     # s
    # Mahony filter
    mahony_kp: float = 1.0                  # 1/s, attitude correction
    mahony_ki: float = 0.05                 # 1/s^2, gyro bias learning
    # Both: remove the vehicle's own acceleration (from GPS velocity) from the accelerometer
    # before using it as "down". 1 = on, 0 = off (the plain textbook filters).
    acc_comp: float = 1.0
    acc_comp_tau: float = 0.2               # s, low-pass on the GPS-derived acceleration
    # position / velocity complementary filter (used with complementary and Mahony)
    nav_w_xy: float = 1.0                   # rad/s, bandwidth of the GPS position correction
    nav_w_z: float = 2.0                    # rad/s, bandwidth of the baro correction
    nav_vel_gain: float = 2.0               # 1/s, GPS velocity correction
    # EKF: process noise (densities) and measurement noise (1 sigma)
    ekf_gyro_noise: float = 3.4e-4          # rad/s/sqrt(Hz)
    ekf_accel_noise: float = 4.0e-2         # m/s^2/sqrt(Hz), 10x datasheet: model errors
    ekf_gyro_bias_rw: float = 4.0e-5        # rad/s^2/sqrt(Hz)
    ekf_accel_bias_rw: float = 6.0e-3       # m/s^3/sqrt(Hz)
    ekf_gps_pos_noise_xy: float = 0.3       # m
    ekf_gps_pos_noise_z: float = 0.5        # m
    ekf_gps_vel_noise: float = 0.1          # m/s
    ekf_baro_noise: float = 0.1             # m
    ekf_mag_yaw_noise: float = 0.05         # rad


@dataclass(frozen=True)
class Gains:
    rate: RateGains = field(default_factory=RateGains)
    attitude: AttitudeGains = field(default_factory=AttitudeGains)
    altitude: AltitudeGains = field(default_factory=AltitudeGains)
    position: PositionGains = field(default_factory=PositionGains)
    guidance: GuidanceParams = field(default_factory=GuidanceParams)
    estimator: EstimatorParams = field(default_factory=EstimatorParams)
