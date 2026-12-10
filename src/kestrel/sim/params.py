"""True physical parameters of the simulated vehicle (~1 kg, 450-class quad)."""

from dataclasses import dataclass, field

import numpy as np


@dataclass(frozen=True)
class VehicleParams:
    mass: float = 1.0                       # kg
    inertia: np.ndarray = field(            # kg m^2, body frame
        default_factory=lambda: np.diag([0.0110, 0.0110, 0.0210]))
    arm_length: float = 0.225               # motor to centre distance (m)
    yaw_moment_coeff: float = 0.016         # yaw torque / thrust ratio (m), i.e. km/kf
    tau_motor: float = 0.02                 # motor first-order time constant (s)
    f_max: float = 6.0                      # max thrust per motor (N) -> T/W ~ 2.4
    drag: float = 0.1                       # simple linear drag (1/s)


@dataclass(frozen=True)
class SensorParams:
    """Sensor models. ``model="ideal"`` ignores everything below and reports the truth.

    Noise is given as a density (per square root of Hz), as in IMU datasheets; the
    standard deviation of one sample is then density * sqrt(sample rate). IMU defaults
    are the open-source PX4 SITL / RotorS simulation values (a MEMS IMU of the
    MPU-6000 / ICM-20602 class). All 1-sigma.
    """

    model: str = "ideal"                    # "ideal" or "realistic"
    seed: int = 1                           # random seed: same seed, same noise

    # IMU (gyro + accelerometer), sampled together
    imu_rate: float = 1000.0                # Hz
    gyro_noise_density: float = 3.394e-4    # rad/s/sqrt(Hz)   -> 0.011 rad/s at 1 kHz
    gyro_bias_rw: float = 3.8785e-5         # rad/s^2/sqrt(Hz) bias random walk
    gyro_bias_init: float = 0.0087          # rad/s            turn-on bias (~0.5 deg/s)
    accel_noise_density: float = 4.0e-3     # m/s^2/sqrt(Hz)   -> 0.13 m/s^2 at 1 kHz
    accel_bias_rw: float = 6.0e-3           # m/s^3/sqrt(Hz)
    accel_bias_init: float = 0.196          # m/s^2            (~20 mg)

    # Barometer (altitude)
    baro_rate: float = 50.0                 # Hz
    baro_noise: float = 0.1                 # m

    # GPS: position and velocity, late by gps_delay
    gps_rate: float = 10.0                  # Hz
    gps_delay: float = 0.15                 # s, from measurement to arrival at the FC
    gps_pos_noise_xy: float = 0.3           # m
    gps_pos_noise_z: float = 0.5            # m
    gps_vel_noise: float = 0.1              # m/s

    # Magnetometer
    mag_rate: float = 100.0                 # Hz
    mag_noise: float = 0.005                # gauss (the field is ~0.5 gauss)
