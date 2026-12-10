"""Data crossing the flight-controller boundary.

    sim  --SensorData-->  FC  --MotorCommand-->  sim
                          ^
                       Setpoint (from the pilot / mission / scenario)

On real hardware SensorData is filled by drivers and MotorCommand goes to the ESCs.
In HIL it travels over UART. Everything is SI; angles are radians.
"""

from dataclasses import dataclass, field
from enum import IntEnum

import numpy as np


def _vec(n):
    return field(default_factory=lambda: np.zeros(n))


@dataclass
class FCConfig:
    """What the FC believes about its vehicle (identified or tuned values).

    Kept separate from the simulator's true parameters on purpose: later we will
    make them differ (parameter uncertainty, roadmap step 7).
    """

    mass: float = 1.0                       # kg
    inertia: np.ndarray = field(default_factory=lambda: np.diag([0.0110, 0.0110, 0.0210]))
    arm_length: float = 0.225               # m
    yaw_moment_coeff: float = 0.016         # m
    f_max: float = 6.0                      # N per motor
    gravity: float = 9.81                   # m/s^2
    # Local Earth magnetic field, world frame (gauss), as a world magnetic model would
    # give it for the flying site. Needed to turn a magnetometer reading into a heading.
    mag_field: np.ndarray = field(default_factory=lambda: np.array([0.2, 0.0, -0.45]))


@dataclass
class SensorData:
    t: float = 0.0                          # timestamp (s)
    gyro: np.ndarray = _vec(3)              # body angular rate (rad/s)
    accel: np.ndarray = _vec(3)             # body specific force (m/s^2)
    mag: np.ndarray = _vec(3)               # body magnetic field (gauss)
    baro_alt: float = 0.0                   # altitude above ground (m)
    gps_pos: np.ndarray = _vec(3)           # world position (m)
    gps_vel: np.ndarray = _vec(3)           # world velocity (m/s)
    # The TRUE attitude [w, x, y, z]. Only the "ideal" reference estimator reads it,
    # to fly on perfect knowledge for comparison; real estimators never touch it, and
    # on hardware it does not exist.
    ahrs_q: np.ndarray = field(default_factory=lambda: np.array([1.0, 0.0, 0.0, 0.0]))
    # When the slower sensors were last measured (s); -1 = no sample yet. gyro/accel
    # are fresh every tick. The GPS stamp is the measurement time, so with a delayed
    # receiver it lies behind t: what a driver's "new data" flag + timestamp give you.
    baro_t: float = 0.0
    gps_t: float = 0.0
    mag_t: float = 0.0


class Mode(IntEnum):
    ATTITUDE = 0    # pilot-like: roll, pitch, yaw angles + altitude
    POSITION = 1    # x, y, z position + yaw
    MISSION = 2     # fly the uploaded waypoint list; the setpoint only supplies yaw


@dataclass
class Setpoint:
    """What the vehicle should do.

    ATTITUDE mode uses attitude (roll, pitch, yaw) and position[2] as the altitude.
    POSITION mode uses position (x, y, z) and attitude[2] as the yaw; velocity is an
    velocity and acceleration are optional feed-forward terms (how the setpoint itself
    is moving, e.g. under stick input).
    MISSION mode uses only attitude[2] (yaw); positions come from the mission.
    """

    mode: int = Mode.ATTITUDE
    position: np.ndarray = _vec(3)          # world (m)
    attitude: np.ndarray = _vec(3)          # [roll, pitch, yaw] (rad)
    velocity: np.ndarray = _vec(3)          # world (m/s), POSITION mode feed-forward
    acceleration: np.ndarray = _vec(3)      # world (m/s^2), POSITION mode feed-forward

    @property
    def altitude(self) -> float:
        return float(self.position[2])


@dataclass
class MotorCommand:
    """Thrust per motor in newtons, ordered M1..M4, already limited to [0, f_max].

    Newtons rather than a normalised 0..1 throttle: the controllers and the mixer
    think in forces, and the mapping thrust -> PWM/duty depends on the motor and
    battery, so it belongs to the output driver (on the MCU) or to the simulated
    motor, not to the control law.
    """

    thrust: np.ndarray = _vec(4)
