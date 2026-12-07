"""World around the vehicle: gravity, external disturbances, magnetic field, ground."""

from collections.abc import Callable
from dataclasses import dataclass, field

import numpy as np


def no_disturbance(t: float) -> np.ndarray:
    return np.zeros(3)


@dataclass
class Environment:
    gravity: float = 9.81                   # m/s^2, acts along world -z
    # Earth magnetic field in the world frame (gauss). x is assumed to point to
    # magnetic north; z is up, so the field dips downwards.
    mag_field: np.ndarray = field(default_factory=lambda: np.array([0.2, 0.0, -0.45]))
    # External torque on the body (N m, body frame) as a function of time.
    disturbance_torque: Callable[[float], np.ndarray] = no_disturbance

    @staticmethod
    def apply_ground(pos: np.ndarray, vel: np.ndarray) -> None:
        """Flat ground at z = 0: the vehicle cannot sink below it (modified in place)."""
        if pos[2] < 0:
            pos[2] = 0
            vel[2] = max(vel[2], 0)
