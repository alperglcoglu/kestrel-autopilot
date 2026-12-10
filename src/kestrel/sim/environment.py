"""World around the vehicle: gravity, external disturbances, magnetic field, ground."""

from dataclasses import dataclass, field

import numpy as np


@dataclass(frozen=True)
class TorquePulse:
    """Constant body-frame torque (N m) applied for t_start <= t < t_end (a kick or bump)."""

    t_start: float
    t_end: float
    torque: tuple[float, float, float]
    label: str = "Torque pulse"

    def torque_at(self, t: float) -> np.ndarray:
        return np.array(self.torque) if self.t_start <= t < self.t_end else np.zeros(3)

    def force_at(self, t: float) -> np.ndarray:
        return np.zeros(3)


@dataclass(frozen=True)
class ForcePulse:
    """Constant world-frame force (N) for t_start <= t < t_end, e.g. a gust pushing sideways."""

    t_start: float
    t_end: float
    force: tuple[float, float, float]
    label: str = "Force pulse"

    def torque_at(self, t: float) -> np.ndarray:
        return np.zeros(3)

    def force_at(self, t: float) -> np.ndarray:
        return np.array(self.force) if self.t_start <= t < self.t_end else np.zeros(3)


@dataclass
class Environment:
    gravity: float = 9.81                   # m/s^2, acts along world -z
    # Earth magnetic field in the world frame (gauss). x is assumed to point to
    # magnetic north; z is up, so the field dips downwards.
    mag_field: np.ndarray = field(default_factory=lambda: np.array([0.2, 0.0, -0.45]))
    disturbances: list = field(default_factory=list)

    def disturbance_torque(self, t: float) -> np.ndarray:
        """Sum of all external torques on the body at time t (N m, body frame)."""
        tau = np.zeros(3)
        for d in self.disturbances:
            tau = tau + d.torque_at(t)
        return tau

    def disturbance_force(self, t: float) -> np.ndarray:
        """Sum of all external forces on the body at time t (N, world frame)."""
        f = np.zeros(3)
        for d in self.disturbances:
            f = f + d.force_at(t)
        return f

    @staticmethod
    def apply_ground(pos: np.ndarray, vel: np.ndarray) -> bool:
        """Flat ground at z = 0: the vehicle cannot sink below it (modified in place).
        Returns True when the vehicle is in contact with the ground."""
        if pos[2] < 0:
            pos[2] = 0
            vel[2] = max(vel[2], 0)
        return bool(pos[2] <= 0)
