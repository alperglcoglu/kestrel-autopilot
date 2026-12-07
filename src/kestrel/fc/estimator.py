"""State estimation. For now an "ideal" estimator that passes sensor values through."""

from dataclasses import dataclass, field

import numpy as np

from kestrel.fc.interfaces import SensorData


@dataclass
class StateEstimate:
    attitude: np.ndarray = field(default_factory=lambda: np.array([1.0, 0.0, 0.0, 0.0]))
    rate: np.ndarray = field(default_factory=lambda: np.zeros(3))      # body (rad/s)
    position: np.ndarray = field(default_factory=lambda: np.zeros(3))  # world (m)
    velocity: np.ndarray = field(default_factory=lambda: np.zeros(3))  # world (m/s)


class IdealEstimator:
    """Assumes perfect sensors. Replaced by complementary / Mahony / EKF in step 6."""

    def __init__(self):
        self.est = StateEstimate()

    def update(self, dt: float, s: SensorData) -> StateEstimate:
        self.est.attitude[:] = s.ahrs_q
        self.est.rate[:] = s.gyro
        self.est.position[:] = s.gps_pos
        self.est.position[2] = s.baro_alt
        self.est.velocity[:] = s.gps_vel
        return self.est
