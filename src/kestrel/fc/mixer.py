"""Mixer: [total thrust, roll, pitch, yaw torque] -> four motor thrusts.

Uses the same X layout and PX4 numbering as the airframe:
M1 front-right CCW, M2 rear-left CCW, M3 front-left CW, M4 rear-right CW.
"""

import numpy as np

from kestrel.fc.interfaces import FCConfig


def allocation_matrix(cfg: FCConfig) -> np.ndarray:
    """A with A @ f = [T, tau_x, tau_y, tau_z]."""
    d = cfg.arm_length / np.sqrt(2)
    layout = [(d, -d, -1), (-d, d, -1), (d, d, +1), (-d, -d, +1)]  # (x, y, yaw sign)
    A = np.zeros((4, 4))
    for i, (x, y, s) in enumerate(layout):
        A[0, i] = 1.0
        A[1, i] = y
        A[2, i] = -x
        A[3, i] = s * cfg.yaw_moment_coeff
    return A


class Mixer:
    def __init__(self, cfg: FCConfig):
        self.f_max = cfg.f_max
        self.A_inv = np.linalg.inv(allocation_matrix(cfg))

    def mix(self, thrust, torque):
        """Plain inversion followed by clipping. Smarter saturation handling: roadmap step 9."""
        f = self.A_inv @ np.r_[thrust, torque]
        return np.clip(f, 0.0, self.f_max)
