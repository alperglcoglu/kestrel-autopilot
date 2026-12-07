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
