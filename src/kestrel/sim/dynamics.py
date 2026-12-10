"""6-DOF rigid-body quadrotor with first-order motors.

Frames: world x, y horizontal, z up. Body x forward, y left, z up.
Thrust acts along body +z.

Motor layout (X configuration, PX4 numbering), seen from above:

    M3 (front-left, CW)    M1 (front-right, CCW)
                \\   x^   /
                 \\      /
                 /      \\
    M2 (rear-left, CCW)    M4 (rear-right, CW)
"""

import numpy as np

from kestrel.rotations import q_mul, q_to_R
from kestrel.sim.environment import Environment
from kestrel.sim.params import VehicleParams


def motor_layout(p: VehicleParams):
    """(x, y, yaw sign) of each motor. A CCW propeller pushes the body CW -> sign -1."""
    d = p.arm_length / np.sqrt(2)
    return [
        (d, -d, -1),    # M1 front-right
        (-d, d, -1),    # M2 rear-left
        (d, d, +1),     # M3 front-left
        (-d, -d, +1),   # M4 rear-right
    ]


def wrench_matrix(p: VehicleParams) -> np.ndarray:
    """B such that B @ f = [T, tau_x, tau_y, tau_z] for motor forces f (N)."""
    B = np.zeros((4, 4))
    for i, (x, y, s) in enumerate(motor_layout(p)):
        B[0, i] = 1.0                        # total thrust
        B[1, i] = y                          # roll torque  = y * f
        B[2, i] = -x                         # pitch torque = -x * f
        B[3, i] = s * p.yaw_moment_coeff     # yaw torque (reaction from the propeller)
    return B


class Quadrotor:
    """True state of the vehicle and its equations of motion."""

    def __init__(self, params: VehicleParams, env: Environment):
        self.p = params
        self.env = env
        self.B = wrench_matrix(params)
        self.pos = np.zeros(3)               # world position (m)
        self.vel = np.zeros(3)               # world velocity (m/s)
        self.q = np.array([1.0, 0, 0, 0])    # attitude, body -> world
        self.w = np.zeros(3)                 # body angular rate (rad/s)
        self.f = np.zeros(4)                 # actual motor forces (N)
        self.acc = np.zeros(3)               # last world acceleration (m/s^2), for the IMU

    def set_params(self, params: VehicleParams) -> None:
        """Change the true vehicle in flight (e.g. a payload is dropped or picked up)."""
        self.p = params
        self.B = wrench_matrix(params)

    def step(self, f_cmd: np.ndarray, dt: float, t: float) -> None:
        """Advance the state by dt (explicit Euler) given commanded motor forces (N)."""
        p, g = self.p, self.env.gravity

        # Motors: saturation + first-order lag
        f_cmd = np.clip(f_cmd, 0, p.f_max)
        self.f += (f_cmd - self.f) * dt / p.tau_motor

        wrench = self.B @ self.f
        T, tau = wrench[0], wrench[1:] + self.env.disturbance_torque(t)

        # Translation (world frame): Newton
        R = q_to_R(self.q)
        acc = (R @ np.array([0, 0, T]) / p.mass - np.array([0, 0, g]) - p.drag * self.vel
               + self.env.disturbance_force(t) / p.mass)
        self.vel += acc * dt
        self.pos += self.vel * dt
        if self.env.apply_ground(self.pos, self.vel):
            acc[2] = max(acc[2], 0.0)        # the ground pushes back: no downward acceleration
        self.acc = acc

        # Rotation (body frame): Euler's equation, including the gyroscopic term
        w_dot = np.linalg.solve(p.inertia, tau - np.cross(self.w, p.inertia @ self.w))
        self.w += w_dot * dt
        self.q += 0.5 * q_mul(self.q, np.r_[0, self.w]) * dt
        self.q /= np.linalg.norm(self.q)
