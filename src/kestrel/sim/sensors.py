"""Sensor models. They turn the true state into the only thing the FC ever sees: SensorData.

For now every sensor is ideal (no noise, bias, delay or sample-rate limits).
Realistic models arrive in roadmap step 5.
"""

import numpy as np

from kestrel.fc.interfaces import SensorData
from kestrel.rotations import q_to_R
from kestrel.sim.dynamics import Quadrotor


class IdealSensors:
    def read(self, quad: Quadrotor, t: float) -> SensorData:
        R = q_to_R(quad.q)
        g = np.array([0.0, 0.0, quad.env.gravity])
        return SensorData(
            t=t,
            gyro=quad.w.copy(),
            # An accelerometer measures specific force (acceleration minus gravity), body frame.
            accel=R.T @ (quad.acc + g),
            mag=R.T @ quad.env.mag_field,
            baro_alt=float(quad.pos[2]),
            gps_pos=quad.pos.copy(),
            gps_vel=quad.vel.copy(),
            ahrs_q=quad.q.copy(),
        )
