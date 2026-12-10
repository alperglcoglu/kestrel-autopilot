"""Sensor models. They turn the true state into the only thing the FC ever sees: SensorData.

Two models, chosen with ``SensorParams.model``:

* ``IdealSensors``: the truth, every tick (no noise, bias, delay or rate limits).
* ``RealisticSensors``: each sensor at its own rate, with white noise; the IMU also
  has a turn-on bias plus a bias random walk; the GPS arrives late. Between samples a
  sensor keeps its last value (sample and hold); ``*_t`` says when it was measured.

Noise is drawn from a seeded generator, so a run is reproducible.
"""

from collections import deque
from dataclasses import replace

import numpy as np

from kestrel.fc.interfaces import SensorData
from kestrel.rotations import q_to_R
from kestrel.sim.dynamics import Quadrotor
from kestrel.sim.params import SensorParams

MODELS = ("ideal", "realistic")


def true_specific_force(quad: Quadrotor) -> np.ndarray:
    """What a perfect accelerometer reads: acceleration minus gravity, in the body frame."""
    return q_to_R(quad.q).T @ (quad.acc + np.array([0.0, 0.0, quad.env.gravity]))


class IdealSensors:
    def read(self, quad: Quadrotor, t: float) -> SensorData:
        R = q_to_R(quad.q)
        return SensorData(
            t=t,
            gyro=quad.w.copy(),
            accel=true_specific_force(quad),
            mag=R.T @ quad.env.mag_field,
            baro_alt=float(quad.pos[2]),
            gps_pos=quad.pos.copy(),
            gps_vel=quad.vel.copy(),
            ahrs_q=quad.q.copy(),
            baro_t=t, gps_t=t, mag_t=t,
        )

    def set_params(self, params: SensorParams) -> None:
        pass


class _Clock:
    """Fires once per period; robust to a sim step that does not divide the period."""

    def __init__(self, rate: float):
        self.period = 1.0 / rate
        self.next = 0.0

    def due(self, t: float) -> bool:
        if t + 1e-9 < self.next:
            return False
        self.next += self.period
        if self.next <= t:                   # sim step longer than the period
            self.next = t + self.period
        return True


class RealisticSensors:
    def __init__(self, params: SensorParams):
        self.p = params
        self.rng = np.random.default_rng(params.seed)
        n = self.rng.standard_normal
        self.gyro_bias = params.gyro_bias_init * n(3)
        self.accel_bias = params.accel_bias_init * n(3)
        self._clocks(params)
        self.gps_queue = deque()             # (arrival time, measured at, pos, vel)
        # Until a sensor's first sample the outputs are zero and its time stamp is -1.
        self.out = SensorData(baro_t=-1.0, gps_t=-1.0, mag_t=-1.0)

    def _clocks(self, p: SensorParams) -> None:
        self.imu_clk, self.baro_clk = _Clock(p.imu_rate), _Clock(p.baro_rate)
        self.gps_clk, self.mag_clk = _Clock(p.gps_rate), _Clock(p.mag_rate)

    def set_params(self, params: SensorParams) -> None:
        """Change noise levels, rates or the GPS delay in flight; biases are kept."""
        if (params.model, params.seed) != (self.p.model, self.p.seed):
            raise ValueError("sensors.model and sensors.seed can only be set from the start")
        old = self.p
        self.p = params
        if (old.imu_rate, old.baro_rate, old.gps_rate, old.mag_rate) != \
                (params.imu_rate, params.baro_rate, params.gps_rate, params.mag_rate):
            nxt = [c.next for c in (self.imu_clk, self.baro_clk, self.gps_clk, self.mag_clk)]
            self._clocks(params)
            for c, t in zip((self.imu_clk, self.baro_clk, self.gps_clk, self.mag_clk), nxt,
                            strict=True):
                c.next = t

    def read(self, quad: Quadrotor, t: float) -> SensorData:
        p, o, n = self.p, self.out, self.rng.standard_normal
        o.t = t
        o.ahrs_q = quad.q.copy()             # still the truth: replaced by estimators in step 6

        if self.imu_clk.due(t):
            h = self.imu_clk.period
            # bias random walk: the variance grows by rw^2 per second
            self.gyro_bias = self.gyro_bias + p.gyro_bias_rw * np.sqrt(h) * n(3)
            self.accel_bias = self.accel_bias + p.accel_bias_rw * np.sqrt(h) * n(3)
            # white noise: sigma of one sample = density * sqrt(rate)
            o.gyro = quad.w + self.gyro_bias + p.gyro_noise_density / np.sqrt(h) * n(3)
            o.accel = (true_specific_force(quad) + self.accel_bias
                       + p.accel_noise_density / np.sqrt(h) * n(3))

        if self.baro_clk.due(t):
            o.baro_alt = float(quad.pos[2] + p.baro_noise * n())
            o.baro_t = t

        if self.mag_clk.due(t):
            o.mag = q_to_R(quad.q).T @ quad.env.mag_field + p.mag_noise * n(3)
            o.mag_t = t

        if self.gps_clk.due(t):
            sigma = np.array([p.gps_pos_noise_xy, p.gps_pos_noise_xy, p.gps_pos_noise_z])
            self.gps_queue.append((t + p.gps_delay, t, quad.pos + sigma * n(3),
                                   quad.vel + p.gps_vel_noise * n(3)))
        while self.gps_queue and self.gps_queue[0][0] <= t + 1e-9:
            _, t_meas, pos, vel = self.gps_queue.popleft()
            o.gps_pos, o.gps_vel, o.gps_t = pos, vel, t_meas

        # a fresh object each tick, like a driver filling a new frame
        return replace(o, gyro=o.gyro.copy(), accel=o.accel.copy(), mag=o.mag.copy(),
                       gps_pos=o.gps_pos.copy(), gps_vel=o.gps_vel.copy())


def make_sensors(params: SensorParams):
    if params.model == "ideal":
        return IdealSensors()
    if params.model == "realistic":
        return RealisticSensors(params)
    raise ValueError(f"unknown sensor model {params.model!r}; expected one of {MODELS}")
