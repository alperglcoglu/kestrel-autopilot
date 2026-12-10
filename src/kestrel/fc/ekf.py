"""15-state error-state extended Kalman filter (ESKF).

Nominal state (what we fly on): position p, velocity v (world), attitude q
(body -> world), gyro bias bg, accelerometer bias ba (body).

Error state (what the Kalman filter estimates), 15 numbers:

    dx = [dp(3), dv(3), dtheta(3), dbg(3), dba(3)]

with the attitude error as a small rotation in the WORLD frame: q_true = Exp(dtheta) * q.
Then a rotation about world z is exactly a yaw change, which makes the magnetometer
heading a one-element measurement.

Predict (every IMU sample, 1 kHz): integrate the IMU, propagate P = F P F' + Q with

    dp'     = dv
    dv'     = -[R (a_m - ba)]x dtheta - R dba        (tilt error -> wrong gravity removal)
    dtheta' = -R dbg
    dbg'    = noise,   dba' = noise

Correct (when a sensor has a new sample): GPS position and velocity (compared with
the state at the fix's measurement time, from a ring buffer), baro altitude, magnetometer
yaw. Each is fused one scalar at a time, so there is no matrix inversion: K = P h / (h'P h + r).
Tilt becomes observable through the dv' coupling: a tilt error makes the predicted
velocity drift, and GPS velocity sees it.

J. Solà, "Quaternion kinematics for the error-state Kalman filter", 2017.
"""

import numpy as np

from kestrel.fc.estimator import (
    HISTORY,
    StateEstimate,
    _euler_of_R,
    tilt_from_accel,
    yaw_from_mag,
)
from kestrel.fc.gains import EstimatorParams
from kestrel.fc.interfaces import FCConfig, SensorData
from kestrel.rotations import euler_to_q, q_exp, q_mul, q_to_R, skew, wrap_pi

N = 15
P, V, TH, BG, BA = 0, 3, 6, 9, 12           # offsets of the blocks in the error state
GATE = 5.0                                  # reject a measurement further than 5 sigma


class Ekf:
    def __init__(self, cfg: FCConfig, params: EstimatorParams):
        self.g = cfg.gravity
        self.m_world = cfg.mag_field
        self.set_params(params)
        self.p = np.zeros(3)
        self.v = np.zeros(3)
        self.q = np.array([1.0, 0.0, 0.0, 0.0])
        self.bg = np.zeros(3)
        self.ba = np.zeros(3)
        # initial uncertainty (1 sigma): 1 m, 0.5 m/s, 0.1 rad, 0.01 rad/s, 0.2 m/s^2
        self.Pm = np.diag(np.r_[np.full(3, 1.0), np.full(3, 0.25), np.full(3, 0.01),
                                np.full(3, 1e-4), np.full(3, 0.04)])
        self.F = np.eye(N)
        self.hist_p = np.zeros((HISTORY, 3))
        self.hist_v = np.zeros((HISTORY, 3))
        self.head = 0
        self.gps_seen = self.baro_seen = self.mag_seen = -1.0
        self.rejected = 0                   # measurements dropped by the gate
        self.started = False
        self.est = StateEstimate()

    def set_params(self, params: EstimatorParams) -> None:
        self.prm = params

    # --- prediction

    def update(self, dt: float, s: SensorData) -> StateEstimate:
        if not self.started:                # at rest: tilt from accel, heading from mag
            roll, pitch = tilt_from_accel(s.accel)
            self.q[:] = euler_to_q(roll, pitch, yaw_from_mag(s.mag, roll, pitch, self.m_world))
            self.started = True
        self._predict(dt, s)
        self._fuse_sensors(dt, s)
        e = self.est
        e.attitude[:] = self.q
        e.rate[:] = s.gyro - self.bg
        e.position[:] = self.p
        e.velocity[:] = self.v
        e.gyro_bias[:] = self.bg
        e.accel_bias[:] = self.ba
        return e

    def _predict(self, dt: float, s: SensorData) -> None:
        prm = self.prm
        R = q_to_R(self.q)
        f_w = R @ (s.accel - self.ba)       # specific force in the world frame
        a = f_w - np.array([0.0, 0.0, self.g])
        self.p += self.v * dt + 0.5 * a * dt * dt
        self.v += a * dt
        self.q[:] = q_mul(self.q, q_exp((s.gyro - self.bg) * dt))
        self.q /= np.linalg.norm(self.q)

        F = self.F                          # only the non-identity blocks change
        F[P:P + 3, V:V + 3] = np.eye(3) * dt
        F[V:V + 3, TH:TH + 3] = -skew(f_w) * dt
        F[V:V + 3, BA:BA + 3] = -R * dt
        F[TH:TH + 3, BG:BG + 3] = -R * dt
        self.Pm = F @ self.Pm @ F.T
        q_diag = (prm.ekf_accel_noise ** 2, prm.ekf_gyro_noise ** 2,
                  prm.ekf_gyro_bias_rw ** 2, prm.ekf_accel_bias_rw ** 2)
        for block, var in zip((V, TH, BG, BA), q_diag, strict=True):
            for i in range(block, block + 3):
                self.Pm[i, i] += var * dt

        self.head = (self.head + 1) % HISTORY
        self.hist_p[self.head] = self.p
        self.hist_v[self.head] = self.v

    # --- corrections

    def _fuse_sensors(self, dt: float, s: SensorData) -> None:
        prm = self.prm
        if s.baro_t >= 0 and s.baro_t > self.baro_seen:
            self.baro_seen = s.baro_t
            self._fuse(P + 2, s.baro_alt - self.p[2], prm.ekf_baro_noise ** 2)

        if s.gps_t >= 0 and s.gps_t > self.gps_seen:
            self.gps_seen = s.gps_t
            k = min(max(int(round((s.t - s.gps_t) / dt)), 0), HISTORY - 1)
            i = (self.head - k) % HISTORY   # the state when the fix was measured
            r_pos = (prm.ekf_gps_pos_noise_xy ** 2,) * 2 + (prm.ekf_gps_pos_noise_z ** 2,)
            for j in range(3):
                self._fuse(P + j, s.gps_pos[j] - self.hist_p[i, j], r_pos[j])
            for j in range(3):
                self._fuse(V + j, s.gps_vel[j] - self.hist_v[i, j], prm.ekf_gps_vel_noise ** 2)

        if s.mag_t >= 0 and s.mag_t > self.mag_seen:
            self.mag_seen = s.mag_t
            roll, pitch, yaw = _euler_of_R(q_to_R(self.q))
            innov = wrap_pi(yaw_from_mag(s.mag, roll, pitch, self.m_world) - yaw)
            self._fuse(TH + 2, innov, prm.ekf_mag_yaw_noise ** 2)

    def _fuse(self, i: int, innov: float, r: float) -> None:
        """Fuse a measurement of error-state element i (h = unit vector e_i)."""
        Ph = self.Pm[:, i].copy()
        S = Ph[i] + r
        if innov * innov > GATE * GATE * S:
            self.rejected += 1
            return
        K = Ph / S
        self.Pm -= np.outer(K, Ph)
        self.Pm = 0.5 * (self.Pm + self.Pm.T)
        dx = K * innov
        # inject the error into the nominal state, then the error is zero again
        self.p += dx[P:P + 3]
        self.v += dx[V:V + 3]
        self.q[:] = q_mul(q_exp(dx[TH:TH + 3]), self.q)
        self.q /= np.linalg.norm(self.q)
        self.bg += dx[BG:BG + 3]
        self.ba += dx[BA:BA + 3]
        # keep the history consistent for the next late GPS fix
        self.hist_p += dx[P:P + 3]
        self.hist_v += dx[V:V + 3]

    def sigma(self) -> np.ndarray:
        """1-sigma uncertainty of the 15 error states."""
        return np.sqrt(np.diag(self.Pm))
