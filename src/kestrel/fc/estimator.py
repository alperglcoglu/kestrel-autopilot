"""State estimation: sensors -> attitude, body rate, position, velocity (+ sensor biases).

Choose one with ``make_estimator(name, ...)``:

    ideal          reads the TRUE attitude from SensorData.ahrs_q and passes the other
                   sensors through: a reference to compare against, not a real estimator
    complementary  Euler-angle complementary filter + position/velocity complementary filter
    mahony         Mahony's filter (attitude + gyro bias) + the same position/velocity filter
    ekf            15-state error-state Kalman filter (see ekf.py)

Every estimator has ``update(dt, sensors) -> StateEstimate`` and keeps its state in
fixed-size fields (no allocation that grows), so it ports to C like the controllers.
"""

from dataclasses import dataclass, field

import numpy as np

from kestrel.fc.gains import EstimatorParams
from kestrel.fc.interfaces import FCConfig, SensorData
from kestrel.rotations import euler_to_q, q_exp, q_mul, q_to_R, wrap_pi

ESTIMATORS = ("ideal", "complementary", "mahony", "ekf")
HISTORY = 512                               # past states kept for late GPS fixes (ticks)


@dataclass
class StateEstimate:
    attitude: np.ndarray = field(default_factory=lambda: np.array([1.0, 0.0, 0.0, 0.0]))
    rate: np.ndarray = field(default_factory=lambda: np.zeros(3))      # body (rad/s)
    position: np.ndarray = field(default_factory=lambda: np.zeros(3))  # world (m)
    velocity: np.ndarray = field(default_factory=lambda: np.zeros(3))  # world (m/s)
    gyro_bias: np.ndarray = field(default_factory=lambda: np.zeros(3))   # rad/s, body
    accel_bias: np.ndarray = field(default_factory=lambda: np.zeros(3))  # m/s^2


class IdealEstimator:
    """Perfect knowledge: the reference every real estimator is compared with."""

    def __init__(self, cfg: FCConfig | None = None, params: EstimatorParams | None = None):
        self.est = StateEstimate()

    def set_params(self, params: EstimatorParams) -> None:
        pass

    def update(self, dt: float, s: SensorData) -> StateEstimate:
        self.est.attitude[:] = s.ahrs_q
        self.est.rate[:] = s.gyro
        self.est.position[:] = s.gps_pos
        self.est.position[2] = s.baro_alt
        self.est.velocity[:] = s.gps_vel
        return self.est


# --- helpers shared by the filters

def tilt_from_accel(a: np.ndarray) -> tuple[float, float]:
    """Roll and pitch if the accelerometer measured only gravity (vehicle not accelerating)."""
    roll = float(np.arctan2(a[1], a[2]))
    pitch = float(np.arctan2(-a[0], np.hypot(a[1], a[2])))
    return roll, pitch


def yaw_from_mag(m: np.ndarray, roll: float, pitch: float, m_world: np.ndarray) -> float:
    """Heading from the magnetometer, tilt-compensated with the given roll and pitch.

    Rotating the body reading by roll/pitch gives the field in a frame that differs
    from the world only by yaw; the angle between it and the known world field is yaw.
    """
    R_tilt = q_to_R(euler_to_q(roll, pitch, 0.0))
    level = R_tilt @ m
    return float(wrap_pi(np.arctan2(m_world[1], m_world[0]) - np.arctan2(level[1], level[0])))


class NavFilter:
    """Position and velocity: integrate the accelerometer, correct with GPS and baro.

    A third-order complementary filter per axis: a position error e corrects position
    (3w), velocity (3w^2) and an accelerometer offset (w^3), which puts all three
    poles at -w. GPS velocity corrects velocity directly. Late GPS fixes are compared
    with the state at their measurement time, taken from a ring buffer of past states.
    """

    def __init__(self, gravity: float, params: EstimatorParams):
        self.g = gravity
        self.set_params(params)
        self.p = np.zeros(3)
        self.v = np.zeros(3)
        self.acc_off = np.zeros(3)          # world-frame accelerometer offset
        self.hist_p = np.zeros((HISTORY, 3))
        self.hist_v = np.zeros((HISTORY, 3))
        self.head = 0
        self.last_gps_t = 0.0
        self.last_baro_t = 0.0
        self.gps_seen = -1.0
        self.baro_seen = -1.0

    def set_params(self, params: EstimatorParams) -> None:
        self.w_xy, self.w_z, self.kv = params.nav_w_xy, params.nav_w_z, params.nav_vel_gain

    def update(self, dt: float, s: SensorData, R: np.ndarray) -> None:
        a_w = R @ s.accel - np.array([0.0, 0.0, self.g]) - self.acc_off
        self.v += a_w * dt
        self.p += self.v * dt
        self.head = (self.head + 1) % HISTORY
        self.hist_p[self.head] = self.p
        self.hist_v[self.head] = self.v

        if s.baro_t >= 0 and s.baro_t > self.baro_seen:
            h = min(s.baro_t - self.last_baro_t, 0.2)
            self.baro_seen = self.last_baro_t = s.baro_t
            e, w = s.baro_alt - self.p[2], self.w_z
            self._correct(np.array([0, 0, 3 * w * h * e]), np.array([0, 0, 3 * w * w * h * e]))
            self.acc_off[2] -= w ** 3 * h * e

        if s.gps_t >= 0 and s.gps_t > self.gps_seen:
            h = min(s.gps_t - self.last_gps_t, 0.2)
            self.gps_seen = self.last_gps_t = s.gps_t
            k = min(max(int(round((s.t - s.gps_t) / dt)), 0), HISTORY - 1)
            i = (self.head - k) % HISTORY        # the state when the fix was measured
            e_p = s.gps_pos - self.hist_p[i]
            e_v = s.gps_vel - self.hist_v[i]
            w = self.w_xy
            dp = np.array([3 * w * h * e_p[0], 3 * w * h * e_p[1], 0.0])
            dv = np.array([3 * w * w * h * e_p[0], 3 * w * w * h * e_p[1], 0.0]) + self.kv * h * e_v
            self._correct(dp, dv)
            self.acc_off[0] -= w ** 3 * h * e_p[0]
            self.acc_off[1] -= w ** 3 * h * e_p[1]

    def _correct(self, dp: np.ndarray, dv: np.ndarray) -> None:
        """Shift the current state and its history, so a later fix sees consistent states."""
        self.p += dp
        self.v += dv
        self.hist_p += dp
        self.hist_v += dv


class ComplementaryAttitude:
    """Roll, pitch, yaw: gyro integrated, pulled towards accel (roll, pitch) and mag (yaw).

    angle = angle + rate*dt + dt/(tau+dt) * (measured - angle): a high-pass on the gyro
    and a low-pass on the accel/mag, both with time constant tau. No bias estimate:
    a constant gyro bias b leaves an angle error of about b * tau.
    """

    def __init__(self, cfg: FCConfig, params: EstimatorParams):
        self.m_world = cfg.mag_field
        self.set_params(params)
        self.eul = np.zeros(3)
        self.q = np.array([1.0, 0.0, 0.0, 0.0])
        self.bias = np.zeros(3)             # not estimated
        self.started = False

    def set_params(self, params: EstimatorParams) -> None:
        self.tau = params.cf_tau

    def update(self, dt: float, s: SensorData, down: np.ndarray) -> np.ndarray:
        """``down``: the accelerometer reading with the vehicle's own acceleration removed
        (or the raw reading), taken as the direction of gravity."""
        roll_m, pitch_m = tilt_from_accel(down)
        if not self.started:                # start from accel + mag, assumed at rest
            self.eul[:] = (roll_m, pitch_m, yaw_from_mag(s.mag, roll_m, pitch_m, self.m_world))
            self.started = True
        phi, theta, _ = self.eul
        p, q, r = s.gyro
        # body rates -> Euler angle rates (ZYX), singular at pitch = +-90 deg
        sp, cp, tt, ct = np.sin(phi), np.cos(phi), np.tan(theta), np.cos(theta)
        self.eul[0] += (p + sp * tt * q + cp * tt * r) * dt
        self.eul[1] += (cp * q - sp * r) * dt
        self.eul[2] += (sp * q + cp * r) / ct * dt
        a = dt / (self.tau + dt)
        self.eul[0] += a * (roll_m - self.eul[0])
        self.eul[1] += a * (pitch_m - self.eul[1])
        yaw_m = yaw_from_mag(s.mag, self.eul[0], self.eul[1], self.m_world)
        self.eul[2] = wrap_pi(self.eul[2] + a * wrap_pi(yaw_m - self.eul[2]))
        self.q[:] = euler_to_q(*self.eul)
        return self.q


class MahonyAttitude:
    """Mahony's explicit complementary filter on the rotation group, with gyro bias.

    The error e is the rotation that would line the estimated gravity direction up
    with the measured one (a cross product), plus a yaw error from the magnetometer
    about the world vertical. Then
        omega = gyro - b + kp * e        (rotate the estimate towards the measurement)
        b'    = -ki * e                  (a lasting error is learnt as gyro bias)
    R. Mahony, T. Hamel, J.-M. Pflimlin, IEEE TAC 2008.
    """

    def __init__(self, cfg: FCConfig, params: EstimatorParams):
        self.m_world = cfg.mag_field
        self.set_params(params)
        self.q = np.array([1.0, 0.0, 0.0, 0.0])
        self.bias = np.zeros(3)
        self.started = False

    def set_params(self, params: EstimatorParams) -> None:
        self.kp, self.ki = params.mahony_kp, params.mahony_ki

    def update(self, dt: float, s: SensorData, down: np.ndarray) -> np.ndarray:
        roll_m, pitch_m = tilt_from_accel(down)
        if not self.started:
            yaw = yaw_from_mag(s.mag, roll_m, pitch_m, self.m_world)
            self.q[:] = euler_to_q(roll_m, pitch_m, yaw)
            self.started = True
        R = q_to_R(self.q)
        up_est = R[2, :]                    # world z in body axes = R^T e_z
        n = np.linalg.norm(down)
        e = np.cross(down / n, up_est) if n > 1e-6 else np.zeros(3)
        # yaw from the magnetometer, tilt-compensated with the current estimate
        roll, pitch, yaw = _euler_of_R(R)
        e += wrap_pi(yaw_from_mag(s.mag, roll, pitch, self.m_world) - yaw) * up_est
        self.bias -= self.ki * e * dt
        omega = s.gyro - self.bias + self.kp * e
        self.q[:] = q_mul(self.q, q_exp(omega * dt))
        self.q /= np.linalg.norm(self.q)
        return self.q


def _euler_of_R(R: np.ndarray) -> tuple[float, float, float]:
    roll = float(np.arctan2(R[2, 1], R[2, 2]))
    pitch = float(np.arcsin(np.clip(-R[2, 0], -1.0, 1.0)))
    yaw = float(np.arctan2(R[1, 0], R[0, 0]))
    return roll, pitch, yaw


class FilterEstimator:
    """An attitude filter plus the position/velocity complementary filter.

    An accelerometer measures thrust and drag, not gravity: on a multirotor it reads
    "level" even while the vehicle tilts to accelerate. With ``acc_comp`` on, the
    vehicle's own acceleration (differentiated GPS velocity, low-passed) is removed
    from the reading first, which leaves gravity again (as PX4's attitude_estimator_q
    and ArduPilot's DCM do).
    """

    def __init__(self, attitude, cfg: FCConfig, params: EstimatorParams):
        self.att = attitude
        self.nav = NavFilter(cfg.gravity, params)
        self.est = StateEstimate()
        self.acc_motion = np.zeros(3)       # world, from GPS velocity
        self.prev_vel = np.zeros(3)
        self.prev_gps_t = -1.0
        self.set_params(params)

    def set_params(self, params: EstimatorParams) -> None:
        self.att.set_params(params)
        self.nav.set_params(params)
        self.acc_comp, self.acc_tau = params.acc_comp, params.acc_comp_tau

    def update(self, dt: float, s: SensorData) -> StateEstimate:
        if s.gps_t >= 0 and s.gps_t > self.prev_gps_t:
            if self.prev_gps_t >= 0:
                h = s.gps_t - self.prev_gps_t
                a = (s.gps_vel - self.prev_vel) / h
                self.acc_motion += h / (self.acc_tau + h) * (a - self.acc_motion)
            self.prev_vel[:] = s.gps_vel
            self.prev_gps_t = s.gps_t
        R_prev = q_to_R(self.att.q)
        down = s.accel - self.acc_comp * (R_prev.T @ self.acc_motion)
        q = self.att.update(dt, s, down)
        self.nav.update(dt, s, q_to_R(q))
        e = self.est
        e.attitude[:] = q
        e.rate[:] = s.gyro - self.att.bias
        e.position[:] = self.nav.p
        e.velocity[:] = self.nav.v
        e.gyro_bias[:] = self.att.bias
        e.accel_bias[:] = self.nav.acc_off
        return e


def make_estimator(name: str, cfg: FCConfig, params: EstimatorParams):
    if name == "ideal":
        return IdealEstimator()
    if name == "complementary":
        return FilterEstimator(ComplementaryAttitude(cfg, params), cfg, params)
    if name == "mahony":
        return FilterEstimator(MahonyAttitude(cfg, params), cfg, params)
    if name == "ekf":
        from kestrel.fc.ekf import Ekf
        return Ekf(cfg, params)
    raise ValueError(f"unknown estimator {name!r}; expected one of {ESTIMATORS}")
