"""Cascaded controllers: altitude -> attitude -> rate.

    altitude PID (250 Hz) -> total thrust
    attitude P   (250 Hz) -> body rate setpoint
    rate PID    (1000 Hz) -> body torque
"""

import numpy as np

from kestrel.fc.gains import AltitudeGains, AttitudeGains, RateGains
from kestrel.fc.interfaces import FCConfig
from kestrel.rotations import q_conj, q_mul


class PID:
    """Vector PID with derivative on measurement and integrator clamping (anti-windup).

    Derivative on measurement avoids the "derivative kick" when the setpoint jumps.
    """

    def __init__(self, n, kp, ki, kd, i_lim):
        self.kp = np.zeros(n)
        self.ki = np.zeros(n)
        self.kd = np.zeros(n)
        self.i_lim = 0.0
        self.integ = np.zeros(n)
        self.prev_meas = np.zeros(n)
        self.initialized = False
        self.set_gains(kp, ki, kd, i_lim)

    def set_gains(self, kp, ki, kd, i_lim):
        """Change gains in place (also in flight). The integrator state is kept as is,
        so a change of ki makes the I term jump by (ki_new - ki_old) * integ."""
        self.kp[:] = kp
        self.ki[:] = ki
        self.kd[:] = kd
        self.i_lim = i_lim

    def update(self, dt, sp, meas):
        err = sp - meas
        if not self.initialized:              # first call: no derivative yet
            self.prev_meas[:] = meas
            self.initialized = True
        self.integ = np.clip(self.integ + err * dt, -self.i_lim, self.i_lim)
        d_meas = (meas - self.prev_meas) / dt
        self.prev_meas[:] = meas
        return self.kp * err + self.ki * self.integ - self.kd * d_meas


class RateController:
    """Body-rate loop. The PID output is an angular acceleration, turned into torque by I."""

    def __init__(self, cfg: FCConfig, gains: RateGains):
        self.inertia = cfg.inertia
        self.pid = PID(3, kp=gains.kp, ki=gains.ki, kd=gains.kd, i_lim=gains.i_limit)

    def set_gains(self, gains: RateGains):
        self.pid.set_gains(gains.kp, gains.ki, gains.kd, gains.i_limit)

    def update(self, dt, rate_sp, rate):
        ang_acc = self.pid.update(dt, rate_sp, rate)
        return self.inertia @ ang_acc


class AttitudeController:
    """P control on the quaternion error -> body rate setpoint."""

    def __init__(self, gains: AttitudeGains):
        self.kp = np.zeros(3)
        self.rate_lim = np.zeros(3)
        self.set_gains(gains)

    def set_gains(self, gains: AttitudeGains):
        self.kp[:] = gains.kp
        self.rate_lim[:] = np.radians(gains.rate_limit_dps)

    def update(self, dt, q_sp, q):
        q_err = q_mul(q_conj(q), q_sp)       # error expressed in the body frame
        if q_err[0] < 0:                     # take the short way round
            q_err = -q_err
        # For small angles the vector part of q_err is half the rotation angle.
        rate_sp = 2 * self.kp * q_err[1:]
        return np.clip(rate_sp, -self.rate_lim, self.rate_lim)


class AltitudeController:
    """Altitude PID -> total thrust, with tilt compensation."""

    def __init__(self, cfg: FCConfig, gains: AltitudeGains):
        self.mass = cfg.mass
        self.g = cfg.gravity
        self.pid = PID(1, kp=gains.kp, ki=gains.ki, kd=gains.kd, i_lim=gains.i_limit)
        self._sp = np.zeros(1)
        self._meas = np.zeros(1)

    def set_gains(self, gains: AltitudeGains):
        self.pid.set_gains(gains.kp, gains.ki, gains.kd, gains.i_limit)

    def update(self, dt, z_sp, z, q):
        self._sp[0] = z_sp
        self._meas[0] = z
        acc_cmd = self.pid.update(dt, self._sp, self._meas)[0]
        # R[2,2] of the attitude: the vertical share of body-z thrust. Floored at 0.5.
        w, x, y, zq = q
        tilt = max(1 - 2 * (x * x + y * y), 0.5)
        return self.mass * (self.g + acc_cmd) / tilt
