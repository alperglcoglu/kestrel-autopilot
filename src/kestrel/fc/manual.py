"""Pilot sticks -> setpoint (what an RC receiver input stage does on a real FC).

Sticks are normalised to [-1, 1] in the usual "Mode 2" sense:

    roll     +1 = right        pitch    +1 = forward
    yaw      +1 = turn right   throttle +1 = climb

Two flight modes, both with altitude hold on the throttle stick:

    ANGLE     roll/pitch sticks command tilt angles directly (ATTITUDE mode).
    POSITION  roll/pitch sticks command a horizontal speed in the heading frame; the
              position setpoint moves with that speed and stops when the sticks centre,
              so the vehicle holds its place on release (POSITION mode). The commanded
              speed changes at a limited acceleration, so the setpoint speeds up and
              brakes smoothly instead of stopping dead when a stick is released.

The setpoint never runs more than ``leash`` metres ahead of the vehicle, so a vehicle
that cannot keep up (or sits on the ground) does not build up a large error.
Fixed-size state only, so it maps directly to C.
"""

from dataclasses import dataclass
from enum import IntEnum

import numpy as np

from kestrel.fc.interfaces import Mode, Setpoint
from kestrel.rotations import q_to_euler


class ManualMode(IntEnum):
    ANGLE = 0
    POSITION = 1


@dataclass
class Sticks:
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0
    throttle: float = 0.0


@dataclass(frozen=True)
class ManualParams:
    max_tilt_deg: float = 30.0              # ANGLE: full stick -> this roll / pitch
    max_yaw_rate_dps: float = 120.0         # full yaw stick
    # Stick speeds stay below the position controller's limits (3, 2 and 1.5 m/s) so
    # its P term still has room to correct a lag; at the limit the vehicle falls behind.
    max_climb: float = 1.5                  # m/s, full throttle up
    max_descent: float = 1.0                # m/s, full throttle down
    max_speed_xy: float = 2.5               # m/s, POSITION: full roll / pitch stick
    max_accel_xy: float = 3.0               # m/s^2, how fast the commanded speed may change
    max_accel_z: float = 3.0                # m/s^2
    deadband: float = 0.05                  # stick travel around centre that reads as 0
    leash: float = 1.0                      # m, max setpoint lead over the vehicle
    takeoff_altitude: float = 1.0           # m, altitude setpoint when starting on the ground
    max_altitude: float = 50.0              # m


def _deadband(x: float, db: float) -> float:
    """Zero inside the deadband, rescaled so full stick is still 1."""
    x = min(max(float(x), -1.0), 1.0)
    if abs(x) <= db:
        return 0.0
    return (x - np.copysign(db, x)) / (1.0 - db)


def _slew(x: float, target: float, step: float) -> float:
    """Move x towards target by at most step."""
    return x + min(max(target - x, -step), step)


def _lead(sp: float, delta: float, actual: float, leash: float) -> float:
    """Move sp by delta, but not further than leash from actual (never pulls sp back)."""
    new = sp + delta
    return min(max(new, min(sp, actual - leash)), max(sp, actual + leash))


class ManualControl:
    def __init__(self, params: ManualParams):
        self.params = params
        self.sp = Setpoint()
        self.mode = -1                      # no mode yet: the first update resets
        self._prev = np.zeros(3)            # setpoint position one tick ago
        self.vel_cmd = np.zeros(3)          # stick speed after the acceleration limit

    def reset(self, est) -> None:
        """Start from where the vehicle is now (on mode change / first input)."""
        p = self.params
        self.sp.position[:] = est.position
        if est.position[2] < 0.05:          # on the ground: take off to a safe height
            self.sp.position[2] = p.takeoff_altitude
        self.sp.attitude[:] = (0.0, 0.0, q_to_euler(est.attitude)[2])
        self.sp.velocity[:] = 0.0
        self.sp.acceleration[:] = 0.0
        self.vel_cmd[:] = 0.0

    def update(self, dt: float, sticks: Sticks, mode: ManualMode, est) -> Setpoint:
        p, sp = self.params, self.sp
        if mode != self.mode:
            self.reset(est)
            self.mode = mode
        r, pi = _deadband(sticks.roll, p.deadband), _deadband(sticks.pitch, p.deadband)
        y, th = _deadband(sticks.yaw, p.deadband), _deadband(sticks.throttle, p.deadband)

        # yaw: stick right = clockwise seen from above = yaw angle decreases
        yaw = sp.attitude[2] - y * np.radians(p.max_yaw_rate_dps) * dt
        yaw = (yaw + np.pi) % (2 * np.pi) - np.pi

        # altitude: integrate the (acceleration-limited) climb rate
        self._prev[:] = sp.position
        vz_old = self.vel_cmd[2]
        climb = th * (p.max_climb if th > 0 else p.max_descent)
        self.vel_cmd[2] = _slew(self.vel_cmd[2], climb, p.max_accel_z * dt)
        z = _lead(sp.position[2], self.vel_cmd[2] * dt, est.position[2], p.leash)
        sp.position[2] = min(max(z, 0.0), p.max_altitude)

        if mode == ManualMode.ANGLE:
            sp.mode = Mode.ATTITUDE
            tilt = np.radians(p.max_tilt_deg)
            # +roll tilts the thrust to the right (-y), +pitch tilts it forward (+x)
            sp.attitude[:] = (r * tilt, pi * tilt, yaw)
            sp.velocity[:] = 0.0
            sp.acceleration[:] = 0.0
            self.vel_cmd[:2] = 0.0
        else:
            sp.mode = Mode.POSITION
            sp.attitude[:] = (0.0, 0.0, yaw)
            # heading frame: forward = +x_b, right = -y_b; rotate by yaw into the world
            fwd, left = pi * p.max_speed_xy, -r * p.max_speed_xy
            c, s = np.cos(yaw), np.sin(yaw)
            vx, vy = c * fwd - s * left, s * fwd + c * left
            # limit the change of the xy speed command as a vector (keeps its direction)
            dvx, dvy = vx - self.vel_cmd[0], vy - self.vel_cmd[1]
            dv, dv_max = np.hypot(dvx, dvy), p.max_accel_xy * dt
            if dv > dv_max:
                dvx, dvy = dvx * dv_max / dv, dvy * dv_max / dv
            self.vel_cmd[0] += dvx
            self.vel_cmd[1] += dvy
            # acceleration feed-forward: the velocity loop then needs no error to brake
            sp.acceleration[:] = (dvx / dt, dvy / dt, (self.vel_cmd[2] - vz_old) / dt)
            sp.position[0] = _lead(sp.position[0], self.vel_cmd[0] * dt, est.position[0], p.leash)
            sp.position[1] = _lead(sp.position[1], self.vel_cmd[1] * dt, est.position[1], p.leash)
            # feed-forward = how fast the setpoint really moved (0 when the leash holds it)
            sp.velocity[:] = (sp.position - self._prev) / dt
        return sp
