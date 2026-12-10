"""Guidance: turn a waypoint list into a moving position setpoint.

The setpoint (the "carrot") travels from waypoint to waypoint, and its velocity is
handed to the position controller as a feed-forward (and so is its acceleration).
Without it a P position loop chasing a point moving at v lags behind by v / Kp.

Along each segment the carrot follows a trapezoidal speed profile: it speeds up
with max_accel, cruises, and brakes so that it stops on the waypoint:

    v <= cruise_speed,   v <= v_prev + a dt,   v <= v_brake(d)   (d = distance left)

v_brake = sqrt(2 a d) is the continuous-time answer. Applied once per step it brakes
harder and harder near the end (up to 2a). The discrete version
    v_brake = -h + sqrt(h^2 + 2 a d),  h = a dt / 2
makes the speed drop by exactly a dt per step.

Without the braking part the vehicle reaches each corner at full speed and its
momentum carries it far outside the route.

    carrot ──► wp[0] ──► wp[1] ──► ...    next waypoint once the carrot sits on the
                                          current one and the vehicle is within the
                                          acceptance radius
"""

import numpy as np

from kestrel.fc.gains import GuidanceParams

MAX_WAYPOINTS = 32          # fixed capacity: no dynamic allocation on the MCU


class WaypointFollower:
    def __init__(self, params: GuidanceParams):
        self.waypoints = np.zeros((MAX_WAYPOINTS, 3))
        self.count = 0
        self.index = 0                      # waypoint being flown to; == count when done
        self.carrot = np.zeros(3)
        self.vel_ff = np.zeros(3)
        self.acc_ff = np.zeros(3)
        self.v = 0.0                        # carrot speed along the current segment
        self.set_params(params)

    def set_params(self, params: GuidanceParams):
        self.speed = params.cruise_speed
        self.accel = params.max_accel
        self.radius = params.acceptance_radius

    def load(self, waypoints):
        """Upload a mission (list of [x, y, z] in metres)."""
        n = len(waypoints)
        if n > MAX_WAYPOINTS:
            raise ValueError(f"mission has {n} waypoints, at most {MAX_WAYPOINTS} fit")
        self.waypoints[:n] = waypoints
        self.count = n
        self.index = 0

    @property
    def done(self) -> bool:
        return self.index >= self.count

    def start(self, pos):
        """Begin the mission from the current position."""
        self.carrot[:] = pos
        self.vel_ff[:] = 0.0
        self.acc_ff[:] = 0.0
        self.v = 0.0
        self.index = 0

    def update(self, dt, pos):
        if self.done:
            self.vel_ff[:] = 0.0
            self.acc_ff[:] = 0.0
            return self.carrot, self.vel_ff, self.acc_ff

        target = self.waypoints[self.index]
        d = target - self.carrot
        dist = np.linalg.norm(d)
        v_prev = self.v
        h = 0.5 * self.accel * dt
        v_brake = -h + np.sqrt(h * h + 2 * self.accel * dist)
        self.v = min(self.v + self.accel * dt, self.speed, v_brake)
        step = self.v * dt
        if dist > step:                     # move the carrot towards the waypoint
            direction = d / dist
            self.carrot += direction * step
            self.vel_ff[:] = direction * self.v
            self.acc_ff[:] = direction * (self.v - v_prev) / dt
        else:                               # carrot parked on the waypoint
            self.carrot[:] = target
            self.vel_ff[:] = 0.0
            self.acc_ff[:] = 0.0
            self.v = 0.0
            if np.linalg.norm(pos - target) < self.radius:
                self.index += 1
        return self.carrot, self.vel_ff, self.acc_ff
