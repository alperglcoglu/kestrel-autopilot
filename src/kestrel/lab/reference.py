"""Reference solutions for the labs. Try the lab yourself before reading this file."""


def _clip(x: float, lo: float, hi: float) -> float:
    return min(max(x, lo), hi)


class RefAltitudeController:
    """Cascade: altitude error -> velocity target -> thrust.

        v_target = kp * (target - alt), limited to +-v_max
        thrust   = m * (g + kv * (v_target - vel) + ki * integral(v_target - vel))

    The outer P loop turns a 1 m step into "climb at v_max", so the inner loop
    only ever sees small velocity errors and its integral does not wind up. The
    integral learns the thrust the hover feed-forward (m * g) gets wrong, e.g.
    after a payload is hooked on. A single PID on the altitude error cannot do
    both: an integral strong enough to carry the payload overshoots every step.
    """

    def __init__(self, mass: float, g: float, max_thrust: float):
        self.mass, self.g, self.max_thrust = mass, g, max_thrust
        self.kp = 2.0                  # 1/s:   altitude error -> velocity target
        self.v_max = 1.5               # m/s:   climb / descent limit
        self.kv = 6.0                  # 1/s:   velocity error -> acceleration
        self.ki = 4.0                  # 1/s^2: integral of the velocity error
        self.i_max = 4.0 / self.ki     # integral limit: +-4 m/s^2, ~40 % of g
        self.integral = 0.0

    def update(self, dt: float, target: float, alt: float, vel: float) -> float:
        v_target = _clip(self.kp * (target - alt), -self.v_max, self.v_max)
        ev = v_target - vel
        self.integral = _clip(self.integral + ev * dt, -self.i_max, self.i_max)
        thrust = self.mass * (self.g + self.kv * ev + self.ki * self.integral)
        return _clip(thrust, 0.0, self.max_thrust)


class RefStandController:
    """Cascade on the roll axis, then a mixer.

        rate_target = ka * (target - angle), limited to +-rate_max
        torque      = inertia * (kr * (rate_target - rate) + ki * integral(rate_target - rate))
        left, right = hover / 2 +- torque / (2 * arm)

    The same structure as the altitude lab, one level down: angle -> rate -> torque.
    The mixer shares the torque between the two sides, so their sum stays at the
    hover thrust.
    """

    def __init__(self, inertia: float, arm: float, max_side_thrust: float, hover_thrust: float):
        self.inertia, self.arm = inertia, arm
        self.max_side_thrust, self.hover_thrust = max_side_thrust, hover_thrust
        self.ka = 10.0                 # 1/s:   angle error -> rate target
        self.rate_max = 8.0            # rad/s: ~460 deg/s
        self.kr = 60.0                 # 1/s:   rate error -> angular acceleration
        self.ki = 400.0                # 1/s^2: integral of the rate error
        self.i_max = 0.05              # rad:   integral limit (~200 rad/s^2 of correction)
        self.integral = 0.0

    def update(self, dt: float, target: float, angle: float, rate: float):
        rate_target = _clip(self.ka * (target - angle), -self.rate_max, self.rate_max)
        er = rate_target - rate
        self.integral = _clip(self.integral + er * dt, -self.i_max, self.i_max)
        torque = self.inertia * (self.kr * er + self.ki * self.integral)
        diff = torque / (2 * self.arm)                 # each side's share of the torque
        base = self.hover_thrust / 2
        return (_clip(base + diff, 0.0, self.max_side_thrust),
                _clip(base - diff, 0.0, self.max_side_thrust))
