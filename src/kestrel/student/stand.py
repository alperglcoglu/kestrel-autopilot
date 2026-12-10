"""Lab 2: the single-axis test stand.

Run it:      uv run kestrel lab stand
Compare:     uv run kestrel lab stand --fc both
With noise:  uv run kestrel lab stand --noise

The vehicle sits on a bar along its x axis (forward) and can only roll.
Positive roll = left side up. Angles are in radians (1 deg = 0.01745 rad).
update() is called 1000 times a second.
"""


class StandController:
    def __init__(self, inertia: float, arm: float, max_side_thrust: float,
                 hover_thrust: float):
        # What the flight controller knows about the vehicle:
        #   inertia          kg m^2, resistance to rolling (Ixx)
        #   arm              m, lever arm of each side's thrust about the bar
        #   max_side_thrust  N, one side (two motors) at full power
        #   hover_thrust     N, what left + right must add up to in flight (m * g)
        self.inertia = inertia
        self.arm = arm
        self.max_side_thrust = max_side_thrust
        self.hover_thrust = hover_thrust
        # Keep your gains and your state here, as fields.

    def update(self, dt: float, target: float, angle: float, rate: float):
        """Return (left, right): the thrust of each side in newtons.

        dt      seconds since the last call (0.001)
        target  wanted roll angle (rad)
        angle   measured roll angle (rad), positive = left side up
        rate    measured roll rate (rad/s), from the gyro
        """
        # Exercise 1: return equal thrusts, then make the left side a bit stronger.
        half = self.hover_thrust / 2
        return half, half
