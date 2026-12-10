"""Lab 1: hold an altitude with one number, the total thrust.

Run it:      uv run kestrel lab altitude
Compare:     uv run kestrel lab altitude --fc both
With noise:  uv run kestrel lab altitude --noise

The vehicle can only move up and down. update() is called 250 times a second.
"""


class AltitudeController:
    def __init__(self, mass: float, g: float, max_thrust: float):
        # What the flight controller knows about the vehicle:
        #   mass        kg, as configured (the real vehicle may be heavier!)
        #   g           9.81 m/s^2
        #   max_thrust  N, the four motors at full power
        self.mass = mass
        self.g = g
        self.max_thrust = max_thrust
        # Keep your gains and your state (memory between calls) here, as fields.

    def update(self, dt: float, target: float, alt: float, vel: float) -> float:
        """Return the total thrust in newtons.

        dt      seconds since the last call (0.004)
        target  wanted altitude (m)
        alt     measured altitude (m)
        vel     measured vertical velocity (m/s), positive = going up
        """
        # Exercise 1: return a constant, e.g. 10.0, and look at the plot. Then 9.81.
        return 0.0
