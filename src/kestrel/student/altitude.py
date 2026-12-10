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
        self.kp = 4
        self.ki = 2

        self.integral = 0
        self.kv = 4 
        self.v_max = 1

    def update(self, dt: float, target: float, alt: float, vel: float) -> float:
        """Return the total thrust in newtons.

        dt      seconds since the last call (0.004)
        target  wanted altitude (m)
        alt     measured altitude (m)
        vel     measured vertical velocity (m/s), positive = going up
        """

        # 1. position error
        pos_err = target - alt

        # 2. target velocity = kp * position error, clipped to [-v_max, +v_max]
        target_vel = self.kp * pos_err
        target_vel = min(max(target_vel, -self.v_max), self.v_max)

        # 3. velocity error
        vel_err = target_vel - vel
       
        # 4. integral += velocity error * dt
        self.integral += vel_err * dt

        # 5. T = m*g + kv * velocity error + ki * integral
        T =(self.mass * self.g) + (self.kv * vel_err) + (self.ki * self.integral) 

        return T