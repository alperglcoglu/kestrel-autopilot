"""Scheduling: which loop runs at which rate.

The FC is called once per base tick (1 kHz). The rate loop runs every tick, the
altitude and attitude loops every ``outer_div`` ticks (250 Hz by default).
"""

import numpy as np

from kestrel.fc.control import AltitudeController, AttitudeController, RateController
from kestrel.fc.estimator import IdealEstimator
from kestrel.fc.gains import Gains
from kestrel.fc.interfaces import FCConfig, MotorCommand, SensorData, Setpoint
from kestrel.fc.mixer import Mixer
from kestrel.rotations import euler_to_q


class FlightController:
    def __init__(self, cfg: FCConfig, gains: Gains | None = None, outer_div: int = 4):
        gains = gains or Gains()
        self.outer_div = outer_div
        self.estimator = IdealEstimator()
        self.rate_ctrl = RateController(cfg, gains.rate)
        self.att_ctrl = AttitudeController(gains.attitude)
        self.alt_ctrl = AltitudeController(cfg, gains.altitude)
        self.mixer = Mixer(cfg)
        self.tick = 0
        # Internal setpoints, kept as fields so they can be logged.
        self.thrust_sp = 0.0
        self.rate_sp = np.zeros(3)
        self.cmd = MotorCommand()

    # --- runtime parameter changes (like a ground station editing parameters in flight)

    def set_gains(self, gains: Gains) -> None:
        self.rate_ctrl.set_gains(gains.rate)
        self.att_ctrl.set_gains(gains.attitude)
        self.alt_ctrl.set_gains(gains.altitude)

    def set_mass(self, mass: float) -> None:
        """The vehicle mass the FC believes in (used for the hover thrust)."""
        self.alt_ctrl.mass = mass

    def set_outer_div(self, outer_div: int) -> None:
        self.outer_div = outer_div

    def update(self, dt: float, sensors: SensorData, sp: Setpoint) -> MotorCommand:
        est = self.estimator.update(dt, sensors)

        if self.tick % self.outer_div == 0:
            dt_outer = dt * self.outer_div
            self.thrust_sp = self.alt_ctrl.update(dt_outer, sp.altitude, est.position[2],
                                                  est.attitude)
            self.rate_sp = self.att_ctrl.update(dt_outer, euler_to_q(*sp.attitude),
                                                est.attitude)

        torque = self.rate_ctrl.update(dt, self.rate_sp, est.rate)
        self.cmd.thrust[:] = self.mixer.mix(self.thrust_sp, torque)
        self.tick += 1
        return self.cmd
