"""Scheduling: which loop runs at which rate.

The FC is called once per base tick (1 kHz). The rate loop runs every tick, the
altitude and attitude loops every ``outer_div`` ticks (250 Hz by default).
"""

import numpy as np

from kestrel.fc.control import (
    AltitudeController,
    AttitudeController,
    PositionController,
    RateController,
)
from kestrel.fc.estimator import make_estimator
from kestrel.fc.gains import Gains
from kestrel.fc.guidance import WaypointFollower
from kestrel.fc.interfaces import FCConfig, Mode, MotorCommand, SensorData, Setpoint
from kestrel.fc.manual import ManualControl, ManualMode, ManualParams, Sticks
from kestrel.fc.mixer import Mixer
from kestrel.rotations import euler_to_q


class FlightController:
    def __init__(self, cfg: FCConfig, gains: Gains | None = None, outer_div: int = 4,
                 estimator: str = "ideal"):
        gains = gains or Gains()
        self.outer_div = outer_div
        self.estimator = make_estimator(estimator, cfg, gains.estimator)
        self.rate_ctrl = RateController(cfg, gains.rate)
        self.att_ctrl = AttitudeController(gains.attitude)
        self.alt_ctrl = AltitudeController(cfg, gains.altitude)
        self.pos_ctrl = PositionController(cfg, gains.position)
        self.guidance = WaypointFollower(gains.guidance)
        self.manual = ManualControl(ManualParams())
        self.prev_mode = Mode.ATTITUDE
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
        self.pos_ctrl.set_gains(gains.position)
        self.guidance.set_params(gains.guidance)
        self.estimator.set_params(gains.estimator)

    def load_mission(self, waypoints) -> None:
        """Upload a waypoint list (as a ground station would before take-off)."""
        self.guidance.load(waypoints)

    def set_mass(self, mass: float) -> None:
        """The vehicle mass the FC believes in (used for the hover thrust)."""
        self.alt_ctrl.mass = mass
        self.pos_ctrl.set_mass(mass)

    def set_outer_div(self, outer_div: int) -> None:
        self.outer_div = outer_div

    def update_manual(self, dt: float, sensors: SensorData, sticks: Sticks,
                      mode: ManualMode) -> MotorCommand:
        """Fly from pilot sticks: they become a setpoint, then the normal cascade runs.

        The sticks are mapped with the previous tick's estimate (one tick old), so the
        estimator still runs exactly once per tick.
        """
        sp = self.manual.update(dt, sticks, mode, self.estimator.est)
        return self.update(dt, sensors, sp)

    def update(self, dt: float, sensors: SensorData, sp: Setpoint) -> MotorCommand:
        est = self.estimator.update(dt, sensors)

        if self.tick % self.outer_div == 0:
            dt_outer = dt * self.outer_div
            if sp.mode == Mode.MISSION:
                if self.prev_mode != Mode.MISSION:
                    self.guidance.start(est.position)
                pos_sp, vel_ff, acc_ff = self.guidance.update(dt_outer, est.position)
                self.thrust_sp, q_sp = self.pos_ctrl.update(
                    dt_outer, pos_sp, sp.attitude[2],
                    est.position, est.velocity, est.attitude, vel_ff, acc_ff)
            elif sp.mode == Mode.POSITION:
                self.thrust_sp, q_sp = self.pos_ctrl.update(
                    dt_outer, sp.position, sp.attitude[2],
                    est.position, est.velocity, est.attitude,
                    sp.velocity, sp.acceleration)
            else:
                self.thrust_sp = self.alt_ctrl.update(dt_outer, sp.altitude, est.position[2],
                                                      est.attitude)
                q_sp = euler_to_q(*sp.attitude)
            self.rate_sp = self.att_ctrl.update(dt_outer, q_sp, est.attitude)
            self.prev_mode = sp.mode

        torque = self.rate_ctrl.update(dt, self.rate_sp, est.rate)
        self.cmd.thrust[:] = self.mixer.mix(self.thrust_sp, torque)
        self.tick += 1
        return self.cmd
