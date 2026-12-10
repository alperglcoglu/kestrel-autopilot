"""Live mode: a simulation stepped from outside, flown with sticks.

The web server around it (pacing to wall-clock time, streaming to the browser) is
in kestrel.app. Like ``simulate.run`` this module wires sim and fc together; the FC
still only sees SensorData and the sticks, and only returns MotorCommand.
"""

import math
from dataclasses import replace

import numpy as np

from kestrel.fc.flight_controller import FlightController
from kestrel.fc.manual import ManualMode, Sticks
from kestrel.rotations import q_to_euler
from kestrel.sim.dynamics import Quadrotor
from kestrel.sim.environment import Environment, ForcePulse, TorquePulse
from kestrel.sim.params import VehicleParams
from kestrel.sim.sensors import MODELS, make_sensors
from kestrel.simulate import apply_change, fc_config_from
from kestrel.tools.export_viewer import COLUMNS, _num
from kestrel.tools.overrides import RunConfig, with_value
from kestrel.tools.tune import KNOBS as ALL_KNOBS

# Guidance only acts in MISSION mode, which live mode does not fly.
KNOBS = [k for k in ALL_KNOBS if not k.key.startswith("guidance.")]

FRAME_HZ = 50
MODES = {"angle": ManualMode.ANGLE, "position": ManualMode.POSITION}
GUST_N, GUST_S = 2.0, 0.5               # sideways push: force (N) and duration (s)
KICK_NM, KICK_S = 0.15, 0.1             # roll torque kick, as in hover_hold


class LiveSim:
    """The simulation, stepped from outside. No threads or clocks in here, so it is testable."""

    def __init__(self, config: RunConfig | None = None, dt: float = 0.001):
        self.dt = dt
        self.ticks_per_frame = int(round(1 / (FRAME_HZ * dt)))
        self.reset(config)

    def reset(self, config: RunConfig | None = None) -> None:
        self.cfg = config or getattr(self, "cfg", None) or RunConfig()
        self.env = Environment(disturbances=[])
        self.quad = Quadrotor(self.cfg.vehicle, self.env)
        self.sensors = make_sensors(self.cfg.sensors)
        nominal = replace(VehicleParams(), inertia=self.cfg.vehicle.inertia)
        self.fc = FlightController(fc_config_from(nominal, self.env, self.cfg.fc_mass),
                                   gains=self.cfg.gains, outer_div=self.cfg.fc_outer_div,
                                   estimator=self.cfg.fc_estimator)
        self.sticks = Sticks()
        self.mode = ManualMode.POSITION
        self.t = 0.0
        self.k = 0

    # --- inputs

    def set_sticks(self, roll=0.0, pitch=0.0, yaw=0.0, throttle=0.0) -> None:
        def clip(v):
            v = float(v)
            return 0.0 if not math.isfinite(v) else min(max(v, -1.0), 1.0)
        self.sticks = Sticks(clip(roll), clip(pitch), clip(yaw), clip(throttle))

    def set_mode(self, name: str) -> None:
        if name not in MODES:
            raise ValueError(f"unknown mode {name!r}; expected one of {sorted(MODES)}")
        self.mode = MODES[name]

    def set_knob(self, index: int, value: float) -> float:
        """Move tuning slider ``index`` (of KNOBS); returns the value now in effect."""
        if not 0 <= index < len(KNOBS):
            raise ValueError(f"no knob {index}")
        knob = KNOBS[index]
        value = float(value)
        if not math.isfinite(value):
            raise ValueError("value must be a finite number")
        value = min(max(value, knob.vmin), knob.vmax)
        self.cfg = knob.set(self.cfg, value)
        apply_change(knob.key, self.cfg, self.quad, self.fc, self.sensors)
        return knob.get(self.cfg)

    def set_sensors(self, model: str) -> None:
        """Switch between ideal and realistic sensors; restarts the flight (start-only setting)."""
        if model not in MODELS:
            raise ValueError(f"unknown sensor model {model!r}; expected one of {MODELS}")
        self.reset(with_value(self.cfg, "sensors.model", model))

    def disturb(self, kind: str) -> str:
        """Push the vehicle: a sideways gust (to its left) or a roll torque kick."""
        t = self.t
        if kind == "gust":
            yaw = q_to_euler(self.quad.q)[2]
            f = (-GUST_N * math.sin(yaw), GUST_N * math.cos(yaw), 0.0)
            d = ForcePulse(t, t + GUST_S, f, label=f"Gust {GUST_N:g} N")
        elif kind == "kick":
            d = TorquePulse(t, t + KICK_S, (KICK_NM, 0.0, 0.0), label="Torque kick")
        else:
            raise ValueError(f"unknown disturbance {kind!r}")
        # forget finished pulses so the list stays short in a long session
        self.env.disturbances[:] = [x for x in self.env.disturbances if x.t_end > t]
        self.env.disturbances.append(d)
        return d.label

    # --- stepping

    def step(self, n: int = 1) -> None:
        for _ in range(n):
            s = self.sensors.read(self.quad, self.t)
            cmd = self.fc.update_manual(self.dt, s, self.sticks, self.mode)
            self.quad.step(cmd.thrust, self.dt, self.t)
            self.k += 1
            self.t = self.k * self.dt

    def frame(self) -> list:
        """One viewer row (same 22 columns as export_viewer.COLUMNS)."""
        sp = self.fc.manual.sp
        if self.mode == ManualMode.POSITION:
            pos_sp = sp.position
            att_sp = q_to_euler(self.fc.pos_ctrl.q_sp)   # the tilt the position loop asks for
        else:
            pos_sp = (math.nan, math.nan, sp.position[2])
            att_sp = sp.attitude
        r = [self.t, *self.quad.pos, *self.quad.q, *self.quad.f,
             *np.degrees(q_to_euler(self.quad.q)), *np.degrees(att_sp), *pos_sp, -1]
        return [_num(v) for v in r]

    def info(self) -> dict:
        """Static facts and current knob values, sent to a browser when it connects."""
        return {"cols": COLUMNS, "f_max": float(self.cfg.vehicle.f_max), "hz": FRAME_HZ,
                "mode": self.mode.name.lower(), "sensors": self.cfg.sensors.model,
                "knobs": [{"label": k.label, "key": k.key, "min": k.vmin, "max": k.vmax,
                           "step": k.step, "value": k.get(self.cfg)} for k in KNOBS]}
