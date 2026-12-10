"""The simulation loop: wires the world (sim) to the flight software (fc).

This is the only place that knows about both sides. Each base tick:

    sensors.read(true state) -> SensorData -> fc.update() -> MotorCommand -> quad.step()
"""

import numpy as np

from kestrel.fc.flight_controller import FlightController
from kestrel.fc.gains import Gains
from kestrel.fc.interfaces import FCConfig
from kestrel.rotations import q_to_euler
from kestrel.scenarios.scenario import Scenario
from kestrel.sim.dynamics import Quadrotor
from kestrel.sim.environment import Environment
from kestrel.sim.params import VehicleParams
from kestrel.sim.sensors import IdealSensors

LOG_KEYS = ["t", "pos", "z_sp", "q", "eul", "eul_sp", "w", "w_sp", "f"]


def fc_config_from(params: VehicleParams, env: Environment) -> FCConfig:
    """An FC that knows the vehicle exactly (no model mismatch yet)."""
    return FCConfig(mass=params.mass, inertia=params.inertia.copy(),
                    arm_length=params.arm_length, yaw_moment_coeff=params.yaw_moment_coeff,
                    f_max=params.f_max, gravity=env.gravity)


def run(scenario: Scenario, gains: Gains | None = None, dt=0.001, outer_div=4, params=None):
    """Run a scenario and return the log as a dict of numpy arrays (one row per tick)."""
    params = params or VehicleParams()
    env = Environment(disturbances=list(scenario.disturbances))
    quad = Quadrotor(params, env)
    sensors = IdealSensors()
    fc = FlightController(fc_config_from(params, env), gains=gains, outer_div=outer_div)

    log = {k: [] for k in LOG_KEYS}
    for k in range(int(round(scenario.duration / dt))):
        t = k * dt
        sp = scenario.setpoint(t)
        cmd = fc.update(dt, sensors.read(quad, t), sp)
        quad.step(cmd.thrust, dt, t)

        log["t"].append(t)
        log["pos"].append(quad.pos.copy())
        log["z_sp"].append(sp.altitude)
        log["q"].append(quad.q.copy())
        log["eul"].append(q_to_euler(quad.q))
        log["eul_sp"].append(sp.attitude)
        log["w"].append(quad.w.copy())
        log["w_sp"].append(fc.rate_sp.copy())
        log["f"].append(quad.f.copy())

    out = {k: np.array(v) for k, v in log.items()}
    out["f_max"] = params.f_max
    return out
