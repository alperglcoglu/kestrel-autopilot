"""The simulation loop: wires the world (sim) to the flight software (fc).

This is the only place that knows about both sides. Each base tick:

    [apply due parameter changes]
    sensors.read(true state) -> SensorData -> fc.update() -> MotorCommand -> quad.step()
"""

from dataclasses import replace

import numpy as np

from kestrel.fc.flight_controller import FlightController
from kestrel.fc.interfaces import FCConfig, Mode
from kestrel.rotations import q_to_euler
from kestrel.scenarios.scenario import Scenario
from kestrel.sim.dynamics import Quadrotor
from kestrel.sim.environment import Environment
from kestrel.sim.params import VehicleParams
from kestrel.sim.sensors import make_sensors, true_specific_force
from kestrel.tools.overrides import ParamChange, RunConfig, with_value

LOG_KEYS = ["t", "pos", "pos_sp", "z_sp", "vel", "vel_sp", "wp_idx", "q", "eul", "eul_sp", "w",
            "w_sp", "f"]
# What the FC was given (to compare with the truth above), plus the true specific force.
SENSOR_KEYS = ["gyro", "accel", "accel_true", "mag", "baro", "gps_pos", "gps_vel"]
# What the FC's estimator believed (after its update for that tick).
EST_KEYS = ["est_pos", "est_vel", "est_q", "est_gyro_bias"]


def fc_config_from(params: VehicleParams, env: Environment, mass: float) -> FCConfig:
    """The FC's model of the vehicle: geometry from params, mass as the FC believes it."""
    return FCConfig(mass=mass, inertia=params.inertia.copy(),
                    arm_length=params.arm_length, yaw_moment_coeff=params.yaw_moment_coeff,
                    f_max=params.f_max, gravity=env.gravity, mag_field=env.mag_field.copy())


def apply_change(key: str, cfg: RunConfig, quad: Quadrotor, fc: FlightController,
                 sensors=None) -> None:
    """Hand a changed parameter to whichever side owns it."""
    group = key.split(".", 1)[0]
    if group == "vehicle":
        quad.set_params(cfg.vehicle)
    elif group == "sensors":
        if sensors is not None:
            sensors.set_params(cfg.sensors)
    elif key == "fc.mass":
        fc.set_mass(cfg.fc_mass)
    elif key == "fc.outer_div":
        fc.set_outer_div(cfg.fc_outer_div)
    else:
        fc.set_gains(cfg.gains)


def run(scenario: Scenario, config: RunConfig | None = None,
        changes: tuple[ParamChange, ...] = (), dt=0.001):
    """Run a scenario and return the log as a dict of numpy arrays (one row per tick).

    ``config`` sets the starting values, ``changes`` are applied in flight at their time.
    """
    cfg = config or RunConfig()
    env = Environment(disturbances=list(scenario.disturbances))
    quad = Quadrotor(cfg.vehicle, env)
    sensors = make_sensors(cfg.sensors)
    # The FC's geometry model is the nominal vehicle, not the (possibly modified) true one.
    nominal = replace(VehicleParams(), inertia=cfg.vehicle.inertia)
    fc = FlightController(fc_config_from(nominal, env, cfg.fc_mass), gains=cfg.gains,
                          outer_div=cfg.fc_outer_div, estimator=cfg.fc_estimator)
    if scenario.mission:
        fc.load_mission(scenario.mission)
    pending = sorted(changes, key=lambda c: c.t)

    log = {k: [] for k in LOG_KEYS + SENSOR_KEYS + EST_KEYS}
    for k in range(int(round(scenario.duration / dt))):
        t = k * dt
        while pending and pending[0].t <= t + 1e-9:
            c = pending.pop(0)
            cfg = with_value(cfg, c.key, c.value)
            apply_change(c.key, cfg, quad, fc, sensors)

        sp = scenario.setpoint(t)
        meas = sensors.read(quad, t)
        cmd = fc.update(dt, meas, sp)
        # sensors were read before the step: log them with the state they measured
        log["gyro"].append(meas.gyro)
        log["accel"].append(meas.accel)
        log["accel_true"].append(true_specific_force(quad))
        log["mag"].append(meas.mag)
        log["baro"].append(meas.baro_alt)
        log["gps_pos"].append(meas.gps_pos)
        log["gps_vel"].append(meas.gps_vel)
        est = fc.estimator.est
        log["est_pos"].append(est.position.copy())
        log["est_vel"].append(est.velocity.copy())
        log["est_q"].append(est.attitude.copy())
        log["est_gyro_bias"].append(est.gyro_bias.copy())
        # the truth at the same instant (before the step), for estimation errors
        log.setdefault("true_pos", []).append(quad.pos.copy())
        log.setdefault("true_vel", []).append(quad.vel.copy())
        log.setdefault("true_q", []).append(quad.q.copy())
        if hasattr(sensors, "gyro_bias"):
            log.setdefault("true_gyro_bias", []).append(sensors.gyro_bias.copy())
        quad.step(cmd.thrust, dt, t)

        log["t"].append(t)
        log["pos"].append(quad.pos.copy())
        # x, y setpoints only exist in POSITION / MISSION mode
        if sp.mode == Mode.MISSION:
            pos_sp = fc.guidance.carrot.copy()
        elif sp.mode == Mode.POSITION:
            pos_sp = sp.position
        else:
            pos_sp = np.array([np.nan, np.nan, sp.altitude])
        pos_mode = sp.mode != Mode.ATTITUDE
        log["pos_sp"].append(pos_sp)
        log["z_sp"].append(pos_sp[2])
        log["vel"].append(quad.vel.copy())
        log["vel_sp"].append(fc.pos_ctrl.vel_sp.copy() if pos_mode else np.full(3, np.nan))
        log["wp_idx"].append(fc.guidance.index if sp.mode == Mode.MISSION else -1)
        log["q"].append(quad.q.copy())
        log["eul"].append(q_to_euler(quad.q))
        log["eul_sp"].append(sp.attitude)
        log["w"].append(quad.w.copy())
        log["w_sp"].append(fc.rate_sp.copy())
        log["f"].append(quad.f.copy())

    out = {k: np.array(v) for k, v in log.items()}
    out["f_max"] = cfg.vehicle.f_max
    out["waypoints"] = np.array(scenario.mission, dtype=float).reshape(-1, 3)
    out["acceptance_radius"] = cfg.gains.guidance.acceptance_radius
    out["sensor_model"] = cfg.sensors.model
    out["estimator"] = cfg.fc_estimator
    return out
