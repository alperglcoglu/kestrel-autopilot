# Kestrel: a quadrotor autopilot built from scratch

Kestrel is a learning project: a quadrotor flight stack written layer by layer
(control, estimation, guidance, path planning, mission) and flown entirely in
simulation. The flight-controller part is written so that it can later be ported
to C and run on an STM32 (first hardware-in-the-loop, then a small brushed drone).

> A GIF of the 3D viewer will go here.

## Architecture

```
            ┌──────────────── kestrel.sim (the world) ────────────────┐
            │  dynamics.py   6-DOF rigid body, motors, airframe        │
            │  environment   gravity, disturbances, ground, mag field  │
            │  sensors.py    true state -> SensorData (ideal for now)  │
            └───────────────┬──────────────────────────▲──────────────┘
                 SensorData │                          │ MotorCommand (N per motor)
            ┌───────────────▼──────────────────────────┴──────────────┐
            │  kestrel.fc (flight controller, future C / STM32 code)   │
            │  estimator -> altitude / attitude / rate control -> mixer│
            └──────────────────────────▲──────────────────────────────┘
                                       │ Setpoint
                              kestrel.scenarios
```

`kestrel.fc` never imports `kestrel.sim` (a test enforces it). The only input from
the world is `SensorData`, the only output is `MotorCommand`. That line is where
the microcontroller boundary, and later the HIL link, will be.
See [docs/01-architecture.md](docs/01-architecture.md).

## Getting started

Requires [uv](https://docs.astral.sh/uv/).

```bash
uv sync
uv run kestrel run --scenario basic_steps
```

This prints a step-response report (rise, overshoot, settling, RMS error) and
writes to `out/`:

* `basic_steps.png`: position, attitude, body rates and motor forces over time,
* `basic_steps_log.json`: the 50 Hz flight log,
* `viewer.html`: a self-contained 3D replay (three.js); open it in a browser.

Tuning experiments, without editing code:

```bash
uv run kestrel list                                  # scenarios and tunable parameters
uv run kestrel run --set rate.kp=20,20,8 --json      # override from the start, JSON report
uv run kestrel run --at 4.5:rate.kd=0                # change a parameter in flight at t = 4.5 s
uv run kestrel run --at 8:vehicle.mass=0.8           # drop a payload; the FC is not told
uv run kestrel compare --set attitude.kp=8,8,2.8     # default vs variant, side by side
```

Or tune by hand: `uv run kestrel tune` opens a window with sliders for the main gains,
the loop rate and the masses. The scenario re-runs when you release a slider (~1.5 s),
the default run stays as a grey reference, and the matching `--set` command is printed.

Tests and lint:

```bash
uv run pytest
uv run ruff check .
```

## Project layout

```
src/kestrel/
  rotations.py         quaternion / Euler helpers (shared, pure math)
  simulate.py          the loop that connects sim and fc
  cli.py               `kestrel run ...`
  sim/                 the world: dynamics, environment, sensors, vehicle params
  fc/                  flight controller: interfaces, gains, estimator, control, mixer, scheduler
  scenarios/           Scenario structure + scenarios (basic_steps)
  tools/               metrics, parameter overrides, plots, viewer export (+ viewer_template.html)
tests/                 regression, architecture and export tests
docs/                  one short write-up per step, references
```

## Conventions

* World frame: x, y horizontal, **z up**. Body frame: x forward, y left, z up.
  Thrust acts along body +z.
* Quaternions are `[w, x, y, z]` and rotate body -> world.
* SI units. Angles are radians in code, degrees in logs and plots.
* Motors: X layout, PX4 numbering: M1 front-right (CCW), M2 rear-left (CCW),
  M3 front-left (CW), M4 rear-right (CW).
* Viewer axes: three.js `(X, Y, Z) = (x, z, -y)`, quaternion `(qx, qz, -qy, qw)`.

## Results

`basic_steps`: take-off to 1 m, roll 15°, pitch −10°, yaw 45°, torque kick at 9 s.
Ideal sensors, no position control yet.

| Check | Rise (90 %) | Overshoot | Settling (2 %) | RMS error |
|---|---|---|---|---|
| Altitude 1 m | 1200 ms | 18.9 % | > 2500 ms | 0.467 m |
| Roll 15° | 261 ms | 3.8 % | 540 ms | 5.037 ° |
| Pitch −10° | 261 ms | 3.8 % | 540 ms | 3.357 ° |
| Yaw 45° | 664 ms | 1.2 % | 837 ms | 11.756 ° |

Metric definitions: [docs/02-scenarios-and-metrics.md](docs/02-scenarios-and-metrics.md).

## Roadmap

**Phase 1: simulator foundation and control**

- [x] 1. Refactor into `sim` / `fc` architecture with a regression test
- [x] 2. Scenario structure and automatic metric report
- [ ] 3. Position control (position P -> velocity PID -> attitude + thrust)
- [ ] 4. Waypoint following, waypoints and setpoint drawn in the viewer
- [ ] 5. Sensor models: IMU, barometer, GPS, magnetometer
- [ ] 6. Estimation: complementary filter -> Mahony -> EKF
- [ ] 7. Wind and parameter uncertainty
- [ ] 8. Robustness: Monte Carlo runs
- [ ] 9. Mixer saturation handling (yaw de-prioritisation / airmode-like)

**Phase 2: upper layers**

- [ ] 10. Trajectory generation (jerk-limited, then minimum snap)
- [ ] 11. Map and obstacles, collision checking
- [ ] 12. Path planning: A*, then RRT*
- [ ] 13. Battery model and link loss
- [ ] 14. Mission state machine with failsafes

**Phase 3: real tools and embedded port**

- [ ] 15. Devcontainer, PX4 SITL + Gazebo comparison
- [ ] 16. Embedded readiness: fixed-rate discrete time, float32, latency, quantisation
- [ ] 17. Port `fc/` to C and compare against Python
- [ ] 18. HIL: physics on the PC, controller on an STM32F407 over UART

## References

See [docs/references.md](docs/references.md).

## License

[MIT](LICENSE)
