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
            │  estimator -> guidance -> position | altitude            │
            │  -> attitude -> rate -> mixer                            │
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
uv run kestrel
```

This is the only command to remember. It opens the **studio** in the browser:
pick a scenario, change any parameter (each one is listed with its default and a
one-line explanation), schedule changes during the flight, or click one of the
ready-made experiments. Run, compare with the defaults or compare all estimators;
the metric tables, plots and a 3D replay appear on the same page, together with
the equivalent command line. "Fly it live" opens the real-time simulator with the
same settings. See [docs/08-studio.md](docs/08-studio.md).

Everything the studio does is also a command:

```bash
uv run kestrel run --scenario basic_steps      # also: hover_hold, position_steps, square_route
```

This prints a step-response report (rise, overshoot, settling, RMS error) and
writes to `out/`:

* `basic_steps.png`: position, attitude, body rates and motor forces over time,
* `basic_steps_log.json`: the 50 Hz flight log,
* `viewer.html`: a self-contained 3D replay (three.js); open it in a browser,
* `<scenario>_xy.png`: top view of the route (mission scenarios).

Tuning experiments, without editing code:

```bash
uv run kestrel list                                  # scenarios and tunable parameters
uv run kestrel run --set rate.kp=20,20,8 --json      # override from the start, JSON report
uv run kestrel run --at 4.5:rate.kd=0                # change a parameter in flight at t = 4.5 s
uv run kestrel run --at 8:vehicle.mass=0.8           # drop a payload; the FC is not told
uv run kestrel compare --set attitude.kp=8,8,2.8     # default vs variant, side by side
uv run kestrel run --scenario hover_hold --set sensors.model=realistic   # noisy, late sensors
uv run kestrel estimators --scenario square_route    # every estimator, realistic sensors
```

Or tune by hand: `uv run kestrel tune` opens a window with sliders for the main gains,
the loop rate and the masses. The scenario re-runs when you release a slider (~1.5 s),
the default run stays as a grey reference, and the matching `--set` command is printed.

Or fly it yourself: "Fly it live" in the studio (or `uv run kestrel live`) runs the
simulation in real time in the browser. Fly with W/A/S/D and the arrow keys (or a gamepad), switch between
position hold and angle mode, push it with a gust, and move gain sliders while flying
(see [docs/05-live-mode.md](docs/05-live-mode.md)).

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
  app.py               local web server: the studio (`kestrel`) and live flight
  jobs.py              run / compare / estimators jobs, shared by the CLI and the studio
  live.py              the real-time simulation behind live flight
  lab/                 training worlds, graders and reference solutions
  student/             your own controller code for the labs
  cli.py               `kestrel run ...`
  sim/                 the world: dynamics, environment, sensors, vehicle params
  fc/                  flight controller: interfaces, gains, estimator, control, mixer,
                       guidance (waypoints), manual (sticks -> setpoint), estimator
                       (complementary, Mahony, nav filter), ekf, scheduler
  scenarios/           Scenario structure + scenarios (basic_steps, hover_hold, ...)
  tools/               metrics, parameter overrides and their help texts, plots, viewer export,
                       page templates (studio_template.html, viewer_template.html)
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

All runs below use ideal sensors (`sensors.model=ideal`, the default). With
realistic sensors (`--set sensors.model=realistic`: noise, bias, 50 Hz baro, 10 Hz
GPS arriving 150 ms late) the same controller does much worse, because there is no
estimator: the hover turns into a 0.9 m oscillation. See
[docs/06-sensor-models.md](docs/06-sensor-models.md) for which sensor causes what.
With the EKF (`--set fc.estimator=ekf`) it flies well again:

| realistic sensors | square_route lap | max cross-track | hover_hold gust max / final |
|---|---|---|---|
| raw sensors (`ideal` estimator) | not completed | 94.1 cm | 106.7 / 33.9 cm |
| complementary filter | 9.33 s | 83.7 cm | 61.6 / 34.0 cm |
| Mahony filter | not completed | 88.3 cm | 61.6 / 36.1 cm |
| **EKF** | **8.35 s** | **10.8 cm** | **25.6 / 8.1 cm** |

(Seed 1; other noise draws give 23–24 cm cross-track for the EKF.) Why the simple
filters struggle on a multirotor (the accelerometer does not measure
gravity in flight) is in [docs/07-estimation.md](docs/07-estimation.md).

`basic_steps` (ATTITUDE mode): take-off to 1 m, roll 15°, pitch −10°, yaw 45°,
torque kick at 9 s. No position loop, so the vehicle drifts.

| Check | Rise (90 %) | Overshoot | Settling (2 %) | RMS error |
|---|---|---|---|---|
| Altitude 1 m | 1200 ms | 18.9 % | > 2500 ms | 0.467 m |
| Roll 15° | 261 ms | 3.8 % | 540 ms | 5.037 ° |
| Pitch −10° | 261 ms | 3.8 % | 540 ms | 3.357 ° |
| Yaw 45° | 664 ms | 1.2 % | 837 ms | 11.756 ° |

`position_steps` (POSITION mode): 1 m steps in x, y, z, then a 90° yaw turn.

| Check | Rise (90 %) | Overshoot | Settling (2 %) |
|---|---|---|---|
| x +1 m | 1358 ms | 0.1 % | 2136 ms |
| y +1 m | 1359 ms | 0.1 % | 2137 ms |
| z +1 m | 1320 ms | 3.4 % | 2650 ms |
| Yaw 90° | 896 ms | 0.6 % | 1106 ms |

`hover_hold` (POSITION mode): hold (0, 0, 1 m) through disturbances.

| Disturbance | Max error | Final error |
|---|---|---|
| Torque kick, 0.15 N m for 0.1 s | 2.7 cm | 0.20 cm |
| Gust, 2 N sideways for 0.5 s | 22.7 cm | 0.75 cm |

`square_route` (MISSION mode): 2 m square at 1.5 m altitude, 1.5 m/s cruise.

| Lap time | Max cross-track | RMS cross-track | Final hold error |
|---|---|---|---|
| 8.32 s | 6.8 cm | 3.3 cm | 0.2 cm |

Write-ups: [metrics](docs/02-scenarios-and-metrics.md),
[position control](docs/03-position-control.md),
[waypoint following](docs/04-waypoint-following.md),
[live mode](docs/05-live-mode.md), [sensor models](docs/06-sensor-models.md),
[estimation](docs/07-estimation.md).

## Roadmap

**Phase 1: simulator foundation and control**

- [x] 1. Refactor into `sim` / `fc` architecture with a regression test
- [x] 2. Scenario structure and automatic metric report
- [x] 3. Position control (position P -> velocity PID -> attitude + thrust)
- [x] 4. Waypoint following, waypoints and setpoint drawn in the viewer
- [x] 5. Sensor models: IMU, barometer, GPS, magnetometer
- [x] 6. Estimation: complementary filter -> Mahony -> EKF
- [ ] 7. Wind and parameter uncertainty
- [ ] 8. Robustness: Monte Carlo runs
- [ ] 9. Mixer saturation handling (yaw de-prioritisation / airmode-like)
- [x] Optional, any time after step 4: live mode (real-time sim in the browser, fly with keyboard / gamepad, tune while flying)
- [x] Optional: the studio, every parameter and experiment in the browser (`uv run kestrel`)
- [ ] Labs: write your own controller in simplified worlds ([docs/09-labs.md](docs/09-labs.md))
  - [x] Lab 1 world, grader and reference: altitude only (`uv run kestrel lab altitude`)
  - [x] Lab 2 world, grader and reference: single-axis test stand (`uv run kestrel lab stand`)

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
