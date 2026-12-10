# Step 2: scenarios and an automatic metric report

Tuning a controller is an experiment: change one thing, fly the same manoeuvre,
compare numbers. This step makes that loop cheap.

## Scenario

A `Scenario` (`kestrel/scenarios/scenario.py`) bundles:

* `profile`: a piecewise-constant setpoint profile, a sorted list of
  `SetpointChange(t, altitude=..., roll_deg=..., ...)`. A change applies at
  `t >= t0`, and fields it leaves as `None` keep their previous value.
* `disturbances`: objects from `kestrel.sim.environment`, for now
  `TorquePulse(t_start, t_end, torque)`. They are given to the simulated
  environment, never to the flight controller.
* `duration`, and `checks`: which step responses to measure (`StepCheck(name, signal, t0, t1)`).

Viewer timeline events are generated from the profile and the disturbances.

```python
SCENARIO = Scenario(
    name="basic_steps", description="...", duration=11.0,
    profile=(SetpointChange(0.5, altitude=1.0, label="Take-off to 1 m"),
             SetpointChange(3.0, roll_deg=15.0), SetpointChange(4.0, roll_deg=0.0), ...),
    disturbances=(TorquePulse(9.0, 9.1, (0.15, 0.0, 0.0)),),
    checks=(StepCheck("Roll 15°", "roll", 3.0, 4.0), ...),
)
```

## Metrics

For a setpoint step from `s0` to `s1` (amplitude `A = s1 − s0`) at `t0`, over the
window `[t0, t1)`:

| Metric | Definition |
|---|---|
| Rise time | first time `(y − s0)·sign(A) ≥ 0.9 |A|` |
| Overshoot | `max((y − s1)·sign(A)) / |A|`, in % |
| Settling time | from `t0` until `|y − s1| ≤ 0.02 |A|` for the rest of the window |
| RMS error | `sqrt(mean((y − s1)²))` over the window, transient included |

Because the step direction is taken from the setpoints, negative steps (pitch
−10°) need no special casing. If the response is still outside the 2 % band at the
end of the window, settling is reported as `> window`.

`tests/test_metrics.py` checks these against closed-form answers: a first-order
lag rises in `τ ln 10` and settles in `τ ln 50`, a second-order system overshoots
by `exp(−ζπ / √(1−ζ²))`.

## Re-running with different gains

All gains live in `kestrel.fc.gains.Gains` (one frozen dataclass per loop). The
CLI can override any of them without touching code:

```bash
uv run kestrel list                                   # scenarios and gain keys
uv run kestrel run --set rate.kp=20,20,8 --json       # one run, metric table + JSON
uv run kestrel compare --set attitude.kp=8,8,2.8      # default vs variant, with deltas
```

A single value applies to all three axes (`--set attitude.kp=7`).

## A note on the altitude rise time

The prototype switched the altitude setpoint at `t > 0.5` while every other step
used `t >= t0`. With one rule for all changes, the 250 Hz altitude loop now sees
the take-off command one cycle (4 ms) earlier. The measured rise time drops from
1204 ms to 1200 ms. Before, the measurement included 4 ms during which the setpoint
had not changed yet. The angle responses are unchanged.

## Changing parameters in flight

`--set KEY=VALUE` applies from the start; `--at T:KEY=VALUE` applies at time `T`
during the flight, like editing a parameter from a ground station:

```bash
uv run kestrel run --at 4.5:rate.kd=0          # roll step with default kd, pitch step with kd = 0
uv run kestrel run --set fc.outer_div=20       # outer loops at 50 Hz instead of 250 Hz
uv run kestrel run --at 8:vehicle.mass=0.8     # drop a 0.2 kg payload; the FC is not told
uv run kestrel list                            # every key and its default
```

Key groups:

| Keys | What changes | Who knows |
|---|---|---|
| `rate.*`, `attitude.*`, `altitude.*` | controller gains | FC |
| `fc.mass`, `fc.outer_div` | the FC's model of the vehicle, loop scheduling | FC |
| `vehicle.*` | the true vehicle (mass, drag, motor lag, max thrust) | sim only |

The difference between `fc.mass` and `vehicle.mass` is the difference between a
wrong model and a changed world. Both produce a hover thrust error that only the
altitude integrator can remove, and that takes a while with the default gains:

| Case (1 m hover) | Peak | Back within 2 cm after |
|---|---|---|
| nominal take-off | 1.19 m | 9.3 s |
| `--set fc.mass=1.2` | 1.50 m | 12.5 s |
| `--at 5:vehicle.mass=0.8` (payload dropped) | 1.47 m | 11.9 s |
| `--at 5:vehicle.mass=1.2` (payload added) | min 0.59 m | 11.3 s |

Changing a gain in flight is not the same as starting with it. The PID keeps its
integrator state, so changing `ki` makes the I term jump by `(ki_new − ki_old) · ∫e`.
Real autopilots avoid this jump with "bumpless transfer"; here it is left visible on purpose.

In-flight changes appear as green dashed lines in the plot and as marks on the viewer timeline.

## Interactive tuning window

```bash
uv run kestrel tune --scenario basic_steps
```

Sliders for the rate, attitude and altitude gains, the outer-loop divider, the FC's
mass and the true mass. Releasing a slider re-runs the whole scenario (about 1.5 s
for 11 s of flight). Altitude, roll/pitch, yaw and motor forces are redrawn over the
default run (grey dashed), and a table shows rise, overshoot and settling for the
default and the current setting. The equivalent `kestrel run --set ...` command is
shown at the top of the window and printed in the terminal.

This re-runs the flight from the start for every setting; it is not live flying.
A real-time mode is a later, optional roadmap item.

It needs a desktop: matplotlib opens a Tk window. The uv-managed Python ships with
Tk on Windows and macOS; on Linux install the `python3-tk` package.
