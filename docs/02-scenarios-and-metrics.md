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
