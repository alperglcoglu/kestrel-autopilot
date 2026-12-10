# Live mode: fly it yourself

The easiest way in is the studio (`uv run kestrel`, [08-studio.md](08-studio.md)):
"Fly it live" starts this page with the parameters you set there.

```bash
uv run kestrel live            # opens http://127.0.0.1:8765/live in your browser
uv run kestrel live --no-browser --port 9000 --set rate.kd=0.3,0.3,0
```

The simulation runs in real time and you fly it with the keyboard or a gamepad.
The gains can be changed while flying. When you stop it with Ctrl+C it prints the
`kestrel run --set ...` command that reproduces your tuning.

| Input | Keyboard | Gamepad (standard mapping) |
|---|---|---|
| climb / descend | W / S | left stick up / down |
| turn left / right | A / D | left stick left / right |
| forward / back | ↑ / ↓ | right stick up / down |
| left / right | ← / → | right stick left / right |
| position hold / angle mode | 1 / 2 | |
| gust from the right, roll kick, restart | G, K, R | |

Keys are on/off, so the page ramps them (full stick in ~0.3 s, back to centre in
~0.17 s). A tap therefore gives a gentle input.

## How it is put together

```
browser --POST /live/input (sticks, 50 Hz)----> http.server --> LiveSim (sim thread, 1 kHz)
browser <--GET /live/stream (server-sent events)-- rows at 50 Hz, the 22 viewer columns
```

* `kestrel/live.py` uses only the standard library: `ThreadingHTTPServer` plus
  one simulation thread. The sim steps in 20 ms chunks and sleeps whenever it gets
  ahead of the wall clock. The Python simulation runs about 7× faster than real time,
  so it keeps up easily. If it ever falls more than 0.25 s behind, it skips ahead
  instead of trying to catch up.
* The page is the replay viewer with a `LIVE` switch (`viewer_template.html`). Rows
  arrive over an `EventSource`, and the scene draws about three frames behind the
  newest one, so there is always a next row to interpolate towards. The last 60 s
  are kept.
* `LiveSim` itself has no threads or clocks; tests step it directly.
* Safety: the server binds to `127.0.0.1` only. It also refuses requests whose
  `Host` is not `127.0.0.1`/`localhost` (DNS rebinding), and POST bodies that are
  not `application/json`. A page on another site cannot send JSON here without a
  CORS preflight, and the server never answers one.

## The flight software side: sticks -> setpoint

The FC interface is unchanged: `SensorData` in, `MotorCommand` out. A new
`fc/manual.py` turns sticks into a `Setpoint`, the job of the RC input stage on a
real autopilot. `FlightController.update_manual()` calls it and then runs the
normal cascade.

* **Angle mode** (ATTITUDE): full roll/pitch stick = 30° tilt. Throttle moves the
  altitude setpoint (up 1.5 m/s, down 1 m/s), so this is "angle + altitude hold".
* **Position hold** (POSITION): roll/pitch sticks command a speed of up to 2.5 m/s
  in the heading frame (forward is where the nose points). The position setpoint
  moves with that speed and stops when the sticks centre.
* The yaw stick integrates the yaw setpoint at up to 120°/s. Stick right turns
  clockwise seen from above, so the yaw angle *decreases* (z is up).
* A 5 % **deadband** around the stick centre, so a slightly-off-centre gamepad
  does not drift.
* A **leash**: the setpoint never runs more than 1 m ahead of the vehicle, so a
  vehicle that cannot follow does not build up a huge error.
* Starting on the ground, the altitude setpoint is 1 m (automatic take-off).
  Switching modes restarts the setpoint from where the vehicle is.

All state is in fixed-size fields (`vel_cmd`, `_prev`, `sp`), as in the rest of `fc/`.

## What the first version got wrong: overshoot on release

The first version simply integrated `stick × max speed` into the position setpoint
and passed that speed as velocity feed-forward (the new `Setpoint.velocity`).
Releasing a full stick overshot badly:

| release after | overshoot |
|---|---|
| 1.5 s full climb | 37.7 cm |
| 2 s full forward | 26.2 cm |

A trace of the position loop showed two separate causes:

1. **Velocity limit.** Full stick asked for 3 m/s, which is exactly the position
   controller's `max_vel_xy`. With `v_sp = kp·e + v_ff` already at the limit, the P
   term had no room left, so the vehicle trailed the setpoint by 0.5 m and the
   integrator filled up.
2. **No acceleration feed-forward.** When braking, the velocity loop
   (`vel_kp = 4`) has to see an error to decelerate. At 3 m/s² that error is about
   0.75 m/s, which carries the vehicle past the stop point.

Limiting only the setpoint acceleration (to 3 m/s²) changed almost nothing
(36 / 38 cm). The fix was to address both causes:

* Stick speeds now stay below the controller limits: 2.5 m/s horizontally,
  1.5 m/s up, 1 m/s down.
* The commanded speed is acceleration-limited, and that acceleration is passed as
  feed-forward (`Setpoint.acceleration`, the same term the waypoint follower already
  uses).

| release after | overshoot before | overshoot now |
|---|---|---|
| 1.5 s full climb | 37.7 cm | 0.8 cm |
| 2 s full forward | 26.2 cm | 5.0 cm |

`tests/test_live.py` keeps the forward case under 10 cm. Both new `Setpoint`
fields default to zero, and every scenario log was checked to be bit-for-bit
identical before and after.

## Disturbances in live mode

* **Gust from the right**: 2 N for 0.5 s, pushing towards the vehicle's left,
  whatever its heading.
* **Roll kick**: 0.15 N·m for 0.1 s about body x, as in `hover_hold`.

Finished pulses are dropped from the environment, so a long session does not slow
the simulation down.

## Limitations

* Sliders change the same parameters as `--set`, but not the manual-control
  limits (max speed, tilt, leash); those are fixed in `ManualParams`.
* Mission mode is not available live.
* Timing is best effort: the operating system decides when the thread wakes, so
  there can be a few ms of jitter. The physics still steps at exactly 1 ms.
