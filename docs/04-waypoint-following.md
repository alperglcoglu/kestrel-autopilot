# Step 4: waypoint following

The vehicle can now fly a mission: a list of waypoints uploaded to the flight
controller before take-off, flown in the new `MISSION` mode.

```bash
uv run kestrel run --scenario square_route     # also writes out/square_route_xy.png (top view)
```

## Guidance: a moving setpoint (the "carrot")

`kestrel/fc/guidance.py` does not jump the position setpoint to the next waypoint.
A step of several metres would make the position loop ask for its maximum speed and
the vehicle would arrive at full speed. Instead a setpoint point (the carrot) travels
along the route and the vehicle follows it.

* **Speed profile.** Along each segment the carrot accelerates with `max_accel`,
  cruises at `cruise_speed`, and brakes so it stops exactly on the waypoint.
* **Switching.** The next waypoint becomes active once the carrot is parked on the
  current one *and* the vehicle is within `acceptance_radius`.
* **Fixed memory.** At most 32 waypoints, stored in a fixed array (C-friendly).

Tunable from the CLI or `kestrel tune`: `guidance.cruise_speed` (1.5 m/s),
`guidance.max_accel` (2 m/s²), `guidance.acceptance_radius` (0.2 m).

### Braking in discrete time

The continuous-time braking speed is `v = √(2 a d)` (d = distance left). Evaluated
once per 4 ms step it brakes harder and harder towards the end (up to 2a), which the
guidance unit test caught. The discrete version

```
v = −h + √(h² + 2 a d),   h = a·dt/2
```

makes the speed drop by exactly `a·dt` per step.

## Feed-forward: telling the position loop where the carrot is going

A P position loop chasing a point that moves at speed `v` settles `v / Kp` behind
it: 1.15 m at 1.5 m/s. So the guidance also hands over the carrot's velocity and
acceleration:

```
v_sp = v_ff + Kp,pos (p_sp − p)        a_sp = a_ff + velocity PID
```

The feedback loops then only correct what the plan did not predict.

Square route (2 m sides, 1.5 m/s cruise):

| Guidance | Feed-forward | Lap time | Max cross-track | RMS cross-track |
|---|---|---|---|---|
| no braking | velocity + acceleration | 5.39 s | 48.3 cm | 28.2 cm |
| no braking | none | 8.72 s | 6.9 cm | 2.3 cm |
| braking, a = 2 m/s² | none | 10.44 s | 4.5 cm | 1.4 cm |
| braking, a = 2 m/s² | velocity only | 9.90 s | 27.0 cm | 12.6 cm |
| **braking, a = 2 m/s²** | **velocity + acceleration** | **8.32 s** | **6.8 cm** | **3.3 cm** |
| braking, a = 1 m/s² | velocity + acceleration | 11.31 s | 3.8 cm | 1.4 cm |
| braking, a = 5 m/s² | velocity + acceleration | 6.52 s | 18.0 cm | 8.4 cm |

* Feed-forward without braking reaches every corner at full speed; the vehicle's
  momentum carries it ~0.5 m outside the square.
* Without feed-forward the vehicle is accurate but slow: it lags the carrot and
  creeps into every corner.
* Velocity feed-forward alone is the worst of both: the vehicle follows the carrot's
  speed but reacts late to its braking.
* With both, the theoretical lap time (4 × 2.08 s = 8.33 s) is met with < 7 cm error.

The remaining few centimetres appear just after each corner. The most likely cause
(not yet verified) is that the acceleration feed-forward changes in steps
(+2 → 0 → −2 m/s²) while the vehicle needs ~0.26 s to change its tilt. Limiting the
jerk is the job of trajectory generation (roadmap step 10).

## Metrics

`MissionCheck` reports whether all waypoints were reached, the lap time, the arrival
time at each waypoint, and the cross-track error: the distance from the vehicle to
the straight-line route (start point → WP1 → … → last WP).

## Viewer

The log has four new columns: `sp_x sp_y sp_z` (position setpoint, `null` when there
is none, e.g. in ATTITUDE mode) and `wp` (active waypoint index, −1 outside a
mission). Missions also carry `waypoints` and `acceptance_radius`. The viewer draws
the waypoints with their acceptance circles, the route, and the setpoint as an
orange dot, and shows "Waypoint i/n" in the HUD. For missions it frames the whole
route instead of following the drone.

The first 18 columns are unchanged, so logs written before this step still open
(checked in a browser with an 18-column log).
