# Step 3: position control

Until now the vehicle only held angles and altitude. Tilting to hold a roll angle
also tilts the thrust, so the vehicle slid away (13 m in `basic_steps`). Position
control closes the loop on where the vehicle actually is.

## Two modes

`Setpoint.mode` selects what the flight controller tracks:

| Mode | Tracks | Used by |
|---|---|---|
| `ATTITUDE` | roll, pitch, yaw + altitude | `basic_steps` (unchanged, still the regression reference) |
| `POSITION` | x, y, z + yaw | `hover_hold`, `position_steps` |

## The cascade

```
position P ──► velocity setpoint ──► velocity PID ──► acceleration setpoint
   (speed limits)                       (tilt limit)          │
                                                              ▼
                                F = m (a_sp + g ẑ)  ──►  attitude setpoint + thrust
                                                              │
                                     attitude P ──► rate PID ──► mixer (as before)
```

1. **Position → velocity:** `v_sp = Kp,pos (p_sp − p)`, horizontal speed limited to
   3 m/s, vertical to +2 / −1.5 m/s.
2. **Velocity → acceleration:** a PID on the velocity error. The I term is what
   removes steady errors (wrong mass, later steady wind).
3. **Limits:** never ask for less than 30 % of hover thrust, and keep the commanded
   tilt below 30°: `|a_xy| ≤ (g + a_z) tan 30°`.
4. **Acceleration → attitude and thrust.** A quadrotor can only push along its own
   body z axis, so to accelerate by `a_sp` it needs the force `F = m (a_sp + g ẑ)`:
   * the desired body z axis is `b3 = F / |F|`,
   * the yaw setpoint picks the rotation about it: `b2 = b3 × [cos ψ, sin ψ, 0]`,
     `b1 = b2 × b3`, `R_sp = [b1 b2 b3]`, converted to a quaternion,
   * the collective thrust is the projection on the *current* body axis,
     `T = F · b3,current`, so the vehicle does not push hard while still tilted
     the wrong way.

Yaw only rotates the vehicle about the thrust direction, so it is independent of
the position loops: in `position_steps` the vehicle stays within 2 mm of its x, y
setpoint during a 90° yaw turn.

The rule of thumb for cascades: each outer loop should be clearly slower than the
loop inside it. Here the attitude loop answers in ~0.26 s, the velocity loop in
~0.5 s and the position loop in ~1.4 s.

## Tuning

A small sweep over `pos_kp`, `vel_kp` and `vel_ki` (horizontal axes), judged on a
2 N / 0.5 s sideways gust and a 1 m x step:

| pos_kp | vel_kp | vel_ki | gust max | back within 1 cm | x rise | overshoot |
|---|---|---|---|---|---|---|
| 1.0 | 2 | 0.4 | 36.0 cm | > 10 s | 1651 ms | 5.6 % |
| 1.3 | 3 | 0.4 | 27.2 cm | > 10 s | 1235 ms | 1.6 % |
| **1.3** | **4** | **0.2** | **22.7 cm** | **2.0 s** | **1358 ms** | **0.1 %** |
| 1.3 | 4 | 1.0 | 22.2 cm | 7.3 s | 1211 ms | 0.0 % |

* `vel_kp` is the stiffness against pushes: higher means a smaller gust excursion.
* `pos_kp` sets how fast the vehicle goes to a new point.
* A larger `vel_ki` makes the recovery after a short gust *slower*: the integrator
  charges up during the push and then has to discharge. The low default (0.2) is a
  trade-off. A steady wind (step 7) needs the integrator, so we will come back to it.

## Results

`hover_hold` (position hold at 1 m):

| Check | Max error | RMS error | Final error |
|---|---|---|---|
| Torque kick (0.15 N m, 0.1 s) | 2.7 cm | 0.9 cm | 0.20 cm |
| Gust (2 N along +y, 0.5 s) | 22.7 cm | 6.8 cm | 0.75 cm |

`position_steps`:

| Check | Rise (90 %) | Overshoot | Settling (2 %) |
|---|---|---|---|
| x +1 m | 1358 ms | 0.1 % | 2136 ms |
| y +1 m | 1359 ms | 0.1 % | 2137 ms |
| z +1 m | 1320 ms | 3.4 % | 2650 ms |
| Yaw 90° | 896 ms | 0.6 % | 1106 ms |

## Things this step uncovered

* **Yaw costs altitude.** During the 90° yaw step the motors hit 0 N and 6 N, so the
  mixer cannot deliver the requested total thrust and the vehicle sinks 6.6 cm. The
  position loop is not at fault (x and y stay within 2 mm). This is the saturation
  problem of roadmap step 9.
* **Model errors are removed, slowly.** With the FC believing 1.2 kg (true 1.0 kg) the
  vehicle climbs to 1.25 m and the z velocity integrator needs ~10 s to bring it back.
  In ATTITUDE mode the same error gave 1.50 m.
