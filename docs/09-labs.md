# Labs: write the controller yourself

The flight controller in `kestrel.fc` is a finished reference. The labs are for
writing one yourself, one idea at a time, in a simplified world where only that
idea matters. Your code goes in `src/kestrel/student/`; like `kestrel.fc`, it may
not import the simulator (a test checks this).

```bash
uv run kestrel lab altitude              # grade your controller (src/kestrel/student/altitude.py)
uv run kestrel lab altitude --fc both    # yours and the reference, on one plot
uv run kestrel lab altitude --noise      # noisy altitude and velocity
```

Each run prints pass/fail checks with a hint for every failure and writes
`out/lab/altitude.png` in the project folder, wherever the command is run from,
plus a time-stamped copy in `out/lab/history/` (the last 30 are kept). The legend
shows each controller's own numeric fields (e.g. `kp=20, kd=5`) and its score. The reference solutions are in `kestrel/lab/reference.py`.

## Lab 1: altitude only

The vehicle (the same 1 kg quad, motors with a 20 ms lag, at most 24 N) can only
move up and down. The controller is called at 250 Hz with the target, the
altitude and the vertical velocity, and returns the total thrust. Scenario:
targets 1 m, 2 m, 1 m, then a 0.3 kg payload the controller is not told about.

The checks: each step arrives in < 2 s, overshoots < 10 %, settles within 5 cm in
< 3 s; no steady error at 1 m; back within 2 cm after the payload.

A finding from building it: **one PID on the altitude error cannot pass all the
checks.** With an integral strong enough to carry the payload, every 1 m step
overshoots by 18–20 % (integral windup; the best of the tuned plain PIDs passed
4 of 11). Limiting the integral (conditional integration) fixes the steps but then the
controller never recovers from the payload. The reference uses a cascade
(altitude error -> velocity target -> thrust, the integral on the velocity error),
like the real flight controller, and passes all 11 checks with and without noise.
The intended path is P -> PD -> PID -> cascade, meeting each problem on the way.

## Lab 2: the test stand (roll only)

```bash
uv run kestrel lab stand                 # grade src/kestrel/student/stand.py
```

The vehicle sits on a bar along its x axis and can only roll. The controller is
called at 1 kHz (like the rate loop of the FC) with the target roll, the roll angle
and the roll rate (gyro), all in radians, and returns the thrust of the left and the
right motor pair. New ideas: torque and inertia (I * phi'' = torque), the lever arm,
and the mixer (turning one torque into two motor commands).

Physics: Ixx = 0.011 kg m^2, lever arm 0.159 m (0.225 m arm at 45 deg), motors with
a 20 ms lag, 0–12 N per side, a little bearing friction. Scenario: +20 deg, -20 deg,
0; a 0.4 N m kick for 50 ms at 9 s; a 50 g weight on a left arm tip at 11 s.

13 checks: each step arrives in < 0.5 s, overshoots < 10 %, settles within 5 % in
< 1 s; the kick knocks it off by < 10 deg and it is back within 1 deg after 1 s; level
again within 0.5 deg with the weight; and left + right stay at the hover thrust
(mean error < 0.5 N). On the stand the bar carries the weight, so any total thrust
would do; in flight it would not, and this rule keeps the lesson valid for flight.

Unlike lab 1, this one does not force a cascade: without gravity acting on the angle,
a well-tuned single PID on the angle also passes (13/13 with torque =
Ixx * (400 e + 400 integral(e) - 40 rate), 7–8 % overshoot); a PD leaves a 1 deg tilt
with the weight.
The reference is the cascade from lab 1 one level down (angle -> rate -> torque),
which is how the flight controller does it.
