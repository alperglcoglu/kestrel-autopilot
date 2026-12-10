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
