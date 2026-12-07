# Step 1: splitting the world from the flight software

The first version of the simulator was one file in which the controllers read the
true state of the vehicle directly. That is convenient, but it is not how a real
autopilot works. Firmware never sees the truth: it only sees sensor samples, and
the only thing it can do is command the motors.

So the code is split in two:

| Package | Role | Runs on (later) |
|---|---|---|
| `kestrel.sim` | physics, motors, environment, sensor models | PC |
| `kestrel.fc` | estimation, control, mixing, scheduling | STM32 |

with exactly two data types crossing the line:

* `SensorData`: gyro, accelerometer, magnetometer, barometer, GPS (and, for now,
  an AHRS attitude stand-in until our own estimators exist),
* `MotorCommand`: thrust per motor in newtons.

`kestrel.simulate` is the only module that knows both sides. Each 1 kHz tick:

```
sensors.read(quad) -> SensorData -> fc.update(dt, sensors, setpoint) -> MotorCommand -> quad.step()
```

## Why newtons for MotorCommand

The control law and the mixer are derived in forces and torques. Converting a
thrust to a PWM duty depends on the motor, the propeller and the battery voltage,
so it belongs to the output driver on the MCU (or to the simulated motor), not to
the controller. This also keeps the battery model (step 13) a pure `sim` change.

## Model vs reality

The FC gets its own `FCConfig` (mass, inertia, geometry) instead of reading the
simulator's `VehicleParams`. Right now both hold the same numbers, but in step 7
they will differ on purpose to test robustness to model error.

## The control cascade

```
altitude PID (250 Hz) -> total thrust T
attitude P   (250 Hz) -> body-rate setpoint ω_sp
rate PID    (1000 Hz) -> angular acceleration α -> torque τ = I α
mixer: [T, τ] -> f = A⁻¹ [T, τ], clipped to [0, f_max]
```

* Attitude error is computed as a quaternion, `q_err = q⁻¹ ⊗ q_sp`, in the body
  frame. For small errors its vector part is half the rotation angle, so
  `ω_sp = 2 K_p q_err,vec`.
* The altitude loop divides by `R₃₃ = 1 − 2(x² + y²)` so tilting does not cost altitude.
* The rate PID differentiates the measurement, not the error, to avoid derivative
  kick on setpoint steps, and clamps its integrator (anti-windup).

## Verification

`tests/test_regression.py` was written first and run against the original
prototype. After the refactor every logged signal (position, attitude, rates,
motor forces over 11 000 samples) matched the prototype exactly, and the step
metrics are unchanged. `tests/test_architecture.py` fails if any `fc` module
imports `sim`.
