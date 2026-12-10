# Step 5: sensor models

Until now the FC was given the true state. Now every sensor can have its own
rate, noise, bias and (for GPS) delay:

```bash
uv run kestrel run --scenario hover_hold --set sensors.model=realistic   # + out/hover_hold_sensors.png
uv run kestrel compare --scenario hover_hold --set sensors.model=realistic
uv run kestrel run --scenario hover_hold --set sensors.model=realistic --set sensors.gps_delay=0
uv run kestrel live    # "Realistic sensors" button
```

`sensors.model=ideal` (the default) is still the truth on every tick, so all
earlier results and the regression test are unchanged. Every scenario log was
checked to be bit-for-bit identical.

## The models (`sim/sensors.py`, parameters in `sim/params.py: SensorParams`)

| Sensor | Rate | Imperfections (1σ) |
|---|---|---|
| Gyro | 1 kHz | white noise 3.4e-4 rad/s/√Hz (0.011 rad/s per sample), turn-on bias 0.0087 rad/s (~0.5°/s), bias random walk 3.9e-5 rad/s²/√Hz |
| Accelerometer | 1 kHz | white noise 4e-3 m/s²/√Hz (0.13 m/s² per sample), turn-on bias 0.196 m/s² (~20 mg), bias random walk 6e-3 m/s³/√Hz |
| Barometer | 50 Hz | 0.1 m |
| GPS | 10 Hz, 150 ms late | position 0.3 m (xy), 0.5 m (z); velocity 0.1 m/s |
| Magnetometer | 100 Hz | 0.005 gauss (Earth field ~0.5 gauss) |

The IMU values are the open-source PX4 SITL / RotorS simulation defaults, typical
of a MEMS IMU such as the MPU-6000 or ICM-20602.

* **Noise density.** IMU datasheets give noise per √Hz, because the noise of
  one sample depends on the sample rate: σ = density · √rate. At 1 kHz, the gyro's
  3.4e-4 rad/s/√Hz becomes 0.011 rad/s per sample.
* **Bias random walk.** Each IMU sample adds `rw · √h · N(0, 1)` to the bias
  (h = sample period). After T seconds the bias has spread by `rw · √T`. This
  slowly wandering offset is why an estimator has to *estimate* the gyro bias.
* **Turn-on bias.** A constant offset drawn when the sensors are created.
* **Sample and hold.** Between samples a sensor keeps its last value. The new
  `SensorData.baro_t`, `gps_t` and `mag_t` say when the value was measured,
  standing in for a driver's "new data" flag plus timestamp. Before its first
  sample a sensor reads 0 with time stamp −1.
* **GPS delay.** A fix measured at t arrives at t + 0.15 s, still stamped with
  its measurement time t. An EKF uses that stamp to fuse the fix at the right
  point in the past (step 6).
* **Seeded.** `sensors.seed` fixes the random numbers: the same seed gives the
  same run (and step 8's Monte Carlo will vary it).
* **In flight.** Noise levels, rates and the GPS delay can be changed with `--at`,
  e.g. `--at 8:sensors.gps_delay=0.4`. `sensors.model` and `sensors.seed` can only
  be set from the start.

The attitude still comes from `ahrs_q`, a perfect "external AHRS". It goes away in
step 6, when our own estimators compute the attitude from gyro, accelerometer and
magnetometer.

`tests/test_sensors.py` checks that the models do what the table says: the sample σ
(within 5 % over 10 000 samples), the √T growth of the random walk (100 seeds),
the number of samples per second, the GPS delay against a vehicle moving at 2 m/s,
and that the same seed gives the same run.

### A fix on the way: the accelerometer on the ground

On the ground the accelerometer used to read 0 (free fall), because the ground
contact was applied to position and velocity but not to the acceleration. At rest
a real accelerometer reads +g upwards. `apply_ground` now reports contact, and the
acceleration has no downward part while in contact. The FC does not use the
accelerometer yet, so no result changed.

## What realistic sensors do to the current controller

The FC still uses `IdealEstimator`, which passes the sensor values straight to the
controllers. That is the point of this step: to see what goes wrong without an
estimator.

| Scenario, metric | ideal | realistic |
|---|---|---|
| basic_steps, altitude overshoot | 18.9 % | 110.7 % |
| hover_hold, gust max / final error | 22.7 / 0.75 cm | 106.7 / 33.9 cm |
| position_steps, x overshoot | 0.1 % | 43.5 % |
| square_route, max cross-track | 6.8 cm | 94.1 cm, lap not completed |

### Which imperfection causes what (one at a time, the rest zero)

| Case | basic_steps altitude overshoot | hover_hold gust max | gust final | motor force σ (N) |
|---|---|---|---|---|
| ideal | 18.9 % | 22.7 cm | 0.75 cm | 0.046 |
| rates only (sample and hold) | 21.3 % | 26.2 cm | 0.76 cm | 0.039 |
| + gyro noise and bias | 21.3 % | 26.2 cm | 0.74 cm | 0.039 |
| + baro noise | **110.7 %** | 26.1 cm | 1.39 cm | 0.075 |
| + GPS delay | 21.3 % | 44.6 cm | **42.9 cm** | 0.030 |
| + GPS noise | 21.3 % | 35.1 cm | 10.6 cm | **0.433** |

(Motor force σ is over 2–5 s, motor M1.)

* **Gyro: harmless here.** The rate loop's integrator absorbs the bias, and the
  motors' 20 ms lag smooths the noise in the motor force.
* **Baro: the altitude loop's D term.** In ATTITUDE mode the altitude PID
  differentiates the measured altitude. Each new baro sample (every 20 ms) jumps by
  ~0.14 m (the difference of two noisy samples). The 250 Hz loop sees that jump within
  one 4 ms tick, as a ~35 m/s velocity spike, and `kd = 3` turns it into a ~100 m/s²
  kick, far beyond what the motors can deliver.
  In POSITION mode the vertical speed comes from GPS, and there the baro matters little.
* **GPS delay: an oscillation that never stops.** With 150 ms delay the hold turns
  into a steady oscillation of 0.9 m peak to peak, period 1.7 s. Over 60 s the
  amplitude stays at 0.90 m, so this is a limit cycle, not a slowly growing
  instability. It scales with the delay:

  | GPS delay | 0 | 50 ms | 100 ms | 150 ms | 200 ms |
  |---|---|---|---|---|---|
  | y peak to peak | 3 cm | 13 cm | 38 cm | 89 cm | 140 cm |
  | period | 0.99 s | 1.34 s | 1.51 s | 1.66 s | 2.02 s |

  The velocity loop (`vel_kp = 4`) acts on a velocity that is 150 ms old, and that
  phase lag costs it its stability. Why the amplitude stops growing at 0.9 m
  (probably the speed or tilt limits) was not checked.
* **GPS noise: busy motors.** 0.1 m/s velocity noise × `vel_kp = 4` = 0.4 m/s²
  steps every 100 ms. The motor force jitter is ten times larger.

### What this means for step 6

Every problem above comes from the estimator handing raw sensor values to the
controllers. Step 6 fixes that:

* Attitude from gyro + accelerometer (+ magnetometer), and the gyro bias estimated.
* Altitude and vertical speed from baro + accelerometer, so there is no
  differentiated baro noise.
* Position and velocity from GPS + accelerometer, with the delayed fix fused at
  its measurement time, so the controllers get a smooth, current velocity at 1 kHz.
