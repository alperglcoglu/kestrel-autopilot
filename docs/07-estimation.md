# Step 6: state estimation

Step 5 showed that the controllers fall apart when they are fed raw sensor values.
This step adds three estimators between the sensors and the controllers:

```bash
uv run kestrel estimators --scenario hover_hold        # all four, realistic sensors, + plot
uv run kestrel run --scenario square_route --set sensors.model=realistic --set fc.estimator=ekf
uv run kestrel live --set sensors.model=realistic --set fc.estimator=ekf
```

`fc.estimator` is one of:

| Name | What it does | State |
|---|---|---|
| `ideal` | Reads the **true** attitude (`ahrs_q`), passes GPS/baro through. A reference, not an estimator. | none |
| `complementary` | Roll/pitch from the accelerometer, yaw from the magnetometer, blended with the integrated gyro (time constant 1 s). Plus a position/velocity filter. | Euler angles |
| `mahony` | Mahony's filter on the rotation group (attitude + gyro bias). Plus the same position/velocity filter. | q, gyro bias |
| `ekf` | 15-state error-state Kalman filter: position, velocity, attitude, gyro bias, accelerometer bias. | 15 + 15×15 covariance |

The default is still `ideal`, so every earlier result and the regression test are
unchanged. The scenario logs were checked to be bit-for-bit identical. No real
estimator reads `ahrs_q`: a test flies all three with `ahrs_q = NaN`.

## The pieces

**Position/velocity filter (`NavFilter`, used by complementary and Mahony).**
It integrates the accelerometer, rotated to the world frame with the attitude
estimate, into velocity and position. It corrects them with GPS (xy) and baro (z).

* It is a third-order complementary filter per axis: a position error corrects
  position (3ω), velocity (3ω²) and an accelerometer offset (ω³). That places all
  three poles at −ω (ω = 1 rad/s for xy, 2 rad/s for z). GPS velocity also corrects
  velocity directly.
* GPS fixes arrive 150 ms late, so each fix is compared with the state *at its
  measurement time*. That state comes from a fixed ring buffer of the last 512 ticks.
  The correction is applied to the current state and to the buffer.

**EKF (`fc/ekf.py`).** An error-state filter (Solà 2017).

* It flies on a nominal state that integrates the IMU at 1 kHz, and estimates the
  15-element error with a Kalman filter.
* The attitude error is a small rotation in the *world* frame. A rotation about
  world z is then exactly a yaw change, so the magnetometer heading is a
  one-element measurement.
* Every measurement (GPS x, y, z, vx, vy, vz, baro, mag yaw) is fused one scalar at
  a time: K = P h / (hᵀ P h + r). There is no matrix inversion, which keeps the
  later C port easy.
* A 5σ gate rejects outliers such as a GPS glitch.
* Late GPS fixes use the same ring buffer as above.
* Tuning starts from the datasheet values of step 5's sensors. The one exception is
  the accelerometer process noise, raised 10× to cover model errors. A sweep over
  3 seeds found the result flat between 0.004 and 0.1 (10.3–10.8 cm position RMS),
  and worse at 0.3 (13.6 cm).

## Results (realistic sensors, seed 1)

`hover_hold`: estimate minus truth over the whole flight, and how it flew.

| Estimator | Attitude RMS r / p / y | Position RMS | Velocity RMS | Gust max / final | Kick max / final |
|---|---|---|---|---|---|
| ideal (raw sensors) | 0 (it cheats) | 49.0 cm | 87.5 cm/s | 106.7 / 33.9 cm | 72.7 / 33.2 cm |
| complementary | 3.4 / 3.7 / 3.7° | 21.0 cm | 32.2 cm/s | 61.6 / 34.0 cm | 55.4 / 37.8 cm |
| mahony | 3.4 / 3.7 / 3.6° | 21.1 cm | 32.4 cm/s | 61.6 / 36.1 cm | 54.3 / 40.1 cm |
| **ekf** | **1.1 / 1.9 / 2.4°** | **8.8 cm** | **7.0 cm/s** | **25.6 / 8.1 cm** | **9.7 / 5.2 cm** |
| (ideal sensors, for reference) | | | | 22.7 / 0.75 cm | 2.7 / 0.20 cm |

`square_route`:

| Estimator | Lap | Max cross-track | Final hold error |
|---|---|---|---|
| ideal (raw sensors) | not completed | 94.1 cm | 102.6 cm |
| complementary | 9.33 s | 83.7 cm | 26.5 cm |
| mahony | not completed | 88.3 cm | 54.6 cm |
| **ekf** | **8.35 s** | **10.8 cm** | **13.8 cm** |
| (ideal sensors, for reference) | 8.32 s | 6.8 cm | 0.2 cm |

With the EKF, the vehicle flies the route almost like with perfect sensors. The
remaining ~10 cm is the GPS noise (0.3 m at 10 Hz) that no filter can remove
entirely. The noise draw matters, so seed 1 is not the whole story:

| EKF, `sensors.seed` | 1 | 2 | 3 |
|---|---|---|---|
| square_route lap / max cross-track | 8.35 s / 10.8 cm | 8.42 s / 24.1 cm | 8.29 s / 23.0 cm |
| hover_hold gust max / final | 25.6 / 8.1 cm | 29.8 / 11.6 cm | 23.3 / 9.2 cm |

Proper distributions over many seeds are step 8 (Monte Carlo).

## Finding 1: on a multirotor the accelerometer does not measure gravity

The complementary and Mahony filters take the accelerometer as "down". At rest it
is. In flight, a multirotor's accelerometer measures mostly the thrust along its
own z axis (plus a little drag), whatever its tilt. To accelerate sideways the
vehicle has to tilt, and the accelerometer still reads "level".

Measured with **perfect** sensors in `position_steps`, with the plain filters
(`estimator.acc_comp=0`):

| | value |
|---|---|
| true roll, max | 24.8° |
| roll computed from the accelerometer, max | 0.81° |
| complementary roll error, max | 6.9° |
| slope of (roll error) against (true roll) | −0.14: the estimate is pulled towards level |
| EKF roll error, max | 0.03° |

With realistic sensors it gets worse. A tilt error tilts the magnetometer reading,
and the Earth field dips steeply here (vertical 0.45 against horizontal 0.2 gauss,
a factor 2.25). The tilt error therefore becomes a yaw error. The FC then tilts in
the wrong direction, which makes bigger accelerations and bigger tilt errors. On
the square route the plain filters reached 46–68° of yaw error and position errors
of 10–12 m.

**The usual fix (`acc_comp`, on by default):** subtract the vehicle's own
acceleration from the accelerometer reading. That acceleration comes from
differentiating the GPS velocity (low-pass, τ = 0.2 s). PX4's old
`attitude_estimator_q` and ArduPilot's DCM do the same.

| square_route, attitude RMS r / p / y | acc_comp = 0 | acc_comp = 1 |
|---|---|---|
| complementary | 11.3 / 9.0 / 19.1° | 5.0 / 4.7 / 5.2° |
| mahony | 15.1 / 9.2 / 23.0° | 5.3 / 5.6 / 5.7° |

The fix halves the errors but does not remove them, because GPS velocity is late
(150 ms) and noisy. A shorter low-pass passes more noise; a longer one lags more.

| `acc_comp_tau` | complementary, square_route |
|---|---|
| 0.2 s | 9.33 s lap, 84 cm cross-track |
| 0.5 s | 12.96 s lap, 99 cm |
| 1.0 s | not completed, 791 cm |

The EKF has no such problem. It does not treat the accelerometer as "down": it is
an *input* to the motion model (dv/dt = R·(a − b_a) − g). A tilt error makes the
predicted velocity drift away from GPS, and the filter corrects the tilt from that.

## Finding 2: Mahony learns the wrong gyro bias

Mahony's integral term treats every lasting error as gyro bias. With realistic
sensors the leftover errors (late, noisy compensation) are not gyro bias. In
hover_hold the estimate went the wrong way: true (0.16, 0.42, 0.16) °/s, estimated
(−0.03, −0.23, −0.28) °/s. On the square route it reached 4.1 °/s about z. Turning
the learning off (`mahony_ki=0`) brings the bias error from 1.4 back to 0.47 °/s
(the bias itself). The attitude error did not change. The EKF learns the bias
correctly, to 0.06 °/s, because it accounts for where each error comes from.

## Finding 3: what the EKF cannot know, it cannot estimate

The EKF's attitude error is not noise but a constant offset: an std of
0.06–0.2° around a mean of 1.1° (roll), 1.7° (pitch), −2.4° (yaw).

* **Roll/pitch:** In hover, a sideways accelerometer bias and a small tilt produce
  the same reading, so the filter cannot tell them apart. It is *unobservable*
  without manoeuvres. The predicted offset, accel bias / g = (1.04°, 1.49°),
  matches the error.
* **Yaw:** the roll error, times the field's dip ratio 2.25, gives ≈ 2.5°, the yaw
  offset seen.
* **Check:** with the accelerometer bias set to zero (`sensors.accel_bias_init=0`),
  the attitude error drops to 0.1–0.5°.

This offset explains the "27 % pitch overshoot" in `basic_steps` with the EKF. The
metric uses the true pitch, while the controller holds the estimated pitch, which
is 1.5° off: 15 % of the 10° step, before any dynamics.

## Cost

The scenarios run at about 3× real time with the EKF and realistic sensors
(hover_hold: 16 s of flight in 5.2 s), so `kestrel live` keeps up. With ideal
sensors every sensor is "new" on every tick and the EKF fuses all of them at 1 kHz
(8 s for the same flight).

## Limitations / next

* No gyro low-pass for the D term, no vibration model: later steps.
* The ring buffer covers 512 ms of GPS delay; a longer delay uses the oldest state.
* The EKF's state is p, v, q, biases; no wind or mag bias states (step 7 adds wind).
* `fc.estimator` and `sensors.model` stay `ideal` by default for reproducibility;
  `realistic` + `ekf` is the configuration to judge the controller by from now on.
