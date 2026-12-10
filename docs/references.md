# References

Kestrel is built only from publicly available sources.

* R. Mahony, V. Kumar, P. Corke, "Multirotor Aerial Vehicles: Modeling, Estimation,
  and Control of Quadrotor", *IEEE Robotics & Automation Magazine*, 2012.
* R. W. Beard, T. W. McLain, *Small Unmanned Aircraft: Theory and Practice*,
  Princeton University Press, 2012.
* J. Solà, "Quaternion kinematics for the error-state Kalman filter", arXiv:1711.02508, 2017.
* D. Brescianini, M. Hehn, R. D'Andrea, "Nonlinear Quadrocopter Attitude Control",
  ETH Zürich technical report, 2013.
* PX4 Autopilot documentation (open source): airframe reference for the quadrotor X
  motor numbering and the cascaded multicopter controller structure.
* K. J. Åström, R. M. Murray, *Feedback Systems*, Princeton University Press, 2008
  (PID with derivative on measurement, integrator anti-windup).
* PX4 Autopilot user guide (open source): flight modes, for what "Position mode" and
  "Stabilized/Altitude mode" do with the sticks (Mode 2 stick layout, centre = hold).
* WHATWG HTML Living Standard, "Server-sent events" and W3C Gamepad API
  (standard gamepad axis mapping), for the live mode page.
* O. J. Woodman, "An introduction to inertial navigation", University of Cambridge
  technical report UCAM-CL-TR-696, 2007 (noise density, bias random walk, Allan variance).
* PX4 SITL / RotorS Gazebo IMU plugin (open source): default IMU noise density, random walk
  and turn-on bias values used in `SensorParams`.
* R. Mahony, T. Hamel, J.-M. Pflimlin, "Nonlinear Complementary Filters on the Special
  Orthogonal Group", *IEEE Transactions on Automatic Control*, 53(5), 2008.
* R. Leishman, J. Macdonald, R. Beard, T. McLain, "Quadrotors and Accelerometers: State
  Estimation with an Improved Dynamic Model", *IEEE Control Systems Magazine*, 34(1), 2014
  (why a multirotor's accelerometer does not measure its tilt).
* PX4 Autopilot (open source): `attitude_estimator_q` (accelerometer compensation with GPS
  velocity) and EKF2 documentation (delayed-measurement fusion).
