# Estimator (InEKF)

Crate: `core-estimator`. Plan §3.1, Tier 0 profile (ADR-0009).

## Model

A right-invariant extended Kalman filter on SE₂(3) with IMU biases:
15 error states (attitude, velocity, position, gyro bias, accel bias).
The error is defined as `x = exp(ξ)·x̂`; with this choice the error
dynamics do not depend on the current state, which is why one estimator
serves air, land and sea vehicles - only measurement models change.

- **Prediction:** every IMU sample propagates the state (`nav::propagate`).
- **Measurements:** barometer altitude, GNSS position and velocity,
  magnetometer heading, and pseudo-measurements when nothing aids the
  filter (zero velocity on the ground, a loose fixed position in the air,
  and a drag model for multirotors). All fused as scalars with a
  Joseph-form update and an innovation gate.
- **Health:** non-finite or implausible inputs never enter; a diverged
  filter resets itself and the core sees the flags drop.

Jacobians are analytic and checked against numeric derivatives in tests
(for drag the right-invariant error makes the attitude column vanish).

## Gyro bias and calibration

There is no stored gyro offset and no calibration step in the setup. The
start-up (`accumulate_init` / `try_finish_init`) waits for a still window,
takes the mean gyro reading as the bias `bg` and the filter tracks it from
then on (limited to 0.2 rad/s). `State::gyro_rps` is the reading with the
bias taken off; `State::gyro_bias_rps` is the bias.

`Command::CalibrateGyro` (MAVLink `PREFLIGHT_CALIBRATION` param1 1, the
ground station's Sensors page) repeats that measurement on request, for a
vehicle that was moved while starting or has warmed up. The core
(`core-autopilot`, `GyroCal`) does it, not the estimator: disarmed only
(`NotDisarmed`), it sums the plausible gyro samples for `GYRO_CAL_T`
(2 s) and keeps each axis' minimum and maximum. The window counts as
still when no axis spread exceeds `GYRO_CAL_SPREAD_RPS` (0.05 rad/s) and
the mean is below `GYRO_CAL_MAX_RPS` (0.2 rad/s); then
`Estimator::set_gyro_bias` takes the mean. Otherwise, or when the vehicle
arms meanwhile, nothing changes. Either way one `Event::GyroCalibration {
ok }` reports it (the firmware sends it as a STATUSTEXT). Nothing is
written to the parameter store, so replaying a log reproduces it from the
logged command.

## Rate split

ADR-0012. State propagation and the control chain run at 1 kHz; the
15x15 covariance prediction runs every fourth IMU sample
(`EstimatorConfig::cov_every_n_imu`) over the accumulated interval, with
a block-sparse product. A fusion uses the covariance as last predicted
(at most 4 ms old), and a step that fuses postpones the pending
prediction by one step, so the two costs never meet in one step. The
covariance stays within 5 % of the per-sample filter in tests.

## Flags

`State::flags` tells the core what it may rely on: attitude, heading,
horizontal velocity and position (only with real GNSS, never from a
pseudo-measurement), vertical. Modes and arming check these flags.
