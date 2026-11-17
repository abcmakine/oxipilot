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
(`core-autopilot`, `GyroCal`) does it, not the estimator. It is refused
while armed (`NotDisarmed`), before the estimator's own start-up has
finished (`EstimatorNotReady`) and while one runs (`AlreadyInState`).
It sums the plausible gyro samples for `GYRO_CAL_T` (2 s) and keeps each
axis' minimum and maximum; fewer than 50 samples is a failure. The window counts as
still when no axis spread exceeds `GYRO_CAL_SPREAD_RPS` (0.05 rad/s) and
the mean is below `GYRO_CAL_MAX_RPS` (0.2 rad/s); then
`Estimator::set_gyro_bias` takes the mean. Otherwise, or when the vehicle
arms meanwhile, nothing changes. Either way one `Event::GyroCalibration {
ok }` reports it (the firmware sends it as a STATUSTEXT). Nothing is
written to the parameter store, so replaying a log reproduces it from the
logged command.

## Accelerometer calibration

`ACC_OFF_X/Y/Z` (m/s^2) and `ACC_SCALE_X/Y/Z` hold the accelerometer
calibration; the estimator uses every sample as `(raw - offset) * scale`
(`Estimator::set_accel_cal`, set from the parameters every step; the log
keeps the raw sample). Defaults 0 and 1 mean "not calibrated": the filter
absorbs a small offset in its accel bias state, but not a scale error and
not before take-off, which is why the values are measured and stored, as
PX4, ArduPilot and INAV do.

`Command::CalibrateAccel` (MAVLink `PREFLIGHT_CALIBRATION` param5 1, the
ground station's Sensors page) starts the six-side calibration in
`core-autopilot/src/accel_cal.rs`. Disarmed only (`NotDisarmed`), one at a
time (`AlreadyInState`). It uses the raw sample (after the board rotation,
before the stored calibration). The vehicle is held
still on each side, in any order; the core decides the side itself:

| Side (index) | Reading (FRD specific force) |
|---|---|
| level (0) | z = -g |
| upside down (1) | z = +g |
| nose up (2) | x = +g |
| nose down (3) | x = -g |
| left side down (4) | y = +g |
| right side down (5) | y = -g |

A side is measured when the gyro stays under 0.1 rad/s and no accel axis
spreads more than 0.6 m/s^2 for one second, with one axis above 7.5 m/s^2
and the other two under 3.5 m/s^2 (about 20 degrees of tolerance). Each
new side raises `Event::AccelCalSide { side, done }`. With all six, per
axis: offset = (plus + minus) / 2, scale = 2 g / (plus - minus). A result
within 3 m/s^2 and 0.8..1.2 is written to the six parameters (in effect at
once; **Save** keeps it) and `Event::AccelCalibration { ok: true }`
follows; an implausible result, arming, or 60 s without a new side ends it
with `ok: false` and changes nothing.

How both calibrations are built as commands that run over many steps:
[this guide](../guides/multi-step-command.md).

## Compass calibration

The magnetometer heading is fused through the innovation gate like every
other measurement: a reading the filter does not believe (a field turned
by a power lead or steel) is refused, and after 5 s of refusals the
heading is reset to the compass (F9). The readings it gets are the
body-frame field of the compass task, after the mounting rotation; hard
and soft iron are not corrected yet (roadmap D3).

## Rate split

ADR-0012. State propagation and the control chain run at 1 kHz; the
15x15 covariance prediction runs every fourth IMU sample
(`EstimatorConfig::cov_every_n_imu`) over the accumulated interval, with
a block-sparse product. A fusion uses the covariance as last predicted
(at most 4 ms old), and a step that fuses postpones the pending
prediction by one step, so the two costs never meet in one step. The
covariance stays within 5 % of the per-sample filter in tests.

Fusions do not meet each other either. A measurement that arrives is
kept in `Pending` and waits for its turn; each step fuses at most one
**source**, taken round-robin from the `SRC_*` list in
`crates/core-estimator/src/lib.rs`: GNSS position, GNSS velocity (of the
fix whose position went a step earlier), barometer, magnetometer, the
pseudo-measurements (zero velocity on the ground, drag in the air) and
the pseudo fixed position. A source is at most three scalar updates; a
newer sample replaces a waiting one of the same source; a waiting source
is served within a few milliseconds. When fusions kept the prediction
waiting for twice its interval, the prediction goes first and the sources
wait one step. This is how ArduPilot's EKF3 levels its load (a fusion
waits a frame when an expensive one ran); PX4 instead runs the whole
filter at 100 Hz in a thread the rate controller can interrupt. A new
measurement type (airspeed, sideslip, optical flow for a fixed wing or a
VTOL) is one more entry in the list, and the worst step does not grow
with the number of sources.

## Flags

`State::flags` tells the core what it may rely on: attitude, heading,
horizontal velocity and position (only with real GNSS, never from a
pseudo-measurement), vertical. Modes and arming check these flags.
