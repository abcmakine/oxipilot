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
- **Barometer in ground effect (HL1):** rotor wash near the ground raises
  the static pressure, so the barometer reads low, more with more thrust
  (Crazyflie bench, 2026-11-19: 0.8..1.2 m low at 25..29 %). The core
  says when to expect it (`Estimator::set_ground_effect`, every step, like
  the ground hint): armed and in a thrust hop, a commanded take-off (its
  ramp or until it has left the ground), or a landing descent (Land, the
  failsafe's descent, Return's descent, a mission's Land); since HL2
  (ADR-0036), as ArduPilot, also armed and landed in any mode (a stick
  take-off is expected from the ground) and a stick landing in AltHold or
  PositionHold (a descent asked for, at most 1 m/s asked or at most
  0.6 m/s measured, within 1 m of the arming height). SITL, nano with the
  wash model: an AltHold stick take-off at 0.56 m/s for 1.5 s peaked at
  1.25 m before and 0.89 m after, and its stick landing, which had not
  ended by 22 s, disarms (`althold_stick_baro_wash.toml`). While expected,
  and for 10 s after (`GND_EFFECT_HOLD_US`, PX4's timeout; cleared at
  once on the ground without it), a barometer innovation below minus one
  barometer sigma (0.5 m) fuses as zero down to the dead zone, 4 m
  (`gnd_effect_dead_zone_m`, PX4 `EKF2_GND_EFF_DZ` and ArduPilot
  `EK3_GND_EFF_DZ` defaults), and beyond it shifted by 4 m; a reading
  above the estimate is always believed. The sigma that still passes is
  ArduPilot's (it holds the innovation at -0.5 m); PX4's dead zone starts
  at zero, which with a noisy barometer passes only the upward half of
  the noise and lifted the simulated nano's estimate 0.66 m during a
  take-off, while ArduPilot's held value drives the estimate down at a
  steady rate under a constant wash. No parameter: the table had two
  free slots (one since `ARM_POS_REQ`) and both references default to 4 m, which the bench's
  offset is well inside.
- **Gyro saturation (HL1):** a sample the sensor clipped is not
  integrated: the rotation it missed is unknown, so the attitude variance
  grows and the attitude flag drops until the accelerometer finds the tilt
  again (about a second still on the ground). The driver says so
  (`ImuSample::gyro_clipped`, ADR-0010 update): only it knows the range it
  configured, and a clipped axis reads the full scale, never more
  (1999.94 °/s on a ±2000 °/s part), so no threshold on the converted value
  can see it. Every 16-bit IMU driver flags a raw axis at 99.9 % of its
  converter's limit or beyond (`oxi_drivers::imu::clipped`, PX4's
  margin). The core assumes no range: an unclipped 2000 °/s is integrated
  (a wider-range part may read it), and only a finite value beyond
  ±4000 °/s (`GYRO_PLAUSIBLE_RPS`, the widest MEMS full scale) counts as
  implausible. Before, a 35 rad/s threshold stood in for the range and was
  never reached by a clipped ±2000 °/s part: a frame spun faster than full
  scale (a nano's leg striking the floor) kept a tilt error of 10 to 15
  degrees with the flag still up. The simulator's IMU has no range and
  never clips.
- **A vibration shift (HL3, measured only in SITL, fitted to the bench):**
  an accelerometer whose mean reading shifts with the motors running (an
  asymmetric vibration, a nonlinearity, aliasing: it is not there at rest,
  so a calibration and the start do not see it) drives the vertical
  velocity: the barometer holds the position, the velocity carries the
  shift until the slow accelerometer-bias state learns it, and the other
  way once the motors stop. The Crazyflie bench showed 0.2 to 0.5 m/s of
  false sink on the floor and -0.36 m/s after the disarm; SITL reproduces
  it with `[scenario.plant] accel_vib_bias_mps2` (0.3 to 0.35 m/s² per
  unit command). Nothing in the estimator changes for it; the land
  detector does not depend on it any more (modes page). The ground-effect
  dead zone is not the cause: with the wash alone the estimate goes 0.3 to
  0.45 m under the floor and Land ends in 2 s.
- **Accelerometer clipping (HL2, ADR-0036):** a sample whose
  accelerometer the driver flags (`ImuSample::accel_clipped`, the same
  99.9 % rule) saw more than its range: a hard touchdown above 16 g, a
  strong vibration. As PX4's EKF2 does on a clip, it still propagates (it
  is the best there is) but its velocity increment is trusted no better
  than 4.9 m/s² (`ACCEL_CLIP_SD_MPS2`, PX4's `BADACC_BIAS_PNOISE`): each
  velocity variance grows by `(4.9 · dt)²` at the next covariance
  prediction, so the next height or speed measurement takes most of the
  error the clip left. It is no measurement either: it does not count as
  still (the zero-velocity fusion waits) and stays out of the drag
  fusion's average (PX4 skips its gravity fusion). Not taken from PX4:
  the accelerometer bias learning it inhibits on a clipped axis, and its
  clip counters (a "bad accelerometer" state after 50 % of a second
  clipped).

Jacobians are analytic and checked against numeric derivatives in tests
(for drag the right-invariant error makes the attitude column vanish).

## Resets and the setpoints

Two resets keep the filter running but move its estimate at once:

| Reset | When | `Report` |
|---|---|---|
| Position (and velocity) to GNSS | GNSS position refused by the gate for `gnss_reset_after_us` (5 s) | `diverged`, `pos_reset_ned_m`: new minus old position, NED, m |
| Heading to the compass | the compass refused for `mag_reset_after_us` (5 s) | `heading_reset`, `heading_delta_rad`: new minus old yaw, wrapped |

The vehicle did not move; the estimate did. So the core carries the delta
into what it holds "here" (review item F3, PX4's reset handlers:
`FlightTaskManualAcceleration` adds `delta_xy` to its position setpoint,
the tasks add `delta_heading` to the yaw setpoint;
`Autopilot::follow_estimator_reset`):

- shifted: the PositionHold point, the Land and failsafe point (the
  forced landing's brake point included), Return's climb point, the hold
  height of AltHold, PositionHold, Land and the failsafe; the heading to
  hold, in every mode;
- not shifted, because they are places: home (the fence's centre and
  Return's target; PX4 keeps its local home too, only its yaw follows a
  heading reset), mission waypoints (from latitude and longitude), the
  heights above home of Return and the mission, the take-off reference.

A full restart (the filter unhealthy) has no delta: the flags drop and
the modes fall back as for a lost estimate.

What it changes in flight (SITL, before and after): a GNSS jump of 15 m
during Land moved the vehicle 10.5 m toward the jumped point; now 1.8 m,
the wind's drift (`gnss_jump_land.toml`). A compass turned by 60 degrees
in PositionHold: two heading resets turned the airframe 62.7 degrees; now
1.1 (`heading_reset_poshold.toml`). In PositionHold a GNSS jump does not
reach a held point at all: the position is invalid one second after the
gate starts refusing it (the timeout), PositionHold falls back to
AltHold, and the reset four seconds later finds no horizontal setpoint
(`gnss_jump_poshold.toml`; the same numbers either way). Tests:
`position_resets_when_gnss_is_rejected_continuously`,
`heading_resets_when_the_magnetometer_is_rejected_continuously` (the
deltas), `a_position_reset_moves_the_held_point_with_the_estimate_not_home`.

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
heading is reset to the compass (F9).

**Open: no declination yet.** `EstimatorConfig::mag_declination_rad` is
0 and nothing sets it, so the heading is magnetic, not true. The SITL
field has a 4.4° declination and the position scenarios measure the
heading 4.6° off the truth with it; PositionHold and Return are not
disturbed by it (GNSS gives the position). PX4 takes the declination
from a world magnetic model at the GNSS position; that is roadmap D11.

`MAG_OFF_X/Y/Z` (Gauss, hard iron) and `MAG_SCALE_X/Y/Z` (diagonal soft
iron and axis gains) hold the compass calibration; the estimator uses
every sample as `(raw - offset) * scale` (`Estimator::set_mag_cal`, set
from the parameters every step; the log keeps the raw sample, which is
the body-frame field after the mounting rotation). Defaults 0 and 1 mean
"not calibrated". On a small quad the hard iron (the battery leads, the
frame's screws, the ESCs) is often larger than the Earth's horizontal
field, so an uncalibrated heading can be off by tens of degrees.

`Command::CalibrateMag` (MAVLink `PREFLIGHT_CALIBRATION` param2 1)
starts the rotate-the-vehicle calibration in
`core-autopilot/src/mag_cal.rs`. Disarmed only (`NotDisarmed`), one at a
time (`AlreadyInState`); arming cancels it. The vehicle is turned through
every attitude, as for PX4 and ArduPilot. The readings are sorted into
the eight octants around the centre of their running minimum and
maximum; a reading is kept when it is at least 0.02 G (or a tenth of
the radius) from the last one kept and its octant holds fewer than
eight. Each octant that reaches four readings raises
`Event::MagCalProgress { done }` (a bit per octant). With all eight
(32..64 readings) an axis-aligned ellipsoid is fitted by least squares
(six unknowns, normal equations, centred on the mean):

- centre = the offset; radii per axis; field = their geometric mean;
  scale per axis = field / radius (so the scales multiply to 1 and only
  the shape changes);
- **refused** (`MagCalOutcome::BadFit`) when the fit is not an
  ellipsoid or the readings are more than 6 % (rms) of the field away
  from it: a magnet or a current changed during the run, the compass is
  loose;
- **refused** (`OutOfRange`) when the field is outside 0.15..0.85 G (the
  Earth's is 0.25..0.65 G), an offset beyond 1.5 G or a scale outside
  0.8..1.25;
- not finished in 120 s: `TimedOut` (not turned through enough
  attitudes, e.g. only yawed on the desk).

A good result is written to the six parameters (in effect at once;
**Save** keeps it) with `Event::MagCalibration { outcome: Done, field_mg
}`; every other end changes nothing. Off-diagonal soft iron (ArduPilot's
`COMPASS_ODI`) is not fitted: on a small quad it is the smallest term and
the least well determined by a hand-held run; the diagonal is, because
the calibration demands readings in all eight octants. The MAVLink side:
[MAVLink contract](../reference/mavlink.md#compass-calibration).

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
