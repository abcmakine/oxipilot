# Estimator (InEKF)

> **This page describes today's estimator.** By decision DL59 it is to be
> replaced by one that follows PX4's EKF2; the decision, with the
> comparison, the cost and the staged plan, is
> ADR-0041 (Accepted, DL78, `docs/adr/0041-estimator-follows-ekf2.md`, listed
> in [Decisions](../contributing/decisions.md)). This page changes when
> the code does.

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
  filter restarts itself, the core sees the flags drop, and the restart is
  announced with its reason and count (see [On the ground without
  GNSS](#on-the-ground-without-gnss-and-restarts)).
- **Barometer in ground effect (HL1):** rotor wash near the ground raises
  the static pressure, so the barometer reads low, more with more thrust
  (Crazyflie bench, 2026-11-19: 0.8..1.2 m low at 25..29 %). The core
  says when to expect it (`Estimator::set_ground_effect`, every step, like
  the ground hint): armed and in a thrust hop, a commanded take-off (its
  ramp or until it has left the ground), or a landing descent (Land, the
  failsafe's descent, Return's descent, a mission's Land); since HL2
  (ADR-0036), also armed and landed in any mode (a stick
  take-off is expected from the ground) and a stick landing in AltHold or
  PositionHold (a descent asked for, at most 1 m/s asked or at most
  0.6 m/s measured, within 1 m of the arming height). SITL, nano with the
  wash model: an AltHold stick take-off at 0.56 m/s for 1.5 s peaked at
  1.25 m before and 0.89 m after, and its stick landing, which had not
  ended by 22 s, disarms (`althold_stick_baro_wash.toml`). While expected,
  and for 10 s after (`GND_EFFECT_HOLD_US`, PX4's timeout; cleared at
  once on the ground without it), a barometer innovation below minus one
  barometer sigma (0.5 m) fuses as zero down to the dead zone, 4 m
  (`gnd_effect_dead_zone_m`, PX4's `EKF2_GND_EFF_DZ` default), and beyond it shifted by 4 m; a reading
  above the estimate is always believed. The sigma that still passes
  (it holds the innovation at -0.5 m) differs from PX4, whose dead zone starts
  at zero, which with a noisy barometer passes only the upward half of
  the noise and lifted the simulated nano's estimate 0.66 m during a
  take-off, while the held value drives the estimate down at a
  steady rate under a constant wash. No parameter: the table had two
  free slots (one since `ARM_POS_REQ`) and both references default to 4 m, which the bench's
  offset is well inside.
- **A silent IMU (DL260, DL261, DL267):** the IMU is silent after
  `max_imu_gap_us`, **50 ms**, without a usable sample, counted on the
  step's time (`Estimator::imu_silent`, `imu_age_us`): the longest
  interval the filter integrates sample by sample. Usable is: taken by the
  filter, or marked clipped by its driver with plausible values (the
  sensor answers). Not usable: a non-finite sample, one beyond any gyro's
  range, one whose stamp does not advance (a driver repeating itself), and
  one stamped after the step that brings it, which is refused and counted
  (`imu_future_stamps`; taken, it was the newest stamp and muted every
  sample after it until time caught up). The uncertainty only moves when a
  sample arrives, so the attitude flag also drops by time: when no sample
  has refreshed the attitude for `sensor_timeout_us`, **1 s** (as PX4's
  commander calls a stale attitude invalid).
- **A gap in the samples (DL267):** the sample after a gap longer than
  50 ms turns the attitude through the gap at the mean of the rates at its
  two ends (and carries the velocity and position on its specific force at
  the middle attitude), then is the new start. What that may miss is added
  to the attitude's variance, each axis, 1 sigma:
  `gap * (|rate after - rate before| / 2 + GAP_RATE_MARGIN_RPS)`, the
  margin 5 deg/s (a change of rate shows at the gap's ends; the margin is
  what may leave no trace there, just above the still detector's 3 deg/s).
  At rest or in a steady turn a gap up to about **350 ms** keeps the tilt
  within its limit and the flight goes on; a gap across which the rate
  changed by 1 rad/s invalidates it past about **60 ms**. Invalid, the flag
  comes back on the filter's own check: in a 5 m/s turn within about
  100 ms after gaps of 0.3 to 0.9 s (bounded at 250 ms by a test). PX4's
  EKF2 adds nothing for a gap (it bounds each step's integration time
  instead); ours is stricter. A restart of the filter keeps the time the
  sensor last answered. Tests:
  `a_silent_imu_is_silent_after_50_ms_and_its_attitude_stale_after_a_second`,
  `a_short_gap_at_rest_keeps_the_attitude_and_a_long_one_does_not`,
  `in_a_turn_a_gap_costs_what_the_change_of_rate_in_it_may_hide`,
  `after_a_long_gap_in_a_turn_the_attitude_is_back_within_a_quarter_second`,
  `a_sample_stamped_in_the_future_is_refused_and_does_not_mute_the_imu`,
  `a_stamp_that_does_not_advance_is_not_a_sign_of_life`,
  `a_restart_of_the_filter_does_not_forget_when_the_imu_answered`.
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

Three resets keep the filter running but move its estimate at once:

| Reset | When | `Report` |
|---|---|---|
| Position (and velocity) to GNSS | a GNSS position refused by the gate `gnss_reset_after_us` (7 s, PX4 `reset_timeout_max`) after the last one fused (ADR-0037; at once after a longer outage); a 2D fix resets north and east only, the height, the down velocity and their covariance kept (DL464) | `diverged`, `pos_reset_ned_m`: new minus old position, NED, m; `Event::PositionReset { moved_m }` (until 2026-12-02 `EstimatorDiverged`) |
| Height to GNSS | a 3D fix whose horizontal position fuses but whose height has been refused for `gnss_reset_after_us` (7 s after the last fused height); the height, the down velocity and their covariance are set from the fix, the barometer's offset with them (see [Barometer offset](#barometer-offset), DL484) | `diverged`, `pos_reset_ned_m` with only its down part non-zero (the hold heights follow it); `Event::PositionReset` |
| Heading to the compass | the compass refused for at least `mag_reset_after_us` (5 s) and believable then (see [Compass heading reset](#compass-heading-reset)), or its first sample after a start without one (it aligns the yaw, see [Heading alignment](#heading-alignment)) | `heading_reset`, `heading_delta_rad`: new minus old yaw, wrapped; `Event::HeadingReset { delta_deg }` |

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
during Land moved the vehicle 10.5 m toward the jumped point; 1.8 m in
D7b, and 0.58 m since D7c, when Land holds on the fused velocity until
the reset (`gnss_jump_land.toml`). A compass turned by 60 degrees in
PositionHold: two heading resets turned the airframe 62.7 degrees; 1.1
once they were carried into the held heading, and since the compass reset
gate there is no reset in the air with GNSS (0.6 degrees, 0.47 m;
`heading_reset_poshold.toml`). In PositionHold a GNSS jump is held
on the velocity and the reset 7 s later moves the held point with the
estimate: 0.47 m of drift (`gnss_jump_poshold.toml`; in D7b the position
was invalid a second after the jump and AltHold drifted). Tests:
`position_resets_when_gnss_is_rejected_continuously`,
`heading_resets_when_the_magnetometer_is_rejected_continuously` (the
deltas), `a_position_reset_moves_the_held_point_with_the_estimate_not_home`.

### Barometer offset

The barometer, fused at its rate with `baro_noise_m`, leads the height;
the GNSS height (10 Hz, its `v_acc`) follows. Until 2026-12-15 a
barometer whose offset drifted took the height with it: in the PX4
comparison (finding 005, 120 Pa over 24 s in a hover at 10 m) the GNSS
height was refused from 4 m on, and when the offset ended the barometer
was refused too; nothing gave the height, SafetyOverride, and the vehicle
fell from 4 m. Now (`height_aid.rs`, DL484) the barometer is fused
less an offset, `Estimator::baro_bias_m`, which two resets set:

- the height reset to GNSS above (a fix whose height is refused for 7 s
  while its horizontal position fuses) sets it so that the barometer
  agrees with the new height;
- a barometer refused for `sensor_timeout_us` (1 s) while the GNSS
  height fuses is re-anchored to the GNSS height (the filter's plus the
  mean of the last five or so GNSS height innovations): an offset that
  jumps or ends is taken.
- a barometer refused against the estimate whose height (less its
  offset) agrees with refused GNSS heights on two fixes in a row (within
  three sigma of the two together, and both more than that from the
  estimate) resets the height to the fix at once
  (DL491). Before, when the offset ended, both sources were
  refused against an estimate 3.2 m off, nothing fused for 1 s, the
  height lost its validity and Hold started a blind descent with a
  healthy fix (finding 005's rerun). Test:
  `a_barometer_and_gnss_that_agree_reset_the_height_before_it_lapses`.

A slow drift is still followed until the GNSS height has been refused
for 7 s: in the test's ramp of 10 m over 20 s the height error reached
9.6 m before the reset brought it to 1.3 m (the GNSS frame's offset at
that seed); what the resets fix is that it no longer stays off, and no
longer leaves both sources refused. The offset
is not tracked continuously: EKF2 does that, with the GNSS height as its
reference by default, and the EKF2 port has it (E3b below). Tried here, a
bias measured against the filter's height walked 1.5 m in a minute at
rest (the barometer was its own reference), and one measured against
each fix moved the height into the GNSS frame (its origin is one fix).
Tests: `a_drifting_barometer_does_not_pull_the_height_away_from_a_healthy_gnss_for_good`
and `after_a_refused_barometer_the_height_recovers_from_gnss` (the
finding's ramp; without the resets the height stays 9.4 m off).

## Dead reckoning: how long the position stays valid (ADR-0037)

The horizontal position and velocity flags follow PX4's EKF2 (review item
F13, D7c):

- **Aiding** is a GNSS position fused (north and east both through the
  gate) or a GNSS horizontal velocity fused (north and east both). The
  barometer, the compass, the pseudo-measurements and drag fusion do not
  count.
- **Valid while aided, and for `noaid_timeout_us` (5 s, PX4
  `EKF2_NOAID_TOUT`) after the last aiding**, once a GNSS position has
  been fused since the start. A position the gate refuses while its
  velocity still fuses (a multipath jump) stays valid on the velocity; a
  receiver that went silent leaves 5 s on the IMU alone.
- **A receiver that contradicts the estimate is not silence:** while it
  keeps reporting and both its position and its horizontal velocity are
  refused (a wrong heading flies one way, the estimate goes the other),
  the flags drop after `sensor_timeout_us` (1 s), the second after which
  PX4 resets its yaw.
- **The uncertainty:** the position becomes valid with `eph` (the root of
  the north and east variances) under `EPH_VALID_M` (3 m) and stays valid
  up to `EPH_KEEP_FACTOR` (2.5, PX4's hysteresis) times it, 7.5 m.
- **The reset** comes 7 s after the last position fused (above); it
  counts as aiding.

When the flags drop the core falls back as PX4 does: PositionHold to
AltHold, Return and Mission to the failsafe's descent in place, level
without a position ([Modes](modes-and-failsafe.md#failsafe)).

| Fault, 3.4 m/s wind (SITL) | Before (main) | After (D7c) |
|---|---|---|
| GNSS jumps 15 m for 2 / 6 / 20 s, PositionHold: true drift | 131 / 132 / 130 m (AltHold) | 0.60 / 0.60 / 1.88 m, still PositionHold |
| the same in Return: touchdown from home | 27.4 / 27.7 / 27.3 m (level descent) | 0.75 / 0.74 / 1.41 m |
| the same in a mission holding a waypoint: worst distance from it | 1.1 / 10.9 / 9.8 m, the mission abandoned | 1.2 / 1.2 / 14.8 m, the mission goes on |
| GNSS lost for good, PositionHold: drift by 40 s later | 116 m | 125 m (5 s held, then AltHold) |
| GNSS lost for good, Return: touchdown from home | 50.2 m | 31.1 m |
| mission, GNSS lost for good: worst from the waypoint | 53.8 m | 53.9 m |

A glitch longer than the reset time is followed: the estimate is reset
to the wrong receiver, the points that mean "here" move with it (no
lurch), but home and waypoints are places and are flown up to the jump
off until the reset back (14.8 m in the 20 s mission case), as in
PX4. A slow wrong drift stays inside the gate and is
followed in part: a receiver walking 0.3 m/s for 40 s with its Doppler
right moved the vehicle 8.7 m of the 12 m (`gnss_walk_poshold.toml`).

Scenarios: `gnss_glitch_{2s,6s,20s}_{poshold,return}.toml`,
`gnss_loss_{poshold,return}.toml`, `gnss_walk_poshold.toml`; the mission
in `sim/runner/src/tests_dead_reckoning.rs`. Tests:
`a_refused_position_is_flown_on_the_fused_velocity_with_a_growing_uncertainty`,
`without_any_gnss_the_position_is_valid_for_the_dead_reckoning_time_only`,
`a_receiver_whose_position_and_velocity_are_both_refused_ends_the_dead_reckoning_in_a_second`,
`the_position_uncertainty_check_has_hysteresis`.

**Open:** the heading is not checked against the GNSS velocity (PX4's
EKF-GSF emergency yaw reset): a compass turned and believed in
flight still makes the position invalid within a second rather than being
corrected. No event says "dead reckoning" yet.

## On the ground without GNSS, and restarts

Cube Orange, 2026-12-01 (CO16, `main` aa50ef2): turned hard by hand for
70 s with no GNSS fix, at up to 670 deg/s, then put down. The on-board
log streamed into the ground station's tlog (`logget --tlog`, LOG_MODE 1:
IMU at 10 Hz, outputs at 1 Hz, events; not replayable) showed:

- after the turning the estimate believed it moved at 10 m/s, and its
  accelerometer bias had run to the old 2 m/s² limit (12 degrees of tilt
  at rest);
- at rest the zero-velocity update was refused by the innovation gate, so
  the velocity kept growing on the tilt error, to 108 m/s, and at 143 s
  the health check restarted the filter: `EstimatorDiverged`, which the
  firmware did not send, so the restart was silent;
- the yaw rate read -1.6 deg/s at rest (the raw gyro read +0.46): a gyro
  bias learned wrong, which nothing observes without a compass.

The causes and what changed (`rest.rs`; DL393), after PX4 EKF2:

- **A hard turn is read as bias.** A MEMS gyro reads within about a
  percent of the true rate; a hard turn hides that rotation as a tilt
  error, and the fixed position then pushed it into the biases: in
  simulation a gyro 1 % high, turned at up to 4 rad/s, put 4.6 deg/s into
  the gyro bias (past the still test's 2.9, so the vehicle at rest never
  counted as still) and 1.9 m/s² into the accelerometer bias.
- **The accelerometer bias** is held within 0.4 m/s² (PX4
  `EKF2_ABL_LIM`; it was 2.0) and not learned while the rate envelope is
  over 3 rad/s or the specific force envelope over 25 m/s² (PX4
  `EKF2_ABL_GYRLIM`, `EKF2_ABL_ACCLIM`, 0.5 s decay), nor, on the fixed
  position, on an axis more than 15 degrees from the vertical (PX4
  `updateIMUBiasInhibit`): the gains of those states are zeroed. The gyro
  bias is not learned in a hard manoeuvre either (this project's: PX4's
  gyro bias inhibit is a placeholder).
- **Moved on the ground without GNSS** the fixed position is held at
  0.5 m (PX4's value off the ground; it was the in-air 10 m), and when it
  is refused the position goes back to the reference and the velocity to
  zero (PX4 `resetFakePosFusion`). In the air nothing changed.
- **At rest on the ground** the zero velocity is fused without a gate (PX4
  `ZeroVelocityUpdate`); one the gate would have refused resets the
  velocity to zero instead of shoving the attitude and the biases. Every
  0.2 s the mean gyro is fused as the gyro bias, also without a gate (PX4
  `ZeroGyroUpdate`), so a bias learned wrong is relearned at rest, about
  z too. In the same window the mean specific force is gravity: a tilt
  more than 3 degrees from the accelerometer's down (beyond the 2.3 a
  bias at the limit can stand for) is turned onto it, with a tilt
  uncertainty of 0.02 rad (`TILT_RESET_RAD`; this project's, where PX4
  waits for its fake position, or fuses gravity when `EKF2_IMU_CTRL` asks
  for it, off by default). Through the velocity alone the Cube took 50 s
  for 13 degrees.
- **Not chosen: a gyro scale term in the attitude variance.** Growing the
  tilt variance with the rotation rate fixed the hand turning in
  simulation but made a 4 rad/s roll read as an invalid attitude (the
  tilt cut-off tests went to the failsafe): an aggressive flight would.
- **Restarts are announced and counted.** `Report::restart` says which
  health check failed (`RestartReason`: not finite, negative variance,
  tilt, heading, velocity, position); `Estimator::restarts` counts them
  across restarts; the core sends `Event::EstimatorDiverged { reason,
  count }`, the firmware `ESTIMATOR RESTARTED #n: <reason>` (critical), and
  a GNSS position reset, no restart, is now `Event::PositionReset {
  moved_m }`. PX4 does not restart on large variances: it bounds them
  (`constrainStateVariances`, 1e6 for velocity and position). The limits
  here stay as restarts, now never silent.

Tests (`tests/turned_by_hand.rs`):
`turned_hard_by_hand_then_put_down_the_estimate_settles_at_once` (a gyro
1 % high, 60 s at up to 4 rad/s and 3 m/s², then 5 s still: the
accelerometer bias stayed within 0.4 m/s² where it reached 1.9, the tilt
is within 2 degrees, the velocity under 0.3 m/s, no restart; the tilt
during the turning is not held, as in PX4 without aiding),
`at_rest_a_large_velocity_error_is_removed_not_refused` (10 m/s left over:
before, it stayed),
`a_gyro_bias_learned_wrong_is_relearned_at_rest_without_a_compass`
(1.6 deg/s off: before, it stayed),
`a_restart_is_reported_with_its_reason_and_counted`.

**Open:** the yaw at rest is still moved a little by a GNSS position
through the position's attitude coupling (seen in
`a_distrusted_compass_is_not_fused_until_it_follows_a_turn`, which runs
without GNSS). The fixed position in the air keeps its old behaviour.
The fix is checked in simulation only; the bench check is the Cube's hand
turning test.

## A fixed wing without GNSS

A plane in flight without GNSS was treated as a multirotor, twice (DL-new):

- **The fixed position.** The loose fixed position in the air (10 m)
  held the vehicle at its last position until the gate refused it. A
  hover without GNSS is near still and that bounds its drift; a plane
  at 15 m/s is not, and each fused one took speed off the estimate and
  put the difference into the tilt.
- **The drag model.** `EKF_DRAG` says the horizontal specific force is
  rotor drag. On a plane it is thrust, drag and lift: the model read the
  cruise as braking (0.75 m/s² at 15 m/s with the simulator's 0.05).
  The simulator sets `EKF_DRAG` from its quad whatever it flies.

Together, in SITL with GNSS off from the start, the estimated speed fell
from 14 to 9 m/s in 6 s while the plane sped up from 15 to 17 (it was
diving); the estimated pitch
read +1.4 deg with the true pitch at -3.3, so Stabilize, holding the
estimate level, flew the trainer into the ground 12 s after the launch.
Each fix alone was not enough: without the drag fusion it touched down
after 15 s, without the pull of the fixed position after 41 s (the drag
fusion jumped the velocity by 10 m/s once).

What changed (`EstimatorConfig::fixed_wing`, set from the vehicle):

- A plane never fuses the drag model (`construct.rs`: its coefficient is
  zero whatever `EKF_DRAG` says).
- A fixed wing in the air estimated faster than 5 m/s over the ground
  (`FIXED_WING_MOVING_MPS`, PX4's `LNDFW_VEL_XY_MAX` default) takes the
  fixed position where it is now (`rest.rs`): zero innovation, so it
  moves no state and only bounds the position's variance (without it the
  variance grew until the filter restarted, `NegativeVariance`, 46 s
  after the launch).
  Slower, it is held where it was as before: a plane that landed without
  a position is never landed for the core (`plane/landed.rs`), so no zero
  velocity holds it on the ground; with nothing at all its velocity
  walked to 23 m/s and the filter restarted 130 s after the touchdown.

The tilt then rests on the IMU, the barometer and the compass. In SITL,
120 s of Stabilize with five turns up to 45 degrees keeps the tilt within
1.1 degrees and the height within 0.2 m (`no_gnss_stabilize_turns_*`);
an RC loss flies the hold, the powered circle and the gliding circle of
ADR-0052 section 6.3 within 2.5 degrees and touches down at 1.3 to
2.0 m/s (`no_gnss_rc_loss_circle_glide_*`). Without the world magnetic
model the heading is off by the declination (`MAG_DECL`, 6.1 degrees in
SITL): that is not a tilt error, and the scenarios' `max_tilt_error_deg`
compares the vertical in the body so that it leaves the heading out.

The multirotor is unchanged: every scenario log outside the new ones is
byte for byte the same as before. PX4 does more for a plane without GNSS
(airspeed and sideslip fusion, wind states); there is no airspeed sensor
here yet.

## Gyro bias and calibration

There is no stored gyro offset and no calibration step in the setup. The
start-up (`accumulate_init` / `try_finish_init`) waits for a still window,
takes the mean gyro reading as the bias `bg` and the filter tracks it from
then on (limited to 0.2 rad/s), and relearns it at rest on the ground
([zero rate update](#on-the-ground-without-gnss-and-restarts)). `State::gyro_rps` is the reading with the
bias taken off; `State::gyro_bias_rps` is the bias.

The 0.2 rad/s limit was looked at again after the PX4 comparison's
finding 002 (a z bias of 2 to 5 deg/s learned from a frozen compass) and
kept (DL482): 0.035 to 0.09 rad/s is within it, and a limit tight enough
to stop it would also refuse the bias of an uncalibrated MEMS gyro. The
[frozen compass](#frozen-compass) check removes the cause instead.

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
PX4 does.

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
heading may be reset to the compass (F9), only when the compass is
believable ([Compass heading reset](#compass-heading-reset)).

## Compass heading reset

A compass the gate refuses has two explanations: the heading estimate
drifted (the compass is right), or the compass is wrong (an uncalibrated
hard iron offset, a disturbance). Until 2026-12-01 a compass refused for
5 s reset the heading to its latest sample whatever the vehicle was
doing: on the Cube Orange, with a compass never calibrated, the heading
jumped by 47 degrees while the board was turned by hand and by 229
degrees when it was set down, from a heading that was right
(`target/cube-yaw-listen.csv` on the bench machine). Now
(`mag_check.rs`, `fuse_mag`; DL388):

- **A window, not a sample.** The refused samples since the first
  refusal are gathered: the spread of the innovation, of the field
  strength, and how far the estimate's yaw swept. A good compass's
  innovation stays the same through any turn and tilt (the estimate and
  the compass turn together); an offset adds a body-fixed vector, so the
  measured heading and strength change with the attitude. After
  `mag_reset_after_us` the window is judged: innovation spread over 15
  degrees, strength spread over 15 %, or a mean strength outside
  0.05..0.85 G (PX4's band without a world model) is **inconsistent**;
  steady through a yaw sweep of 45 degrees is **tested consistent**;
  steady with hardly a turn is **untested consistent**.
- **Distrust.** An inconsistent compass is distrusted
  (`Estimator::mag_distrusted`): no reset until a tested window clears it,
  since a steady reading at rest says nothing about an offset. Since
  2026-12-02 it is also not fused (PX4's `mag_fault`): its samples only
  feed the window until a turn it follows takes it back. Fused inside
  the gate, such a compass still pulled the heading whenever its error
  passed through zero.
- **When a reset may happen.** A consistent window resets the heading to
  its **mean** innovation, only while the vehicle turns slower than 10
  degrees/s (`MAG_RESET_RATE_MAX_RPS`) or is at rest: never a snap in the
  middle of a turn. With GNSS aiding, only at rest on the ground (the
  ground hint and the IMU still test): in the air the GNSS-aided estimate
  keeps the heading.
- **Never silent.** Every reset is `Event::HeadingReset { delta_deg }`,
  sent as `heading reset to compass: +174 deg`; a compass refused and not
  believed is `Event::CompassInconsistent`, sent once as `compass
  inconsistent: heading kept` (when it becomes distrusted, or once per
  refusal while GNSS holds the heading in the air).

**The 5 s timer, ground and air.** PX4's EKF2 has the same timer
(`reset_timeout_max`): when its compass fusion has failed that long it
resets the heading to its low-passed compass if it has no north-east
aiding or is at rest (its land detector's at rest), and otherwise stops
the compass. The timer stays here as the shortest window a verdict needs,
on the ground and in the air alike, with PX4's split: with GNSS in the air
the compass does not reset the heading. If the heading is really wrong
there, the GNSS velocity is refused, the aiding drops after
`sensor_timeout_us` ([dead reckoning](#dead-reckoning-how-long-the-position-stays-valid-adr-0037))
and a believable compass may reset it again. PX4 also learns the
compass's offsets in flight (magnetometer bias states); this filter has
none, which is why the turn test stands in for them.

**In a GNSS-aided hover (DL483).** The rule above assumes a wrong
heading shows in the GNSS velocity. It does only while the vehicle
accelerates: in a hover a heading error is never refused, and a gyro
bias learned wrong (a frozen compass, below) keeps turning it. The PX4
comparison (finding 002) measured 45 to 159 degrees in such a hover
with a healthy compass refused. So with GNSS in the air a consistent
compass may still reset the heading when all three hold:

- the GNSS velocity carried no heading information over the whole
  window: the estimate's horizontal acceleration, taken over 0.5 s
  spans, stayed under 0.5 m/s² (`heading_obs.rs`; PX4's
  `EKF2_MAG_ACCLIM` idea);
- the window's mean field strength is within 15 % and its mean
  inclination within 10 degrees of the world magnetic model at the
  position (`MagWindow::matches_model`; PX4's `EKF2_MAG_CHECK` idea,
  tolerances this project's); without a model value, no reset;
- the compass had not been fused for `sensor_timeout_us` (1 s) before
  its refusal began (it was frozen or absent). A refusal that starts
  right after a fused sample is the compass's own jump, since the
  heading cannot move by the gate between two compass samples: a field
  turned 60 degrees by steel keeps the strength and the inclination, and
  this is what keeps it out.

An offset compass that passes the model check is a few tens of degrees
off at most; the check is what stands between it and the heading.

What it changes: a forced Return with the compass turned 180 degrees came
119.9 m from home (the reset turned the heading and Return flew away);
now 38.1 m, the heading reset only after touchdown
(`fence_compass_return.toml`). Tests (`tests/mag_reset.rs`,
`mag_check/tests.rs`):
`an_uncalibrated_compass_does_not_move_a_good_heading_while_turned_and_set_down`
(an offset larger than the horizontal field, turned for 30 s and set down
for 15 s: no reset, reported once),
`a_drifted_heading_with_a_consistent_compass_is_corrected_after_the_turn_not_during_it`,
`a_steady_compass_never_shown_wrong_still_corrects_a_heading_at_rest`,
`in_flight_with_gnss_a_disturbed_compass_is_reported_not_believed`,
`in_flight_without_gnss_a_consistent_compass_corrects_a_drifted_heading`,
`a_distrusted_compass_still_fuses_inside_the_gate`,
`in_a_gnss_hover_a_compass_back_after_silence_corrects_a_drifted_heading`,
`in_a_gnss_hover_a_compass_unlike_the_model_does_not_reset_the_heading`,
`a_window_matches_the_model_only_within_its_strength_and_inclination`.

### Frozen compass

A compass that repeats one reading (a stuck sensor or driver) was fused
as fresh: it pinned the heading while the vehicle turned, the filter
explained the gyro's real yaw rate as gyro bias, and with the
bias-corrected rate at zero the vehicle turned unnoticed (the PX4
comparison's finding 002: the z bias walked to 2 to 5 deg/s, the
heading 36 degrees off while frozen, 28 m off the hold point at the
landing). PX4 flags a magnetometer whose data stop changing as stale.

`mag_frozen.rs` checks every reading before it waits for fusion: a
reading bit-identical to the one before, for at least 250 ms, while the
gyro (minus the bias estimate when the reading first appeared, not the
filter's current one, which the frozen reading pulls) turned the body by
5 degrees, is frozen. The turn condition is this project's: a noiseless
simulated compass on a still vehicle repeats itself honestly. When a
freeze is found the estimator undoes what the frozen samples taught it:
the gyro bias goes back to its value at the reading's first appearance
and the yaw is turned to where the gyro says it is (a heading reset with
its delta); the freeze is announced as `Event::CompassInconsistent`.
Frozen readings are not fused; ten readings in a row, each different
from the one before, thaw the compass (a sensor that changes now and
then and sticks again stays frozen). `Estimator::mag_frozen()` reports
the state.

Tests (`tests/mag_frozen.rs`, `mag_frozen/tests.rs`):
`a_frozen_compass_does_not_move_the_gyro_bias` (3 deg/s for 12 s, as
in the finding: bias within 0.01 rad/s, heading within 6 degrees
throughout), `a_frozen_compass_is_reported_and_its_heading_undone`,
`a_healthy_compass_after_a_frozen_one_keeps_the_heading_in_a_hover`,
`a_noiseless_compass_on_a_still_vehicle_is_not_frozen`.

**Open:** one compass only (the estimator takes the latest sample of
any): two compasses that disagree are not compared yet. The world-model
strength and inclination check gates only the hover reset above, not
the fusion itself (EKF2's field checks are package E5's). The sim
runner has no stuck-sensor fault, so the frozen compass has no TOML
scenario yet.
The bench case is not replayed (the CSV holds the estimate, not the raw
compass); the Cube hand-turning test is the check.

**Declination (DL481, an interim step ahead of ADR-0041 E5).** The
heading is true, not magnetic. `declination.rs` keeps the declination in
use, in ADR-0041 decision 5's order as far as this filter can follow it
(it has no Earth field states): the [world magnetic
model](#world-magnetic-model)'s at the GNSS position, else
`EKF_MAG_DECL` (degrees, from the next boot; it stands for EKF2's saved
`EKF2_MAG_DECL`), which is 0 unless set. The model is looked up at the
first GNSS origin and again when the position has moved 0.1 degree from
the last lookup; a new value is applied when it differs from the one in
use by more than a degree, as EKF2 does. The first model value also
turns the yaw by the change (the yaw came from the compass under the
configured value and no GNSS velocity had been fused yet), reported as a
heading reset in the air (on the ground, the usual first fix before
arming, there is no held heading to carry it into, and a warning at
every boot would be noise); a later change is left to the compass
fusion. Not yet:
EKF2 writes its declination to the parameter on disarm, and fuses the
declination as an observation while the compass is the only heading
aid; both are E5's. The PX4 comparison measured the magnetic heading
3.3 degrees off the truth at the SIH origin (declination 3.7 degrees);
the SITL field (`sim-sensors`) is now the model's at its origin, so the
simulated vehicle sees the declination the filter applies. Tests
(`tests/declination.rs`):
`the_first_gnss_position_turns_a_magnetic_heading_to_true`,
`without_gnss_the_configured_declination_is_used`,
`the_declination_follows_a_long_flight_only_past_a_degree`,
`a_position_off_the_globe_keeps_the_declination`.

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
every attitude, as for PX4. The readings are sorted into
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
}`; every other end changes nothing. Off-diagonal soft iron is not
fitted: on a small quad it is the smallest term and
the least well determined by a hand-held run; the diagonal is, because
the calibration demands readings in all eight octants. The MAVLink side:
[MAVLink contract](../reference/mavlink.md#compass-calibration).

## World magnetic model

Where the declination comes from (ADR-0041, decision 5): with a GNSS
position, from the World Magnetic Model at that position, as EKF2 does by
default. `core_estimator::magmodel::lookup(lat_1e7, lon_1e7)` returns the
declination, inclination (both rad) and total strength (Gauss) by
bilinear interpolation of a table on EKF2's grid: 10 degrees, latitude
-90..90 by longitude -180..180, 19 x 37 points, three `i16` tables
(0.01 degree, 0.01 degree, 10 nT), 4218 bytes. The declination's corners
are unwrapped across +-180 degrees before they are interpolated. A
position off the globe or a non-finite one gives `MagField::NEUTRAL`
(strength 0, `is_known()` false); the lookup does not panic and uses no
`f64`. It is made when the position moves, not per step.

How good the 10-degree grid is, against the model itself on a 1-degree
grid: declination within 2.2 degrees up to 50 degrees of latitude and up
to 10 degrees near the south magnetic pole (55 to 60 S); inclination 3.6
degrees; strength 560 nT. At the publisher's test points on the grid the
lookup is exact to the table's rounding (0.00 degree, 4 nT).

**The table is generated, not written.** `tools/magtable` (a host tool,
`f64`, not part of the build) reads the public coefficient file
`tools/magtable/data/WMM.COF`, evaluates the spherical-harmonic model
itself (WGS84 geodetic to geocentric, degree 12, reference radius
6371.2 km) at height 0 for the date `TABLE_YEAR`, and writes
`crates/core-estimator/src/magmodel/table.rs`. Its tests check that the
model reproduces the publisher's 112 test values and that the committed
table equals the tool's output, so an edited table or a changed tool
fails `cargo test`. The data's source, checksum and terms (public
domain) are in `tools/magtable/data/README.md` and `docs/licensing.md`.

**The model expires.** WMM2025 (epoch 2025.0) is valid until
2029-12-31; the table is evaluated for 2027.5, the middle of that span,
and leaves the secular change out (up to about 0.5 degree a year at high
latitudes). When NOAA NCEI publishes WMM2030 (expected at the end of
2029):

1. Download the new coefficient file and test values from NCEI (only
   from there), check the file's shape, replace the files in
   `tools/magtable/data/` and update their URL, date, SHA-256 and terms
   in its `README.md` and in `docs/licensing.md`.
2. Set `TABLE_YEAR` and `EXPIRES` in `tools/magtable/src/lib.rs` (and
   the test values the tool's and the lookup's tests name).
3. `cargo run -p magtable -- --write`, then `cargo run -p magtable --
   --report` to see the grid's error; `cargo test -p magtable -p
   core-estimator`.
4. A decision-log row for the new epoch.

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
`crates/core-estimator/src/lib.rs` (the fusions themselves and their
Jacobian rows are in `fusion.rs`, the scalar update in `scalar.rs`, the configuration in `config.rs`): GNSS position, GNSS velocity (of the
fix whose position went a step earlier), barometer, magnetometer, the
pseudo-measurements (zero velocity on the ground, drag in the air) and
the pseudo fixed position. A source is at most three scalar updates; a
newer sample replaces a waiting one of the same source; a waiting source
is served within a few milliseconds. When fusions kept the prediction
waiting for twice its interval, the prediction goes first and the sources
wait one step. PX4 instead runs the whole filter at 100 Hz in a thread
the rate controller can interrupt; ADR-0041 proposes EKF2's rate inside
the step. A new
measurement type (airspeed, sideslip, optical flow for a fixed wing or a
VTOL) is one more entry in the list, and the worst step does not grow
with the number of sources.

## Heading alignment

As PX4's EKF2 (DL326). At the start the tilt comes from the averaged
accelerometer; the yaw from the compass when a sample is there, otherwise
zero. A yaw from the compass is **aligned** (`Estimator::yaw_aligned`,
EKF2's `yaw_align`); a yaw of zero is not, and only a heading source
aligns it later. Today the compass is the only one: its first sample
resets the yaw to the measured heading (`heading_reset` with the change,
so the core turns its held heading) and aligns it. PX4 also aligns from
GNSS yaw, vision yaw and its yaw estimator (EKF-GSF: GNSS velocity
against the IMU in flight); none of those is here.

While the yaw is not aligned and not observable (PX4's
`heading_observable`: no GNSS aiding, or the vehicle at rest, still for
`still_confirm_us`), it is **held**: its correlations are cut after every
covariance prediction, its variance stays at `UNALIGNED_YAW_VAR`
(9 rad², unknown), and every measurement row drops its yaw entry and gives
it no gain. It then follows the gyro alone. Before this, the barometer,
the zero-velocity and fixed-position pseudo-measurements turned it through
their small correlations with its 9 rad² variance (host test, a still
board without a compass: 0.05 rad in 60 s, 0.15 rad in 100 s beyond the
gyro; the Cube bench, 2026-11-27, read another yaw at each boot). With
GNSS aiding while the vehicle moves the yaw is observable and is corrected,
as in PX4, but it is not aligned by it.

Tests: `without_a_compass_the_yaw_starts_at_zero_and_only_the_gyro_moves_it`,
`a_compass_at_the_start_aligns_the_yaw_at_once`,
`a_compass_that_starts_late_resets_the_yaw_to_its_heading_and_aligns_it`,
`without_a_compass_gnss_at_rest_does_not_turn_the_heading`,
`without_a_compass_gnss_in_motion_corrects_the_heading_but_does_not_align_it`.

## Flags

`State::flags` tells the core what it may rely on: attitude (its
uncertainty, and a sample within the last second), heading (aligned by a
heading source and its uncertainty under 0.15 rad: PX4's
`heading_good_for_control`), horizontal velocity and position (only with
real GNSS, never from a pseudo-measurement), vertical. Modes and arming
check these flags: the position modes need the heading
(`supports_position_control`), Stabilize and AltHold do not
([Modes](modes-and-failsafe.md)).

## The EKF2 filter (not yet in use)

> **Not in use.** Packages E1, E2, E3 and E3b of ADR-0041 wrote the new
> filter beside today's: E1 the state layout and the covariance
> arithmetic, E2 the delayed filter with the IMU and the barometer, E3
> GNSS (quality checks, position and velocity fusion, resets, dead
> reckoning), E3b GNSS height with the height reference and the bias
> between the height sources; nothing in the core calls it until E7. The
> equations, as implemented, are ADR-0041 part 5; the measured cost
> part 4; every E2, E3 and E3b behaviour with the EKF2 rule it follows is
> in the ADR's "E2 notes", "E3 notes" and "E3b notes".

Module `core_estimator::ekf`:

| File | Holds |
|---|---|
| `state.rs` | the layout of the four state sets (24, 22 without wind, 18 without the magnetic states, 16 without both; the terrain state in every one), the nominal state, the error injection (attitude as a navigation-frame rotation, the rest additive) |
| `covariance.rs` | the nominal prediction (the delta velocity, in the period's end frame, rotated with the updated attitude, as EKF2; DL469), the block-form covariance prediction in place (no scratch matrix), the process noise, and a dense `F P F^T` kept only as the tests' and the timing's reference |
| `fuse.rs` | one scalar fusion: EKF2's innovation gate and variance checks, the Joseph update expanded to O(N^2) on the upper triangle, a gain mask for held states |
| `output.rs` | the output predictor: every IMU sample carries the output forward, every correction pulls it towards the delayed state with `TAU_VEL` and `TAU_POS` (0.25 s), alignment and resets shift its history |
| `buffer.rs` | the fixed-size ring (storage 32) of the IMU queue, the observation queues and the output history, with EKF2's "newest at or before the horizon" take |
| `imu.rs` | one sample's increments, EKF2's down-sampling to the 10 ms filter period (quaternion accumulation for coning, frame rotation of the delta velocity for sculling), the clipped axes |
| `init.rs` | the tilt alignment (filtered specific force onto up, within 0.8..1.2 g and below 15 deg/s) and EKF2's initial variances |
| `baro.rs` | barometer height at the horizon: gate, start (as the reference, or through its bias), reset after 5 s or 0.5 s of bad vertical acceleration, the ground-effect dead zone (4 m) |
| `hgt_bias.rs` | the bias of a height source against the filter's height, estimated while the source fuses and is not the reference (EKF2's height bias estimator) |
| `gnss_hgt.rs` | GNSS height at the horizon, the height reference and its fallback, the height origin, the height resets |
| `health.rs` | variance and state limits, the numerical-fault reset, bias-learning inhibition, the clipping and bad-vertical-acceleration checks |
| `checks.rs` | PX4's GNSS quality checks on every receiver sample (fix, satellites, PDOP, accuracies, spoofing, jamming, drift at rest), strict and relaxed, and the 10 s of passing before a receiver is used |
| `gnss.rs` | GNSS velocity and horizontal position at the horizon: the receiver delay, the gates, start, fusion, the reset or stop after 7 s, `GPS_MODE` 0 and 1, the receiver fault; the queue of scalar operations |
| `reset.rs` | the horizontal velocity, horizontal position and yaw resets with their deltas, and the local origin |
| `aiding.rs` | fake position (which aligns the tilt before GNSS), the dead-reckoning status, the position and velocity accuracy and the valid flags with their hysteresis |
| `filter.rs` | `Ekf<N>`: the current half, the delayed half, the queues and the correction between them, and the schedule of one unit per step; `filter/config.rs` the configuration, `filter/current.rs` the current half's calls, `filter/delayed.rs` the delayed half's units |
| `magmodel` | a re-export of the crate's [world magnetic model](#world-magnetic-model) (`core_estimator::magmodel`, E4); the filter has no table of its own |

The arithmetic is generic over the number of error states; a build
uses one set, `ekf::STATES`, chosen by the crate feature `ekf-22`,
`ekf-18` or `ekf-16` (none: 24). In E7 the board file chooses it
(ADR-0041 decision 3).

Cost: `cargo test --release -p sim-runner timing_ekf -- --ignored
--nocapture` prints, per set, the operation counts, the host time of one
prediction and one scalar fusion, and the RAM; the board's numbers come
from a firmware built with the feature `ekf-bench`, whose boot bench adds
an `ekf<N> us pred min/mean/max fuse min/mean/max mag mean` status text.

### How a sample travels (E2)

The filter keeps the two halves of ADR-0041 part 6 apart. Each IMU
sample goes to `Ekf::on_imu`: the output predictor carries the current
output forward, and the down-sampler adds the sample to the period;
every 10 ms the period's increment enters the IMU queue and the output
is stored in its history. A barometer sample goes to `Ekf::push_baro`,
which converts it to a height and queues it with its time (less
`BARO_DELAY` and half a period); `Ekf::push_flags` queues the land
detector's in-air and ground-effect flags the same way.

`Ekf::run_delayed_unit`, called once per step, works 200 ms in the past
(the fusion horizon: the queue's 20 entries). When the queue is full it
takes the oldest period and runs its units, one per call: `Predict` (the
alignment filters, the tilt alignment on the first still period, the
bias-learning inhibition, the state and covariance prediction) and
`Control` (the system flags, the tilt monitor, the heading request and
the GNSS control, E3) and `Height` (the vertical accelerometer health,
the ground-effect flag, the barometer, the GNSS height and the height
reference's fallback (E3b), then fake position); scalar
fusions a unit has queued run in `Fuse` units in between (E3, below).
After the last unit it writes the correction: the delayed state and its time. The
next `on_imu` or `output` applies it to the output predictor, which
compares it with its stored output of the same instant and pulls the
whole history and the current output towards it. If the units fall
behind, the queue grows past 20 and the excess is reported as the time
slip.

With the IMU and the barometer only, the height and vertical velocity
are observed; the horizontal states are held by fake position (E3), which
also levels the tilt as EKF2 does before GNSS. In the simulator's
open-loop hover the height stays within 0.08 m of the truth over 30 s
(`sim/runner`,
`ekf2_filter_with_imu_and_barometer_holds_the_height_of_a_hover`): the
barometer is the reference by fallback (EKF2's configured reference is
GNSS) and starts through its bias, without resetting the height; with
the barometer as the configured reference, which resets the height to
its first reading, the same hover gives 0.39 m.

### GNSS (E3)

A receiver sample goes to `Ekf::push_gnss` with what the vehicle is
doing (armed, in air, at rest). PX4's quality checks run on it first:
the strict set against the `GNSS_REQ_*` thresholds must pass for 10 s
before the receiver is used; once it has, in flight a strict failure
falls back to fixed relaxed limits. The sample then enters the queue
with its time less the receiver delay (110 ms, PX4's
`SENS_GNSS0_DELAY`) and half a period.

At the horizon the `Control` unit takes it. Velocity and position are
used only with the tilt and the yaw aligned (until the compass package,
the caller gives the heading with `Ekf::align_yaw`). The velocity is
fused with variance `max(sacc, 0.3 m/s)^2` (the down axis 1.5^2 times
that), the position with `max(hacc, 0.5 m)^2`, both behind 5-SD gates;
the first position fixes the local origin. Seven seconds without a
fusion reset the source to the receiver in `GPS_MODE` 0, and the reset
delta is reported (`Status::resets`); in `GPS_MODE` 1 a refused
position is not reset while the velocity still fuses: the receiver is
marked faulty and the filter dead-reckons until it agrees again.

The horizontal solution is valid while GNSS aided within the last
second, and for `NOAID_TOUT` (5 s) of dead reckoning after; on top, the
accuracy test of ADR-0037 with PX4's hysteresis: valid below 5 m (PX4's
`COM_POS_FS_EPH`; ADR-0037's 3 m until DL180), the root of the north
and east variances, after a second of passing, kept up to 12.5 m. The
velocity flag uses 1 m/s the same way.

**Schedule.** The control decides in one unit and queues its scalar
fusions and resets in EKF2's order; they run one scalar per unit
(`Config::fusions_per_unit`), so no step carries more than one
94 us scalar or the 134 us prediction (the F405's measured costs). A
GNSS period is eight units at 1 kHz (seven before the GNSS height,
E3b), five with two scalars per unit at 500 Hz; the estimate is the
same either way. Measured on the host: in
the simulator's hover with GNSS, the horizontal position within 0.21 m
of the truth and the velocity within 0.09 m/s
(`ekf2_filter_with_gnss_holds_position_and_velocity_in_a_hover`); the
filter's RAM is 9 840 B for 24 states (9 640 B before E3b). ADR-0037's
tests run against the new filter in `ekf/tests_e3/adr0037.rs`.

### GNSS height and the height reference (E3b)

Every height source observes the same down position; one of them is the
**height reference** and the height follows it. The configured
reference is `Config::hgt_ref` (EKF2's `EKF2_HGT_REF`): GNSS by
default, as in EKF2, or the barometer. Every other source fuses through
a **bias**, its reading less the filter's height, estimated while it
fuses (process noise 0.13 m/s/sqrt(Hz), a 3-SD gate, faster growth when
its innovations keep one sign); the reference's bias is held. So with
GNSS as the reference the barometer's pressure offset and its slow
drift go into its bias, and with the barometer as the reference the
receiver's height offset does.

When the reference stops (GNSS: no sample for 1 s, 5 s without a
fusion, or GNSS fusion stopped), the first source still fusing in the
fallback order takes over (GNSS, barometer for a GNSS reference; the
other way round for a barometer reference), with the bias it has
learnt, so the height does not jump. The configured reference takes the
reference back when it starts again: it fuses if its reading is inside
the gate, otherwise the height is reset to it. A source refused for the
5 s height timeout stops while another fuses; a reference whose
refusal outlives every source resets the height. In `GPS_MODE` 1 a GNSS
height may not be reset to while the barometer fuses: it is marked
faulty and starts again only after 5 s inside its gate.

GNSS height uses the receiver's vertical accuracy, at least 1.5 times
`GPS_P_NOISE` (0.75 m), capped at `NOAID_NOISE` without another height
source, behind the position's 5-SD gate, and the `GPS_CTRL` bit 1 (value 2). The
height origin (EKF2's origin altitude) is set by the configured
reference's first start; the published origin's height stays the
receiver's height at the horizontal origin (DL143).

In the simulator's hover (`ekf2_filter_with_gnss_height_holds_the_height_and_falls_back_to_the_barometer`)
the height stays within 0.21 m of the truth on GNSS, within 0.15 m on
the barometer for the 6 s the receiver is silent, and within 0.18 m
after GNSS takes the reference back, with no height reset. The tests are
`ekf/tests_e3b.rs`.
