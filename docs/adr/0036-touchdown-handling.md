<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0036: Touchdown handling

**Status:** Accepted (2026-11-21, owner via the coordinator; work package
HL2; amended the same day for HL3, below). Amends ADR-0024 (6.7, the hop's end), ADR-0030 (decision 4, maybe
landed) and ADR-0010 (the IMU sample). Closes H1 to H4 of
`docs/reference-comparison-2026-11-21.md`.

Why a new ADR and not ADR-0030: ADR-0030 is the rate loop and the take-off
(what PX4's control does in the air and when it leaves the ground); this
is what every landing does at its other end, across modes, the estimator,
the drivers and the log. It touches ADR-0030 in one place (the integrator
freeze) and says so.

## Context

- A Crazyflie tipped over three times of three at the end of a 70 % thrust
  hop (2026-11-21). HL1 made the hop end through Land; the tip-overs were
  not reproduced (the simulated floor cannot tip a vehicle).
- The review of that day found that from the moment a touchdown is
  suspected until it is believed (0.3 s confirm, 0.7 s thrust ramp) only
  the collective came down: the attitude target kept whatever the
  position loop or the sticks asked for, the horizontal velocity
  integrators kept the wind's share, the rate integrator kept running
  above PX4's idle threshold, and the mixer's airmode raised the motors on
  one side to make room for torque at a thrust going to zero. That fits
  the tip-overs better than anything else found (not proven).
- A landing without a vertical estimate held 0.9 of hover for ever ("the
  operator disarms"); after a link loss nobody can.
- The barometer ground-effect expectation (HL1) did not cover a stick
  take-off or a stick landing.
- Accelerometer clipping was neither flagged nor handled.

References read for behaviour only (clean-room log, 2026-11-21): PX4
`mc_pos_control` (ground contact, take-off tilt limit), `land_detector`
(ground contact, maybe landed, rotation and horizontal-movement checks),
EKF2 (clip handling); ArduPilot `land_detector.cpp`, `mode.cpp` (landing
horizontal control), `AC_PosControl` (soften for landing),
`AP_GroundEffect`.

## Decision

1. **Touchdown suspected** (H1) = automatic throttle, not landed, a descent
   wanted and the vehicle still for `LANDING_CONFIRM` (0.3 s), which is
   the moment the thrust ramp starts; PX4's ground contact holds its
   conditions 0.35 s. It applies in every landing descent (Land, the
   failsafe's descent, Return's descent, a mission's Land, the hop's Land)
   and in a stick landing in AltHold or PositionHold. From then on, every
   step:
   - the attitude target is level at the held heading, whatever the
     position loop or the sticks ask (PX4: an empty set point at ground
     contact; ArduPilot: its position target relaxed while maybe landed);
   - the horizontal velocity integrators are cleared and the position
     target is moved to where the vehicle is (PX4 resets its integrators;
     ArduPilot decays its target to the vehicle and holds its I term);
   - the rate integrator is frozen (PX4 freezes it while maybe landed);
   - the mixer's airmode is off, so the torque comes down with the thrust
     (ArduPilot sets its throttle mix to the minimum in a landing descent;
     PX4's `MC_AIRMODE` default is 0).
   When the vehicle turns out to be flying (it sinks, a take-off is asked,
   a bounce) the suspicion ends and control resumes from there: no old
   target to jump back to, no integrator to unwind; the thrust comes back
   over 0.15 s as before.
2. **Tilt near the ground** (H1): 12 degrees (PX4's `MPC_TILTMAX_LND`
   default) in a landing descent within 1 m of the height the vehicle was
   armed at, and through a commanded take-off's ramp (where PX4 applies
   it). A constant, not a parameter.
3. **The land detector does not look at horizontal speed or rotation**
   (F10, decided here, not widened): PX4 blocks ground contact above
   1.5 m/s horizontal (`LNDMC_XY_VEL_MAX`) and maybe landed above
   20 deg/s (`LNDMC_ROT_MAX`). Here (a) the suspicion is what levels the
   vehicle and takes the torque away, so blocking it on a sliding or
   rocking vehicle keeps the lean and the torque on exactly when the feet
   are held; (b) the first vehicle has no horizontal velocity estimate at
   all (PX4 then skips the check too); (c) a rotation gate belongs with the
   attitude-error crash check (H5), which reads the same signal, and is
   left to it. Revisit with H5 and F10.
4. **A landing without a vertical estimate ends by itself, softly** (H4;
   revised after the first version, below): the failsafe's descent
   without a height, or without an attitude, is the **blind descent**
   (`core-autopilot/src/blind.rs`). It never goes to idle while the
   vehicle may still be in the air:
   - **Sink thrust**: starts at the thrust that sinks the vehicle at
     0.3 m/s² on the hover estimate (PX4's descent without a vertical
     speed) and follows the level that holds `FS_DESCENT_VEL` (0.7 m/s)
     on the estimator's dead-reckoned vertical speed, `hover (1 + 3 (v -
     0.7) / g)`, coming down no faster than it would reach its floor in
     2 s and going up five times faster. It is kept between 2 sigma of a
     valid hover estimate below and above the estimate (`hover::VALID_VAR`
     0.001: sigma 0.032, 4.5 % of a 0.7 hover): a hover estimate wrong by
     up to that much either way still descends and is still caught. With
     no speed at all it creeps to the floor.
   - **Ground cue**: the touchdown impact (raw specific force above 1.5 g;
     INAV's landing "G bump" is above 2 g) or the filtered specific force
     settled within 0.2 m/s² of 1 g with the body rate under 0.2 rad/s
     for 1 s (ArduPilot's land detector asks for an acceleration under
     1 m/s² and little rotation; PX4 without a vertical speed asks for its
     minimum thrust for 8 s and no rotation). A cue is no proof: at its
     terminal speed a sinking vehicle also reads 1 g.
   - **Probe** (the core's HL1 touchdown ramp with the accelerometer
     standing in for the vertical speed): the thrust is ramped from the
     sink level to idle in 0.5 s. On the floor the specific force stays at
     1 g (the floor carries what the thrust gives up): reaching idle is
     the touchdown, landed, the failsafe's disarm 1 s later. In the air it
     falls with the thrust: 0.6 m/s² under 1 g calls the probe off, the
     sink thrust comes back, no new probe for 2 s.
   - **Time bound**: 1.5 times the time to come down the last valid height
     at `FS_DESCENT_VEL`, plus 5 s, at most 60 s; with no height ever known
     60 s (Betaflight lands a failsafe on a fixed throttle for
     `failsafe_landing_time`, 60 s by default; INAV ends it on its
     detector or the same kind of time). After it the thrust ramps to idle
     at HL1's rate (hover to idle in 5 s) and the vehicle disarms.
   - **On the ground from the start** (armed, never left it, e.g. the
     stick a little up in Stabilize without a height): the 1 g settles at
     once; settled 1 s, the 0.5 s probe, landed, disarmed 1 s later: about
     2.5 s.
   - Level with an attitude, rate damping only without one. A vertical
     estimate that comes back hands the vehicle to the closed-loop descent
     and its touchdown detection.
   - The hop's own end without a height keeps HL1's slow ramp (a hop is at
     most a few tenths of a metre up).
5. **Ground effect expected** (H3), as ArduPilot: also whenever armed and
   landed, in any mode (the estimator holds it 10 s after take-off, PX4's
   timeout), and in a stick landing in AltHold or PositionHold: a descent
   asked for, at most 1 m/s asked or at most 0.6 m/s measured, within 1 m
   of the height it was armed at.
6. **Accelerometer clipping** (H2): `ImuSample::accel_clipped`, set by the
   drivers from the raw count at 99.9 % of full scale, the same rule as
   `gyro_clipped` (one function, `oxi_drivers::imu::clipped`). The
   estimator propagates the sample but adds (4.9 m/s² · dt)² to each
   velocity variance (PX4's `BADACC_BIAS_PNOISE`, its accelerometer noise
   on a clip) and leaves it out of the still detector and the drag fusion
   (PX4 skips its gravity fusion). The land detector, for 0.3 s after a
   clip, neither un-lands on the vertical speed (a take-off asked for
   still does), nor ends a suspicion under way, nor starts one.

No parameter is added (two free slots stay free); every number above is a
constant with its origin in a comment.

## Deviations from PX4, and why

- PX4 cuts the thrust at once at ground contact (an acceleration set point
  of 100 m/s² down); here the HL1 touchdown confirm and the 0.7 s ramp
  stay, because our suspicion does not require a low thrust (PX4's does)
  and a false one in the air must cost a few centimetres, not a fall.
- The suspicion does not clear the climb integrator (PX4 resets all its
  integrators): without PX4's low-thrust condition a false suspicion in
  the air with a hover estimate far off would lose the integrator's share
  of the thrust and drop the vehicle.
- PX4 limits the tilt to `MPC_TILTMAX_LND` only through its take-off ramp;
  here also in the last metre of a landing descent (older ArduPilot
  versions limited the landing's lean near the ground too, *memory*, not
  in the version read). The height is the
  estimate above where the vehicle was armed: flat ground is assumed, as
  ArduPilot's ground-effect code assumes without a rangefinder.
- Without a vertical estimate PX4 holds its descent thrust until the
  operator disarms (its land detector needs the minimum thrust for 8 s,
  which that descent never commands); here the IMU's probe or the time
  bound ends it, and the sink thrust holds a speed on the dead-reckoned
  vertical speed, which PX4 does not trust without a height. The
  dead-reckoned speed drifts with the accelerometer's bias: the band
  around the hover estimate limits what a drift can do (it cannot hold
  the vehicle above hover or drop it below the floor), and the bound ends
  a descent that a drift slowed.
- ArduPilot's touchdown expectation also needs slow horizontal motion;
  not here (the dead zone only holds a barometer that reads below the
  estimate, within 4 m).

## Measured (SITL; the simulated floor holds a vehicle still: inelastic,
no friction, no tipping)

The floor cannot show a tip-over; the measurements are its precondition:
what the core commands at and after the contact. Before: origin/main's
core and estimator with this branch's measurement checks.

| Scenario | Measure | Before | After |
|---|---|---|---|
| `land_touchdown_in_wind` (2 kg, 3 m/s wind, Land on GNSS) | commanded tilt at the contact (first 0.3 s) | 11.0 deg | 9.9 deg |
| | commanded tilt from the suspicion on (contact + 0.35 s) | 11.0 deg | 0.0 deg |
| | lateral share of the commanded thrust, contact + 0.35 s | 0.078 | 0.000 |
| | roll/pitch torque the motors apply on the floor | 0.23 N·m | 0.67 N·m (levelling a vehicle the floor holds 10 deg tilted; a real one sits down on its feet) |
| | touchdown speed / disarmed | 0.73 m/s / yes | 0.72 m/s / yes |
| `poshold_touch_and_go` (2 kg, wind, stick landing, stick up during the ramp) | commanded tilt while suspected | 5.6 deg | 0.0 deg |
| | after leaving: largest commanded tilt / drift | 6.9 deg / 0.22 m | 8.5 deg / 0.44 m (the wind's share learned again, as PX4) |
| `thrust_hop_touchdown_torque` (nano, bench errors, 0.72 hop through Land, no position) | commanded tilt after the contact | 0.0 deg | 0.0 deg (Land without a position was already level) |
| | roll/pitch torque on the floor | 2.47e-4 N·m | 2.26e-4 N·m |
| `rc_loss_no_height` (nano, no barometer, RC lost at 2.5 m in Stabilize) | touchdown / disarmed after the loss | 2.7 m/s / never | 0.67 m/s / 6.5 s (first version: 4.4 m/s / 4.8 s) |

H4, three ways (main; the first ADR-0036 version, the slow ramp to idle;
the blind descent). Touchdown speed, and time from the height loss to the
disarm. Nano (hover 0.70); a barometer loss in a commanded hover with no
RC (the last height known), or no barometer at all and the RC lost in
Stabilize (no height ever known); the hover estimate off by one sigma
(0.032) either way where said.

| Scenario | main | first | blind descent |
|---|---|---|---|
| `baro_loss_at_2m5` | 2.51 m/s, never | 4.09 m/s, 4.8 s | **0.63 m/s, 6.3 s** |
| `baro_loss_at_10m` | 4.33 m/s, never | 9.40 m/s, 4.8 s | **0.54 m/s, 18.8 s** |
| `rc_loss_no_height` (2.5 m) | 2.68 m/s, never | 4.38 m/s, 4.8 s | **0.67 m/s, 6.5 s** |
| `rc_loss_no_height_hover_high` (estimate +1 sigma) | 2.01 m/s, never | 4.50 m/s, 4.8 s | **0.31 m/s, 11.0 s** (rises 0.4 m first, to 3.0 m) |
| `rc_loss_no_height_hover_low` (estimate -1 sigma) | 3.21 m/s, never | 4.39 m/s, 4.8 s | **0.84 m/s, 5.4 s** |
| `rc_loss_no_height_on_the_ground` (armed, stick a little up, never lifted) | took off at 0.9 of hover, 3.85 m, landed at 1.36 m/s, never disarmed | no lift, 4.8 s | **no lift, 2.5 s** |
| `rc_loss_no_height_gusts` (3 m/s wind, 1.5 m/s gusts) | 2.45 m/s, never | 3.40 m/s, 4.8 s | **0.72 m/s, 4.4 s** (no gust taken for the ground) |

The levelling torque of H1 on the floor (`land_touchdown_in_wind`, 2 kg,
held 10 degrees tilted by the simulated floor): peak 0.67 N·m at the
start of the suspicion (contact + 0.35 s), 0.58 at + 0.5 s, 0.35 at
+ 0.7 s, 0.01 at + 0.9 s, gone at + 1.0 s when the thrust ramp ends:
about 0.55 s above half its peak. Accepted (owner, 2026-11-21) because it
falls with the thrust ramp; **a bench check**: a vehicle set down on one
leg or a slope must sit down on its feet, not be pushed over, within
that half second.
| `althold_stick_baro_wash` (nano, barometer wash) | highest point of a 0.56 m/s, 1.5 s stick take-off | 1.25 m | 0.89 m |
| | stick landing disarmed by 22 s | no (still AltHold) | yes |

## Consequences

- **H4, first version and its revision**: the first version took the
  hop's slow ramp to idle for every landing without a height; it ended,
  but from 2.5 m it landed at 4.4 m/s against 2.7 before (from 10 m at
  9.4 m/s), a regression for the pilot whose barometer died. Not
  accepted (owner, 2026-11-21). The blind descent above lands softer than
  both from 2.5 m and 10 m and still ends by itself. Its limits: the speed
  hold rests on a dead-reckoned vertical speed (an accelerometer bias of
  0.05 m/s² is 0.5 m/s after 10 s; the band and the bound contain it, the
  touchdown is then harder or later); a hover estimate more than 2 sigma
  high could hold it in the air until the bound, which then ramps it
  down at HL1's rate; a gust that leaves the specific force at 1 g with
  the rotation quiet for a second starts a probe, which costs a tenth of
  a metre per second of sink and is called off.
- **On the bench**: whether the Crazyflie's accelerometer, with its
  motor vibration, settles within 0.2 m/s² of 1 g on the floor (filtered
  at 0.1 s) is to be seen; if not, the impact cue or the time bound
  still end the descent.
- **The price of H1**: a suspected touchdown that was not one (a bounce,
  a take-off from the ramp) starts the horizontal loop from zero: in wind
  the vehicle drifts downwind until the integrator has the wind again
  (0.44 m against 0.22 m in the scenario). PX4 pays the same.
- **Log schema 25 → 26** (one schema 26 with D7b's events and `ARM_POS_REQ`, merged before anything wrote it): `ImuSample` gains `accel_clipped`. A `STEP`
  frame's IMU sample is `t u64, id u8, gyro 3×f32, accel 3×f32, temp f32,
  gyro_clipped u8 (0/1), accel_clipped u8 (0/1)` (one byte more). A
  `BLOCK` frame's IMU item is `dt zigzag varint, id u8, gyro 3×f32,
  accel 3×f32, temp f32, flags u8` with bit 0 `gyro_clipped`, bit 1
  `accel_clipped`, the other bits zero (refused otherwise). Schema 25 had
  no flag byte in `BLOCK` IMU items at all: the board's normal-mode log
  (blocks) lost `gyro_clipped`; it is carried since 26. Logs of 25 do not
  replay.
- **Control step**: the step does a little more (the suspicion test, the
  tilt cap, the near-ground height and the last height, the clip
  timestamp; the blind descent only in its own branch); the hotpath baseline moves: expected a few
  dozen instructions in `step`, `end_hop` slightly smaller (its ramp
  arithmetic shared), `oxi_drivers::imu::gyro_clipped` renamed `clipped`
  with twice its call sites, `AttitudeController::update` and
  `update_yaw_rate` store the attitude target (a diagnostic for the
  simulation's commanded-tilt checks). Not measured here (the gate does
  not run in a nested worktree).
- Not proven: that any of this prevents the Crazyflie's tip-over. The
  hop's own Land had a level target already; on that vehicle what changes
  at the floor is the frozen rate integrator and the airmode off.

## Amendment (HL3, 2026-11-21): a landing on the floor the estimate does not see

**Bench (Crazyflie 2.1+, main 94cb832, over Bluetooth).** A 65 % hop (2.5 s
ramp, 0.5 s hold) barely lifted and ended through Land on the floor; the
motors ran on for 11.7 s before Land disarmed. Telemetry: the height
estimate sank 0.43 m into the floor during the ramp, went to 1.6 m under
it with a downward vertical speed of 0.07 to 0.57 m/s through the whole
Land (so `update_landed`'s "|vz| under 0.15 m/s for 0.3 s" never held),
and after the disarm read -0.21 to -0.37 m/s, decaying slowly. The
accelerometer was uncalibrated (offsets 0, scales 1); brushed motors.

**Mechanism, from the code and reproduced in SITL.** Two candidates:

1. *The dead zone's edge* (`Estimator::fuse_baro`): in ground effect an
   innovation between -0.5 m and 0 passes unchanged, so a wash that grows
   gradually could be followed down half a metre at a time. SITL with the
   44 Pa wash, instant or following the motors with a 1 s lag
   (`baro_wash_tau_s`, new): the estimate goes 0.3 to 0.45 m under the
   floor and Land ends in 2.0 s. **Not the cause** on its own: the
   barometer's noise (0.5 m) keeps the gain of each fusion small, and the
   wash stays constant on the floor.
2. *An accelerometer shift that only exists with the motors running*
   (vibration rectification: an asymmetric vibration, a sensor
   nonlinearity, aliasing; a calibration at rest and the estimator's start
   cannot see it): the vertical velocity state integrates it; the
   barometer corrects the position, but the velocity carries the shift
   until the slow accelerometer-bias state learns it, and the opposite way
   once the motors stop. SITL plant `accel_vib_bias_mps2` (new; per unit
   mean motor command, body FRD) with `accel_vib_noise_mps2`: +0.3 m/s² per
   unit command, 2 m/s² noise, no wash: the estimate 0.7 m under the floor,
   vz +0.3 to +0.4 m/s for 7 s, Land disarms after 8.7 s, vz -0.3 m/s
   decaying slowly after the disarm; +0.35 with a 10 Pa wash lagging 1 s:
   1.6 m under, vz +0.3 to +0.7 m/s, Land after 21 s. **This reproduces
   the bench trace** (its depth and its sign after the disarm); the wash
   makes it deeper. The numbers are fitted to the trace, not measured: an
   uncalibrated BMI088's zero-g offset is up to 20 mg (about 0.2 m/s²) per
   axis by its datasheet *(memory)*; the vibration shift and noise of the
   Crazyflie's brushed motors were not measured. With the shift the other
   way (-0.5 per unit command, 3 m/s² noise, 44 Pa wash) the estimate climbs
   away above the floor and main never ended Land in 26 s.

So the estimate-based touchdown detection fails whenever the vertical
speed carries a bias larger than its 0.15 m/s "still" band, which an
uncalibrated vibrating IMU produces. The dead zone (HL1) is **not
changed**: in SITL it is not the cause, and its edge stays ArduPilot's.

**Fix: a second, independent way to the touchdown suspicion**
(`core-autopilot/src/ground.rs`, `GroundCue`), as ArduPilot's land
detector (it reads no EKF height or vertical speed: the throttle at its
lower limit, the acceleration near 1 g, little rotation, for a time) and
PX4's ground-contact path and minimum-thrust time:

- **Cue**: an impact (above 1.5 g, or a clipped sample), or the specific
  force steady (a 0.2 s filter within 0.5 m/s² of a 1 s one) and near
  1 g (within 1.5 m/s²: wide, for an uncalibrated sensor and the
  vibration shift) with the rotation quiet (under 0.3 rad/s) for 1 s.
- **When it is taken**: in a landing with an automatic throttle (every
  landing descent and a stick landing), not landed, a descent wanted, when
  the height estimate is 0.2 m or more under the arming height (on flat
  ground nothing can be there: the estimate has run off), or after 2 s of
  low thrust in a landing descent (the maybe-landed level; counted up
  while low and down while not, so a flicker does not restart it; PX4
  lands on its minimum thrust after 8 s without a vertical speed, here
  the probe still decides). In a normal descent neither holds, so the
  estimate-based detection is left alone.
- **Probe**: the cue starts the existing touchdown ramp (0.7 s to zero
  thrust) at once, the cue's settle time standing for the 0.3 s confirm,
  and with it the suspicion's handling (level target, integrators,
  airmode off). On the floor the specific force stays where it was: the
  ramp's end is landed, and a vertical speed does not un-land a vehicle
  the IMU landed (`landed_by_imu`; a take-off asked for does). In the air
  it falls with the thrust: a 0.05 s filter 0.6 m/s² under its value at
  the probe's start (the reference is the vehicle's own reading, not
  1 g, so an offset does not matter) calls the probe off within about a
  tenth of a second; the thrust comes back at the existing recovery rate;
  no settled cue for 2 s (an impact still counts).
- The blind descent (H4) keeps its own, tighter tuning of the same idea
  (1 g within 0.2 m/s², judged against 1 g): it takes its cue at any
  height; moving it to the wider band put more probes in the air and
  changed its measured landings.

**Measured (SITL; main 94cb832 against HL3).** Every other scenario
(the 45 of main) gives the same touchdown speed and the same disarm time
within 4 ms.

| Scenario | main: Land to disarm | HL3 |
|---|---|---|
| `thrust_hop_bench_floor_land` (the bench case: +0.35 m/s² per unit command, 10 Pa lagging wash) | 21.3 s (estimate 1.6 m under the floor) | **1.7 s** |
| `thrust_hop_floor_vibration` (+0.3, no wash) | 8.7 s | **1.7 s** |
| `thrust_hop_floor_estimate_up` (-0.5, 44 Pa wash: the estimate above the floor) | 22.4 s | **5.5 s** (the low-thrust bound) |
| `land_vibration_bias_from_height` (bench plant, take-off to 1.5 m, Land: probes possible in the air) | touchdown 0.61 m/s, disarm 2.0 s after | 0.61 m/s, 2.0 s after |
| `land_gusts_vibration` (2 m/s wind, 1.5 m/s gusts, 2 m/s² vibration noise) | touchdown 0.78 m/s | 0.78 m/s |

Host tests (`tests_touchdown`): the IMU lands a vehicle whose estimate
runs off under the floor, and a vertical speed does not un-land it; a
probe in the air is called off with the thrust above 70 % and comes back;
with the estimate above the floor only the low-thrust time lets the IMU
decide. `ground.rs` unit tests: settling, impact, floor against air.

**Bench to check next**: Land after a hop on the floor disarms within
about 2 s; a Land from a hover still descends at `FS_DESCENT_VEL` (no
thrust dips in the air: OxiDeck's motor trace); calibrate the
accelerometer (six sides) and see whether the vertical speed on the floor
with the motors at hover stays within 0.15 m/s, which would confirm the
vibration shift and how much the calibration removes; and log
`LOG_MODE` 2 on the floor at 65 % for a few seconds to measure the shift
(the mean specific force with the motors on and off).
