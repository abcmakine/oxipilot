<!-- SPDX-License-Identifier: Apache-2.0 -->
# ADR-0036: Touchdown handling

**Status:** Accepted (2026-11-21, owner via the coordinator; work package
HL2). Amends ADR-0024 (6.7, the hop's end), ADR-0030 (decision 4, maybe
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
4. **A landing without a vertical estimate ends by itself** (H4): the
   failsafe's descent without a height, or without an attitude, takes the
   hop's slow ramp (HL1): from the thrust that sinks the vehicle at
   0.3 m/s² on the hover thrust (PX4's descent without a vertical speed),
   hover to idle in no less than 5 s, then the disarm. Level with an
   attitude, rate damping only without one. A vertical estimate that comes
   back stops the ramp and hands the vehicle to the closed-loop descent
   and its touchdown detection.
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
  which that descent never commands); here the ramp ends it.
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
| `rc_loss_no_height` (nano, no barometer, RC lost at 2.5 m in Stabilize) | disarmed | never (90 % of hover on the floor) | 4.8 s after the loss |
| | touchdown speed | 2.7 m/s | 4.4 m/s |
| `althold_stick_baro_wash` (nano, barometer wash) | highest point of a 0.56 m/s, 1.5 s stick take-off | 1.25 m | 0.89 m |
| | stick landing disarmed by 22 s | no (still AltHold) | yes |

## Consequences

- **The price of H4**: from height the ramp is a harder landing than the
  constant 0.9 of hover was (4.4 against 2.7 m/s from 2.5 m on the nano);
  from a hop's 0.3 m it is HL1's 1.5 m/s. It ends, and nobody has to
  disarm a vehicle that cannot be reached. A height-independent touchdown
  cue without a vertical estimate (the accelerometer reads g on the floor
  and less in the air below hover) would let it stop earlier; not done
  here.
- **The price of H1**: a suspected touchdown that was not one (a bounce,
  a take-off from the ramp) starts the horizontal loop from zero: in wind
  the vehicle drifts downwind until the integrator has the wind again
  (0.44 m against 0.22 m in the scenario). PX4 pays the same.
- **Log schema 25 → 26**: `ImuSample` gains `accel_clipped`. A `STEP`
  frame's IMU sample is `t u64, id u8, gyro 3×f32, accel 3×f32, temp f32,
  gyro_clipped u8 (0/1), accel_clipped u8 (0/1)` (one byte more). A
  `BLOCK` frame's IMU item is `dt zigzag varint, id u8, gyro 3×f32,
  accel 3×f32, temp f32, flags u8` with bit 0 `gyro_clipped`, bit 1
  `accel_clipped`, the other bits zero (refused otherwise). Schema 25 had
  no flag byte in `BLOCK` IMU items at all: the board's normal-mode log
  (blocks) lost `gyro_clipped`; it is carried since 26. Logs of 25 do not
  replay.
- **Control step**: the step does a little more (the suspicion test, the
  tilt cap, the near-ground height, the clip timestamp, the ramp's arithmetic
  in the failsafe branch); the hotpath baseline moves: expected a few
  dozen instructions in `step`, `end_hop` slightly smaller (its ramp
  arithmetic shared), `oxi_drivers::imu::gyro_clipped` renamed `clipped`
  with twice its call sites, `AttitudeController::update` and
  `update_yaw_rate` store the attitude target (a diagnostic for the
  simulation's commanded-tilt checks). Not measured here (the gate does
  not run in a nested worktree).
- Not proven: that any of this prevents the Crazyflie's tip-over. The
  hop's own Land had a level target already; on that vehicle what changes
  at the floor is the frozen rate integrator and the airmode off.
