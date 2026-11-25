<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0037: The horizontal position stays valid on dead reckoning for a bounded time

**Status:** Accepted (2026-11-21, owner via the coordinator: "if the other
flight controllers work this way, we do the same"; work package D7c,
review item F13). SITL only, not flown.
**See also:** ADR-0041 (Accepted 2026-11-24, DL78): the new estimator keeps these EKF2 timeouts and restates this ADR's tests (package E3); the one-second rule for a contradicting receiver is replaced by EKF2's GNSS fault handling. **Restated in E3 (2026-11-25, DL145):** the tests run against the new filter (`crates/core-estimator/src/ekf/tests_e3.rs`); there the accuracy test keeps 3 m and adds PX4's second of passing before the flag is valid again, the velocity flag uses PX4's 1 m/s, and a receiver refused in both position and velocity is dead-reckoned for `NOAID_TOUT` and then reset after 7 s.

**Note (2026-11-25, DL180):** in the new estimator (ADR-0041, package E3b) the position accuracy threshold of decision 4 is PX4's 5 m (`COM_POS_FS_EPH`), kept up to 12.5 m, instead of the 3 m kept by DL145; the rejected alternative below ("PX4's 5 m and 12.5 m") is taken there, under the owner's standing rule to take PX4's default where PX4 has one. Today's estimator (`EPH_VALID_M` in `crates/core-estimator/src/lib.rs`, its own constant) keeps 3 m until ADR-0041 E10 removes it.

## Context

- Review item F13 (`docs/reference-comparison-2026-11-21.md`, DL28): the
  estimator's horizontal position flag needed a GNSS position fused within
  the last second (`sensor_timeout_us`), while a refused GNSS position was
  reset to only after 5 s. A GNSS jump the gate refused therefore made the
  position invalid four seconds before the reset: PositionHold fell back to
  AltHold, Return and a mission became the failsafe's level descent, and
  with nobody on the sticks the wind took the vehicle (83 m in 30 s at
  3.4 m/s in a probe; 130 m in 40 s in `gnss_glitch_2s_poshold`), although
  the GNSS velocity was still being fused the whole time.
- The horizontal velocity flag needed a GNSS velocity sample with any one
  component passing the gate, the vertical one included.
- The core's fallbacks themselves already were PX4's: PositionHold to
  AltHold (to Stabilize without a height), Return and Mission to the
  failsafe descent in place (PX4: RTL, then Land, then Descend when they
  cannot run).

What the references do, read from their sources (reading log 2026-11-21,
D7c):

- **PX4 EKF2.** The local horizontal position and velocity are valid
  (`isLocalHorizontalPositionValid`) as long as horizontal aiding is
  active, a GNSS position or a GNSS horizontal velocity (or flow, vision,
  airspeed with sideslip) fused within `no_aid_timeout_max` (1 s), and for
  `EKF2_NOAID_TOUT` (5 s) of inertial dead reckoning after the last of it.
  A GNSS position (or velocity) not fused for `reset_timeout_max` (7 s,
  counted from its last fusion) is reset to the receiver when no other
  source aids. The position's accuracy (`eph`) is the root of the summed
  position variances, and after the dead reckoning time the innovation
  when larger. The commander's position check for Return and missions on a
  multicopter needs `eph` under `COM_POS_FS_EPH` (5 m) to become valid,
  under 2.5 times that to stay valid, and one second of passing to become
  valid again; PositionHold needs only the flag. Losing it: PositionHold to
  Altitude, an autonomous mode to RTL, Land, then Descend (or Terminate
  with `COM_POS_FS_ACT` 1). In the air, after 1 s of failing GNSS velocity
  or position innovations with its yaw 25 degrees from a converged EKF-GSF
  yaw estimate (a bank of filters on IMU and GNSS velocity), it resets its
  yaw to that estimate and stops the compass.
- **ArduPilot EKF3.** Dead reckoning is declared after 1 s without a GNSS
  position or velocity; the absolute position stays valid until the loss
  of position aiding is critical, 10 s without a GNSS position while the
  velocity aids (7 s without), then the position is reset to the receiver
  (also when the position variance exceeds `EK3_GLITCH_RAD`, 25 m); 15 s
  without any aiding is constant-position mode. Copter's EKF failsafe acts
  on the innovations: two of compass, velocity and position over
  `FS_EKF_THRESH` (0.8 of the gate), or the velocity over twice it, for
  1 s, and lands without GNSS by default; it also asks for an EKF-GSF yaw
  reset (at most twice, `EK3_GSF_RST_MAX`).
- **INAV.** The estimate's `eph` grows by 1 m/s while no horizontal
  sensor updates, and the position is valid while it is under
  `inav_max_eph_epv` (10 m), so about 10 s; a GNSS sample older than
  1.5 s counts as none.

Where they agree: a refused GNSS position while its velocity fuses is not
a lost position; the IMU alone carries it for a few seconds (PX4 5 s, INAV
about 10 s, ArduPilot 7 to 15 s); the reset to the receiver comes after a
longer time than the dead reckoning (PX4 7 s, ArduPilot 7 to 10 s); a
receiver whose velocity contradicts the estimate is acted on within about a
second (PX4's yaw reset, ArduPilot's EKF failsafe).

## Decision

PX4's rule, our numbers where we have them:

1. **Horizontal aiding** is a GNSS position fused (north and east both
   passing the gate) or a GNSS horizontal velocity fused (north and east
   both passing; a vertical component alone no longer counts). Barometer,
   compass, the pseudo-measurements and drag fusion do not count (they do
   not bound the horizontal drift; PX4 counts drag only with airspeed on a
   fixed wing).
2. **The horizontal position and velocity flags stay valid for
   `noaid_timeout_us` (5 s, PX4 `EKF2_NOAID_TOUT`) after the last
   horizontal aiding**, once a GNSS position has been fused since the
   start. A refused position whose velocity still fuses stays valid for as
   long as the velocity fuses.
3. **A receiver that keeps reporting while both its position and its
   horizontal velocity are refused contradicts the estimate**: that ends
   the dead reckoning after `sensor_timeout_us` (1 s) of refused velocity
   (ArduPilot's EKF failsafe acts on a second of failing innovations, PX4
   resets its yaw after the same second). Dead reckoning on the IMU alone
   is for a receiver that went silent.
4. **The uncertainty is checked with PX4's hysteresis**: the position
   becomes valid with `eph` (the root of the north and east variances)
   under `EPH_VALID_M` (3 m, our long-standing threshold, stricter than
   PX4's 5 m because home is taken from the first valid position) and
   stays valid up to `EPH_KEEP_FACTOR` (2.5, PX4's) times it, 7.5 m. The
   velocity keeps its own variance check (summed variances under 1 m²/s²).
5. **The reset to GNSS comes `gnss_reset_after_us` (7 s, PX4
   `reset_timeout_max`) after the last GNSS position fused**, when the one
   that arrives is refused: a glitch shorter than that is ridden out with
   no reset; a receiver back from a longer outage and refused is taken at
   once. A reset counts as aiding (PX4 marks its source fused) and reports
   its delta (F3, D7b: the setpoints that mean "here" follow it).
6. **The fallbacks are unchanged and PX4's**: when the flag drops,
   PositionHold falls back to AltHold, Return and Mission to the failsafe's
   descent in place (level without a position); the core's own checks read
   the same flags.

None of these is a parameter (they are estimator constants of
`EstimatorConfig`, as PX4's `reset_timeout_max` and `no_aid_timeout_max`
are compiled in); `EKF2_NOAID_TOUT` is a parameter in PX4, but our free
parameter slot is kept for a need that has no default that suits everyone.

## Consequences

Measured in SITL (D7c notes in `docs/work-packages.md`), before = main:

- A 15 m GNSS jump of 2 s, 6 s or 20 s in PositionHold in a 3.4 m/s wind:
  0.60, 0.60 and 1.88 m of true drift (130, 132, 130 m before, when it
  fell back to AltHold). In Return: lands 0.75, 0.74, 1.41 m from home
  (27 m before, the level descent). In a mission holding at a waypoint:
  1.2, 1.2 m and the mission goes on; with 20 s, 14.8 m (see below);
  before, the mission was abandoned for the failsafe descent each time.
- A permanent loss: PositionHold holds 5 s on the IMU (2.7 m), then
  AltHold drifts as before (125 m by the end against 116 m); Return flies
  5 s more toward home before the level descent and lands 31 m from home
  (50 m before). Dead reckoning buys seconds, not a position.
- A glitch longer than the reset time is followed: after 7 s the
  estimate is reset to the wrong receiver. PositionHold and Land do not
  move (their point follows the reset), but home and waypoints are places
  and are then flown up to the jump off (14.8 m in the 20 s mission case),
  until the reset back 7 s after the glitch. PX4 and ArduPilot do the same.
- A slow wrong drift is not caught by the gate (no reference can): a
  receiver walking 0.3 m/s for 40 s with its Doppler right is followed
  for 8.7 of its 12 m; the snap back is refused and reset 7 s later
  without a lurch (`gnss_walk_poshold`; before, the snap back dropped the
  position and AltHold drifted 33 m).
- A wrong heading (a compass turned and then believed) makes both the
  GNSS position and velocity refused: the position is invalid a second
  later, as before this ADR. A larger fix is open (below).
- The reset is still reported as `EstimatorDiverged` (unchanged).
- The control step: the estimator's `update` gains the hysteresis (two
  quadratic forms of the covariance, already computed in `flags`) and one
  timestamp; `flags` a comparison of timestamps. A few tens of
  instructions.

## Alternatives and why they were rejected

- **Keep the 1 s rule (main).** Rejected: it drops a position whose
  velocity still fuses, which no reference does, and it is the cause of
  F13's drift.
- **Valid for as long as the velocity fuses with no bound on the
  uncertainty.** Rejected: PX4 bounds it through the commander's `eph`
  check; we do it in the estimator's flag, where the core's single check
  reads it.
- **PX4's 5 m and 12.5 m for `eph`.** Rejected for the first threshold:
  home and the in-air home come from the first valid position, so the
  stricter 3 m stays; PX4's hysteresis factor is kept.
- **ArduPilot's 10 s with velocity aiding before the reset.** PX4 is the
  project's reference where they differ.
- **A parameter for the dead reckoning time.** Not now: one free slot is
  left (D7b), and the default is PX4's.

## Open

- **The heading against the GNSS velocity.** PX4 and ArduPilot both run
  an EKF-GSF yaw estimator (a bank of yaw hypotheses fed by the IMU and the
  GNSS velocity) and reset the main filter's yaw to it when the GNSS
  innovations fail for a second, which is what recovers a disturbed
  compass in flight. It is a second estimator, larger than this package;
  not started. Until then a compass turned and believed in flight makes
  the position invalid within a second and the vehicle descends level; the
  fence's escalation (ADR-0035 amendment D7c) bounds a forced Return that
  flies away on it, measured in `fence_compass_return`.
- PX4's commander also wants one second of passing before a position is
  valid again; ours is valid again at the first passing update.
- No event says "dead reckoning" (ArduPilot sends "Dead Reckoning
  started"); the pilot sees the mode fall back when it ends. To add with a
  log schema change when the OSD work resumes.
