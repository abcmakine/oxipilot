<!-- SPDX-License-Identifier: Apache-2.0 -->
# ADR-0035: A geofence action in the air is not overridden while outside

**Status:** Accepted (2026-11-21, owner via the coordinator; roadmap D7
in SITL). Amended the same day (work package D7b, review items F1, F4,
F5): decisions 3 to 6 and the rewritten "Known gaps" below; decisions 1
and 2 are unchanged.

## Context

- The plan (section 2) and the SHT-İHA rules require a geofence that
  "actually prevents", not only warns. F13 built it: PositionHold, Return
  and missions slow down in the buffer zone; a breach in the air forces
  the configured `FenceAction` (Return, else the failsafe landing; Land;
  or Warn for tests), and `handle_command` refuses Manual, Stabilize,
  AltHold, PositionHold and Land with `ComplianceDenied` while the action
  is forced (`fence_forced`), until `GeofenceRestored`.
- That rule lived in code comments and the modes page, not in an ADR.
- Roadmap D7: "breach triggers the configured action; cannot be
  overridden by a mode change". Flying it in SITL (scenario
  `geofence_breach_land`) showed one way through: with the action Land
  (or a Return that was impossible at the breach, so the vehicle is in
  the forced landing), a `Command::ReturnToLaunch`, the RC Return switch
  or `SetMode(ReturnToLaunch)` was accepted and replaced the landing.
- PX4 (read-only, clean-room log 2026-11-21): its geofence Return and
  Land actions are cleared by a mode change, so the pilot can take over;
  only Terminate refuses it. Oxipilot already departs from PX4 here on
  purpose (F13).
- The same scenario showed where the forced landing came down: it held
  the position estimated at the breach, and the fence's speed limiter
  (`limit_velocity_ne`, which drives a vehicle beyond the radius back in
  to half a margin inside) pulled it back. It overshot to 37 m from home
  at a 30 m fence, came back to 26.9 m, was counted back inside
  (`GeofenceRestored`) before the touchdown and landed there. PX4's Land
  brakes and lands where the vehicle stops.

## Decision

1. While a geofence action is forced in the air, no command and no RC
   switch changes the mode, Return included; the forced action ends only
   when the vehicle is back inside (`GeofenceRestored`) or disarmed.
   After the restore the operator can select any mode again.
2. The forced fence landing lands where the vehicle stops braking (PX4):
   its position target rides with the vehicle until the horizontal speed
   is under 0.5 m/s (`BRAKE_DONE_MPS`), then holds that point; the fence
   limiter does not act in it. The vehicle stays outside until the
   touchdown.

## Consequences

- A Return asked for during a forced fence landing is refused with
  `ComplianceDenied` (core change, one branch in `handle_command`; it is
  part of the step, so the `hotpath` baseline may move).
- The forced landing (decision 2) adds a flag (`brake_to_stop`) and two
  branches in `position_attitude_setpoint`, also in the step. Measured in
  SITL (`geofence_breach_land`): touchdown 36.7 m from home (was 26.9),
  0.67 m from where it stopped, no `GeofenceRestored`; over eight other
  seeds 37.5 to 40.1 m. The Return path is unchanged (identical numbers).
  Other landings (Land, the RC-loss failsafe, Return's descent) keep
  their point and the limiter as before.
- It lands outside, so the operator gets control back only after the
  disarm; that is what a Land action means.
- A pilot who knows Return would be better than the configured Land
  cannot choose it while outside. The configured action is the
  operator's choice made before the flight; that is the point.
- Precedence is unchanged: a battery action in force is not replaced by
  the fence action; `EmergencyStop` stays available (it is a stop, not a
  mode).
- The action is still a boot configuration (`ComplianceConfig`), not a
  parameter: a board flies the profile's Return. Making it a parameter
  (PX4 `GF_ACTION`) is an open item, outside this decision (roadmap D12).

## Alternatives and why they were rejected

- **PX4's takeover on mode change.** Rejected: it lets a mode change undo
  the regulated action, which is what D7 and SHT-İHA rule out.
- **Allow Return only (it heads home, so back towards inside).**
  Rejected: the configured action may be Land because the way home
  crosses where the vehicle must not go; the core cannot know that.
- **Land at the breach point (the first version).** Rejected: after the
  overshoot it flies back, and with the limiter it ends up inside the
  fence before the touchdown, which hands control back mid-landing.

## Amendment (D7b, 2026-11-21): no position, dropouts, the stick nudge

### Context

The review of the day's work (`docs/reference-comparison-2026-11-21.md`,
items F1 to F12) found what decisions 1 and 2 did not consider. F1: a
vehicle armed without a position had no fence at all, the ceiling
included, and nothing told the pilot; a position that arrived in the air
never became home. F4: losing the position while outside cleared the
breach memory, so either every mode change stayed refused until the
disarm, or the action restarted as the fix flickered. F5: the pilot had no
input at all during the forced action, so a forced Return toward an
obstacle or a forced landing onto a road could only be stopped by cutting
the motors.

The owner's position (2026-11-21): Oxipilot sits between hobby and
industry. A pilot with no computer must be able to arm, fly and land; a
safety fix must not ground that pilot, and the strict behaviour is
switched on by a parameter.

What the references do, read from their sources (reading log
2026-11-21, D7b):

- PX4 refuses arming without a home only when its fence action is Return
  ("Geofence Return action requires valid home"); otherwise
  `COM_ARM_WO_GPS` (default 1) allows arming without GNSS with a warning.
  Its fence check returns without touching its last result while the
  position is invalid, so the breach flags are kept. A home is set in the
  air only with `COM_HOME_IN_AIR` (default off), at the current position.
- ArduPilot refuses arming with a circle fence and no position ("Fence
  requires position"); its altitude fence uses the height above home from
  the vertical estimate alone, and a circle breach is kept while home
  cannot be updated.
- INAV (`nav_extra_arming_safety`, default `ALLOW_BYPASS`) refuses arming
  without a fix when a navigation mode is configured, unless the pilot
  holds the yaw stick high while arming, and gives a different arming
  beep with and without a fix.

### Decision

3. **Arming without a position is allowed by default; the ceiling still
   works; home may be set in the air.** Without a horizontal position
   the vehicle arms in the modes that need none (Stabilize, AltHold,
   Manual); the position modes refuse as before. The ceiling is the
   height above the arming point from the vertical estimate alone (the
   ground reference frozen at the arm), so it acts with no horizontal
   position and no home. The arm raises `Event::ArmedWithoutPosition`
   ("no position: horizontal fence and Return off"). If a position
   arrives in the air, home is set there and then
   (`Event::HomeSetInAir`, "home set in the air, not the take-off
   point") and the horizontal fence acts from then on; the vertical
   reference stays the arming point. **`ARM_POS_REQ` 1** (default 0)
   makes it strict as PX4 with a Return action and ArduPilot do: arming
   without a horizontal position is refused (`RejectReason::NoPosition`).
4. **The fence keeps its verdict while the position is unknown (PX4,
   ArduPilot).** A zone that was breached stays breached while it cannot
   be evaluated: the verdict stays `Outside`, no second
   `GeofenceBreach` when the fix comes back still outside, and
   `GeofenceRestored` as soon as that zone is evaluated inside again.
   The memory is cleared at the disarm.
5. **During a forced action the pilot keeps a stick nudge that cannot
   undo it.** Mode changes stay refused (decision 1). The sticks may move
   the vehicle; the part of the stick's velocity that points away from
   home is removed (`Compliance::limit_outward_ne`):
   - forced landing (`SafetyOverride` with the fence forced): sideways
     and inward; on release it brakes and lands where it stops (decision
     2). Without a horizontal position there is no outward direction: the
     sticks tilt it as in Land without a position;
   - forced Return, climb: sideways and inward, as the landing;
   - forced Return, cruise: sideways only, perpendicular to the way home,
     added to the homing speed; the target stays home, so the vehicle
     goes home when the stick is released;
   - Return's descent (any Return, forced or not): sideways and inward
     (the normal fence limiter when not forced), as ArduPilot repositions
     in its Return's descent.
   The yaw stick turns the vehicle in all of them. A suspected touchdown
   (the landing's confirm time running) ends the nudge: it yields to the
   touchdown handling, it does not fight it.
6. Precedence is unchanged: a battery action in force is not replaced; the
   nudge applies to it only where it is a Return's descent.

### Consequences

- The pilot without a computer learns each state from the OSD and the
  status text: "no position" on the OSD warning line while armed (or
  disarmed) with a GNSS receiver configured and no position, the two
  status lines above, "arm refused: no position (ARM_POS_REQ 1)" in the
  strict case, "failsafe" during the forced landing. There is no buzzer
  path in the firmware yet (the ESC beeps work only while disarmed), and
  the LED work is on hold; INAV's arming beep with and without a fix is
  the model when one is added.
- **Deviation from PX4:** with the fence action Return, PX4 refuses to arm
  without home; we allow it by default (hobby pilot) and refuse with
  `ARM_POS_REQ` 1. PX4 sets an in-air home only when enabled
  (`COM_HOME_IN_AIR`) and takes its altitude there; we always do it and
  keep the arming point as the vertical reference, so the ceiling does not
  move up with an in-air home.
- **Deviation from PX4's takeover:** the nudge is ArduPilot's reposition
  (Land, Return's descent) extended to the forced actions with the outward
  part removed; PX4 lets a mode change end the action, which decision 1
  rules out.
- One parameter (`ARM_POS_REQ`, index 95, one of the two free slots),
  one reject reason, two events (log schema 26).
- The control step grows (the zone memory in `evaluate`, the nudge
  branches, the outward cut): the `hotpath` baseline moves.

### Alternatives and why they were rejected

- **Refuse arming without a position whenever a fence is configured (the
  review's first direction, PX4 with Return, ArduPilot).** Rejected as the
  default: it grounds the hobby pilot flying Stabilize where GNSS is poor
  or absent. Kept as `ARM_POS_REQ` 1.
- **INAV's yaw-stick bypass.** Rejected: a hidden stick gesture is easy to
  do by accident and hard to learn without a manual; the parameter and
  the warnings say the same thing openly.
- **No nudge in a forced Return's cruise.** Rejected: an obstacle on the
  way home is the case the review names. A sideways-only nudge cannot take
  it further out, and the vehicle resumes the way home on release.
- **Hold the last `Inside` while the position is unknown.** Rejected:
  `Unknown` must not become a permission for autonomous modes; only the
  breach is held.

## Known gaps (after D7b)

Closed by the amendment: F1 (decision 3), F4 (decision 4), F5 (decision
5); F3 (an estimator reset carried into the setpoints) was closed in the
same package outside this ADR (`docs/book/src/subsystems/estimator.md`).
Still open: the action is never escalated if it does not bring the vehicle
back, and Return has no progress check (F2); a Return that cannot complete
has no way out (F6). These are to be closed before position flight leaves
simulation.
