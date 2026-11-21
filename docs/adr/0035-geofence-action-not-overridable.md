<!-- SPDX-License-Identifier: Apache-2.0 -->
# ADR-0035: A geofence action in the air is not overridden while outside

**Status:** Accepted (2026-11-21, owner via the coordinator; roadmap D7
in SITL).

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

## Known gaps (review of 2026-11-21)

A comparison with PX4, ArduPilot, INAV and Betaflight
(`docs/reference-comparison-2026-11-21.md`, items F1 to F12) found what
this decision did not consider: the pilot has no input at all during the
forced action, not even a stick nudge, so a forced Return toward an
obstacle can only be stopped by cutting the motors (F5; ArduPilot's
equivalent option still lets the pilot reposition by stick); the action is
never escalated if it does not bring the vehicle back (F2); the fence is
silently off when the vehicle was armed without a position (F1); and a
position dropout while outside clears the breach memory (F4). The rule
itself stands; these are to be closed before position flight leaves
simulation.
