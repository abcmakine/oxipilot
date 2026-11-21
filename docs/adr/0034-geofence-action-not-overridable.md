<!-- SPDX-License-Identifier: Apache-2.0 -->
# ADR-0034: A geofence action in the air is not overridden while outside

**Status:** Proposed (2026-11-21, roadmap D7 in SITL).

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

## Decision

While a geofence action is forced in the air, no command and no RC
switch changes the mode, Return included; the forced action ends only
when the vehicle is back inside (`GeofenceRestored`) or disarmed. After
the restore the operator can select any mode again.

## Consequences

- A Return asked for during a forced fence landing is refused with
  `ComplianceDenied` (core change, one branch in `handle_command`; it is
  part of the step, so the `hotpath` baseline may move).
- A pilot who knows Return would be better than the configured Land
  cannot choose it while outside. The configured action is the
  operator's choice made before the flight; that is the point.
- Precedence is unchanged: a battery action in force is not replaced by
  the fence action; `EmergencyStop` stays available (it is a stop, not a
  mode).
- The action is still a boot configuration (`ComplianceConfig`), not a
  parameter: a board flies the profile's Return. Making it a parameter
  (PX4 `GF_ACTION`) is an open item, outside this decision.

## Alternatives and why they were rejected

- **PX4's takeover on mode change.** Rejected: it lets a mode change undo
  the regulated action, which is what D7 and SHT-İHA rule out.
- **Allow Return only (it heads home, so back towards inside).**
  Rejected: the configured action may be Land because the way home
  crosses where the vehicle must not go; the core cannot know that.
