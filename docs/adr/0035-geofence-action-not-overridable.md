<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0035: A geofence action in the air is not overridden while outside

**Status:** Accepted (2026-11-21, owner via the coordinator; roadmap D7
in SITL). Amended the same day (work package D7b, review items F1, F4,
F5): decisions 3 to 6; and again (work package D7c, review items F2 and
most of F6): decisions 7 to 10 and the rewritten "Known gaps" below.
Decisions 1 and 2 are unchanged.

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
   reference stays the arming point. **`ARM_POS_REQ` 1** (default 0;
   since 2026-11-24 PX4 `COM_ARM_WO_GPS`'s values, DL69: 0 refuses, 1
   allows with the warning and is the default, 2 allows without it; the
   values below are the old encoding)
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

## Amendment (D7c, 2026-11-21): escalation and Return's progress check

### Context

Review item F2: the action was raised once and never looked at again. A
forced Return that did not bring the vehicle back (a disturbed compass, a
wind beyond the vehicle) flew on outward for as long as it flew, and a
Return of any kind with no progress, or with a climb that could not
complete, had no way out (F6). The owner (2026-11-21): "if the other
flight controllers work this way, we do the same"; never a motor cut by
default (DL22).

What the references do, read from their sources (reading log 2026-11-21,
D7c):

- **PX4** does not escalate a geofence action: `GF_ACTION` is raised as a
  failsafe once (Terminate is one of its values, off by default, and
  flight termination is behind a circuit breaker); a Return has no
  progress check; its failsafe framework takes the more severe action when
  several hold and does not go into Return "if already landing". What
  keeps a PX4 Return from flying away on a bad compass is the estimator's
  emergency yaw reset from the GNSS velocity (ADR-0037, "Open").
- **ArduPilot** sets a backup fence when a fence is breached, 20 m beyond
  the breach distance on a multicopter (100 m on a plane), set again 20 m
  further at each crossing; each crossing raises the action again; more
  than 100 m outside it lands (`AC_FENCE_GIVE_UP_DISTANCE`).
- **INAV** ends RTH in an emergency landing (self-level and descend) once
  the distance to home has grown `nav_rth_abort_threshold` (500 m) over
  its least value.
- **Betaflight**'s GPS Rescue checks once a second, a bad second counted
  up and a good one down: the climb under half its target for 10 s
  (accepted where it is, a failure), the way home under a fifth of the
  ground speed for 20 s (a flyaway); a failure gives an emergency descent,
  by default only during an RC failsafe.

What they have in common: the action is looked at again against the
distance it should be reducing (ArduPilot outward, INAV and Betaflight
toward home), the answer is a landing where the vehicle is, and none cuts
the motors by default.

### Decision

7. **The backup fence (ArduPilot's).** At a breach the compliance module
   sets a backup `FENCE_BACKUP_M` (20 m) beyond where the breach was
   found, through that zone (radius or ceiling, with the zone memory of
   decision 4); crossing it raises `StepResult::escalated` and sets the
   backup 20 m further. While the action is forced in the air, the first
   escalation turns it into the forced landing (decision 2: brake, land
   where it stops, mode changes refused); a forced landing that still
   crosses the next backup descends level, without the position loop
   (PX4's Descend: its position loop is not doing its job; a wrong heading
   flies it away). Each raises `Event::GeofenceEscalated { zone, level }`
   ("fence: still going out, landing", "... landing level"). Never a motor
   cut. ArduPilot's 100 m give-up is not needed: the first backup is
   nearer.
8. **A landing under way is not replaced by Return** when a breach is
   found during it (PX4's failsafe: "if already landing, do not go into
   Return"), as a battery action is not (decision 6). Before this, a
   dropout and the reset after it could restore the fence on a wrong
   estimate, and the next breach started Return again in the middle of the
   descent.
9. **Return's progress check (Betaflight's; INAV's in spirit), in every
   Return.** Once a second in its climb, a height gain under 0.2 m counts
   one up and a larger one one down (never under zero); at 10 the climb has
   stalled. In its cruise, an approach to home under a fifth of the cruise
   speed (0.6 m) counts one up, a larger one one down; at 20 it has made no
   progress. Either ends the Return in a landing where it is, with
   `Event::ReturnStalled { climbing }` ("Return: cannot climb, landing",
   "Return: no way home, landing"): the fence's forced landing while the
   fence forces the Return, Land otherwise (the pilot may take over from
   it). Both hold the position as they descend, which drifts least in a
   wind beyond the vehicle (measured: a level descent there drifted to
   105 m from home instead of 56 m); a wrong heading makes the position
   invalid first (ADR-0037) and descends level anyway.
10. **The heading is not checked against the GNSS velocity here.** PX4 and
    ArduPilot do it in the estimator, with a second yaw estimator (the
    EKF-GSF); that is a larger estimator change, recorded as open in
    ADR-0037 and not started.

### Consequences

- Measured in SITL (D7c notes in `docs/work-packages.md`), before = main:
  a compass turned 180 degrees during a forced Return
  (`fence_compass_return`): 119 m from home at most (207 m before; over
  six seeds 92 to 119 m against 164 to 207 m); turned 90 degrees, six
  seeds 62 to 244 m against 81 to 264 m, one of the six worse than before
  (a wrong heading is bounded by this, not cured). A wind beyond the
  vehicle in a forced Return (`fence_strong_wind_return`): two
  escalations, it lands 84 m from home (before: still in Return 217 m out
  when the run ended at 150 s). A Return against that wind without a fence
  (`return_strong_wind_stalls`): no progress, it lands 56 m from home
  (before: 94 m out at 120 s and drifting). A Return whose climb cannot
  complete (`return_climb_stalled`, the motors down to 0.415 of their
  thrust): it gives up 10 s on and disarms on the ground (before: armed on
  the ground in Return to the end of the run). The normal breach cases
  measure exactly as before (`geofence_breach_return`,
  `geofence_breach_land`, `geofence_land_nudge`,
  `geofence_poshold_stops_inside`, `return_home_and_land`).
- Most of F6 closes: a stuck climb and a cruise that cannot arrive (the
  1 m and 0.5 m/s arrival included: 20 s without progress near home ends
  in a landing there) end in a landing. What remains of F6: a critical
  battery during a Return that is progressing still lets it go on (as PX4
  and ArduPilot do), and Betaflight's acceptance of a reached height (it
  goes home lower) is not taken: we land.
- The control step grows: `Compliance::evaluate` by the backup (a
  comparison and a store), `supervise` by `supervise_return` (one
  timestamp comparison a step, its body once a second), `supervise_fence`
  by the escalation branch, the failsafe branch of `control` by one flag.
  The `hotpath` baseline moves.
- Two events (log schema 27).

### Alternatives and why they were rejected

- **A motor cut beyond a hard limit (PX4's Terminate, an ArduPilot
  option).** Rejected as a default (DL22, the owner) and not added as an
  option (it needs a parameter, and a parachute to make sense).
- **INAV's 500 m threshold.** Rejected: on our 30 m test fence and a
  small multicopter it would never act; ArduPilot's 20 m and Betaflight's
  20 s are on the scale we fly.
- **The level descent for every stalled Return (INAV's and Betaflight's
  emergency landing).** Rejected: they have no position-holding landing in
  that state; ours holds against a wind the vehicle could not fly home
  through and drifts half as far.
- **Escalate only once, to the forced landing.** Rejected after a
  measurement: with a wrong heading the forced landing's own position loop
  flew the vehicle 577 m; ArduPilot sets its backup again at each
  crossing, and here the second crossing descends level.

## Amendment (2026-11-25, DL121): the speed limit brakes

The outward speed limit near the radius (`limit_velocity_ne`) no longer
falls linearly with the distance left (1 m/s per metre), which let a
vehicle at 10 m/s through: it is the speed from which the vehicle stops
on the stop line at `POS_ACC_HOR` with `POS_JERK_MAX`, PX4's collision
prevention rule. The forced action is unchanged: it cannot be overridden,
and the limiter still does not act in the fence's own forced landing.

## Known gaps (after D7c)

Closed by the amendments: F1 (decision 3), F4 (decision 4), F5 (decision
5), F2 (decisions 7 to 9) and most of F6 (decision 9); F3 was closed in
D7b outside this ADR and F13 in ADR-0037. Still open: the heading against
the GNSS velocity (decision 10, ADR-0037), a battery-aware Return (F7),
the action as a parameter (D12).

## Known gaps (after D7b, superseded)

Closed by the amendment: F1 (decision 3), F4 (decision 4), F5 (decision
5); F3 (an estimator reset carried into the setpoints) was closed in the
same package outside this ADR (`docs/book/src/subsystems/estimator.md`).
Still open: the action is never escalated if it does not bring the vehicle
back, and Return has no progress check (F2); a Return that cannot complete
has no way out (F6). These are to be closed before position flight leaves
simulation.
