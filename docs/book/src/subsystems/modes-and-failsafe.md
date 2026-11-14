# Modes, arming and failsafe

Crates: `core-autopilot`, `core-failsafe`.

## Modes

| Mode | Needs | Behaviour |
|---|---|---|
| Disarmed | - | Motors at zero |
| Stabilize | attitude, RC | Sticks give tilt, yaw rate and collective thrust |
| AltHold | + vertical estimate | Throttle stick is a climb rate |
| PositionHold | + horizontal position (real GNSS) | Holds position and altitude |
| Mission | position, a valid mission | Flies the uploaded items ([Missions](missions.md)) |
| Return | position, home | Back to home, hover, land, disarm |
| Land | - | Controlled descent, disarm on the ground |
| SafetyOverride | - | Level attitude and controlled descent when RC or attitude is lost |

The MAVLink `custom_mode` numbers are in the [MAVLink contract](../reference/mavlink.md).

## Arming

Refused, each time with an `ArmRejected` event and a reason, when: the
last start was a watchdog or brown-out reset (`UnexpectedReset`), the
estimator is not ready, compliance denies it (outside the fence, Remote
ID required but not confirmed), RC is missing, or the throttle is not low.
**Disarm and a confirmed emergency stop are always accepted.**

## Failsafe

RC loss (no frame for `RC_TIMEOUT_T`, or the receiver's failsafe flag) and
estimator loss in flight lead, after `FS_HOLD_T`, to the action that the
available sensors allow (Return, Land, or SafetyOverride descent at
`FS_DESCENT_VEL`), mirroring PX4's failsafe chain. On the ground the
vehicle disarms after `DISARM_IDLE_T` at idle.

What SafetyOverride does depends on what the estimator still offers:

| Attitude | Height | Behaviour |
|---|---|---|
| valid | valid | level (or hold position), hold then descend at `FS_DESCENT_VEL`, disarm on the ground |
| valid | lost | level, open-loop descent at 90 % of hover thrust; landing is **not** detected (a climb rate that means nothing must not cut the motors in the air), the operator disarms |
| lost | - | angular-rate damping only, 90 % of hover thrust |

Position modes (PositionHold, Return, Mission) need a valid **heading** as
well as position and velocity: a velocity command becomes a tilt in the
body frame, so with an unknown heading the vehicle accelerates the wrong
way. On a board without a magnetometer the heading becomes valid only
once GNSS velocity has made it observable.

Parameter details: [Parameters](../reference/parameters.md).
