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

Parameter details: [Parameters](../reference/parameters.md).
