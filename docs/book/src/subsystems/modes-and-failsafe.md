# Modes, arming and failsafe

Crates: `core-autopilot`, `core-failsafe`.

## Modes

| Mode | Needs | Behaviour |
|---|---|---|
| Disarmed | - | Motors at zero |
| Manual | RC | Rate mode: sticks give body rates (`ACRO_RATE` roll/pitch, `ACRO_YAW_RATE` yaw, shaped by `ACRO_EXPO` / `ACRO_EXPO_Y`: `(1 - e) x + e x^3`, PX4's curve) and collective thrust; nothing levels the vehicle (PX4's Acro) |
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
ID required but not confirmed), RC is missing, the throttle is not low, or
a motor position has no output (`MotorOutputs`, see Drivers), two RC
functions share a channel (`RcChannels`), or the vehicle is tilted more
than `STAB_TILT_MAX` or upside down (`NotLevel`, as PX4 and ArduPilot; a
wrong IMU rotation in a board file shows up here first). The ground station can arm,
disarm and change mode on the board too (`COMMAND_LONG`, see the MAVLink
contract): the firmware hands the command to the core through
`COMMANDS`, where it gets the same checks.
**Disarm and a confirmed emergency stop are always accepted.**

### From the transmitter (ADR-0015)

The firmware hands every receiver frame to the core (`rc::FRAME`), and
`Autopilot::rc_switches` turns two switches into the same commands a
ground station sends, so they get the same checks:

- **Sticks** come from `RC_MAP_ROLL`, `RC_MAP_PITCH`, `RC_MAP_THR`,
  `RC_MAP_YAW` (1-based; default AETR, ExpressLRS/CRSF order).
- **Arm switch** `RC_ARM_CH` (default 5, AUX1; 0 none): high above
  1700 us, low below 1300 us, unchanged in between. Low to high arms; a
  switch already high at the first frame, or after a refusal, must be
  cycled. Low disarms on the ground, or in Stabilize with the throttle at
  the bottom; in a height mode the stick at the bottom is a normal
  descent, so there only the ground counts. A bumped switch does not cut
  the motors in flight.
- **Mode switch** `RC_MODE_CH` (default 6, AUX2) with six positions, the
  mode of each in `RC_MODE1` .. `RC_MODE6` (2 Stabilize, 3 AltHold,
  4 PositionHold, 5 Mission, 6 Return). The bands are the midpoints of the
  pulses six-position switches commonly send, so a 3-position switch gives
  positions 1, 4, 6: by default Stabilize, AltHold, PositionHold. It acts
  on a change of position and once after arming; a ground station mode
  stays until the switch moves; a mode that cannot start is refused and
  the old one stays. Not while the failsafe holds the vehicle.

- **Return switch** `RC_RTL_CH` (default 0, not used; ADR-0017): high
  asks for Return; low hands the mode back to the mode switch's slot.
- **Kill switch** `RC_KILL_CH` (default 0, not used): high stops the
  motors at once, also in the air (an emergency stop from the RC source),
  and arming is refused while it is high (`KillSwitch`).

The channels are read every step, so a change applies at once. OxiDeck
finds a channel by watching which one moves when the user presses
*Detect* and moves the switch (VEHICLE → Radio).

The firmware reports an arm refusal, a refused command and a mode change
at once as STATUSTEXT (`crates/firmware/src/notices.rs`), for example
`arm refused: throttle not low`.

## Failsafe

RC loss (no frame for `RC_TIMEOUT_T`, or the receiver's failsafe flag) and
estimator loss in flight lead, after `FS_HOLD_T`, to the action that the
available sensors allow (Return, Land, or SafetyOverride descent at
`FS_DESCENT_VEL`), mirroring PX4's failsafe chain. On the ground the
vehicle disarms after `DISARM_IDLE_T` at idle.

### Landing detection

`Autopilot::update_landed` decides whether the ground is holding the
vehicle; the modes use it to idle the motors and start the disarm timer.

1. **Suspicion:** a descent is wanted (negative climb setpoint, or low
   throttle in Stabilize) and the vertical speed stays within 0.15 m/s
   for 300 ms. This is not proof: a climb turning into a descent is just
   as still for a moment.
2. **Test (automatic throttle only):** the thrust is ramped to zero over
   0.7 s. In the air the vehicle sinks within centimetres, is no longer
   still, and the thrust comes back in 0.15 s. On the ground it stays
   still.
3. **Landed** when the ramp ends: motors idle, controllers reset, and the
   vehicle disarms after `DISARM_IDLE_T`.

In Stabilize the pilot's hand is the thrust: no ramp, landed after the
300 ms, and landed does not cut the motors. A take-off request or a clear
climb ends the landed state. PX4 (ground contact, maybe landed, landed)
and ArduPilot (motors at the lower limit first) stage it the same way.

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
