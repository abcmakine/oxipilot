# Life of a ground-station command

This page follows a request from the ground station (OxiDeck, or any
MAVLink 2 ground station) to the core and back, on the board and in
SITL. Read [Life of a control step](control-step.md) first; the message
and command numbers are in the [MAVLink contract](../reference/mavlink.md).

## The path

```text
 ground station                    board, I/O executor                 board, TIM6 interrupt
 --------------                    -------------------                 ---------------------
 COMMAND_LONG  --USB CDC-->  mavlink_link (link.rs)
                               Parser::push           (oxi-mavlink: CRC with
                                                       known_crc_extra; unknown
                                                       ids are dropped)
                               Frame::parse::<CommandLong>
                               handle_command
                                 target_system not 0 or 1 -> no answer
                                 reboot / save / motor test / beep: handled here
                                 core_command(c) -> Command
                                 COMMANDS.publish(StampedCommand {
                                   source: GroundStation })  ------->  cmd_rx.drain_into
                                                                       Inputs::commands
               <-- COMMAND_ACK --  arm, disarm, mode: 20 ms later,     Autopilot::step
                                   from OUTPUTS (armed flag, mode):      handle_command
                                   ACCEPTED or DENIED; calibrations:     -> ArmRejected /
                                   ACCEPTED = "handed to the core"          CommandRejected /
                                                                            ModeChanged / ...
                                                                       notices::scan(&o)
               <-- STATUSTEXT ---  notices::take()   <----------------  (queue of 8, in order)
               <-- HEARTBEAT ----  heartbeat(): custom_mode, armed  <-  OUTPUTS.publish(o)
```

Three things follow from this design:

- **The ACK is the core's verdict** for arm, disarm and mode commands.
  The core answers one step later; the board waits `VERDICT_WAIT_MS`
  (20 ms, the telemetry loop pauses that long) and answers ACCEPTED when
  the outputs show what was asked (`Done::after` / `Done::seen` in
  the firmware's `commands.rs`: armed, disarmed, or in the mode; already in it counts) and
  DENIED otherwise. The reason comes as a STATUSTEXT
  (`crates/firmware/src/notices.rs`). Calibrations are ACCEPTED when
  handed over; their outcome is a STATUSTEXT. SITL answers from the
  step's events instead (DENIED on any `ArmRejected` or
  `CommandRejected`): the same answer unless an RC switch acts in the
  same step.
- **The core does not know the command came over MAVLink.** It sees a
  `StampedCommand` with `CommandSource::GroundStation`, logged like any
  other input, so `replay` re-runs the same decision.
- **Notices are queued.** `notices::scan` puts each notice of the step
  into a lock-free single-producer, single-consumer ring of 8
  (`notices::QUEUE`); the telemetry loop sends one per tick (~40 ms), in
  order. If it falls more than 8 behind, the oldest are dropped and
  counted (`notices lost` in STATUSTEXT slot 6). The events themselves
  are all in the log.

Parameters take a parallel path (`PARAM_SET` -> `params::CHANGES` ->
`Inputs::params`); Save, motor test, beep and reboot never reach the core.

## Worked examples

### Arm

1. `COMMAND_LONG` 400 (`COMPONENT_ARM_DISARM`), param1 exactly 1.0.
   `core_command` maps it to `Command::Arm`; any other param1 except 0.0
   is DENIED here and changes nothing (with the WARNING STATUSTEXT
   `arm refused: param1 must be 1 (0 disarms)`).
2. ACK ACCEPTED. In the next step `handle_command` calls
   `arm_reject_reason`, which checks in this order and stops at the first
   failure: not disarmed (`AlreadyInState`), kill switch high
   (`KillSwitch`), fault reset (`UnexpectedReset`), platform fault
   (`PlatformFault`), outputs held by an ESC link session or a vehicle charging or on USB power (`OutputsHeld`),
   loop overloaded (`SystemOverloaded`), motor outputs (`MotorOutputs`),
   estimator (`EstimatorNotReady`), tilt above 30 degrees (`NotLevel`),
   compliance (`ComplianceDenied`), battery under its warning level
   (`BatteryLow`), RC (`RcMissing`), RC channel clash (`RcChannels`),
   throttle (`ThrottleNotLow`). The table with every text and test is in
   [Modes, arming and failsafe](../subsystems/modes-and-failsafe.md#arming).
3. Refused: `Event::ArmRejected { reason }`, STATUSTEXT
   `arm refused: <reason>` (WARNING). Accepted: controllers reset, home
   captured, `ModeChanged { Disarmed -> Stabilize }`, STATUSTEXT
   `mode Disarmed -> Stabilize`, heartbeat with `SAFETY_ARMED`.

The arm switch takes the same path from `rc_switches` with
`CommandSource::Rc`.

### Disarm

`COMPONENT_ARM_DISARM` param1 0.0 is `Command::Disarm`. On the ground it
is accepted; in the air the core refuses it with `NotLanded` and the
board answers DENIED after its 20 ms wait. param1 0.0 with param2 21196
is `Command::EmergencyStop { confirm: true }`: accepted always (also in a
clock fault), from `Rc` or `GroundStation` only.

### Mode change

1. `COMMAND_LONG` 176 (`DO_SET_MODE`), param2 = `custom_mode`; a
   `SET_MODE` message is turned into this command first
   (`CommandLong::from_set_mode`) and goes the same way. The board and
   the SITL accept an exact integer 1..7 through one decoder,
   `FlightMode::from_set_mode` in `core-types` (Manual, Stabilize,
   AltHold, PositionHold, Mission, Return, Land). 0, 8, negative values,
   fractions and NaN are DENIED: mode 0 never disarms.
2. The core checks per mode in `handle_command` (armed, attitude, RC,
   the sensors the mode needs, the geofence; see
   [Modes](../subsystems/modes-and-failsafe.md#modes)). Refused:
   `CommandRejected { reason }`, STATUSTEXT `refused: <reason>`.
   Accepted: `ModeChanged`, STATUSTEXT `mode <from> -> <to>`.
3. The ACK follows 20 ms later: ACCEPTED if the heartbeat's mode is now
   the one asked for, else DENIED.

### Land

The ground station's Land button sends `DO_SET_MODE` 7; `NAV_LAND` (21)
gives `Command::Land` on the board and in SITL. Both reach the same arm
of `handle_command`:

1. Refused with `NotArmed` while disarmed (checked first, so the reason
   reads right whatever the estimate), `AlreadyInState` in Land,
   `EstimatorNotReady` without attitude, `MissingSensorForMode` without a
   height estimate, and `ComplianceDenied` while a geofence action is in
   force (the fence's Return or landing cannot be swapped for Land).
2. Accepted from any armed mode, a failsafe hold included:
   `enter_land` takes the position and height here as the targets and
   enters `FlightMode::Land`; `control` flies it in the SafetyOverride
   branch (hold position, else level; the staged descent; touchdown
   detection; disarm 1 s after landing).
3. The ACK is ACCEPTED once the heartbeat says Land. The pilot leaves it
   by moving the mode switch or by another mode command. See
   [Modes](../subsystems/modes-and-failsafe.md#modes).

### Take-off

The ground station's Take off button sends `NAV_TAKEOFF` (22) with the
height in param7 (ADR-0024 D2 option B):

1. Board (`core_command`) and SITL bridge: a param7 that is not a
   positive number is DENIED there and never reaches the core; otherwise
   `Command::Takeoff { alt_m: param7 }` goes to `COMMANDS`.
2. The core (`Autopilot::takeoff`): refused with `EstimatorNotReady`,
   `NotArmed`, `MissingSensorForMode` (no height), `OutOfRange`,
   `FailsafeActive`, `ModeUnsupportedForVehicle` (not Stabilize or
   AltHold), `AlreadyInState` (in the air) or `ComplianceDenied`.
   Accepted with a position (and what the Takeoff mode needs): the
   Takeoff mode's climb in place to the height above home
   (`TKO_ALT_MAX` when none is given), then Hold (DL-new-takeoffpos). Without one:
   AltHold with the height set point at the ground reference plus the
   height, a take-off request until the vehicle has left the ground;
   AltHold's climb control flies it.
3. The ACK, 20 ms later on the board: ACCEPTED when the heartbeat's mode
   is AltHold, Takeoff or Hold and the core raised no refusal since the
   command was handed over (`notices::refusals`: the vehicle may have
   been in AltHold already), else DENIED with the `refused: <reason>` STATUSTEXT. See
   [Modes](../subsystems/modes-and-failsafe.md#commanded-take-off).

### Parameter set

1. `PARAM_SET` -> `handle_params` -> `params::request_set`
   (`crates/firmware/src/params.rs`). A `SERn_ALLOW` name is read-only and
   is answered with its value. An unknown name gets no answer at all. A
   known one is converted by the type of its definition (`I32`: the float
   C-cast, `Bool`: non-zero, `F32`: as is) and published on
   `params::CHANGES`.
2. The control interrupt drains it into `Inputs::params`; `apply_params`
   calls `Table::set` on the core's `Params`, which refuses an unknown name, a wrong type, a
   non-finite or out-of-range value, and a disarmed-only parameter while
   armed. A refusal is `Event::ParamRejected { id }` (in the log, no
   STATUSTEXT).
3. After a step with a change the firmware republishes `params::TABLE`.
   The link waits 5 ms and answers `PARAM_VALUE` with the value **in
   effect**, so a refused change reads back the old value.

The change is in RAM only; it survives a reset only after Save. Some
parameters are read by the platform at boot (`SERn_FUNC`, `RC_PROTO`,
`FRAME_TYPE`, `LOG_MODE`, `BENCH_PROFILE`, `VTX_PROTO`) and take effect
at the next boot; `OUTn_FUNC` and `MOT_REV` take effect at once while
disarmed (`Motors::update` follows the table).

### Save

`COMMAND_LONG` 245 (`PREFLIGHT_STORAGE`), param1 1.0, handled entirely in
the firmware:

1. Armed: DENIED. Table larger than the store (`params::fits`): FAILED.
   Otherwise ACCEPTED.
2. 50 ms later the armed flag is checked again (a second ACK DENIED if the
   vehicle was armed meanwhile); then `params::save` encodes
   `params::TABLE.latest()` and `param_flash::request_save` resets the
   board.
3. At the next boot `params::boot` writes the sector before the watchdog
   starts and reports the outcome in the STATUSTEXT rotation. See
   [Parameters and storage](../subsystems/parameters.md).

### Motor test

`COMMAND_LONG` 209 (`DO_MOTOR_TEST`), handled in the firmware
(`motor_test` in the firmware's `commands.rs`, rules in `motors.rs`):

1. DENIED (and any running test stopped) when armed, in the first 10 s
   after boot (`TEST_NOT_BEFORE_MS`), param2 not 0, param1 not an output
   1..motor count, param3 outside 0..100, or param4 not positive.
2. param3 0 stops the test. Otherwise `motors::start_test` sets output,
   per-mille throttle and end time (at most `TEST_MAX_MS`, 3 s).
3. Every control step, `Motors::update` asks `disarmed_action`, which
   gives `Disarmed::Test` while the test is valid; `esc_frames` sends the
   throttle to that output only. Arming, the throttle stick above
   1100 us (`rc::channel_up`) and a broken USB link (`stop_test` in
   `mavlink_link`) end it. A core command handed over also stops it.

### Board-only commands: when they are denied

`handle_command` in the firmware's `commands.rs` checks these first, before any core
command:

1. While an ESC link session runs (`escid::busy`): DENIED for motor test,
   beep (31010), Save, a second identify (31011), and
   `PREFLIGHT_REBOOT_SHUTDOWN` with param1 3 (bootloader), 97 (ROM loader), 99 (watchdog
   test) or 98 (USB replug test). The session owns the motor pins
   ([ESC link](../subsystems/esc-link.md)).
2. Armed: DENIED for param1 3, 97, 99 and 98, which stop the loop or drop the
   ground link, and for Save. Motor test and identify check armed
   themselves.
3. Param1 98 (`REPLUG_TEST_PARAM1`) is ACCEPTED otherwise: the board
   leaves the USB bus for two seconds and comes back. It is a bench tool
   for the USB recovery described in
   [Running on a board](../getting-started/board.md#what-the-board-reports).

### Gyro calibration

1. `COMMAND_LONG` 241 (`PREFLIGHT_CALIBRATION`), param1 exactly 1.0 ->
   `Command::CalibrateGyro`; ACK ACCEPTED (handed over).
2. `handle_command`: refused with `NotDisarmed` (armed),
   `EstimatorNotReady` (the start-up is still measuring the bias itself)
   or `AlreadyInState` (one is running); STATUSTEXT `refused: <reason>`.
   Otherwise a `GyroCal` starts.
3. For `GYRO_CAL_T` (2 s) every plausible sample is added in phase 2 of
   the step. Then `GyroCal::bias` gives the mean when the window was
   still; `Estimator::set_gyro_bias` takes it. One
   `Event::GyroCalibration { ok }` reports the end; arming meanwhile ends
   it with `ok: false`. Nothing is stored.

### Accelerometer calibration

1. `PREFLIGHT_CALIBRATION` with param1 not 1 and param5 exactly 1.0 ->
   `Command::CalibrateAccel`. Refused with `NotDisarmed` or
   `AlreadyInState`.
2. `AccelCal::add` (`crates/core-autopilot/src/accel_cal.rs`) measures a
   side after one still second; each new side is
   `Event::AccelCalSide { side, done }`, sent as a progress STATUSTEXT the
   ground station parses (side flags in the order level, upside down,
   nose up, nose down, left, right).
3. With all six: `Event::AccelCalibration { ok: true }` and the six
   `ACC_*` parameters written into the table (in effect at once). A bad
   result, arming, or 60 s without a new side: `ok: false`, nothing
   changed. **Save** keeps a good result across a reset.

### Compass calibration

1. `PREFLIGHT_CALIBRATION` with param1 and param5 not 1 and param2
   exactly 1.0 -> `Command::CalibrateMag`. Refused with `NotDisarmed` or
   `AlreadyInState`.
2. `MagCal::add` (`crates/core-autopilot/src/mag_cal.rs`) keeps readings
   per octant; each completed octant is `Event::MagCalProgress { done }`,
   a progress STATUSTEXT.
3. With all eight: the ellipsoid fit, then `Event::MagCalibration {
   outcome, field_mg }`; `Done` writes the six `MAG_*` parameters (in
   effect at once, **Save** keeps them), every other outcome changes
   nothing. Arming cancels it. The texts:
   [MAVLink contract](../reference/mavlink.md#compass-calibration).

Details of the calibrations: [Estimator](../subsystems/estimator.md#gyro-bias-and-calibration),
[compass](../subsystems/estimator.md#compass-calibration).

## In SITL

`sim/runner/src/mavlink_link.rs` (`MavlinkBridge`) speaks the same
contract over UDP with these differences:

| | Board | SITL |
|---|---|---|
| Arm | param1 exactly 1.0 | param1 >= 0.5 |
| `DO_SET_MODE` | exact 1..7 (`FlightMode::from_set_mode`) | the same decoder: 0, 8, negative, fractions and NaN are DENIED |
| `SET_MODE` | taken as the `DO_SET_MODE` it means (`CommandLong::from_set_mode`), same handler, rules and `COMMAND_ACK` (176) | the same conversion, then the SITL's `DO_SET_MODE`, with its `COMMAND_ACK` |
| `NAV_LAND` | handed to the core (`Command::Land`) | handed to the core |
| `NAV_TAKEOFF` | param7 > 0: handed to the core (`Command::Takeoff`); else DENIED | the same |
| `HEARTBEAT` (`MAV_TYPE` 6) in | `Inputs::gcs_heartbeat` in the next step | the same |
| `NAV_RETURN_TO_LAUNCH`, `MISSION_START` | UNSUPPORTED | handed to the core |
| `COMMAND_ACK` | arm, disarm, mode, take-off: 20 ms later from the outputs (DENIED if not done); others ACCEPTED when handed over | after the step: DENIED if the step had any `ArmRejected` or `CommandRejected` |
| Save, motor test, beep, reboot | yes | UNSUPPORTED |
| Calibrations | yes | yes |
| `MANUAL_CONTROL` | - | joystick to RC; 0.5 s without it is RC loss |
| Mission protocol | - | yes |

Adding a message or command on either side: [this guide](../guides/add-mavlink.md).
