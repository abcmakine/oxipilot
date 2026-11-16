# Life of a ground-station command

This page follows a request from the ground station (OxiDeck, or any
MAVLink 2 ground station) to the core and back, on the board and in
SITL. Read [Life of a control step](control-step.md) first; the message
and command numbers are in the [MAVLink contract](../reference/mavlink.md).

## The path

```text
 ground station                    board, I/O executor                 board, TIM6 interrupt
 --------------                    -------------------                 ---------------------
 COMMAND_LONG  --USB CDC-->  mavlink_link (main.rs)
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
               <-- COMMAND_ACK --  ACCEPTED = "handed to the core"     Autopilot::step
                                   (a disarm of an armed vehicle:        handle_command
                                    answered 20 ms later from the        -> ArmRejected /
                                    armed flag)                             CommandRejected /
                                                                            ModeChanged / ...
                                                                       notices::scan(&o)
               <-- STATUSTEXT ---  notices::take()   <----------------  (latest notice)
               <-- HEARTBEAT ----  heartbeat(): custom_mode, armed  <-  OUTPUTS.publish(o)
```

Three things follow from this design:

- **The ACK is not the verdict** for a command the core decides. The core
  answers with an event one step later; the firmware turns the step's
  events into a STATUSTEXT (`crates/firmware/src/notices.rs`) and the
  heartbeat shows the resulting mode and armed flag. Only a disarm of an
  armed vehicle waits (20 ms) and answers from what the core did.
- **The core does not know the command came over MAVLink.** It sees a
  `StampedCommand` with `CommandSource::GroundStation`, logged like any
  other input, so `replay` re-runs the same decision.
- **Notices are latest-wins.** `notices::scan` keeps one notice (the
  last of the step); the telemetry loop sends it once. Two notices
  between two telemetry ticks (~40 ms) show only the second. The events
  themselves are all in the log.

Parameters take a parallel path (`PARAM_SET` -> `params::CHANGES` ->
`Inputs::params`); Save, motor test, beep and reboot never reach the core.

## Worked examples

### Arm

1. `COMMAND_LONG` 400 (`COMPONENT_ARM_DISARM`), param1 exactly 1.0.
   `core_command` maps it to `Command::Arm`; any other param1 except 0.0
   is DENIED here and changes nothing.
2. ACK ACCEPTED. In the next step `handle_command` calls
   `arm_reject_reason`, which checks in this order and stops at the first
   failure: not disarmed (`AlreadyInState`), kill switch high
   (`KillSwitch`), fault reset (`UnexpectedReset`), platform fault
   (`PlatformFault`), motor outputs (`MotorOutputs`), estimator
   (`EstimatorNotReady`), tilt above 30 degrees (`NotLevel`), compliance
   (`ComplianceDenied`), RC (`RcMissing`), RC channel clash
   (`RcChannels`), throttle (`ThrottleNotLow`).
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

1. `COMMAND_LONG` 176 (`DO_SET_MODE`), param2 = `custom_mode`. The board
   accepts an exact integer: 1..6 through `params::mode_from_code`
   (Manual, Stabilize, AltHold, PositionHold, Mission, Return) and 7
   (Land). 0, 8, fractions and NaN are DENIED: mode 0 never disarms.
2. The core checks per mode in `handle_command` (armed, attitude, RC,
   the sensors the mode needs, the geofence; see
   [Modes](../subsystems/modes-and-failsafe.md#modes)). Refused:
   `CommandRejected { reason }`, STATUSTEXT `refused: <reason>`.
   Accepted: `ModeChanged`, STATUSTEXT `mode <from> -> <to>`.
3. **Land is accepted by the board and always refused by the core**
   (`ModeUnsupportedForVehicle`): there is no Land mode in the core yet.

### Parameter set

1. `PARAM_SET` -> `handle_params` -> `params::request_set`
   (`crates/firmware/src/params.rs`). A `SERn_ALLOW` name is read-only and
   is answered with its value. An unknown name gets no answer at all. A
   known one is converted by the type of its definition (`I32`: the float
   C-cast, `Bool`: non-zero, `F32`: as is) and published on
   `params::CHANGES`.
2. The control interrupt drains it into `Inputs::params`; `apply_params`
   calls `ParamSet::set`, which refuses an unknown name, a wrong type, a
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
(`motor_test` in `main.rs`, rules in `motors.rs`):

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

Details of both calibrations: [Estimator](../subsystems/estimator.md#gyro-bias-and-calibration).

## In SITL

`sim/runner/src/mavlink_link.rs` (`MavlinkBridge`) speaks the same
contract over UDP with these differences:

| | Board | SITL |
|---|---|---|
| Arm | param1 exactly 1.0 | param1 >= 0.5 |
| `DO_SET_MODE` | exact 1..7 | any `custom_mode` 0..8 (0 is a disarm, through the same checks) |
| `SET_MODE` | not handled | handled |
| `NAV_LAND`, `NAV_RETURN_TO_LAUNCH`, `MISSION_START` | UNSUPPORTED | handed to the core |
| `COMMAND_ACK` | ACCEPTED when handed over | after the step: DENIED if the step had any `ArmRejected` or `CommandRejected` |
| Save, motor test, beep, reboot | yes | UNSUPPORTED |
| Calibrations | yes | yes |
| `MANUAL_CONTROL` | - | joystick to RC; 0.5 s without it is RC loss |
| Mission protocol | - | yes |

Adding a message or command on either side: [this guide](../guides/add-mavlink.md).
