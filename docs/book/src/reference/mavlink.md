# MAVLink contract

Oxipilot speaks MAVLink 2 (`oxi-mavlink`, Apache-2.0, `no_std`, no
allocation). It is the contract with ground stations; OxiDeck, the
project's ground station, lives in its own repository (ADR-0011).

## Flight modes (`HEARTBEAT.custom_mode`)

| Value | Mode |
|---|---|
| 0 | Disarmed |
| 1 | Manual |
| 2 | Stabilize |
| 3 | AltHold |
| 4 | PositionHold |
| 5 | Mission |
| 6 | Return |
| 7 | Land |
| 8 | SafetyOverride |

## Messages by side

| Message | SITL link (`sim-runner`) | Board firmware |
|---|---|---|
| `HEARTBEAT` | out | out, 1 Hz; armed flag and `custom_mode` from the core; ACTIVE while armed, CRITICAL on a boot or firmware CRC failure and in SafetyOverride |
| `ATTITUDE` | out, 50 Hz | out, ~25 Hz (one per telemetry tick, ~40 ms) |
| `GLOBAL_POSITION_INT` | out, 10 Hz | - |
| `SERVO_OUTPUT_RAW` | - | out, ~8 Hz: what the first eight outputs get, us (1000 stop/idle .. 2000 full), after the output map, the bench limit and the motor test |
| `RC_CHANNELS` | - | out, ~8 Hz: 16 CRSF channels while frames arrive, `chancount` 0 otherwise, link quality in `rssi` (0..254) |
| `STATUSTEXT` | - (none sent today) | out: notices at once (arm refused, command refused, mode change, calibration progress and result; `crates/firmware/src/notices.rs`) and a rotating status (see below) |
| `COMMAND_LONG` / `COMMAND_ACK` | in / out | in / out |
| `SET_MODE` | in | - |
| `MANUAL_CONTROL` | in (joystick to RC) | - |
| `PARAM_REQUEST_LIST`, `PARAM_REQUEST_READ`, `PARAM_SET` / `PARAM_VALUE` | in / out | in / out |
| Mission protocol (`MISSION_COUNT`, `..._REQUEST_INT`, `..._ITEM_INT`, `..._ACK`, `..._CLEAR_ALL`, `..._REQUEST_LIST`), `MISSION_CURRENT` | in / out | - |

The board adds read-only `SER1_ALLOW` .. `SER6_ALLOW` after the core's
parameters (ADR-0014): which protocols each UART can carry (bit 1 MAVLink 2,
2 CRSF, 3 SBUS, 4 UBX, 5 SmartAudio, 6 Tramp); setting them is answered with the value and changes
nothing.

Parameter mapping: integers and booleans travel as `INT32` (the value
C-cast in the float), floats as `REAL32`; an unknown name gets no answer;
`PARAM_SET` is answered with the value **in effect** after the core
applied or refused it.

## Commands (`COMMAND_LONG`)

The board answers only a `COMMAND_LONG` whose `target_system` is its own
system id (1) or 0 (broadcast); one addressed to another system is
ignored without an ACK. `PREFLIGHT_STORAGE` save and the bootloader reboot
check armed again right before the reset (about 50 ms after the ACK): if
the vehicle was armed in between, nothing is reset and a second ACK says
DENIED.

| Command | Meaning |
|---|---|
| `COMPONENT_ARM_DISARM` (400) | param1 1 arm, 0 disarm (SITL and board). On the board param1 must be exactly 1.0 or 0.0; any other value is DENIED and changes nothing. ACCEPTED means "handed to the core": the core's answer follows as STATUSTEXT (`arm refused: ...`, `mode ... -> ...`) and in the heartbeat. Disarm from the ground station does not depend on the RC link. **In the air** (armed and not landed) a disarm is refused by the core (`NotLanded`, `refused: in the air (force: param2 21196)`), as PX4 and ArduPilot do; **param2 21196 forces it** (param1 0, exact value): the core takes it as a confirmed emergency stop, accepted always. COMMAND_ACK for a disarm: SITL answers with the core's verdict (DENIED on `NotLanded`); the board waits 20 ms after handing an unforced disarm of an armed vehicle to the core and answers DENIED if it is still armed. Arming is refused, among others, on a platform fault (`arm refused: firmware CRC mismatch: reflash`, `... params reset to defaults: check, Save`) |
| `DO_SET_MODE` (176) | param2 = `custom_mode`. Board: an exact integer 1..7 (Manual, Stabilize, AltHold, PositionHold, Mission, ReturnToLaunch, Land); anything else (0, 8, 0.5, NaN) is DENIED and changes nothing. Mode 0 never disarms; disarm is `COMPONENT_ARM_DISARM`. Land is handed to the core, which refuses it (`mode not for this vehicle`): there is no Land mode yet. SITL takes any `custom_mode` 0..8 (0 asks for a disarm and gets the disarm checks) |
| `DO_MOTOR_TEST` (209) | param1 output (1-based, board order), param2 0 (percent), param3 throttle %, param4 seconds (at most 3); param3 0 stops. One output while disarmed, see Drivers (board) |
| `NAV_RETURN_TO_LAUNCH` (20), `NAV_LAND` (21), `MISSION_START` (300) | SITL only (UNSUPPORTED on the board). `NAV_LAND` becomes `Command::Land`, which the core refuses; `NAV_TAKEOFF` (22) exists only as a mission item |
| `USER_1` (31010) | param1 1..5: **bench** beep on every ESC (DShot beep command); refused while armed (board) |
| `PREFLIGHT_CALIBRATION` (241) | param5 exactly 1: six-side accelerometer calibration (`Command::CalibrateAccel`), see Estimator; progress and end follow as STATUSTEXT ("accel cal 3/6: nose up done [x-x--x]", flags in the order level, upside down, nose up, nose down, left, right; "accel calibration done: Save to keep it" / "accel calibration failed: nothing changed"). param1 exactly 1: gyro calibration (`Command::CalibrateGyro`), see Estimator; ACCEPTED means started, the result follows as STATUSTEXT "gyro calibration done" or "gyro calibration failed: vehicle moved"; refused while armed ("refused: disarm first"); any other param1 is UNSUPPORTED on the board |
| `PREFLIGHT_STORAGE` (245) | param1 1: save parameters across a reset; refused while armed, FAILED when the table does not fit the store (board) |
| `PREFLIGHT_REBOOT_SHUTDOWN` (246) | param1 3: reboot into the USB bootloader (board) |
| `PREFLIGHT_REBOOT_SHUTDOWN` (246) | param1 99: **bench test** - stall the control loop so the watchdog resets the board (not a MAVLink value; the vehicle cannot arm) |

## Board STATUSTEXT

Besides the notices, one status line goes out per second, rotating over
14 slots (`mavlink_link` in `crates/firmware/src/main.rs`): 0 boot result
and reset cause; 1 loop timing (last, max, overruns, IMU errors); 2
barometer with the IMU temperature; 3 parameter storage outcome; 4
firmware CRC; 5 on-board estimator bench; 6 worst step with and without
baro; 7 motor outputs and DShot frames sent; 8 RC link counters (bytes,
good and bad frames, pings, answers); 9 the receiver's name, version and
first four channels; 10 VTX state; 11 flight log; 12 serial port
assignment; 13 VTX power levels. A notice takes the slot of that second.
With the bench profile on, the bench warning (WARNING severity) replaces
slots 1, 3 and 5, so loop timing, storage outcome and estimator bench are
not shown while it is on.

How a command travels through these messages: [Life of a ground-station command](../architecture/ground-command.md).
