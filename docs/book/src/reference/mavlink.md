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
| `ATTITUDE` | out | out, 25 Hz |
| `SERVO_OUTPUT_RAW` | - | out, ~8 Hz: what the first eight outputs get, us (1000 stop/idle .. 2000 full), after the output map, the bench limit and the motor test |
| `RC_CHANNELS` | - | out, ~8 Hz: 16 CRSF channels while frames arrive, `chancount` 0 otherwise, link quality in `rssi` (0..254) |
| `STATUSTEXT` | out (events) | out, rotating status (see below) |
| `COMMAND_LONG` / `COMMAND_ACK` | in / out | in / out |
| `SET_MODE` | in | - |
| `MANUAL_CONTROL` | in (joystick to RC) | - |
| `PARAM_REQUEST_LIST`, `PARAM_REQUEST_READ`, `PARAM_SET` / `PARAM_VALUE` | in / out | in / out |
| Mission protocol (`MISSION_COUNT`, `..._REQUEST_INT`, `..._ITEM_INT`, `..._ACK`, `..._CLEAR_ALL`, `..._REQUEST_LIST`) | in / out | - |

The board adds read-only `SER1_ALLOW` .. `SER6_ALLOW` after the core's
parameters (ADR-0014): which protocols each UART can carry (bit 1 MAVLink 2,
2 CRSF, 3 SBUS, 4 UBX, 5 SmartAudio, 6 Tramp); setting them is answered with the value and changes
nothing.

Parameter mapping: integers and booleans travel as `INT32` (the value
C-cast in the float), floats as `REAL32`; an unknown name gets no answer;
`PARAM_SET` is answered with the value **in effect** after the core
applied or refused it.

## Commands (`COMMAND_LONG`)

| Command | Meaning |
|---|---|
| `COMPONENT_ARM_DISARM` (400) | param1 1 arm, 0 disarm (SITL and board). On the board ACCEPTED means "handed to the core": the core's answer follows as STATUSTEXT (`arm refused: ...`, `mode ... -> ...`) and in the heartbeat. Disarm from the ground station does not depend on the RC link |
| `DO_SET_MODE` (176) | param2 = `custom_mode` 2..6 (SITL and board; 0 disarms on the board) |
| `DO_MOTOR_TEST` (209) | param1 output (1-based, board order), param2 0 (percent), param3 throttle %, param4 seconds (at most 3); param3 0 stops. One output while disarmed, see Drivers (board) |
| `NAV_TAKEOFF` (22), `NAV_LAND` (21), `MISSION_START` (300) | SITL |
| `USER_1` (31010) | param1 1..5: **bench** beep on every ESC (DShot beep command); refused while armed (board) |
| `PREFLIGHT_STORAGE` (245) | param1 1: save parameters across a reset; refused while armed, FAILED when the table does not fit the store (board) |
| `PREFLIGHT_REBOOT_SHUTDOWN` (246) | param1 3: reboot into the USB bootloader (board) |
| `PREFLIGHT_REBOOT_SHUTDOWN` (246) | param1 99: **bench test** - stall the control loop so the watchdog resets the board (not a MAVLink value; the vehicle cannot arm) |

## Board STATUSTEXT

Rotates once per second: boot result and reset cause; loop timing
(last, max, overruns, IMU errors); barometer with the IMU temperature;
parameter storage outcome; firmware CRC; on-board estimator bench; worst
step with and without baro; motor outputs and DShot frames sent; RC link
counters (bytes, good and bad frames, pings, answers) and the receiver's
name, version and first four channels; VTX SmartAudio version, frequency
and power. With the bench profile on, every other
message is the bench warning (WARNING severity).
