# MAVLink contract

Oxipilot speaks MAVLink 2 (`oxi-mavlink`, `no_std`, no
allocation). It is the contract with ground stations; OxiDeck, the
project's ground station, lives in its own repository (ADR-0011).

## Flight modes (`HEARTBEAT.custom_mode`)

The value is `FlightMode::code` (`core-types`, the enum's discriminant),
the one table the board, the SITL and the `RC_MODEn` values share;
`oxi_mavlink::custom_mode` names the same numbers, and a SITL test holds
them equal.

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
| 9 | Hold (PX4's AUTO_LOITER; ADR-0057 NP4) |
| 10 | Takeoff (PX4's AUTO_TAKEOFF; ADR-0057 NP4) |

New modes take new numbers; a number in use never changes (ADR-0057
section 6). A ground station that does not know 9 or 10 shows the
number.

## Messages by side

`SYS_STATUS` carries the battery (`oxi_mavlink::SysStatus::battery`,
ADR-0023): `voltage_battery` in mV (65535 without a reading),
`current_battery` in 10 mA (-1 not measured), `battery_remaining` -1 (not
estimated: a voltage under load is no charge estimate). The board and
the SITL send the same pre-arm report (B7a, below): the bits are built
by one function, `oxi_report::sys_status`, from the facts each side
gathers.

### Board `SYS_STATUS` sensor bits (B7a)

`sys_status` in `crates/firmware/src/telemetry.rs` gathers the facts,
`oxi_report::sys_status` sets the bits. A bit is **present and
enabled** only when the board image has that sensor (no image: none of
the sensor bits), **healthy** as its task reports it; absent bits are 0
in all three masks. The pre-arm bit is what a ground station's pre-flight
card can turn green on.

**SITL (`sim-runner`):** the same bits from the simulation: a sensor is
present once it sampled and healthy while it samples (since the last
report); RC once sticks came, healthy while they come; logging with a
`--log` file, unhealthy after a write error; `AHRS` and `PREARM_CHECK`
exactly as on the board (`Autopilot::arm_refusal`, asked once a second);
`load` 0 (not measured). The boot line `Oxipilot ready, reset: <cause>`
goes out at the first heartbeat and every 20 s (the board's rotation
period; the cause is the core's `Config::reset_cause`, `WATCHDOG` after a
virtual watchdog restart), and `prearm: <reason>` every 2 s, on the odd
seconds, while disarmed and refused.

| Bit (value) | Present when | Healthy when |
|---|---|---|
| `3D_GYRO` (0x1), `3D_ACCEL` (0x2) | the image has an IMU (not `no board image`, not `board image has no imu sensor`) | the IMU was set up at boot and no IMU read error came since the last `SYS_STATUS` |
| `3D_MAG` (0x4) | the image has a compass | the compass task runs (found and answering) |
| `ABSOLUTE_PRESSURE` (0x8) | the image has a barometer | the baro task runs |
| `GPS` (0x20) | a port has the GPS role | a 3D (or better) solution came within 2 s |
| `RC_RECEIVER` (0x10000) | a port has the receiver role, or ground-station sticks (`MANUAL_CONTROL`) arrived on a board without one | frames within 500 ms |
| `AHRS` (0x200000) | always | the attitude estimate is valid (`supports_attitude_control`, the core's `attitude_ok`) |
| `LOGGING` (0x1000000) | `LOG_MODE` is not 0 and the board has a log destination this firmware writes (`LOG_DEST`, ADR-0028) | the log writer runs (a download pause and a USB stream without a host included) |
| `BATTERY` (0x2000000) | there is a pack voltage reading | the core's battery monitor is not under `BAT_WARN_V` per cell (the arming rule) |
| `PREARM_CHECK` (0x10000000) | always | armed (the MAVLink definition), or disarmed and an arm request would be accepted now; not healthy while the answer is unknown or older than 1 s |

`load` is the 1 s average step load in per mille (0 before the first
window closed).

**How the pre-arm answer is made.** The control interrupt calls the
core's `Autopilot::arm_refusal(t)`, which is the arm check itself
(`arm_reject_reason`, the function `Command::Arm` and the arm switch
run; no second copy of the rules), at most every 100 ms and only on a
step that so far took less than half the worst step seen, so it never
makes a worst step. It stores the answer and its time in two atomics; the
telemetry task reads them. The same step takes the battery monitor's
warning flag for the battery bit.

**`prearm: <reason>`** (severity NOTICE, 5): every 2 s while disarmed
and the latest answer is a refusal, between the rotation's lines (its
own tick, so the rotation keeps its period); none when an arm would be
accepted or the answer is unknown. `<reason>` is the text of `arm
refused: <reason>` (the same table, `oxi_report::reason_text`, shared
with the SITL), for example
`prearm: no RC`, `prearm: throttle not low`, `prearm: estimator not
ready`, `prearm: compliance (Remote ID/fence)`, `prearm: kill switch is
on`, `prearm: unexpected reset, reboot`, `prearm: battery low
(BAT_WARN_V)`, `prearm: board setup fault (boot message)`, `prearm: no
ESC rpm reply (MOT_BIDIR 1)`.

| Message | SITL link (`sim-runner`) | Board firmware |
|---|---|---|
| `HEARTBEAT` | out; in: a ground station's (`MAV_TYPE` 6, GCS) goes to the core as `Inputs::gcs_heartbeat` | out, 1 Hz; armed flag and `custom_mode` from the core; ACTIVE while armed, CRITICAL on a boot or firmware CRC failure and in SafetyOverride. In, on USB or the radio: a ground station's (`MAV_TYPE` 6, GCS; any other type is ignored) goes to the core as `Inputs::gcs_heartbeat`, the supervising link with `RC_NEED` 0 (see [Commanded flight](#commanded-flight-without-rc-rc_need-0)) |
| `ATTITUDE` | out, 50 Hz | out, ~25 Hz (one per telemetry tick, ~40 ms) |
| `GLOBAL_POSITION_INT` | out, 10 Hz | - |
| `LOCAL_POSITION_NED` | out, 5 Hz, as the board | out, 5 Hz on USB and on the radio, only while the height estimate is valid (`initialized` and `vertical_valid`; nothing is sent otherwise): `z` the height above the ground reference, negated (down, m; `Outputs::height_m`: the reference follows the estimate while disarmed, so a vehicle standing on the ground reads zero however far the barometer drifts, and stays where it was at arming), `vz` the estimator's climb rate; `x`, `y` only with a valid horizontal position and `vx`, `vy` only with a valid horizontal velocity, NaN otherwise (a board without GNSS sends NaN there). 40 bytes a frame (`oxi_report::local_position`) |
| `SERVO_OUTPUT_RAW` | - | out, ~8 Hz: what the sixteen outputs get (9..16 in the extension fields), us (1000 stop/idle .. 2000 full), after the output map, the bench limit and the motor test |
| `ESC_STATUS` (#291) | - | out, 5 Hz on USB while bidirectional DShot replies run (`MOT_BIDIR` 1, ADR-0025; code only, not run on a board): `rpm` of outputs 1..4, motor rpm from the ESCs' eRPM and `MOT_POLES` (0 for an output silent for 1 s), `index` 0, voltage and current 0 (not measured). The common.xml message QGroundControl shows; not sent otherwise |
| `GPS_RAW_INT` | - | out, 5 Hz while a port has the GPS role: the receiver's own solution (not the estimate). `fix_type` 1 no fix .. 6 RTK fixed (1 with zeros while nothing came for 2 s), `lat`/`lon` 1e-7 deg, `alt` above mean sea level and `alt_ellipsoid`, mm; `eph` carries the position DOP of `NAV-PVT` (there is no HDOP in it), `epv` 65535; `vel` ground speed cm/s, `cog` course cdeg (65535 under 0.5 m/s); `satellites_visible` the satellites used; `h_acc`, `v_acc` mm and `vel_acc` mm/s from the receiver; `time_usec` UTC when the receiver has resolved it, else since boot. Not sent without a GPS port |
| `ADSB_VEHICLE` (#246) | - | in, on a port with the traffic role only (`SERn_FUNC` 6; UART7 on the Cube by default), MAVLink 1 or 2; out, each report once, re-framed with the vehicle's ids, 5 Hz on USB (up to 16 a pass) and 1 Hz on the radio (up to 2), simulated targets dropped. See [ADS-B traffic](#ads-b-traffic) |
| `RC_CHANNELS` | - | out, ~8 Hz: 16 CRSF channels while frames arrive, `chancount` 0 otherwise, link quality in `rssi` (0..254) |
| `SYS_STATUS` | out, 1 Hz: the core's filtered pack voltage and the simulated current, the sensor, `AHRS` and `PREARM_CHECK` bits (B7a) | out, 1 Hz: the ADC task's latest pack voltage (B1; on the GEPRC 2026-11-18 a 6S pack read 22.26 V against 22.65 V on a meter), current -1 (not read), the sensor, `AHRS` and `PREARM_CHECK` bits and the load (B7a; seen on the GEPRC and in OxiDeck's pre-flight card, 2026-11-18); its own frame slot, so the `GPS_RAW_INT` of the same tick goes out too (five a second) |
| `STATUSTEXT` | out: the boot line and `prearm: <reason>` (B7a), `arm refused: <reason>` / `refused: <reason>` for a refused command, the thrust hop's, the tilt cut-off's and the position lines below as the board words them (`oxi_report::event_text`); no other notices, no rotation | out: notices at once (arm refused, command refused, mode change, calibration progress and result, learned hover thrust `hover thrust 0.612 learned: saving, reboot in 8 s`; thrust hop start and end (see `USER_3` below); CRITICAL `TILT CUT-OFF: 87 deg, motors stopped` (the tilt cut-off, [Failsafe](../subsystems/modes-and-failsafe.md#failsafe)); battery `battery 4S, 16.42 V` (INFO), `battery low: 13.95 V` (WARNING), `BATTERY CRITICAL: 13.10 V` (CRITICAL); WARNING `no position: horizontal fence and Return off` at an arm without a horizontal position and `home set in the air, not the take-off point` when one arrives in the air (ADR-0035 amendment, [Compliance](../subsystems/compliance.md#without-a-position)); `arm refused: no position (ARM_POS_REQ 0)` with the strict parameter; CRITICAL `fence: still going out, landing`, `fence: still going out, landing level`, `Return: no way home, landing`, `Return: cannot climb, landing` (D7c, [Failsafe](../subsystems/modes-and-failsafe.md#failsafe)); `crates/firmware/src/notices.rs`) and a rotating status (see below) |
| `COMMAND_LONG` / `COMMAND_ACK` | in / out | in / out |
| `AUTOPILOT_VERSION` (#148) | - | out, once on `REQUEST_MESSAGE` param1 148 or `REQUEST_AUTOPILOT_CAPABILITIES` (520): `flight_sw_version` the firmware crate's Cargo version in the standard encoding `major << 24 \| minor << 16 \| patch << 8 \| type` (type 0, development, until releases are marked; 0.1.0 is `0x00010000`), `flight_custom_version` the 8 ASCII characters of the build's git commit (`git rev-parse --short=8`, `unknown` zero-padded without git), `capabilities` `MAVLINK2 \| PARAM_FLOAT \| MISSION_INT \| MISSION_FENCE \| MISSION_RALLY \| PARAM_ENCODE_C_CAST` (8192 + 2 + 4 + 16384 + 32768 + 4096 = 61446: the three plans over the mission protocol, ADR-0057 NP1; no `COMMAND_INT` bit), `uid` the MCU's 96-bit unique id folded to 64 bits (bytes 0..7 little-endian, bytes 8..11 XORed into the top half), `uid2` the full 12 bytes zero-padded; the other fields 0 (`crates/firmware/src/version.rs`) |
| `SET_MODE` | in, as `DO_SET_MODE` (one handler, `CommandLong::from_set_mode`), answered with its `COMMAND_ACK` | in, on USB or the radio: taken as the `DO_SET_MODE` it means (param1 `base_mode`, param2 `custom_mode`) through the same handler and rules, answered with a `COMMAND_ACK` for `DO_SET_MODE` (176), as PX4 does |
| `MANUAL_CONTROL` | in (joystick to RC) | in, on USB or the radio tunnel, only on a board that runs no receiver port: the same AETR mapping (`ManualControl::sticks`) published as the RC input; frames that stop for `RC_TIMEOUT_T` run the RC-loss chain (ADR-0024 D2) |
| `PARAM_REQUEST_LIST`, `PARAM_REQUEST_READ`, `PARAM_SET` / `PARAM_VALUE` | in / out | in / out |
| Mission protocol (`MISSION_COUNT`, `..._REQUEST_INT`, `..._ITEM_INT`, `..._ACK`, `..._CLEAR_ALL`, `..._REQUEST_LIST`) for the mission, the fence and the rally points (`MAV_MISSION_TYPE` 0, 1, 2) | in / out, kept with `--plans FILE` | in / out, on USB and the radio, kept on the Cube's FRAM; see [Plans](#plans-mission-fence-rally) |
| `MISSION_CURRENT` | out, on every item change | - |
| `LOGGING_DATA` (#266) | - | out, on USB only, while the USB stream is the log destination (`LOG_DEST`, ADR-0028) and a host reads: the `.oxl` log frames, header first at every start, 249 bytes a message, `sequence` counting messages, `first_message_offset` the first frame start (255: none), target 0/0; as fast as the log comes (normal mode about 14 KB/s at 1 kHz on the wire), a partly filled message after at most 20 ms. Oxipilot's own `.oxl`, not ULog. See [Log and replay](../subsystems/log-and-replay.md#the-usb-stream) |
| `LOG_REQUEST_LIST` / `LOG_ENTRY` | - | in / out: one entry per flight on the flash, ids `0..num_logs` oldest first, the last one this boot; `time_utc` 0; no logs: one entry with `num_logs` 0 |
| `LOG_REQUEST_DATA` / `LOG_DATA` | - | in / out: 90-byte pieces from `ofs` up to `ofs + count` (clipped to the size); `count` 0 at or past the end; a new request replaces the one being sent |
| `LOG_REQUEST_END` | - | in: ends the session, logging resumes |
| `LOG_ERASE` | - | not supported (skipped by the parser) |

## ADS-B traffic

Stage 2 of the ADS-B research (`docs/research/adsb-2026-11-26.md`; owner,
2026-11-27: following the traffic our own receiver hears is enough for
now). A receiver on a serial port with the traffic role sends
`ADSB_VEHICLE`; the firmware (`crates/firmware/src/adsb.rs`, an I/O task,
never the control step) parses it with `oxi_mavlink::TrafficParser`,
keeps the receiver's presence (`oxi_mavlink::Receiver`) and publishes each
report on the `traffic` topic (a ring of 16). Every ground station link
subscribes when a host connects and sends what came since. The vehicle
makes no decision on traffic: no warning, no action, no arming check.

| | PX4 | Oxipilot |
|---|---|---|
| Port | a MAVLink instance; on the Cube Orange and Orange+, UART7 at 57600 in mode `minimal` when no console is built in | the traffic role (`SERn_FUNC` 6, board-file `traffic`); the Cube board files give UART7 that role, 57600 |
| Direction | a full MAVLink link: the receiver also gets PX4's minimal stream | receive only: the receiver needs nothing from the vehicle, and the bytes stay off a 57600 link |
| Versions | MAVLink 1 and 2 | MAVLink 1 and 2 on the traffic port (`TrafficParser`); the ground station links stay MAVLink 2 (`Parser`, without the traffic code) |
| Forwarding | `ADSB_VEHICLE` stream, 5 Hz (1 Hz in its low-bandwidth set), every queued report while the link has room, simulated dropped; queue of 16 | the same: 5 Hz on USB, 1 Hz on the radio, at most 16 / 2 a pass, simulated dropped, ring of 16 |
| Presence | a `MAV_TYPE_ADSB` heartbeat; reports from that receiver's component also count; silent after 3 s: "Traffic avoidance system lost" (critical), "... regained" (info); absent in its health report, warned only with `COM_TRAFF_AVOID` on (default 0) | the same rule and time, shown only in the rotation line below, and only once anything came on the port; no STATUSTEXT on loss or return, nothing to the core or the log (DL315, DL319) |
| Report identity | a report refreshes presence when its system id is the vehicle's own and its component the receiver's | when its system and component ids are the receiver heartbeat's: the port carries only the receiver |
| Decisions | detect and avoid, `COM_TRAFF_AVOID` | none, for now (stages 3 to 5 of the research); whatever comes later stays off without a receiver (DL315) |
| Boards without a receiver | the code is in every build | not built: only a board file with a `traffic` port sets `cfg(oxi_traffic)` (DL321), so the F405 carries none of it |

The rotation has one more line once anything came on the port:
`adsb7 1248B ok47 fwd0 sim0 unk47 crc0 FD/10003 hb`: bytes received,
frames read, reports passed on, simulated dropped, frames of a message
the parser does not know (a receiver's own status messages; skipped
whole, harmless), frames whose CRC failed, the last of those two (start
byte `FE` MAVLink 1 or `FD` MAVLink 2 / message id, `c` for a CRC
failure), then `hb` once the receiver's heartbeat came, `no hb` with
bytes but no heartbeat, `silent` after 3 s without the receiver. A port that never received a byte adds nothing.

On the Cube's standard carrier (bench, 2026-11-27) the receiver sends
MAVLink 1 at 57600: its heartbeat (`MAV_TYPE_ADSB`) and, about once a
second, a message with id 203 that no published MAVLink dialect defines
(checked: every dialect of the `mavlink` 0.19.1 crate, and the current
`mavlink/mavlink` repository's `uAvionix.xml`, ids 10001 to 10008). PX4
does not define it either, so its parser drops it; ours skips it whole
and counts it in `unk`, a diagnostic only (DL318). `sim` counts
reports flagged `ADSB_FLAGS_SIMULATED` (a receiver's test target),
which are dropped and never forwarded, as in PX4. Forwarding end to end
needs a real aircraft in range: PX4's only traffic injector
(`NAVIGATOR_ADSB_FAKE_TRAFFIC`, a build option for its avoidance tests)
flags what it makes as simulated, so its own stream does not forward it
either, and none is built here. The ports
line names the port `traffic` (`ports 2:mav- 4:ubx 7:traffic`).

## Neural-network companion (`OXI_NN_SNAPSHOT`, `OXI_NN_RESULT`)

Oxipilot's own dialect (ADR-0054 stage NNc, `crates/mavlink/src/nn.rs`):
a companion computer (a PC on the bench, a Pi or a Jetson on the
vehicle) receives the step's observation vector and sends a network's
result back. Only an NN-capable image (the Cube Orange and the GEPRC
F405 today) and the SITL (`sim-runner --mavlink`) know them; on the
board both links (USB and the radio tunnel) carry them. The ids are
outside `common.xml`, `ardupilotmega.xml` and the dialects it includes
(uAvionix, icarous, loweheiser, cubepilot, csAirLink): a ground station
that does not know them skips them.

Framing is ordinary MAVLink 2 (start byte `0xFD`, unsigned, trailing
zero bytes of the payload cut, the receiver pads them back), little
endian. The CRC is CRC-16/MCRF4XX over the frame from the length byte to
the end of the payload, then over the `CRC_EXTRA` byte. The `CRC_EXTRA`
values are computed from the field lists below with the specification's
algorithm (`oxi_mavlink::crc_extra`, tested against the constants).

**`OXI_NN_SNAPSHOT`**, id **54600** (`0x00D548`), `CRC_EXTRA` **153**,
payload 255 bytes, vehicle to companion. Sent at `NN_TX_HZ` (0 by
default: none) while `NN_ENABLE` is 1, each step's vector at most once.

| Offset | Field | Type | Meaning |
|---|---|---|---|
| 0 | `t_us` | `uint64_t` | the step's time, µs since boot |
| 8 | `seq` | `uint32_t` | the step counter (wrapping); a result names it back |
| 12 | `flags` | `uint32_t` | bit 0 armed, 1 landed, 2 failsafe, 3 loop overloaded; bit 8 + g: signal group g valid; bits 24..31 the flight mode's code |
| 16 | `x` | `float[59]` | the first `len` signals, raw SI units, in the schema's order (the guide's table); unknown: NaN |
| 252 | `schema` | `uint16_t` | the signal table's version (1) |
| 254 | `len` | `uint8_t` | signals used in `x` (37 in schema 1) |

**`OXI_NN_RESULT`**, id **54601** (`0x00D549`), `CRC_EXTRA` **235**,
payload 43 bytes, companion to vehicle. The board publishes it as result
instance 1; the step takes it for a port whose `NN_<PORT>_SRC` is 1.

| Offset | Field | Type | Meaning |
|---|---|---|---|
| 0 | `seq` | `uint32_t` | the `seq` of the snapshot it was computed from |
| 4 | `model_hash` | `uint32_t` | the model's hash; the port compares its low 24 bits with `NN_<PORT>_HASH` |
| 8 | `y` | `float[8]` | the outputs, SI units, in the port's order |
| 40 | `port` | `uint8_t` | 0 monitor, 1 rate feedforward, 2 rate set-point residual, 3 acceleration residual, 4 hover thrust |
| 41 | `len` | `uint8_t` | outputs used in `y`: the port's own length (monitor 1, rate ports 3, acceleration 3, hover 1) |
| 42 | `ood` | `uint8_t` | inputs outside the model's training range (0: none) |

The `CRC_EXTRA` field lists, in this order (type, name, array length):
`OXI_NN_SNAPSHOT`: `uint64_t t_us`, `uint32_t seq`, `uint32_t flags`,
`float x[59]`, `uint16_t schema`, `uint8_t len`; `OXI_NN_RESULT`:
`uint32_t seq`, `uint32_t model_hash`, `float y[8]`, `uint8_t port`,
`uint8_t len`, `uint8_t ood`. A client in the Python standard library is
in the guide [Connect a neural network](../guides/add-neural-network.md).

## Hardware in the loop (`HIL_SENSOR`, `HIL_GPS`, `HIL_ACTUATOR_CONTROLS`)

The `common.xml` messages PX4's HITL simulators speak (ADR-0055, stage
HL1, `crates/mavlink/src/hil.rs`). The types are always compiled; the
parser validates their frames only with the crate feature `hil`, which
no image turns on yet, so today every image drops a HIL frame as an
unknown message. From HL4 every image has it, and the parameter
`SYS_HITL` (planned, read at boot) decides whether a frame is taken:
with 0 (the default) every HIL frame is dropped; with 1 the simulator's
sensors replace the board's, the real outputs stay off and the board
sends its commands back; the heartbeat's `base_mode` then carries
`MAV_MODE_FLAG_HIL_ENABLED` (32, `mode_flag::HIL_ENABLED`).

| Message | Id | `CRC_EXTRA` | Payload | Direction |
|---|---|---|---|---|
| `HIL_ACTUATOR_CONTROLS` | 93 | 47 | 81 | vehicle to simulator, every control step; `time_usec` the step's board time, `controls[16]` the mixer's outputs (-1..1, motors 0..1), `mode` the `MAV_MODE_FLAG` bits (armed: 128), `flags` 0 (no lock-step) |
| `HIL_SENSOR` | 107 | 108 | 64 + extension `id` | simulator to vehicle; body frame (FRD): specific force m/s², rate rad/s, field gauss, pressure hPa, temperature °C; `fields_updated` says which are new (bits 0..2 accel, 3..5 gyro, 6..8 mag, 9 absolute pressure, 10 differential, 11 pressure altitude, 12 temperature, 31 reset); `time_usec` is the board time the sample belongs to |
| `HIL_GPS` | 113 | 124 | 36 + extensions `id`, `yaw` | simulator to vehicle; `lat`/`lon` 1e-7 degree, `alt` mm above mean sea level, `vn`/`ve`/`vd` cm/s, `fix_type` 3 for 3D |

Wire order (the `CRC_EXTRA` field lists, extensions excluded):
`HIL_ACTUATOR_CONTROLS`: `uint64_t time_usec`, `uint64_t flags`,
`float controls[16]`, `uint8_t mode`; `HIL_SENSOR`: `uint64_t
time_usec`, `float` `xacc` `yacc` `zacc` `xgyro` `ygyro` `zgyro` `xmag`
`ymag` `zmag` `abs_pressure` `diff_pressure` `pressure_alt`
`temperature`, `uint32_t fields_updated`; `HIL_GPS`: `uint64_t
time_usec`, `int32_t` `lat` `lon` `alt`, `uint16_t` `eph` `epv` `vel`,
`int16_t` `vn` `ve` `vd`, `uint16_t cog`, `uint8_t` `fix_type`
`satellites_visible`. The tests lay a frame of each out by hand at these
offsets and compare it with the encoder's.

## Transports

The link loop (`mavlink_link`, firmware `link.rs`) is the same on every
transport; the transports are the MCU family's (`targets/stm32/transport.rs` on
the STM32, `targets/k3/transport.rs` on the K3, ADR-0059 Decision 7). A
transport gives the loop its bytes in and out, whether it is the radio
(the slower telemetry pace), and its receive counts for the diagnostic
line (`usbrx ...` on USB, `rpmsg ...` on RPMsg).

| Transport | Family | Framing |
|---|---|---|
| USB CDC | STM32 | a byte stream in 64-byte packets |
| Radio tunnel (syslink, CRTP) | STM32 (a board with a `syslink` port) | see below |
| RPMsg endpoint | K3 | one MAVLink frame per message, endpoint `oxi-mavlink` at address 14; on Linux `tools/k3-bridge` forwards it to UDP ([guide](../guides/k3-bridge.md)) |

The RPMsg line, every 15 s and after a receive event: `rpmsg a<addr>
p<peer> f<frames> c<cuts> d<queue drops> x<skipped> n<held> s<failed
sends>`. On the K3 the reboot commands (`PREFLIGHT_REBOOT_SHUTDOWN` 1, 3,
97, 98) are answered `MAV_RESULT_UNSUPPORTED`: Linux starts and stops the
core through remoteproc.

## Radio transport (MAVLink in CRTP)

A board with a `syslink` port (the Crazyflie, ADR-0024 D4) runs the same
MAVLink handling a second time on its co-processor's radio. The frames
travel as a plain MAVLink 2 byte stream on CRTP port 10, channel 0, cut
into pieces of at most 18 bytes, one CRTP packet each (one 20-byte BLE
write or notification), in order and with no header of their own; the
receiver concatenates the pieces and parses as from a serial line, so a
lost piece costs only the frames it touched. Pieces of up to 30 bytes
are accepted upward. The vehicle answers each received radio packet with
one piece or the CRTP null packet, so the ground side has to keep sending
(its heartbeat and sticks, or null packets) for telemetry to come down.

On the radio the vehicle sends `HEARTBEAT` 1 Hz, `ATTITUDE` at most about
8 Hz and only into spare capacity (while less than one piece waits in the
downlink queue, `syslink::backlog`),
`LOCAL_POSITION_NED` 5 Hz (while the height is valid), `SYS_STATUS` 1 Hz
and the STATUSTEXT rotation and notices; no `RC_CHANNELS`,
`SERVO_OUTPUT_RAW` or `GPS_RAW_INT`, and the log download is USB only.
Down, in bytes a second (12 bytes of framing a frame): heartbeat 21,
attitude 40 at about 8 Hz, about 320, height 40 x 5 = 200, `SYS_STATUS`
43, the rotation about 55 and `prearm:` about 15 while refused: about
655 B/s (455 before the height message), about 37 pieces of 18 bytes a
second, inside the 52 the ground side's
25 Hz sticks and 1 Hz heartbeat open (one piece per uplink packet, about
936 B/s). A frame the radio queue (512 bytes) has no room for within
60 ms is dropped whole. Commands, parameters and `MANUAL_CONTROL` work as
on USB.

Measured over Bluetooth LE from a Windows PC (Crazyflie 2.1+,
2026-11-19): the ground side gets about 26 packets a second up, so about
26 pieces down, 470 B/s, not the 52 planned. With attitude at a fixed
8 Hz the vehicle dropped about four frames a second and every stream ran
slow (heartbeat 0.8 Hz). Opening a second downlink slot per uplink packet
doubled what the vehicle sent but a fifth of the frames then went missing
between the co-processor and the PC, so one answer per packet stays. With
attitude as the filler: heartbeat 1.0 Hz, `SYS_STATUS` 1.0 Hz, height
5.1 Hz, the status rotation 1.0 Hz, all 93 parameters in about 110 s, no
frame dropped by the vehicle after the first seconds, attitude about 2 Hz.
More attitude needs a faster link from the ground side (a shorter
Bluetooth connection interval), not more sending.

## Log download

Disarmed only: while armed a `LOG_REQUEST_LIST` is answered with a
WARNING STATUSTEXT `log download: not while armed`, data requests are
ignored, and arming ends a session. A session starts with the first list
or data request; until it ends (`LOG_REQUEST_END`, arming, USB link
lost, 60 s idle) ids and sizes stay fixed and nothing is logged (the
current flight is frozen). The format of a log and the rules:
[Input-complete log](../subsystems/log-and-replay.md#download-over-mavlink).

The board adds read-only `SER1_ALLOW` .. `SER6_ALLOW` after the core's
parameters (ADR-0014): which protocols each UART can carry (bit 1 MAVLink 2,
2 CRSF, 3 SBUS, 4 UBX, 5 SmartAudio, 6 Tramp); setting them is answered with the value and changes
nothing.

Parameter mapping: integers and booleans travel as `INT32` (the value
C-cast in the float), floats as `REAL32`; an unknown name gets no answer;
`PARAM_SET` is answered with the value **in effect** after the core
applied or refused it.

## Plans: mission, fence, rally

ADR-0057 NP1; the code is `oxi_report::plans`, the same on the board
and in the SITL ([Missions](../subsystems/missions.md)). One transfer at
a time, sequence 0 the first item (no home item, as PX4).

| Message | What the vehicle does |
|---|---|
| `MISSION_COUNT` (type 0, 1, 2) | more items than the plan's capacity: `MISSION_ACK` `NO_SPACE` (4); 0: a clear; else `MISSION_REQUEST_INT` seq 0. A new count replaces an upload in progress; while a mission waits for the core's answer: `DENIED` (14) |
| `MISSION_ITEM_INT` | the item asked for: checked at once (an unsupported command `UNSUPPORTED` (3), frame `UNSUPPORTED_FRAME` (2), value `INVALID` (5) ends the upload), then the next request; another sequence: the one asked for again; from another sender or of another type: ignored. An item not received in 1 s is asked again, five times, then `OPERATION_CANCELLED` (15) |
| (last item) | fence and rally: in force, `ACCEPTED`; mission: handed to the core (`Inputs::mission`, so the log has it), `ACCEPTED` when it takes it, `DENIED` while a mission is being flown. The plan in force changes only then: a partial or refused upload leaves it as it was |
| `MISSION_REQUEST_LIST` | `MISSION_COUNT` of that plan |
| `MISSION_REQUEST_INT` | the item (a mission item is read from the core's copy); one past the end: `INVALID_SEQUENCE` (13) |
| `MISSION_CLEAR_ALL` | empties that plan only (type 255: all three); the mission's clear goes through the core like an upload |
| another `MAV_MISSION_TYPE` | `UNSUPPORTED` |

Items each plan takes, as the mission's today:

| Plan | Commands | Frames |
|---|---|---|
| mission (0) | `NAV_WAYPOINT` (16: param1 hold, s; param2 acceptance radius, m), `NAV_TAKEOFF` (22), `NAV_LAND` (21), `NAV_RETURN_TO_LAUNCH` (20) | above home (`GLOBAL_RELATIVE_ALT`, `..._INT`) for waypoint and take-off |
| fence (1) | `NAV_FENCE_POLYGON_VERTEX_INCLUSION` / `_EXCLUSION` (5001, 5002: param1 the polygon's vertex count, 3 or more), `NAV_FENCE_CIRCLE_INCLUSION` / `_EXCLUSION` (5003, 5004: param1 the radius, m), `NAV_FENCE_RETURN_POINT` (5000) | any global frame; the return point above home |
| rally (2) | `NAV_RALLY_POINT` (5100) | above home |

Capacity: the MCU table's `[plans]` (F405 256 mission items, 64 fence
items, 16 rally points; H7 1000, 128, 32), lowered to what the medium
keeps where the plans are kept (the Cube's FRAM: 458 mission items), so
an accepted plan is always kept. Downloaded items come back in
`GLOBAL_RELATIVE_ALT_INT` (fence vertices and circles in `GLOBAL_INT`).
The fence plan is enforced beside the cylinder (NP6, [Compliance](../subsystems/compliance.md#the-fence-plan-adr-0057-np6)):
a fence whose polygons are not whole (a polygon's vertex count that the
items after it do not match) is refused with `INVALID` and the fence in
force stays. The rally points are stored and served only: Return still
goes home (NP5).

## Commands (`COMMAND_LONG`, `COMMAND_INT`)

`COMMAND_INT` (#75) is taken as the `COMMAND_LONG` it means (board and
SITL, one handler, `CommandInt::to_long`), its integer point kept for
`DO_REPOSITION`. The board answers only a `COMMAND_LONG` whose `target_system` is its own
system id (1) or 0 (broadcast); one addressed to another system is
ignored without an ACK. `PREFLIGHT_STORAGE` save, the plain reboot and the bootloader reboot
check armed again right before the reset (about 50 ms after the ACK): if
the vehicle was armed in between, nothing is reset and a second ACK says
DENIED.

| Command | Meaning |
|---|---|
| `COMPONENT_ARM_DISARM` (400) | param1 1 arm, 0 disarm (SITL and board). On the board param1 must be exactly 1.0 or 0.0; any other value is DENIED and changes nothing. The board's COMMAND_ACK is the core's answer: it waits 20 ms after handing the command over and says ACCEPTED if the vehicle is now armed (arm) or disarmed (disarm), else DENIED; the reason follows as STATUSTEXT (`arm refused: ...`, `refused: ...`) and the state in the heartbeat. Disarm from the ground station does not depend on the RC link. **In the air** (armed and not landed) a disarm is refused by the core (`NotLanded`, `refused: in the air (force: param2 21196)`), as PX4 and ArduPilot do; **param2 21196 forces it** (param1 0, exact value): the core takes it as a confirmed emergency stop, accepted always. SITL answers with the core's verdict for the step (DENIED on `NotLanded`). Arming is refused, among others, on a platform fault (`arm refused: firmware CRC mismatch: reflash`, `... params reset to defaults: check, Save`) |
| `DO_SET_MODE` (176) | param2 = `custom_mode`. Board and SITL, one decoder (`FlightMode::from_set_mode`): an exact integer 1..7, 9 or 10 (Manual, Stabilize, AltHold, PositionHold, Mission, ReturnToLaunch, Land, Hold, Takeoff); anything else (0, 8, 11, a negative value, 0.5, NaN) is DENIED and changes nothing. Hold and Takeoff need a position and home as Return does (`refused: no position, height or heading`); Takeoff's ACK is ACCEPTED also when the vehicle is already in Hold 20 ms later (a take-off already at its height). Mode 0 never disarms; disarm is `COMPONENT_ARM_DISARM`. The ACK says ACCEPTED when the heartbeat shows the mode 20 ms later (already in it counts), else DENIED with a `refused: <reason>` STATUSTEXT. 7 is Land, "land here, now": refused while disarmed (`refused: not armed`), without a height estimate, or while a geofence action is in force; see [Modes](../subsystems/modes-and-failsafe.md#modes). SITL answers the core's verdict in the same step |
| `DO_MOTOR_TEST` (209) | param1 output (1-based, board order), param2 0 (percent), param3 throttle %, param4 seconds (at most 3); param3 0 stops. One output while disarmed, see Drivers (board) |
| `REQUEST_MESSAGE` (512) | Board: param1 397 or 148. Param1 397 (`COMPONENT_METADATA`) only: ACCEPTED, then `COMPONENT_METADATA` with `uri` `general.json` and `file_crc` the CRC-32 of the general metadata file written at build for the image's board (ADR-0048 AO1, ADR-0043 6.2). The file is not served from the vehicle: the ground station finds it by CRC beside the firmware (boardlint `--image-dir`, `target/flash/metadata/` of the Cube's bench command). param1 148: ACCEPTED, then `AUTOPILOT_VERSION` (above). Any other message id is UNSUPPORTED. See [Outputs](../subsystems/outputs.md#ground-station-metadata) |
| `REQUEST_AUTOPILOT_CAPABILITIES` (520) | Board: ACCEPTED, then `AUTOPILOT_VERSION`, as `REQUEST_MESSAGE` param1 148 |
| `NAV_LAND` (21) | `Command::Land`, the same Land as `DO_SET_MODE` 7 (board and SITL); the position parameters are ignored, it lands where it is |
| `NAV_TAKEOFF` (22) | `Command::Takeoff`: param7 the height above the ground the vehicle stands on, m (as PX4 ground stations send a relative take-off); params 1..6 ignored (with a position the climb is in place, where the vehicle stands: the Takeoff mode's, then Hold; without one AltHold's, no position used, DL-new-takeoffpos). A param7 of NaN (no height given) climbs to `TKO_ALT_MAX` in the core (PX4's `MIS_TAKEOFF_ALT`, DL70); the SITL bridge passes it through, the board still DENIES it before the core with every other param7 that is not a positive number (board STATUSTEXT `refused: take-off height (param7) must be > 0`; firmware change open). A zero, negative or infinite height the core refuses. Otherwise the core's verdict (board: 20 ms later, ACCEPTED when the vehicle is in AltHold, Takeoff or Hold and the core refused nothing meanwhile; SITL: the same step): armed, landed, Stabilize or AltHold, height estimate; refusals as `refused: <reason>`. The height is clamped to `TKO_ALT_MAX` (2 m by default). See [Modes](../subsystems/modes-and-failsafe.md#commanded-take-off). Also a mission item (SITL) |
| `NAV_RETURN_TO_LAUNCH` (20), `MISSION_START` (300) | SITL only (UNSUPPORTED on the board) |
| `DO_REPOSITION` (192) | "Go here" (ADR-0057 NP4), board and SITL, one decoder (`oxi_mavlink::guided`). Best as `COMMAND_INT`: `x`/`y` the point, 1e-7 degree (`INT32_MAX`: keep the horizontal point), `z` the height in `frame` (`GLOBAL`/`GLOBAL_INT` above mean sea level, `GLOBAL_RELATIVE_ALT`/`_INT` above home; NaN: keep the height; any other frame UNSUPPORTED). As `COMMAND_LONG`: param5/6 the point in degrees (an `f32` carries about 0.5 m; NaN keeps it), param7 above mean sea level (PX4's reading). param1 the ground speed, m/s (not positive: the vehicle's, at most 3 m/s today); param2 the flags (the vehicle enters Hold whether `CHANGE_MODE` is set or not); param4 the heading, degrees (NaN: kept). A point off the globe is DENIED before the core (`refused: reposition point or frame`). The core flies to the point and holds it in Hold: armed (`refused: not armed`), in the air (`refused: on the ground: take off first`), a position and home, and the point inside the fence's radius and under its ceiling, each less the buffer (`refused: compliance (Remote ID/fence)`, PX4 refuses a reposition outside its geofence); not while the fence's action is in force. ACK: board 20 ms later, ACCEPTED in Hold with nothing refused; SITL the same step |
| `DO_CHANGE_ALTITUDE` (186) | param1 the height, param2 its frame (0 `GLOBAL` above mean sea level, 3 `GLOBAL_RELATIVE_ALT` above home; another frame UNSUPPORTED, a height that is not a number DENIED, `refused: altitude not a number, frame not 0/3`). The core holds the same horizontal point (Hold's, or where the vehicle is) at that height, in Hold, with `DO_REPOSITION`'s conditions |
| `LOGGING_START` (2510) | Board, USB only: start the log stream over (queue cleared, header first, ADR-0028); param1 (ULog in the definition) is not looked at, the stream is `.oxl`. ACCEPTED when the USB stream is this boot's log destination and `LOG_MODE` is not 0, else DENIED; DENIED on the radio. The stream also starts by itself at every new USB link session |
| `LOGGING_STOP` (2511) | Board, USB only: hold the log stream (nothing is queued, nothing counts as dropped) until a `LOGGING_START` or a new link session; the control loop's log feed runs on. Same ACK rules as `LOGGING_START` |
| `USER_1` (31010) | param1 1..5: **bench** beep on every ESC (DShot beep command); refused while armed (board) |
| `USER_2` (31011) | param1 exactly 0: **identify the ESCs** over their motor wires, read-only (board, ADR-0018). ACCEPTED when the session starts; DENIED with a WARNING STATUSTEXT `ESC identify refused: <armed / too soon after boot / motor test or beep running / parameter save pending / already running / no motor outputs>`; any other param1 is DENIED. The session lasts about 3 s (at most 6 s); it sends `ESC identify: started, arming blocked`, then one STATUSTEXT per output as it is identified (`ESC1 Bluejay 0.19 L206 EFM8BB51 B_X_30`, `ESC1 BLHeli_S 16.7 L33 EFM8BB21 A_H_30`, `ESC1 AM32 2.18 L3 F051 <name>`, `ESC1 ARM, firmware unknown sig 1F06`; WARNING `ESC1 no answer`, `ESC1 bad answer`), then `ESC identify done: 4/4 answered, 3120 ms` (WARNING `ended early` when the USB link went quiet or the time limit hit). From the start until 5 s after it, arming is refused (`arm refused: ESC link in use, wait 5 s`), and the board answers DENIED to motor test, beep, Save, the plain and the bootloader reboot, the watchdog test, the USB replug test and a second identify |
| `USER_3` (31012) | **Thrust hop** (`Command::ThrustHop`, board and SITL; ADR-0024 6.7): param1 the ceiling, the level motor command `(0, 1]` it ramps to; param2 the ramp time, s; param3 the hold time, s; params 4..7 ignored. No height is used. A param1 that is not a number above zero, or a param2 / param3 that is not a number, is DENIED without reaching the core (STATUSTEXT `refused: thrust hop needs param1 > 0, ramp, hold`). Otherwise the core's verdict (board: 20 ms later, ACCEPTED when still armed and the core refused nothing meanwhile; SITL: the same step): armed, landed, Stabilize, attitude valid, no failsafe, no hop running, battery not critical; refusals as `refused: <reason>`. Clamped: ceiling to `MOT_IDLE` .. 1 (the bench cap under the bench profile), ramp 0.2..5 s, hold 0..10 s; the start says what is in effect: INFO `thrust hop: to 45%, ramp 1.5 s, hold 2.0 s`. The end: `thrust hop: hold done, ramping down` / `thrust hop: Land, ramping down` (INFO), WARNING `thrust hop: link lost, ramping down`, `... battery critical, ...`, `... attitude lost, ...`, `thrust hop ended: disarmed`, `thrust hop ended: another mode took over`; "ramping down" names the end, not how it comes down (HL1): a hop that left the ground lands through Land when a vertical estimate exists (the mode turns Land; it disarms on the ground), otherwise the vehicle disarms by itself when the ramp down reaches idle. During a hop `NAV_LAND` / `DO_SET_MODE` 7 is the early end: the mode stays Stabilize for a hop still on the ground or without a height and turns Land otherwise, the board's ACK is ACCEPTED when the vehicle is still armed and the core refused nothing (the board's Land answer outside a hop is unchanged: ACCEPTED in Land), and the `thrust hop: Land, ramping down` line follows, a second hop and `NAV_TAKEOFF` are refused (`already so`). See [Modes](../subsystems/modes-and-failsafe.md#thrust-hop) |
| `PREFLIGHT_CALIBRATION` (241) | param5 exactly 1: six-side accelerometer calibration (`Command::CalibrateAccel`), see Estimator; progress and end follow as STATUSTEXT ("accel cal 3/6: nose up done [x-x--x]", flags in the order level, upside down, nose up, nose down, left, right; "accel calibration done: Save to keep it" / "accel calibration failed: nothing changed"). param1 exactly 1: gyro calibration (`Command::CalibrateGyro`), see Estimator; ACCEPTED means started, the result follows as STATUSTEXT "gyro calibration done" or "gyro calibration failed: vehicle moved"; refused while armed ("refused: disarm first"); param2 exactly 1: compass calibration (`Command::CalibrateMag`), see [Compass calibration](#compass-calibration) (board and SITL); any other param1 is UNSUPPORTED on the board |
| `PREFLIGHT_STORAGE` (245) | param1 1: save parameters across a reset; refused while armed, FAILED when the table does not fit the store (board) |
| `PREFLIGHT_REBOOT_SHUTDOWN` (246) | param1 1 (exactly): reboot the autopilot (system reset, board; under OxiBoot after the request word `BOOT`, so OxiBoot does not wait on USB). The ACK (ACCEPTED) is sent first and the reset follows about 50 ms later; DENIED while armed and during an ESC link session, and a second ACK DENIED when the vehicle was armed or an ESC link session started in those 50 ms. Parameters changed with `PARAM_SET` and not saved (`PREFLIGHT_STORAGE`) are lost; the USB link drops and comes back after the boot |
| `PREFLIGHT_REBOOT_SHUTDOWN` (246) | param1 3: reboot into the board's bootloader (OxiBoot through the request word, ADR-0042; an interim bootloader by its stay value; the ROM loader on a board without a layout); param1 97 (ours, the explicit second command): the chip's ROM loader |
| `PREFLIGHT_REBOOT_SHUTDOWN` (246) | param1 99: **bench test** - stall the control loop so the watchdog resets the board (not a MAVLink value; the vehicle cannot arm) |
| `PREFLIGHT_REBOOT_SHUTDOWN` (246) | param1 98: **bench test** - leave the USB bus for two seconds and come back, as a pulled and re-plugged cable does while a battery powers the board (not a MAVLink value; DENIED while armed or during an ESC link session) |

## Commanded flight without RC (`RC_NEED` 0)

What a ground station sends to fly a vehicle with no RC transmitter
(ADR-0024 D2 option B; the Take off / Land buttons):

1. **Heartbeat**: `HEARTBEAT` with `type` 6 (`MAV_TYPE_GCS`) at 1 Hz (more
   often is fine), from the moment it connects until it closes. With
   `RC_NEED` 0 the vehicle refuses to arm while none came within 3 s
   (`arm refused: no ground station heartbeat`; `prearm:` says the same),
   and while armed 3 s without one is the link-loss failsafe: from a hover
   the hold for `FS_HOLD_T` (0 on a nano vehicle), then a landing in place
   (Return first on a vehicle with a position), a disarm on the ground.
2. **Arm**: `COMMAND_LONG` `COMPONENT_ARM_DISARM` (400), param1 1. ACK
   ACCEPTED: armed, in Stabilize, motors at idle. Without a take-off
   within `DISARM_IDLE_T` (2 s, PX4's `COM_DISARM_LAND`) the vehicle disarms itself.
3. **Take off**: `COMMAND_LONG` `NAV_TAKEOFF` (22), param7 the height, m
   (for example 0.3). ACK ACCEPTED: AltHold, climbing; the height is in
   `LOCAL_POSITION_NED.z` (negated) at 5 Hz. It holds there until the next
   command.
4. **Land**: `COMMAND_LONG` `NAV_LAND` (21) or `DO_SET_MODE` 7. ACK
   ACCEPTED: Land, the staged landing descent; on the ground the
   vehicle disarms by itself (heartbeat armed flag off, `custom_mode` 0).
5. **Stop**: `COMPONENT_ARM_DISARM` param1 0 disarms on the ground; in the
   air only with param2 21196 (the motors stop at once: the vehicle
   falls). Both always reach the core, with or without RC.

**Thrust hop instead of take-off** (no height in the loop, ADR-0024 6.7):
after the arm, `COMMAND_LONG` 31012 (param1 ceiling, param2 ramp s,
param3 hold s). The vehicle ramps, holds, comes down and disarms by
itself (HL1: in the air with a barometer through Land, the mode then
reads Land; on the ground or without a height a ramp down);
`NAV_LAND` ends it early the same way; a lost heartbeat ends it the same
way, with nothing to send; `COMPONENT_ARM_DISARM`
param1 0 param2 21196 stops the motors at once. A repeated hop is refused
(`already so`): repeat it only until the first ACK or the `thrust hop: to`
line.

Repeat a command until its `COMMAND_ACK` arrives (the radio may lose a
frame); a repeated take-off in the air is refused (`refused: already
so`), a repeated Land is acknowledged by the board (already in it counts;
the SITL bridge answers DENIED, `already so`). The
virtual sticks (`MANUAL_CONTROL`, D2 option A) still work with either
`RC_NEED`: they are an RC transmitter to the core.

## Compass calibration

The contract a ground station implements (OxiDeck's sensor page; the UI
is OxiDeck's):

1. **Start:** `COMMAND_LONG` `PREFLIGHT_CALIBRATION` (241), param2
   exactly 1, the other params 0 (param1 0 and param5 0: the gyro and
   accelerometer calibrations take precedence). `COMMAND_ACK` ACCEPTED
   means handed to the core; the core may still refuse it, then a
   STATUSTEXT WARNING `refused: disarm first` or `refused: already in that
   state` (one is running) follows at once and nothing starts.
2. **Turn the vehicle** through every attitude: level and spun round,
   on each side, nose up, nose down, upside down, spinning each time.
   Away from metal, motors off, the battery in if it is in for flight
   (its leads are part of the hard iron).
3. **Progress:** one STATUSTEXT INFO per octant of readings,
   `mag cal 3/8: keep turning [x-x---x-]`; the eight flags are the
   octants in bit order of the field's signs (x, y, z) around the
   readings' centre: `---`, `+--`, `-+-`, `++-`, `--+`, `+-+`, `-++`,
   `+++` (a `+` where the body axis points along the field). The last
   reads `mag cal 8/8: fitting [xxxxxxxx]`.
4. **End,** one STATUSTEXT:
   - INFO `mag calibration done: 487 mG, Save to keep it`: `MAG_OFF_X/Y/Z`
     and `MAG_SCALE_X/Y/Z` now hold the result, in effect at once; the
     ground station reads them back with `PARAM_REQUEST_READ` to show
     them, and **Save** (`PREFLIGHT_STORAGE` param1 1) keeps them;
   - WARNING `mag calibration failed: not turned enough` (120 s without
     all eight octants), `... readings inconsistent` (no ellipsoid, or
     more than 6 % rms off it), `... out of range` (field outside
     0.15..0.85 G, offset over 1.5 G or scale outside 0.8..1.25), or
     `mag calibration cancelled: armed`. Nothing changed; start again.
5. There is no cancel command: arming cancels; otherwise the run ends by
   itself within 120 s.

The texts are the contract (the board has no `MAG_CAL_PROGRESS` /
`MAG_CAL_REPORT`, ArduPilot's dialect messages). The events and the
result are in the flight log (`Event::MagCalProgress`,
`Event::MagCalibration`, the parameter changes).

## OSD settings (component 157)

ADR-0027 has the full contract. The OSD layout is a parameter table of
its own, reached with the ordinary parameter messages addressed to
`target_system` 1, `target_component` **157** (`MAV_COMP_ID_OSD`):

| Message | Direction | Use |
|---|---|---|
| `PARAM_REQUEST_LIST` (#21) | in, to 157 | all 18 values, `PARAM_VALUE` from component 157 |
| `PARAM_REQUEST_READ` (#20) | in, to 157 | one, by index or name |
| `PARAM_SET` (#23) | in, to 157 | applied at the next frame; answered with the value in effect (a refused value comes back unchanged) |
| `PARAM_VALUE` (#22) | out, from 157 | INT32, the integer C-cast into the float |

A broadcast (`target_component` 0) is answered by the autopilot alone.
Component 157 sends no heartbeat. Names: `OSD_VIDEO` (0 camera, 1 PAL,
2 NTSC), `OSD_FONT` (0 ASCII, 1 Betaflight symbols), then one packed
value per element, `OSD_NAME_POS`, `OSD_BATV_POS`, `OSD_CELLV_POS`,
`OSD_MODE_POS`, `OSD_ARM_POS`, `OSD_WARN_POS`, `OSD_TIME_POS`,
`OSD_ALT_POS`, `OSD_VSPD_POS`, `OSD_THR_POS`, `OSD_LINK_POS`,
`OSD_GPS_POS`, `OSD_HDG_POS`, `OSD_AHI_POS`, `OSD_CROSS_POS` (value =
shown * 1024 + row * 32 + column; column 0..29, row 0..15), and the
read-only `OSD_STATUS` (index 17). Save is the autopilot's
`MAV_CMD_PREFLIGHT_STORAGE` param1 1; it keeps both tables.

## Board STATUSTEXT

**The version line.** On every connection (the USB host opens the port,
the radio link comes up) the board sends at once, before the rotation,
one INFO line that says which firmware runs on which board, and the same
line again when the first ground-station heartbeat of that connection
arrives: `Oxipilot 0.1.0 (b8447676) geprc-f405-hd`. The version is the
firmware crate's Cargo version, the parenthesis the build's git commit
(`-dirty` when tracked files had changes, `unknown` without git;
`crates/firmware/build.rs`), the last word the `uid` of the board image
in flash (`[board] uid` of the board file; `no board image` without one).
At most 48 characters. It starts with `Oxipilot `, the prefix the
ground station also reads as the boot line.

Besides the notices, one status line goes out per second, rotating over
20 slots (21 while a syslink port runs: slot 20 `sysl rx R dr D/U up
NB Mf hb H`: radio packets in, frames dropped down/up, MAVLink bytes and
whole frames taken from the uplink, ground-station heartbeats counted;
before 2026-11-19 `syslink rx R tx T bad B fl F rssi -55 dr D/U`, radio packets in and out, syslink
checksum errors, sends held back by flow control, the radio's RSSI in dBm
(0: none fresh, BLE reports none), tunnel frames dropped down / pieces
dropped up; one more while `MOT_BIDIR` is 1, after the syslink slot if
there is one: `rpm 8571 8600 - 8540 err 0% skip 0 cut 0`, motor rpm of
outputs 1..4 (`-`: silent for 1 s), the share of rejected ESC replies
since the last line, frames not captured and captures cut short, or a
WARNING `bdshot: no ESC replies (ESC without bidir DShot?)`, `bdshot:
board has no reply capture, plain DShot`, `bdshot: capture setup failed,
plain DShot`, `bdshot: outputs are not DShot`; ADR-0025; and one more on
a board with an OSD record, after those: `osd pal auto cam frames N re R
spi Mus`, [Analog OSD](../subsystems/osd.md)) (`mavlink_link` in `crates/firmware/src/link.rs`): 0 boot result
and reset cause (every boot line ends with the reset cause: `Oxipilot
ready, reset: <cause>`, or a boot problem such as `board image has no
crystal; reset: pin`, `imu did not answer (WHO_AM_I); reset: power-on`;
the causes are `power-on`, `pin`, `software`, `WATCHDOG`, `BROWNOUT`,
`unknown`, from the MCU's reset flags); 1 loop timing (last, max, overruns, IMU errors); 2
barometer with the IMU temperature; 3 parameter storage outcome; 4
firmware CRC; 5 on-board estimator bench; 6 worst step with and without
baro, and notices lost from the queue; 7 motor outputs, DShot frames sent and the edge spread (largest spread of edge lateness in a frame, CPU cycles) and `ua`, the USB packets cancelled because the host did not take them; 8 RC link counters (bytes,
good and bad frames, pings, answers); 9 the receiver's name, version and
first four channels; 10 VTX state; 11 flight log (`log flash f<N> <K>KB drop <D> hi <H> feed <F>us`, `log flash f<N> PAUSED: download, drop <D>` while a download session runs, `log usb <B>B/s drop <C>+<S> wr <W>us feed <F>us` for the USB stream, every other time a WARNING about a refused `LOG_DEST` or a lowered `LOG_MODE` when one stands, which is also sent once at the start of every link session; [Log and replay](../subsystems/log-and-replay.md#destinations-where-the-board-logs-adr-0028)); 12 serial port
assignment; 13 VTX power levels; 14 the slowest step taken apart
(`worst 553 @49s i42 a439 l10 m47 b`: total us and seconds since boot,
then the us in the IMU read, `Autopilot::step`, the log feed and the motor
frames; the letters say what that step carried: `b` barometer sample, `r`
RC frame, `c` command, `p` parameter change, `a` armed, `e` events raised,
`t` parameter table published); 15 ESC identification: `esc id: not run
(cmd 31011) tick 0cy` before the first session, then in turn the summary
`esc id 3120ms ans 4/4 step 512us tick 88cy fe 0` (last session's
duration, ESCs answered of those asked, worst control step while the
session held the pins, worst one-wire tick in CPU cycles, framing
errors) and each output's result line; 16 the 1 s average step load
(`load 1s avg 20% max 23%, arm limit 80%`: the last full window, the
highest window since boot, the arming threshold; `load 1s avg -, arm
limit 80%` before the first window closed); 17 the yaw-rate oscillation,
a bench diagnostic (`yaw osc 41 Hz 12 dps, max 44 Hz 15 dps`: over the
last full second of control steps the number of sign changes of the
estimator's yaw rate, halved, with a hysteresis of about 1 deg/s, and the
peak yaw rate in whole deg/s; then the second with the highest frequency
since boot); 18 GNSS (`gps6 115200 m10 10Hz 3d sat 14 hacc 1.2 bad 0`:
port, baud, receiver generation, navigation rate, fix, satellites used,
horizontal accuracy in metres, frames dropped for a bad checksum or
length; while it looks: `gps usart6: searching, 38400 baud, nmea 0 bad 0`,
and `gps: no port with the GPS role`); 19 compass (`mag qmc5883l i2c1
0x0d rot 0 484 mG err 0`: chip, bus, address, rotation code in use, field
strength after the rotation and before calibration, bus errors; `mag
i2c1: no compass answers, probe N err E` while it probes; `mag: not in
board image`). A limit cycle of the rate loop shows here as a frequency,
which the 8 Hz motor telemetry (`SERVO_OUTPUT_RAW`) aliases into a
steady-looking difference between the motors; at rest it reads `0 Hz 0
dps` (gyro noise is about 0.05 deg/s, under the hysteresis). A notice
takes the slot of that second; the `prearm:` line has its own tick and
takes none. The firmware's `SYS_STATUS` `load` field carries the same
1 s average as slot 16, in per mille.

On USB four receive lines (bench 2026-11-21) have their own tick too
(second tick 18), every 15 s and right after a receive event (an empty
packet, a read error, an endpoint re-arm, a cut half frame), one a
second: `usbrx p<P> b<B> z<Z> d<D> o<O> w<W> a<A> k<K> R<R>` (packets the
driver delivered, their bytes, empty packets, reads refused as
`Disabled`, as `BufferOverflow`, waits for the link to take the bytes; IN
packets cancelled after the write timeout, cancels whose endpoint stayed
enabled, re-attaches; a re-attach also counts as a receive event);
`usbrx r<N>/<F>/<I> g<G> f<FR> x<X> n<NP> c<C>` (OUT endpoint re-arms
because it NAKed, because it was disabled after a full-size packet,
because it was disabled for 200 ms; the longest gap between two looks at
the endpoint, ms; frames handled, bytes the parser skipped, bytes it
holds now, half frames cut after 500 ms); `usbR` and `usbL`, each
`c<DOEPCTL> s<DOEPTSIZ> i<DOEPINT> g<GINTSTS> q<GRXSTSR>` in hex: the
CDC OUT endpoint's registers at the last re-arm (before it) and now
(GRXSTSR is read without popping the FIFO).
With the bench profile on, the bench warning (WARNING severity) goes out
every other second and the rotation advances every two seconds, so every
slot is still sent (a 40 s cycle).

Notices (arm refusals, refused commands, mode changes, calibration
progress) are queued in the control interrupt, 8 deep, and sent one per
telemetry tick in the order they happened. ESC identification notices
have their own queue (12 deep, filled by the session task) and go out
when the core's queue is empty.

How a command travels through these messages: [Life of a ground-station command](../architecture/ground-command.md).
