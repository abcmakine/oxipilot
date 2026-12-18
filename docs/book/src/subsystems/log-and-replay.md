# Input-complete log and replay

Crates: `oxi-log` (schema, encoder, storage and download), tools
`replay`, `logdec`, `logget`. ADR-0006, ADR-0013, ADR-0028.

![Flight log and replay loop: on the board, off the board, on the
host](../diagrams/log-replay.svg)

The loop in three bands. On the board the control interrupt only copies
each step's inputs and outputs (`log::Feed::step`); the `log_encoder` task
and the `log_writer` in thread mode turn them into log frames and write
them to the SPI flash (`LOG_DEST` 1, the GEPRC) or stream them over USB
(`LOG_DEST` 2, every board). A flash log comes off the board while
disarmed through the standard MAVLink log protocol (`logget --last` or
`--id`); a USB stream is saved by `logget --stream`, or taken out of an
OxiDeck `.tlog` with `logget --tlog`; SITL writes the same `.oxl` with
`sim-runner --log`. On the host `logdec` decodes any of them into CSV,
summaries and flight analyses, and `replay` rebuilds the core from the
header's `Config` and re-runs every logged step: for a replay-mode log
from the flash or a SITL log the outputs match bit for bit, so a fix in
the core can be checked against the very flight that showed the problem.

*Text version:* control interrupt (Feed::step copy) -> log_encoder ->
log_writer -> SPI flash or USB stream. Flash -> MAVLink LOG_* -> logget
--last/--id -> .oxl. USB -> logget --stream (or --tlog) -> .oxl. SITL ->
sim-runner --log -> .oxl. .oxl -> logdec (CSV, --summary,
--gyro-spectrum, --steps, --vibration, --oscillation, --motors) and ->
replay (Autopilot::new from the header, step per logged input, compare
outputs; --tol 0 in the jsbsim gate).

The log records **inputs**, not just outputs: the header carries the
whole `Config` (loop rate, RNG seed, vehicle, compliance configuration
including the bench profile, start-up parameters, reset cause, board
motor outputs, platform fault), then each
step's time and `Inputs`, optionally its `Outputs` for comparison. Since
the core is pure, `replay` rebuilds the same core and re-runs every step;
the JSBSim gate requires the replay to be identical with a tolerance of
zero.

| Frame | Content |
|---|---|
| `HEADER` (0) | Magic, schema version, `Config` without the parameter table: the table's entry count and CRC-32 |
| `PARAMS` (5) | Part of the header's parameter table, right after it: `first` (index of its first entry), `n` (at most 23), `n` x (name, value) (schema 33) |
| `STEP` (1) | Time and `Inputs` of one `step()` |
| `OUTPUTS` (2) | That step's `Outputs` (may be thinned) |
| `NOTE` (4) | Logger note: inputs off (and how many input frames were dropped), frames lost |
| `BLOCK` (3) | Consecutive steps in one frame, lossless (ADR-0013): one sync/length/CRC, times as deltas, a bit mask instead of empty-list lengths; the following `OUTPUTS` belongs to its last step |

Blocks halve the input data (76.5 -> 39 B per step in SITL); with
outputs every 50th step (`sim-runner --log-out-every 50`) a flight costs
~44 KB/s, about 6 minutes on a 16 MB flash, and still replays exactly.

**Schema version** (`oxi_log::SCHEMA_VERSION`, now **33**). It changes with any
field added to the header, to `Inputs` or to `Outputs`, or a new wire tag
(an event, a reject reason, a command, a flight mode, a frame;
`crates/log/src/wire/`). A log of a different version is refused, never
misread. A tag is never reused.

**Schema 33, the parameter table in its own frames** (DL414). Up to
schema 32 the `HEADER` frame carried the whole parameter table, 21 B a
parameter, and the largest frame the firmware passes through its log
ring and the USB stream (`MAX_FIRMWARE_FRAME`, the frame buffers on its
stack and in the log tasks' futures) grew with every parameter: 2048,
3072 (ADR-0030), 4096 (the plane's FW5 parameters; 4096 and then 5120
with the network door, ADR-0054).
Since 33 the `HEADER` frame carries the table's entry count and the
CRC-32 of its entries, and the entries follow it at once in `PARAMS`
frames of at most 23 entries (496 B, `oxi_log::header`). A parameter
more adds bytes to the last `PARAMS` frame or one frame more, never a
larger frame: `MAX_FIRMWARE_FRAME` is the `OUTPUTS` record's 512 B
(640 with the network door). A header is whole only when its count and
CRC match the `PARAMS` frames that follow it, in order; a lost or
foreign one leaves the log without a header, as a damaged `HEADER`
frame did. Readers take the frames through `oxi_log::HeaderReader` (or
`read_header`, which leaves the frames at the first step). Schema 31
(and 32 in a build with the door) still read: their table is inline in
the `HEADER` frame where the count stands now (a real schema-31 log,
`crates/log/tests/data/schema31.oxl`, is decoded by a test). The other
records are unchanged. With the door the version is 34 (33 with the
tail), and such a build reads 34, 33, 32 and 31. The arm refusals of
`NN_STRICT` 1, `NnModelMismatch` 29, `NnBudget` 30 and `NnNoSource` 31
(ADR-0054 section 19), came without a new schema: only an image with the
door writes them, and a reader that does not know them refuses only a
record that carries one.

**Plane logs.** A plane's header names the plane vehicle (tag 1 of the
vehicle, ADR-0052), which a build without the `plane` feature of
`core-vehicle` refuses, and with it every record after the header. So
`logdec` and `replay` are built with that feature (DL-new): they read a
log of a multirotor and of a plane alike; the schema is unchanged.
`logdec`'s test `a_plane_log_header_decodes_for_every_airframe` writes the
header of each airframe and decodes it.

**Schema 32, the neural-network door** (ADR-0054 NNa), only in a build
with `oxi-log`'s `nn` feature (the host tools; no board image yet): a
`STEP` payload ends with `Inputs::nn_result` (port, len, seq,
model_hash, ood, eight `f32`) when the step had one, an `OUTPUTS` payload
with the five ports' status (state, events, blend, three `f32` of term,
age: 20 B each) when one is not off (`crates/log/src/nn_tail.rs`).
Without them a record is schema 31's, so such a build reads 31 and 32
(`oxi_log::reads_schema`); a build without the feature writes and reads
31, unchanged. A `BLOCK` record has no free mask bit for a result: a step
with one is refused by `BlockWriter::push` and goes in a `STEP` record
(the firmware's writer, NNb). `logdec` writes `nn_result.csv` and
`nn_ports.csv` when the log has them; `replay` feeds the result to the
step and compares the ports' status exactly.

History of the versions since 12: 12 added the
header's `platform_fault`, so a replay refuses the same arms the board
refused; 13 added `Inputs::motor_outputs_held`, the ESC link session's
arming block, at the end of a `STEP` record and as `BLOCK` mask bit 11
without a payload; 14 added `Inputs::system_overloaded`, the load rule's
arming block, the same way with mask bit 12; 15 added the event
`ThrustGainLearned`, wire tag 23; 16 added `Inputs::battery` at the end
of a `STEP` record and as `BLOCK` mask bit 13 with a list, the battery
events, tags 24..26, and the reason `BatteryLow`, 24; 17 the reason
`ArmSwitchHigh`, 25; 18 the compass calibration: the command
`CalibrateMag`, tag 11, and the events `MagCalProgress` and
`MagCalibration`, tags 27 and 28; 19 added `Outputs::rate_sp_rps`, the
rate loop's target, at the end of an `OUTPUTS` record (12 bytes), and in
`LOG_MODE` 1 the RC frames logged on a change, below; 20 added
`Inputs::esc_rpm`, the ESCs' motor speed replies (bidirectional DShot,
ADR-0025), at the end of a `STEP` record and as `BLOCK` mask bit 14 with
a list after the battery's, each sample the time, the output count and
that many `u16` eRPM periods in us (0: no reply), and the reason
`NoEscRpm`, 26; 21 added `Outputs::height_m`, the height above the
ground reference, at the end of an `OUTPUTS` record (4 bytes); 22 added
`Inputs::gcs_heartbeat`, a ground-station heartbeat in that step, at the
end of a `STEP` record and as `BLOCK` mask bit 15 without a payload (the
last free bit: the next input needs a wider mask), the events
`GroundStationLost` and `GroundStationRestored`, tags 29 and 30, and the
reason `NoGroundStation`, 27; the board's normal log mode keeps every
heartbeat step; 23 the thrust hop and the tilt cut-off (ADR-0024 6.7): the
command `ThrustHop`, tag 12 (ceiling, ramp, hold as `f32`), the events
`ThrustHopStarted` (the same three), `ThrustHopEnded` (the `HopEnd` code
as a byte: 0 completed, 1 Land, 2 link lost, 3 battery critical, 4
attitude lost, 5 disarmed, 6 another mode) and `TiltCutoff` (degrees as a
byte), tags 31..33; nothing in the header, `Inputs` or `Outputs`; 24 (ADR-0030) the parameter table of PX4's rate loop (`VEH_PROP_IN` and `INDI_YAW_G2` gone, `THR_GAIN` renamed `THR_HOVER`, seven added: an older log's header names parameters this table does not know) and the header's `board_positions` (the board file's motor positions, 8 bytes after `board_outputs`); the event `ThrustGainLearned` is `HoverThrustLearned` (tag 23, the same `f32`). The header frame may be 3072 B since then (`MAX_FIRMWARE_FRAME`; 4096 B since ADR-0052 FW5, 5120 B with the network door, as the plane's parameters joined the table; since schema 33 the table is in `PARAMS` frames and the limit is the `OUTPUTS` record's, above); 25 (HL1) `ImuSample::gyro_clipped`, the driver's "a gyro axis read its full scale", a byte after `temp_c` in every IMU sample of a `STEP` record (a `BLOCK` record's IMU items did not carry it: the board's normal mode lost it); 26 carries two changes made side by side, before any board or tool wrote it: (D7b, ADR-0035 amendment) the events `ArmedWithoutPosition` and `HomeSetInAir`, tags 34 and 35, the reason `NoPosition`, 28, and the parameter `ARM_POS_REQ` at the end of the table (an older log's header has one parameter fewer); and (HL2, ADR-0036) `ImuSample::accel_clipped`, the same for the accelerometer: in a `STEP` record's IMU sample a second byte after `gyro_clipped` (`... temp_c f32, gyro_clipped u8, accel_clipped u8`, each 0 or 1), and in a `BLOCK` record's IMU item one flags byte after `temp_c` (bit 0 `gyro_clipped`, bit 1 `accel_clipped`, the other bits zero, refused otherwise), so the board's normal-mode log now keeps both. 27 (D7c, ADR-0035 amendment D7c) adds two events and nothing else: `GeofenceEscalated { zone: u8, level: bool }`, tag 36 (two bytes after the tag), and `ReturnStalled { climbing: bool }`, tag 37 (one byte); a reader of 26 refuses a 27 log by its header, a reader of 27 decodes 26 records unchanged apart from the version check (OxiDeck reads 24 to 26 today: it needs 27 added and the two tags). 28 (ADR-0048 AO2) replaces the header's `board_positions` (8 bytes) by `board_functions` (16 `u16`, `Config::board_functions`: the board file's default function of each of the 16 outputs) and the table gains `OUT9_FUNC`..`OUT16_FUNC`. 29 (DL355, crash protection) adds four events, `RunawayTakeoff { axis: u8 }`, tag 38 (0 roll, 1 pitch, 2 yaw), `NoTakeoff`, tag 39, `Impact { jerk_gps: u16, disarmed: bool }`, tag 40 (three bytes after the tag), and `UpsideDown`, tag 41, and the table gains `CRASH_AIR` and `CRASH_GND`; nothing else changes (OxiDeck needs 29 added and the four tags).

## On a block storage (`oxi_log::store`)

The same policy for every medium that erases in blocks (SPI NOR, internal
flash; an SD backend fits), over the HAL's `Storage` (`Region::Log`):

- The region is a ring of erase units; each starts with a head (`OXLU`,
  flight number, sequence number, tail flag). Frames never cross a unit.
- Every boot is a new flight (highest number + 1), starting after the
  previous flight: the **oldest flights are erased first**, never the
  current one.
- When the flight has only `tail_units` units left, **inputs go off**: the
  remaining units become a ring of outputs and notes, so the start
  (replayable) and the end (a crash) of a long flight are both kept. Every
  tail unit starts with a `NOTE`.
- `flight_units` lists a flight's units in write order;
  `oxi_log::download` serves them (below).

### On the GEPRC F405

The `flash` device of the board image (a W25Q128 on SPI2, driver
`oxi_drivers::flash::w25q`, presented as `Storage` by `FlashStorage`).
The control loop feeds blocks into a 16 KB ring and never waits; the
writer (`crates/firmware/src/log.rs`, `run`) runs in thread mode, below
every other task. What is logged is `LOG_MODE` (next boot, ADR-0013
amendment):

| `LOG_MODE` | Inputs | Outputs | Replay |
|---|---|---|---|
| 0 off | - | - | - |
| 1 normal (default) | IMU from every 4th step (250 Hz), with it the ESC rpm replies when bidirectional DShot runs, RC 10 Hz and, armed, a frame that moved (below), baro and parameter changes whenever they arrive; copied out of the control interrupt (`RawStep`, 32-step queue) and encoded by the `encoder` task | 25 Hz, encoded by the writer task; and at once the outputs of any step that raised an event other than a saturation, so no event is missing | no: `replay` refuses it (`NotReplayable`) |
| 2 replay | every input of every step | 20 Hz, from the control interrupt; a block's last step, encoded one step after the block's CRC | yes |

Normal mode is PX4's default profile in spirit (IMU at its integrated
rate, the state at 10-50 Hz); replay mode is PX4's opt-in replay profile.
The parameter table, `LOG_MODE` included, is in the log header, so a
reader knows which kind it has. SITL (`sim-runner --log`) always writes
replay logs.

Measured with the vehicle armed (2026-11-15) when every step was encoded
in the control interrupt: the feed took up to ~460 us and the loop
overran; that is why normal is the default. In normal mode the feed is
now ~20 us (a copy), the log ~13 KB/s.

**Normal mode follows the arm state** (`oxi_log::pace`, ADR-0013
amendment), so a board idle on the desk does not wrap the flash over its
armed flights:

| Pace | When | Periodic records |
|---|---|---|
| full | armed, and 5 s after a disarm | the rates in the table above |
| thin | disarmed, for 5 minutes after boot or after that tail | IMU 10 Hz; baro, RC and outputs 1 Hz |
| stopped | disarmed for longer | none until the next arm |

Parameter changes, commands and the held/overloaded flags are logged at
any pace. Replay mode is not paced.

**RC on a change** (schema 19, `oxi_log::pace::rc_moved`, ADR-0013
amendment of 2026-11-18): at the full pace an RC frame is also logged at
once when any of its channels, sticks and switches alike, moved by more
than 10 us (`RC_CHANGE_US`) from the last logged frame, but not within
20 ms (`RC_CHANGE_GAP_MS`, in steps at the loop rate) of it; the 10 Hz
frame stays. The thin and stopped paces take no such frame. The whole
decision (paced frame or moved frame) is one function,
`oxi_log::pace::log_rc`, called by the firmware's `step_normal` and by
`logdec::thin`, so the rule the host tests run is the board's. So a stick
step's command time is in the log: a frame that moved is late only when
a logged frame came less than 20 ms before it. Cost, measured on the
firmware's rules mirrored on SITL logs (`logdec::thin`): the 26.9 s
steps flight logs the same 274 RC frames as before, all twelve step
frames now on the command (before: 40 ms late each); a stick that never
stops (a 0.5 Hz sweep, 50 Hz receiver) goes from 200 to 600 frames in
20 s, +1.23 KB/s. Replay logs already hold every frame the core saw, so
nothing changes there.

**Rate setpoint** (schema 19): every `OUTPUTS` record carries
`rate_sp_rps`, the body-rate target the rate loop ran on in that step
(the attitude loop's output, or the sticks in Manual; zero when no rate
loop ran), so target and measured rate (`state.gyro_rps`) sit side by
side. +12 bytes per record, measured: a 20 s `sim-runner` log (outputs
every step) 6235021 -> 6475021 bytes, +12.0 KB/s; the normal-mode copy
of the steps flight 477684 -> 485808 bytes (677 records), on the board
+0.30 KB/s armed at 25 Hz, +0.24 KB/s in replay mode at 20 Hz, 12 B/s
thin. The largest `OUTPUTS` record (full event queue of rejected
parameters) is 486 bytes, 286 without events: the firmware's outputs
buffer, 300 bytes until schema 18 (a full queue overflowed it and that
record was lost), is now `oxi_log::MAX_OUTPUTS_FRAME`, 512 bytes, and a
test keeps the largest record within it.

## Destinations: where the board logs (ADR-0028)

Where a board can write its log is a property of the board: its file
lists the destinations and their limits (`[log]`, see
[Board definition](board-image.md#log-destinations-log)), the image
carries them, and the parameter `LOG_DEST` (next boot) picks one:

| `LOG_DEST` | Destination | Needs on the board | Limit |
|---|---|---|---|
| 0 (default) | the board's own default (`log.default`) | - | - |
| 1 | `flash`: the SPI NOR log flash above | a `flash` sensor | `max_mode` (2 on the GEPRC) |
| 2 | `usb`: a live stream over the USB cable (below) | USB (every F405 board) | `max_mode` (2 on every board) |
| 3 | `internal`: a region of the MCU's flash, normal mode | address and size | reserved: boardlint refuses it, no firmware writes it yet |

A board file without `[log]` keeps its old behaviour: its flash, when it
has one, is its only destination. The boards today: GEPRC flash (default)
and USB; Crazyflie 2.1 and `example-f405` USB only.

**Refused visibly, never silently.** A `LOG_DEST` the board does not
offer (or this firmware cannot write) falls back to the board's default;
a `LOG_MODE` above the destination's `max_mode` is lowered to it. Both
are said in a WARNING STATUSTEXT at every connection (`log: LOG_DEST 1
not on this board, using usb`, `log: LOG_MODE 2 above the usb limit,
using 1`), and the log status line alternates with that warning. The log
header carries the mode in effect, so `replay` never takes a lowered log
for a replay log. The choice is one function, `oxi_board::logdest::choose`
(host-tested); the firmware only lists what it can write.

**Status line** (rotation slot 11): `log flash f3 120KB drop 0 hi 1046
feed 95us` (`off N` appended when the flight ran out of room for inputs),
`log usb 13312B/s drop 0+0 wr 850us feed 20us` (the stream's log bytes in
the last second; frames lost on the control side + frames the host did
not take in time; the longest write of one LOGGING_DATA into USB; the
log feed's longest time in a control step), `log usb: no host reading,
drop 0+0`, `log usb: stopped (LOGGING_STOP), ...`, `log: off (LOG_MODE
0)`, `log: none, the board offers no destination`.

### The USB stream

Every frame the flash writer would write, in the same order, header
first, so the bytes saved on the PC are an ordinary `.oxl` log that
`logdec` reads. A capture never starts at boot: the USB port appears
only after the board has booted, and frames queued before a host reads
are not kept (8 KB hold well under a second of a replay log). So a
`LOG_MODE` 2 capture carries every input from the moment it started,
but the core's state before that is missing and `replay` cannot
reproduce it exactly; exact replay stays with the flash.

- **Carried in the USB MAVLink link** as standard LOGGING_DATA (#266,
  249 data bytes, `oxi_mavlink::logging`): `sequence` counts messages,
  `first_message_offset` marks where the first frame starts. The ground
  station keeps working on the same port; LOGGING_DATA is in the common
  dialect, so OxiDeck records it in its `.tlog` too. Never on the radio.
- **Starts by itself.** Whenever it is the destination and a host reads
  the port. Every new link session (the host opened the port, after
  writes had timed out) and every `MAV_CMD_LOGGING_START` start it over:
  the queue is cleared and the header goes first (its `HEADER` and
  `PARAMS` frames, written again from a copy of the boot header, so no
  frame buffer the size of the table is kept), so a capture started
  late decodes. `MAV_CMD_LOGGING_STOP` holds it until the next start or
  reconnect. A restart in the middle of a frame skips a sequence number,
  so the receiver drops the cut frame instead of joining it to the next.
- **Out of the control interrupt.** The control step is the one of the
  flash destination (the hotpath gate holds on the same baseline). The
  writer (thread mode) puts whole frames into an 8 KB ring (`STREAM`,
  about 180 ms of a 1 kHz replay log); the USB link task packs and sends
  them for at most 15 ms after each turn's telemetry. With the stream as
  destination the link turns every 5 ms and sends the telemetry on its
  40 ms clock, so its rates stay; a partly filled message waits at most
  20 ms for more bytes.
- **Back-pressure drops whole frames.** A host that reads too slowly
  leaves frames in the ring; a frame that does not fit is dropped whole
  and counted (the `+S` of the status line), and a `NOTE` (dropped) goes
  into the stream when there is room again, as a full ring does on the
  flash. Nothing else waits. A host that does not read at all looks like
  no host (writes time out after 100 ms, the link session ends): nothing
  is queued or counted until a host reads again.
- **Byte budget** (test `the_stream_and_the_telemetry_fit_usb_full_speed_with_room_to_spare`):
  LOGGING_DATA costs 18 bytes per 249 (about 7 %). Normal mode about 7 /
  14 KB/s on the wire at 500 Hz / 1 kHz, replay about 24 / 48 KB/s, the
  telemetry under 4 KB/s: at most about 52 KB/s against the 170 KB/s USB
  CDC carried in a log download, so every board allows replay mode on
  USB.

Capture it (close the ground station first: a serial port has one user):

```sh
cargo run --release -p logget -- --port COM7 --stream --out target/hop.oxl        # until Enter
cargo run --release -p logget -- --port COM7 --stream --seconds 60 --status       # with every STATUSTEXT
cargo run --release -p logget -- --port COM7 --stream --seconds 15 --status --gcs --do 4:400:1 --do 5.5:31012:0.2,1,2   # bench: heartbeat, arm at 4 s, a thrust hop at 5.5 s
cargo run --release -p logget -- --tlog Documents/OxiDeck/logs/2026-11-19_10-00-00.tlog   # what OxiDeck recorded
cargo run --release -p logdec -- target/hop.oxl
```

`--stream` asks for a start (`MAV_CMD_LOGGING_START`), writes the frames
until Enter or `--seconds`, and prints every second the bytes, frames,
sequence gaps, the vehicle's drop notes and the ATTITUDE and HEARTBEAT
rates; at the end a summary (frames cut by gaps, frames skipped before
the first header, repeated headers dropped with the `PARAMS` frames
that follow them: the `HEADER` frame names the table's CRC, so an
identical one stands for an identical table). A vehicle that reboots
during a capture continues in `hop.2.oxl`. `--tlog` does the same with
the LOGGING_DATA in a ground station's `.tlog` (default output: the same
name with `.oxl`). Host tests: `tools/logget/src/stream/tests.rs` (clean,
lost messages, late start, repeated and new headers, a `.tlog`).

### Bench timing test (no motors, disarmed)

Whether the stream costs the control loop anything, with the vehicle on
the desk, disarmed, no battery needed for the measurement itself:

1. Parameters: `LOG_DEST` 2 (or 0 on the Crazyflie), `LOG_MODE` 1,
   `BENCH_PROFILE` 1; Save and reboot. The bench profile makes the
   stream's normal mode log at the **armed pace while disarmed** (IMU
   250 Hz, outputs 25 Hz), without arming; only with the USB stream as
   destination (the flash keeps its pacing).
2. Baseline, 120 s: `logget --port COMx --watch --seconds 120`. It stops
   the stream (the control loop's log feed keeps running) and prints the
   STATUSTEXT rotation and the telemetry rates. Note `loop us last/max`
   and overruns (slot 1), `worst N @Ts iA aB lC mD` (slot 14), `load 1s
   avg` (slot 16). The bench profile runs the rotation at half speed:
   each line comes every 40 s or so.
3. Stream, 120 s: `logget --port COMx --stream --seconds 120 --status
   --out target/bench.oxl`. The same lines plus `log usb ...`.
4. Worst case: `LOG_MODE` 2, reboot, step 3 again.

Pass when, in steps 3 and 4 against step 2:

| Reading | Pass |
|---|---|
| `log usb` B/s | normal at the armed pace about 13 KB/s at 1 kHz, 6.5 KB/s at 500 Hz (within 30 %); replay about 44 / 22 KB/s |
| `drop C+S` | `0+0` over the whole run (S > 0: the host or the link did not keep up; C > 0: the control side's queue overflowed) |
| `wr` | at most 5 ms (a 267-byte message is five USB packets; above 15 ms the telemetry would wait) |
| `loop us max`, `worst` total and its `l` segment, overruns | the same as the baseline within 20 us, 0 overruns (the stream is not in the control interrupt) |
| `load 1s avg` | the same as the baseline within 1 percentage point |
| logget's per-second line | attitude 24..26/s, heartbeat 1/s, gaps 0; the summary shows 0 frames cut and 0 vehicle drop notes |
| the capture | `logdec target/bench.oxl` reads it with 0 skipped bytes; in step 4 its header says `LOG_MODE` 2 |

A fail of `wr` or `S` alone with the others passing is the host side
(another program on the port, a slow PC); a change of `loop`, `worst` or
`load` is the firmware's and stops the stream's use for a flight.

## Download over MAVLink

The standard log protocol, so stock ground stations can fetch the logs
too: `LOG_REQUEST_LIST` / `LOG_ENTRY`, `LOG_REQUEST_DATA` / `LOG_DATA`
(90 bytes each), `LOG_REQUEST_END`
([MAVLink contract](../reference/mavlink.md#log-download)). The vehicle
side is `oxi_log::download` (host-tested), the firmware adds the USB
link and the task glue:

- **One log per flight (boot)**, oldest first: id `0..num_logs`, the last
  id is the running boot. A log is the bodies of the flight's units in
  write order without the 16-byte heads: log frames, erased bytes
  (`0xFF`) at each unit's end, cut after the last frame of the last unit.
  `logdec` reads exactly that.
- **Only while disarmed.** While armed a list request gets a WARNING
  `log download: not while armed` and no entries; data requests are
  ignored. Arming ends a running session at once (an arm is never
  refused because of a download: the pilot wins).
- **The current flight is frozen, not excluded.** While a session runs
  the writer appends nothing, so the catalog read at the session's start
  (ids, sizes, the current flight's end) stays true until it ends. Frames
  of that time wait in the ring and are then dropped, counted in a
  `NOTE` (dropped) when logging resumes: the log of the disarmed time on
  the bench has a hole, the flight before it is whole.
- **Never in the control loop.** The writer task (thread mode, the lowest
  priority) reads the flash for the replies between appends, through the
  same device and in the same context as its writes, so the SPI bus gets
  no second user (the log is off anyway when the flash shares the IMU's
  bus). The link task sends the replies for up to 35 ms of each 40 ms
  telemetry tick; the control interrupt, the arming checks and the load
  rule (measured in the control interrupt) do not see it.
- **The session ends** on `LOG_REQUEST_END`, on arming, when the USB link
  breaks (a write that times out after 100 ms, the same path that
  cancels stale IN transfers) and after 60 s with no request and nothing
  sent. Logging then resumes in the same flight.
- **`LOG_ERASE` is not supported.** Erasing all units under the running
  flight's writer (which holds its own position in the ring) is neither
  simple nor safe; the ring already erases the oldest flights first.
- The catalog holds 256 units (a 16 MB chip in 64 KB units; more units:
  the newest 256).

The firmware side has run on the GEPRC F405 over USB (2026-11-17: 15.5 MB
in 97 s, about 155 KB/s, no repeats; 2026-11-18: 3.0 MB in 17.7 s, none
dropped, read by `logdec`); QGroundControl's log page is not tried. The
protocol is tested end to end on the host against a simulated flash
([Testing](../contributing/testing.md#logs-decode-and-download)).

### `logget`

```sh
cargo run --release -p logget -- --port COM7 --list
cargo run --release -p logget -- --port COM7 --last --out target/b.oxl   # this boot
cargo run --release -p logget -- --port COM7 --id 3 --out target/f3.oxl
```

It asks for the whole log, keeps every chunk by its offset and asks
again for each run of chunks that did not arrive, until the log is
complete (`--timeout-ms`, default 500, per wait; `--retries`, default 20,
requests in a row without progress). It always ends the session. It
opens the port as a file like `msp-bench` (on Linux after
`stty raw -echo`) and relies on the board's telemetry to keep reads
short. Close the ground station first: a serial port has one user.

## What a reader skips: erased bytes and damage

`oxi_log::Frames` reads frames and counts the bytes between them in two
kinds (DL250):

- **Erased** (`Frames::erased`): a run of `0xFF` that starts where a
  frame ended. That is the end of a storage unit no frame fitted into: a
  flash log of more than one unit always has some. It is not damage.
- **Damaged** (`Frames::damaged`): every other byte that belongs to no
  valid frame (a cut record, a bad CRC, a bad page). Once a gap holds one
  such byte the rest of the gap is damage too, `0xFF` included: flash
  does not go back to erased in the middle of written bytes.

`replay` prints both and treats only the second as a fault; `logdec
--summary` prints them as `erased` and `corrupt` (and counts the unit
heads of a raw dump apart).

## `replay`

```sh
cargo run --release -p replay -- target/u.oxl [--tol X]
```

Exit code 0: every compared output is identical (within `--tol`). 1:
mismatches, or the log names parameters this build does not have. 2: the
log cannot be judged: unreadable, no header, another schema, `LOG_MODE`
1, damaged bytes, a record that does not decode, an output without its
step, nothing compared, or a log that is not every step of one boot.

**A log that is not every step** (DL251, DL252). The re-run stops, says
where and why (`result : incomplete: stopped after step N ...`), reads
the rest only to count its bytes, and exits 2, at:

- a `NOTE` of dropped frames: steps are missing. The note is written
  after the loss, so mismatches just before the stop may come from the
  loss and are not evidence against the core;
- a `NOTE` of inputs off: the flight ran out of room for inputs, only
  outputs follow (they are not counted as outputs without a step);
- a `NOTE` with a reason this build does not know;
- a second header: another boot in the same file, whose steps belong to
  a core built from that header. Cut the file at the header to replay it.

What was compared before the stop is still printed. Stepping on instead
would compare a flight that was not flown.

**Another schema** (DL253): the header's version is read first and a log
of a version this build does not read is refused by its number (`the
log is schema 26, which this build (schema 33) does not read`), exit 2.
A build reads its own schema and 31, which differs only in where the
header keeps its parameter table. An old log is replayed with the
build that wrote it; nothing is converted.

**What is compared** (DL254): every field of `Outputs` except
`step_duration` (the platform's measurement), `rate_sp_rps` included.
`compare` names every field of `Outputs`, `State`, `ActuatorSet` and
`Wrench`, so a new field does not build until it is compared or named as
left out. `NaN` on both sides is equal, and so is the same infinity.

## `logdec`

Reads every log: SITL replay logs, board logs in `LOG_MODE` 1 and 2 as
`logget` saves them, and raw dumps of the log region (unit heads and
erased bytes are counted, not taken for damage).

**Records are read only under a header of this build's schema** (DL253).
A header of another version, one that does not decode, or records that
stand before any header (a file cut at its start, the older flight at
the start of a raw dump) are counted as `refused` and never decoded:
nothing of them reaches a CSV file or an analysis. `--summary` prints the
log's own schema next to the one this build reads (`schema : log 26;
this build reads 27`) and a `refused` line; the reason also goes to
standard error and the exit code is 2. In a file with several flights
the ones under an accepted header are still decoded.

```sh
cargo run --release -p logdec -- target/b.oxl                  # CSV into target/b_csv/
cargo run --release -p logdec -- target/b.oxl --out DIR        # CSV into DIR
cargo run --release -p logdec -- target/b.oxl --summary
cargo run --release -p logdec -- target/b.oxl --gyro-spectrum --from 12 --to 22 [--min-hz 3]
```

- **CSV**, one file per record kind (each starts with `t_us` as logged
  and `t_s`, seconds since the first step): `imu.csv` (gyro, accel,
  temperature, with the carrying step's time, and since schema 26 the
  driver's `gyro_clipped` and `accel_clipped` as 0/1), `baro.csv`, `battery.csv`,
  `esc_rpm.csv` (schema 20: per output `erpm_k` as the ESC reported it
  and `rpm_k`, motor rpm from the header's `MOT_POLES`; empty: no valid
  reply), `mag.csv`,
  `gnss.csv`, `rc.csv` (18 channels, link quality), `outputs.csv` (mode,
  control mode, armed, motor commands, attitude as Euler angles, rates,
  position, velocity, demanded torque and thrust, saturation, step
  time, the rate setpoint `rate_sp_x_rps`..`rate_sp_z_rps` (schema 19)
  and last `height_m`, the height above the ground reference (schema 21)), `events.csv` (core events, commands, parameter changes, logger
  notes, the motor-held and overloaded flags). A kind without records is
  left out.
- **`--summary`**: the header (schema, loop rate, seed, reset cause,
  board outputs, platform fault), `LOG_MODE` and what it means, the
  parameters that differ from the defaults, the duration, frame and
  record counts, erased/unit-head/corrupt bytes, the logger notes
  (frames dropped, inputs off) and the gaps in the IMU and output
  series (longer than three median intervals, the longest five shown).
- **`--gyro-spectrum`**: per body axis the RMS and the three strongest
  frequencies with their amplitude (rad/s and deg/s) over the window. A
  Fourier sum over the logged sample times (holes and jitter do not
  shift it), mean removed, Hann window. The highest frequency it can see
  is half the logged rate: **125 Hz in `LOG_MODE` 1**, where the firmware
  keeps every 4th IMU sample without a filter in between, so a vibration
  above 125 Hz shows folded back (200 Hz at 50 Hz). Use `LOG_MODE` 2
  (every sample, 500 Hz Nyquist) to look higher.
- **`--steps`, `--vibration`, `--oscillation`, `--motors`, `--analyse`**
  (all four): judging the flight, below.

## Reading a flight log

The analyses of `logdec` (`tools/logdec/src/analysis/`, roadmap C4 and
C8) work on the **armed part** of the log (first armed output to the
last) unless `--from`/`--to` are given, and on both kinds of log the board
writes. With `--out DIR` each also writes a CSV for plots next to the
record CSVs.

```sh
cargo run --release -p logdec -- target/b.oxl --summary --analyse
cargo run --release -p logdec -- target/b.oxl --steps --out target/b_csv     # steps.csv, step_traces.csv
cargo run --release -p logdec -- target/b.oxl --vibration --from 40 --to 70   # spectrum.csv with --out
```

| Command | What it reports | CSV |
|---|---|---|
| `--steps` | every stick step per axis: time to 63 %, 10..90 % rise, overshoot, settling (5 % band), steady error; a median per axis | `steps.csv` (one row per step), `step_traces.csv` (setpoint and response against time since the command) |
| `--vibration` | gyro and accelerometer spectra (Welch, ~1 Hz bins): RMS per band (1..30, 30..80, 80..125 Hz and, at 1 kHz, 125..250, 250..500), the three strongest lines per axis, a `GYRO_LPF_HZ` line with its reasoning | `spectrum.csv` (amplitude per bin and axis) |
| `--oscillation` | sustained narrow-band oscillation of the body rates: axis, frequency, amplitude, time span; the strongest window per axis when there is none | `oscillation.csv` (every 1 s window, every axis) |
| `--motors` | per motor mean, spread, min, max, time at the idle and the full command; roll/pitch/yaw share of the differences between the motors; steady split; allocator saturation flags | `motors.csv` (per output sample: mean, roll, pitch, yaw coefficient) |

**Step responses.** The log has no setpoint; it is rebuilt from the RC
frames, the flight mode and the parameters the way the core builds it:
in Stabilize and AltHold roll and pitch are **angle** steps (stick x
`STAB_TILT_MAX`, attitude and rate loop together) and yaw a **rate** step
(stick x `STAB_YAW_RATE`); in Manual all three are rate steps (`ACRO_*`,
expo). A step is a stick still for 0.2 s that moves by at least 10 % of
full deflection within 60 ms (or 1.5 logged RC intervals) and is still
again for 0.3 s, armed and in one mode; the response is followed for up
to 1.5 s or until a stick moves again. Rates come from the raw gyro
(centred 8 ms average); angles from the estimator's attitude in the
outputs, filled in between its samples by the integrated gyro, so the
25 Hz outputs of the normal mode still give a 250 Hz angle.

**What the normal mode (`LOG_MODE` 1) can and cannot show:**

| Quantity | `LOG_MODE` 1 | `LOG_MODE` 2 / SITL |
|---|---|---|
| 10..90 % rise, overshoot, steady error | exact (250 Hz gyro) | exact |
| time to 63 %, settling (from the command) | **exact** when the logged frame before the step is 40 ms or more older (`steps::EXACT_AFTER_S`: the 20 ms gap of the change rule plus one interval of a 50 Hz receiver); else a range between that frame and the step's, under 40 ms wide | exact |
| the rate loop alone in angle mode | the rate setpoint at 25 Hz in the outputs (schema 19): its RMS against the measured rate (`--oscillation`), not a step trace | the setpoint at the outputs' rate (every step in SITL) |
| spectrum | up to 125 Hz; above it folds back (`f`, `250 - f`, `250 + f`, ...) | up to 500 Hz |
| motor outputs | 25 Hz samples: shares, not a time series of a cycle | 20 Hz on the board, every step in SITL |

The two log changes the analyses asked for are made (schema 19, above):
RC on a change, which `--steps` reads through `EXACT_AFTER_S` (no header
flag: every schema-19 normal-mode log has the rule), and the rate
setpoint, which `--oscillation` and `outputs.csv` show.

**Vibration and `GYRO_LPF_HZ`.** The rule the report applies: find the
strongest gyro line at or above 30 Hz and 0.5 deg/s peak; put the
cutoff an octave below it (a second-order Butterworth, the core's
`LowPass2`, takes about 12 dB off there), never raise it while a line is
present, keep it when there is none (the report then says how much noise
is left above 30 Hz and that a higher cutoff costs less phase). Below
40 Hz it warns that the filter costs phase and points at the source or
the notch stage (ADR-0021). A line that `--oscillation` also flags is a
**limit cycle of the loop**, not vibration, and the advice keeps the
filter (E19, E20 notes). In `LOG_MODE` 1 it names the frequencies the
line may be a fold of.

**Oscillation.** 1 s windows (256 samples at 250 Hz, 1024 at 1 kHz), a
quarter window apart: a window is flagged on an axis when its strongest
local peak from 5 Hz has at least 2 deg/s peak amplitude and holds at
least half of the window's power from 1 Hz (so a stick step's slow
pulse, mostly below 5 Hz, is not a line); a finding is a run of flagged
windows at the same frequency lasting at least 1.5 s. A motor or frame
vibration line is narrow too: one that moves with the throttle is
vibration, one that stays put is the loop. **Target against measured**
(schema 19): for each finding and for each axis over the window, the RMS
of the rate setpoint and of the measured rate about their means and of
their difference, over the armed output samples (the props-off bench
cycle in SITL: `tracking  yaw  : target 0.00 deg/s rms, measured 7.58,
error 7.58 (6500 output samples)`);
a target under a quarter of the measured swing puts the cycle in the rate
loop itself (`the target is calm, the cycle is the rate loop's`), else
the attitude loop or the sticks drive it. At 25 Hz this is an RMS, not
the cycle's shape.

**Motors.** The differences between the motors at each output sample
are fitted to the frame's roll, pitch and yaw patterns (from the header's
vehicle, `Frame::geometry`); on a quad the three and the mean span every
difference, so "unexplained" is only non-zero with six or more motors.
The limits are the core's armed idle command (0.08, `IDLE_CMD` in
`core-autopilot`, mirrored in `logdec`) and full, or the bench profile's
cap (0.3).

### Sample output

From a simulated flight (`cargo run --release -p logdec --example
sitl_flight -- steps target/steps.oxl --normal target/steps-n.oxl`: the
5-inch plant at half of PX4's default rate gains in AltHold, a stick step of 0.4 per
axis and direction, each held 1.5 s), the normal-mode copy:

```text
step response : window 5.000 .. 31.840 s (the armed part), RC 10.0 Hz in the log, LOG_MODE 1 keeps one frame per 100 ms: times from the command are ranges
  #   axis   t s       mode        setpoint                 t63 ms    10-90 ms  overshoot  settle ms   steady error  clean
  1   yaw    13.900    AltHold        0.0 ->   46.0 deg/s    65..142       158      0.8 %   215..291      -0.07 deg/s  yes
  5   roll   19.900    AltHold        0.0 ->   12.0 deg     101..201       228      0.4 %   315..415       0.01 deg    yes
  9   pitch  25.900    AltHold        0.0 ->  -12.0 deg     101..201       221      0.3 %   303..403       0.03 deg    yes
  ...
  summary:
    roll : 4 steps (4 clean), angle mode; median t63 101..201 ms, 10..90 219 ms, overshoot 0.3 %, settle 355 ms, steady error 0.00 deg
    pitch: 4 steps (4 clean), angle mode; median t63 101..201 ms, 10..90 220 ms, overshoot 0.4 %, settle 357 ms, steady error 0.01 deg
    yaw  : 4 steps (4 clean), rate mode; median t63 66..142 ms, 10..90 159 ms, overshoot 0.8 %, settle 245 ms, steady error -0.08 deg/s
```

The replay log of the same flight gives 82 ms (yaw) and 141 ms (roll,
pitch) to 63 %, inside those ranges; the stick really moved at 13.860 s,
40 ms before the logged frame.

A limit cycle, as an example of what the analyses show: the props-off
bench as the firmware of 2026-11-17 flew it (`sitl_flight --bench-cycle`;
at that time the rate law was INDI with its reference model, no rotor
term, 30 Hz filter, since replaced by PX4's PID, ADR-0030), normal-mode
copy, abridged:

```text
vibration     : window 5.000 .. 11.480 s (the armed part)
  gyro : 1620 samples, rate 250.0 Hz, Nyquist 125.0 Hz, bins 0.98 Hz, 11 segments
  axis   rms          1..30 Hz   30..80 Hz  80..125 Hz   lines (Hz: peak)
  roll      0.171        0.081       0.111       0.099   101.4: 0.043, 60.7: 0.049, 51.6: 0.046
  pitch     0.171        0.080       0.107       0.106   93.7: 0.046, 41.5: 0.045, 74.8: 0.044
  yaw       7.711        0.307       7.654       0.877   55.7: 10.731, 83.0: 1.174, 28.4: 0.383
  GYRO_LPF_HZ: keep 30 Hz; the strongest line (55.7 Hz on yaw, 10.73 deg/s peak) is a sustained oscillation of the body rate (see --oscillation): a limit cycle of the loop, which a filter does not cure (E19, E20 notes); look at the rate gains (RATE_RP_P, RATE_RP_D, RATE_Y_P; ADR-0030 and the tuning page)
oscillation   : window 5.000 .. 11.480 s (the armed part), gyro 250.0 Hz, 1.024 s windows every 0.256 s
  yaw     55.7 Hz    11.05 deg/s peak (max 11.17)  5.387 .. 11.019 s (5.6 s, 22 windows)
motors        : window 5.000 .. 11.480 s (the armed part), 163 armed output samples every 40.0 ms (about 6.5 s)
  differences between the motors: roll 0 %, pitch 0 %, yaw 100 %, unexplained 0 %
  allocator saturation flags: roll 0.0 %, pitch 0.0 %, yaw 87.1 %, thrust upper 0.0 %, lower 8.0 %
```

The 83.0 Hz yaw line is the cycle's third harmonic (167 Hz) folded at
250 Hz; the replay log shows it at 167 Hz.

### After a flight

1. Note the flight in the log book (C9) and roughly when the steps or
   the trouble were (seconds since boot).
2. Disarm, close the ground station, `logget --last --out target/fN.oxl`.
3. `logdec target/fN.oxl --summary`: `LOG_MODE`, gaps, drops. A hole in
   the armed part makes the spectra skip it (a chunk per stretch).
4. `logdec target/fN.oxl --analyse --out target/fN_csv`, then read in
   this order: `--oscillation` (anything flagged comes first: it is the
   loop, see E19), `--motors` (saturation time, one motor working harder,
   a steady yaw split), `--vibration` (the `GYRO_LPF_HZ` line), `--steps`.
5. For step responses fly deliberate steps: in Stabilize or AltHold a
   stick snapped to about half deflection and held for a second, back to
   centre, held; one axis at a time. For rate steps on roll and pitch,
   the same in Manual. `LOG_MODE` 2 for a flight whose 63 % times matter
   (larger: about 44 KB/s with thinned outputs in SITL, against the
   normal mode's 13 KB/s measured on the board).
6. Plot `step_traces.csv` (response against setpoint per step) and
   `spectrum.csv` if a number looks wrong.

### Bench procedure: an oscillation

1. `LOG_MODE` 1 (the default) is enough up to 125 Hz; props off or the
   vehicle held, as for any bench run.
2. Arm, reproduce the oscillation for 10-20 s, disarm. Note roughly when
   (seconds since boot: `--from`/`--to` count from the log's first step,
   which is the boot; the status line `log f<N> ...` names the flight).
3. Close the ground station, then
   `cargo run --release -p logget -- --port COM7 --last --out target/b.oxl`.
4. `cargo run --release -p logdec -- target/b.oxl --summary` (gaps,
   drops), then `--oscillation` (axis, frequency, amplitude, when) and
   `--gyro-spectrum --from <start> --to <end>` over the oscillating
   part, and the CSV for plots (`imu.csv` gyro against `outputs.csv`
   motors).
5. The download paused the log; it resumes on its own when `logget`
   ends.
