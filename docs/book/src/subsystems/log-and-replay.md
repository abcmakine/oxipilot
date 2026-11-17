# Input-complete log and replay

Crates: `oxi-log` (schema, encoder, storage and download), tools
`replay`, `logdec`, `logget`. ADR-0006, ADR-0013.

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
| `HEADER` (0) | Magic, schema version, `Config` |
| `STEP` (1) | Time and `Inputs` of one `step()` |
| `OUTPUTS` (2) | That step's `Outputs` (may be thinned) |
| `NOTE` (4) | Logger note: inputs off (and how many input frames were dropped), frames lost |
| `BLOCK` (3) | Consecutive steps in one frame, lossless (ADR-0013): one sync/length/CRC, times as deltas, a bit mask instead of empty-list lengths; the following `OUTPUTS` belongs to its last step |

Blocks halve the input data (76.5 -> 39 B per step in SITL); with
outputs every 50th step (`sim-runner --log-out-every 50`) a flight costs
~44 KB/s, about 6 minutes on a 16 MB flash, and still replays exactly.

**Schema version** (`oxi_log::SCHEMA_VERSION`, now 17: 12 added the
header's `platform_fault`, so a replay refuses the same arms the board
refused; 13 added `Inputs::motor_outputs_held`, the ESC link session's
arming block, at the end of a `STEP` record and as `BLOCK` mask bit 11
without a payload; 14 added `Inputs::system_overloaded`, the load rule's
arming block, the same way with mask bit 12; 15 added the event
`ThrustGainLearned`, wire tag 23; 16 added `Inputs::battery` at the end
of a `STEP` record and as `BLOCK` mask bit 13 with a list, the battery
events, tags 24..26, and the reason `BatteryLow`, 24; 17 the reason
`ArmSwitchHigh`, 25) changes with any field added to the header or to `Inputs`, or a
new wire tag (an event, a reject reason, a command, a flight mode, a
frame; `crates/log/src/wire.rs`); a different version is refused, never
misread. A tag is never reused.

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
| 1 normal (default) | IMU from every 4th step (250 Hz), RC at most 10 Hz, baro and parameter changes whenever they arrive; copied out of the control interrupt (`RawStep`, 32-step queue) and encoded by the `encoder` task | 25 Hz, encoded by the writer task | no: `replay` refuses it (`NotReplayable`) |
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

The firmware side is build-checked only; the protocol is tested end to
end on the host against a simulated flash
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

## `logdec`

Reads every log: SITL replay logs, board logs in `LOG_MODE` 1 and 2 as
`logget` saves them, and raw dumps of the log region (unit heads and
erased bytes are counted, not taken for damage).

```sh
cargo run --release -p logdec -- target/b.oxl                  # CSV into target/b_csv/
cargo run --release -p logdec -- target/b.oxl --out DIR        # CSV into DIR
cargo run --release -p logdec -- target/b.oxl --summary
cargo run --release -p logdec -- target/b.oxl --gyro-spectrum --from 12 --to 22 [--min-hz 3]
```

- **CSV**, one file per record kind (each starts with `t_us` as logged
  and `t_s`, seconds since the first step): `imu.csv` (gyro, accel,
  temperature, with the carrying step's time), `baro.csv`, `mag.csv`,
  `gnss.csv`, `rc.csv` (18 channels, link quality), `outputs.csv` (mode,
  control mode, armed, motor commands, attitude as Euler angles, rates,
  position, velocity, demanded torque and thrust, saturation, step
  time), `events.csv` (core events, commands, parameter changes, logger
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

### Bench procedure: an oscillation

1. `LOG_MODE` 1 (the default) is enough up to 125 Hz; props off or the
   vehicle held, as for any bench run.
2. Arm, reproduce the oscillation for 10-20 s, disarm. Note roughly when
   (seconds since boot: `--from`/`--to` count from the log's first step,
   which is the boot; the status line `log f<N> ...` names the flight).
3. Close the ground station, then
   `cargo run --release -p logget -- --port COM7 --last --out target/b.oxl`.
4. `cargo run --release -p logdec -- target/b.oxl --summary` (gaps,
   drops), then `--gyro-spectrum --from <start> --to <end>` over the
   oscillating part, and the CSV for plots (`imu.csv` gyro against
   `outputs.csv` motors).
5. The download paused the log; it resumes on its own when `logget`
   ends.
