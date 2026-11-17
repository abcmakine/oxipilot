# Input-complete log and replay

Crates: `oxi-log` (schema and encoder), tools `replay`, `logdec`.
ADR-0006, ADR-0013.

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

**Schema version** (`oxi_log::SCHEMA_VERSION`, now 14: 12 added the
header's `platform_fault`, so a replay refuses the same arms the board
refused; 13 added `Inputs::motor_outputs_held`, the ESC link session's
arming block, at the end of a `STEP` record and as `BLOCK` mask bit 11
without a payload; 14 added `Inputs::system_overloaded`, the load rule's
arming block, the same way with mask bit 12) changes with any field added to the header or to `Inputs`, or a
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
- `flight_units` lists a flight's units in write order for download.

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
now ~20 us (a copy), the log ~13 KB/s. Download over MAVLink comes next.

`logdec` (log to CSV/JSON) and downloading the log over MAVLink are
planned but **not implemented yet**; today the on-board log stays on the
flash, and the ground station records its own log as well (OxiDeck,
`.tlog`).
