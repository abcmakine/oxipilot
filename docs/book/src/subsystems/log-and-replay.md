# Input-complete log and replay

Crates: `oxi-log` (schema and encoder), tools `replay`, `logdec`.
ADR-0006, ADR-0013.

The log records **inputs**, not just outputs: the header carries the
whole `Config` (loop rate, RNG seed, vehicle, compliance configuration
including the bench profile, start-up parameters, reset cause), then each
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

**Schema version** (`oxi_log::SCHEMA_VERSION`, now 10) changes with any
field added to the header or to `Inputs`; a different version is refused,
never misread.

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
The control loop feeds 10-step blocks and every 50th step's outputs into a
16 KB ring and never waits; the writer runs in thread mode, below every
other task. Measured: ~40 KB/s, 0 drops, feed at most 311 us per step
(after a table CRC; the bitwise CRC cost 1 ms and caused overruns).
Download over MAVLink comes next.

`logdec` (log to CSV/JSON) is planned but **not implemented yet**. An on-board flight log (the GEPRC
board has 16 MB of SPI flash) is an open item; until then the ground
station records its own log (OxiDeck, `.tlog`).
