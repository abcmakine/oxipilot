<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0013: Flight logging - one format, one policy, pluggable storage

**Status:** Accepted (2026-11-14); amended 2026-11-15 (`LOG_MODE`, see "Amendment"), 2026-11-17 (pacing), 2026-11-18 (RC on a change, rate setpoint) and 2026-11-19 (destinations, ADR-0028)

## Context
- Plan Phase 1: a binary flight log and a host decoder. Plan §5.2: the
  HAL's `Storage` has a log region on internal flash, external QSPI/SPI
  flash or SD. Plan §5.5: Tier 0 logs to external flash, Tier 1 to SD,
  Tier 2 full telemetry. The core runs air, land and sea vehicles.
- ADR-0006: the log is input-complete, so every flight replays in the
  **whole core** (not only the estimator) and becomes a regression test.
- Measured (SITL, 10 s, all sensors): inputs 76.5 B/step, outputs
  257 B/step; at 1 kHz both in full are 333 KB/s.
- Tier 0 reference board: 16 MB SPI NOR (W25Q128), no SD.
- How others do it: PX4 logs to SD (gigabytes), default topic set at
  reduced rates from arm to disarm, estimator replay as an optional
  full-rate profile, oldest logs deleted at log start (`SDLOG_ROTATE`),
  RAM buffer with dropouts written into the log, MAVLink streaming as a
  second backend. ArduPilot on SPI-flash boards: block backend, rate caps,
  replay data optional and only meaningful when logging from boot; wraps
  over older logs but never over the start of the current one.

## Decision (proposed)
1. **One format for every vehicle and tier** (`oxi-log`): header with the
   whole `Config`, then input-complete steps, outputs at a configurable
   rate. Steps are written in **blocks** (one sync/length/CRC per block,
   timestamps as deltas): lossless, so replay stays exact, and smaller
   than one frame per step. Dropout records say what was lost and when.
2. **One policy, independent of the vehicle** (writer in `oxi-log`,
   `no_std`, no allocation; the core does not see it, ADR-0003):
   - A **flight log** starts at boot (replay needs the core's history from
     the start) and ends at shutdown; `LOG_MODE` selects off / from boot /
     from boot except on USB (ArduPilot's `LOG_DISARMED = 2` idea).
   - Inputs always complete; outputs at `LOG_OUT_HZ` (default 20 Hz).
   - **When the current flight runs out of space**, the log continues with
     outputs and events only, so the end of a long flight (a crash) is
     still recorded; replay covers the part logged in full.
   - **When the medium is full** at a new flight, the oldest flights are
     erased (PX4 rotation, ArduPilot wrap); the current flight is never
     overwritten.
   - The control loop hands frames to a RAM queue and never waits; a full
     queue becomes a dropout record (as PX4).
3. **Storage through the HAL** (`Storage`, `Region::Log`), one backend per
   medium: SPI NOR (Tier 0: 64 KB blocks erased ahead), SD/file (Tier 1),
   file system (Tier 2), plus a **MAVLink stream** backend usable on every
   tier (logs straight into the ground station, no length limit).
4. **Download and tools:** the MAVLink log protocol (`LOG_REQUEST_LIST`,
   `LOG_REQUEST_DATA`, ...), so ground stations that already speak it can
   fetch logs; on the host `replay` and `logdec` (GPL: it links the
   schema).

## Consequences
- The same code logs a quadcopter, a rover or a boat; only the sizes of
  `Inputs` differ, and the policy works in bytes, not in assumptions.
- Tier 0 keeps a few minutes of fully replayable flight (target ~6 min on
  16 MB, to be measured with the block format) and the end of every
  flight at output rate; Tier 1/2 keep whole flights.
- New parameters: `LOG_MODE`, `LOG_OUT_HZ`, `LOG_BACKEND`.
- Log schema version changes with the block format.

## Measured (step 1, block format, SITL 10 s, all sensors)
| | Inputs | Total, outputs at 20 Hz | 16 MB holds |
|---|---|---|---|
| One `STEP` frame per step | 76.5 B/step | 82 KB/s | ~3.3 min |
| `BLOCK` frames (50 steps) | **39 B/step** | **44.2 KB/s** | **~6.3 min** |

Replay of both logs: identical (0 differences in 10 000 and 200
comparisons). `STEP` frames stay valid; `replay` reads both.

Step 2 (writer policy, `oxi_log::store`): flights, oldest-first erase,
inputs-off tail ring with a `NOTE` at the start of every tail unit;
host tests on the HAL's in-memory NOR model.

Step 3 (GEPRC F405, firmware): W25Q128 on SPI2 through `FlashStorage`;
the writer runs in thread mode and every other task on an interrupt
executor above it, so flash waits hold up only the log. The control loop
feeds 10-step blocks and 20 Hz outputs into a 16 KB ring. Measured: ~40
KB/s written, 0 drops, ring high water ~10.7 KB. The first version cost
up to 1.08 ms per step (bitwise CRC-32, `opt-level = "z"`; overruns): a
table CRC and `opt-level = 3` for `oxi-log` brought the feed to 311 us
worst and the step to 823 us worst, 0 overruns. Next lever: encode the
outputs in the writer instead of the control loop.

## Order of work
1. Block format and its SITL measurement. 2. Writer policy with a RAM
`Storage` in host tests. 3. W25Q128 driver, SPI2 on the board, firmware
wiring, download over MAVLink. 4. `logdec`. 5. MAVLink stream backend and
OxiDeck side.

## Amendment (2026-11-15): `LOG_MODE`, normal by default
Measured on the GEPRC F405 with the vehicle armed: the log feed took up
to ~460 us of the control interrupt (block CRC and outputs encoding),
the step reached 1087 us and the loop overran 88 times; a loop that keeps
overrunning starves USB and every task below it. The owner asked for the
log rates of PX4 and the other systems. PX4's default profile logs the
IMU (`sensor_combined`) at its integrated rate and attitude, position and
motors at 10-50 Hz; logging every sample for replay is a separate,
opt-in profile.

`LOG_MODE` (next boot): 0 off; **1 normal (default)**: IMU from every
fourth step (250 Hz), RC at most 10 Hz (PX4: 2 Hz), baro and parameter
changes whenever they arrive; the control interrupt only copies them
into a queue and an encoder task on the I/O executor builds the blocks;
outputs at 25 Hz encoded by the log writer task; 2 replay: every input
of every step and outputs at 20 Hz, as before. The header carries the
parameter table, so `replay` refuses a normal-mode log
(`NotReplayable`); SITL logs are written as replay logs. In replay mode
the block CRC and the outputs encoding no longer share a step: the
outputs of a block's last step are encoded one step later, before the
next block can be flushed, so the order in the log is unchanged.

This gives up "every flight is replayable" (ADR-0006) by default: a
flight to be replayed is flown with `LOG_MODE` 2, as with PX4.

### Amendment (2026-11-17): the normal mode follows the arm state

Found on the board: a normal-mode log written at full rate from boot
(about 13 KB/s) wraps the 16 MB flash in about 20 minutes, so a board
left disarmed on the desk erased the armed flights before it (a bench
test of the same day was lost). "The current flight is never
overwritten" does not help, because the idle boot is the current flight.

In `LOG_MODE` 1 the periodic records now follow the arm state
(`oxi_log::pace`):

- **Armed, and 5 s after a disarm:** the full rates above.
- **Disarmed:** a thin trace (IMU 10 Hz, baro, RC and outputs 1 Hz) for
  5 minutes after boot or after that tail.
- **Disarmed for longer:** no periodic records until the next arm.

Parameter changes, commands and the held/overloaded flags are logged at
any pace. The first full-rate record follows an arm in the same control
step. `LOG_MODE` 2 is unchanged: replay needs every input from boot, and
whoever selects it knows what it costs.

Not chosen: a RAM buffer holding the seconds before an arm at full rate
(PX4 does not have it either; RAM is short on the F405); protecting
armed flights from erasure (a long idle time would then stop the log
with nothing to write to; pacing removes the cause instead).

### Amendment (2026-11-18): an RC frame on a change, the rate setpoint

Two additions for judging a flight from a `LOG_MODE` 1 log (schema 19):

- **RC on a change, at the full pace only.** Besides the 10 Hz RC
  record, an RC frame is logged at once when any channel moved by more
  than 10 us from the last logged frame, but not within 20 ms of it
  (`oxi_log::pace::rc_moved`, `RC_CHANGE_US`, `RC_CHANGE_GAP_MS`). A stick
  step's command time is then in the log (exact unless a logged frame
  came under 20 ms before it). Thin and stopped take no such frame: a
  stick or a switch moved on the desk does not fill the flash, and the
  pacing rule above is unchanged. A stick that never stops costs at most
  50 frames a second (+1.23 KB/s measured for a 0.5 Hz sweep on a 50 Hz
  receiver); typical flying costs nothing measurable. `LOG_MODE` 2 already
  logs every frame the core saw; nothing changes there.
- **The rate setpoint in `OUTPUTS`** (`Outputs::rate_sp_rps`, 12 bytes),
  so the rate loop can be judged against its own target. The firmware's
  outputs buffer grew from 300 to 512 bytes (`MAX_OUTPUTS_FRAME`): the
  largest record, a full queue of long events, is 486 bytes and did not
  fit the old buffer even before this field.

Not chosen: a header flag for the RC rule (every schema-19 normal-mode
log has it, the schema says so); logging only the four stick channels
(a switch flip is a command too, and its time matters for arming and
mode changes).

### Amendment (2026-11-19): destinations, the USB stream (ADR-0028)

Decision 3's storage choice became a board capability: the board file
declares its log destinations (the SPI flash, a USB stream; an internal
flash region reserved) and `LOG_DEST` picks one; decision 3's MAVLink
stream backend is the USB stream (LOGGING_DATA), never on the radio.
The parameter is `LOG_DEST`, not the `LOG_BACKEND` named above; there is
no `LOG_OUT_HZ`. The policy above is unchanged for the flash.

## Alternatives
- Ring buffer keeping only the last minutes: replay would start
  mid-flight without the core's state; breaks ADR-0006.
- Thin the inputs: breaks replay (ADR-0006).
- Estimator-only replay as PX4: smaller logs, but gives up the
  whole-core regression that ADR-0006 chose.
