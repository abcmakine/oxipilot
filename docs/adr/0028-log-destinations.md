<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0028: Log destinations as a board capability, USB stream first

**Status:** Accepted (2026-11-19, owner's decision); code done on the
host and in the firmware build, not run on a board

## Context
- ADR-0013 logs to the SPI NOR flash named by the board image; a board
  without one has no log (`log: no flash in the board image`). Its
  decision 3 already foresaw a MAVLink stream backend and a parameter
  `LOG_BACKEND`.
- ADR-0024 D6: no on-board log for the first Crazyflie hops (the 2.1+
  has no log flash). A tethered first flight should still be recorded on
  the PC.
- Owner rule: nothing board-specific in code. Pins, addresses, sizes and
  capabilities live in `boards/*.toml` and the board image; no branching
  on a board name.
- Parameter room is short (about four parameters left in the log header,
  two in the flash store).
- The radio tunnel moves about 470 B/s; the USB CDC link carried a log
  download at about 170 KB/s.

## Decision
1. **The board file declares its log destinations** (`[log]`,
   `[log.dest.<name>]`) with their limits: `max_mode`, the highest
   `LOG_MODE` the destination carries (default 2), and `address` and
   `size` for a destination that is a memory region. `log.default` names
   the destination of `LOG_DEST` 0 (needed when more than one is
   listed). The image carries one `TAG_LOG_DEST` record per destination
   (kind, max mode, default flag, address, size; 11 bytes). A board
   without `[log]` keeps its image and behaves as before: its `flash`
   sensor is its only destination, replay allowed. boardlint checks the
   names, the limits, the default, and that `flash` has a flash sensor.
2. **Numbering (fixed, it is the parameter value and the image kind):**
   0 the board's default, 1 `flash` (the SPI NOR of ADR-0013), 2 `usb`
   (the live stream below), 3 `internal` (a region of the MCU's flash,
   normal mode; reserved: boardlint refuses it until a firmware writes
   it, the record already has its address and size).
3. **One parameter, `LOG_DEST`** (next boot, disarmed only), read at boot
   with `LOG_MODE`. A destination the board does not offer, or this
   firmware cannot write, is refused visibly: the board's default is
   used, a WARNING STATUSTEXT says so at every connection and the log
   status line alternates with it. A `LOG_MODE` above the destination's
   `max_mode` is lowered to it the same way, and the log header carries
   the lowered mode, so `replay` never trusts a log that is not one.
4. **USB stream**: the same frames the flash writer would write, in
   order, header first, carried in standard **LOGGING_DATA (#266)**
   messages inside the existing USB MAVLink link (the ground station
   keeps working on the same port). `sequence` counts messages;
   `first_message_offset` marks the first frame start, so a lost message
   costs only the frames it cut. Oxipilot streams `.oxl` frames, not
   ULog.
   - **Start without a command:** the stream runs whenever it is the
     destination and a host reads the port. Every new USB link session
     (the host opened the port: writes go through again) and every
     `MAV_CMD_LOGGING_START` starts it over with the header, so a capture
     started late decodes; `MAV_CMD_LOGGING_STOP` holds it until the next
     start or reconnect. A restart in the middle of a frame skips a
     sequence number, so the receiver drops the cut frame.
   - **Contexts:** the control step is unchanged (the hotpath gate holds
     without a new baseline). The writer, in thread mode, puts whole
     frames into an 8 KB stream ring; the USB link task (I/O executor)
     packs and sends them for at most 15 ms per turn after the
     telemetry, and while the stream is the destination it turns every
     5 ms and keeps the telemetry's 40 ms pace by the clock.
   - **Back-pressure:** a host that does not read fast enough leaves
     frames in the ring; a frame that does not fit is dropped whole,
     counted, and a `NOTE` (dropped) goes into the stream, as a full ring
     does today. A host that does not read at all looks like no host: the
     write times out, the link session ends, nothing is queued until a
     host reads again.
   - **Never on the radio.** `LOGGING_START` over the radio is DENIED.
5. **Byte budget** (tested in `oxi_mavlink::logging`): LOGGING_DATA costs
   18 bytes per 249 data bytes (about 7 %). Normal mode about 7 / 14 KB/s
   on the wire at 500 Hz / 1 kHz, replay about 24 / 48 KB/s, telemetry
   under 4 KB/s: at most about 52 KB/s, under a third of the 170 KB/s
   measured, so `max_mode = 2` is declared for USB on every board.
6. **Bench timing test without motors:** under the bench profile, with the
   USB stream as destination, normal mode logs at the armed pace while
   disarmed (no arming, no new parameter); `LOG_MODE` 2 is the worst case.
   The log line gives the stream's bytes a second, the drops on each
   side and the longest write of one message into USB.
7. **Host:** `logget --stream` captures from the port into `.oxl` (asks
   for a start, reports bytes, frames, gaps, the vehicle's drop notes);
   `logget --tlog` takes the stream out of a ground station's `.tlog`.

## Consequences
- The Crazyflie can record a tethered flight on the PC (`LOG_DEST` 0 is
  the stream there, its only destination). This supersedes ADR-0024 D6
  for a tethered flight; a free flight still has no log.
- The GEPRC keeps the flash as its default and gains the stream as a
  choice; `example-f405` declares the stream. Their images grew by the
  records (firmware and image are flashed together, as for every
  record).
- Parameter room: one parameter used (header about 1968 of 2048 B,
  store 1900 of 2048 B).
- Cost: about 5.4 KB flash and 10.7 KB RAM (the 8 KB ring, the header
  copy for restarts).
- OxiDeck's `.tlog` keeps every message its common dialect decodes;
  LOGGING_DATA is in it, so a stream received while OxiDeck held the port
  is in its `.tlog`, re-encoded but with the same payload.
- The SITL does not stream (it writes its log to a file); not mirrored.
- A capture never starts at boot (the USB port appears after it, and
  frames are not kept for a host that is not there), so a `LOG_MODE` 2
  capture decodes but does not replay exactly; exact replay stays with
  the flash.

## Alternatives
- A private message: not needed, LOGGING_DATA fits (sequence, offset).
- LOGGING_DATA_ACKED with acknowledgements: retransmission on a cable
  that does not lose bytes costs more than it saves; gaps are counted.
- Streaming always on every board and a `LOG_STREAM` switch: a second
  parameter, and the choice belongs to the board's capabilities.
- A periodic header instead of a header per start: costs bandwidth all
  the time; the start rule already covers a late capture.
- Only on a command (as PX4's `MAV_CMD_LOGGING_START`): a capture tool
  that forgets it records nothing, and the ground station's `.tlog`
  would not hold the stream.
