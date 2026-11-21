<!-- SPDX-License-Identifier: Apache-2.0 -->
# ADR-0034: A power-safe parameter store in two flash slots

**Status:** Accepted (2026-11-21). Roadmap E1. Amends ADR-0022's
consequence "power pulled during the 1-2 s erase loses the table" and
F15g's single-sector store.
Touches ADR-0027 (the OSD record shares the store), ADR-0032 (the flash
registers stay `unsafe` in `platform-embassy`), ADR-0033 (the H7 keeps its
parameters in the FRAM; the store logic is meant to be shared).

## Context

Since F15g the F405 keeps its parameters in one 128 KB flash sector
(sector 10, `0x080C0000`): the core's table at the start, the OSD settings
2048 B later. A Save is done across a reset (the erase stalls code fetch
for the whole erase, ADR-0022): the encoded records go into RAM that
survives a reset, the board resets, and first thing at boot, before the
watchdog and the control loop, the sector is erased and written.

The erase destroys the only copy before the new one exists. A power cut
in that window (about 1-2 s, plus the programming) leaves an erased or
half-written sector; the next boot loads defaults and refuses arming
(`params reset to defaults: check, Save`). With `THR_HOVER_SAVE` 1 the
board saves by itself 8 s after a disarm, when the pilot is walking up to
unplug the battery. The roadmap's E1 asks for two slots with a sequence
number, so that a cut during Save keeps the old table.

ADR-0022 also named an append-only record programmed while the loop runs
(no reset, no erase). It is not taken here: it still needs an erase when
the sector is full, so it needs a second erase unit for power safety as
well, and it changes when the loop is stalled, which nothing has measured
on the board. The across-reset save, verified on the GEPRC, stays.

### Flash facts relied on

STM32F405 (RM0090 "Flash module organization", DS8626 "Flash memory
programming" table; written from the author's knowledge of these ST
documents and not compared with them in this session, the same status as
every entry of `mcu/stm32f405.toml`):

- 12 sectors: 0-3 of 16 KB from `0x08000000`, 4 of 64 KB at `0x08010000`,
  5-11 of 128 KB from `0x08020000`. One bank: an erase or a program stalls
  every fetch from flash until it ends.
- Sector erase at x32 parallelism (`PSIZE` 0b10, 2.7-3.6 V): 16 KB typical
  250 ms / max 500 ms; 64 KB 550 / 1100 ms; **128 KB 1 s typical, 2 s
  max**. Word (32-bit) program: 16 us typical, 100 us max.
- Endurance: 10 000 program/erase cycles per sector (minimum).
- Programming can only clear bits; an erased word reads `0xFFFFFFFF`. What
  a cut during an erase or a program leaves is undefined: any mix of old
  bits, set bits and cleared bits in the words being changed.

Measured on the board: nothing of the above yet. The 1-2 s in F15g and
ADR-0022 is the datasheet figure; a Save on the GEPRC restarted within a
few seconds (F15g), which agrees with it but is not a measurement.

## Decision

1. **Two slots in two sectors.** The store is two erase units; a Save
   erases and writes the one that is not current, and only a completely
   written slot can become current. On the F405 they are **sector 10
   (slot 0) and sector 9 (slot 1)**. Sector 10 stays slot 0 so that the
   single-slot store already on a board is found where it is.
2. **The firmware region shrinks to sectors 0-8 (640 KB).** `memory.x`
   gives the linker 640 KB; the firmware is 312 KB today. `build.rs`
   refuses to link when the firmware region reaches a store sector.
3. **Addresses are data.** The MCU table gets a `[flash]` section (every
   sector's origin and length) and a `[param_store]` section (which
   sectors, slot 0 first). The firmware's `build.rs` reads them and writes
   the slots into `layout.rs`; `platform-embassy` takes them as arguments.
   No sector number or address is left in the store code. (The board
   image's sector 11 stays a constant in `platform_embassy::board`, as
   before; moving it is not part of E1.)
4. **Slot format.** The payload keeps the single-slot layout byte for byte
   (the core's record at offset 0, the OSD record at 2048, both in
   `oxi-params`' blob format with their own CRC-32), so a slot is also
   readable as an old store. A 16-byte trailer follows the payload at
   offset 2560: sequence number, payload length, CRC-32 over sequence,
   length and payload, and the magic `OXS1`. The magic is programmed
   last: it is the commit. A slot is valid when the magic is there, the
   length fits and the CRC matches what is read back.
5. **Save** (`oxi_params::store::save`): pick the target (the slot that is
   not current; slot 0 when none is valid), erase it, program the payload
   words (words that are `0xFFFFFFFF` are left erased), then the
   sequence, length and CRC words, then the magic; read the slot back and
   check that it is now the one selected. The new sequence number is the
   current one plus one (1 after an old store or none).
6. **Boot** (`oxi_params::store::select`): the valid slot with the newest
   sequence number (serial-number comparison, so a wrap does not matter);
   with none valid, **slot 0 read as an old single-slot store** when its
   core record is valid (migration: a board in the field keeps its
   parameters; the first Save writes slot 1 and leaves the old store as
   the fallback); with nothing at all, slot 0's bytes as they are, which
   gives the same "defaults" or "store corrupt" outcome as before. An old
   store always ranks below a slot with a trailer.
7. **Host-tested behind a small trait.** `oxi_params::store::Flash` (read
   a slot, erase a slot, program a word) is implemented by
   `platform_embassy::param_flash` for the F4 registers and by a fake
   flash in the tests that can cut the power at every erase and every
   word, leaving the word or the sector in a chosen undefined state. Every
   cut point is tested for every starting state: the next boot finds the
   old table or the new one, never garbage, never defaults when a valid
   table existed.
8. **Unchanged:** Save across a reset, before the watchdog and the loop;
   refused while armed (`MAV_CMD_PREFLIGHT_STORAGE`) and the automatic
   save only while disarmed; one erase per Save; the reset-surviving RAM
   buffer (2576 B, same size); the boot outcomes and arming refusal of a
   store fault, plus one new outcome, "loaded (old format)".

## Consequences

- A power cut during a Save keeps the previous table: the boot outcome is
  "SAVE FAILED, stored table kept" only when the flash reported an error;
  a cut is not seen as a failure (nothing survives in RAM to say a save
  was under way), the old table loads and the Save is lost. What the boot
  can see is the other slot: neither valid nor erased. When the current
  slot has a trailer, that is reported as "loaded, the last Save did not
  complete" (STATUSTEXT, no arming refusal: the values in effect are a
  complete saved table). After an old store it is not reported, because
  sector 9 may hold leftovers of a former firmware. The arming refusal
  after a cut ("params reset to defaults") therefore does not happen any
  more; the operator sees the old values in the ground station.
- Wear is spread over two sectors: each Save erases one, so 10 000 cycles
  per sector give about 20 000 Saves. The automatic hover-thrust save
  (at most one per flight, and only when the value moved by 2 %) stays far
  below that.
- Boot time and the control loop are as before: one 128 KB erase (1 s
  typical, 2 s max) in a boot that follows a Save, before the watchdog;
  none otherwise. Selecting a slot reads and checks two 2.5 KB slots (two
  CRCs) at every boot, well under a millisecond.
- 128 KB less room for the firmware (640 KB left, 312 KB used).
- **Downgrade:** older firmware reads only sector 10's payload. It still
  loads it when the newest table happens to be in slot 0; when the newest
  is in slot 1 it loads slot 0's older table. Nothing is damaged either
  way.
- Sector 9 may hold leftovers of a former firmware (a stock image larger
  than 640 KB). Without the trailer it is never valid; the first Save
  that targets it erases it.

## Alternatives and why they were rejected

- **Two slots in one sector.** The erase removes both: not power safe.
- **The 16 KB sectors 1-2 (Betaflight's place for its configuration).**
  Faster to erase (0.25 s typical) and no loss of firmware room, but the
  firmware would have to be linked around a hole after the vector table,
  and every flashed board would have its firmware in those sectors today:
  the migration could not read the old store from where it is.
- **Sectors 10 and 11.** Sector 11 holds the board image, flashed
  separately and never rewritten by the firmware.
- **An append-only record (ADR-0022's alternative).** See the context:
  it still needs two erase units for a power-safe compaction, and it is
  new timing on the running loop.
- **A third slot or a sector-wide log of records to cut wear.** Not
  needed at the expected Save rate.

## Known gaps (review of 2026-11-21)

A comparison with ArduPilot, PX4, Betaflight and INAV
(`docs/reference-comparison-2026-11-21.md`, items P1 to P11) found that the
power-cut handling holds, and that the format has gaps in how it changes
between firmware versions: the trailer's place is a build constant and the
slot does not record its layout (P1), a Save made under an older firmware is
shadowed after the upgrade (P2), and a record is not validated before it is
committed (P5). No board has written this format yet; P1, P2 and P5 are to
be closed before one does. This implementation is for F4 flash only: an H7
or G4 cannot program one flash word four times (P9).
