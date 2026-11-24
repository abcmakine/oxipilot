<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0034: A power-safe parameter store in two flash slots

**Status:** Accepted (2026-11-21), slot format revised the same day
(E1b, see "Revision E1b" below; no board had written the first format).
Roadmap E1. Amends ADR-0022's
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
4. **Slot format (E1b).** The payload keeps the single-slot layout byte for
   byte today (the core's record at offset 0, the OSD record at 2048,
   both in `oxi-params`' blob format with their own CRC-32), so a slot is
   also readable by older firmware. The slot describes itself: a 48-byte
   trailer sits at the **end of the erase unit** (its length comes from
   the MCU table, so no build constant places it), and records the
   format version (2), the payload length, the offset and room of each
   record (core table, OSD record), the fingerprint of slot 0 (item 6)
   and the trailer's own length. Offsets from the end of the slot:

   | From the end | Word |
   |---|---|
   | -48 | payload length in bytes |
   | -44, -40 | core record: offset, room |
   | -36, -32 | OSD record: offset, room |
   | -28 | slot 0's fingerprint when this slot was committed |
   | -24 | trailer length (48) |
   | -20 | CRC-32 over the payload, the words -48..-24, sequence and version |
   | -16 | open mark `OPEN`, programmed first |
   | -12 | sequence number |
   | -8 | format version |
   | -4 | magic `OXPS`, programmed last: the commit |

   The last four words keep their place in every future version, so any
   firmware finds the commit, the version and the sequence number of a
   slot it cannot otherwise read. A slot is valid when the magic is
   there, the version is 2, the lengths and record places fit inside the
   slot and the CRC matches what is read back. A reader takes the record
   places from the trailer, never from its own constants: a firmware
   with a different table capacity reads both slots.
5. **Save** (`oxi_params::store::save`): first the records are checked,
   before anything is erased: the core record must decode (magic, length,
   CRC) and the OSD record must decode or be empty, inside the room the
   layout gives it. Then pick the target (the slot that is not current;
   slot 0 when nothing is valid), erase it, program the open mark, the
   payload words (words that are `0xFFFFFFFF` are left erased), the
   trailer words, the CRC, sequence and version, and the magic last; read
   the slot back and check that it is now the one selected. The new
   sequence number is one past the newest sequence found in either slot
   (1 when none). The RAM buffer that carries a Save across the reset
   (`store::Carry`) has its own CRC over its layout, flags and data; a
   buffer that does not check is reported as a failed save and nothing
   is erased.
6. **Boot** (`oxi_params::store::select`): the candidates, newest first,
   are the valid slots by sequence number (serial-number comparison, so
   a wrap does not matter) and **slot 0 read as an old single-slot store**
   (F15g layout, fixed forever) when slot 0 has no valid trailer, no open
   mark and a valid core record. The first candidate whose core record
   decodes wins; when a newer one is passed over the boot reports it.
   The old store ranks below the newest slot unless slot 0's fingerprint
   (CRC-32 of the old layout's 2560 bytes) differs from the one the
   newest slot recorded: then slot 0 was rewritten after that slot was
   committed, and only older firmware writes slot 0 without a trailer,
   so it is the newest state (as PX4 treats a legacy record). The open
   mark tells a save of ours cut in slot 0 from an older firmware's
   store; a torn erase that leaves slot 0's old records but no mark
   gives the recorded fingerprint, so it does not win either. With no
   candidate at all, the newest slot with a broken record or slot 0's
   bytes as they are give the "store corrupt" or "defaults" outcome.
6a. **A newer format is kept.** A slot with the magic and another version
   is not read; when its sequence number is newer than what was loaded,
   the boot reports "newer format in flash" and refuses arming (the
   values in effect are not the ones last saved). An automatic save
   (`THR_HOVER_SAVE`) never erases it; only the operator's Save does,
   with a sequence number past it.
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
   save only while disarmed; one erase per Save; the boot outcomes and
   arming refusal of a store fault, plus the new outcomes "loaded (old
   format)", "loaded (saved by older firmware)", "newest slot unreadable,
   older loaded" and "newer format in flash, not loaded". The boot also
   reports how many stored values were not applied (unknown name, type or
   range), which used to be dropped silently.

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
  is in slot 1 it loads slot 0's older table. A Save under the older
  firmware rewrites sector 10 without a trailer; after the upgrade that
  store differs from the fingerprint the newest slot recorded and loads
  as the newest. One case stays: when the older firmware saves exactly
  the bytes slot 0 held when the newest slot was committed, the newest
  slot is loaded instead (the two cannot be told apart).
- **Changing the payload layout** (a larger table, another record room)
  needs no migration: the trailer says where the records are. Downgrade
  compatibility with F15g holds only while the core record stays at
  offset 0 and the OSD record at 2048.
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

## Revision E1b (2026-11-21): what changed and why

A comparison with ArduPilot, PX4, Betaflight and INAV
(`docs/reference-comparison-2026-11-21.md`, items P1 to P11) found that the
power-cut handling held, and that the first format had gaps in how it
changes between firmware versions. No board had written it, so the format
was changed instead of migrated:

- **P1 (closed):** the trailer sat at `MAX_LEN + OSD_MAX_LEN`, a build
  constant, and the slot did not record its layout; a firmware with a
  larger table would have seen no valid slot and erased the newest table
  at its next Save. Now the trailer is at the end of the erase unit and
  carries the version, the payload length and the record places (items 4,
  6a).
- **P2 (closed):** a Save under older firmware after a downgrade was
  shadowed by slot 1 after the upgrade and erased by the next Save. Now
  each slot records slot 0's fingerprint and an old store that differs
  from it is the newest (item 6).
- **P5 (closed):** the carry buffer had no checksum and `save` committed
  whatever it was given; garbage would have become the newest slot,
  loaded as defaults and been followed by an erase of the good slot. Now
  the buffer has a CRC, the records are checked before the erase, and
  `select` falls back when the chosen slot's core record does not decode
  (items 5, 6).
- **P4 (half closed):** the boot reports the number of stored values not
  applied. A rename table is left for the first rename.

Still open from that review: P3 (every value is stored, defaults
included), P6 to P8, P10, P11. **P9:** this implementation is for F4
flash only: it programs single 32-bit words and reads torn words. An H7
or G4 cannot program one flash word (256 or 64 bits with ECC) more than
once, and reading a torn word there is a bus fault; such a target needs
whole-word records and an ECC-aware read. Not reachable today (the H7
keeps its parameters in the FRAM, ADR-0033).
