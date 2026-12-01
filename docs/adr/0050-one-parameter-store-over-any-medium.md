<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0050: One parameter store over any storage medium, chosen by data

**Status:** Proposed (2026-12-01), by a worker session for the
coordinator; decision-log row DL-new-adr0050. A plan with no code change; stages
PS1..PS5 below. Open questions decided by the coordinator for the
owner on 2026-12-01 ("change cost is very low now"; the balance between
hobby ease and industrial rigour) and written into the Decision.
Amends ADR-0034 (the store's `Flash` trait gains a program unit; slot
format 3, written on every medium, format 2 read only) and DL306..DL310 (the FRAM stays, as one medium among several).
Absorbs ADR-0033's stage FC5 ("the parameter store by the board") into
PS2. Touches ADR-0042 (OxiBoot never erases the store's sectors) and
ADR-0049 (the gates already loop over every board file). ADR-0051 (defaults from the board file) builds on this store: its
record `OXP3` holds only the user's changes and travels inside this
ADR's slot format 3.

## Context

The owner, 2026-12-01: parameter saving has to be standardised, one
logic for it. The bench fact behind it: on the Holybro Kakute H7 v1.5 a
Save fails with `params: no store in the board image`. The board has no
FRAM, and the H7 firmware stores parameters only in an SPI FRAM.

Today the medium is chosen by the **chip family**, at compile time:

- `platform-embassy/src/lib.rs` swaps `param_flash.rs` (F4) for
  `h7/param_flash.rs` (H7) with a `#[path]` attribute on the `stm32h7`
  feature.
- The F4 module writes two internal flash sectors that the MCU table
  names (`mcu/stm32f405.toml` `[param_store] sectors = [10, 9]`). One
  bank: an erase stalls every fetch from flash for up to 2 s, so a Save
  goes **across a reset** (the records are carried in RAM that survives
  it and written first thing at boot, before the watchdog and the loop;
  ADR-0034 item 8).
- The H7 module writes the board's SPI FRAM (`[storage.params] kind =
  "fram"`, DL306), at once on the I/O executor, then resets (DL309: the
  Cube's own bootloader does not keep RAM across a reset, so nothing is
  carried). An H7 board without an FRAM has no store at all.
- Both use the same store logic, `oxi_params::store` (two slots, a
  48-byte trailer at the slot's end, the open mark first, the magic last,
  host-tested against a power cut after any erase or word; ADR-0034).

So the logic is already one; what is not one is the choice of the medium
and the timing of a save. ADR-0033's family audit (DL364) found the same
thing: `param_flash` is "a board feature dressed as a chip-family
difference" (an F4 board with an FRAM cannot use it, an H7 board without
one has none), and planned FC5 to split it. That stage was not started.

What the tables already say:

- `mcu/stm32h743.toml` `[boot_layout]` reserves `params = [15, 14]`
  (bank 2, sectors 7 and 6 of that bank, 128 KB each) that nothing uses.
  Its comment says why it is not a `[param_store]`: the firmware's build
  script would then move the Cube's store to flash.
- Every MCU table's `[flash]` gives `program_bytes` (F405 4, H7 32,
  ESP32 4), `ecc`, and on the H7 `rww_banks = 2` with the bank of every
  sector. The firmware's slot A is in bank 1 (`slot_a = [1..5]`).
- `boards/*.toml`: the Cube Orange and Orange+ name `[storage.params]
  kind = "fram"`; the GEPRC F405, the example F405, the Crazyflie and the
  Kakute H7 name nothing. `crates/board` knows one storage kind,
  `"fram"` (`STORAGE_KINDS`, S1 record `S1_STORAGE`).

### H7 internal flash facts relied on

From the author's knowledge of ST RM0433 and DS12110 and from
`mcu/family/stm32h7.toml` (`verified = false` there), not compared with
the documents in this session; ADR-0033 lists the same register facts:

- Two banks of 1 MB, eight 128 KB sectors each. **Read while write**: an
  erase or a program in one bank does not stall code fetched from the
  other. An access to the bank being erased waits until the erase ends.
- A sector erase takes seconds (about 2 s typical, about 4 s worst case,
  to be measured on the bench). Endurance 10 000 cycles per sector.
- Programming is by **flash word: 32 bytes plus ECC**. A flash word is
  programmed once between erases; writing it again (to add a mark) is
  not allowed. A program cut by a power loss can leave a flash word
  whose ECC does not check: reading it is a double ECC error, which the
  bus reports as an error (a fault, unless the read is guarded).
- The erase command names the bank and the sector inside it (`SNB`
  0..7), so table sector 14 is bank 2, sector 6.

### PX4 (the behaviour reference)

PX4 picks the backend per board at build time: a board whose
`board_config.h` defines `FLASH_BASED_PARAMS` (43 boards) gives a sector
map in its `init.c` and keeps its parameters in internal flash; the other
boards use a file on an FRAM or SD partition. The Kakute H7 uses one
sector, bank 2 sector 15 (`0x081E0000`, 128 KB). PX4's flash store is a
log in that one sector, written at run time under a lock, each record
starting on a flash row. Taken from it: the medium is the board's
choice, the Kakute's sector, and a run-time save where the medium allows
it. Not taken: one sector (a cut during its compaction loses the table;
ADR-0034 chose two slots for that reason).

## Decision (proposed)

1. **One store logic, interchangeable media.** The store stays
   `oxi_params::store`: two slots, the trailer at the slot's end, the
   open mark first and the commit last, the same record layout, the same
   boot selection and outcomes (ADR-0034 items 4-8, DL310's rule that an
   automatic save never overwrites a slot holding another program's
   data). A **medium** is anything that implements `store::Flash`: read
   a slot, erase a slot, program one unit. Media today and planned:

   | Medium | Board file | Program unit | Erase | Save |
   |---|---|---|---|---|
   | internal flash, store in the code's bank (F405, ESP32) | none (the MCU table's `[param_store]`) | `program_bytes` (4) | sector, up to 2 s, stalls all code | across a reset |
   | internal flash, store in another bank (H743, H757) | none (the MCU table's `[param_store]`) | `program_bytes` (32) | sector, seconds, stalls nothing in the other bank | at once, then reset |
   | SPI FRAM (Cube) | `kind = "fram"`, `bus`, `cs` | 1 (kept as 4) | none (the store writes `0xFF`) | at once, then reset |
   | SPI NOR flash (later) | `kind = "nor"`, `bus`, `cs` | 1 (kept as 4) | 4 KB sector, tens to hundreds of ms | at once, then reset |

   The store never asks which family or which board it runs on.

2. **The medium is chosen by data, the board file first.** A board
   file's `[storage.params]` names the medium (`kind = "fram"` today,
   `"nor"` later, `"internal"` for the MCU table's sectors). A board
   that has an FRAM may still name `"internal"` (decided 2026-12-01),
   behind item 8's overlap check; the Cube's board file keeps its FRAM. A board
   file that names none gets the MCU table's `[param_store]` (internal
   flash). Neither: no store; the board flies on its defaults, a Save is
   refused and the second parameter status line says so (DL308's rule,
   now for every family). The firmware's `build.rs` reads the board file
   and the MCU table, as it does for `oxi_traffic` (DL321): a medium that
   brings a driver (FRAM, NOR) is compiled in by a cfg derived from the
   board file (`oxi_fram`, as FC5 planned), the internal flash of the
   chip is the family's code in `platform-embassy` (ADR-0033 Decision 1:
   a chip difference behind one function per family). One medium per
   board; no fallback from one medium to another at run time.

3. **The H7 tables get a `[param_store]`.** `params = [15, 14]` moves
   from `[boot_layout]` to `[param_store] sectors = [15, 14]` in
   `mcu/stm32h743.toml` (and the H757's matching sectors), slot 0 in
   sector 15 where PX4 keeps the Kakute's parameters. The Cube is not
   moved: its board file names the FRAM, and the board file wins (its
   shipped bootloader also erases bank 2 on every upload, ADR-0033
   question 2, which rules internal flash out for it).

4. **When a save is written is decided by the medium's data, not the
   family.** `build.rs` computes it from the MCU table: internal flash
   whose store sectors are in the bank the firmware runs from (one bank,
   or `rww_banks` absent) **stalls the code** and is saved **across a
   reset** (ADR-0034 item 8, unchanged: the carried records are written
   before the watchdog and the loop start); internal flash in another
   bank, an FRAM and a NOR flash stall nothing and are saved **at once**
   on the I/O executor that received the Save, which waits for the erase
   by polling the busy flag between timer awaits (the other I/O tasks run
   meanwhile), then the board resets (DL309). A save that fails does not
   reset: `params: SAVE FAILED, stored table kept`, arming refused until
   a Save succeeds (DL309). In both cases the board resets after a
   successful save, so a parameter read at boot (`BRD_*`, ADR-0045)
   applies the same way on every board.

   **A save is fast where the medium allows it** (decided 2026-12-01):
   on a medium whose erase does not stall the loop (the H7 store in the
   other bank, an FRAM, a NOR flash), the spare slot (the one a save
   would write) is erased in the background on the I/O executor after
   boot and after each save, so a save only programs, then resets. The
   store skips the erase when the target slot reads fully erased; a slot
   that is not (the background erase not finished or cut) is erased by
   the save itself, so the result is the same, only slower. Where the
   erase would stall the loop (the store in the code's bank: F405,
   ESP32) nothing is erased in the background and the save goes across
   the reset as today. PS3 measures the H7 erase time and the worst loop
   step during it.

5. **What the control step may see: nothing.** The step never reads the
   store (the table is in RAM, loaded at boot); the store's code runs at
   boot or on the I/O executor; a run-time save touches only a bank or a
   bus the step does not use (the H7 store's bank 2 holds no code the
   step runs; the FRAM's or NOR's SPI bus is the board's to keep free of
   the step's sensors, checked by `boardlint` when a medium shares a bus
   with an IMU). No stage of this plan is expected to move a board's
   `hotpath` baseline; a stage that does says why in its PR.

6. **One write format everywhere: format 3, the unit a parameter.**
   `store::Flash` gains the medium's program unit `U` (`program_bytes`
   from the MCU table for internal flash: 4 on the F405, 32 on the H7; 4
   for FRAM and NOR) and programs one unit at a time; a unit is
   programmed once between erases. Format 2 cannot be written with a
   32-byte unit (its open mark at -16 and its magic at -4 share one
   unit), so **format 3 is the only format written, on every medium**,
   and format 2 is **read only** (decided by the coordinator for the
   owner, 2026-12-01: one write path, not two). Format 3's trailer:

   - the **commit unit** is the slot's last `U` bytes and holds the magic
     at -4; the words at -8 (version, 3), -12 (sequence) and -16 (CRC)
     share it when `U` is 16 or more, and are units of their own,
     programmed before the magic, when `U` is 4 or 8;
   - the **body** words, at fixed places from the end: -20 trailer
     length, -24 slot 0's fingerprint, -28/-32 OSD record room/offset,
     -36/-40 core record room/offset, -44 payload length, -48 the unit
     the slot was written with; the body is rounded up to whole units
     (`round_up(48, U)`, unused bytes left `0xFF`);
   - the **open mark** in a unit of its own just below the body, at
     -(trailer length), programmed first; trailer length is
     `round_up(48, U) + U` (52 B with a 4-byte unit, 96 B with 32);
   - the CRC-32 covers the payload, the body bytes up to -20 and the
     sequence and version words.

   The order is the one ADR-0034 tests: open mark, payload units (a unit
   all `0xFF` left erased), body units, the words before the commit when
   they have units of their own, the commit unit last. With a 4-byte unit
   this is format 2's order with the CRC moved from -20 to -16 and the
   open mark moved below the body; with a 32-byte unit every mark has its
   own unit. Magic, version and sequence keep their format-2 places, so
   ADR-0034 item 6a still recognises a slot of a version it does not
   know. A reader takes the unit and the record places from the slot,
   never from the medium.

   **Migration on the same medium:** a slot in format 2 (the GEPRC's
   internal flash, the Cube's FRAM) or the F15g single-slot layout loads
   at boot as before; the next save writes the other slot in format 3,
   and from then on the newest slot is format 3. Nothing stored is lost:
   until that save the format-2 slot stays current. A downgrade to a
   firmware that reads only format 2 after such a save meets "newer format
   in flash, not loaded" (ADR-0034 item 6a) and refuses arming until a
   Save; that is the cost of one write path.

7. **A torn unit is an invalid slot, never a fault.** A medium whose
   cut program can leave an unreadable unit (`ecc = true` in the MCU
   table: the H7) reads its slots at boot through a guarded read: a
   double ECC error marks the slot unreadable, and the store treats it as
   a slot with no valid commit. How the guard is built (the flash's ECC
   status checked per unit, the bus fault caught for that one read) is
   PS3's, tested on the bench with a cut save. After a run-time write the
   medium invalidates the data cache over the slot before reading it
   back.

8. **No writer erases the store's sectors but the store.** OxiBoot's
   update path and any erase of a firmware slot leave `[param_store]`'s
   sectors alone; `boardlint` refuses an MCU layout where a boot region
   (`oxiboot`, `slot_a`, `slot_b`, `board_image`, `boot_record`, `spare`)
   overlaps the store's sectors. One flash operation per bank at a time:
   the store's save and a firmware update in the same bank are never in
   flight together (a Save is refused while an update writes, and the
   reverse).

9. **Migration: nothing stored is lost.**
   - **GEPRC F405** (internal flash, sectors 10 and 9, format 2): its
     board file names nothing, so the MCU table's sectors stay its store,
     unit 4. Its format-2 table loads after every stage; its next save
     writes format 3 (item 6).
   - **Cube Orange** (FRAM, slots at bytes 0 and 4656, format 2): its
     board file names the FRAM, so it stays there, at the same places,
     unit 4. As the GEPRC: format 2 loads, the next save writes format 3.
   - **Kakute H7** (nothing of ours stored): sectors 15 and 14 may hold
     another autopilot's data (PX4 keeps its parameters in sector 15).
     It loads as "nothing stored", and only the operator's Save writes
     over it, never the automatic hover save (DL310's rule, which this
     ADR makes the store's, on every medium). Keep the previous
     autopilot's parameter file before the first Save, as on the Cube.
   - **A board whose medium changes** (a board file that adds an FRAM
     later, or names another kind): the parameters in the old medium are
     not imported (decided 2026-12-01); the boot says "nothing stored"
     and the status line names the new medium. This is distinct from the
     format migration of item 6, which happens on the same medium.
   - **Downgrade**: before the first save of the new firmware an older
     firmware reads the format-2 table as before; after it, item 6's
     "newer format" refusal applies.

## Stages

One worker session per stage, one PR each. Every stage updates book
`subsystems/parameters.md` and adds its decision-log row. "Held" means
the board's `hotpath` baseline unchanged and its size within a few
hundred bytes. The coordinator benches before the merge (DL303).

| Stage | Area and files | Gates | Bench |
|---|---|---|---|
| **PS1** the program unit and format 3 (host only) | Core: `crates/params/src/store.rs` and `store/tests.rs` (the unit in `Flash`; format 3 written, format 2 and F15g read; a torn unit read as an unreadable slot; the save skips the erase of a target that reads erased, and `erase_spare` for item 4's background erase); the F4 and FRAM `Flash` implementations pass unit 4 | `core`, `quick`, then `firmware` (the F405 and Cube builds held) | GEPRC and Cube: a format-2 table stored before the update loads after it; change, Save (now format 3), power off and on, kept |
| **PS2** the medium by the board (absorbs FC5) | Firmware and platform: the FRAM out of `platform-embassy/src/h7/param_flash.rs` into a family-independent `param_fram.rs`; a family-independent `param_store.rs` (the medium, its save timing from `build.rs`'s constants); `firmware/build.rs` (medium from `[storage.params]` or `[param_store]`, `oxi_fram`, the save timing); `store_h7.rs` renamed `store.rs`, `params.rs`, `main.rs`, `tasks.toml`; Boards: `crates/board` `STORAGE_KINDS` gains `"internal"` | `firmware` | As PS1 on GEPRC and Cube (no behaviour change); the Kakute still says "no store", now from the MCU table having none |
| **PS3** H7 internal flash and the background erase | Platform: `platform-embassy/src/h7/param_flash.rs` becomes the H7 internal flash medium (bank and `SNB` from the sector, 32-byte program, busy wait with timer awaits, cache invalidate, ECC-guarded boot read); the spare slot's background erase after boot and after a save (item 4) on the media that do not stall, the FRAM included; Boards: `mcu/stm32h743.toml`, `mcu/stm32h757.toml` (`[param_store]`, `params` out of `[boot_layout]`) | `firmware`, `boards` | Kakute: change, Save, the board resets, power off and on, kept; the erase time measured, and the worst step on the link during the background erase and a Save as before (the erase in bank 2 does not stall the step); USB pulled during a Save's erase and during its program: the next boot loads the old or the new table, no fault; Save refused while armed. Cube: still the FRAM, PS1's check |
| **PS4** nobody else erases the store | Bootloader: `crates/oxiboot` (its update writes skip `[param_store]` sectors; a Save and an update never in flight together); Boards: `tools/boardlint` (overlap of a boot region with the store refused) | `boot`, `boards` | Kakute: a stored table survives a firmware update through OxiBoot. GEPRC: the same |
| **PS5** (when a board needs it) SPI NOR, ESP32 flash | Platform and drivers: a NOR medium (`kind = "nor"`, JEDEC id, 4 KB sectors) beside the FRAM; the ESP32's flash medium (code from the same flash: across a reset, as the F405) | `firmware` | The board that brings it |

PS1 comes first (the trait PS2 and PS3 implement). PS2 before PS3 (PS3
fills the medium PS2 makes room for). PS4 is independent of PS2 and PS3
(other files: OxiBoot and `boardlint`) but lands before the Kakute is
updated through OxiBoot with a table stored. PS5 is not scheduled.

## Consequences

- Every board saves its parameters, or says why it cannot, from its board
  file and its MCU table alone; a new board with internal flash needs no
  line of storage configuration, and a new medium is a driver plus a
  `kind`.
- The family `#[path]` swap of `param_flash` ends; FC5 is done by PS2.
- The H7 store costs two 128 KB sectors of bank 2 (`slot_b` keeps its
  six). 10 000 erase cycles per sector and one erase per Save give about
  20 000 Saves, automatic hover saves included.
- A Save on the H7 internal flash takes seconds before the reset
  (the erase); the operator sees the reset later than on the Cube.
- One write path (format 3) on every medium; format 2 and F15g are
  kept as readers only, for the tables on boards today. A downgrade after
  the first new save meets the "newer format" refusal.
- An ECC-guarded read is new `unsafe`-adjacent platform code (ADR-0032:
  `SAFETY` notes, the `unsafe` gate).

## Alternatives and why they were rejected

- **Keep the medium per family** (F4 flash, H7 FRAM): leaves the Kakute
  and any FRAM-less H7 without a store, and an F4 board with an FRAM
  unable to use it; it is the board-specific branching the owner's rule
  forbids (DL364 found it).
- **An external FRAM required on H7 boards**: the Kakute has none, and a
  hobby board without one would be left on the ground.
- **PX4's one-sector log store**: a cut while the sector is compacted
  loses the table; ADR-0034 already chose two slots and tests every cut.
- **A file system on the medium** (a log-structured flash file system):
  a dependency and more code and RAM than five kilobytes of records need;
  the SD card (logs) is another question (ADR-0033).
- **Probing at run time** (try the FRAM, else internal flash): a missing
  or failed chip would move the parameters silently, and a Save would
  write where the operator does not expect; on the Cube internal flash is
  erased by its bootloader's uploads.
- **Mirroring two media**: two truths to reconcile at every boot for no
  failure the two-slot store does not already cover.
- **Run-time save on the F405 too** (the step and its vectors run from
  RAM during the erase): a large change to the F4 memory layout for a
  save done a few times per flight at most; ADR-0022 and ADR-0034 keep
  the reset.
- **Format 2 on the H7 with the open mark dropped**: the open mark tells
  a cut save of ours from another program's data (DL310); format 3 keeps
  it in its own unit instead.
- **Format 2 written where the unit is 4, format 3 only on the H7**: two
  write paths to test and keep; the owner chose one (2026-12-01).
- **Importing the old medium's table when a board's medium changes**:
  a rare event that two drivers in one image would pay for on every
  board.
- **Erasing at save time on every medium**: seconds of waiting on the
  H7 for no reason where the erase can run in the background.

## Open questions

None left: the three questions of the first draft (internal flash on a
board with an FRAM, importing a table after a medium change, the H7's
slow save) are decided in items 2, 9 and 4, together with the single
write format of item 6.
