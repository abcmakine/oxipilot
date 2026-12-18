# Parameters and storage

Crates: `oxi-params` (table, groups and `table!`, storage format, two-slot store), `core-autopilot::params`
(the core's table), firmware `params.rs`, `platform-embassy::param_flash`.

This page describes what the code does today. Two accepted plans change
it and are described apart, at the end, under
[Planned: one store on every board, defaults from the board file](#planned-one-store-on-every-board-defaults-from-the-board-file):
until their stages land, nothing in that section is in the firmware.

## Table

The core's table is `core_autopilot::params::Params` (ADR-0043, since
PM2): a struct of groups, each a struct of typed fields declared beside
the module that reads it, 100 parameters in 21 groups; no allocation,
`Copy`. The control step reads fields (`self.params.rate.rp_p`): no index,
no bounds check, no type test. The platform's parameters are groups of
the same table until PM3 moves them out; the board adds six read-only
`SERn_ALLOW` after them. The MAVLink `param_index` is the position in
`Params::DEFS` for this build (the groups in the `table!`'s order); the
store, the log and every change are keyed by name. The OSD's settings
(component 157) are still a `ParamSet` until PM3. Adding one: [Add a parameter](../guides/add-parameter.md). The definitions are the schema, and the
[reference page](../reference/parameters.md) is generated from them.

A change enters the core through `Inputs::params`, so it is in the log and
replay knows the value in effect at every step. It is applied only when
the name is known, the type matches exactly (no silent conversion), the
value is finite and in range, and - for disarmed-only parameters - the
vehicle is disarmed. Otherwise an event says why.

## Groups and tables (ADR-0043, PM1)

The pieces of ADR-0043 in `oxi-params`: parameters declared beside the
module that reads them, composed into one table at compile time. The
core's table is built with them; `ParamSet` is left only for the OSD's
settings until PM3 removes it.

- **A group** is a plain struct of `f32`, `i32` and `bool` fields written
  with `oxi_params::group!`, one line per field:

  ```rust
  oxi_params::group! {
      /// Rate controller.
      pub struct RateParams in "Rate controller" {
          /// Roll and pitch rate P.
          pub rp_p: f32 = 0.15 as "RATE_RP_P", range 0.01..=0.6;
          /// Motor spin reversed, a bit per output.
          pub mot_rev: i32 = 0 as "MOT_REV", range 0..=255, flags [DISARMED_ONLY];
          /// Fence on.
          pub fence: bool = true as "GF_ENABLE";
      }
  }
  ```

  The full line is `field: TYPE = DEFAULT as "NAME" [, range MIN..=MAX]
  [, unit "UNIT"] [, flags [FLAG, ...]] [, convert CONVERT];`. Default and
  range are literals; a number needs a range, a `bool` has none. The macro
  implements `Group` (`NAME`, `DEFS` in field order, `DEFAULT`, `get` and
  `put` by field index).
- **A definition** (`Def`) is a `ParamDef` (the schema `ParamSet` uses)
  plus the group's name and `Flags`: `DISARMED_ONLY` (sets
  `ParamDef::disarmed_only`), `READ_ONLY` (refused by name with
  `ParamError::ReadOnly`, skipped on load: the owning code writes it),
  `REBOOT_REQUIRED` (for the station), and the vehicle class tags of DL71
  (`MULTIROTOR`, `FIXED_WING`, `ROVER`, `BOAT`; none means every class).
- **A table** is a struct of groups written with `oxi_params::table!`, one
  line per group, optionally behind a `#[cfg(...)]`: a group whose `cfg`
  is off does not exist (no field, no definition). The macro writes
  `COUNT`, `DEFAULT`, the flat definition list in declaration order and a
  name index sorted at compile time, and implements `Table`: `len`,
  `def(i)`, `get(i)`, `index_of` (a binary search), `set(&ParamId, value,
  armed)` with `ParamSet::set`'s rules, and `encode` / `load`, which write
  and read **the same storage image** as `ParamSet` (next section), byte
  for byte.
- **Mistakes fail the build.** A name empty, longer than 16 characters or
  outside `A-Z a-z 0-9 _`, an empty range, a default outside its range and
  two parameters with one name (in a group or across a table's groups) are
  `const` assertions the macros emit.
- **Descriptions** are the fields' `///` comments. They are kept only with
  the crate's `meta` feature (for `paramgen` and the station's metadata);
  without it `ParamDef::doc` is empty, so the vehicle carries no
  description text. The firmware is outside the workspace and does not
  turn it on.
- **The fixture** `crates/params/tests/fixtures/core-table-pm1.oxp` is
  today's core table (100 parameters, format 2) with every value moved off
  its default, as `ParamSet` saved it before the move. It is frozen; a
  test in `crates/core-autopilot/src/params/tests.rs` loads it into the
  composed table and checks every value against the image's entry.

## Storage format

`ParamSet::encode` / `load`: magic `OXP` and the format digit, count,
entries (16-byte name, type tag, 4-byte value), CRC-32. Names are stored
with values, so a table that gained or lost parameters still loads what
it recognises.

**Format version and saved units** (DL69). The magic's last byte is the
storage format (`oxi_params::STORAGE_FORMAT`): `OXP1` until 2026-11-24,
`OXP2` since the PX4 units and encodings. `load` reads both; any other
digit is `BadFormat`. A parameter whose unit or encoding changed carries
in its `ParamDef::convert` how a value from an older format reads now:
`Convert::Remap { before, map }` maps old integers to new ones (an old
value not in the map is skipped and keeps its current value),
`Convert::Linear { before, scale, offset }` rescales a float. An image of
format `before` or newer loads as it is; the next save writes the new
format. So a board's saved table keeps its physical meaning across a
unit change, and the old number is never read in the new unit.

| Parameter | Changed with format | Old value | Loads as |
|---|---|---|---|
| `ARM_POS_REQ` | 2 | 0 (allow, warn), 1 (refuse) | 1, 0 (PX4 `COM_ARM_WO_GPS`) |

A build of format 1 refuses an `OXP2` image (`BadFormat`) and boots on the
defaults: going back to an older firmware after a save loses the saved
table, calibration included.

The store holds `param_flash::MAX_LEN` bytes for the core's table. On the
F4 that is 5120 since DL492: 243 parameters at 21 bytes each, as a plane
image with the neural-network door has 209; 4096 (194) from DL124, 2048
(97) before. The room is a chosen constant, not the sector's size (128 KB):
it costs RAM, as the reset-surviving save buffer carries the whole payload,
and that RAM comes out of the stack (8192 left the F405 under its 32 KB
stack minimum).
The H7's FRAM store keeps 4096: its slots sit at fixed offsets of
`SLOT_LEN`, so a larger record would move them. The image is encoded straight into the reset-surviving save buffer
(`request_save` hands the encoder its room), so no copy of it is made on
a stack. A table that outgrows it fails the firmware build
(`crates/firmware/src/params.rs`), and a save that cannot be done answers
FAILED; before this check a 49th parameter would have made saving do
nothing while still answering "accepted". The flight-log header carries
the same table and has the same kind of guard
(`oxi_log::MAX_FIRMWARE_FRAME`).

Seen on a board (GEPRC F405, 2026-11-25, DL125): a table saved by the
firmware before DL124 loads as "old format", a Save through the
4096-byte record is accepted, and after the restart every value that was
saved reads back unchanged. A unit conversion on load has not been seen
on a board yet: none of that board's saved values needed one.

## Parameters the core writes

Two kinds of value are written into the table by the core itself, never
through storage (ADR-0022): the accelerometer calibration (`ACC_OFF_*`,
`ACC_SCALE_*`, kept by the operator's Save: "accel calibration done: Save
to keep it") and the learned hover thrust (`THR_HOVER`, written at disarm,
see [Control](control.md#hover-thrust-learned-in-flight-adr-0030-adr-0022)). The
core says so with an event (`AccelCalibration`, `HoverThrustLearned`); the
value is in effect at once.

**A learned hover thrust is saved by the operator, or by the board when
`THR_HOVER_SAVE` is 1.** With the default 0 the notice reads `hover thrust
0.612 learned: Save to keep it`, the value stays in effect until power-off
and nothing is erased or restarted on its own (a save erases a flash
sector across a reset; power lost in that moment loses that save, not the
table stored before it).
With 1 the board saves by itself
(`params::gain_save_task` in `crates/firmware/src/params.rs`): 8 s after
the disarm that wrote it, when still disarmed, with no ESC link session
and no log download running, and when the value differs by 2 % or more
from the value loaded at boot, it saves the table across a reset, exactly
as a Save does. The STATUSTEXT reads `hover thrust 0.612 learned: saving,
reboot in 8 s` (without the second part when the change is under 2 %).
Arming within the 8 s drops it; the next disarm writes the value again.
Worth knowing: the save stores the whole table in effect, unsaved
`PARAM_SET` changes included; the board restarts (the USB link drops and a
new log starts); and pulling the power during the save keeps the table
stored before it, as with any Save. Not yet verified on the board.

## On the F405: saving across a reset

The F405 has one flash bank. Erasing a 128 KB sector stalls code fetch
for 1 s typically, 2 s at most (ST's datasheet figure for 32-bit
parallelism; not measured here): the control loop would stop and the
watchdog reset the board in the middle of the erase. So a save is done
across a reset.

**`PARAM_SET` alone is not kept across a reset**: it changes the value
in effect (RAM) only, and the next boot, a plain reboot
(`PREFLIGHT_REBOOT_SHUTDOWN` param1 1) included, loads the stored table
again. To keep a change, save it:

1. `MAV_CMD_PREFLIGHT_STORAGE` with `param1 = 1` (refused while armed).
2. The table in effect is encoded into RAM that survives a reset, and the
   board resets.
3. First thing at boot, before the watchdog and the loop start, the
   slot that is not current is erased and written (below), then the
   newest valid slot is loaded.

STATUSTEXT reports the outcome: loaded, loaded (old format), loaded
(saved by older firmware), loaded with "last Save did not complete",
newest slot unreadable (older loaded), newer format in flash (not
loaded), saved and loaded, defaults, store corrupt, or save failed. On
every other turn of that status slot the board also says how many
stored values were not applied (`params: N stored values not applied`:
a name this firmware does not know, another type, or a value out of
range; those parameters keep their defaults). Nothing renames a
parameter yet: a renamed one is counted there and returns to its
default.

## Two slots: a power cut keeps the old table

ADR-0034. The store is two flash sectors, **slot 0 = sector 10
(`0x080C0000`) and slot 1 = sector 9 (`0x080A0000`)** on the F405. The
numbers are data: the MCU table `mcu/stm32f405.toml` lists every sector
(`[flash]`) and the two the store uses (`[param_store]`, slot 0 first);
the firmware's `build.rs` writes them into `layout.rs` as `PARAM_SLOTS`
and refuses to link if the firmware region of `link/memory.x` (sectors
0-8, 640 KB) reaches one. The logic is `oxi_params::store`, tested on the
host; `platform_embassy::param_flash` is only the F4 flash behind its
`Flash` trait (the program unit, read a slot, erase a slot, program one
unit). The same store runs over every medium (ADR-0050): the F4's flash
and an FRAM program a 4-byte unit, the H7's flash a 32-byte ECC word.

A slot is the payload, laid out today exactly as the single-slot store
was (the core's table, an `OXP1` or `OXP2` blob, at 0 with 5120 B kept on the F4, 4096 on the H7's FRAM; the OSD
settings, same blob format, right after it with 512 B kept; before DL124 2048 and
2048, then 4096 and 512 until DL492), and a trailer at the **end of the slot** (format version 3,
ADR-0050). The trailer describes the slot, so a reader never uses its own
build constants to find anything:

| From the slot's end | Content |
|---|---|
| -44 | payload length |
| -40, -36 | core record: offset, room |
| -32, -28 | OSD record: offset, room |
| -24 | slot 0's fingerprint when this slot was committed (FNV-1a of its first 2560 B) |
| -20 | trailer length: 48 with a 4-byte unit, 96 with a 32-byte one |
| -16 | CRC-32 over payload, the words above, sequence and version |
| -12 | sequence number |
| -8 | format version (3) |
| -4 | magic `OXPS`, programmed last: the commit |
| -(trailer length) | open mark `OPEN`, in a unit of its own, programmed first |

The 44 bytes of words are rounded up to whole units (the rest stays
`0xFF`), and the open mark has a unit of its own below them, because a
unit is programmed once: with the H7's 32-byte word the open mark, the
body and the commit are three separate units; with a 4-byte unit the
trailer is 48 B, as before. The sequence, version and magic stay where
they are in every version.

**Format 2** (written up to ADR-0050) is read, never written: the same
words one place lower (-48 payload length .. -24 trailer length, -20 CRC)
with the open mark at -16. A table stored in format 2 (the GEPRC's flash,
the Cube's FRAM) loads at boot; the next save writes the other slot in
format 3 and keeps the format-2 slot as the fallback; the save after that
replaces it. A firmware that reads only format 2, flashed back after
such a save, finds "newer format in flash, not loaded" and refuses arming
until a Save.

A save first checks the records, before anything is erased: the core
record must decode and the OSD record must decode or be empty. Then it
writes the slot that is not current: erase (skipped when the slot
already reads erased), open mark, payload units (units all `0xFF` are
skipped), the trailer units in address order, the commit unit last; then it reads the slot back
and checks that it is now the one chosen. The sequence number is one
past the newest found in either slot. At boot the newest valid slot
(magic, version 3 or 2, places inside the slot, CRC) whose core record
decodes wins; when a newer one is passed over because its record does
not decode, the boot says "newest slot unreadable, older loaded".
Wherever the power goes during a save, the slot that was current is
untouched, so the next boot loads it: the new values are lost, not the
old ones. The RAM buffer that carries the Save across the reset has its
own CRC; one that does not check is a failed save and nothing is
erased.

- **Migration.** Slot 0 without a trailer and without the open mark is
  read as a store of the single-slot format (F15g, records at 0 and
  2048): when its core record is valid it is loaded ("loaded (old
  format)"). The first Save then writes slot 1 and leaves the old store
  as the fallback; the second Save replaces it. A board in the field
  keeps its parameters across the update.
- **Downgrade, Save, upgrade.** Older firmware reads only sector 10's
  payload: it loads the newest table when that is in slot 0 and the one
  before it when the newest is in slot 1. A Save under the older firmware
  rewrites sector 10 without a trailer. After the upgrade that store
  differs from the fingerprint the newest slot recorded, so it is the
  newest state and loads ("loaded (saved by older firmware)"); the next
  Save goes to slot 1 and keeps it as the fallback. Only when the older
  firmware saved exactly the bytes slot 0 held when the newest slot was
  written does the newest slot win (the two cannot be told apart).
- **Another table capacity.** A firmware with a larger table or other
  record rooms reads both slots, since the trailer says where the
  records are; its own Save writes its own layout.
- **A newer format** (a slot of version 4 or later, from newer firmware,
  with a newer sequence number) is not loaded and is reported as "newer
  format in flash, not loaded"; arming is refused, as for a store fault.
  The automatic `THR_HOVER` save never erases it; the operator's Save
  does, and numbers its slot past it.
- **An interrupted save** shows at the next boots as "loaded, last Save
  did not complete" (the other slot has the open mark but no commit,
  does not read at all because a cut left an ECC word torn, or is neither
  valid nor erased) until a Save completes. It does not block
  arming: the values in effect are a complete saved table, only not the
  newest one asked for. Leftovers of a former firmware in sector 9 are
  not reported.
- **Wear and time.** Each Save erases one sector, alternately, so the
  datasheet's 10 000 cycles per sector give about 20 000 Saves. A boot
  after a Save takes one erase longer, as before; other boots only read
  and check the two slots' payloads (2.5 KB each) and slot 0's first
  2560 B.
- **Any program unit.** The store programs the medium's unit (a power
  of two from 4 to 32 bytes) and never programs one twice. A medium that
  cannot read a torn unit (the H7's ECC word) reports the slot as
  unreadable, and the store takes it as a save that did not complete,
  never a fault. The H7's internal flash as a medium comes with ADR-0050
  PS3; until then the H7 keeps its parameters in the board's FRAM
  ([below](#on-the-h7-the-fram)).
- **Background erase** (`store::erase_spare`, ADR-0050). On a medium
  whose erase does not stall the loop, the slot the next save writes can
  be erased ahead of time, so the save only programs. It never erases
  another program's data, a newer format or an old single-slot store
  (those only the operator's Save replaces), and erasing an older slot of
  ours gives up the fallback to it. The firmware calls it from PS3 on.

Tests (`crates/params/src/store/tests.rs` and `store/tests/`, one file per topic): a fake medium obeying NOR
rules, with a 4- or 32-byte unit and with or without ECC (a torn unit
does not read), cuts the power at every erase and every unit of a save, leaving
the interrupted word half or partly programmed or the sector partly
erased or randomly set, from every starting state (blank, old store,
old store with leftovers in sector 9, one slot, both slots, after the
migration, two cuts in a row, the board's 2560-byte payload): the next
boot always finds the old table or the new one. Also: a store written
with one record layout read by a build with another (both directions);
Save under older firmware in every slot arrangement, with every cut of
the following Save and of the older firmware's own save; a newer format
kept by the automatic save and replaced by the operator's; a slot with
a valid trailer and a broken record; a garbage carry-over buffer (every
byte and every header field); format 3's marks at their places for every
unit and the commit as the last operation; a format-2 store loading and
migrating, with every cut of the first save after it; a torn ECC word
read as an incomplete save; every cut of the background erase.

**Two records in a slot: the core's table and the OSD settings**
(ADR-0027). The OSD settings are a table of the platform's own
(`oxi_osd::settings`, same blob format), not the core's and not in the
log header, written at offset `param_flash::MAX_LEN` (5120 on the F4, 4096 on the H7; 512 B kept)
of the slot and read from wherever the slot's trailer places it. One
save writes both (the ground station's Save and the automatic
`THR_HOVER` save); a missing or damaged OSD record loads its defaults and
blocks nothing. The ground station reaches that table as MAVLink
component 157 ([Analog OSD](osd.md)).

**A store fault blocks arming.** When the stored table was corrupt
(defaults in effect), a save failed (the flash reported an error, the
records did not check, or the carry-over buffer did not: the table saved
before it, or defaults when there was none), or a newer format is in
flash, the values in effect are not the ones last asked for:
`OUTn_FUNC`, `MOT_REV` or the RC map may be the defaults. The core
then refuses every arm with `PlatformFault` (`Config::platform_fault`)
and the arm refusal reads `params reset to defaults: check, Save` (or
`param save failed: check, Save again`, or `params of newer firmware:
check, Save`). Recovery without reflashing:

1. Check and correct the parameters in the ground station.
2. Save (`PREFLIGHT_STORAGE` param1 1; accepted while disarmed, the fault
   does not block it).
3. The board resets and writes the table; when the write succeeds the
   boot outcome is "saved and loaded" and the fault is gone. If it fails
   again a flash sector of the store is suspect.

## On the H7: the FRAM

The H7 MCU tables have no `[param_store]`: the Cube keeps its
parameters in the FRAM on SPI2 (`[storage.params] kind = "fram"` in
`boards/cube-orange.toml`), as PX4 does on that board (DL306). The
store is the same: the two slots, the trailer, the record layout and the
save across a reset of `oxi_params::store`, so the boot lines, the arm
refusals and the recovery above are the same on both families.

- **The chip.** `oxi_drivers::fram` reads the device id (`0x9F`) and
  takes the size from it: Cypress/Infineon FM25V (the Cube's FM25V02A,
  32 KB) and Fujitsu MB85RS. Nothing else is taken for an FRAM. The
  bus starts at the fastest clock at or under 30 MHz (PX4's start;
  25 MHz from the 100 MHz kernel clock) and halves after every failed
  id read, down to 3 MHz. A `size` in the board file can only make the
  store smaller than the chip.
- **Where.** Slot 0 at the chip's first byte, slot 1 right after it
  (4656 B each: payload and trailer), so 9312 B of a 32 KB chip are
  used. A chip too small for two slots is no store.
- **When.** The FRAM is found after the clocks and the board's rails are
  up (`store_h7::attach`), then the parameters load (`params::boot`),
  still before the watchdog and the control loop. A Save is written at
  once, on the I/O executor that received it, and the board then resets
  (DL309), so a parameter taken at boot (`BRD_*`, ADR-0045) applies after
  the Save's restart. Nothing is carried across the reset: the Cube's own
  bootloader runs first after every reset and RAM is not guaranteed to
  survive it (the first bench Save, carried in RAM as on the F4, was
  lost that way). The control step runs in its timer interrupt above the
  I/O executor and feeds the watchdog; SPI2 carries only the FRAM. A
  write that fails does not reset: the boot line turns to `params: SAVE
  FAILED, stored table kept` and arming is refused until a Save
  succeeds.
- **Power-safe.** An FRAM byte is written when its command completes
  and needs no erase; the store's "erase" writes `0xFF` over the slot.
  Every write is read back from the chip into the RAM copy the store
  logic reads, and a byte the chip did not keep (write-protected, a bus
  fault) fails the save as a flash error does: the slot saved before
  stays current.
- **No FRAM.** Without an FRAM entry in the board image, or when the id
  read names no known chip, the board runs on its defaults, as before,
  and a Save is refused (`MAV_RESULT_FAILED`). The second parameter
  status line names the store and what each slot held at boot,
  `params: FRAM 32KB 25MHz A:ok#3 B:old#2` (`ok#n`: loaded, sequence
  n; `old#n`: a committed slot not loaded; `empty`; `cut`: a save that
  did not complete; `other`: another autopilot's data), or why there is
  none (`params: no FRAM found (id byte 0x..)`,
  `params: FRAM bus not set up`, `params: no store in the board image`,
  `params: FRAM of N B too small`, `params: FRAM read failed`).
- **Another autopilot's data.** A Cube that ran ArduPilot or PX4 holds
  their parameters in the same chip. Our first Save overwrites its first
  9312 B: keep the previous autopilot's parameter file before saving
  (ADR-0033 BC7e, bench step B1). The boot only reads the chip; a slot
  holding another program's data (`other` in the status line) is
  written only by the operator's Save, never by the automatic hover save
  (DL310). Foreign data loads as "nothing stored", and a foreign slot
  beside a loaded one is not taken for a cut save: the boot line is
  `params: loaded from FRAM`.

Tests (`crates/drivers/src/fram/tests.rs`): ids of the FM25V02A,
FM25V10, MB85RS256B and MB85RS1MT (size, address bytes) and of no chip,
a NOR flash and unknown densities; a write sends its own write enable;
three address bytes above 64 KB; nothing past the chip; the store on a
simulated chip that loses power after any byte of a save: the next boot
loads the old table or the new one, never anything else; a chip that
keeps no write fails the save and keeps the old table; foreign data loads
as nothing stored; the status line tells an empty, a loaded, an older, a
cut and a foreign slot apart.

## Planned: one store on every board, defaults from the board file

**Plan, not code yet.** ADR-0050 (the store) and ADR-0051 (the
defaults), both Proposed on 2026-12-01 with their questions answered by
the owner. Of ADR-0050 only stage PS1 is in the code (the program unit,
format 3 written, format 2 read, `erase_spare`; described above); every
other line of this section waits for its stage, named in brackets.

**One store, the medium chosen by data** (ADR-0050).

- The board file's `[storage.params]` names the medium (`fram` today,
  `nor` later, `internal` for the MCU table's sectors); a board file that
  names none gets the MCU table's `[param_store]`; neither: no store, the
  board flies on its defaults and a Save is refused [PS2].
- The H743 and H757 tables get `[param_store] sectors = [15, 14]` (bank
  2), so the Kakute H7 saves to its internal flash; the Cube stays on its
  FRAM because its board file names it [PS3].
- When a save is written follows from the MCU table: a store in the bank
  the code runs from (F405, ESP32) is saved across a reset, as above; a
  store in another bank, an FRAM or a NOR flash is written at once, then
  the board resets [PS2, PS3]. On those media the slot the next save
  writes is erased in the background after boot and after each save, so
  a save only programs [PS3].
- Nothing but the store erases its sectors: OxiBoot's updates leave them
  alone and `boardlint` refuses a layout where a boot region overlaps
  them [PS4]. SPI NOR and the ESP32's flash come when a board needs them
  [PS5].
- What is stored today is kept: the GEPRC's sectors 10 and 9 and the
  Cube's FRAM slots stay where they are; their format-2 tables load, and
  the next save writes format 3 (in the code since PS1).

**Defaults from the board file** (ADR-0051).

- A board file may carry `[params]`, one `NAME = value` per line with a
  source comment, compiled into that board's firmware; an unknown name, a
  wrong type, a value out of range, a read-only parameter or a repeated
  name refuses the board in the firmware build and in `paramgen` [BD2].
- Precedence: the firmware's default, then the board's, then the stored
  value. A Save writes only the values that differ from the board's
  default (record `OXP3`), so a default improved later reaches every
  parameter the user never changed [BD1]. A record of today (`OXP2`,
  every value) loads with its values equal to the firmware default
  dropped, so those follow the board; the boot says how many [BD1].
- The record also keeps the defaults it was saved against; when they
  changed, the boot says `params: N board defaults changed since the last
  Save` until the next Save [BD1].
- `MAV_CMD_PREFLIGHT_STORAGE` param1 = 2 resets to the board's defaults
  (disarmed only); the table before it stays in the other slot until the
  next Save [BD3]. A learned `THR_HOVER` is a stored value; the board's
  `THR_HOVER` is its starting point.
- Safety-related parameters (arming checks, failsafes, geofence, kill
  switch) may be set by a board file, but their groups carry
  `Flags::SAFETY` and each such line must be listed with its reason on
  the board's bench page; the `docs` gate checks it [BD1, BD2].
- `parameters.json` carries the board's default and OxiDeck shows only
  that one; `reference/board-defaults.md` lists, per board, the firmware
  default beside the board's value [BD2, BD5]. The GEPRC F405 HD gets its
  5-inch values once its second flight confirms them [BD4].
