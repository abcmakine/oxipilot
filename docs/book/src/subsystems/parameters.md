# Parameters and storage

Crates: `oxi-params` (table, storage format, two-slot store), `core-autopilot::params`
(the core's table), firmware `params.rs`, `platform-embassy::param_flash`.

## Table

A fixed list of definitions (`ParamDef`: name, default and type, range,
disarmed-only flag, unit, description) and a value array of the same
length: no allocation, `Copy`. The core's table is
`core_autopilot::params::DEFS`, `COUNT` (87) entries; the board adds six
read-only `SERn_ALLOW` after them. Adding one: [Add a parameter](../guides/add-parameter.md). The definitions are the schema, and the
[reference page](../reference/parameters.md) is generated from them.

A change enters the core through `Inputs::params`, so it is in the log and
replay knows the value in effect at every step. It is applied only when
the name is known, the type matches exactly (no silent conversion), the
value is finite and in range, and - for disarmed-only parameters - the
vehicle is disarmed. Otherwise an event says why.

## Storage format

`ParamSet::encode` / `load`: magic `OXP1`, count, entries (16-byte name,
type tag, 4-byte value), CRC-32. Names are stored with values, so a table
that gained or lost parameters still loads what it recognises.

The store holds `param_flash::MAX_LEN` bytes (2048: 97 parameters at 21
bytes each). A table that outgrows it fails the firmware build
(`crates/firmware/src/params.rs`), and a save that cannot be done answers
FAILED; before this check a 49th parameter would have made saving do
nothing while still answering "accepted". The flight-log header carries
the same table and has the same kind of guard
(`oxi_log::MAX_FIRMWARE_FRAME`).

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

STATUSTEXT reports the outcome: loaded, loaded (old format), loaded with
"last Save did not complete", saved and loaded, defaults, store corrupt,
or save failed.

## Two slots: a power cut keeps the old table

ADR-0034. The store is two flash sectors, **slot 0 = sector 10
(`0x080C0000`) and slot 1 = sector 9 (`0x080A0000`)** on the F405. The
numbers are data: the MCU table `mcu/stm32f405.toml` lists every sector
(`[flash]`) and the two the store uses (`[param_store]`, slot 0 first);
the firmware's `build.rs` writes them into `layout.rs` as `PARAM_SLOTS`
and refuses to link if the firmware region of `link/memory.x` (sectors
0-8, 640 KB) reaches one. The logic is `oxi_params::store`, tested on the
host; `platform_embassy::param_flash` is only the F4 flash behind its
`Flash` trait (read a slot, erase a slot, program a word).

A slot is the payload, laid out exactly as the single-slot store was,
then a 16-byte trailer at offset 2560:

| Offset | Content |
|---|---|
| 0 | the core's table (`OXP1` blob, 2048 B kept) |
| 2048 | the OSD settings (same blob format, 512 B kept) |
| 2560 | sequence number |
| 2564 | payload length |
| 2568 | CRC-32 over sequence, length and payload |
| 2572 | magic `OXS1`, programmed last |

A save writes the slot that is not current: erase, payload words (erased
`0xFFFFFFFF` words are skipped), sequence, length, CRC, and the magic
last; then it reads the slot back and checks that it is now the one
chosen. At boot the valid slot with the newest sequence number wins (a
slot is valid when the magic is there and the CRC matches). Wherever
the power goes during a save, the slot that was current is untouched,
so the next boot loads it: the new values are lost, not the old ones.

- **Migration.** With no valid slot, slot 0 is read as a store of the
  single-slot format (F15g): when its first record is a valid table it is
  loaded ("loaded (old format)"). The first Save then writes slot 1 and
  leaves the old store as the fallback; the second Save replaces it.
  A board in the field keeps its parameters across the update.
- **An interrupted save** shows at the next boots as "loaded, last Save
  did not complete" (the other slot is neither valid nor erased) until a
  Save completes. It does not block arming: the values in effect are a
  complete saved table, only not the newest one asked for. After an old
  store it is not reported (sector 9 may hold a former firmware's code).
- **Wear and time.** Each Save erases one sector, alternately, so the
  datasheet's 10 000 cycles per sector give about 20 000 Saves. A boot
  after a Save takes one erase longer, as before; other boots only read
  and check two 2.5 KB slots.
- **Downgrade.** Older firmware reads only sector 10's payload: it loads
  the newest table when that is in slot 0 and the one before it when the
  newest is in slot 1.

Tests (`crates/params/src/store/tests.rs`): a fake flash obeying NOR
rules cuts the power at every erase and every word of a save, leaving
the interrupted word half or partly programmed or the sector partly
erased or randomly set, from every starting state (blank, old store,
old store with leftovers in sector 9, one slot, both slots, two cuts in
a row, the board's 2560-byte payload): the next boot always finds the
old table or the new one.

**Two records in a slot: the core's table and the OSD settings**
(ADR-0027). The OSD settings are a table of the platform's own
(`oxi_osd::settings`, same blob format), not the core's and not in the
log header, at offset `param_flash::MAX_LEN` (2048, 512 B kept) of the
slot. One save writes both (the ground station's Save and the automatic
`THR_HOVER` save); a missing or damaged OSD record loads its defaults and
blocks nothing. The ground station reaches that table as MAVLink
component 157 ([Analog OSD](osd.md)).

**A store fault blocks arming.** When the stored table was corrupt
(defaults in effect) or a save failed (the flash reported an error: the
table saved before it, or defaults when there was none), the values in
effect are not the ones last asked for: `OUTn_FUNC`, `MOT_REV` or the RC
map may be the defaults. The core
then refuses every arm with `PlatformFault` (`Config::platform_fault`)
and the arm refusal reads `params reset to defaults: check, Save` (or
`param save failed: check, Save again`). Recovery without reflashing:

1. Check and correct the parameters in the ground station.
2. Save (`PREFLIGHT_STORAGE` param1 1; accepted while disarmed, the fault
   does not block it).
3. The board resets and writes the table; when the write succeeds the
   boot outcome is "saved and loaded" and the fault is gone. If it fails
   again a flash sector of the store is suspect.
