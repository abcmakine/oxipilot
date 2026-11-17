# Parameters and storage

Crates: `oxi-params` (table and storage format), `core-autopilot::params`
(the core's table), firmware `params.rs`, `platform-embassy::param_flash`.

## Table

A fixed list of definitions (`ParamDef`: name, default and type, range,
disarmed-only flag, unit, description) and a value array of the same
length: no allocation, `Copy`. The core's table is
`core_autopilot::params::DEFS`, `COUNT` (66) entries; the board adds six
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

## On the F405: saving across a reset

The F405 has one flash bank. Erasing the 128 KB parameter sector stalls
code fetch for 1-2 s: the control loop would stop and the watchdog reset
the board in the middle of the erase. So a save is done across a reset.

**`PARAM_SET` alone is not kept across a reset**: it changes the value
in effect (RAM) only, and the next boot, a plain reboot
(`PREFLIGHT_REBOOT_SHUTDOWN` param1 1) included, loads the stored table
again. To keep a change, save it:

1. `MAV_CMD_PREFLIGHT_STORAGE` with `param1 = 1` (refused while armed).
2. The table in effect is encoded into RAM that survives a reset, and the
   board resets.
3. First thing at boot, before the watchdog and the loop start, the
   sector is erased and written, then loaded.

STATUSTEXT reports the outcome: loaded, saved and loaded, defaults, store
corrupt, or save failed.

**A store fault blocks arming.** When the stored table was corrupt
(defaults in effect) or a save failed (the old table, or defaults when the
erase already removed it), the values in effect are not the ones last
saved: `OUTn_FUNC`, `MOT_REV` or the RC map may be the defaults. The core
then refuses every arm with `PlatformFault` (`Config::platform_fault`)
and the arm refusal reads `params reset to defaults: check, Save` (or
`param save failed: check, Save again`). Recovery without reflashing:

1. Check and correct the parameters in the ground station.
2. Save (`PREFLIGHT_STORAGE` param1 1; accepted while disarmed, the fault
   does not block it).
3. The board resets and writes the table; when the write succeeds the
   boot outcome is "saved and loaded" and the fault is gone. If it fails
   again the flash sector is suspect.
