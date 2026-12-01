<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0051: Parameter defaults come from the board file

**Status:** Proposed (2026-12-01), by a worker session for the
coordinator; decision-log row DL-new-adr0051. A plan with no code change;
stages BD1..BD5 below. The three open questions were answered by the
owner on 2026-12-01, accepting the recommendations ("let's make sure
this is done in a planned way and documented well; I accept your
recommendations"; decision-log row DL-new-owner0051), and are written
into items 5, 9 and 10. Builds on ADR-0043 (parameters in groups, the
table composed at compile time, the metadata to the ground station),
ADR-0049 (the firmware is built per board file) and ADR-0050 (the
parameter store). Changes what a Save writes (ADR-0034, ADR-0043
section 4): only the values that differ from the board's defaults.

## Context

The owner, 2026-12-01: "default settings are not our job; they should be
the values the board maker puts in on day one." Today every board starts
from the firmware's one set of defaults, taken from PX4's (a large
frame). The first flight of the GEPRC F405 HD, a 5-inch FPV quad,
oscillated on them: a 5-inch quad needs other rate gains, filters, hover
thrust and battery cell count. The owner also notes that our loop runs
slower than Betaflight's, but that our coefficients can be scaled from
Betaflight's 5-inch defaults; a separate reader session will write that
scaling as a numbers-only note. This ADR does not read Betaflight and
sets no numbers.

What the code does today:

- A parameter's default is a literal in its module's `group!` line
  (ADR-0043); `table!` composes the groups, and `const` checks refuse a
  default outside its range or a duplicate name at build time.
- The firmware is built per board file: `tools/fw-build.sh <board>` sets
  `OXI_BOARD`, and `crates/firmware/build.rs` already derives code from
  the board file (the board image, `cfg(oxi_traffic)`, the driver sets of
  ADR-0047 DM2).
- A Save writes **every** parameter (`encode` writes the whole table, in
  the `OXP2` record format), and at boot the stored record is loaded over
  the defaults. So once a table has been saved, every value is a stored
  value, whether the user touched it or not. A better default in a later
  firmware never reaches a board that has saved once.
- There is no "reset to defaults" command: `MAV_CMD_PREFLIGHT_STORAGE`
  is handled for param1 = 1 (Save) only.
- The build writes `parameters.json` for the ground station (ADR-0043
  item 7, MAVLink's component metadata schema), with each parameter's
  default.
- `THR_HOVER` is learned in flight and saved by itself when
  `THR_HOVER_SAVE` allows it, through the same Save.

PX4, the behaviour reference (read for this ADR, logged in
`docs/clean-room-policy.md`): a board's start-up script sets its defaults
over the firmware's (`param set-default` in `rc.board_defaults`; the
Kakute H7's sets battery scales and a supply-check circuit breaker), into
a layer of run-time defaults kept apart from the user's values; a value
the user set is in the user layer, a parameter not in it counts as
default, and a save exports only the user layer. A default changed by a
later firmware therefore reaches every parameter the user never changed,
and a board script may set a safety-related parameter.

## Decision (proposed)

1. **A board file may carry `[params]`.** One line per parameter,
   `NAME = value`, using the MAVLink name and the parameter's type
   (TOML integer for `i32`, float for `f32`, boolean for `bool`). Each
   line gets a source comment, as the rest of the board file does
   (the board maker's documentation, a bench measurement, the scaling
   note). A board file without `[params]` behaves exactly as today.

2. **Compiled into the board's firmware, not carried in the board
   image.** `crates/firmware/build.rs` reads `[params]` from `OXI_BOARD`
   and writes `OUT_DIR/board_params.rs`: a constant list of
   (name, value). The table applies it over the group defaults when it
   is built at boot, before the stored record is loaded. The firmware is
   built per board already (ADR-0049, DM2), so a board's defaults are
   simply its firmware's defaults: one source of truth, no record format
   to add to the board image, no image and firmware that disagree.

3. **Checked at build time, refused on any mistake.** An unknown name, a
   name whose group this build does not include (another vehicle class,
   DL71), a wrong type, a value out of range, a `READ_ONLY` parameter
   (a status or a value the code decides), or a name given twice refuses
   the board:
   - in the firmware build, as `const` evaluations beside `table!`'s own
     checks, so a board that is wrong cannot be built (the `size` gate,
     which builds every board file, fails);
   - in `paramgen`, which already links the table: it checks every
     `boards/*.toml` and writes the board defaults page (item 6), so the
     `docs` gate fails on a wrong board file too, without a firmware
     build. `boardlint` stays free of the core's table (its dependency is
     only `oxi-board`).

4. **Precedence: firmware default < board default < stored value.** The
   effective default of a parameter on a board is its board value when
   `[params]` names it, the group's literal otherwise. A stored value
   always wins and is never overwritten by a board default.

5. **A Save writes only what differs from the effective default.** The
   stored record (a new record format `OXP3`, inside ADR-0050's slot
   format 3) holds only the parameters whose value differs from the
   board's effective default; a parameter set back to its default is
   simply not written. At boot, a parameter the record does not name
   takes its effective default. So a default changed by a later firmware
   or a later board file reaches every parameter the user never changed,
   as in PX4. An empty record is a valid record ("all defaults").

   **The boot says when defaults moved** (owner, 2026-12-01). With the
   values, the record stores the effective defaults it was saved against,
   as a hash: a CRC-32 over every parameter's name and default in table
   order, and, to count, one 32-bit fingerprint per parameter of its name
   and default (4 B each; about 0.8 KB for 200 parameters, well inside
   the record's room now that the values are sparse). A boot whose own
   CRC matches says nothing. When it differs (a later firmware or board
   file changed a default), the boot reports
   "params: N board defaults changed since the last Save": N counts the
   parameters that follow their default (the record does not name them)
   and whose name-and-default fingerprint is not among the stored ones; a
   parameter new in this build is counted with the existing "not in this
   build" and "loaded as" lines of ADR-0043 section 4, not here. The
   values in effect are the new defaults; the line is information, not an
   arm refusal. The next Save stores the new CRC and fingerprints and the
   line goes away. Part of BD1.

6. **Migration of today's full records (nothing the user set is lost).**
   A record of format `OXP2` or older holds every value. Loading it, a
   value **equal to the firmware's own default** for that parameter is
   taken as "never changed" and dropped, so the board default applies;
   every other value is kept as a stored value. The next Save writes
   `OXP3`. The one case this gets wrong: a user who had set a parameter
   to exactly the firmware default, on a board whose file now gives
   another value, gets the board's value after the update. The boot says
   how many stored values it dropped this way
   ("params: N values at the old default now follow the board"). On a
   board without `[params]` the drop changes nothing in effect.
   The `Convert` rules of ADR-0043 section 4 treat `OXP3` like `OXP2`
   (the bump changes which entries a record holds, not any encoding).

7. **Reset to defaults resets to the board's values.**
   `MAV_CMD_PREFLIGHT_STORAGE` param1 = 2 (MAVLink's "reset to default")
   is accepted while disarmed: it saves an empty `OXP3` record and resets
   the board, which then boots on the board's defaults. The previous
   table stays in the other slot (ADR-0034) until the next Save, so a
   reset done by mistake is one slot away from recovery. A single
   parameter is reset by setting it to its default (OxiDeck: a reset
   button per parameter).

8. **`THR_HOVER` learning.** A learned hover thrust is a stored value
   like any other: it is written when it differs from the effective
   default and wins over it. The board's `THR_HOVER` (a 5-inch quad
   hovers far below PX4's default) is only the starting point of the
   learning. A reset to defaults forgets the learned value.

9. **What the ground station and the book show.**
   - `parameters.json`, written per board build, carries the **board's**
     effective default in `default`, so OxiDeck shows and resets to the
     value that applies on that board, and marks a parameter whose value
     differs from it as changed by the user. **OxiDeck shows only the
     board's default** (owner, 2026-12-01); the firmware's default is on
     the board defaults page, not in the ground station.
   - `paramgen` writes a page `reference/board-defaults.md`: per board,
     each parameter its file sets, the firmware default beside the
     board's value, and whether the parameter is safety-related
     (item 10). The parameter page itself keeps the firmware defaults.

10. **What a board maker may set.** Any parameter of the build except
    `READ_ONLY` ones. Safety-related parameters (arming checks, failsafe
    actions and thresholds, the battery and RC-loss failsafes, the
    geofence, the kill switch) are **allowed but marked and listed**:
    their groups carry a new flag `SAFETY`, `paramgen` flags every board
    line that sets one, and the `docs` gate refuses a board whose file
    sets a `SAFETY` parameter not listed with its reason in the board's
    bench page (`docs/bench/<board>.md`). Decided by the owner on
    2026-12-01: allowed and listed, not refused. A board that turns an arming
    check off is then visible in review and on the defaults page, not
    hidden in a value. Hobby boards keep their freedom; industrial ones
    can see exactly what their maker changed.

11. **What does not change.** The control step reads values from the
    table in RAM; the board defaults are applied at boot, so no board's
    `hotpath` baseline is expected to move. The log header still holds
    every value in effect, so replay does not need to know where a value
    came from. Parameter changes still enter the core through
    `Inputs::params` (ADR-0006).

## Stages

One worker session per stage, one PR each; every stage updates its book
page and adds its decision-log row. The coordinator benches before the
merge (DL303).

| Stage | Area and files | Gates | Bench |
|---|---|---|---|
| **BD1** sparse record and the safety flag | Core: `crates/params` (`encode` against a table of effective defaults writes `OXP3` with the differing values; `load` of `OXP2` drops values equal to the firmware default and counts them; `Flags::SAFETY`; the defaults' CRC and per-parameter fingerprints stored with the record); the safety groups in their modules get the flag; `crates/firmware/src/params.rs` (the boot lines of items 5 and 6) | `core`, `quick`, then `firmware` (held) | GEPRC and Cube: the table stored today loads with the same values in effect; change one value, Save, power off and on: kept, and the record holds only the changed ones (boot line count); a test image with one default changed says "1 board defaults changed since the last Save" until the next Save |
| **BD2** `[params]` in the board file | Boards: `crates/board` (schema, `deny_unknown_fields` lets `[params]` in); Firmware: `crates/firmware/build.rs` (`board_params.rs`, the `const` checks), the table built with the board's defaults at boot; Core tooling: `tools/paramgen` (checks every board file, writes `reference/board-defaults.md`, `parameters.json` per board with the board's defaults, the `SAFETY` listing check against `docs/bench/<board>.md`) | `firmware`, `boards`, `docs` | No board file has `[params]` yet: GEPRC and Cube boot unchanged, same values in effect. A test board file with a wrong line refuses to build |
| **BD3** reset to defaults | Firmware: `crates/firmware/src/commands.rs`, `params.rs` (`PREFLIGHT_STORAGE` param1 = 2, disarmed only) | `firmware` | GEPRC: change two values, Save, reset to defaults: after the restart both are at their defaults; the previous table is still in the other slot (boot status) |
| **BD4** the GEPRC's 5-inch defaults | Boards: `boards/geprc-f405-hd.toml` `[params]` (rates, filters, `THR_HOVER`, battery cells; the numbers from the coordinator after flight 2 confirms them, scaled from the reader's note); `docs/bench/geprc-f405-hd.md` (any `SAFETY` line with its reason) | `boards`, `docs`, `firmware` | GEPRC: reset to defaults, the board's values in effect; one user change survives a Save and a restart; a flight on the board defaults without oscillation |
| **BD5** OxiDeck | Ground station (separate repo `abcmakine/oxideck`): the board's default and a "changed" mark per parameter, a per-parameter reset, "reset all to board defaults" (param1 = 2) | its own | The GEPRC through OxiDeck: the marks match the board file; reset of one parameter and of all |

BD1 before BD2 (without the sparse record, a board default would not
reach a board that has saved once). BD3 needs only BD1. BD4 needs BD2
and BD3 and the coordinator's numbers. BD5 needs BD2 (`parameters.json`
with board defaults) and BD3.

## Consequences

- A board maker's file sets the board's starting point; a new board with
  a different frame needs no firmware change, only its `[params]`.
- Defaults improved in a later firmware or board file reach every board
  for the parameters its user never changed.
- The stored record shrinks to the user's changes; the slot's room
  (ADR-0050) is no longer a limit for a growing table.
- One-time change at the BD1 update: a stored value equal to the old
  firmware default follows the board default from then on (item 6).
- An `OXP3` record is not readable by firmware older than BD1: flashed
  back after a Save, that firmware loads its defaults and refuses arming
  (as ADR-0050's format 3 already implies).
- The `docs` gate gains two checks (board lines against the table, the
  `SAFETY` lines against the bench page).

## Alternatives and why they were rejected

- **Defaults in the board image** (a record of the image the platform
  reads at boot): a second place for one fact, a record format and
  run-time checks to keep, and an image that can disagree with its
  firmware; the firmware is built per board already.
- **A defaults file uploaded by the ground station on first connection**
  (a "frame preset"): depends on the user connecting OxiDeck and on its
  version; the owner's rule is that the board ships with its values.
- **Keep the full record and write board defaults only into an empty
  store**: a board that has saved once never sees a better default, and
  a reset would need the full table again; the stored values could not
  tell "user's" from "default at the time".
- **A per-entry "set by the user" mark in the full record**: the same
  information as the sparse record at more bytes per entry.
- **Forbidding safety-related parameters in board files**: leaves a
  board whose hardware needs another failsafe threshold (a 1S whoop's
  battery voltages) with no way to ship right; listing them makes the
  change visible instead.
- **Frame presets inside the firmware** (`FRAME_TYPE` = 5-inch, 7-inch,
  ...): the firmware would carry everyone's tuning; the board file is
  where board facts live (the owner's no board-specific code rule).

## Open questions

None left. The owner's answers of 2026-12-01 are in the Decision: safety
parameters in a board file allowed, flagged and listed on the bench page
(item 10); the boot line "N board defaults changed since the last Save"
with the defaults' hash stored in the record, in BD1 (item 5); OxiDeck
shows only the board's default (item 9).
