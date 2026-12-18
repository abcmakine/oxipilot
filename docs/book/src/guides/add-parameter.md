# Add a parameter

A parameter is a value the user may change in flight or on the ground and
that is stored across resets. Something fixed for a whole run belongs in
`Config` instead; something the core can learn should not be a parameter
at all (the hover thrust is learned, see [Control](../subsystems/control.md)).

A parameter is a field of a **group**, and the group lives beside the code
that reads it (ADR-0043). There is no index to choose, no count to bump
and no name list to extend: the table is composed at compile time and its
checks fail the build.

Background: [Parameters and storage](../subsystems/parameters.md).

## Steps

1. **Find the group.** The module that reads the value owns it, in its
   crate's `params.rs`:

   | Reader | Group file |
   |---|---|
   | Rate loop, Manual, Stabilize, AltHold, PositionHold | `crates/core-control/src/params.rs` |
   | Failsafe | `crates/core-failsafe/src/params.rs` |
   | Return, take-off, landing | `crates/core-mission/src/params.rs` |
   | Allocation | `crates/core-allocation/src/params.rs` |
   | Battery monitor, hover thrust, calibrations | `crates/core-autopilot/src/<module>/params.rs` |
   | Radio control, arming, the estimator (until ADR-0041 E7) | `crates/core-autopilot/src/params.rs` |
   | Platform only (VTX, ports, outputs, log, sensors; until PM3) | `crates/core-autopilot/src/params/platform.rs` |

   A new group is a new `oxi_params::group!` block and one line in the
   `table!` of `crates/core-autopilot/src/params.rs` (a group of another
   crate also needs `oxi-params` in that crate's dependencies).

   **The vehicle class** (DL71, ADR-0052). A group that only one vehicle
   class reads says so in its header, `pub struct RateParams in "Rate
   controller", class MULTIROTOR { .. }`, and every field carries the tag;
   a group without `class` is common to every class. In a common group a
   single field that belongs to one class carries it in its own flags
   (`FRAME_TYPE`: `flags [DISARMED_ONLY, MULTIROTOR]`). The parameter page
   shows the class in its own column. Today the tag only labels; from
   ADR-0052 FW2 a build without the class leaves its groups out of the
   table.

2. **Name and shape.** At most 16 characters of `A-Z 0-9 _` (the MAVLink
   limit, `ParamId`), upper case with the group first (`ACRO_EXPO`,
   `RC_KILL_CH`). The field's name follows the code style: the unit in its
   suffix (`tilt_max_deg`, `hold_s`, `acc_hor_mps2`). Choose the type for
   good: `f32` for physical values, `i32` for codes and channel numbers,
   `bool` for switches. A stored value of another type is refused at load
   and the default comes back.

3. **Declare the field**, one line in the group, appended at the end of
   the group (moving a field the step reads moves the step's code):

   ```rust
   /// AltHold: climb rate at full stick (PX4 MPC_Z_VEL_MAX_UP)
   pub vel_up_mps: f32 = 3.0 as "ALT_VEL_UP", range 0.5..=8.0, unit "m/s";
   ```

   The grammar is `field: TYPE = DEFAULT as "NAME" [, range MIN..=MAX]
   [, unit "UNIT"] [, flags [FLAG, ...]] [, convert CONVERT];`, the parts
   in this order. Default and range are literals; a number needs a range,
   a `bool` has none. `flags [DISARMED_ONLY]` for anything that would be
   unsafe to change in flight or that is read only at boot. The `///`
   lines are the description (one sentence; name the PX4 parameter with
   the same cause and effect when there is one); they reach the ground
   station's metadata and this book, not the vehicle (`oxi-params`'s
   `meta` feature, on in `paramgen` and the core's tests only).

   Changing the unit or the encoding of an existing parameter instead
   raises `oxi_params::STORAGE_FORMAT` (if the change is the first since
   the last release) and adds `convert oxi_params::Convert::Remap { .. }`
   or `Linear`, `before` the new format, with a test that a table saved in
   the old format loads with the same physical meaning
   ([Parameters](../subsystems/parameters.md#storage-format)).
   `ARM_POS_REQ` in `crates/core-autopilot/src/params.rs` is the example.

4. **Read it as a field**: `self.params.altitude.vel_up_mps` in the core,
   `table.vtx.power_mw` in the firmware. Degrees are `.to_radians()`,
   seconds `params::seconds(x)`. The field is the parameter of its name
   by construction, so there is nothing to cross-check; write a behaviour
   test that changes the parameter by name (`Table::set`) and sees the
   effect.
   - Read by the **core**: read it in `step` (it may change in any step).
   - Read by the **platform at boot** (as `SERn_FUNC`, `LOG_MODE`): say
     "from the next boot" in the description and make it disarmed-only.
   - Written by the core (`THR_HOVER`, the calibrations): through
     `Table::set` by name, so the range is checked as for a ground change.

5. **Regenerate the reference page:**

   ```sh
   cargo run -p paramgen -- --write docs/book/src/reference/parameters.md
   ```

6. **Check the store size.** Each parameter takes `ENTRY_LEN` (21) bytes
   in flash plus `STORAGE_OVERHEAD` (10); the store is
   `param_flash::MAX_LEN` (5120 bytes on the F4, room for 243; 4096 on the
   H7's FRAM, room for 194). A compile-time
   assertion in `crates/firmware/src/params.rs` fails the firmware build
   when the table outgrows it. The log header carries the table too and
   must stay under `oxi_log::MAX_FIRMWARE_FRAME`; a test in
   `crates/log/src/header/tests.rs` keeps it there.

7. **Expect `hotpath` to ask for its baseline** when the field lands in a
   group the control step reads: the step's field offsets move. Accept it
   in the main checkout with the reason (`HOTPATH_WRITE=1`).

8. **Document the behaviour** on the subsystem page that uses it, in the
   same pull request ([Keeping this guide true](../contributing/docs.md)).

9. **OxiDeck** (separate repository, `abcmakine/oxideck`) reads every
   parameter over the parameter protocol, so a new one appears in its
   list without a change. A parameter that needs its own control on a
   vehicle page (as the RC switches or `FRAME_TYPE`) is added there
   (`ui/js/vehicle.js`).

## Gates that catch a miss

| Miss | Caught by |
|---|---|
| Name too long or not `A-Z a-z 0-9 _`, default outside its range, empty range | build (a `const` check in `group!`) |
| Two parameters with one name, in a group or across the table | build (a `const` check in `table!`) |
| A number without a range, a `bool` with one, a type other than `f32`/`i32`/`bool` | build (`group!`) |
| A group `class` that is not a vehicle class flag | build (a `const` check in `group!`) |
| Reference page not regenerated | `docs` (`paramgen --check`) |
| Table too large for the store | `size` (firmware build fails on the assertion) |
| Log header too large | `test` (`crates/log`) |
| Step's code moved | `hotpath` (baseline) |

## Removing or renaming

Avoid it. A stored value under the old name is skipped at load (the
default returns; the boot notice of ADR-0043 part 4 arrives with PM4). A
log whose header names a parameter this build does not have still
decodes: `LogHeader::decode_reporting` counts the unknown names and keeps
the rest, and `replay` says "not bit-exact: N parameters of the log are
not in this build" and exits 1, so no `SCHEMA_VERSION` bump is needed for
it. A known name with a value its definition refuses is still a decode
error (`BadParam`). `VEH_MASS`, `VEH_ARM` and `VEH_THRUST_MAX` were
removed this way; their history is in `docs/work-packages.md`.
