<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0043: Parameters are declared beside the modules that use them

**Status:** Accepted (2026-11-25, by the owner, with the four
recommendations of part 9; proposed the same day by a worker session
for the coordinator; decision-log rows DL150 to DL156). Design and staged plan only; no code
is changed by this ADR. Touches ADR-0006 (the log carries the table),
ADR-0022 (values the core writes), ADR-0026 (`hotpath`), ADR-0027 (the
OSD's own table), ADR-0034 (the two-slot store), ADR-0041 E7 (the
estimator's parameters) and DL71 (parameters of a vehicle class that is
not built do not exist). PM1 is implemented (part 11, DL160 to DL165),
PM2 too (part 12, DL200 to DL207). PM5's message part (`COMPONENT_METADATA` and the general metadata CRC) was done by ADR-0048 AO1 (DL337); PM3, PM4, PM6 and the rest of PM5 are open.

**The owner's request (2026-11-25, translated).** When parameters are
coded in one place and the functions that use them in another, a
function that brings new parameters is costly. With the PID gains in
the parameter tree, moving to ADRC means redefining the tree each time.
Define the parameters beside the functions, so that a change is cheap,
and give the ground station the same flexibility.

## 1. Today

### 1.1 How a parameter is defined, read and stored

| Piece | Where | What it is |
|---|---|---|
| Schema | `crates/core-autopilot/src/params.rs` | `COUNT` (100), one `pub const NAME: usize = <index>` per parameter, `pub static DEFS: [ParamDef; COUNT]` in the same order, helpers (`seconds`, `radians`, `vec3`, `battery`, `frame`, `vehicle`, `motor_outputs`), and tests that walk `DEFS` (unique names, defaults in range, saved-format conversions). The order is the MAVLink `param_index` and the log header's order, so the rule is "append at the end, never reorder". |
| Values | `crates/params` (`oxi-params`) | `ParamSet<N>`: a `&'static [ParamDef; N]` plus `[ParamValue; N]` (an enum of `Bool`, `I32`, `F32`). Typed getters `f32(i)`, `i32(i)`, `bool(i)` return the default or 0 on a type mismatch. `set(id, v, armed)` looks the name up (`index_of`, a linear scan), checks the type exactly, the range and the disarmed-only flag. |
| Changes | `Inputs::params` (`core-types`) | A `ParamUpdate { t, id: ParamId, value }` by **name**; `Autopilot::apply_params` applies at most `MAX_PARAM_UPDATES_PER_STEP` per step, so a change is in the log and replay sees it (ADR-0006). |
| Reads in the core | `crates/core-autopilot/src/lib.rs` | 66 references to `params::NAME`, read in `step` (for example the rate gains in `control`, lines about 1668 to 1676: `self.params.f32(params::RATE_RP_P)` and four more, pushed into `att_ctrl.set_rate_gains`). `tests.rs` has 25 more. |
| Values the core writes | `lib.rs` | `THR_HOVER` (learned at disarm) and `ACC_OFF_*`/`ACC_SCALE_*` (calibration), with an event (ADR-0022). |
| Reads in the platform | `crates/firmware/src/*.rs` | The firmware publishes the core's table (`params::TABLE`) and reads, by the core's index constants, `BAT_V_SCALE`, `BENCH_PROFILE`, `LOG_DEST`, `LOG_MODE`, `MAG_ROT`, `MOT_BIDIR`, `MOT_POLES`, `MOT_REV`, `RC_MAP_*`, `RID_REQUIRED`, `THR_HOVER(_SAVE)`, the `VTX_*` set, `SERn_FUNC`, `OUTn_FUNC`, `RC_PROTO`. These are platform parameters kept in the core's table "as in PX4" (the comment on `VTX_POWER`); the core does not read most of them, yet they are in its log header and enter through its `Inputs`. |
| Board-added values | `crates/firmware/src/params.rs` | Six read-only `SERn_ALLOW` served after the core's table (index `DEFS.len() + k`). |
| A second table already exists | `crates/osd/src/settings.rs` | The OSD's settings are their own `ParamSet`, their own flash record and their own MAVLink component (157, ADR-0027). |
| Storage | `ParamSet::encode`/`load`, `platform_embassy::param_flash` | Name and value per entry (`ENTRY_LEN` 21 bytes), a format number in the magic (`OXP2`), per-parameter `Convert` for a unit or encoding change; one core record of 4096 bytes (room for 194 entries, DL124) and an OSD record, in two slots (ADR-0034). On load an unknown name is skipped and counted (`BOOT_SKIPPED`); a Save writes only the names of the current table, so a removed parameter is gone from the slot that Save writes. |
| Log | `crates/log` | The header carries the core's whole table by name; the decoder refuses a header with a name the build does not know (`DecodeError::BadParam`), so removing or renaming a parameter stops older logs from replaying. |
| Reference page | `tools/paramgen` | Links `core_autopilot::params::DEFS` and writes `docs/book/src/reference/parameters.md`; the `docs` gate runs `paramgen --check`. |
| Ground station | `abcmakine/oxideck` | Reads names and values only (`PARAM_VALUE`, by index, with `PARAM_REQUEST_READ` for missing indices); no unit, range, group or description. The generic list in `ui/js/vehicle.js` (`renderParams`) is a name and a text field. About sixty names are written into OxiDeck's code for its task pages: the RC switches, `FRAME_TYPE`, `MOT_REV`, `OUT1_FUNC`, the `VTX_*` set, the `OSD_*` set, `THR_HOVER`, `TKO_ALT_MAX`, the filter cut-offs, and the rate gains `RATE_RP_P`, `RATE_RP_I`, `RATE_RP_D`, `RATE_Y_P`, `RATE_Y_I` on the tuning page. |

### 1.2 What a change costs today

**A new parameter** (book `guides/add-parameter.md`): four places in
`params.rs` (the index constant at the end, the `DEFS` entry at the
same position, `COUNT`, the name list in its test), the reading code in
`lib.rs` (one writer at a time), `paramgen --write`, the subsystem's
book page, and the `hotpath` baseline because the step's machine code
moves. An index constant that points at the wrong position compiles and
reads another parameter; only a behaviour test catches it.

**A controller swap, PID to ADRC** (the owner's example). The ADRC
controller lives in `crates/core-control`, but its parameters cannot:

| File | Change |
|---|---|
| `crates/core-autopilot/src/params.rs` | remove or keep `RATE_RP_P` .. `RATE_Y_I` (removal breaks old logs, section 1.1), add the ADRC set at the end with new index constants, `COUNT`, the test's name list, a selector parameter if both stay |
| `crates/core-autopilot/src/lib.rs` | `control()` reads the new indices and feeds the new controller; the selection between the two |
| `crates/core-autopilot/src/tests.rs` | tests that set gains by index |
| `crates/log` | a `SCHEMA_VERSION` bump if a name is removed or renamed |
| `docs/book/src/reference/parameters.md` | regenerated |
| `tools/hotpath` baseline | rewritten |
| OxiDeck `ui/js/vehicle.js` | the tuning page's fixed list of five rate gains |

With both controllers compiled in, the ground station lists both sets
and nothing tells it which is in effect. ADR-0041 E7 is the same cost
at a larger size: about fifty estimator parameters "possibly over two
sessions because each one touches four places in `params.rs`" (its
own words).

## 2. PX4's way, as read

Files read are logged in `docs/temiz-oda-politikasi.md` (2026-11-25).
Behaviour and structure only; no code is taken.

1. **Declared per module.** Each module has a YAML file beside its code
   (`src/modules/mc_rate_control/mc_rate_control_params.yaml`): module
   name, then groups ("Multicopter Rate Control"), then per parameter a
   short and a long description, type, default, min, max, decimals,
   increment, unit, enum values or bits, reboot-required and volatile
   flags.
2. **Assembled at build time, scoped to the build.** The build collects
   the YAML files of the modules the board configuration includes
   (`PX4_MODULE_CONFIG_FILES`; `DISABLE_PARAMS_MODULE_SCOPING` takes all),
   generates one C table, and a C++ header with
   `enum class px4::params` (one enumerator per parameter, sorted by
   name) and constant arrays of info, types, volatile and read-only
   flags (`px_generate_params.py`, `templates/px4_parameters.hpp.jinja`).
   A module that is not built brings no parameter.
3. **Read through a cached member.** A module declares the parameters it
   reads with `DEFINE_PARAMETERS((ParamFloat<px4::params::MC_ROLLRATE_P>)
   _param_mc_rollrate_p, ...)` (`MulticopterRateControl.hpp`), a typed
   member resolved at compile time from the enum; `ModuleParams::
   updateParams()` refreshes the members when a `parameter_update` topic
   arrives, and the loop reads the member, never the table. The table
   itself is a global, run-time store with layers.
4. **Used and unused.** A parameter a running module has looked up is
   marked used (`param_set_used`); MAVLink lists only used parameters
   (`param_count_used`, `param_for_used_index` in
   `mavlink_parameters.cpp`). A built module that is not started
   (an estimator switched off) does not appear on the ground station.
   Indices are therefore per boot, and the ground station keys by name.
5. **Removed and renamed.** On import a name the build does not know is
   ignored with a warning ("ignoring unrecognised parameter") and is not
   written by the next save. Renames and changed meanings are one
   central function, `param_modify_on_import` (`param_translation.cpp`),
   a dated list of old name to new name with the value converted (for
   example `FW_ARSP_MODE` to `FW_USE_AIRSPD` inverted;
   `SYS_MC_EST_GROUP`, removed in 2024, translated into the per-module
   enable flags `EKF2_EN`, `LPE_EN`, `ATT_EN`).
6. **Selectable implementations.** Estimators are separate modules,
   each with its own enable parameter; the old group selector was
   replaced by them (point 5).
7. **Metadata to the ground station.** The build writes
   `parameters.json` (and `.xz`), validated against MAVLink's component
   metadata parameter schema, version 1. The vehicle answers
   `COMPONENT_METADATA` with the URI of a general metadata file and its
   CRC (`mftp://etc/extras/component_general.json.xz`); that file names
   the parameter metadata's URI: on the vehicle over MAVLink FTP
   (`mftp://etc/extras/parameters.json.xz`) when the board's file system
   has room, otherwise a web URL per firmware version and board, with a
   generic fallback, plus a translation URI
   (`src/lib/component_information/CMakeLists.txt`,
   `generate_component_general.py`). The ground station caches by CRC.

**What applies.** Points 1, 2, 4, 5 and 7 are the application-side
answers this ADR takes: declarations beside the module, a table scoped
to what is built, inactive parameters not listed, unknown names dropped
at the next save, renames declared with a conversion, and the MAVLink
component-metadata schema for the station. Point 3 applies in spirit:
the control loop reads a typed value resolved at compile time, never
the table; but the mechanism cannot be copied, because PX4's table is a
global and its modules find their parameters by name at start-up
(Binding rules 2 and 3 forbid both). Point 6 is taken with a change
(section 5): PX4's modules are separate processes that could run side
by side, while our step runs exactly one estimator or one controller,
so one selector per choice fits better than an enable flag per
implementation.

## 3. Decision: groups beside the modules, one table composed at compile time

### 3.1 The pieces

- **A group** is a plain struct of typed values (`f32`, `i32`, `bool`)
  declared by the module that reads it, in the module's own crate:
  `crates/core-control/src/rate/params.rs` holds the rate controller's
  group, `crates/core-estimator/src/ekf/params.rs` the filter's. With
  each field go its MAVLink name, default, range, unit, flags and
  description. The group implements one trait, `oxi_params::Group`:

  ```rust
  pub trait Group: Copy {
      /// Definitions in field order.
      const DEFS: &'static [ParamDef];
      /// Human name of the group (the station's section).
      const NAME: &'static str;
      /// Defaults.
      const DEFAULT: Self;
      fn get(&self, i: usize) -> Option<ParamValue>;
      /// Already checked by the caller against `DEFS[i]`.
      fn put(&mut self, i: usize, v: ParamValue) -> bool;
  }
  ```

  `get`/`put` are a `match` on the local index generated with the struct;
  `ParamDef` keeps its fields and gains `group` (the group's name) and
  `flags` (read-only, reboot-required, the vehicle class of DL71).
- **A table** is a struct of groups, written once per owner:

  ```rust
  // crates/core-autopilot/src/params.rs (after the move)
  oxi_params::table! {
      pub struct Params {
          rate: core_control::RateParams,
          attitude: core_control::AttitudeParams,
          position: core_control::PositionParams,
          failsafe: core_failsafe::FailsafeParams,
          ret: core_mission::ReturnParams,
          arming: crate::arming::ArmingParams,
          #[cfg(feature = "ekf2")]
          ekf: core_estimator::EkfParams,
      }
  }
  ```

  The macro writes the struct, `COUNT` (a `const` sum of the groups'
  `DEFS.len()`), a flat `DEFS: [ParamDef; COUNT]` built by a `const fn`
  that copies the groups' slices, a name index sorted at compile time,
  and `impl Table for Params` (`len`, `def(i)`, `get(i)`,
  `set(&ParamId, v, armed)`, `index_of`). Two names that collide, a name
  over 16 characters or a default outside its range is a `const`
  assertion: the build fails, not a test.
- **The control step reads fields**: `self.params.rate.rp_p`. Resolved
  at compile time like a PX4 cached member, with no index, no bounds
  check and no enum tag test (today each read is all three). The index
  constants, `COUNT` by hand and the test's name list disappear, and the
  trap "an index constant pointing at another parameter" with them.
- **Who owns what.**
  - The **core** owns `core_autopilot::Params`: the groups the core reads.
    It stays in the log header and enters through `Inputs::params`, as
    today. Values the core writes (`THR_HOVER`, the accelerometer
    calibration) are fields it writes, with the same events (ADR-0022).
  - The **platform** owns `PlatformParams`, the groups only the platform
    reads (`VTX_*`, `SERn_FUNC`, `LOG_MODE`, `LOG_DEST`, `BENCH_PROFILE`,
    `MOT_BIDIR`, `MOT_POLES`, `MAG_ROT`, `BAT_V_SCALE`, `RC_PROTO`, the
    read-only `SERn_ALLOW`, ...). It is composed in a small `no_std`
    crate **inside** the workspace, `crates/platform-params`, because
    `crates/firmware` and `crates/platform-embassy` are outside it and
    `paramgen` must link every table. Each group is declared in the
    workspace crate nearest to the code that reads it (`crates/drivers`
    for the VTX and DShot sets, `crates/board` for port and output
    roles, `crates/log` for the log's), or in `platform-params` itself
    for what only the firmware reads. Changes reach it through the
    firmware's own channel, not the core's `Inputs`; a parameter read by
    both sides (`MOT_REV`, `FRAME_TYPE`) stays in the core's table and
    the platform reads the core's published table, as today.
  - **Drivers** own groups as above; a driver crate depends on
    `oxi-params` (small, `no_std`, no allocation) and on nothing else for
    it.
  - The **OSD** keeps its table and component 157 (ADR-0027); its set
    becomes a group-built table too, so one mechanism serves all three.
- **One list on the vehicle.** Component 1 lists the core's table, then
  the platform's; the MAVLink `param_index` is the position in that list
  for this boot. The rule "append at the end, never reorder" goes:
  indices are per boot, as in PX4 and as the MAVLink parameter protocol
  allows; the store and the log are keyed by name, and OxiDeck already
  re-reads the list on connect.
- **`ParamSet`** stays for one release as the generic table for code not
  yet moved, then is removed; `encode`/`load` become functions over the
  `Table` trait, and the wire format of the store is unchanged (names
  and values), so a table saved before the move loads after it as long
  as no name changes. The core's and the platform's tables are written
  into **one record** (the image is name-keyed, each entry is offered to
  the table that knows the name), so the flash layout of ADR-0034 and
  DL124 does not change.
- **Changes by name stay on the change path.** A `ParamUpdate` keeps the
  name: the log stays readable and replay works across builds. Applying
  it finds the name in the compile-time sorted index (a binary search,
  eight comparisons for 200 names) in a step that carries an update;
  a step without one does no lookup. Today it is a linear scan, so this
  is no new cost.

### 3.2 Mechanisms weighed

| | A. Declarative macro per group (`macro_rules!`) | B. Build script from per-module data files (PX4's YAML way) | C. Derive macro (`#[derive(Group)]`, a proc-macro crate) |
|---|---|---|---|
| Where the metadata is | in the module's Rust file, the description from the field's `///` comment | a `params.toml` beside the module; generated Rust in `OUT_DIR`, `include!`d | in the module's Rust file, as attributes |
| `no_std`, Embassy | expands to plain `const`s and `match`: nothing on the target | the generated code is the same; the generator runs on the host | the same output; the proc macro runs on the host |
| New dependencies | none | a TOML parser in every crate's build dependencies (or a hand-written one), a `build.rs` per crate that declares parameters, and the firmware and platform crates outside the workspace each running it | none if written on `proc_macro` alone, as `crates/plain-derive` is (ADR-0031); otherwise `syn` and `quote` |
| Composition into one table | the `table!` macro over the groups' trait constants | the same macro (a build script cannot see another crate's files without fragile paths) | the same macro |
| A reader can jump to the field and its definition | yes | to generated code | yes |
| The station's metadata without compiling | no: `paramgen` links the tables (it does today) | yes: the files are data | no |
| Error messages | macro errors are plain but terse | the generator's own | the best, at the cost of a parser to maintain |
| Size of the work | the macro and its tests, about 300 lines | a generator, a schema, a build script per crate | a proc macro without `syn` is laborious: `plain-derive` is the precedent |

**Recommendation: A.** It brings no dependency and no build script, it
expands to what the core already uses (constant tables and plain code),
it keeps the declaration where the code is (the owner's request,
literally), and a field's `///` comment is its description, so a group
reads like ordinary Rust. B's one real advantage, data readable without
compiling, is met by `paramgen` writing PX4's JSON from the linked
tables (section 6). C stays open: the `Group` trait is the contract, and
a derive that emits the same trait can replace the macro group by group
later without touching a reader.

A group in A looks like this (sketch; the exact grammar is PM1's):

```rust
oxi_params::group! {
    /// Rate controller (PX4 `mc_rate_control`).
    pub struct RateParams in "Rate controller" {
        /// Roll and pitch rate P: normalised torque per rad/s of rate
        /// error (PX4 MC_ROLLRATE_P and MC_PITCHRATE_P).
        pub rp_p: f32 = 0.15 as "RATE_RP_P", range 0.01..=0.5, unit "";
        /// Roll and pitch rate I (PX4 MC_ROLLRATE_I).
        pub rp_i: f32 = 0.2 as "RATE_RP_I", range 0.0..=1.0, unit "";
        // ...
    }
}
```

What keeps the project flexible: a module that needs a parameter adds a
field and a line in its own file; a controller that is replaced takes
its group with it; a table lists groups, one line each, and a feature
(`cfg`) on that line decides whether a group is built (DL71's classes,
ADR-0041's estimator sets). Nothing registers itself, nothing is
global, and two `Autopilot` instances still hold two `Params` values.

### 3.3 What is not done

- No run-time registry, no linker sections (`linkme`-style distributed
  slices need a global and are not portable to every target), no
  `inventory`-style constructors: they are self-registering global state.
- No per-group storage records: one record keyed by name is simpler and
  already power-safe.

## 4. Saved values

| Case | Load | Save | What the user is told |
|---|---|---|---|
| Name kept, group moved | loads (name-keyed) | written | nothing: nothing changed |
| Parameter removed, or its group not built (DL71 class, an estimator set left out) | skipped and counted, as today | not written; the slot the Save does not touch keeps the older table until the next Save (ADR-0034), as DL125 saw with five names | **new**: at boot a STATUSTEXT "params: N saved values not in this build: NAME, NAME, ... (dropped at the next Save)", the first names that fit, and the count in the boot status the board already prints |
| Renamed | a group declares `renamed: [("OLD_NAME", "NEW_NAME", Convert)]` beside its fields; an unknown name on load is looked up there and the value converted | written under the new name | "params: OLD_NAME loaded as NEW_NAME" once, at the boot that converts it |
| Unit or encoding changed | `Convert` with the storage format, as today (`Remap`, `Linear`, `before`) | written in the new unit | nothing (the value means the same) |
| Type changed | skipped (no silent conversion), unless the group's `renamed` entry converts it | default written | counted with the removed ones |
| Saved under a newer firmware | as today (`NEWER_FORMAT`) | | as today |

This is PX4's behaviour (unknown names dropped with a warning, a
translation list for renames), with two changes: the user sees the names
on the vehicle and in OxiDeck instead of a console warning, and the
translations sit beside the group that owns them instead of in one
central function. A Save keeps every parameter of the build, inactive
groups included (section 5). The log decoder stops refusing an unknown
name in the header (`BadParam`): it keeps the known values and reports
the unknown names, and replay says "not bit-exact: N parameters of the
log are not in this build" when there are any, so removing a parameter
no longer stops old logs from replaying; a log `SCHEMA_VERSION` bump is
then needed only for a change of the wire format.

## 5. Selectable implementations

Two kinds, kept apart:

1. **Not built.** A group behind a `cfg` that is off does not exist: no
   field, no definition, no flash, no list entry (DL71, ADR-0041
   decision 3). Its saved values are handled as removed (section 4).
2. **Built, inactive.** Both controllers (PID and ADRC), or both
   estimators while E7 to E9 compare them, are in the build. One
   **selector** parameter per choice, owned by the group that selects
   (for example `ATT_CTRL_TYPE` in the core's control group, the
   estimator's in its own; names are PM-stage choices), disarmed-only
   and taking effect at the next boot, so a choice never changes in
   flight and the list does not change during a session. The table
   macro takes the condition beside the group:

   ```rust
   #[active(|p: &Params| p.control.att_ctrl_type == 1)]
   adrc: core_control::AdrcParams,
   ```

   and generates `fn active(&self, group: usize) -> bool`. An inactive
   group's values are kept and saved, readable and settable by name
   (`PARAM_REQUEST_READ` by id, `PARAM_SET`), so the user can prepare
   the other controller before switching; it is **not listed**
   (`PARAM_REQUEST_LIST` skips it and `param_count` excludes it), which
   is PX4's "used" rule decided from the selector instead of discovered
   at run time. The index map for the boot is computed from the
   selector at boot: groups are contiguous, so it is arithmetic on the
   group offsets, not a table. The metadata marks the selector
   "reboot required" and names, per group, the selector value that
   makes it active, so the station can say "ADRC gains (used after a
   restart with ATT_CTRL_TYPE = 1)".

## 6. The ground station

### 6.1 What is generated

`paramgen` links both tables (`core_autopilot::Params`,
`platform_params::PlatformParams`) and the OSD's, and writes:

- the book page, now one section per group (as today, regenerated, the
  `docs` gate checks it);
- `parameters.json` per build configuration, in MAVLink's component
  metadata parameter schema version 1, the schema PX4 validates against:
  name, type, default, min, max, units (PX4's unit strings), short and
  long description (the `///` text), group, category, enum values or
  bitmask bits (declared in the group), decimals, increment,
  reboot-required, read-only, volatile, and the selector condition of
  section 5 as a project extension field;
- its CRC-32, also compiled into the firmware.

### 6.2 How it reaches OxiDeck

**Both, in two stages, as PX4 does.**

1. **Shipped with the firmware** (first). The release carries
   `parameters.json` beside the `.bin`. The vehicle answers
   `COMPONENT_METADATA` (MAVLink message 397, requested by
   `MAV_CMD_REQUEST_MESSAGE`) with a general-metadata URI and its CRC;
   OxiDeck finds the file by CRC in its cache, in the folder of the
   firmware it last flashed, or at the release URL. No FTP is needed for
   this stage: only one message in `oxi-mavlink` and its handler.
2. **Served by the vehicle** (later, where there is room). MAVLink FTP
   read-only from a flash area, the JSON compressed on the host; first
   on the H7, on the F405 only if the size budget allows (question 3).

Without metadata (older firmware, file not found) OxiDeck falls back to
today's list of names and values.

### 6.3 What OxiDeck changes (separate repository, its own package)

1. A metadata loader (schema version 1) and a cache keyed by CRC.
2. The generic parameter page grouped by `group`, with unit, range,
   description, enum values as a selector, bitmasks as check boxes,
   "reboot required" and "read-only" marks, and the range checked
   before `PARAM_SET`.
3. **Task pages take a group, not a fixed list.** The tuning page shows
   the active controller's group (from the metadata and the selector),
   so PID to ADRC needs no OxiDeck change; the same for the estimator.
4. Names OxiDeck still needs by name (RC switches, `FRAME_TYPE`,
   `THR_HOVER`, `TKO_ALT_MAX`, the `VTX_*` and `OSD_*` sets for their
   dedicated pages) become a written contract: listed in OxiDeck's
   `docs/contract.md` and in Oxipilot's book `reference/mavlink.md`,
   and a test in Oxipilot fails when a listed name leaves the table.
5. A changed `param_count` between sessions is normal (a selector
   changed at the last boot); the list is read again, as on connect.

## 7. Effects (all numbers are estimates, not measured)

| What | Effect |
|---|---|
| `hotpath` | The step's machine code changes once, at PM2 (field loads instead of index, bounds check and tag test): one baseline rewrite with that reason. Afterwards a new field changes the code only when it moves a field the step reads (append within a group); no worse than today, where every new parameter asks for a baseline. |
| Flash | `ParamDef` entries unchanged per parameter. The descriptions are not needed on the vehicle (the MAVLink parameter protocol never sends them) and leave the firmware: the macro emits them only under the `meta` feature, which `paramgen` turns on and the firmware does not (the firmware is outside the workspace, so features do not unify into it). Today's descriptions are roughly 6 to 12 KB of the F405 image. The generated `get`/`put` cost about 10 to 20 bytes per parameter, 2 to 3 KB for 150. Net: smaller or about even. Stage 2 of 6.2 adds the compressed JSON (about 6 to 10 KB for 150 parameters) and an FTP server (a few KB). |
| RAM | A value goes from an 8-byte `ParamValue` to 4 bytes (1 for `bool`), and the 4-byte `defs` pointer goes: about 400 bytes less for 100 parameters per copy of the table (the core's, the published snapshot, the log header buffer). |
| Store | Unchanged format and layout. The 4096-byte record holds 194 entries; after E7 the two tables hold about 150. The next growth (range finder, flow, airspeed) reaches the limit: storing only values that differ from their default is the cheapest answer and is left to that package (not checked against PX4 here). |
| `paramgen` | Links three tables, writes sections per group and the JSON; the `docs` gate keeps `--check` on the page and adds a check that the JSON is generated without error. |
| `docs` gate, book | `guides/add-parameter.md` becomes "add a field to your module's group"; `subsystems/parameters.md` describes groups, tables, the per-boot index and the orphan notice. |
| Code moved | `params.rs` (1786 lines) shrinks to the table and the helpers that span groups; about 90 references in `lib.rs` and the tests change from `self.params.f32(params::X)` to a field. Mechanical, but in the one-writer file. |

## 8. Staged plan

Packages PM1 to PM6. PM1 and PM2 land **before ADR-0041 E7**; PM3 to
PM6 do not touch `core-autopilot/src/lib.rs` and can run beside E7.

| Pkg | Content | Files | Tests | Gates | Done when |
|---|---|---|---|---|---|
| PM1 | `Group`, `Table`, `group!`, `table!` in `oxi-params`; `ParamDef.group`, `flags`; `encode`/`load` over `Table`; the `meta` feature; a fixture: today's table encoded to a file under `crates/params/tests/` (the "saved before the move" image) | `crates/params/src/*`, its tests, book `subsystems/parameters.md` | a group round-trips get/put; duplicate name, long name, default out of range fail to compile (`trybuild`-free: `compile_fail` doc tests); a table's flat index and name index agree; a saved image loads into a composed table; descriptions absent without `meta` | `bicim lint test nostd` | the macros exist with no user; `ParamSet` untouched |
| PM2 | The core's parameters move into groups in their modules' crates, **names unchanged**; `Params` composed by `table!`; `lib.rs` reads fields; index constants and the name-list test removed; `paramgen` on the new table | `crates/core-*/src/**/params.rs` (new), `core-autopilot/src/params.rs`, `lib.rs`, `tests.rs`, `tests_gcs.rs`, `crates/log` (tolerant decoder), `tools/paramgen`, `tools/replay`, `sim/runner` where it names indices, book `guides/add-parameter.md`, `reference/parameters.md` | the PM1 fixture loads with every value; an existing `.oxl` log replays bit-exact; every test passes; a log naming an unknown parameter decodes and says so | all 16 by the coordinator; `hotpath` baseline rewritten (reason: field access) | no `params::NAME` index constant is left in the core; possibly two sessions (groups of `core-control` and `core-failsafe` first, the rest second) |
| PM3 | Platform parameters out of the core: `crates/platform-params`, groups in `drivers`, `board`, `log`; the firmware holds `PlatformParams`, serves it after the core's, writes both into the one record, `SERn_ALLOW` as a read-only group; the OSD's table built with `group!` | `crates/platform-params` (new), `crates/drivers`, `crates/board`, `crates/osd/src/settings.rs`, `crates/firmware/src/params.rs`, `main.rs` (one writer), `vtx.rs`, `bdshot.rs`, `mag.rs`, `battery.rs`, `motors.rs`, `tasks.toml` if a static changes | a table saved before PM3 loads into the two tables with every value; the MAVLink list is the same set of names; the store image round-trips | firmware area: `boyut hotpath h7 unsafe boardlint` (in the main checkout), plus `bicim lint test` | the core's log header holds only what the core reads; bench (coordinator): load, list and Save on the GEPRC F405 |
| PM4 | Orphan notice and renames: `renamed` in `group!`, the STATUSTEXT, the boot status line | `crates/params`, `crates/firmware/src/params.rs`, book `subsystems/parameters.md` | a renamed parameter loads with its value converted; an unknown saved name is reported and dropped at the next Save | `bicim lint test`, firmware gates | bench: the five DL125 names, if still in a slot, are named at boot |
| PM5 | Metadata: `paramgen --json`, the CRC compiled in, `COMPONENT_METADATA` in `oxi-mavlink` and its handler in the firmware and `sim-runner`; inactive groups (`#[active]`) left out of the list | `tools/paramgen`, `crates/mavlink`, `crates/firmware/src/params.rs`, `sim/runner` | the JSON carries every field of section 6.1 (validated against MAVLink's schema if question 4 allows a copy); an inactive group is not listed and is settable by name; `param_count` matches the list | protocols: `nostd loom`; firmware gates; `docs` | OxiDeck can fetch the file by CRC from a local folder |
| PM6 | OxiDeck (separate repository): sections 6.3 items 1 to 5 | `src-tauri/src/telemetry.rs`, `mavlink_link.rs`, `ui/js/vehicle.js`, `docs/contract.md` | metadata loader against a fixture; tuning page shows whatever the active group holds; fallback without metadata | OxiDeck's own | bench with the SITL and the GEPRC F405 (coordinator) |
| later | Stage 2 of 6.2: FTP from flash, H7 first | | | | |

**E7 after PM1 and PM2.** The estimator's fifty parameters are one new
file, `crates/core-estimator/src/ekf/params.rs`, a group per topic
(filter and IMU, barometer, GNSS, magnetometer, wind and drag) with
PX4's meanings, units and defaults and our names; one line per group in
the core's `table!`, behind the build-time estimator choice E7 already
plans (`cfg`), so an estimator that is not built has no parameters; the
filter reads its fields. No index constants, no `COUNT`, no name list,
and the parameters stay out of `lib.rs` except where the step hands the
group to the filter. E7 shrinks from "possibly two sessions" for the
parameters to one, and its "parameters arrive in E7" step no longer
needs the one-writer file for most of its lines. When the estimator
choice becomes a run-time selector (if E9 wants both in one build), it
is section 5's `#[active]`, with no new mechanism.

## 9. Questions for the owner

Only platform, process, order and identity questions. The application
side follows PX4 and is decided above: unknown saved names dropped at
the next Save (with a notice), renames converted on load, inactive
implementations not listed, metadata in MAVLink's component metadata
schema.

1. **Order: PM1 and PM2 before E7?** It delays E7 by about two
   packages and puts a large mechanical change into `lib.rs` before the
   estimator work. *Recommendation: yes*; otherwise E7 adds fifty
   parameters to the central table and PM2 then moves them again.
2. **Platform parameters out of the core's table (PM3)?** The comment
   on `VTX_POWER` says "one table for every parameter, as in PX4"; the
   ground station still sees one list, but the core's log and `Inputs`
   no longer carry them. *Recommendation: yes*, after PM2, beside E7.
3. **Metadata on the vehicle:** shipped with the firmware first (no
   flash cost), served from flash later on boards with room; on the
   F405, only if the size budget allows it after E7. *Recommendation:
   file first; flash on the H7; F405 decided by the size history then.*
4. **Where the metadata files are published and under which name:**
   the release assets of `abcmakine/oxipilot` beside the `.bin`, fetched
   by OxiDeck and cached by CRC, and no copy shipped inside OxiDeck.
   Also whether the project may keep a copy of MAVLink's metadata schema
   in the repository for the validation test (licence check by the
   `lisans` gate's policy, `docs/lisanslama.md`). *Recommendation:
   release assets; the schema copied only if its licence passes the
   policy, otherwise the test checks the fields we write.*

### 9.1 The owner's answers (2026-11-25)

The owner accepted all four recommendations (DL156):

| Question | Answer |
|---|---|
| 1. Order | PM1 and PM2 come before ADR-0041 E7. |
| 2. Platform parameters | They leave the core's table in PM3, after PM2, beside E7. |
| 3. Metadata on the vehicle | Shipped as a file with the firmware first; served from flash on the H7; on the F405 decided by the size history after E7. |
| 4. Publication | Release assets of the firmware repository beside the `.bin`, fetched by OxiDeck and cached by CRC; MAVLink's schema is copied only if its licence passes the policy, otherwise the test checks the fields we write. |

## 10. On the coordinator's first assessment

- *"This is how PX4 does it."* Right for the declaration (a YAML file
  per module) and the build-time, build-scoped table. Incomplete in two
  ways: PX4's table at run time is a global that modules search by name
  at start-up, which this project cannot have; and PX4's loop reads a
  cached member refreshed on a topic, which is what a struct field gives
  us at compile time.
- *Speed of the control step* is not a risk but a gain: today every read
  is an index, a bounds check and an enum tag test; a field is a load.
  The by-name lookup that happens in the step today happens only when a
  change arrives, and becomes a binary search instead of a scan.
- *No self-registering registry*: right. The price is one line per
  group in each owner's `table!`, which is a list of modules, not of
  parameters.
- *Removed parameters' saved values*: today's store already skips them
  on load and a Save already drops them; DL125's five names live only in
  the slot the Save did not write (ADR-0034's fallback). What is missing
  is telling the user, handling renames, and the log decoder, which
  refuses an old log naming a removed parameter: that last point was not
  in the assessment and is the one that breaks replay.
- *Two controllers compiled together*: there are two cases, not one,
  "not built" (DL71's classes, ADR-0041's estimator sets, `cfg`) and
  "built but inactive" (a selector), and they are handled differently.
- *The station hiding the inactive set*: needed, but the larger station
  gap is that OxiDeck has no metadata at all and its tuning page names
  `RATE_RP_P` .. `RATE_Y_I` in code; hiding alone would still leave the
  PID to ADRC swap broken in OxiDeck.
- Not in the assessment: `crates/firmware` and `crates/platform-embassy`
  are outside the workspace, so platform groups must be declared in
  workspace crates for `paramgen` to see them; the OSD is already a
  separate table and component and is the precedent; the descriptions
  cost flash on the vehicle for nothing; the store record has a hard
  limit of 194 entries that E7 and the next sources approach; the
  "append at the end, never reorder" index rule can go.

## 11. PM1 notes (2026-11-25)

PM1 is in `crates/params/src/table.rs` and `macros.rs`, with the tests in
`crates/params/tests/table.rs`. Decided while writing it (DL160 to DL165):

- **`Def` wraps `ParamDef`** instead of `ParamDef` gaining `group` and
  `flags` (a deviation from part 3.1). `ParamDef` is written as a struct
  literal 57 times in the core's table and the OSD's; new fields would
  change those files and add about 12 bytes per definition to the F405
  image, and PM1 must move neither. `Group::DEFS` and `Table::DEFS` are
  `&[Def]`; `Def::param` is the `ParamDef` the storage code already
  checks against, so `encode`/`load` share its rules. When `ParamSet` is
  removed the two can be folded into one type. (DL160)
- **Grammar.** `field: TYPE = DEFAULT as "NAME" [, range MIN..=MAX]
  [, unit "UNIT"] [, flags [FLAG, ...]] [, convert CONVERT];`, the parts in
  this order. Default and range are literals (a `const` expression is not
  accepted: `macro_rules!` cannot end an expression before `as`); a
  number needs a range, a `bool` has none. `table!` takes one
  `[#[cfg(...)]] field: GroupType` per line; part 5's `#[active]` is not
  in PM1. (DL161)
- **`meta`.** The description is the field's `///` lines joined. The
  choice is made by a helper macro defined twice in `oxi-params`, so the
  feature is `oxi-params`'s, not the declaring crate's; without it
  `ParamDef::doc` is `""` (the field stays, so readers compile with and
  without it). (DL161)
- **Flags.** `DISARMED_ONLY` (sets `ParamDef::disarmed_only`),
  `READ_ONLY`, `REBOOT_REQUIRED`, and the class tags `MULTIROTOR`,
  `FIXED_WING`, `ROVER`, `BOAT` (none set: every class). A read-only
  parameter is refused by name with the new `ParamError::ReadOnly` and
  skipped on load; `encode` still writes it, so the format and the image
  stay self-describing. (DL162)
- **Compile-time checks** run in `const` items the macros emit: name
  1 to 16 characters of `A-Z a-z 0-9 _`, `min <= max`, a finite default in
  range, no two names alike in a group or across a table. The name index
  is a heapsort in a `const fn` (`n log n` steps, so a 200-entry table
  stays far from the compiler's evaluation limit). The `compile_fail`
  doc tests are pinned to error `E0080` (a `const` evaluation failure), so
  they fail for the reason they name and not for a typo. (DL163)
- **`Table`** carries `DEFS` and `INDEX` as associated constants and
  `encode`, `load`, `set`, `index_of` as provided methods: functions over
  the trait, no `dyn`, no registry. Loading one record into two tables
  (core and platform, part 3.1) is PM3's. (DL164)
- **The fixture** `crates/params/tests/fixtures/core-table-pm1.oxp`
  (2110 bytes) is the core's table of today, 100 parameters in format 2,
  every value moved off its default (a `bool` flipped, a number at 37.5 %
  of its range, or its maximum when that is the default). It was written
  once by a throwaway test in `core-autopilot` that is not kept, so
  `oxi-params` has no dependency on the core; it is frozen, and
  `.gitattributes` marks `*.oxp` binary. PM2's test loads it into the
  composed core table and compares each value with the image's own
  entry. (DL165)

### 11.1 Owed: the old structure is removed (owner, 2026-11-25, DL166)

PM1 leaves two ways to declare a table side by side: `ParamSet` with
`ParamDef` literals (every table of today) and `Table` with `Def`. That
is a state of the move, not the design. It is closed as follows, and a
package is not done while its part is open:

- **PM2** removes the core's use of `ParamSet`, its index constants and
  the name-list test.
- **PM3** moves the last users (the platform's parameters and the OSD's
  table of ADR-0027), then deletes `ParamSet` from `oxi-params` and folds
  `Def` and `ParamDef` into one type. PM3's "done" includes: no
  `ParamSet` and no second definition type is left in the repository.

## 12. PM2 notes (2026-11-26)

The core's 100 parameters are 21 groups composed by `table!` into
`core_autopilot::params::Params`; `lib.rs`, the core's tests, `crates/log`,
`tools/{paramgen,replay,logdec}` and `sim/runner` read fields or go
through `Table`. No index constant, no hand-kept `COUNT` and no name-list
test is left, and no core crate uses `ParamSet`. Names, types, defaults,
ranges, units, the disarmed-only flags and the descriptions are unchanged:
the regenerated reference page has the same 100 rows, only grouped.
Decided while writing it (DL200 to DL207):

- **Where the groups are** (DL200). `core-control/src/params.rs`: rate
  loop (with `GYRO_LPF_HZ`, `GYRO_DLPF_HZ`), Manual, Stabilize, AltHold,
  PositionHold. `core-failsafe/src/params.rs`: `FS_HOLD_T`,
  `FS_DESCENT_VEL`, `RC_TIMEOUT_T`. `core-mission/src/params.rs`: Return;
  take-off and landing. `core-allocation/src/params.rs`: `ALLOC_AIRMODE`,
  `MOT_IDLE`. `core-autopilot/src/{battery,hover,accel_cal,mag_cal}/params.rs`
  beside those modules. `core-autopilot/src/params.rs` itself: radio
  control and arming, which `lib.rs` reads with no module of their own, and
  the estimator's one parameter. The table's order is the groups' order, so
  the MAVLink `param_index` of most parameters moved (DL155); the names and
  the count did not.
- **Deviations from part 3.1.** `EKF_DRAG` is not in
  `core-estimator/src/ekf/params.rs`: another session writes `ekf/`, and
  E7 moves it with the filter's groups (DL201). `core-autopilot` now
  depends on `core-failsafe`, for its group only; the state machine there
  is still unused. The platform's parameters are groups in
  `core-autopilot/src/params/platform.rs` until PM3 (DL202).
- **Parameters that were index runs** (`OUTn_FUNC`, `RC_MAP_*`,
  `RC_MODEn`, `SERn_FUNC`, the calibration vectors) are scalar fields with
  accessors returning arrays (`out_func()`, `map()`, `modes()`,
  `ser_func(n)`, `offset()`, `scale()`). Values the core writes
  (`THR_HOVER`, the calibrations) still go through `Table::set` by name,
  so their ranges are checked as before (DL203).
- **The log** (DL204). `LogHeader::decode_reporting` returns the header and
  `UnknownParams` (count and the first four names); `decode` is it without
  the report. A known name whose value its definition refuses is still
  `BadParam`; the header's `TooMany` check on the table went (a log may
  name more parameters than this build has). `replay` prints "not
  bit-exact: N parameters of the log are not in this build (NAMES)" and
  exits 1. `SCHEMA_VERSION` is unchanged (27): the wire format did not
  change.
- **Descriptions** (DL205). `paramgen` turns on `oxi-params/meta` and
  writes one section per group; `core-autopilot`'s tests turn it on through
  a dev-dependency (one test reads `BENCH_PROFILE`'s text). The firmware
  does not: its definitions carry no description text.
- **The firmware changed to compile** (DL206), nine files, field reads in
  place of index reads (`battery`, `bdshot`, `mag`, `main`, `motors`,
  `osd`, `params`, `ports`, `vtx`), nothing else. One behaviour moved:
  `ports::choice` for a UART above the sixth read whatever parameter sat at
  index `16 + n - 1` (UART 7 read `RC_PROTO` as a role); it now reads the
  board file's function, as for an unset `SERn_FUNC`. No board has seven
  UARTs in its file today.
- **Measured.** The PM1 fixture loads into `Params` with `(100, 0)` and
  every value equal to the image's entry
  (`params::tests::a_table_saved_before_the_groups_loads_with_every_value`).
  An existing log, `target/jsbsim.oxl` of the main checkout (written
  2026-11-26 by the pre-PM2 build; 40 000 steps), replays identical at
  `--tol 0`. Every workspace test passes (1462). F405 firmware, built from
  a copy of the tree outside the repository (cargo refuses inside a
  worktree), against 99300df built the same way: flash (text + data)
  333 260 to 318 504 B (-14 756: `.rodata` -12 028, the descriptions;
  `.text` -1 488; `.data` -1 240), RAM (data + bss) 101 772 to 99 708 B
  (-2 064: the tables of 4-byte fields instead of 8-byte values and a
  pointer, in every copy). The `boyut` gate's own figures are the
  coordinator's.
- **Not verified.** `hotpath` (the step's code changed: field loads in
  place of index, bounds check and tag test; its baseline is the
  coordinator's to accept), `boyut` and `h7` in the main checkout; the
  parameter list over MAVLink on a board (no hardware in a worker
  session); the step's cycle count on the board.

## Consequences

- A module that needs a parameter changes its own file; a controller or
  estimator brings and takes its parameters with it.
- The core's parameter file stops being a one-writer bottleneck for
  parameter additions; `lib.rs` still is, for the readers.
- The MAVLink parameter index is per boot. Tools that cached indices
  across boots (none known) would have to key by name.
- OxiDeck needs one package of its own (PM6) and, after it, no change
  for a new or replaced parameter set.
- Not decided here: the exact macro grammar (PM1), the selector names
  (PM-stage, own names, PX4 meanings), storing only non-default values.
