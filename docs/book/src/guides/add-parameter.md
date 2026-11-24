# Add a parameter

A parameter is a value the user may change in flight or on the ground and
that is stored across resets. Something fixed for a whole run belongs in
`Config` instead; something the core can learn should not be a parameter
at all (the hover thrust is learned, see [Control](../subsystems/control.md)).

Background: [Parameters and storage](../subsystems/parameters.md).

## Steps

1. **Name and shape.** At most 16 ASCII characters (the MAVLink limit,
   `ParamId`), upper case with the group first (`ACRO_EXPO`, `RC_KILL_CH`).
   Choose the type for good: `F32` for physical values (unit in the
   definition, suffix rules of [Code style](../contributing/style.md)),
   `I32` for codes and channel numbers, `Bool` for switches. A stored value
   of another type is refused at load (`ParamSet::load` skips it) and the
   default comes back.
2. **Index constant** in `crates/core-autopilot/src/params.rs`: a
   `pub const NAME: usize = <next index>;` with a doc comment. **Append at
   the end**: the order is part of the MAVLink parameter index and of the
   log header. Never reuse or reorder an index.
3. **Definition** at the same position of `DEFS`: the `f(...)` helper for
   `F32` parameters, or a `ParamDef { .. }` literal for `I32` and `Bool`.
   Give default, `min`, `max`, `disarmed_only` (true for anything that
   would be unsafe to change in flight, or that is read only at boot),
   unit and a one-line description. Name the PX4 or ArduPilot parameter
   with the same cause and effect in the description when there is one.
   `convert: oxi_params::Convert::Same` for a new parameter. Changing the
   unit or the encoding of an existing one instead raises
   `oxi_params::STORAGE_FORMAT` (if the change is the first since the last
   release) and sets its `convert` (`Remap` or `Linear`, `before` the new
   format), with a test that a table saved in the old format loads with
   the same physical meaning ([Parameters](../subsystems/parameters.md#storage-format)).
4. **`COUNT`** in the same file: one more. `DEFS` is `[ParamDef; COUNT]`,
   so a mismatch does not compile.
5. **Use it** through the typed getters: `params.f32(NAME)`,
   `params.i32(NAME)`, `params.bool(NAME)`, or the helpers
   `params::seconds`, `params::radians`, `params::vec3`. A getter on the
   wrong type returns the default (or 0) silently: no test checks that an
   index constant matches the name at that position, so write a behaviour
   test that changes the parameter and sees the effect.
   - Read by the **core**: read it in `step` (it may change in any step).
   - Read by the **platform at boot** (as `SERn_FUNC`, `LOG_MODE`): say
     "from the next boot" in the description and make it disarmed-only.
6. **Regenerate the reference page:**

   ```sh
   cargo run -p paramgen -- --write docs/book/src/reference/parameters.md
   ```

7. **Check the store size.** Each parameter takes `ENTRY_LEN` (21) bytes
   in flash plus `STORAGE_OVERHEAD` (10); the store is
   `param_flash::MAX_LEN` (2048 bytes, room for 97). A compile-time
   assertion in `crates/firmware/src/params.rs` fails the firmware build
   when the table outgrows it. The log header carries the table too and
   must stay under `oxi_log::MAX_FIRMWARE_FRAME`; a test in
   `crates/log/src/tests.rs` keeps it there.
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
| `COUNT` not updated | build (`test`, `lint` gates) |
| Name too long, duplicate, default outside its range | `test` (unit tests in `params.rs`) |
| Reference page not regenerated | `docs` (`paramgen --check`) |
| Table too large for the store | `boyut` (firmware build fails on the assertion) |
| Log header too large | `test` (`crates/log`) |
| Index constant pointing at another parameter | only your behaviour test |

## Removing or renaming

Avoid it. A stored value under the old name is skipped at load (the
default returns, silently for the user). A log whose header names a
parameter the table does not know cannot be decoded (`BadParam`), so an
old log stops replaying; a rename therefore also needs a log
`SCHEMA_VERSION` bump. `VEH_MASS`, `VEH_ARM` and `VEH_THRUST_MAX` were
removed this way; their history is in `docs/work-packages.md`.
