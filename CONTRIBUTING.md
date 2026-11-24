# Contributing guide

## First: the CLA

To submit a contribution you must sign a Contributor License Agreement (CLA).
The project is distributed under BSD-3-Clause (ADR-0040) and all rights stay
with the project; that holds only if the economic rights are held in one
hand. Without a CLA a project effectively gives every contributor a veto.

**Status: the CLA text is not ready yet.** Points to consider under Turkish law
(FSEK):

- Economic rights can be assigned by a written contract, and the assigned
  rights must be listed one by one (adaptation, reproduction, distribution,
  representation, communication to the public).
- Moral rights cannot be assigned; the authority to use them can be.
- For this reason, instead of a "copyright assignment", a model of a broad,
  irrevocable, sublicensable, worldwide and perpetual grant of rights of use
  (similar to the Apache ICLA + the authority to relicense) is preferred.

The text will be written by an intellectual property lawyer; a template will
not be copied. The CLA bot will be mandatory **from the first PR on**;
collecting signatures retroactively later is practically impossible.

## Clean room

The [clean-room policy](docs/temiz-oda-politikasi.md) must be read and
accepted. Code cannot be copied from other autopilot projects.

## Kinds of contribution and acceptance criteria

### New board definition: target is hours, no code

The PR contains **only** a TOML file under `boards/` and a statement that it
"was tested on this board". `boardlint` must pass. A board that needs a code
change means either a new sensor or a new MCU; it is split off as a separate
work item. This rule is kept strict; it leaks most often here.

### New sensor driver: target is 1-3 days

All four are required; without one of them it is not merged:

1. The driver module (generic over the HAL traits).
2. A bus transaction trace test (under `tests/traces/`).
3. A sensor behaviour model (`sim/sensors/`): noise, bias, scale, delay,
   dropout.
4. A `crates/drivers/manifest.toml` line + use in at least one board definition.

### New MCU family: target is 2-4 weeks

A platform crate + an `mcu/<name>.toml` capability table + passing the
`hal-conformance` test suite at the defined thresholds. A port that does not
pass can be merged with the `experimental` label, but board definitions cannot
be bound to it.

### New scenario

A TOML file under `scenarios/`. No Rust knowledge is needed.

## Support levels

Every board, driver and port file carries a `support` and a `maintainer` field:

| Level | Condition | Promise |
|---|---|---|
| `core` | The team tests it, it is on the HIL bench | Regression guarantee, blocks the release |
| `community` | Conformance/trace tests pass, it has a maintainer | Built in CI, the maintainer is notified if it breaks |
| `experimental` | Builds, tests are missing | Shipped with a warning, does not block the release |
| `deprecated` | 12 months unmaintained | One release with a warning, then removed |

Without this, three years from now we would be left with dozens of board
definitions nobody owns; this is exactly the source of the problem ArduPilot
has today.

## PR gates

A PR is not merged if any of the following is red: `cargo test`, the dependency
graph (no core → HAL dependency), the F405 size budget, the no-alloc check,
`boardlint`, the regression scenarios, golden log replay, the SPDX and licence scan.

## Code style

```
cargo fmt --all
cargo clippy --all-targets -- -D warnings
```

`f64` is not used in core code (the F405 FPU is single precision). In the core,
`now()`, `static mut` and dynamic allocation are forbidden (ADR-0003).
