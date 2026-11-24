# Contributing

Thank you for looking. Oxipilot has not flown yet and moves quickly, so
**open an issue before a large change**: the design may already be decided,
or about to be.

## Before your first pull request

- **Licence and CLA.** The whole repository is BSD-3-Clause
  ([ADR-0040](docs/adr/0040-bsd-3-clause.md),
  [`docs/lisanslama.md`](docs/lisanslama.md)). A Contributor License
  Agreement will be required for outside contributions; its text is not
  ready yet, so until it is, an outside pull request cannot be merged.
  Issues, board reports and discussion are welcome now.
- **Clean room.** Other autopilots are read for behaviour, numbers and
  parameter meanings, never for code: nothing is copied or translated
  from another project's source, and every read of a
  reference tree is logged. The rules and the log are in
  [`docs/temiz-oda-politikasi.md`](docs/temiz-oda-politikasi.md).

## How work is done

- **English everywhere** public: identifiers, comments, docs, commit
  messages, pull request text, log and error strings.
- **An SPDX line first** in every source file, in the file's comment syntax:
  `SPDX-License-Identifier: BSD-3-Clause`. Every crate manifest says
  `license = "BSD-3-Clause"`. The `lisans` gate checks both.
- **The binding rules** of the core (no HAL dependency, time as an argument,
  no global mutable state, no allocation after init, no `f64`, no panics,
  the F405 size budget) are gates, not advice. They are listed in the book's
  [rules page](docs/book/src/contributing/rules.md).
- **Units in field names** (`_mps2`, `_pa`, `_m`, `_1e7`) and the frame too
  (`_ned`, `_body`); no newtype wrappers. Tests describe behaviour.
- **Decisions are written down.** A design decision becomes an ADR under
  [`docs/adr`](docs/adr/) (indexed in the
  [book](docs/book/src/contributing/decisions.md)); a decision taken while
  working gets a row in [`docs/decision-log.md`](docs/decision-log.md).
- **The book changes with the code.** A change updates its page in
  [`docs/book`](docs/book/src/SUMMARY.md) in the same pull request. A new
  parameter regenerates the parameter page:
  `cargo run -p paramgen -- --write docs/book/src/reference/parameters.md`.

## Gates

GitHub Actions is turned off on purpose; the gates run on your machine:

```sh
bash tools/ci/kapilar.sh                 # all of them
bash tools/ci/kapilar.sh bicim lint test # or the ones your change touches
```

Which gates belong to which part of the tree is in the book's
[testing page](docs/book/src/contributing/testing.md). A pull request says
which gates were run locally and what was not verified.

## Kinds of contribution

- **A new board** is a TOML file under `boards/` that passes `boardlint`,
  with a note on what was tested on the real board. A board that needs code
  means a new sensor or a new MCU, which is a separate piece of work. See
  [Add a board](docs/book/src/guides/add-board.md).
- **A new sensor driver** comes with its trace test, a sensor model for the
  simulator and its line in `crates/drivers/manifest.toml`. See
  [Add a sensor driver](docs/book/src/guides/add-sensor-driver.md).
- **A new scenario** is a TOML file under `scenarios/`; no Rust is needed.
- The planned support levels for boards and drivers are on the
  [support levels page](docs/book/src/contributing/support-levels.md).

## Hardware safety

Anything with a battery on the bench is tested with the propellers off.
Report hardware problems with the board report issue template.
