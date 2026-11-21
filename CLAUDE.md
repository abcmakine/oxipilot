# Oxipilot — working notes

A Rust autopilot for air/land/sea that runs from a single core. Rust 1.94 is
pinned; targets: host (tests) + `thumbv7em-none-eabihf` (F405).

## Where to look

| Question | File |
|---|---|
| What we are doing, which work package is next | `docs/work-packages.md` ← **look here first** |
| What comes next, in phases and steps (bench, first flight, position flight, beyond) | `docs/roadmap.md` |
| How the system works today (developer book, English) | `docs/book/` (mdBook; `mdbook serve docs/book`); its introduction's "Start here" lists five pages in order |
| The system at a glance (layers, control step, tasks and topics, board to boot, modes and failsafe, log and replay) | `docs/book/src/diagrams/*.svg` (hand-written SVG, embedded in those pages) |
| Why a decision was made this way | `docs/adr/` (0001..0037) |
| What was decided during the work, by whom, and where it is written | `docs/decision-log.md` (add a row for every decision taken in a session) |
| Gaps against PX4, ArduPilot, Betaflight and INAV found in the review of 2026-11-21 (ids P, F, H, D, T, L) | `docs/reference-comparison-2026-11-21.md` |
| The whole plan (892 lines, market + regulation + roadmap) | `docs/plan/project-plan.md` |
| Which license applies to which crate | `docs/lisanslama.md` |
| Code copying rules | `docs/temiz-oda-politikasi.md` |
| The core's entry point (`Autopilot::step`) | `crates/core-autopilot` |
| Shared types (`Inputs`/`Outputs`, time, events) | `crates/core-types` |
| Hardware surface (port contract) | `crates/hal` + ADR-0010 |
| Messaging between tasks (platform side; the core does not see it) | `crates/bus` |
| Simulation (physics/vehicle/sensors Apache; runner GPL) | `sim/*`, runner: `sim/runner` |
| Ground station (GCS) | separate repo `abcmakine/oxideck` (ADR-0011); contract is MAVLink 2 |

You do not need to read the whole plan in every session; `docs/work-packages.md`
plus the relevant ADR is enough.

## Binding rules (not recommendations, CI gates)

1. **The core cannot see the HAL.** `oxi-hal`, `platform-*`, `embassy-*` cannot
   appear in the dependency tree of the `core-*` crates (ADR-0003). In the
   opposite direction too: Apache-2.0 interface crates (`oxi-hal`, `oxi-board`)
   cannot depend on a GPL crate — for this reason the HAL uses `u64` µs, not
   `Timestamp` (ADR-0010). The tools that run the core (`sim-runner`, `replay`)
   are therefore GPL; `sim-physics`/`sim-sensors`/`sim-vehicles` stay Apache
   and carry their own small vector types (ADR-0004 update).
2. **Time is an argument.** There is no `now()`, `Instant::now()`, `millis()`
   in the core. Time enters `step()` as a parameter. `core-types::time`
   deliberately offers no `now()`.
3. **No global mutable state.** No `static mut`, singleton, `lazy_static` —
   two autopilot instances must be able to run side by side in the same
   process.
4. **No allocation after init.** A crate that uses `alloc` does not enter the
   core.
5. **No `f64`.** The F405 FPU is single precision. Latitude/longitude are
   integer-scaled (`lat_1e7`).
6. **No panics in the core.** An out-of-range index returns `None`, division
   by zero produces a neutral value, a `NaN` input is pulled to the safe side.
7. **F405 size budget.** If it is exceeded, the PR is rejected. Latest
   measurement and history: `docs/work-packages.md` → "Size history".
8. **The control loop is not async** (ADR-0002). Async is for I/O only.
9. **The step's machine code does not depend on the rest of the binary**
   (ADR-0026): per-step driver code out of line with plain index loops, no
   machine outliner; gate `hotpath` (`HOTPATH_WRITE=1` to accept, with a reason).

10. **`unsafe` is allowed but inventoried** (ADR-0032): where the language
    cannot express it or a measurement calls for it, with a `SAFETY` note;
    gate `unsafe` (`UNSAFE_WRITE=1` to accept, with a reason). Crate roots
    that carry `#![forbid(unsafe_code)]` keep it unless the PR says why not.

## Commands

```
cargo test                                   # host tests (workspace)
cargo clippy --all-targets -- -D warnings    # lint gate
cargo check -p <crate> --target thumbv7em-none-eabihf   # no_std verification
cd crates/firmware && cargo build --release  # F405 binary
cargo run --release -p fwstamp -- target/flash/oxipilot-f405.bin   # stamp length + CRC (after objcopy)
cargo run --release -p sim-runner -- --alt 10 --duration 3   # SITL
cargo run --release -p sim-runner -- --duration 3 --log target/u.oxl   # SITL + input-complete log
cargo run --release -p replay -- target/u.oxl   # re-run the log in the core
cargo run --release -p msp-bench -- --port COM6 --seconds 20   # Betaflight board sensors into the host core (bench)
cargo run --release -p sim-runner -- --scenario scenarios   # TOML scenarios (exit code 0 all passed / 1 some failed / 2 invalid)
bash tools/ci/kapilar.sh [gate...]           # all CI gates, or just the named ones
bash tools/ci/kapilar.sh jsbsim              # flight in JSBSim (venv: target/simvenv)
```

In every work package, the relevant page of the developer book is updated in
the same PR; the parameter page is not written by hand: `cargo run -p paramgen
-- --write docs/book/src/reference/parameters.md`. The `docs` gate checks both.

GitHub Actions is turned off (since 2026-11-20): the gate is this script, run
locally. `.github/workflows/ci.yml` only calls it; a new gate is added to the
script and wired into the workflow as one step.

`crates/firmware` and `crates/platform-embassy` are **outside** the main
workspace (they build for a different target; they are in the `exclude` list).

Size measurement:

```
llvm-size -A crates/firmware/target/thumbv7em-none-eabihf/release/firmware
# llvm-size: ~/.rustup/toolchains/1.94.0-*/lib/rustlib/*/bin/llvm-size.exe
```

## Code style and language

- **Everything public-facing is English** (decided 2026-11-10): file/dir/script
  names, identifiers, test names, doc and code comments, `docs/`, ADRs, README,
  commit messages, PR text, log/error strings. Existing Turkish content
  (`kapilar.sh`, test names, comments, docs…) is migrated gradually: no bulk
  pass; translate what you touch or what stands out. Conversation with the owner stays Turkish.
- The first line of every source file is an SPDX header: `GPL-3.0-or-later` for
  the core, `Apache-2.0` for interfaces/tools/data.
- The unit is in the field name's suffix: `_rps`, `_mps2`, `_pa`, `_m`, `_mm`,
  `_1e7`. No newtype wrappers are used (they create friction in matrix math).
- The frame is also in the field name: `_ned` (world) or `_body` (body).
- Tests describe behavior, not field assignment: "division by zero does not
  panic", "unknown position is not permission".

## Known environment traps

- A backtick or a multi-line markdown code block inside a Bash heredoc causes a
  parsing error; use Write/Edit when writing files.
- `.gitignore` has `target/` (not the root `/target`): `crates/firmware/target`
  is a separate directory.
