# Oxipilot — working notes

A Rust autopilot that runs from a single core, aimed at air, land and sea;
today multirotor, with the plane behind a feature (`class-plane`,
ADR-0052); rover, sub and VTOL are skeleton folders only (ADR-0053).
Rust 1.94 is pinned; targets: host (tests) + `thumbv7em-none-eabihf` (F405).

## Sessions and token budget (read this first)

Context is the cost: every turn re-reads the whole session. So:

1. **One task, one session.** The coordinator session holds the plan, the
   conversation with the owner, the hardware and the merges. Work that
   stands on its own goes to a worker session with a brief and is closed
   when it reports. Small things (a few commands, one file) stay where
   they are: a new session pays to rebuild its context. Consecutive jobs
   in the same area go to the same worker session, not a new one
   (DL305).
2. **A brief names its files.** Area (table below), the files or folders
   to read and to change, the ADR or decision-log row it rests on, what
   done looks like, which gates to run. A worker does not read outside
   its brief; if it needs to, it says so in its report instead.
3. **Two sessions never write the same files.** The `Autopilot` methods
   are split by topic in `core-autopilot/src/` (`lib.rs` holds the types,
   constants and `step`; at the root topics such as `supervise`,
   `failsafe`, `rc`, `commands`, `mission`, `arming`, `mixer`,
   `battery`, `fence/`, `navigator/`; multirotor-only code, the control
   step among it, in `multirotor/`, plane code in `plane/`, the `step()`
   tests in `tests/`, one file per topic), the firmware's in
   `firmware/src/` (the roots `main.rs`, `main_m4.rs`, `main_k3.rs` only
   declare modules; each target's own code is in `targets/stm32/`,
   `targets/m4/`, `targets/k3/`; shared topics such as `link`,
   `commands`, `telemetry`, `log`, `motors` at the root). One file per topic: `ls` the folder, it is the list.
   One writer per file at a time (DL354).
4. **Read narrowly.** Search first, then read the lines around the hit.
   Never read whole: `crates/core-autopilot/src/lib.rs` (1150 lines),
   `crates/core-estimator/src/lib.rs` (1250) and its `tests.rs` (1500),
   `log.rs`
   (1400) and `link.rs` (900), `docs/work-packages.md` (4250),
   `docs/plan/project-plan.md`, and the ADRs over 900 lines (0024, 0031,
   0033, 0041, 0042: read the section the brief names, found by its
   heading). A decision-log row is read by its id: the rows are in
   `docs/decisions/` (one file per hundred ids; the index is
   `docs/decision-log.md`), a row is one long line: search `^| DLnnn `. The reference trees (`Desktop/referans`) only when the brief
   asks, and every read is logged in `docs/clean-room-policy.md`.
5. **Keep output small.** Pipe builds, tests and gates through `tail` or
   `grep`; write long output to a file under `target/` and read the part
   that matters.
6. **Gates.** A worker runs its area's tier: `bash tools/ci/gates.sh
   <tier>` with the tier of the Areas table below (`quick` is
   `fmt lint test`; a change touching only `docs/` and `*.md` files runs
   `docs`, which is `docs fmt`; `--dry-run` lists the gates). All 16
   (`full`, the default) are run once, by the coordinator, before a merge,
   with `DOCS_FINAL=1` after `tools/ci/dl-assign.sh` (DL302). Read
   an area's traps (below, and the area's own `CLAUDE.md`) before the
   first run, not after it fails.
7. **Hardware is the coordinator's alone.** A worker never flashes, arms,
   sends a command to a board, or opens a serial or Bluetooth port.
   **Bench before polish** (DL303): a worker whose change runs on a
   board reports as soon as its area gates pass, so the coordinator can
   test it on the board first; PR text and book polish come after the
   bench result. Nothing that runs on a board is merged before it has been
   seen on that board, or its PR says plainly that it was not. The Cube's
   bench command is `bash tools/bench/cube-flash.sh` (`--pack-only` opens
   no port).
8. **A worker's report is short:** what changed (files), what was run and
   its result, what is not done or not verified. No retelling.

### Areas

Every area but Docs also runs `fmt`, `lint` and `test`. The tier runs them
all: `bash tools/ci/gates.sh <tier>`.

| Area | Paths | Tier: its gates | Read first |
|---|---|---|---|
| Core | `crates/core-*`, `crates/params`, `crates/report`, `tools/paramgen`, `tools/magtable`, `tools/nngen`, `tools/nn-train`, `models/` | `core`: `nostd`, `hotpath`, `scenarios`, `forbidden` | the ADR in the brief; book `subsystems/` page of the topic |
| Firmware and platform | `crates/firmware`, `crates/platform-embassy`, `crates/hal`, `crates/drivers`, `crates/osd`, `crates/esc`, `crates/platform-host` and `crates/platform-hil` (empty placeholders), `tools/fwstamp`, `tools/hotpath`, `tools/sizecheck`, `tools/blprobe`, `tools/bench`, `tools/fw-build.sh`, `tools/release.sh`, `tools/release/` | `firmware`: `size`, `hotpath`, `unsafe`, `boardlint` | `crates/firmware/CLAUDE.md` |
| ESP32 portability check | `extras/esp32-sih` (own workspace: the core and a simulated plant on an ESP32; not a flight controller) | no gate covers it: `cargo test --release` in its folder | its `README.md` |
| Bootloader | `crates/oxiboot` (own workspace; its logic is host-tested) | `boot`: `oxiboot`, `unsafe`, `nostd` | ADR-0042; book `subsystems/oxiboot.md` |
| Boards | `boards/`, `mcu/`, `crates/board`, `tools/boardlint` | `boards`: `boardlint` | book `guides/add-board.md` |
| Protocols | `crates/mavlink`, `crates/crtp`, `crates/plain*`, `crates/bus` | `protocols`: `nostd`, `loom` | book `reference/mavlink.md` |
| Log and replay | `crates/log`, `tools/logdec`, `tools/logget`, `tools/replay` | `quick` | book `subsystems/log-and-replay.md` |
| Simulation | `sim/*`, `scenarios/`, `tools/msp-bench` | `quick`, then `scenarios`, `jsbsim` | book `architecture/validation.md` |
| Docs | `docs/`, the `CLAUDE.md` files, `site/` (its board pages are written by `tools/release/site.pl`) | `docs`: `docs`, `fmt` (no `lint`, `test`) | - |
| Gates | `tools/ci` (the coordinator's: a worker proposes a gate change in its report) | `full` | book `reference/gates.md` |
| Ground station | separate repo `abcmakine/oxideck` (ADR-0011) | its own | contract is MAVLink 2 |

## Where to look

| Question | File |
|---|---|
| Which work package is next | `docs/roadmap.md` for the phases; for the packages started since 2026-11-24 the staged plan inside their ADR: 0033 (BC7a..), 0041 (E1..E10, not the roadmap's Phase E), 0042 (OB1..), 0043 (PM1..), 0047 (DM1..), 0048 (AO1..), 0056 (NV1..), 0057 (NP1..), 0058 (RC1..), 0059 (K1..) |
| What was done and measured up to 2026-11-21 | `docs/work-packages.md` (frozen, DL293; search it; do not read it whole) |
| What runs on which board, open bench checks | `docs/hardware-status.md`; `docs/bench/<board>.md` (ids `GP*`, `CO*`, `SW*`) |
| What comes next, in phases and steps | `docs/roadmap.md` |
| How the system works today (developer book, English) | `docs/book/` (mdBook); its introduction's "Start here" lists five pages |
| The system at a glance | `docs/book/src/diagrams/*.svg` |
| Why a decision was made this way | `docs/adr/` (0001..0059; index with one line each: book `contributing/decisions.md`) |
| What was decided during the work, by whom, where it is written | `docs/decision-log.md` (a row for every decision taken in a session) |
| Gaps against PX4, ArduPilot, Betaflight, INAV (review of 2026-11-21) | `docs/reference-comparison-2026-11-21.md` |
| The project's licence (BSD-3-Clause) and the dependency policy | `docs/licensing.md` |
| Code copying rules | `docs/clean-room-policy.md` |
| The core's entry point (`Autopilot::step`) | `crates/core-autopilot` |
| Shared types (`Inputs`/`Outputs`, time, events) | `crates/core-types` |
| Hardware surface (port contract) | `crates/hal` + ADR-0010 |

## Binding rules (not recommendations, CI gates)

1. **The core cannot see the HAL.** `oxi-hal`, `platform-*`, `embassy-*` cannot
   appear in the dependency tree of the `core-*` crates (ADR-0003). The whole
   repository is BSD-3-Clause (ADR-0040), so there is no licence direction
   between crates any more; the HAL still uses `u64` µs, not `Timestamp`
   (ADR-0010), and `sim-physics`/`sim-sensors`/`sim-vehicles` still carry
   their own small vector types.
2. **Time is an argument.** There is no `now()`, `Instant::now()`, `millis()`
   in the core. Time enters `step()` as a parameter.
3. **No global mutable state.** No `static mut`, singleton, `lazy_static` —
   two autopilot instances must be able to run side by side in one process.
4. **No allocation after init.** A crate that uses `alloc` does not enter the
   core.
5. **No `f64`.** The F405 FPU is single precision. Latitude/longitude are
   integer-scaled (`lat_1e7`).
6. **No panics in the core.** An out-of-range index returns `None`, division
   by zero produces a neutral value, a `NaN` input is pulled to the safe side.
7. **Size budget.** Every board's image fits the flash and RAM regions of
   its MCU table (gate `size`, ADR-0049); if one does not, the PR is rejected. History:
   `docs/work-packages.md` → "Size history" (its last row is of
   2026-11-21; later sizes are in the notes of each package's ADR).
8. **The control loop is not async** (ADR-0002). Async is for I/O only.
9. **The step's machine code does not depend on the rest of the binary**
   (ADR-0026): per-step driver code out of line with plain index loops, no
   machine outliner; gate `hotpath` (`HOTPATH_WRITE=1` to accept, with a reason).
10. **`unsafe` is allowed but inventoried** (ADR-0032): with a `SAFETY` note;
    gate `unsafe` (`UNSAFE_WRITE=1` to accept, with a reason). Crate roots
    that carry `#![forbid(unsafe_code)]` keep it unless the PR says why not.

## Commands

```
cargo test                                   # host tests (workspace)
cargo clippy --all-targets -- -D warnings    # lint gate
cargo check -p <crate> --target thumbv7em-none-eabihf   # no_std verification
cd crates/firmware && cargo build --release  # F405 binary
cargo run --release -p sim-runner -- --alt 10 --duration 3   # SITL
cargo run --release -p sim-runner -- --scenario scenarios   # TOML scenarios (0 passed / 1 failed / 2 invalid)
cargo run --release -p replay -- target/u.oxl   # re-run a log in the core
bash tools/ci/gates.sh [gate|tier...]    # all 16 gates (full), or the named gates and tiers
bash tools/ci/gates.sh --dry-run core    # the gates a tier runs, none run
bash tools/ci/dl-assign.sh                  # coordinator, before a merge: ids for the `DL-new` rows
bash tools/bench/cube-flash.sh --pack-only  # Cube image built and packed (the load is the coordinator's)
bash tools/ci/panic-lints.sh                 # panic-lint hits per core crate (a count, not a gate)
cd crates/oxiboot && cargo test              # OxiBoot's logic on the host
cd crates/oxiboot && cargo build --release --target thumbv7em-none-eabihf   # OxiBoot for the F405
```

Gate names: `fmt lint test loom nostd deps licence forbidden unsafe size
hotpath scenarios boardlint docs jsbsim oxiboot` (`size` builds every board file
with `tools/fw-build.sh` and checks it against its MCU's regions; `oxiboot` tests
OxiBoot on the host and builds it for each chip family within its region; no gate
names a board or a chip family, ADR-0049). GitHub Actions is off (since
2026-11-20): the gate is this script, run locally, and a PR says "locally".

In every work package the relevant page of the developer book is updated in
the same PR, and every decision gets a row in `docs/decisions/` (the file of its hundred)
and a line in the index `docs/decision-log.md`, with the id `DL-new` (see the
rules at the top of the log; DL300); only an architectural change
gets an ADR. The
parameter page is generated: `cargo run -p paramgen -- --write
docs/book/src/reference/parameters.md`. The `docs` gate checks both.

`crates/firmware`, `crates/platform-embassy` and `crates/oxiboot` are
**outside** the main workspace (in the `exclude` list). The stick bridge
(`extras/stick-bridge`, ADR-0038) left the repository on 2026-11-26
(DL248); it is kept on the branch `archive/stick-bridge`.

## Code style and language

- **One topic per file** (DL354, DL365). The topic decides, not the
  line count: when a file holds two topics they go into two files,
  however short each one is. About 800 lines is a warning, not a limit:
  a file past it is looked at again for a second topic hiding inside,
  and the PR says why it stays whole if it is one topic. A split moves
  code only. A new topic goes into its own module, never into
  `core-autopilot/src/lib.rs` or a firmware root (`main.rs`, `main_m4.rs`,
  `main_k3.rs`): those are thin roots (types, constants, `step`; the
  modules an image carries). A firmware file that one target alone
  compiles goes into `firmware/src/targets/<target>/`.
  A new `Autopilot` method goes into the file of its topic, a new guard
  (a supervision rule that cuts, lands or disarms) into
  `core-autopilot/src/multirotor/guards/` or a module of its own beside it.
  Multirotor-only code lives in `core-autopilot/src/multirotor/`; each
  other vehicle class has its folder beside it (ADR-0046): `plane/` holds
  code, `rover/`, `sub/`, `vtol/` a comment only until their first stage.
- **Everything public-facing is English** (decided 2026-11-10): names,
  identifiers, comments, `docs/`, ADRs, commit messages, PR text, log and
  error strings. Existing Turkish content is translated when touched.
  Conversation with the owner stays Turkish.
- The first line of every source file is an SPDX header: `BSD-3-Clause`,
  the same for every file (ADR-0040; the `licence` gate checks it).
- The unit is in the field name's suffix: `_rps`, `_mps2`, `_pa`, `_m`, `_mm`,
  `_1e7`; the frame too: `_ned` (world) or `_body` (body). No newtype wrappers.
- Tests describe behavior, not field assignment: "division by zero does not
  panic", "unknown position is not permission".

## Known traps

- A backtick or a multi-line code block inside a Bash heredoc breaks the
  shell tool's parser: write files with Write/Edit, then run them.
- `.gitignore` has `target/` (not the root `/target`): `crates/firmware/target`
  is a separate directory.
- All 16 gates run inside `.claude/worktrees/*` (DL246): `crates/firmware`
  and `crates/platform-embassy` carry their own `[workspace]`, as
  `crates/oxiboot` does. Never remove those tables: without one, cargo
  walks past the worktree's root manifest (which only excludes the crate)
  up to the main checkout's workspace and refuses the build.
- The same commit built in two checkouts gives the same `hotpath`
  functions, instructions and call sites, but the byte totals can differ
  by a few bytes (seen: 4 B in one function's literal pool, 8 B of flash).
  Compare sizes between commits in the same checkout.
- `licence` reads the lock files against the offline registry cache: a
  crate it prints as "not checked" was never downloaded on this machine.
- **A new parameter** (book `guides/add-parameter.md`, ADR-0043) is one
  field line in the `group!` of the module that reads it (its crate's
  `params.rs`; a new group is also one line in the `table!` of
  `core-autopilot/src/params.rs`), then `paramgen`. There is no index or
  count to keep: names, ranges and duplicates are checked at compile time.
  A field in a group the step reads moves the step's machine code: expect
  `hotpath` to ask for its baseline. The firmware reads fields
  (`table.vtx.power_mw`) and changes when a field it reads is renamed.
- **A new `static` in the firmware or the platform layer** is listed in
  `crates/firmware/tasks.toml`, and nothing else: no test holds a total
  (DL301). `boardlint --statics` refuses a static that is not
  listed and a listed one that the sources do not have; the tests in
  `tools/boardlint/tests/boards.rs` and `crates/board/src/placement/tests.rs`
  compare its counts with the manifest.
