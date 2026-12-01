# CI gates

`bash tools/ci/gates.sh [gate...]` runs them (all by default, in the
order `fmt lint test loom nostd deps licence forbidden unsafe size hotpath
scenarios boardlint docs jsbsim oxiboot`). No gate names a board or a chip
family (ADR-0049): each loops over `boards/*.toml` or `mcu/*.toml`. The gates are run locally: GitHub Actions
is turned off for the repository (since 2026-11-20), although
`.github/workflows/ci.yml` still calls each gate as one step.

**Tiers** (DL302). A name on the command line is a gate or a tier, a
named set; the gates run in order, each once. `--dry-run` prints the gates
a command line runs and runs none.

| Tier | Gates | For |
|---|---|---|
| `quick` | `fmt lint test` | every change, first |
| `core` | quick, `nostd hotpath scenarios forbidden` | `crates/core-*`, `crates/params`, `crates/report`, `tools/paramgen`, `tools/magtable` |
| `firmware` | quick, `size hotpath unsafe boardlint` | the firmware and platform area |
| `boot` | quick, `oxiboot unsafe nostd` | `crates/oxiboot` |
| `boards` | quick, `boardlint` | `boards/`, `mcu/`, `crates/board`, `tools/boardlint` |
| `protocols` | quick, `nostd loom` | `crates/mavlink`, `crates/crtp`, `crates/plain*`, `crates/bus` |
| `docs` | `docs fmt` | a change that touches only `docs/` and `*.md` files |
| `full` | all 16 | the coordinator, once before a merge; the default with no name |

The tier `docs` takes the docs gate's name: `gates.sh docs` runs `fmt`
with it.

| Gate | Checks |
|---|---|
| `fmt` | `cargo fmt --all --check` |
| `lint` | `cargo clippy --workspace --all-targets -D warnings`. Then the panic lints (binding rule 6), denied in the library code of the crates that count zero hits (`PANIC_LINTS_DENIED` in the script): `unwrap_used` and `expect_used` in every `core-*` crate, `oxi-params`, `oxi-plain` and `oxi-report`; `panic` in all of those but `core-estimator`; `arithmetic_side_effects` in `core-vehicle`, `core-mission`, `core-failsafe`, `core-compliance`; `indexing_slicing` in `core-failsafe`, `core-compliance`, `oxi-report`. `bash tools/ci/panic-lints.sh` counts the rest (`target/panic-lints/counts.txt`) |
| `test` | `cargo test --workspace` |
| `nostd` | Every `core-*` crate plus `oxi-bus`, `oxi-plain`, `oxi-hal`, `oxi-drivers`, `oxi-board`, `oxi-mavlink`, `oxi-simlink`, `sim-physics`, `sim-sensors`, `sim-vehicles` build (`cargo check`) for every distinct `[[core]] target` of `mcu/*.toml` (ADR-0049; today `thumbv7em-none-eabihf` and `xtensa-esp32-none-elf`), with the toolchain the core names (`toolchain`, absent: the pinned one) and `-Zbuild-std=core` where that toolchain has no prebuilt core library for the target. A target whose toolchain is not installed is reported "skipped", not failed |
| `deps` | Dependency direction in the workspace: no `oxi-hal`, `platform-*` or `embassy*` in the normal dependency tree of any `core-*` crate, on any target and with all of the crate's features on; `core-compliance` depends on no core crate but `core-types` (ADR-0003). If `cargo tree` fails or names no core crate, the gate fails |
| `licence` | Third-party licences, from every committed `Cargo.lock` (the main workspace, `crates/firmware`, `crates/platform-embassy`, `crates/oxiboot`): each entry with a `source` is looked up in the registry's unpacked sources, offline, so every target and the build and dev dependencies are covered (`tools/ci/licence.awk`). Its SPDX expression must hold with the accepted list alone (`LICENCES_ACCEPTED` in the script: MIT, Apache-2.0, BSD-2/3-Clause, Unicode, Zlib, ISC; one `OR` arm is enough, every `AND` part is owed; `docs/licensing.md` §3); any other licence, or none, fails, and so does a scan that cannot run. An entry that is not in the offline cache is printed by name as "not checked" (`LICENCE_STRICT=1` makes it a failure). There is no exception (the one there was left with `extras/stick-bridge`, DL248). The scan is first run on a fixture (`tools/ci/fixtures/licence`). The project's own licence: every manifest and every SPDX header says `BSD-3-Clause`, source files carry the header, and the root `LICENSE` is the only licence text (ADR-0040) |
| `forbidden` | A text search (comment lines skipped) of the sources of every local crate a `core-*` crate links (today `core-*`, `oxi-params`, `oxi-plain`; read from `cargo tree`, proc-macro crates left out) and of `crates/report` and `crates/bus`, for: `f64`; `static mut`, `lazy_static`, `once_cell`, `OnceLock`/`OnceCell`, `LazyLock`/`LazyCell`, `thread_local!`, a `static` whose type holds an atomic, a cell or a lock; `Instant::`, `SystemTime`, `now()`, `millis()`; `extern crate alloc`, `alloc::`; `async`, `.await`. No allow list (no hit today). The pattern is first run on two fixtures (`tools/ci/fixtures/forbidden`): every line of one must be caught, no line of the other |
| `unsafe` | `tools/ci/unsafe.awk` over every tracked `*.rs`: per file, the lines that use `unsafe` or declare a `static mut` (line comments skipped), and the crate roots with `#![forbid(unsafe_code)]`, must equal `tools/ci/unsafe-baseline.txt`; unsafe code needs a `SAFETY` note on its line or in the ten lines above (ADR-0032). `UNSAFE_WRITE=1` rewrites the baseline; say why in the PR |
| `size` | Every `boards/*.toml` is built by `tools/fw-build.sh <board>`: the feature `mcu-<mcu>` from the board file's `mcu`, the target from its MCU table's `[[core]] target`, `OXI_BOARD` set, target directory `crates/firmware/target/<mcu>-<board>`. Then `sizecheck` measures flash (vector table, text, rodata, data) and static RAM (data, bss, uninit; the stack is not counted) from the ELF's section headers against the FLASH and RAM regions of the `memory.x` the firmware's `build.rs` generated from the MCU table: FLASH is the firmware slot of the `[boot_layout]` (the F405's slot A, 576 KB less the 512-byte image header) or the region moved up by the board's app offset. There is no budget in the script. A board whose MCU has no firmware feature yet (`cube-orange-plus`) is reported, not failed (ADR-0049). It runs in a git worktree too: `crates/firmware` and `crates/platform-embassy` are their own workspace roots, so Cargo does not look for a workspace above them |
| `hotpath` | For every board file that builds (the builds of `size`), the code reachable from the control interrupt (`TIM6_DAC`) in its release firmware against that board's own baseline `tools/hotpath/baseline/<board>.txt` (ADR-0026, ADR-0049 G3): per function at most 2 % or 8 instructions more, 1 % in total, and no new out-of-line call site. A board with no baseline fails. `HOTPATH_WRITE=1` rewrites every board's baseline, `HOTPATH_WRITE="<board> ..."` only those. How to read it: [Timing](../architecture/timing.md#the-step-does-not-depend-on-the-rest-of-the-binary) |
| `scenarios` | `sim-runner --scenario scenarios`: every TOML scenario passes (exit 1 a check failed, 2 an invalid file) |
| `boardlint` | Every `boards/*.toml` against its MCU table, the driver manifest and the task manifest (`crates/firmware/tasks.toml`, placement and shared statics); with `--statics`, every `static` of `crates/firmware/src` and `crates/platform-embassy/src` must be a topic or in the manifest's `[[shared]]` inventory, and every listed static must exist (ADR-0031 P5); images are written to `target/boards`. No test holds a total of statics or a count per class: the tests compare the run's summary line with the manifest (DL301) |
| `loom` | `oxi-bus`'s `Smp` cell under the loom model checker (`RUSTFLAGS="--cfg loom"`, release, `target/loom`): one writer with two and three readers, N = 1, 2, 4, wrap-around, `latest`, an overlapping second publisher, the 64-bit count's carry; the `Shm` lane over a shared region, one writer image and one reader image over N = 1 and N = 2, and an attach racing the format (ADR-0031). `LOOM_MAX_PREEMPTIONS` deepens the search |
| `jsbsim` | Sets up `target/simvenv` with JSBSim (`JSBSIM_VERSION`, default 1.3.3), flies the hover profile through `sim-runner --external --expect-hover` and replays its log with `--tol 0` |
| `docs` | `paramgen --check` against `docs/book/src/reference/parameters.md`, and `mdbook build docs/book` (mdBook 0.4.40 must be installed); then the placeholder decision-log ids (DL300): on a branch they must be consistent (`tools/ci/dl-assign.sh --check`: every placeholder row has an index line, every reference a row), and with `DOCS_FINAL=1`, which the coordinator sets before a merge, none may be left |
| `oxiboot` | OxiBoot ([its page](../subsystems/oxiboot.md), ADR-0042): in `crates/oxiboot` (its own workspace), `cargo fmt --check`, host `clippy -D warnings` and the host tests (decision table, write path with a power cut at every step, foreign images refused before erase); then for every `mcu/*.toml` with a `[boot_layout]` and an `mcu-<name>` feature in the crate, `clippy` and a release build for the target and toolchain of the table's first `[[core]]` (target directory `crates/oxiboot/target/<mcu>`; ADR-0049 G4), whose flash `sizecheck` measures against the layout's OxiBoot region, and whose static RAM against the RAM of the `memory.x` its `build.rs` generated where the family links with one (the ESP32 links with its own `oxiboot-esp32.x`, whose RAM the linker checks). A table with a layout and no feature, or whose toolchain is not installed, is reported, not failed. It runs inside a worktree too |

What each gate catches when you extend the system is listed at the end
of every [how-to guide](../guides/index.md). A short list of the gates: [Glossary](glossary.md#ci-gates-toolscigatessh).
