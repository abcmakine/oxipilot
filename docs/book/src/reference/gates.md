# CI gates

`bash tools/ci/kapilar.sh [gate...]` runs them (all by default, in the
order `bicim lint test loom nostd bagimlilik lisans yasakli unsafe boyut hotpath
h7 senaryo boardlint docs jsbsim oxiboot`). The gates are run locally: GitHub Actions
is turned off for the repository (since 2026-11-20), although
`.github/workflows/ci.yml` still calls each gate as one step. Gate names
are still Turkish (`kapilar` = gates); they are migrated gradually.

| Gate | Checks |
|---|---|
| `bicim` | `cargo fmt --all --check` |
| `lint` | `cargo clippy --workspace --all-targets -D warnings` |
| `test` | `cargo test --workspace` |
| `nostd` | Every `core-*` crate plus `oxi-bus`, `oxi-plain`, `oxi-hal`, `oxi-drivers`, `oxi-board`, `oxi-mavlink`, `oxi-simlink`, `sim-physics`, `sim-sensors`, `sim-vehicles` build (`cargo check`) for `thumbv7em-none-eabihf` |
| `bagimlilik` | Dependency direction in the workspace: no `oxi-hal`, `platform-*` or `embassy*` under any `core-*` crate; `core-compliance` depends on no core crate but `core-types` (ADR-0003) |
| `lisans` | Third-party licences, from every committed `Cargo.lock` (the main workspace, `crates/firmware`, `crates/platform-embassy`, `crates/oxiboot`, `extras/*`): each entry with a `source` is looked up in the registry's unpacked sources, offline, so every target and the build and dev dependencies are covered (`tools/ci/licence.awk`). Its SPDX expression must hold with the accepted list alone (`LICENCES_ACCEPTED` in the script: MIT, Apache-2.0, BSD-2/3-Clause, Unicode, Zlib, ISC; one `OR` arm is enough, every `AND` part is owed; `docs/lisanslama.md` §3); any other licence, or none, fails, and so does a scan that cannot run. An entry that is not in the offline cache is printed by name as "not checked" (`LISANS_STRICT=1` makes it a failure). One named exception: `extras/stick-bridge` prints its BSL-1.0 and font-licence crates as "awaiting decision" until the tool leaves the repository. The scan is first run on a fixture (`tools/ci/fixtures/licence`). The project's own licence: every manifest and every SPDX header says `BSD-3-Clause`, source files carry the header, and the root `LICENSE` is the only licence text (ADR-0040) |
| `yasakli` | A text search of `crates/core-*/src` (comment lines skipped) for `f64`, `static mut`, `lazy_static`, `Instant::`, `now()`, `millis()`, `extern crate alloc`, `alloc::` |
| `unsafe` | `tools/ci/unsafe.awk` over every tracked `*.rs`: per file, the lines that use `unsafe` or declare a `static mut` (line comments skipped), and the crate roots with `#![forbid(unsafe_code)]`, must equal `tools/ci/unsafe-baseline.txt`; unsafe code needs a `SAFETY` note on its line or in the ten lines above (ADR-0032). `UNSAFE_WRITE=1` rewrites the baseline; say why in the PR |
| `boyut` | `crates/firmware` builds in release and fits the budget measured with `llvm-size`: flash (vector table, text, rodata, data) at most `FLASH_BUTCE_B` (1 MB), static RAM (data, bss, uninit) at most `RAM_BUTCE_B` (128 KB); both can be set from the environment |
| `hotpath` | The code reachable from the control interrupt (`TIM6_DAC`) in the default board's release firmware against `tools/hotpath/baseline.txt` (ADR-0026): per function at most 2 % or 8 instructions more, 1 % in total, and no new out-of-line call site. `HOTPATH_WRITE=1` rewrites the baseline; `HOTPATH_BOARDS` adds board builds. How to read it: [Timing](../architecture/timing.md#the-step-does-not-depend-on-the-rest-of-the-binary) |
| `h7` | The firmware for the H7 reference board (`boards/cube-orange.toml`) builds: `cargo build --release --no-default-features --features tier0,mcu-<mcu>` with `OXI_BOARD` set (target directory `target/<mcu>-<board>`), the MCU feature read from the board file's `mcu`; then flash (vector table, text, rodata, data) and static RAM (data, bss, uninit) are measured with `llvm-size` against the FLASH and RAM regions of the `memory.x` its `build.rs` generated from the MCU table's `[link]` (ADR-0033 BC7c, BC7d). `H7_BOARDS` names other H7 boards. Like `boyut` and `hotpath` it fails inside `.claude/worktrees/*` (Cargo finds the main checkout's workspace) |
| `senaryo` | `sim-runner --scenario scenarios`: every TOML scenario passes (exit 1 a check failed, 2 an invalid file) |
| `boardlint` | Every `boards/*.toml` against its MCU table, the driver manifest and the task manifest (`crates/firmware/tasks.toml`, placement and shared statics); with `--statics`, every `static` of `crates/firmware/src` and `crates/platform-embassy/src` must be a topic or in the manifest's `[[shared]]` inventory (ADR-0031 P5); images are written to `target/boards` |
| `loom` | `oxi-bus`'s `Smp` cell under the loom model checker (`RUSTFLAGS="--cfg loom"`, release, `target/loom`): one writer with two and three readers, N = 1, 2, 4, wrap-around, `latest`, an overlapping second publisher, the 64-bit count's carry; the `Shm` lane over a shared region, one writer image and one reader image over N = 1 and N = 2, and an attach racing the format (ADR-0031). `LOOM_MAX_PREEMPTIONS` deepens the search |
| `jsbsim` | Sets up `target/simvenv` with JSBSim (`JSBSIM_VERSION`, default 1.3.3), flies the hover profile through `sim-runner --external --expect-hover` and replays its log with `--tol 0` |
| `docs` | `paramgen --check` against `docs/book/src/reference/parameters.md`, and `mdbook build docs/book` (mdBook 0.4.40 must be installed) |
| `oxiboot` | OxiBoot ([its page](../subsystems/oxiboot.md), ADR-0042): in `crates/oxiboot` (its own workspace), `cargo fmt --check`, host `clippy -D warnings` and the host tests (decision table, write path with a power cut at every step, foreign images refused before erase); then for every `mcu/*.toml` with a `[boot_layout]` and an `mcu-<name>` feature in the crate, `clippy` and a release build for `thumbv7em-none-eabihf` (target directory `crates/oxiboot/target/<mcu>`), whose flash (vector table, text, rodata, data) and static RAM must fit the FLASH (the layout's OxiBoot region) and RAM of the `memory.x` its `build.rs` generated. A table with a layout and no feature is reported, not failed. It runs inside a worktree too |

What each gate catches when you extend the system is listed at the end
of every [how-to guide](../guides/index.md). Translations of the gate
names: [Glossary](glossary.md#ci-gates-toolscikapilarsh).
