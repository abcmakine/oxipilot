<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0049: Gates, tools and bench scripts work from every board and MCU file

**Status:** Proposed (2026-12-01), by a worker session for the
coordinator; decision-log row DL367. An audit with no code change: the
findings and a staged plan. `tools/ci` is the coordinator's; the owner
decides. Stages G1..G4 implemented by a worker session on 2026-12-01
(DL-new-g1..g4, "Implementation notes" below); G5 and G6 open. Records the owner's remark of 2026-12-01 that a gate named
`h7` among the gates is absurd, and the request to find and remove every
case like it.

## Context

The owner's standing rule: no board-specific code. Pins, timers,
addresses and speeds live in `boards/*.toml` and `mcu/*.toml`, nothing
branches on a board name, and a new board is only a board file. The
firmware's sources follow it (the family `cfg` lines are planned away in
ADR-0033's FC1..FC6, DL364). The gates, tools and bench scripts do not:
three gates are tied to a family or a board.

- `h7` builds `boards/cube-orange.toml` alone.
- `size` measures the default (F405) build alone, against a hard-coded 1 MB / 128 KB.
- `hotpath` measures the default board alone.

The bench command is named after the Cube, and two build scripts fall back to the GEPRC.
Each new board or family so far has meant a new gate, an environment
variable (`H7_BOARDS`, `HOTPATH_BOARDS`) or a branch.

Boards today: `crazyflie-2-1`, `example-f405`, `geprc-f405-hd` (F405),
`cube-orange` (H743), `cube-orange-plus` (H757, no firmware feature yet).
MCU tables: `stm32f405`, `stm32h743`, `stm32h757`, `esp32` (OxiBoot only).

## Findings

Line numbers are of commit `9bbad19`. "Legitimate" means the case stays,
with the reason given.

| # | What, where | Why it is specific | Generic replacement | Risk and cost |
|---|---|---|---|---|
| F1 | Gate `h7`, `tools/ci/gates.sh:451-494`; `H7_BOARDS` defaults to `cube-orange` (`:466`) | A gate for one family, building one board | Fold into one board-build gate (F2): every `boards/*.toml` is built with its own `mcu-<mcu>` feature and measured against its own `memory.x` regions. `h7` disappears; 16 gates | The tiers `firmware` and `full` lose a name; docs listing 17 gates change (F12) |
| F2 | Gate `size`, `gates.sh:415-449`, `FLASH_BUDGET_B`/`RAM_BUDGET_B` at `:33-36` (F405 physical 1 MB / 128 KB), "F405 size" texts | Measures only the default build, against one chip's numbers written in the script | `size` = for each board file: a board whose MCU has an `mcu-<name>` feature in `crates/firmware/Cargo.toml` is built (`target/<mcu>-<board>`, as `h7` does now), and its flash and static RAM are compared with the FLASH and RAM regions of the `memory.x` that its `build.rs` generated from the MCU table. A board whose MCU has no feature yet (`cube-orange-plus`) is reported, not failed, as the `oxiboot` gate already does. The budget is the region, so the constants go | The F405 check gets stricter: FLASH becomes slot A of layout L1 (576 KB), not 1 MB, which is the true limit since OB3. The current F405 image must be measured against it in stage 2. Run time: 4 release builds instead of 2 (cold about 1-2 min each, incremental seconds). Disk: one target dir per board |
| F3 | Gate `hotpath`, `gates.sh:497-532`: default build only; `HOTPATH_BOARDS` checks other boards against the *same* baseline, which the comment says cannot match (DM2: each image carries only its board's drivers) | One board's step is guarded, the others are not | One baseline per board, `tools/hotpath/baseline/<board>.txt`, each board that builds measured against its own, reusing F2's build. A board with no baseline fails with "write it with `HOTPATH_WRITE=1`": a new board adds a data file, not code. `HOTPATH_BOARDS` goes | The existing `baseline.txt` becomes `baseline/geprc-f405-hd.txt` (rename only, no change). Three new baselines written once. The root `TIM6_DAC` is the firmware's interrupt on both families today (`crates/firmware/src/setup.rs:303`), so the root does not depend on the board |
| F4 | Gate `nostd`, `TARGET="thumbv7em-none-eabihf"` at `gates.sh:31`, used by `nostd`, `size`, `h7`, `hotpath`, `oxiboot` | The target is written once in the script, not read from the MCU tables, which carry it (`[[core]] target`) | `nostd` checks the core crates for every distinct `[[core]] target` of `mcu/*.toml` (one today). The ELF paths take the target from the board's MCU table | None today: the set is one target. A table with a new target (a RISC-V chip) makes the gate check it with no edit |
| F5 | Gate `oxiboot`, `gates.sh:628-676`: loops over tables with `[boot_layout]` (generic) but hard-codes `$TARGET`, the `mcu-` feature prefix and the `memory.x` region parse. The ESP32 build uses feature `xtensa-esp32` (`crates/oxiboot/Cargo.toml`) with the Espressif toolchain, so the loop never sees it (the open proposal OB-E3, ADR-0042) | One family left out by naming, the target and toolchain fixed in the script | One feature name for every table, `mcu-<table>`. The target from the table's `[[core]] target` (the ESP32 table gets a `[[core]]` with `xtensa-esp32-none-elf` and a toolchain field, e.g. `toolchain = "esp"`). The size limit is read from the layout's OxiBoot region by the size tool (F7), not parsed from `memory.x`, since the ESP32 links with `oxiboot-esp32.x`. A table whose toolchain is not installed is reported "skipped: toolchain not installed", not failed. This absorbs OB-E3; OB6's H743 build joins the loop by adding its feature, with no gate edit | The rename `xtensa-esp32` to `mcu-esp32` touches `crates/oxiboot/build.rs:161-180` and the `.cargo/config.toml` alias. ESP32 build adds about 1-2 min where the toolchain exists. The oxiboot-h7 session (OB6) writes `crates/oxiboot/Cargo.toml` too: one writer at a time |
| F6 | Default board and MCU: `crates/firmware/build.rs:279` and `crates/drivers/build.rs:23` (`DEFAULT_BOARD = geprc-f405-hd`), `default = ["mcu-stm32f405"]` in `crates/firmware/Cargo.toml:55` and `crates/oxiboot/Cargo.toml:31` | A plain `cargo build` silently means the GEPRC. The gates `size` and `hotpath` rely on that | Stage 1 makes every gate and bench script name the board explicitly (F8), so no gate depends on the default. Removing the defaults themselves (build fails without `OXI_BOARD` and a feature, with a message naming `tools/fw-build.sh`) is an open choice for the owner (below) | Removing them breaks a bare `cargo build`/`cargo check` and the editor's check of `crates/firmware` until rust-analyzer is given a feature. Keeping them leaves one board name in two build scripts, never used by a gate |
| F7 | `tools/sizecheck`: a placeholder that prints "not implemented yet"; the same `llvm-size` + awk region parse is copied three times in `gates.sh` (`:420-436`, `:476-489`, `:661-667`) | Not board-specific, but the duplication is where the per-family differences crept in | `sizecheck --elf E --memory-x M` (or `--mcu T --region R` for a layout region): sums the flash and RAM sections, compares them with the region and exits non-zero over it. Every size check uses it | Small Rust tool in the main workspace; it removes about 40 lines of awk from `gates.sh` |
| F8 | "Board file to build" logic (read `mcu` from the board file, pick `mcu-<mcu>`, `OXI_BOARD`, target dir) duplicated in `gates.sh:467-475` and `tools/bench/cube-flash.sh:28-29,67-69` | Each copy names a board or a family | One script, `tools/fw-build.sh <board>`, used by `size`, `hotpath` and the bench script, printing the ELF and `memory.x` paths | None; build output unchanged |
| F9 | `tools/bench/cube-flash.sh`: `BOARD=cube-orange`, `MCU=stm32h743` (`:28-29`), output `target/h7.dis`, name | The bench command of one board | `tools/bench/flash.sh --board <name>`. The pack and load path is chosen from the board file: a board with `[boot.interim]` uses `fwstamp apj`, the `.apj` unpacker and the PX4-style serial loader; a board on a `[boot_layout]` uses `fwstamp pack` and OxiBoot's load. `cube-flash.sh` stays a one-line wrapper while the coordinator's habits move | Bench-only; the coordinator tests it on the Cube. Disassembly goes to `target/<board>.dis` |
| F10 | `tools/bench/cube-load.ps1`, `cube-pack.pl`, `bl-load.ps1` | **Legitimate in substance:** they speak the PX4-style serial bootloader that the Cube shipped with (`[boot.interim]`, ADR-0042 9.2 stage 1), a foreign protocol no generic path can replace. Only the names are the board's | Name them by protocol, not board (`px4bl-load.ps1`, `px4bl-unpack.pl`, `mav-reboot-load.ps1`); chosen by `[boot.interim]`, never by board name. They are deleted with `[boot.interim]` at stage 2 of 9.2 | Rename only |
| F11 | `tools/fwstamp/src/main.rs:136`: `if family == "esp32"` takes the ESP app payload path | **Legitimate:** keyed on the MCU table's data, not a board name. The ESP image format follows from the family's toolchain. A later tidy could key it on a layout field (`payload = "esp-app"`) | None now | - |
| F12 | Docs listing gates: `CLAUDE.md` "Gate names", the Areas table (`firmware` tier), "Commands" (`cube-flash.sh`); book `reference/gates.md:4-5,17,37-39`; `crates/firmware/CLAUDE.md` "Build" | Name the `h7` gate, the F405 budget, the default board | Rewritten with the stages: 16 gates, `size` "every board builds and fits its MCU's regions", per-board `hotpath` | Docs gate only |
| F13 | Tests that name real files: `tools/boardlint/tests/boards.rs:154-227` (F405 and H743 table mistakes, Cube DMAMUX streams), `:450` (statics inventory run on the GEPRC file), `crates/board/src/placement/tests.rs:11` (`include_str!` of `mcu/stm32f405.toml`) | **Legitimate:** fixtures that assert known values of a real table; `all_boards_in_the_repo_pass` (`:48`) already reads `boards/` whole. The inventory check does not depend on which board carries it | None | - |
| F14 | `crates/firmware` and `crates/platform-embassy` are outside the workspace, so `fmt` and `lint` never see them (only `oxiboot` lints its own crate per MCU) | Not board-specific, found on the way; it is why family code can drift unseen | The board-build gate also runs `cargo fmt --check` once and `cargo clippy --release -D warnings` once per MCU feature | May surface existing warnings to fix first; about 1 min per MCU |

Not covered here, as the brief says: the firmware's `cfg(oxi_family)`
lines (ADR-0033 FC1..FC6, DL364), and the per-MCU features in
`crates/firmware/Cargo.toml`, which Cargo needs (ADR-0033 Decision 1).

## Decision (proposed)

No gate, tool or script names a board or a chip family. Each one loops
over `boards/*.toml` or `mcu/*.toml` and reads from the file what it
needs: target, feature, regions, loader, toolchain. A new board is a board file plus, when it
has a new step, its `hotpath` baseline (data). A new family is a table and
a feature. A board or table whose build does not exist yet is reported,
not failed, so adding a file never breaks the gates.

**Open choice for the owner (F6):** remove the default board and MCU
from the build scripts and `Cargo.toml` (a bare `cargo build` then stops
and names `tools/fw-build.sh`), or keep them as a developer convenience
that no gate uses. Recommendation: keep them until stage 5 has run a
week. Then remove them, giving rust-analyzer the feature in
`.vscode/settings.json`.

## Stages

Each stage is one PR, gates run locally, coordinator merges.

| Stage | Files | Done when |
|---|---|---|
| G1: one build path | new `tools/fw-build.sh`; `tools/sizecheck/src/main.rs` (real tool); `tools/bench/cube-flash.sh` calls `fw-build.sh` | `fw-build.sh cube-orange` and `fw-build.sh geprc-f405-hd` print ELF and `memory.x`; `sizecheck` on both gives the same numbers as today's `h7` and `size` |
| G2: `size` over every board, `h7` removed | `tools/ci/gates.sh` (`gate_size`, `gate_h7` deleted, `ALL_GATES`, `tier_gates`); `CLAUDE.md`; book `reference/gates.md`; `crates/firmware/CLAUDE.md` | `gates.sh size` builds the 4 boards with a feature and reports `cube-orange-plus` as "no firmware feature yet"; `--dry-run full` lists 16 gates; no `FLASH_BUDGET_B` |
| G3: `hotpath` per board | `gates.sh` (`gate_hotpath`); `tools/hotpath/baseline.txt` moved to `tools/hotpath/baseline/geprc-f405-hd.txt` plus three new baselines; book `reference/gates.md`, `architecture/timing.md`; ADR-0026 note | Each building board is checked against its own baseline, reusing G2's build; `HOTPATH_BOARDS` gone; the GEPRC baseline is byte-identical after the move |
| G4: `oxiboot` and `nostd` read the tables | `gates.sh` (`gate_oxiboot`, `gate_nostd`, `TARGET`); `mcu/esp32.toml` (`[[core]]`, toolchain); `crates/oxiboot/Cargo.toml`, `build.rs`, `.cargo/config.toml` (`xtensa-esp32` to `mcu-esp32`); ADR-0042 OB-E3 marked absorbed. After OB6 merges, so `crates/oxiboot` has one writer | `gates.sh oxiboot` builds F405 and (after OB6) H743 and ESP32, or reports the ESP32 skipped when the toolchain is absent; `nostd` takes its target list from the tables |
| G5: bench script by board | `tools/bench/flash.sh` (new); the three loader scripts renamed by protocol; `cube-flash.sh` a wrapper; `CLAUDE.md` "Commands" | `flash.sh --board cube-orange --pack-only` writes the same files as today's `cube-flash.sh --pack-only`; the coordinator loads it once on the Cube |
| G6 (optional): firmware lint, defaults | `gates.sh` (fmt/clippy per MCU feature in `size`); if the owner chooses, `crates/firmware/build.rs`, `crates/drivers/build.rs`, both `Cargo.toml` defaults | `crates/firmware` is formatted and clippy-clean per MCU; no board name left in `tools/`, `tools/ci/` or a `build.rs` (`grep -rn 'geprc\|cube-orange' tools crates/*/build.rs` finds only fixtures and the bench wrapper) |

Run time of `full` after G2+G3: two more F405 release builds than today
(`crazyflie-2-1`, `example-f405`), the H7 build unchanged. After G4,
one ESP32 OxiBoot build where the toolchain is installed.

## Consequences

- The gate list stops growing with families: 16 gates, none named after a chip.
- `size` is stricter for the F405 (slot A, 576 KB), which is the real limit.
- Every board's step is guarded, not only the GEPRC's; a new board brings a baseline file.
- More disk under `crates/firmware/target/` (one directory per board).

## Implementation notes (G1..G4, 2026-12-01)

Measured in one worktree; commits on the branch of the worker session.

- **G1** (DL-new-g1): `tools/fw-build.sh <board>` and `sizecheck`
  (section headers read from the ELF itself, no `llvm-size`). Numbers
  identical to the old gates at 4d99ce1: GEPRC flash 343776 B, RAM
  103588 B; Cube Orange 387512 / 655360 B, RAM 115060 / 524288 B.
  `cube-flash.sh --pack-only` builds through `fw-build.sh` (the build was
  the one the `h7` gate had left, not rebuilt).
- **G2** (DL-new-g2): `size` over every board, `h7` gone, 16 gates.
  **The F405 against slot A** (576 KB less the 512-byte header, 588288 B):
  GEPRC 343784 B, **244504 B free (41.6 %)**; example-f405 339756 B
  (248532 free); crazyflie-2-1 340276 / 638976 B (its app offset). RAM
  103588 / 131072 B. The 8 B over G1 are the build stamp's `-dirty`.
  `cube-orange-plus` reported "no firmware feature".
- **G3** (DL-new-g3): one baseline per board. `baseline.txt` moved
  unchanged to `baseline/geprc-f405-hd.txt` and matches the
  `fw-build.sh` build exactly (175 functions, 42790 instructions). New:
  crazyflie-2-1 183 / 43186, cube-orange 179 / 43053, example-f405 175 /
  42802. `HOTPATH_WRITE="<board> ..."` rewrites only the boards named.
- **G4** (DL-new-g4): `TARGET` left the script. `[[core]]` takes an
  optional `toolchain`; `mcu/esp32.toml` has a core with
  `xtensa-esp32-none-elf` and `toolchain = "esp"`. The OxiBoot feature is
  `mcu-esp32`. OxiBoot F405 30160 / 32768 B and H743 33132 / 131072 B,
  sha256-identical before and after; ESP32 11776 / 61440 B (built where
  `esp` is installed, else "skipped"). `nostd` passes for both targets.
  `-Zbuild-std` goes after the cargo subcommand: `cargo clippy` re-runs
  `cargo check` and drops `-Z` flags given before it.
- Found on the way (for G6): two board builds print `oxi-drivers`
  warnings (an unused import and an unused macro) that no gate sees, as
  F14 predicted.
