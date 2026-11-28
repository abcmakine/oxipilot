<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0032: Where `unsafe` is allowed, and how it is kept in view

**Status:** Accepted (2026-11-21, owner's decision).
Touches ADR-0003 (the core cannot see the HAL), ADR-0026 (the step's machine
code), ADR-0031 (the bus across cores; "the safe cell").

## Context

The project never had a rule against `unsafe`, but it was written as if it
had one: the cross-core bus cell was built in safe Rust (ADR-0031), 18 crate
roots carry `#![forbid(unsafe_code)]`, and the only `unsafe` in the tree is
register access, linker placement and interrupt-shared cells in
`platform-embassy` and the firmware. The owner believed there was none at
all. Asked whether the H7 port (MPU and cache set-up, memory shared between
two images) could go on without it, the owner decided on 2026-11-21:

- `unsafe` may be used where it fits the architecture and makes sense, and
  in the places where performance is expected, as long as precautions are
  taken;
- earlier decisions that avoided `unsafe` may be looked at again.

## Decision

1. **`unsafe` is allowed** for what the language cannot express (registers,
   linker sections, memory shared between images, cells shared with an
   interrupt) and for performance on a measured path. No separate permission
   is needed.
2. **Performance is shown, not assumed.** A change that adds `unsafe` for
   speed states the measurement in its PR (cycles on the board, or the
   `hotpath` gate's numbers). If the safe form measures the same, the safe
   form stays. This is why ADR-0031's safe cell stays as it is: it was
   measured on the board (BC3) and the unsafe form would not be faster in a
   way that matters there.
3. **Every use says why it is sound.** An `unsafe` block, impl or fn has a
   `SAFETY` note directly above it: which invariant holds and who keeps it.
4. **A crate that needs none says so.** `#![forbid(unsafe_code)]` stays on
   the crate roots that have it. Removing it from one is allowed under
   rule 1, and is a visible line in the PR (rule 5).
5. **The inventory is a gate.** `tools/ci/gates.sh unsafe` counts, per
   file, the lines that use `unsafe` or declare a `static mut`, lists the
   crate roots that forbid it, and compares both with
   `tools/ci/unsafe-baseline.txt`. More, fewer, a new file or a dropped
   `forbid` fails until the baseline is rewritten on purpose
   (`UNSAFE_WRITE=1`) and the PR says why. The same scan rejects unsafe code
   with no `SAFETY` note within ten lines above it.
6. **The core's own rules do not change.** No `static mut` or other global
   state in `crates/core-*` (binding rule 3, gate `forbidden`), no panics, and
   the core still cannot see the HAL. `unsafe` in the core would have to
   pass rule 2 and still keep two autopilot instances independent.

## State when accepted

98 lines in 16 files:

| Where | Lines | Files | What |
|---|---|---|---|
| `crates/platform-embassy/src` | 77 | 11 | volatile register access (timers, GPIO, UART, I2C, watchdog, DWT), DShot and 1-wire bit timing, DMA buffers shared with the hardware, flash read as a slice, two `static mut` |
| `crates/firmware` | 20 | 4 | the cell that hands the controller to the control interrupt, the log queues between the interrupt and the logger task, the firmware stamp, the executor hook written by `build.rs` |
| `crates/board/src/placement/tests.rs` | 1 | 1 | a `static mut` inside a test's source-text fixture |

The two `static mut` (`dfu::REQUEST`, `param_flash::PENDING`) were reviewed
with this decision: both live in `.uninit` sections so that they survive a
reset, and both are reached only through raw pointers with volatile reads
and writes, never through a reference. They stay.

## Consequences

- The H7 port (BC7, BC8) can write its MPU, cache and shared-region code
  directly; each addition shows up as a baseline change.
- A reviewer sees the unsafe surface of a PR in one file's diff.
- The scan is text, not a parser: an `unsafe` inside a string literal counts
  (the build script's generated line is real code), and a note more than ten
  lines above its block is not seen. Clippy's `undocumented_unsafe_blocks`
  remains the strict check inside the workspace.
