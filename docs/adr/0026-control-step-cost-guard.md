# ADR-0026: The control step's machine code does not depend on the rest of the binary

**Status:** Accepted
**Date:** 2026-11-18

## Context

Measured on the GEPRC F405 (2026-11-18, B11): adding
`Dshot::send_bidirectional` next to `Dshot::send`, a path that is off by
default (`MOT_BIDIR` 0), made the *existing* plain path slower with no
change to its source. The firmware builds at `opt-level = "z"` with fat
LTO; with a second user, LLVM stopped inlining
`Enumerate<ChunksExactMut>::next` and `core::hint::black_box` into the
plain path: 64 calls a step in the frame-table fill, +25 us on every
1 kHz step (load 25 % to 28 %, motor segment 46..54 us to 75..79 us).
385a178 fixed that one case. The owner's rule: a driver or feature that is
switched off must not change the cost of the control step, and if it
does, the host must find out, not the bench.

At `opt-level = "z"` the step's code depends on the rest of the binary in
two ways:

1. **Inlining.** Rust's `z` gives every function `minsize`; LLVM's inline
   threshold for such a caller is tiny, so a small generic helper is
   inlined mainly when it has one caller. A second caller anywhere (in an
   unrelated task) can turn it into a call inside the step.
2. **The machine outliner.** For `minsize` functions on ARM, LLVM moves
   instruction sequences that repeat *anywhere in the binary* into shared
   `OUTLINED_FUNCTION_n` fragments. Before this decision the code reachable
   from the control interrupt made 210 calls into such fragments (34 from
   `TIM6_DAC` itself), and which sequences get outlined changes with every
   unrelated change.

## Decision

**Code that runs in the control step is written so that its machine code
does not depend on what else is in the binary, and the host checks it on
every PR.**

1. **No machine outliner** in the firmware build
   (`crates/firmware/.cargo/config.toml`:
   `-C llvm-args=-enable-machine-outliner=never`). Cost +2992 B flash;
   zero fragment calls left in the step; `dshot::frame` (the edge loop)
   disassembles to the same instructions as before.
2. **Discipline on the per-step driver code** (no flash cost; -200 B):
   - the per-step entry points of drivers and the motor segment are out of
     line (`#[inline(never)]`): `Motors::update`, `Dshot::send`,
     `TimerPwm::set` (and, as before, `send_bidirectional`, `dshot::frame`).
     The control interrupt's code then does not change with a driver, and
     the gate can name each segment;
   - per-motor and per-bit loops there are plain index loops (`while k <
     n`), not iterator adapters whose inlining depends on other users; no
     `black_box` (a volatile read of a static reference instead,
     `dshot::warm_table`); tiny helpers that must vanish are
     `#[inline(always)]`;
   - a path that is off by default is out of line, so it never grows the
     plain path's function.
3. **A host gate, `hotpath`** (`tools/hotpath`, `tools/ci/gates.sh
   hotpath`): disassembles the release ELF with the toolchain's
   `llvm-objdump`, takes every function reachable from `TIM6_DAC` by direct
   calls and tail branches (failure paths, i.e. panics and bounds-check
   exits, are counted but not followed), and compares with the committed
   `tools/hotpath/baseline.txt`:
   - instructions per function: may grow by 2 % or 8 instructions,
     whichever is larger; the whole set by 1 %;
   - out-of-line call sites per (caller, callee): exact; a new callee or
     one more call site fails; register calls likewise;
   - fewer, smaller or gone passes with a note.

   A deliberate change is accepted with
   `HOTPATH_WRITE=1 bash tools/ci/gates.sh hotpath`; the rewritten
   baseline is committed with a reason in the PR (what grew, what it costs
   a step).

## Options weighed (measured, GEPRC default build, flash = vector table + text + rodata + data)

On a68897c (280092 B):

| Option | Flash | Step code | Verdict |
|---|---|---|---|
| `opt-level = 3` for `platform-embassy` | +4296 B | `dshot::frame` changes, 52 -> 60 instructions | no: it changes the bench-measured edge loop; would need the battery bench again |
| `opt-level = 3` for `oxi-drivers` | +2620 B | IMU read, DShot encoding | not needed: covered by the gate, kept for later |
| `opt-level = 3` for `firmware` | +136356 B (+49 %) | `TIM6_DAC` 2810 -> 4082 instructions | no: half again the flash, a bigger step for a 1 KB instruction cache, speed unmeasurable on the host |
| the three above | +146528 B | | no |
| all crates of the step path at 3 (+ `oxi-bus`, the rest of the core, `libm`) | +149968 B | | no |
| no machine outliner | **+2992 B** | 210 fragment calls -> 0; `frame` identical | **yes** |

On the hardened tree (282900 B), the per-package cost stays the same
order: the rest of the core (`core-types`, `core-vehicle`, `core-mission`,
`core-compliance`, `core-failsafe`) +5808 B, `oxi-drivers` +2564 B,
`platform-embassy` +3928 B, `firmware` +133720 B. All of them fit the
budget; none is needed for the rule, because the gate makes any change
visible. Per-package `opt-level = 3` alone would not have been enough
either: with `platform-embassy` at 3 the regressed `dshot.rs` no longer
called `Enumerate::next`, but the inlined off-by-default path still grew
`TIM6_DAC` by 743 instructions.

## Proof (host, 2026-11-18)

- With 8b2d0f7's `dshot.rs` in a temporary worktree of this tree, the gate
  fails: `Motors::update` 463 -> 860 instructions, new
  `Enumerate::next` (4 call sites) and `core::hint::black_box` (2), 4
  `dshot::frame` sites moved into `Motors::update`. The whole set grew
  only 0.2 % (35623 -> 35699 instructions): a size budget alone would not
  have seen it; the per-function and call checks do.
- On the current tree it passes: 166 functions, 35623 instructions,
  1107 call sites.
- Robustness: a copy of the interrupt's `WORST.iter().zip(..)` loop put into
  a telemetry function made the interrupt call `Zip::next` (the incident's
  pattern; the gate failed). With that loop in the interrupt written as an
  index loop, the same telemetry change leaves the step's code identical
  (gate passes).

## Consequences

- The second board (`crazyflie-2-1`) builds the same step code at another
  link address (checked: identical counts and calls against the same
  baseline). The gate checks the default board; `HOTPATH_BOARDS` adds
  others. **Note 2026-12-01 (ADR-0049 G3, DL-new-g3):** since ADR-0047 DM2
  each image carries only its board's drivers, so the boards no longer
  share a step. The gate now checks every board file that builds against
  its own baseline, `tools/hotpath/baseline/<board>.txt` (`baseline.txt`
  moved unchanged to `geprc-f405-hd.txt`); `HOTPATH_BOARDS` is gone and
  `HOTPATH_WRITE="<board> ..."` rewrites only the boards named. Baselines
  written then: crazyflie-2-1 183 functions, 43186 instructions;
  cube-orange 179, 43053; example-f405 175, 42802 (geprc-f405-hd 175,
  42790).
- A core change that grows `Autopilot::step` by more than 2 % also trips
  the gate: accepted with the command above, the reason stated.
- What only the board shows: the step's time. The gate sees instructions
  and calls, not cycles, flash wait states or cache misses. The worst-step
  line (status slot 14, `worst ... i a l m`) and the load line (slot 16)
  stay the measurement.
- Building with `RUSTFLAGS` set replaces the config's flags; the outliner
  comes back and the gate fails (`OUTLINED_FUNCTION_*`).
- Known still fragile, not changed here: the step calls small generic
  helpers compiled at `z` (`core::array::index`, `RangeInclusive::contains`,
  `EventQueue::iter`, `oxi_bus::Topic::latest`, `borrow_ref`), and `libm`'s
  `sinf`, `cosf`, `sincosf` and `cbrtf`, and `Quat::to_euler` (an inlined
  `libm` function), compute in soft-float `f64` inside the step
  (`__aeabi_dmul`, `__aeabi_dadd` calls in the baseline). The gate guards them; changing them is
  a separate decision.
