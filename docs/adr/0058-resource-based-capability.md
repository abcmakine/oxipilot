<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0058: Resource-based capability

**Status:** Accepted (2026-12-06). The owner accepted the direction on
2026-12-06: what a board can do scales with its resources, not with the
name of its chip. A cheap board does less, a capable board does more, from
the same code, and files and layers do not mix. Written by a worker
session from the coordinator's brief; stage RC1 is coded in the same PR.
Builds on ADR-0049 (no chip or board name in a gate), ADR-0050 (one
parameter store over any medium), ADR-0056 (the navigator) and ADR-0057
(plans on the vehicle, offboard).

## 1. Context

Several things that should follow from a board's resources are written
today as numbers per MCU, or as one exception for one chip:

- **Memory placement.** The F405's log rings (24 KB) sit in its CCM data
  RAM because the region was marked `cpu_statics = true` (DL401). The
  flag named a use, not a property: another MCU could not say "this
  region is CPU-only" without also saying "put those statics here".
- **Plan capacities.** Mission, fence and rally sizes are written in each
  MCU table's `[plans]` (ADR-0057 NP1: 256 / 64 / 16 on the F405,
  1000 / 128 / 32 on the H7s). They do not follow the RAM a board has
  left after its statics and stack room (gate `size`, `STACK_MIN_B`,
  DL416), so a board that carries more drivers can run out of stack while
  its plans keep their size.
- **Optional features** (offboard, follow, precision land, avoidance,
  terrain) are either in every image or in none.
- **Rates.** The navigator and the fence run once per control step, so
  their cost scales with the loop rate, not with what they need.
- **Persistence.** Where a plan or a parameter is kept is chosen by MCU
  (the F405's flash sectors, the Cube's FRAM later), not by what the
  medium allows.

## 2. Decision

### Principles

1. **Placement by memory attribute.** Every large static says what it
   needs: CPU-only, DMA-reachable, later persistent. The MCU table says
   what each RAM region offers (`[[memory]] offers = [...]`, and the
   existing `dma = [...]` list for DMA reach). The build places the
   static in a region that offers what it needs (the F4's CCM, the H7's
   DTCM where the link leaves it free) and falls back to plain SRAM where
   the MCU has no such region. This generalises `cpu_statics` (DL401).
2. **Capacities from the budget.** Mission, fence and rally items (later
   other buffers) are computed from the RAM left after the statics and the
   stack room the `size` gate requires; the MCU table gives only a
   ceiling. The numbers are announced to the ground station, and an
   upload larger than the vehicle holds is refused with `NO_SPACE`, as
   NP1 does today with its per-MCU numbers (ADR-0057).
3. **Optional features from the board file.** Offboard, follow, precision
   land, avoidance, terrain and later ones are build features that the
   board file switches on. The gate refuses a choice that does not fit the
   board's flash, RAM or stack room.
4. **Rates in Hz.** The navigator and the fence run at a rate given in Hz,
   independent of the loop rate, staggered over the steps so their work
   does not land on the same step. Which step runs them is derived from
   the step count, never from a clock, so a replay stays bit-exact.
5. **Persistence by the medium's properties**, extending ADR-0050: the
   store asks whether the medium can be written while the loop runs and
   how large it is. A medium that cannot be written in flight (internal
   flash that stalls the bus) is written only while disarmed.
6. **What a board cannot carry runs on a companion** through offboard
   (ADR-0057 NP8): a small board does not grow a feature it has no room
   for; it hands the work out.

### Layering rules

- The core (`core-*`) never sees a chip or a board name. It receives
  storage lent at init and rates and capacities as values, as NP1's
  `lend_mission_storage` does today.
- Chip and board knowledge stays in `mcu/`, `boards/`, `crates/board` and
  the firmware's build (`build.rs`, the board file's features). The
  firmware code reads attributes and generated constants; it has no
  branch on a board or chip name (`crates/firmware/CLAUDE.md`).
- A gate checks a property against a budget, never a named board
  (ADR-0049).

## 3. RC1: placement by attribute

The MCU table's `[[memory]]` region carries `offers`, a list of
attributes. The first is `cpu_only`: the region is on the CPU's data bus
and no DMA controller reaches it. A region that offers it must say
`dma = []`, and the table check refuses `cpu_only` on a flash region or
on a region a DMA controller reaches. Unknown attributes are a parse
error. DMA reach is the region's `dma` list, as before.

`oxi_board::mcu::place(table, need)` answers where a static goes:

| Need | Placed |
|---|---|
| `CpuOnly` (zero at start, only the CPU touches it: the firmware's `.bss.oxi_cpu.*`) | the first RAM region, in table order, that offers `cpu_only` and that the link does not already use (not the `[link]` data region, not the `[link]` stack region, not `[shared]`); else the default data region |
| `DmaReachable` (a DMA buffer) | always the default data region, which the table check already requires a DMA controller to reach (`[link] ram`) |

The stack region is excluded because the stack has it to itself and the
`size` gate counts the whole region as stack room (DL416); sharing it
would need that check to subtract the statics first, a later choice.

The firmware's `build.rs` asks `place(table, Need::CpuOnly)` and adds the
region and the `.oxi_cpu_bss` section to the generated `memory.x` as
DL401 did; the start-up zeroes it as before. Results on today's tables:

| MCU | Region offering `cpu_only` | Placed |
|---|---|---|
| STM32F405 | `CCMRAM` (64 KB, RM0090: on the CPU's data bus only) | `CCMRAM`: the log rings, as before |
| STM32H743, H757 | `DTCM` (128 KB, ADR-0033 Decision 6: out of DMA1/2's reach, zero wait, never cached) | the data region (AXI SRAM), as before: DTCM is the `[link] stack` region |

No image changes its placement in RC1; it is the same link with the
choice made from an attribute instead of a named use. Not marked: the
H7's ITCM (not in the table), SRAM4 (`[shared]` on the H757, no DMA
facts written), the F405's backup SRAM (not in the table). `persistent`
is not an attribute yet: it arrives with RC5, when a static needs it.

## 4. Stages

| Stage | What | After | Gates |
|---|---|---|---|
| **RC1** placement by attribute | `offers` in `[[memory]]`, `place`, `build.rs` reads it; F405 CCM marked, H7 DTCM marked (stack region, unused for statics) | - (this PR) | `firmware`, `boards`, `docs` |
| **RC2** navigator and fence rates in Hz | rates as parameters or constants in Hz, staggered, from the step count; scenarios and replay bit-exact | PRs 181 and 182 merged (they touch the navigator and the fence) | `core`, `scenarios` |
| **RC3** capacities from the budget | plan capacities from the RAM left after statics and `STACK_MIN_B`, capped by the MCU table's `[plans]`; announced; `NO_SPACE` beyond | PR 182 merged (it touches `firmware/src/plans.rs`) | `firmware`, `core` |
| **RC4** features from the board file | optional features as build features the board file switches on; the `size` gate refuses a choice that does not fit | RC3 | `firmware`, `boards` |
| **RC5** persistence by medium | the store chooses by "writable in flight" and size; not writable in flight: written only disarmed | RC3 | `core`, `firmware` |

## 5. Relation to other ADRs

- **ADR-0049:** no gate names a board or chip; RC3 and RC4 check budgets,
  and RC1's placement is read from the table.
- **ADR-0050:** one parameter store over any medium; RC5 extends its
  medium choice with the medium's properties.
- **ADR-0056:** the navigator runs inside the step; RC2 changes how often,
  not where or what it outputs.
- **ADR-0057:** NP1's per-MCU `[plans]` numbers become RC3's ceilings;
  NP8's offboard is how a small board borrows a companion's capability.

## 6. Consequences

- A new MCU table says what its regions offer; it gets the placement
  without code.
- The `cpu_statics` key is gone; a table that still carries it fails to
  parse (`deny_unknown_fields`), which is wanted: the meaning changed.
- RC2 to RC5 change the step's machine code and the image sizes; each
  states its `hotpath` and `size` effect in its PR.
