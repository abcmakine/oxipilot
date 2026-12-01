<!-- SPDX-License-Identifier: BSD-3-Clause -->
# Bench: SpeedyBee F4 Wing

STM32F405. The board is in the owner's hands; there is no board file for
it and the firmware has never run on it. It is a fixed-wing board; the
plane class was started on 2026-12-01 (ADR-0052, Proposed): SW1 is
its stage FW3, after the class plumbing (FW1) and the plane's Manual
mode (FW2).

## Open

| Id | Check | Source |
|---|---|---|
| SW1 | **Board file.** Derived from the vendor's documents and from the board itself, not from another project's board definition (DL290). Until it exists no other check applies. | DL290 |
| SW2 | **First start** (boot, USB, loop line) with the GEPRC's checks as the model. **WRITES.** | after SW1 |

## Done

Nothing.
