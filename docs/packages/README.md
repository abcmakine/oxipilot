<!-- SPDX-License-Identifier: BSD-3-Clause -->
# Package notes

From 2026-11-26 (DL293) the notes of a work package (what was built, what
was measured, what is still open) are written here, one file per track,
not into the ADR the package rests on and not into
[`work-packages.md`](../work-packages.md), which is frozen as the record up
to 2026-11-21.

A track file starts with its area (the table in the root `CLAUDE.md`) and
its status table, then one section per package, headed by the package id
written with its series ("ADR-0033 BC7g", "ADR-0041 E7", never a bare "E7").

| Track | File | Rests on |
|---|---|---|
| Second MCU family (BC) | `bc.md` | ADR-0031, ADR-0033 |
| Estimator (ADR-0041 E1..) | `estimator.md` | ADR-0041 |
| OxiBoot (OB1..) | `oxiboot.md` | ADR-0042 |
| Parameters (PM1..) | `params.md` | ADR-0043 |
| Redundant sensors (R0..) | `redundancy.md` | ADR-0044 |

The files are created when a package of the track first writes a note.
The notes written before 2026-11-26 stay where they are, in the "notes"
sections of ADR-0033, ADR-0041 and ADR-0042; moving them here (with one
line left under each heading in the ADR) is a later docs package.
