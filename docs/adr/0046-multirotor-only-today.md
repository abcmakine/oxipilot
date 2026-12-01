<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0046: Multirotor only today; the other vehicle classes later

**Status:** Accepted (2026-11-26, the owner's decision through the
coordinator; decision-log row DL295); amended 2026-12-01 (the plane
class started, see "Amendment") and 2026-12-02 (the layout of the
later classes, ADR-0053). Narrows the reading of the project
plan's "air, land and sea" and of ADR-0016; builds on DL71 (classes as
build features). Touches the roadmap's Phase F.

## Context

The project describes itself as one control core for air, land and sea:
`CLAUDE.md` says "an autopilot for air/land/sea", the README "one control
core for multirotors, fixed wings, rovers and boats", and the plan's
Phase 2 (roadmap Phase F) lists rover, fixed wing, VTOL and surface
vehicles. A reader takes that as what the code does today.

What exists on `main` (2026-11-26):

- `core-vehicle`'s `Vehicle` has one variant, `Multirotor`. The
  controller (ADR-0030), the allocation (ADR-0019), the modes and
  failsafes, the scenarios and the SITL plants are all multirotor.
- `core-types` describes a vehicle by its degrees of freedom and has
  comments for a rover and a fixed wing; nothing uses them.
- DL71 decided how classes are built when they come: a board file lists
  its classes, each class a build feature, a parameter carries a class
  tag, a class not built does not exist. None of it is built yet: the
  tag and the board-file field come first, with the first second class.
- The boards on the bench are multirotor flight controllers, except the
  SpeedyBee F4 Wing, which has no board file.

## Decision

The project is multirotor only today. Plane, rover, VTOL and boat are
later classes, started one at a time when the roadmap reaches Phase F,
each on DL71's mechanism and each with its own ADR. Until then:

1. Texts that say what the project is (`CLAUDE.md`, the README, the
   book's introduction) say "today multirotor" next to the aim.
2. No work package adds code, parameters or board-file fields for
   another class. The degrees-of-freedom description in `core-types`
   stays as it is; it is not extended for a class that is not built.
3. DL71 stands as the design for later. Its first step (the class tag
   and the board-file field) is done with the first second class, not
   before.
4. A board meant for another class (the SpeedyBee F4 Wing) gets no board
   file until its class is started.

## Consequences

- The plan's Phase 1 gate (stabilize and position hold on the F405) is
  the only vehicle goal; nothing in it waits for a class abstraction.
- A reader of the summary lines no longer takes the other classes as
  present.
- When the first second class starts, the work includes the parts DL71
  left open: the class tag on every parameter, the board-file field, the
  boot check, and the size measurement DL71 asked for.

## Amendment (2026-12-01): the plane class is started

The owner started fixed wing on 2026-12-01 ("today let's make a small
start on board-vehicle and second-vehicle definitions, toward
fixed-wing trials"). ADR-0052 (Proposed) is the plan, stages FW1..FW9.
For the plane class only, rules 2 and 4 above no longer apply: code,
parameters and board-file fields for it are written under ADR-0052, and
the SpeedyBee F4 Wing gets its board file (ADR-0052 FW3). Rule 3's
first step (the class tag and the board-file field) is ADR-0052 FW1.
Rover, VTOL and boat stay later classes. Rule 1's texts change with the
stages: "multirotor; fixed wing in progress" once Manual runs on a board
(FW3), "multirotor and fixed wing" after the first plane flight (FW6).

## Amendment (2026-12-02): the later classes' layout (ADR-0053)

ADR-0053 fixes where rover (boats as a rover frame), sub and VTOL go:
their folder, feature, board name and bit, parameter prefix and stages
(R1.., S1.., V1..). Rules 2 and 4 still apply to these classes, with
one exception: only the skeleton files ADR-0053 lists may exist before
a class's stage 1, namely `crates/core-autopilot/src/<class>/mod.rs`
(a module comment, behind an off-by-default feature of the class's
name) and the reserved bit in `crates/board/src/classes.rs` (outside
`NAMES`, so boardlint still refuses the name). Helicopter and airship
are candidates in ADR-0053 with no files.

## Alternatives

- **Write the class abstraction now, before a second class exists.**
  Rejected: an abstraction with one user is a guess at the second one;
  DL71 already fixed the mechanism, which is enough to keep the multirotor
  code from closing the door.
- **Keep "air/land/sea" unqualified.** Rejected: it misleads about what
  runs today.
