<!-- SPDX-License-Identifier: BSD-3-Clause -->
# Vehicle classes: today and later

A vehicle class is one kind of vehicle the core can fly or drive: a
board file lists its classes, the firmware is built with one feature per
class, and the parameters choose the frame (DL71, ADR-0052). Today the
multirotor is the class that flies, the plane is in progress, and the
places of the later classes are fixed by ADR-0053 without their code.

| Class | Status | Folder in `core-autopilot/src/` | Core / firmware feature | Board name (bit) | `MAV_TYPE` | Parameters | Stages |
|---|---|---|---|---|---|---|---|
| Multirotor | flies (ADR-0046) | `multirotor/` | always built | `multirotor` (0) | 2 (quadrotor, for every frame) | `MOT_`, `RATE_` and the rest | - |
| Plane (fixed wing) | in progress (ADR-0052) | `plane/` | `plane` / `class-plane` | `plane` (1) | 1 | `FW_` | FW1 to FW9 |
| Rover (ground; boats a rover frame) | proposed, skeleton only (ADR-0053) | `rover/` | `rover` / `class-rover` (R1) | `rover` (2, reserved) | 10; 11 for boats | `RV_` | R1 to R6 |
| Sub (underwater, ROV) | proposed, skeleton only (ADR-0053) | `sub/` | `sub` / `class-sub` (S1) | `sub` (3, reserved) | 12 | `SUB_` | S1 to S5 |
| VTOL (multirotor and plane plus the transition) | proposed, skeleton only (ADR-0053) | `vtol/` | `vtol` / `class-vtol` (V1) | `vtol` (4, reserved) | 22 (quadplane); 20, 21, 23 later | `VT_` | V1 to V5 |
| Helicopter, airship | candidates, no files (ADR-0053 section 7) | - | - | - | 4, 7 | - | - |

## What a skeleton is

For rover, sub and VTOL the tree holds only:

- `crates/core-autopilot/src/<class>/mod.rs`, a module comment naming
  what the class will hold and the files planned in it, compiled only
  with the `core-autopilot` feature of the class's name (off by default:
  no build changes);
- the class's bit in `crates/board/src/classes.rs`, listed in `RESERVED`
  and not in `NAMES`, so boardlint still refuses `classes = ["rover"]`
  (and `sub`, `vtol`) in a board file.

No `Vehicle` variant, parameter, board-file entry, firmware feature or
simulation plant exists for them until their stage 1 (ADR-0046,
amendment of 2026-12-02).

## Frames

- **Rover**: ackermann (steering servo and throttle), differential or
  skid (left and right drive), boat (differential thrust, or rudder and
  throttle). A boat differs from a ground rover in its parameters, not
  its code path, as PX4 runs boats on its rover modules.
- **Sub**: vectored ROV layouts (six thrusters first, eight next) with
  reversible thrust; depth from a water pressure sensor.
- **VTOL**: the quadplane first; the tailsitter and the tilt-rotor later.
  Hover is the multirotor's control, cruise the plane's; the class adds
  the transition and the blend of the two sets of outputs.

## Adding a class

In this order (ADR-0053 section 6):

1. An ADR (or an amendment of ADR-0053) with the frames, `MAV_TYPE`, a
   parameter prefix checked against the
   [parameter page](../reference/parameters.md), the reference to read
   and a stage table whose stage 1 is class plumbing.
2. A bit in `crates/board/src/classes.rs`: in `RESERVED` until stage 1,
   then in `NAMES`.
3. The features: `<name>` on `core-autopilot` (and `core-vehicle`),
   `class-<name>` on the firmware, passed by `tools/fw-build.sh`.
4. `Vehicle::<Class>` and its frame table in `core-vehicle` (stage 2).
5. The folder `crates/core-autopilot/src/<name>/` with one `#[cfg]` `mod`
   line in `lib.rs`.
6. A row in the table above, then the class's own page here.
