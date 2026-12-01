<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0053: The later vehicle classes (rover, sub, VTOL): their layout fixed, their work not started

**Status:** Accepted for the layout (where each class's files, feature,
board name, parameters and stages go); the classes themselves Proposed
(2026-12-02). The owner asked for it on 2026-12-02 ("lay the foundation
of the vehicle-definition files for sub, ground vehicle and VTOL; even if
we don't advance them, our intent and our way of filing should be
clear"); the layout was chosen by the coordinator; decision-log row
DL-new. Amends ADR-0046 (its amendment of 2026-12-02). Follows the
pattern ADR-0052 set for the plane (DL71 classes as build features,
`[board] classes`, `class-<name>` firmware features, `Vehicle::<Class>`,
a frame table in `core-vehicle`, a folder in `core-autopilot/src/`).

## 1. Context

ADR-0046 made the project multirotor only and named plane, rover, VTOL
and boat as later classes, each with its own ADR when started. ADR-0052
started the plane and with it built the class plumbing: a board file
lists its classes, the build takes one feature per class, the boot
refuses an image asking for a class not built, a parameter group carries
a class tag, and `Vehicle::Plane` with its airframe table exists only
with the `plane` feature.

The owner does not start the next classes now, but wants their place
fixed, so that a later stage drops into a folder, a feature and a name
that are already decided, and nobody invents a second layout.

## 2. Decision: what is fixed now

1. **Three later classes**, each one class in DL71's sense (a board
   name, a bit, a build feature, a `Vehicle` variant, a folder):
   **rover**, **sub** and **VTOL**. A boat is not a class: it is a
   frame of the rover class, as in PX4, where boats run on the rover
   modules. Helicopter and airship are candidates only (section 7).
2. **Skeleton files exist now, nothing else.** Each class has
   `crates/core-autopilot/src/<class>/mod.rs` holding a module comment
   (what the class will hold, the files planned in it), behind a
   `core-autopilot` cargo feature of the class's name, off by default, so
   no build changes. `crates/board/src/classes.rs` reserves each class's
   bit as a documented constant and lists it in `RESERVED`, not in
   `NAMES`: boardlint keeps refusing the name in a board file until the
   class's stage 1. No `Vehicle` variant, parameter, board-file entry,
   firmware feature or simulation plant is written for these classes
   before their stage 1 (ADR-0046, amendment of 2026-12-02).
3. **Each class's work starts with its own decision.** When the owner
   starts a class, its section below is turned into an ADR of its own or
   into an amendment of this one that answers the class's open questions,
   as ADR-0052 did for the plane; the stage tables below are the starting
   plan, not a commitment.

### The common shape of a class

| Part | Where | Plane (built) | Later class |
|---|---|---|---|
| Board name and bit | `crates/board/src/classes.rs` `NAMES` | `"plane"`, bit 1 | `RESERVED` until stage 1, then `NAMES` |
| Firmware feature | `crates/firmware/Cargo.toml`, `tools/fw-build.sh` | `class-plane` | `class-<name>` (stage 1) |
| Core feature | `core-autopilot` (and `core-vehicle`) `Cargo.toml` | `plane` | `<name>` (reserved now, skeleton only) |
| Vehicle variant | `crates/core-vehicle/src/lib.rs` | `Vehicle::Plane(PlaneParams)` | `Vehicle::<Class>(<Class>Params)` (stage 2) |
| Frame table | `crates/core-vehicle/src/` | `airframe.rs` | `<frames>.rs`, one entry per frame plus its tests (stage 2) |
| Control folder | `crates/core-autopilot/src/` | `plane/` | `<name>/` (skeleton now) |
| Parameter prefix | the class's `params.rs` groups | `FW_` | section per class |
| `FRAME_CLASS` value | `core-autopilot/src/params.rs` | 1 | the next free value (stage 2) |
| MAVLink `MAV_TYPE` | the heartbeat, by class | 1 (fixed wing) | section per class |
| Simulation plant | `sim/vehicles`, `sim-runner --vehicle` | stage FW4 | stage 3 |
| Book page | `docs/book/src/subsystems/` | `plane.md` | `<name>.md` (stage 1); overview in `vehicle-classes.md` |

The parameter prefixes below were checked against the generated
parameter page on 2026-12-02: no existing name starts with `RV_`, `SUB_`
or `VT_`.

## 3. Rover (ground vehicles and boats)

**What it is.** A vehicle that moves in the plane of the ground or the
water: a speed along its heading and a turn, no lift, no attitude to
hold. Standing still is safe, so its failsafes stop rather than land.

**Frames** (the frame table, `core-vehicle/src/rover_frame.rs`,
planned):

- **ackermann**: a steering servo and one or two drive outputs (a car);
- **differential**, also **skid** steering: left and right drive, turning
  by their difference (tracked or four-wheel skid vehicles);
- **boat**: a differential-thrust boat (two propellers, the differential
  frame on water) or a rudder-and-throttle boat (the ackermann frame
  with a rudder for the steering servo). A boat differs from a ground
  rover in its parameters (no brake, drift, a slower turn), not in its
  code path.

Mecanum and omni wheels are later frames, one table entry each.

| Item | Value |
|---|---|
| Folder | `crates/core-autopilot/src/rover/` |
| Variant and frame table | `Vehicle::Rover(RoverParams)`, `core-vehicle/src/rover_frame.rs` (planned) |
| Core feature / firmware feature / board name | `rover` / `class-rover` / `"rover"`, bit 2 (`classes::ROVER`) |
| `MAV_TYPE` | 10 (ground rover); 11 (surface boat) for the boat frames |
| Parameter prefix | `RV_` |
| Reference (PX4 only, DL57; not opened for this ADR) | PX4's rover modules: `rover_ackermann`, `rover_differential` (and `rover_mecanum`), with their boat airframes |

| Stage | Area and files | Gates | Bench |
|---|---|---|---|
| **R1** class plumbing | Boards: `"rover"` moved from `RESERVED` to `NAMES`; Firmware: `class-rover` in `Cargo.toml` and `fw-build.sh`; Core: the `rover` feature on `core-vehicle`, the class tag for its groups; book `subsystems/rover.md` | `boards`, `firmware`, `core`, `docs` | none; multirotor boards' `hotpath` and `size` equal |
| **R2** rover vehicle, frame table and Manual (host) | Core: `Vehicle::Rover`, the frame table (ackermann, differential, boat), `rover/` (Manual: steering and throttle sticks to the frame's outputs, safe state stopped, output check), `RV_*` groups, `FRAME_CLASS`, `MAV_TYPE` 10/11 | `core`, `quick` | none (host) |
| **R3** rover plant in SITL | Simulation: a ground plant (kinematic bicycle and differential) and a boat plant, `--vehicle rover`, scenarios in Manual | `quick`, `scenarios` | none |
| **R4** speed and steering control | Core: `rover/` ground speed and yaw rate or heading control, the rover's failsafes (stop, hold) | `core`, `scenarios` | none (host) |
| **R5** first rover board | Boards: a board file with `classes` listing `"rover"`; bench page | `boards`, `firmware` | a rover or boat on the bench, wheels or propellers free |
| **R6** navigation | Core: waypoints with a pure-pursuit path, Return, Mission | `core`, `scenarios` | field run (owner) |

## 4. Sub (underwater, ROV)

**What it is.** An underwater vehicle, a tethered remotely operated
vehicle (ROV) first. It moves in six degrees of freedom with reversible
thrusters, has no GNSS under water and knows its depth from a water
pressure sensor. Its safe state is thrusters stopped (an ROV is ballasted
to float up).

**Frames** (the frame table, `core-vehicle/src/sub_frame.rs`, planned):
vectored ROV layouts, six thrusters (four vectored horizontally, two
vertical) first, eight-thruster heavy layouts next, each an effectiveness
matrix the allocation inverts as it does a multirotor's, with reversible
thrust.

| Item | Value |
|---|---|
| Folder | `crates/core-autopilot/src/sub/` |
| Variant and frame table | `Vehicle::Sub(SubParams)`, `core-vehicle/src/sub_frame.rs` (planned) |
| Core feature / firmware feature / board name | `sub` / `class-sub` / `"sub"`, bit 3 (`classes::SUB`) |
| `MAV_TYPE` | 12 (submarine) |
| Parameter prefix | `SUB_` |
| Reference (PX4 only, DL57; not opened for this ADR) | PX4's UUV modules: `uuv_att_control`, `uuv_pos_control` |

| Stage | Area and files | Gates | Bench |
|---|---|---|---|
| **S1** class plumbing | as R1 with `"sub"`, `class-sub`, the `sub` feature on `core-vehicle`; book `subsystems/sub.md` | `boards`, `firmware`, `core`, `docs` | none; `hotpath` and `size` equal |
| **S2** sub vehicle, frame table and Manual (host) | Core: `Vehicle::Sub`, the frame table, `sub/` (Manual in six degrees of freedom, reversible outputs, safe state, output check), `SUB_*` groups, `MAV_TYPE` 12 | `core`, `quick` | none (host) |
| **S3** pressure sensor and sub plant | Firmware: a water pressure driver (ADR-0047); Simulation: an underwater plant (buoyancy, drag), `--vehicle sub` | `firmware`, `quick`, `scenarios` | the sensor on the bench |
| **S4** depth and attitude hold | Core: `sub/` depth hold from the pressure sensor, attitude and heading hold, the sub's failsafes (tether loss: stop and surface) | `core`, `scenarios` | none (host) |
| **S5** first sub board | Boards: a board file listing `"sub"`; bench page | `boards`, `firmware` | thrusters in a tank (owner) |

## 5. VTOL

**What it is.** A vehicle that takes off and lands as a multirotor and
cruises as a plane. It is its own class but owns little: it reuses the
multirotor's control in hover and the plane's in cruise, and adds the
transition between them (front and back, with its thresholds and its
abort) and the blending of the two sets of outputs. A VTOL build carries
the multirotor code and the `plane` feature.

**Frames** (the frame table, `core-vehicle/src/vtol_frame.rs`, planned):
the **quadplane** (four lift motors and a conventional plane from the
airframe table with its own pusher or puller) first; the **tailsitter**
and the **tilt-rotor** later, each a table entry with its own transition.

| Item | Value |
|---|---|
| Folder | `crates/core-autopilot/src/vtol/` |
| Variant and frame table | `Vehicle::Vtol(VtolParams)` holding a multirotor and a plane description, `core-vehicle/src/vtol_frame.rs` (planned) |
| Core feature / firmware feature / board name | `vtol` / `class-vtol` / `"vtol"`, bit 4 (`classes::VTOL`); from V1 the feature implies `plane` |
| `MAV_TYPE` | 22 (VTOL fixed rotor, the quadplane); 20 or 23 (tailsitter), 21 (tilt-rotor) for the later frames |
| Parameter prefix | `VT_` |
| Reference (PX4 only, DL57; not opened for this ADR) | PX4's VTOL module: `vtol_att_control` (its standard, tailsitter and tiltrotor types) |

| Stage | Area and files | Gates | Bench |
|---|---|---|---|
| **V1** class plumbing | as R1 with `"vtol"`, `class-vtol` (implying `class-plane`), the `vtol` feature implying `plane`; book `subsystems/vtol.md` | `boards`, `firmware`, `core`, `docs` | none; `hotpath` and `size` equal |
| **V2** VTOL vehicle and hover (host) | Core: `Vehicle::Vtol`, the quadplane entry, `vtol/` choosing hover (the multirotor's control on the lift motors, the plane's outputs at trim), `VT_*` groups, `MAV_TYPE` 22 | `core`, `quick` | none (host) |
| **V3** quadplane plant in SITL | Simulation: the plane plant (FW4) with lift motors, `--vehicle vtol` | `quick`, `scenarios` | none |
| **V4** transition | Core: `vtol/` front and back transitions, the blend, the abort back to hover, the VTOL's failsafes (back to hover and land) | `core`, `scenarios` | none (host) |
| **V5** first VTOL flight | Boards: a board file listing `"vtol"`; bench page | `boards`, `firmware` | hover, then a transition (owner) |

V1 needs the plane's FW2 and V3 the plane's FW4. The tailsitter and the
tilt-rotor are stages after V5, each with its frame entry and transition.

## 6. Adding a further class later

A class not in this ADR is added in the same places, in this order:

1. **Decision.** An ADR of its own (or an amendment of this one) with
   the class's frames, `MAV_TYPE`, parameter prefix (checked against
   `docs/book/src/reference/parameters.md`), the reference to read, and a
   stage table whose stage 1 is class plumbing.
2. **Board name and bit**: a constant in `crates/board/src/classes.rs`,
   in `RESERVED` until stage 1, then in `NAMES` (the mask is a `u8`:
   bits 5 to 7 are free).
3. **Features**: `<name>` on `core-autopilot` (and on `core-vehicle`
   from stage 1), `class-<name>` on the firmware, passed by
   `tools/fw-build.sh`.
4. **Vehicle variant and frame table**: `Vehicle::<Class>` behind the
   feature and a `core-vehicle/src/<class>_frame.rs` table (stage 2).
5. **Folder**: `crates/core-autopilot/src/<name>/mod.rs`, one `#[cfg]`
   `mod` line in `lib.rs`.
6. **Book**: a row in `subsystems/vehicle-classes.md`, then the class's
   own page from stage 1.

## 7. Candidates (no files)

- **Helicopter** (traditional, with a swashplate): a rotor head, a
  collective and cyclic mix and a tail rotor or a coaxial pair; it would
  reuse the multirotor's attitude and position control with its own
  swashplate mixer and rotor-speed governor. `MAV_TYPE` 4. Would be its
  own class (`heli`) when started.
- **Airship**: buoyant lift, vectored or differential propellers, slow
  dynamics and a large wind effect. `MAV_TYPE` 7. Would be its own class
  when started.

Neither has a reserved bit, a feature or a folder until the owner starts
it.

## 8. Consequences

- A later stage finds its folder, feature, board name, bit, prefix and
  stage id already decided; the review checks it against this ADR.
- The skeleton costs nothing in a build: the features are off by
  default, the folders hold comments, the board bits are constants that
  no build reads; `hotpath` and `size` are unchanged.
- A board file naming `rover`, `sub` or `vtol` is still refused by
  boardlint, which is what ADR-0046 asks until the class starts.

## 9. Alternatives

- **No files until a class starts (only this ADR).** Rejected: the owner
  asked for the filing to be visible in the tree, and an empty folder
  with its plan in a comment is where a later worker looks first.
- **Boat as a class of its own.** Rejected: its control is the rover's
  (speed along a heading and a turn); PX4 runs boats on its rover
  modules. A boat frame in the rover table keeps one code path.
- **VTOL as a plane frame.** Rejected: hover is the multirotor's control,
  not the plane's; the transition is a state of its own with its own
  failsafes. A class that composes the two keeps both untouched.
- **Board names in `NAMES` now.** Rejected: a board file could then name
  a class with no code behind it, and the boot would refuse the image on
  the bench instead of boardlint refusing the file at build.
