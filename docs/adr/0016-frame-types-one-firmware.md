<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0016: One firmware for every frame; the frame is a parameter

**Status:** Accepted (2026-11-15); amended 2026-11-24 (vehicle classes per board, see "Amendment")

## Context
The core flew one vehicle, a quad X, with its motor table built into
allocation, the motor model, the simulator and the log. The owner wants the
same firmware to fly other frames and, later, planes, VTOLs and ground
vehicles, chosen on the vehicle as in INAV (`platform_type` and mixer
presets), not by flashing another program as with ArduPilot's ArduCopter,
ArduPlane and Rover. ADR-0008 (one binary per board), ADR-0007 (dispatch by
enum, no vtables) and plan §5.6 (a vehicle plug-in is the only place that
knows the vehicle type; Quadrotor and Hexarotor in the first release)
already point that way.

## Decision
1. **A multirotor frame is data, not a type.** `core_vehicle::Frame`
   lists the frames with their geometry: each motor's position on a unit
   arm and its spin (yaw sign). Quad X keeps the core's original order;
   quad +, hexa X/+ and octo X/+ list their motors in Betaflight's order
   (positions and spins read from Betaflight's mixer tables; read log), so
   a board wired for Betaflight works with the default output assignment.
2. *(Replaced by ADR-0019: effectiveness matrix, pseudo-inverse at boot,
   sequential desaturation.)* **One allocation for every frame.** `allocate_quad_x` (name kept) uses
   the least-squares inverse of the frame's roll/pitch effectiveness and a
   decoupled yaw share; the saturation order is unchanged (roll/pitch, then
   collective, then yaw). The motor model and the torque estimate take the
   frame too. All frames here are balanced (equal thrust makes no torque,
   yaw decoupled); a test enforces it.
3. **`FRAME_TYPE`** (next boot): 0 quad X, 1 quad +, 2 hexa X, 3 hexa +,
   4 octo X, 5 octo +. The firmware builds the reference vehicle on that
   frame (`MultirotorParams::reference_on`); the thrust gain is learned in
   flight as before. Choosing the frame is the one setup question asked
   (PX4, ArduPilot and Betaflight ask it too; the vehicle cannot see its
   own shape).
4. **Outputs follow the frame.** `OUTn_FUNC` 1..8 is "motor n of the
   frame"; `-1` is Betaflight's printed quad-X numbering for quad X and
   "output n drives motor n" for the others. Arming is refused unless every
   motor of the frame has exactly one output and none is beyond the
   board's motor outputs (`Config::board_outputs`, in the log header).
5. **The simulator flies the same tables** (`sim_vehicles::frames`, same
   codes); a test compares them with the core's, and every frame takes
   off, holds height, follows a roll step and lands in SITL.
6. **Vehicle classes later, same pattern.** `Vehicle::Multirotor` is the
   only class today. A plane, VTOL or rover becomes another variant with
   its own plug-in and output roles (`OUTn_FUNC` codes above the motors),
   chosen by a vehicle-class parameter added together with the first such
   class; there is no parameter with only one valid value before that.

## Consequences
- A user changes the frame in OxiDeck (VEHICLE → Motors) and restarts; no
  other firmware, no board file change.
- Log schema 11: `MultirotorParams` carries the frame, the header the
  board's motor outputs. Older logs are refused with the usual schema
  error.
- Frames with servos (tricopter) or coaxial pairs (Y6, X8) need yaw from a
  servo or per-layer effectiveness; not included.
- All frames fly on the 2 kg reference model until the thrust gain is
  learned; per-frame inertia is not modelled (the simulator runs showed
  size does not matter for similar frames; very different shapes are not
  covered).

## Amendment (2026-11-24): vehicle classes per board (DL71)

Decided by the owner; closes the roadmap's open decision OD1 (raised by the
owner on 2026-11-20). Not built yet: there is one class today.

1. **A board file says which vehicle classes the board is for.** A large,
   capable board lists several (multirotor, plane, rover); a small one
   lists only what fits it (multirotor). `boardlint` checks the list
   against the board's outputs and flash.
2. **The firmware is built for a set of classes, not for a board.** Each
   class is a build feature; a class that is not selected is not compiled,
   so it costs no flash and no step time. The set reaches the build the
   way the MCU family does since BC7c (ADR-0033): from a table, as a
   `cfg`. The board image stays separate (ADR-0008): one multirotor-only
   firmware serves every small board, and at boot the firmware refuses a
   board image that asks for a class it does not carry.
3. **Every parameter carries a class tag** (common, multirotor, plane,
   rover). A parameter of a class that is not built does not exist in the
   table, so a ground station lists only what applies.
4. **On a board that carries several classes the class is chosen by a
   parameter**, at the next boot, without reflashing: point 6 of the
   Decision stands.
5. **Order.** The tag and the board-file field can be added before a
   second class exists; the split itself is done with the first second
   class, together with a size measurement. Measured so far only: 95
   parameters cost 2005 B of flash; the code behind a class is the real
   cost and is not measured.

This narrows, and does not reverse, the alternative rejected below: there
is still no build per vehicle class. A board that can carry every class
runs one firmware and changes class by parameter; what is new is that a
board too small for that runs a firmware with fewer classes in it. PX4
does the same with the modules a board file lists and its narrower board
variants; that comparison is DL57's, the mechanism is ours.

## Alternatives
- One firmware build per vehicle class (ArduPilot): the owner rejected it;
  it also multiplies what has to be tested and flashed.
- A full mixer matrix as a parameter set (PX4 control allocation
  `CA_ROTOR*`): flexible, but asks the user for geometry the presets
  already know. Can be added as a "custom" frame later.
- A frame type per Rust type with generics: grows the binary per frame
  and fights ADR-0007's enum dispatch.
