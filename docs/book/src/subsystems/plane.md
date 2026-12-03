<!-- SPDX-License-Identifier: BSD-3-Clause -->
# The plane (fixed wing)

The second vehicle class (ADR-0052). What is built today is stage FW2:
the plane in the core, flying Manual on the host, and stage FW4: its
simulation plant, on which Manual is flown in the SITL
([the plants](../architecture/validation.md#the-plants)). Stabilize, the
plane's failsafe circle and the first board (the SpeedyBee F4 Wing) are
later stages; nothing of the plane has run on a board yet.

The classes after it (rover and boats, sub, VTOL) and where their files
will go are on [Vehicle classes](vehicle-classes.md).

## Built only where it is asked for

The plane is a cargo feature: `plane` on `core-vehicle` and
`core-autopilot`, `class-plane` on the firmware, which `tools/fw-build.sh`
passes for a board file whose `[board] classes` lists `plane` (see
[Add a board](../guides/add-board.md)). Without it `Vehicle` has no plane
variant, no match has a plane arm, the plane's parameters do not exist,
and a multirotor board's step is the multirotor's alone (`hotpath`
unchanged). The host workspace builds with it (`paramgen` asks for it),
so `cargo test` covers both classes.

The multirotor code is still compiled into every build, a plane build
included: a firmware without it is a later stage.

## The vehicle at boot

| Parameter | Meaning |
|---|---|
| `FRAME_CLASS` | -1 (default) the board's default class, the first of its board file's `classes`; 0 multirotor; 1 plane. Exists only in a build with the plane. A firmware without the multirotor class flies a plane whatever is stored. |
| `FW_AIRFRAME` | The airframe table's entry (below); 0, conventional, is the default. |
| `FW_TRIM_ROLL`, `FW_TRIM_PITCH`, `FW_TRIM_YAW` | Control-space trims (-0.25..0.25), added to the demands before the mixer, disarmed too. |

The firmware builds `Vehicle::Plane` from them (`setup.rs`
`vehicle_for`), and the heartbeat says `MAV_TYPE` 1 (fixed wing) for a
plane, 2 otherwise. The log header carries the plane as vehicle tag 1
with its airframe code; a decoder from before it rejects the header.

## The airframe table

An airframe is data, `core_vehicle::airframe`: one `const` entry per
layout, listing its motors and surfaces in output order, each with its
role (a label: left aileron, elevon, V-tail, ...) and its roll, pitch and
yaw effect per unit command, a motor its thrust. The signs: a surface's
+1 is its trailing edge down (right, for a rudder); a servo that moves the
other way is reversed on its output (`OUT_REV`), not in the table.

| `FW_AIRFRAME` | Airframe | Motor *k* / servo *k* |
|---|---|---|
| 0 | conventional | motor 1; servo 1 left aileron, 2 right aileron, 3 elevator, 4 rudder |
| 1 | flying wing | motor 1; servo 1 left elevon, 2 right elevon |
| 2 | V-tail | motor 1; servo 1 left aileron, 2 right aileron, 3 left V-tail, 4 right V-tail |

At boot the table becomes an effectiveness matrix and the allocation's
`Mixer` inverts it (ADR-0019), as for a multirotor frame. The plane's
mixing (`plane/mix.rs`) then serves the thrust first, then roll, pitch
and yaw, each with the room the ones before left, and reports what
saturated: a full roll and full pitch on elevons keeps the roll.

### Add an airframe

A new layout is one entry and its tests, no control code:

1. Append a `const` `Airframe` to `crates/core-vehicle/src/airframe.rs`
   with the next code, and add it to `AIRFRAMES`. A surface kind the
   table lacks is one more `Surface` variant.
2. Widen `FW_AIRFRAME`'s range in `core-autopilot/src/plane/params.rs`
   (a test checks it against the table) and run `paramgen`.
3. The table's tests run every entry: a mixer is built, a pure roll,
   pitch or yaw demand moves only its axis the right way, and the output
   check finds every actuator an output. Add a test of the layout's own
   behaviour (which surface moves for which stick).

## Manual, and what a plane does in the other modes

| Mode | The plane's outputs |
|---|---|
| Disarmed | motor stopped, surfaces at their trim |
| Manual, Stabilize, AltHold, PositionHold | the sticks: roll, pitch, yaw demands plus the trims (pitch stick forward is nose down, as on the multirotor), the throttle stick the motor. Every pilot mode flies as Manual until Stabilize is built (FW5) |
| Mission, Return, Land, the safety override | motor stopped, surfaces at their trim: the plane glides as trimmed (the failsafe circle is FW5) |

The multirotor's control step, landing detection and crash guards do not
run for a plane; arming, RC, supervision and the failsafe triggers are
shared.

**The kill switch** stops the motor only: the plane stays armed and its
surfaces keep following the sticks (the owner's starting point,
ADR-0052 question 5). A multirotor's kill switch still disarms.

**Arming** checks the outputs of the airframe: every motor and every
surface has exactly one output (`plane/outputs.rs`), else
`MotorOutputs`. `OUTn_FUNC` -1 follows the board file's function, and
without one output 1 is motor 1 and the next outputs servo 1, 2, ...
Servo codes are 33 and up (ADR-0048); `OUTn_FUNC`'s range and the
firmware's servo output stage reach them with the board stage.

## Size

Measured on 2026-12-01 in one checkout (ADR-0052 section 8), F405
(GEPRC F405 board file):

| Build | Flash | RAM |
|---|---|---|
| main, multirotor | 346112 B | 103612 B |
| this stage, multirotor | 346048 B | 103612 B |
| this stage, multirotor and plane | 352576 B | 103684 B |
| this stage, plane class only (multirotor code still in) | 351184 B | 103684 B |

The plane costs about 6.5 KB of flash and 72 B of RAM.
