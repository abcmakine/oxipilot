<!-- SPDX-License-Identifier: BSD-3-Clause -->
# The plane (fixed wing)

The second vehicle class (ADR-0052). What is built today is stage FW2:
the plane in the core, flying Manual on the host; stage FW4: its
simulation plant, on which it is flown in the SITL
([the plants](../architecture/validation.md#the-plants)); and stage FW5:
Stabilize and the plane's failsafe without navigation. The first board
(the SpeedyBee F4 Wing) is a later stage; nothing of the plane has run on
a board yet.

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

## What a plane flies in each mode

| Mode | The plane's outputs |
|---|---|
| Disarmed | motor stopped, surfaces at their trim |
| Manual | the sticks: roll, pitch, yaw demands plus the trims (pitch stick forward is nose down, as on the multirotor), the throttle stick the motor |
| Stabilize, AltHold, PositionHold | Stabilize (below): the sticks ask for a bank and a pitch, the throttle stick is the motor. AltHold and PositionHold fly Stabilize until the plane has its own (TECS and navigation, later stages) |
| the safety override, Return, Mission, Land | the failsafe (below): wings level, then a circle, then a gliding circle |

The multirotor's control step, landing detection and crash guards do not
run for a plane; arming, RC, supervision and the failsafe triggers are
shared. An armed plane counts as in the air (the shared `landed` flag is
cleared while it is armed in any mode but Disarmed): it has no landing
detection yet (it comes with navigation, ADR-0052 section 6), and a
battery failsafe must not take it for landed. The multirotor's in-flight
tilt cut-off (`CRASH_AIR`) does not run for a plane: a bank is not a tip
over.

When the estimator's attitude is not valid, Stabilize and the failsafe
cannot run: the motor stops and the surfaces go to their trim.

**The kill switch** stops the motor only: the plane stays armed and its
surfaces keep following the sticks, or Stabilize keeps the wings level
(the owner's starting point, ADR-0052 question 5). A multirotor's kill
switch still disarms.

## Stabilize

Two loops per axis, in the shape of PX4's fixed-wing attitude and rate
controllers (`plane/attitude.rs`, `plane/rate.rs`):

1. **Attitude.** The roll stick asks for a bank of up to `FW_R_LIM`, the
   pitch stick for a pitch between `FW_P_LIM_MIN` (stick forward) and
   `FW_P_LIM_MAX` (stick back); the error over the time constant
   (`FW_R_TC`, `FW_P_TC`) is the angle rate asked for.
2. **Turn coordination.** A banked plane at `FW_AIRSPD_TRIM` turns at
   `g·tan(bank) / V`. That heading rate is added before the angle rates
   become body rates, so in a held bank the elevator pulls the nose round
   the turn and the rudder, where the airframe has one, yaws with it.
3. **Rate.** Per axis a PI on the body-rate error plus a feed-forward of
   the rate asked for (`FW_RR_*` roll, `FW_PR_*` pitch, `FW_YR_*` yaw).
   The integrator stays within `*_IMAX` and does not grow while the
   output is saturated the way the error pushes. The yaw loop runs only
   where the airframe has a yaw surface (not on the flying wing); the yaw
   stick is added to its demand.

The gains are tuned at `FW_AIRSPD_TRIM` and not scaled with airspeed
(no airspeed sensor yet). The motor is the throttle stick; Stabilize
holds attitude, not height or speed.

## The failsafe without navigation

The shared supervision decides the mode (RC loss, a critical battery,
the fence); `plane/failsafe.rs` decides what the plane flies in it:

| Phase | When | Roll, pitch, motor |
|---|---|---|
| Hold | the safety override while the failsafe waits for the link (`FS_HOLD_T`) | level, level, `FW_THR_TRIM` |
| Circle | after the hold, for `FW_FS_LOIT_T` | `FW_FS_BANK` right, level, `FW_THR_TRIM` |
| Glide | after the circle; at once for a mode a critical battery forced | `FW_FS_BANK`, `FW_FS_PITCH`, motor off |

Return, Mission and Land have no plane navigation yet, so they fly the
same circle on the same timer. The shared Return's progress check turns
a circling Return into Land after a few seconds (it never comes nearer
home); Land therefore circles on the timer as well, and only a critical
battery glides at once. The link coming back during the hold returns the
plane to the pilot's mode (the shared failsafe's rule).

## Tuning

Every number above is a parameter (`plane/params.rs`, groups "Plane
stabilize", "Plane rate controller", "Plane failsafe"; the defaults are
PX4's where PX4 has the parameter):

| Parameters | What they change |
|---|---|
| `FW_R_LIM`, `FW_P_LIM_MAX`, `FW_P_LIM_MIN` | the largest bank and pitch the sticks ask for |
| `FW_R_TC`, `FW_P_TC` | how fast the attitude follows: smaller is quicker and less damped |
| `FW_RR_P/I/FF/IMAX`, `FW_PR_*`, `FW_YR_*` | the rate loops: raise FF until a stick step is followed without the integrator, then P against overshoot, I for a held trim error |
| `FW_AIRSPD_TRIM` | the speed the turn coordination assumes |
| `FW_THR_TRIM` | the motor in the hold and the circle |
| `FW_FS_BANK`, `FW_FS_LOIT_T`, `FW_FS_PITCH` | the failsafe circle's bank, its powered time, the glide's pitch |

After a change, run the plane's scenarios on both airframes
(`cargo run --release -p sim-runner -- --scenario scenarios/plane`) and
the SITL tests (`cargo test --release -p sim-runner --lib tests_plane`).
The scenarios check the bank and pitch reached against the limits, the
recovery from a bank and from gusts, the RC-loss hold, circle and glide
with its touchdown speed, the link coming back, and the battery's glide;
`rc_loss_circle_*` sets `FW_FS_LOIT_T` 40 to keep the run short.

The same Stabilize also flies in JSBSim (FW7): the flying wing
`sim/jsbsim/aircraft/oxiwing`, thrown from the hand, holds the wings
level, follows a full roll stick and a pitch stick step and flies the
RC-loss circle; the `jsbsim` gate checks it and replays its log
bit-exact (`bash tools/ci/gates.sh jsbsim`; the profile and its limits are
in the book's validation page). The conventional trainer has no JSBSim
file yet.

**Not yet:** airspeed scaling of the gains, rate limits (PX4's
`FW_R_RMAX` and the like: a plane build has 193 of the
parameter store's 194 entries), height and speed control (TECS), navigation
to home. A long 45-degree bank on the trainer makes the estimator reset
its position once (no wind or sideslip fusion), which the bank scenarios
allow. The kill switch is covered by core tests only: the SITL's four RC
channels leave no channel for it.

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
