<!-- SPDX-License-Identifier: BSD-3-Clause -->
# The plane (fixed wing)

The second vehicle class (ADR-0052). What is built today is stage FW2:
the plane in the core, flying Manual on the host; stage FW4: its
simulation plant, on which it is flown in the SITL
([the plants](../architecture/validation.md#the-plants)); and stage FW5:
Stabilize and the plane's failsafe without navigation; and ADR-0060 PN1:
navigation (Hold, Mission and Return as circles and legs). The first board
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

The firmware builds `Vehicle::Plane` from them (`install.rs`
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
| Stabilize | Stabilize (below): the sticks ask for a bank and a pitch, the throttle stick is the motor |
| AltHold (mode 3) | AltHold (below): the roll stick banks as in Stabilize, pitch holds the barometric height, the throttle adds the energy a climb needs |
| PositionHold, Hold, Mission, Return | navigation (below): with a position, circles and legs at the navigator's height; without one, the failsafe circle |
| Takeoff | the take-off (below): the motor waits for the throw, the climb-out, then Hold circling at the height |
| Land | the landing (below): a descending circle, the flare, the disarm; without a position the failsafe's gliding circle |
| the safety override | with a position, the failsafe's hold circles where it began (navigation); without one, the failsafe (below) |

The multirotor's control step, landing detection and crash guards do not
run for a plane; arming, RC, supervision and the failsafe triggers are
shared. The plane has its own landed detection (below): in the hand
waiting for a throw it is landed, flying it is not. The multirotor's
in-flight tilt cut-off (`CRASH_AIR`) does not run for a plane: a bank is
not a tip over.

When the estimator's attitude is not valid, Stabilize, AltHold and the
failsafe cannot run: the motor stops and the surfaces go to their trim.
AltHold needs a height estimate to be entered; losing it in AltHold
falls back to Stabilize (the shared supervision's rule).

With launch detection on (below) the motor of every armed mode waits
for the throw; a take-off from the ground waits for it whether it is on
or not.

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

## AltHold

An energy controller without an airspeed sensor (ADR-0052 sections 4
and 5, FW8; `plane/althold.rs`), in the shape of PX4's TECS when it has
no airspeed: pitch flies the height, the throttle pays for the climb at
an assumed constant speed.

1. **Target.** Entering AltHold takes the height the plane is at. The
   pitch stick out of its dead zone asks for a climb (back) up to
   `FW_T_CLMB_MAX` or a sink (forward) up to `FW_T_SINK_MAX` and moves
   the target at that rate, never more than
   `FW_T_CLMB_MAX x FW_T_ALT_TC` from the height; let go, the target
   stays where it is.
2. **Climb rate.** The stick's rate plus the height error over
   `FW_T_ALT_TC`, within the two limits.
3. **Pitch.** The flight path of that climb rate at `FW_AIRSPD_TRIM`,
   plus an integrator on the climb-rate error that finds the pitch of
   level flight (the unknown angle of attack, `FW_T_I_GAIN_PIT`), plus
   `FW_T_PTCH_DAMP` times the error. It starts at the pitch flown, so
   the nose does not jump on entry, and stops growing at a limit.
4. **Throttle.** The throttle stick sets it around `FW_THR_TRIM`
   (centre is the trim, full `FW_THR_MAX`, idle `FW_THR_MIN`), plus
   `FW_T_THR_CLMB` per m/s of climb asked for (less in a descent).
5. **No stall protection by speed** (section 5 item 2): below the trim
   the stick's throttle shrinks the climb that may be asked for, to none
   at the idle, and the highest pitch falls from `FW_P_LIM_MAX` to the
   glide's `FW_FS_PITCH`: with little power the plane sinks instead of
   pulling its nose up towards the stall.

The roll stick banks as in Stabilize, the yaw stick is added to the yaw
demand. Measured on the FW4 plant: the flying wing holds 5.5 .. 5.7 m
for 15 s after entering at 5.6 m, a 3 s full back stick lifts it 5.9 m,
a 22.5° turn keeps it within 0.4 m, a 2 s forward stick lowers it 3.7 m;
at idle with the stick back it glides down at -4° pitch above 17 m/s, and
climbs back when the throttle returns.

## Launch detection

Off by default (`FW_LAUN_DETCN_ON` 0; ADR-0052 section 6 item 1, FW8;
`plane/launch.rs`). On, an armed plane keeps its motor stopped,
whatever the throttle stick, until it is thrown: the forward specific
force at or above `FW_LAUN_AC_THLD` for `FW_LAUN_AC_T`, then the motor
after `FW_LAUN_MOT_DEL` (PX4's names and defaults). The surfaces fly the
mode all the while, so the plane leaves the hand with its wings already
held. Whether it is on is read at arming: turning it on in flight does
not stop the motor; once released the motor stays free until disarmed.

A hand launch is flown in Stabilize and AltHold is entered in the air:
AltHold entered in the hand holds the height of the throw (about the
hand's), which is not a climb-out.

## Navigation

ADR-0060 PN1; the shared navigator's triplet ([navigation](navigation.md))
with the plane's profile (`plane/nav.rs`) and the path guidance
(`plane/guidance.rs`, PX4's NPFG in shape):

- **The bank** comes from the guidance: from the position and the ground
  velocity, a look-ahead towards the path (a leg or a circle), turned
  into a lateral acceleration and a roll set point (`atan(a/g)`, at most
  `FW_R_LIM`) for the attitude loop, as the stick's roll in Stabilize.
  `NPFG_PERIOD` sets how fast a track error is closed, `NPFG_DAMPING`
  how much it overshoots. No wind estimate: the ground velocity makes
  the plane crab into a crosswind by itself; a circle is flown at a bank
  that changes around it.
- **The circle's trim**: the curvature's part of the bank assumes a
  coordinated turn (`g·tan(bank)`). An airframe that turns tighter or
  wider than that for its bank (the trainer in the simulation turns
  about a quarter tighter: its turn coordination assumes
  `FW_AIRSPD_TRIM`, 12 m/s, and it flies 16 m/s) would hold every circle
  a few metres inside or outside. A slow integrator of the circle's
  error, run only near the circle and along it, adds the difference
  (time constant `NPFG_PERIOD`, at most half the turn's own
  acceleration, from zero on each new circle or mode), so the circles
  are flown at `NAV_LOITER_RAD` within a metre.
- **The switch to the next leg** happens at the acceptance radius,
  `NAV_ACC_RAD` or the guidance's switch distance (0.32 of the track
  error bound, ground speed times `NPFG_PERIOD·NPFG_DAMPING`) when larger,
  as PX4's. The turn therefore begins earlier, and cuts the corner more,
  the faster the plane flies.
- **The height** is the set point's altitude, flown by AltHold's energy
  loop with centred sticks (throttle around `FW_THR_TRIM`).
- **PositionHold and Hold** circle at `NAV_LOITER_RAD` (80 m, negative
  counter-clockwise) around the point and at the height where the mode
  was selected.
- **Mission** flies each leg from the waypoint before; a waypoint is
  reached within `NAV_ACC_RAD` (or the guidance's switch distance, if
  larger) or when flown past, and within `NAV_FW_ALT_RAD` of its height.
  A waypoint with a hold time is circled for that time; the end of a
  mission circles the last waypoint.
- **Return** climbs on a circle where it began to `RTL_RETURN_ALT`, flies
  the leg home and circles over home, down to `RTL_DESCEND_ALT` (30 m
  above home) when it is higher, until the pilot takes over; it does not
  land (a planned landing is a mission whose last item is Land).
- **RC loss with a position:** the hold (`FS_HOLD_T`) circles where the
  link was lost, then Return.
- **A critical battery with a position** returns (whatever
  `BAT_CRIT_ACT` asks beyond a warning: a plane cannot land in place);
  the emergency level (`BAT_EMERG_V`) lands with the motor (ADR-0060 Q4).
- **Without a position** (no GNSS, no origin) a navigating mode flies the
  failsafe circle below; PositionHold is left for Stabilize by the shared
  mode rules.

## Take-off

ADR-0060 PN2 (`plane/takeoff.rs`), PX4's fixed-wing take-off in
behaviour. Takeoff (the mode, or a mission's take-off item) started on
the ground holds the motor until the throw, launch detection on or off
(its thresholds are `FW_LAUN_*`): in the hand the wings are level and
the nose at `FW_TKO_PITCH_MIN`. From the throw:

- the motor at `FW_THR_MAX` (AltHold's climb), the pitch at least
  `FW_TKO_PITCH_MIN`, towards 10 m above the take-off height so that it
  climbs through it;
- along the line from the take-off point on the heading at the throw;
  the bank opens with the height, none at the hand, all of `FW_R_LIM`
  5 m above it (PX4's `FW_LAUN_CLR_ALT`);
- half a metre under the height the take-off is done: Takeoff becomes
  Hold, circling the point reached; a mission goes on to its next item.

The height is the take-off item's, or `MIS_TAKEOFF_ALT` (25 m above
home, PX4's fixed-wing default) for the Takeoff mode. Takeoff entered in
the air climbs out the same way, without waiting.

## Landing

ADR-0060 PN3 (`plane/land.rs`), PX4's fixed-wing landing in behaviour:

- **A mission's Land item** lands straight ahead: when it begins, the
  touchdown point is set ahead on the course flown, where the
  `FW_LND_ANG` slope (5°) from the present height meets the ground.
  The plane flies level until the slope meets it, then down the slope,
  on the leg.
- **Land mode** lands on a circle of `NAV_LOITER_RAD` around the point
  where it began, sinking at the slope's rate at `FW_AIRSPD_TRIM`.
- **The flare** begins below `FW_LND_FLALT` above the ground, or one
  second of the present sink if that is higher: the motor off, the track
  kept. The sink it aims for falls with the height, from the sink at its
  start to `FW_LND_FL_SINK` at the ground; the pitch moves from the one
  at its start with the sink's error (more sink, nose up; less sink or a
  climb, nose down, so it does not balloon), at most `FW_LND_FL_PMAX`,
  at least `FW_LND_FL_PMIN` unless the flare began lower.
- **Landed**, the plane disarms after `DISARM_IDLE_T`.

**The ground** is home less `FW_LND_HOME_AGL` (1.5 m). Home is set where
the plane is armed, which for a hand launch is the hand; measured from
home, the flare began about 1.8 m too high and the plane floated for 9 s
and about 100 m (the PX4 comparison's finding 008). A plane armed on the
ground sets `FW_LND_HOME_AGL` to 0. A downward range sensor that sees
the ground gives the flare's height instead. The touchdown comes at
about the approach's speed (16 m/s for the trainer, against 9 m/s after
the old float): the energy loop has no landing airspeed to slow the
approach down (PX4's `FW_LND_AIRSPD`; not built).

Not built yet: `DO_LAND_START` and Return by the mission's landing
(ADR-0056 NV7); the mission's Land item has no point of its own.

### Landed detection

`plane/landed.rs`, PX4's fixed-wing land detector in behaviour: still is
a ground speed under 0.7 of `LNDFW_VEL_XY_MAX` and a climb rate within
`LNDFW_VEL_Z_MAX`; still for 2 s is landed, one step that is not is in
the air. In the hand waiting for a throw the plane is landed. Without a
ground velocity a rotation (over 0.5 deg/s) or a climb says "in the
air", nothing says landed: a straight glide in calm air is not taken for
the ground.

## The failsafe without navigation

The shared supervision decides the mode (RC loss, a critical battery,
the fence); `plane/failsafe.rs` decides what the plane flies in it:

| Phase | When | Roll, pitch, motor |
|---|---|---|
| Hold | the safety override while the failsafe waits for the link (`FS_HOLD_T`) | level, level, `FW_THR_TRIM` |
| Circle | after the hold, for `FW_FS_LOIT_T` | `FW_FS_BANK` right, level, `FW_THR_TRIM` |
| Glide | after the circle; at once for a mode a critical battery forced | `FW_FS_BANK`, `FW_FS_PITCH`, motor off |

Return, Mission, Hold and Land without a position fly the same circle on
the same timer; only a critical battery glides at once. The link coming back during the hold returns the
plane to the pilot's mode (the shared failsafe's rule).

Without GNSS the plane's estimator neither fuses the multirotor's drag
model nor holds a moving plane at its last position (book
[Estimator](estimator.md#a-fixed-wing-without-gnss), DL501):
before, the trainer flew into the ground in Stabilize 12 s after the
launch. The scenarios `no_gnss_rc_loss_circle_glide_*` fly the hold, the
circle and the glide above with no GNSS from the start, on both
airframes, and `no_gnss_stabilize_turns_*` 120 s of Stabilize with turns
(`max_tilt_error_deg`, `max_height_error_m`).

## Tuning

Every number above is a parameter (`plane/params.rs`, groups "Plane
stabilize", "Plane rate controller", "Plane failsafe", "Plane altitude
hold", "Plane launch detection"; the defaults are PX4's where PX4 has
the parameter, but for AltHold's climb and sink limits, which are a small
wing's):

| Parameters | What they change |
|---|---|
| `FW_R_LIM`, `FW_P_LIM_MAX`, `FW_P_LIM_MIN` | the largest bank and pitch the sticks ask for |
| `FW_R_TC`, `FW_P_TC` | how fast the attitude follows: smaller is quicker and less damped |
| `FW_RR_P/I/FF/IMAX`, `FW_PR_*`, `FW_YR_*` | the rate loops: raise FF until a stick step is followed without the integrator, then P against overshoot, I for a held trim error |
| `FW_AIRSPD_TRIM` | the speed the turn coordination assumes |
| `FW_THR_TRIM` | the motor in the hold and the circle |
| `FW_FS_BANK`, `FW_FS_LOIT_T`, `FW_FS_PITCH` | the failsafe circle's bank, its powered time, the glide's pitch |
| `NPFG_PERIOD`, `NPFG_DAMPING` | navigation: how fast and how damped a track error is closed; a shorter period banks harder |
| `NAV_LOITER_RAD`, `NAV_ACC_RAD`, `NAV_FW_ALT_RAD` | navigation: the circles' radius and direction, a waypoint's acceptance radius and height band |
| `FW_T_ALT_TC`, `FW_T_CLMB_MAX`, `FW_T_SINK_MAX` | AltHold: how fast a height error is closed, the climb and sink limits and the stick's full rates |
| `FW_T_I_GAIN_PIT`, `FW_T_PTCH_DAMP` | AltHold's pitch: how fast the level-flight pitch is found, the damping of the climb rate |
| `FW_THR_MIN`, `FW_THR_MAX`, `FW_T_THR_CLMB` | AltHold's throttle range and the throttle a climb costs; at `FW_THR_MIN` the pitch is capped at the glide's |
| `FW_LAUN_DETCN_ON`, `FW_LAUN_AC_THLD`, `FW_LAUN_AC_T`, `FW_LAUN_MOT_DEL` | launch detection: on, the throw's acceleration and time, the motor's delay |

After a change, run the plane's scenarios on both airframes
(`cargo run --release -p sim-runner -- --scenario scenarios/plane`) and
the SITL tests (`cargo test --release -p sim-runner --lib tests_plane`).
The scenarios check the bank and pitch reached against the limits, the
recovery from a bank and from gusts, the link coming back, the battery's
glide, and the navigation (`nav_*`): the Hold circle's radius within a
metre in still air and in a 5 m/s wind, a mission's legs within a
cross-track bound in still air and in a crosswind, the first corner's
closest pass and cut, Return's climb, its leg home and its circle, RC
loss to Return, and the landings: Land's circle, the flare that does not
climb, a mission's touchdown within 40 m of its touchdown point
(`max_home_dist_m`, `min_home_dist_m`, `mean_home_dist_m` and
`touchdown_home_dist_m` with `point_ne_m`, and `max_cross_track_m` with
`line_ne_m`, measure them).

The same Stabilize and AltHold also fly in JSBSim (FW7, FW8): the
flying wing `sim/jsbsim/aircraft/oxiwing`, armed with launch detection
on, keeps its motor stopped in the hand and starts it on the throw,
holds the wings level, follows a full roll stick and a pitch stick step,
holds its height in AltHold and climbs 6 m on the stick, and on RC loss
(with a position) enters Return and climbs on its circle, banked right
within `FW_R_LIM` (ADR-0060); the `jsbsim` gate checks it and replays its log
bit-exact (`bash tools/ci/gates.sh jsbsim`; the profile and its limits are
in the book's validation page). The conventional trainer has no JSBSim
file yet.

**Not yet:** airspeed scaling of the gains, rate limits (PX4's
`FW_R_RMAX` and the like), speed control (TECS with an airspeed
sensor, FW9), take-off and landing (ADR-0060 PN2, PN3), the plane's
geofence (PN4), a wind estimate (PN5), navigation in JSBSim. **The
parameter store:** with ADR-0060's 5 parameters a plane build that also
carries the neural-network door has 216 parameters. The F4 store has kept 5120 bytes (243 entries)
since DL492, so an F405 plane image with `nn` builds; the H7's FRAM
store still keeps 4096 (194), so a Cube plane image needs `[nn] backend =
"none"` in its board file until that store grows (no board file has the
plane class yet). A long 45-degree bank on the trainer makes the estimator reset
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

ADR-0060 PN1, measured on 2026-12-18 with a probe board file (the GEPRC
F405 board file with `classes = ["plane"]`; no board file in `boards/`
has the plane class yet, so the `size` gate does not build it):
navigation costs 3732 B of flash and 136 B of RAM, and the stack's
headroom over its 32768 B minimum goes from 604 B to 468 B.

ADR-0060 PN2 and PN3 (take-off, landing, landed detection), measured on
the plane fixture board (`boards/example-wing.toml`, gate `size`) on
2026-12-18: 5836 B of flash and 240 B of RAM (ADR-0060 section 8).
