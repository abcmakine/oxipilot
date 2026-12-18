<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0056: Navigation: a vehicle-independent navigator

**Status:** Accepted (2026-12-04). Written by a worker session for the
coordinator (decision-log row DL402); the owner accepted the
recommendations of section 10 on 2026-12-04 with two conditions, written
as sections 7a and 7b: every stage is tested strictly in simulation, and
every choice is documented and can be changed later (row DL403). Starts what the owner asked
for on 2026-12-04 ("lay the foundations of navigation") while the plane
class (ADR-0052) is being built. ADR-0052 section 10 leaves the plane's
navigation (Position, Return, Mission, Land, geofence) to "its own ADR
after FW8": this ADR is the layer under it, shared by every class; the
plane's own guidance (path following, loiter circles, the landing
approach and flare) stays that later ADR. Builds on ADR-0002 (the loop
is not async), ADR-0006 (replay), ADR-0026 (the step's machine code),
ADR-0035 (the geofence action is not overridden; Return's progress
check), ADR-0037 (position validity on dead reckoning), ADR-0041 (the
estimator), ADR-0046 and ADR-0053 (the class layout).

## 1. Context

Position flight works for the multirotor in SITL: PositionHold (roadmap
D5), Return and Land (D6), the geofence in the air (D7); missions (D8)
upload, start and fly take-off, waypoints, Land and Return in the SITL
test flights (`sim/runner/src/tests_mission.rs`). None of it has flown.
The code that decides **where the vehicle should go** is spread over the
`Autopilot` methods and mixed with the multirotor's control:

| What | Where today | State it keeps (fields of `Autopilot`) |
|---|---|---|
| Home | `commands.rs` (set at arming), `lib.rs` (height at take-off) | `home_ne`, `home_alt_m` |
| Mission storage and validation | `crates/core-mission` | `mission` |
| Mission upload and start | `mission.rs` (`upload_mission`, `start_mission`) | - |
| Mission progress | `mission.rs` (`begin_item`, `advance_mission`), called from the Mission arm of `control.rs` | `mis_index`, `mis_reached`, `mis_done` |
| Return | `failsafe.rs` (`enter_return`, `advance_return`, the progress check `supervise_return`, `return_stalled`), called from the Return arm of `control.rs` | `rtl_phase`, `rtl_phase_since`, `rtl_alt_m`, `rtl_check_*`, `rtl_bad_s` |
| Land where it is | `failsafe.rs` (`enter_land`) | - |
| Hold in a failsafe, the fence's forced landing (brake, then land where it stops) | `failsafe.rs` (`enter_failsafe`, `forced_landing`) | `fs_hold`, `brake_to_stop` |
| Take-off command | `multirotor/takeoff.rs` (AltHold, no horizontal position) | `takeoff_ramp` |
| The set point all of them write | - | `pos_sp_ne: [f32; 2]` (local north, east), `alt_sp: f32` (local height up) |
| Geofence: detection, action | `crates/core-compliance`; `failsafe.rs` (`supervise_fence`, ADR-0035) | `fence_step`, `fence_forced` |

Three things follow. A plane cannot reuse any of it: its Return is a
climb on course, a circle over home and maybe a planned approach, not a
climb in place and a vertical descent, yet the decisions (which item is
next, when it is reached, which Return phase) are the same. The single
`pos_sp_ne`/`alt_sp` pair cannot say what kind of target it is (go there,
circle there, land there, take off), where the leg started, or what comes
after it: a multirotor does not need that today, a plane cannot fly
without it (a path between two points, a turn begun before the corner).
And the rover (ADR-0053, stage R6 `nav.rs`) would write a third copy.

PX4 solved the same problem with one module, the navigator, between the
commander (who decides the mode) and each class's position controller:
it runs the mission, Return, Land, Loiter and Take-off, owns home and the
geofence check, and publishes one message, the position set-point
triplet (previous, current, next), that the multicopter, fixed-wing and
rover controllers each read in their own way (section 8).

## 2. Decision: the navigator, what it owns

1. **One navigator for every class**: a module of `core-autopilot`,
   `crates/core-autopilot/src/navigator/`, beside `mission.rs` (not in
   `lib.rs`, not under `multirotor/`). Its state is one struct,
   `Navigator`, a field of `Autopilot`; its files by topic: `mod.rs`
   (the struct, its update, the profile of section 4), `home.rs`,
   `mission.rs` (execution only), `rtl.rs`, `land.rs`, `loiter.rs`,
   `takeoff.rs`, `triplet.rs` (building the triplet).
2. **It owns** home (horizontal and vertical, local and global); the
   execution of the mission (the current item, when it is reached, the
   hold at a waypoint, the next item, the end); Return (its phases and
   their targets, its progress check's measurement); Land at a point
   (where it is, at a given point, or where the vehicle comes to rest);
   hold/loiter at a point (the failsafe's hold, the end of a mission,
   Return's wait over home); the automatic take-off of a mission item;
   and the routing of a geofence reaction to one of these.
3. **It does not own the mode.** Who chooses the mode stays where it is:
   commands (`commands.rs`), the RC switch (`rc.rs`), the failsafe and
   the fence (`failsafe.rs`, `supervise.rs`), so ADR-0035's rule (a
   forced fence action is not overridden) stays in one place. The
   navigator is told the mode and what to do, and reports what happened
   (an item started, the mission finished, Return arrived, Return
   stalled, a target cannot be computed). The `Autopilot` turns the
   reports into the existing events (`MissionItemStarted`,
   `MissionFinished`, `ReturnStalled`) and into mode changes, as PX4's
   commander does with the navigator's results.
4. **It does not own the stored mission or its validation**:
   `crates/core-mission` keeps storing and checking items, and
   `mission.rs` keeps the ground-station side (upload, download, the
   checks before a start). The navigator reads the stored items.
5. **It does not detect the fence**: `core-compliance` detects, the
   failsafe decides the action (ADR-0035, unchanged), the navigator
   flies it: the fence's Return is the navigator's Return, the forced
   landing is a Land "where the vehicle comes to rest" (item 2 of
   section 3), the hold before a failsafe action is a loiter at the
   current point. A level descent without a position (PX4's Descend,
   ADR-0035 decision 7, ADR-0037 decision 6) is not navigation: the
   navigator marks the current set point invalid and the class flies its
   own level descent, as today.
6. **Pilot modes are not navigation.** Stabilize, AltHold and
   PositionHold with the sticks stay the class's own (PX4's manual
   flight tasks are not the navigator either). The navigator acts in
   Mission, Return, Land and the safety override's hold and landing with
   a position.

## 3. Decision: the set-point triplet

The navigator's only output to a class is a triplet, written in
`crates/core-types/src/nav.rs` so the log, the telemetry and replay can
carry it later (stage NV3):

```rust
pub struct SetpointTriplet {
    pub previous: Setpoint,
    pub current: Setpoint,
    pub next: Setpoint,
}

pub struct Setpoint {
    /// False: no target (the class does its own safe thing).
    pub valid: bool,
    pub kind: SetpointKind,
    /// False: "here", the point where the vehicle comes to rest.
    pub xy_valid: bool,
    /// Local NED, the estimator's origin, m (z down).
    pub pos_ned_m: Vec3,
    /// The same point, global: 1e-7 degree and mm above mean sea level.
    pub lat_1e7: i32,
    pub lon_1e7: i32,
    pub alt_amsl_mm: i32,
    /// Heading to hold, rad; NaN: the class chooses.
    pub yaw_rad: f32,
    /// Horizontal and vertical distance that count as arrived, m.
    pub accept_radius_m: f32,
    pub alt_accept_m: f32,
    /// Loiter circle radius, m; negative: counter-clockwise (MAVLink's
    /// sign); 0: hold the point (a class that can stop).
    pub loiter_radius_m: f32,
    /// Ground speed wanted on the leg, m/s; NaN: the class's default.
    pub cruise_mps: f32,
}

pub enum SetpointKind { Position, Loiter, Takeoff, Land, Idle }
```

1. **The kinds are PX4's** minus its velocity kind (no navigator mode of
   ours makes one): Position (go to the point), Loiter (stay at it: hold
   or circle), Takeoff (climb from the ground to the point's height),
   Land (descend at the point to the ground; the height is ignored),
   Idle (on the ground, nothing to do: motors at idle or off).
2. **Both frames, no `f64`.** The navigator converts each target once,
   when it is set (with `core_mission::local_target` and the estimator's
   origin, as today), and carries both: the local NED point is what a
   class controls on (f32 keeps millimetres to beyond 10 km from the
   origin); the integer global point is what the telemetry, the log and
   a long plane leg read without f32 loss. An estimator reset or a new
   origin (ADR-0037 decision 5) shifts the local points the way today's
   "here" set points follow a reset; the global ones do not move.
3. **"Here" is a set point of its own** (`xy_valid` false): the class
   brakes and takes its own stop point (the multirotor's
   `brake_to_stop`, ADR-0035 decision 2), or circles where it is (a
   plane). The navigator does not guess where a class stops.
4. **Acceptance and loiter radius come from the item or the class**: an
   item that gives one keeps it; otherwise the class's navigation
   profile (section 4) gives the default.
5. **Previous and next are filled whenever they exist** (the leg's start;
   the item after the current one), even if a class does not read them.

## 4. Decision: where it runs, and the class's profile

1. **Inside `Autopilot::step`, every step**, after supervision (the
   mode for this step is decided: failsafe, fence, battery, commands)
   and before the class's control step, which reads the triplet. Time is
   an argument (`t: Timestamp`, ADR rule 2); no allocation (the triplet
   is a value, about 150 bytes, in the `Navigator`); no panic (an item
   out of range or a target that cannot be converted gives an invalid
   set point and a report, never an index panic); no `f64`. It runs at
   the loop rate because today's `advance_mission` and `advance_return`
   do, which keeps the move bit-identical; a slower rate is a later
   measurement, not a decision (question 5).
2. **The navigator never branches on the class.** What differs between
   classes reaches it as a `NavProfile`, a small struct each class gives
   (const, from its parameters): whether it can stop and hover in place
   (`can_hold_point`), whether it lands vertically (`lands_in_place`),
   its default acceptance radius, its smallest loiter radius, and how its
   Return ends (land, or circle over home). The multirotor's profile
   reproduces today's numbers (acceptance 1 m, `DEFAULT_ACCEPT_RADIUS_M`;
   Return arrival `RTL_ARRIVE_RADIUS_M` and `RTL_ARRIVE_SPEED_MPS`; loiter
   radius 0; lands in place). PX4 branches on rotary or fixed wing inside
   its mission blocks; a profile keeps that out of the shared code, in
   the spirit of "no board-specific code".
3. **The parameters move with their meaning.** `RTL_RETURN_ALT` and
   `RTL_LOITER_T` describe navigation and become common (no class tag);
   `RTL_CLIMB_VEL`, `TKO_ALT_MAX` and the landing speeds stay multirotor
   (they are the class's controller). Names and values do not change.
   New `NAV_*` parameters (PX4's `NAV_ACC_RAD`, `NAV_LOITER_RAD`) come
   only with the class that needs a value different from its profile's
   default (the plane, NV6).

## 5. Decision: how each class consumes the triplet

| Kind | Multirotor (today, after NV2) | Plane (after FW8, its own ADR) | Rover (ADR-0053 R6) |
|---|---|---|---|
| Position | flies to `current` (straight, as today); `previous` and `next` unread until NV5 | follows the line `previous` to `current`, begins the turn to `next` early | pure pursuit along `previous` to `current` |
| Loiter | holds the point (radius 0), or `xy_valid` false: brakes, holds where it stops | circles `current` at `loiter_radius_m` in its direction | stops at the point (a boat: holds against drift) |
| Takeoff | climbs at its position to `current`'s height | launch (FW8 detection) and climb-out on the launch heading to the height, then Loiter | not used |
| Land | descends at the point at the landing speeds (`LAND_*`) | approach along `previous` to `current` (touchdown), flare and motor off by the class | stops at the point |
| Idle | idle thrust on the ground, the idle disarm | motor off | stopped |
| invalid | its own level descent (today's failsafe without position) | its failsafe circle (ADR-0052 section 6) | stop |

The triplet is the whole contract: a class reads nothing else of the
navigator. The multirotor reads `current` only until NV5, so its flight
is today's.

## 6. Decision: today's code moves behind it without a behaviour change

1. **The proof is bit-identical logs.** Before the move, every scenario
   under `scenarios/` is run with `sim-runner --scenario <file> --log`
   (one file at a time; `--log` takes one) and the outputs logged every
   step (`--log-out-every 1`); after it, the same; `cmp` must find no
   difference. The logs hold the inputs and every output (ADR-0006), so
   equal logs are equal behaviour at every step. The mission's own test
   flights are in `tests_mission.rs`, not in the scenario format, so the
   first stage first adds a `kind = "mission"` event (an upload) to the
   scenario format and two mission scenarios (take-off, waypoints, Land;
   take-off, waypoint, Return), recorded at that commit, before any core
   file moves.
2. **A move moves code only.** A method that mixes navigation and the
   multirotor's controller (`enter_return` sets the targets and resets
   `vel_ctrl`, `stick_acc`, `landing_since`) is split into its two halves,
   called in the same step in the same order; the halves touch disjoint
   fields, so the split changes no value. No constant, threshold or
   order of evaluation changes.
3. **No test changes but its paths.** A test that has to change to pass
   is a behaviour change and belongs to another stage.
4. **`hotpath` is expected to move** (code changes place; ADR-0026):
   accepted with `HOTPATH_WRITE=1` and the reason "navigator move, logs
   bit-identical". `size` stays within every board's budget.

## 7. Stages

One worker session per stage, one PR each, area Core unless named; every
stage updates its book page (`subsystems/missions.md`,
`subsystems/modes-and-failsafe.md`, a new `subsystems/navigation.md`
from NV1) and adds its decision-log row. A stage that runs on a board is
benched by the coordinator before the merge (DL303).

| Stage | What | Gates | Done when |
|---|---|---|---|
| **NV1** pure move | Simulation: the scenario `mission` event and two mission scenarios (first commit, logs recorded). Core: `navigator/` with `Navigator` holding home, the mission progress and Return's state; `begin_item`, `advance_mission`, `enter_return`'s navigation half, `advance_return`, the progress check's measurement, `enter_land`'s and `enter_failsafe`'s target half moved into it; `pos_sp_ne`/`alt_sp` still written, by the navigator | `core`, `quick`, `scenarios`; `firmware` for `size` | every scenario log byte-equal before and after; no test edited but paths; bench: GEPRC and Cube boot, arm, Land and Return selectable (no flight) |
| **NV2** the triplet | Core: `core-types/src/nav.rs` (the types of section 3), `NavProfile` with the multirotor's values; the navigator builds the triplet; the multirotor reads `current` in Mission, Return, Land and the safety override's positioned hold and landing instead of `pos_sp_ne`/`alt_sp` (which remain for PositionHold and the pilot modes) | `core`, `quick`, `scenarios` | logs byte-equal again; unit tests of the triplet (an item out of range gives an invalid set point, an origin of zero gives no target, a reset shifts local and not global) |
| **NV3** the triplet seen | Log and replay: the triplet in `Outputs` and the log schema; Protocols: `POSITION_TARGET_GLOBAL_INT` (MAVLink id 87) from `current`; book `reference/mavlink.md` | `quick`, `protocols`, `firmware` | OxiDeck shows the target on the map in SITL; bench: the message on the Cube with a Return selected on the ground |
| **NV4** class-independent items | Core and Protocols: `MissionItem::Land` at a position (`NAV_LAND` with lat/lon; today's Land where it is stays), `LoiterUnlimited`, `LoiterTime`, `LoiterToAlt` (radius and direction), `ChangeSpeed`; the parameter class tags of section 4 item 3 | `core`, `protocols`, `scenarios` | a scenario per new item; the existing ones unchanged |
| **NV5** multirotor uses the triplet fully (owner's answer to question 2) | Core: `multirotor/`: line following `previous` to `current`, cornering toward `next` | `core`, `scenarios`, `jsbsim` | scenarios' tracks within their tolerances, their expectations updated where the track changes, the change stated in the PR; flight on GEPRC (owner) |
| **NV6** plane profile | Core: the plane's `NavProfile` and `NAV_ACC_RAD`, `NAV_LOITER_RAD` (after FW8 and the plane navigation ADR); Return ending in a circle over home | `core`, `scenarios`, `jsbsim` | plane SITL (FW4 plant): Mission and Return fly as loiter circles and legs; multirotor logs byte-equal. Built as ADR-0060 PN1 |
| **NV7** planned landing | Core and Protocols: `DO_LAND_START` landing sequence, Return by the mission's landing (PX4 `RTL_TYPE` 1) for classes whose profile does not land in place | `core`, `protocols`, `scenarios`, `jsbsim` | a plane SITL Return ends on the planned approach |

NV1 first; NV2 needs NV1; NV3 and NV4 need NV2 and can run side by side
(different files). NV5 waits for the owner's answer. NV6 and NV7 wait for
FW8 and the plane navigation ADR.

**NV2 as built** (row DL421): the types of section 3 and `NavProfile`
are in `core_types::nav`; the multirotor's profile is `NAV_PROFILE` in
`multirotor/navigation.rs`. "Reads `current`" is built as PX4's flight
task does it: the multirotor's position controller keeps its own target
and takes `current` into it whenever the navigator sets a new point, so
a stick nudge, the brake to a stop point and a suspected touchdown keep
moving the class's target as before; Return's wait and descent change
the kind at the same point and do not move it. A Land item keeps the
height of the target before it. All 95 scenario logs are byte-equal
before and after. Sizes: GEPRC F405 flash 390700 B, RAM 81044 B; Cube Orange flash 435484 B, RAM 117100 B, every board within its regions. `hotpath` accepted with "navigator triplet, logs bit-identical": the step reaches about 1.9 % more instructions on every board (GEPRC 47763 to 48692, Cube 48046 to 48974), from the set points built at the mode and item changes (`Setpoint::at_local`, `item_setpoint`), not from the per-step path.

## 7a. Testing in simulation (the owner's condition)

No stage merges on the host tests alone. Each stage that changes what the
vehicle flies adds scenarios before its code change and keeps them:

- **Bit-identical where nothing should change.** NV1 and NV2 record the
  logs of every existing scenario and of the new mission scenarios first;
  the stage merges only when they are byte-equal (`replay` tolerance
  zero).
- **Every navigator path flown.** For each kind of the triplet and each
  owned behaviour (mission with each item type, Return from each phase,
  Land at a point, hold/loiter, mission take-off, geofence reaction) at
  least one scenario, on the own plant and in the `jsbsim` gate.
- **Faults, not only the good path.** Each behaviour is also flown with:
  GNSS loss and return during it, a wrong heading (ADR-0037 bounds), wind
  and gusts, RC loss, low battery, a geofence breach during a mission and
  during Return, a mission upload while flying, a mission with an
  unreachable or invalid item, a mode change in the middle of every
  phase.
- **Seeds and limits.** Every scenario of a stage runs over several seeds
  of noise and wind; the expectations are numeric (track error, arrival
  radius, landing distance from the target, time to complete), written in
  the scenario file, and a stage that loosens one says why in its PR.
- **Each class.** The multirotor scenarios from NV1; the plane's on the
  FW4 plant and in JSBSim from NV6; the same scenario file format.
- **Board check.** A stage that changes the step is benched on a board
  for its step time and load (DL303) before the merge; the flights come
  after the simulation is green.

## 7b. Documented and changeable later (the owner's condition)

Every choice of section 10 and every number of the navigator can be
changed later without a redesign:

- **Numbers are parameters**, not constants in code: acceptance and
  loiter radii, Return height, the descent and loiter steps, speeds,
  the progress check's limits (one `group!` per module, ADR-0043; the
  defaults written with their reason).
- **Class differences are the `NavProfile` table** (section 4): a class
  changes its behaviour by its table entry, not by code in the
  navigator.
- **Choices are selectable where PX4 makes them selectable**: the Return
  type is a parameter with today's direct return as its first value
  (more values added by NV7 and later), the take-off behaviour outside a
  mission likewise; a later change is a new value, not a rewrite.
- **The documentation travels with the code.** A new book page
  `subsystems/navigation.md` (from NV1) says what the navigator owns,
  draws the flow, lists every parameter and profile field with its
  effect, and has a "how to change it" part: a new item type, a new
  Return type, a new class profile, a slower rate. Each stage updates it
  in the same PR, and each decision gets its decision-log row with the
  reason, so a later change knows what it is changing.

## 8. Comparison with PX4

PX4's `src/modules/navigator/` was read for its structure only (headers,
the mode list, the triplet message; logged in `docs/clean-room-policy.md`).

| Topic | PX4 | Oxipilot (this ADR) |
|---|---|---|
| Where it runs | its own module and task, woken by position updates, at its own rate; talks over uORB | inside `Autopilot::step`, every step, a plain function of the step's inputs (ADR-0002, ADR-0006 replay) |
| Output | `position_setpoint_triplet`: previous, current, next | the same three |
| Set point kinds | position, velocity, loiter, takeoff, land, idle | the same but velocity |
| Global position | `float64` lat/lon in degrees, `float32` altitude | `i32` `_1e7` and `alt_amsl_mm`, plus the local NED point (no `f64`, ADR rule 5) |
| Loiter shape | radius, direction, orbit or figure eight, minor radius and orientation | radius with its sign for the direction; the figure eight is not taken |
| Modes inside it | Mission, Loiter, Takeoff, Land, precision land, Return (four types), VTOL take-off, course | Mission, Return (direct to home), Land, loiter/hold, take-off item |
| Return | `RTL_TYPE`: home or safe point direct, by the mission's landing, along the mission forward or back; a state machine climb, move, loiter down, hold, land | direct home: climb, cruise, loiter, descend (today's), plus the progress check (Betaflight's, ADR-0035); mission landing at NV7; safe points open |
| Who decides the mode | the commander's state machine and failsafe; the navigator follows `nav_state` | commands, RC and the failsafe; the navigator follows the mode and reports |
| Geofence | the navigator holds the geofence and publishes its result; the commander's failsafe chooses the action | `core-compliance` detects, `failsafe.rs` chooses (ADR-0035), the navigator flies it |
| Mission storage and checks | dataman storage, a feasibility checker in the navigator | a fixed array in `core-mission`, validated on upload; OxiDeck's terrain check |
| Class knowledge | branches on rotary or fixed wing inside its mission blocks | a `NavProfile` from the class; no branch on the class |
| Consumers | multicopter auto flight task, fixed-wing position control, rover position control | multirotor now, plane and rover later, the same triplet |

## 9. Consequences

- One Return, one mission executor, one home for every class; a plane or
  a rover adds a profile and a consumer of the triplet, not a navigator.
- The multirotor's behaviour does not change through NV4; NV5 is the
  first behaviour change and needs the owner's answer.
- The triplet becomes a contract (with the log and the ground station
  from NV3): a field added later is a log schema change.
- Two places now hold the step's position target during the transition
  (the triplet for automatic modes, `pos_sp_ne`/`alt_sp` for
  PositionHold); PositionHold's own target stays the class's.
- The navigator runs at the loop rate; its cost on the F405 is measured
  in NV2 (`hotpath`).

## 10. Open questions for the owner: answered

The owner, 2026-12-04, after the comparison with PX4 (section 8):
"kabul ediyorum ama bunlar simde sıkı şekilde test edilmeli" and
"iyi dökümante edilip daha sonra değiştirilebilmeli". Every
recommendation below is the decision; sections 7a and 7b are the
conditions.

1. **A Hold mode?** PX4 has Hold (`AUTO_LOITER`) as a mode of its own;
   we have PositionHold, a pilot mode. A plane cannot "hold" a point
   with the sticks centred. *Recommendation:* no new mode code now (the
   mode codes are a contract with OxiDeck); at NV6 a plane's PositionHold
   is the navigator's loiter around the point where it was selected. A
   `Hold` mode is added later only if a mission pause needs one.
2. **Should the multirotor follow the line between waypoints and turn
   early toward the next one (NV5)?** PX4 does; today we fly straight to
   each point and stop at it. *Recommendation:* yes, as its own stage
   after NV4, with the scenarios' expectations updated and a flight on
   the GEPRC; until then the multirotor reads `current` only.
3. **Which Return types?** *Recommendation:* direct to home now (today's);
   the landing by the mission's landing sequence with the plane (NV7),
   since a plane needs a planned approach; safe (rally) points later,
   when a user asks.
4. **How does a plane's Return end?** *Recommendation:* PX4's default: it
   circles over home at the return height until the pilot takes over or
   the battery failsafe acts; an automatic landing only by a landing
   sequence in the mission (NV7).
5. **The navigator's rate.** *Recommendation:* every step now (it keeps
   the move bit-identical and today's code already runs there); a slower
   rate only if NV2's measurement shows the F405 needs it.
6. **The take-off command (`NAV_TAKEOFF`) outside a mission.** Today it
   climbs in AltHold with no horizontal position, which also works
   without GNSS. *Recommendation:* keep it so for the multirotor; the
   navigator's take-off serves the mission item and the plane.

## 11. Alternatives and why they were rejected

- **Navigation per class** (each class its own Return and mission
  executor): three copies of the same decisions that drift apart; the
  plane's would be written from nothing.
- **A navigator crate now** (`core-navigator`): it needs the mode, the
  estimator's state, home and the fence result from `Autopilot`; until
  the interface of section 3 has settled, a module is cheaper to change.
  Moving the module into a crate later is a move.
- **A navigator task or its own rate, as PX4's** (an async task over
  OxiBus): the loop is not async (ADR-0002) and replay needs the step to
  be a function of its inputs (ADR-0006).
- **Velocity or trajectory set points as the output** (PX4's multicopter
  flight tasks): a plane cannot be given a velocity to follow, and each
  class builds its own trajectory from points anyway.
- **Only local NED points**: a long plane leg, the telemetry and a new
  origin need the global point; **only global points** need `f64` or a
  conversion in every class every step.
- **The navigator changes the mode itself**: ADR-0035's rule that a
  forced fence action is not overridden would then live in two places.
- **Moving and changing at once**: a change hidden in a move cannot be
  found by comparing logs; NV1 and NV2 are moves, NV5 is the change.
