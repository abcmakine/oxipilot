<!-- SPDX-License-Identifier: BSD-3-Clause -->
# Navigation

Module: `crates/core-autopilot/src/navigator/` (ADR-0056). The navigator
decides **where the vehicle should be** in the automatic modes; the
vehicle class (the multirotor, and the plane since ADR-0060 PN1) decides
how to get there. It is one
for every vehicle class, as PX4's navigator is.

Stage reached: **NV2, the triplet**. NV1 moved today's navigation code
behind the navigator; NV2 gave it its output, the set-point triplet
(previous, current, next) of ADR-0056 section 3, and the class's
navigation profile. Both stages changed no behaviour: every scenario log
is byte-equal before and after each. ADR-0057 NP4 added the Hold and
Takeoff modes and the guided commands (`DO_REPOSITION`,
`DO_CHANGE_ALTITUDE`): their points are the navigator's, set as the
triplet's `current` like every other (`hold_at`, `takeoff_point`,
`guided_point`). ADR-0060 PN1 (ADR-0056 NV6) gave the plane its profile:
the navigator's answers for a class that cannot stop (below) changed no
multirotor behaviour. PN2 and PN3 fly the triplet's Takeoff and Land
set points for a plane (its take-off and landing, in the class's own
code, [the plane](plane.md)); the navigator gained nothing for them but
the plane's take-off height (`MIS_TAKEOFF_ALT`).

## The triplet

`core_types::nav` (`crates/core-types/src/nav.rs`): `SetpointTriplet`
holds `previous` (the leg's start: the target before), `current` (the
target now) and `next` (the target after, when known). Each `Setpoint`
has a kind (`Position`, `Loiter`, `Takeoff`, `Land`, `Idle`), a validity
(`valid` false: no target), the point in both frames (local NED
`pos_ned_m`, and global `lat_1e7`, `lon_1e7`, `alt_amsl_mm`, converted
once when the point is set with the estimator's origin; zeros without
one), and its acceptance and loiter radii from the item or the profile.

| Where the navigator sets it | `current` | `next` |
|---|---|---|
| a take-off item | `Takeoff`, here at the item's height above home | the item after |
| a waypoint | `Position` at the item's point, its global point the item's own; invalid without an origin (`ItemStart::NoTarget`, the failsafe) | the item after |
| Land | `Land` where the vehicle is, at its height | none |
| a Land item | `Land` where the vehicle is, at the height of the target before it (the class descends; it does not fly to that height) | the item after, if any |
| an item out of range | invalid (the class keeps its own target) | none |
| the end of the mission | the last point becomes a `Loiter` | none |
| Return's start | `Position`: climb in place to the return height | home at that height |
| Return's cruise | `Position`: home at the return height | `Loiter` over home |
| over home | `Loiter` over home | `Land` at home |
| Return's descent | `Land` at home | none |
| the failsafe's hold | `Loiter` where the vehicle is | none |

An estimator reset moves a "here" point's local position with the
estimate (the same rule as the class's own target: Land's and the
failsafe's point and height, Return's climb point) and never its global
point. A waypoint and home are places and do not move.

**How the multirotor reads it** (`multirotor/navigation.rs`). Its
position controller tracks its own target, `pos_sp_ne` and `alt_sp`;
PositionHold and the pilot modes write it directly. In Mission, Return,
Land and the failsafe's hold and landing it takes `current` into that
target when the navigator sets a new point (`follow_current`; at the end
of Return's climb only the horizontal point, `follow_current_xy`), as
PX4's flight task takes the triplet when it changes. Its own adjustments
in between (a stick nudge, the brake to a stop point, a suspected
touchdown) stand until the next point; a change of kind at the same
point (Return's wait and descent over home) does not move it. An invalid
`current` leaves the target as it is. `previous` and `next` are not read
until NV5 (line following and early turns). The mission's arrival
(`item_done`) is still measured against the target the class holds,
which is `current` unless the class moved it.

## The class's profile

`NavProfile` (`core_types::nav`) is what differs between classes; the
navigator reads it and never branches on the class. The multirotor's is
`NAV_PROFILE` in `multirotor/navigation.rs`; the plane's is built from
its parameters each step (`plane/nav.rs`, `profile`):

| Field | Multirotor | Plane | Effect |
|---|---|---|---|
| `can_hold_point` | yes | no | it can stop in place; a plane's Return climbs on a circle (done within `alt_accept_m` of the height), a held waypoint is a circle, a waypoint flown past is reached |
| `lands_in_place` | yes | no | it lands vertically where it is; a class that cannot returns on a critical battery (ADR-0060 Q4) |
| `accept_radius_m` | 1 m (`core-mission`'s `DEFAULT_ACCEPT_RADIUS_M`) | `NAV_ACC_RAD`, or the guidance's switch distance if larger | a waypoint without its own radius is reached within it |
| `alt_accept_m` | 1 m | `NAV_FW_ALT_RAD` | a waypoint's height is reached within it |
| `loiter_radius_min_m` | 0 | `NAV_LOITER_RAD` | a Loiter holds the point, or circles it (negative: counter-clockwise); a circle is reached on its radius |
| `return_end` | `Land` | `Loiter` | Return descends over home and lands, or circles over home (a plane's circle descends to `RTL_DESCEND_ALT`, `plane/nav.rs`) |
| `return_arrive_radius_m`, `return_arrive_speed_mps` | 1 m, 0.5 m/s (`RTL_ARRIVE_RADIUS_M`, `RTL_ARRIVE_SPEED_MPS`) | `NAV_ACC_RAD` + the circle's radius, any speed | Return has arrived over home |

## What it owns

| Topic | File | What |
|---|---|---|
| The state | `mod.rs` | `Navigator`, a field of `Autopilot` (`nav`): the class's profile, the triplet, home, the mission's progress (item index, when a waypoint was reached, finished), Return's phase, its start, its altitude and its progress check; the fence ceiling cap on the target height; a reset's shift of the target |
| Home | `home.rs` | recorded at arming when the position is valid, else at the first valid position (on the ground with its altitude; in the air horizontally only, the vertical reference stays the arming point). While disarmed its altitude follows the estimate (`Autopilot::step`) |
| Mission execution | `mission.rs` | the current item, its targets, when it is done (take-off at its height; waypoint inside its radius and within 1 m of its height, then held `hold_s`), the next item, the end |
| Take-off item | `takeoff.rs` | climb in place to its height above home; done 0.5 m under it |
| Return | `rtl.rs` | the phases Climb (in place to `RTL_RETURN_ALT` above home, or higher if it already is, never above the fence ceiling), Return (to home), Loiter (`RTL_LOITER_T` over home), Descend; the progress check's measurement and count (D7c) |
| Land | `land.rs` | Land's point: where the vehicle is |
| Tests | `tests.rs` | the triplet: an item out of range, no origin, a reset, a waypoint and the item after it, the leg's start, Return's points, the end of the mission |
| Hold | `loiter.rs` | the failsafe's point: where the vehicle is, held and then descended at; Hold's point (`hold_at`: where Hold was selected or a reposition sent it, its speed and heading in the set point, `previous` where the vehicle was); a finished Takeoff's point becomes a Loiter (`takeoff_to_hold`) |
| Guided targets | `reposition.rs` | a `DO_REPOSITION` or `DO_CHANGE_ALTITUDE` as a local point: a global point through the estimator's origin, a height above home or above mean sea level (on the origin's scale), what is not given kept (`GuidedTarget`, `guided_point`, `height_above_home`) |

What it does **not** own:

- **The mode.** Commands (`commands.rs`), the RC switch (`rc.rs`), the
  failsafe and the fence (`failsafe.rs`, `supervise.rs`) choose it. The
  navigator reports and the `Autopilot` acts: an item that asks for Return
  (`ItemStart::Return`) enters Return's mode, a waypoint without a local
  target (`ItemStart::NoTarget`) the failsafe; the end of the mission is
  the `MissionFinished` event; a stalled Return (`return_stalled`) is
  `ReturnStalled` and then Land, or the fence's forced landing while the
  fence forces Return.
- **The stored mission and its checks**: `core-mission`, and the root
  `mission.rs` (upload, download, the checks before a start).
- **The controllers.** Entering Return, Land or the failsafe also resets
  the multirotor's velocity controller, its stick acceleration and its
  touchdown timers; that half stays in `failsafe.rs`, called in the same
  step after the navigator's half (the two touch different fields).
- **Pilot modes.** Stabilize, AltHold and PositionHold are the class's.

## The flow, each step

1. `supervise` records home at the first valid position
   (`home_at_first_position`) and runs Return's progress check: when it
   is due (`return_check_due`, once a second in the climb and the
   cruise), the navigator measures (`return_progress`: the height
   climbing, the distance to home cruising) and counts
   (`return_stalled`).
2. A command or a failsafe that enters Mission, Return, Land, Hold,
   Takeoff or the failsafe calls the navigator for the targets:
   `start_item` and `item_targets`, `begin_return`, `land_here`,
   `hold_here`, `hold_at`, `takeoff_point`; each sets the triplet and the
   class takes `current` (`follow_current`). A reposition checks its point
   against the fence's radius and ceiling first (`guided.rs`).
   Hold carries the reposition's ground speed in `current.cruise_mps`;
   the multirotor's position hold flies no faster (at most its 3 m/s).
   A mission waypoint carries the mission's speed in `current.cruise_mps`
   (NaN until a `DO_CHANGE_SPEED`): see "Mission speed" below.
3. The class's step in Mission calls `advance_mission`: the navigator
   says whether the current item is done (`item_done`) and which comes
   next (`next_item`); in Return `advance_return` moves through the
   phases, sets home as `current` at the end of the climb (the class
   takes its horizontal point) and then a Loiter and a Land over home;
   in Takeoff `advance_takeoff` turns the mode to Hold at the height.
4. An estimator reset moves "here" targets with the estimate
   (`follow_estimator_reset`, in `failsafe.rs`: the class's target and
   the navigator's `current`, `follow_reset`); home and waypoints stay.

## Parameters and numbers

| Name | Where | Effect |
|---|---|---|
| `RTL_RETURN_ALT` | `core-mission` `params.rs` | Return's height above home, m (it does not descend to it if higher) |
| `RTL_LOITER_T` | `core-mission` `params.rs` | the wait over home before the descent, s |
| `RTL_ARRIVE_RADIUS_M`, `RTL_ARRIVE_SPEED_MPS` | `lib.rs` constants, read through the profile | Return has arrived within 1 m of home under 0.5 m/s |
| `RTL_CHECK_PERIOD`, `RTL_CLIMB_MIN_M`, `RTL_CLIMB_STALL_S`, `RTL_PROGRESS_MIN_M`, `RTL_PROGRESS_STALL_S` | `lib.rs` constants | the progress check: once a second; 0.2 m of climb or 0.6 m of approach counts as progress; 10 bad climb seconds or 20 bad cruise seconds (net of good ones) end Return |
| `TAKEOFF_DONE_BELOW_M` | `navigator/takeoff.rs` | a take-off item, and the Takeoff mode, is done 0.5 m under its height (half-way up from home for a take-off lower than 1 m) |
| `TKO_ALT_MAX` | `core-mission` `params.rs` | the Takeoff mode's height above home (PX4's `MIS_TAKEOFF_ALT`), as for `NAV_TAKEOFF` without a height |
| a waypoint's `accept_radius_m` | the item (0: the profile's) | its arrival radius; its height within the profile's `alt_accept_m` |
| `MIS_VEL_CRUISE` | `core-control` `params.rs` (`PositionHold` group) | the mission's horizontal cruise speed, m/s (default 5, PX4's `MPC_XY_CRUISE`) |

## Mission speed

A mission flies its legs at `MIS_VEL_CRUISE` (5 m/s, as PX4's
`MPC_XY_CRUISE`) until a `DO_CHANGE_SPEED` changes it. That is a mission
item (`MissionItem::ChangeSpeed`, done at once: the vehicle keeps going
where it was going) or a command (`Command::ChangeSpeed`, taken in
Mission and Hold, refused in other modes). The navigator keeps the speed
(`mis_speed_mps`, NaN: the parameter) for every later waypoint, puts it
in `current.cruise_mps` (the point being flown to takes a command's new
speed at once), and forgets it when a mission is started again. A speed
that is not positive (MAVLink's -1) changes nothing; the speed type is a
ground speed (an airspeed is taken as one, as PX4's multirotor does; a
climb or descent speed is refused as unsupported), and the throttle is
not read.

The multirotor flies it in `multirotor/flight.rs`
(`mission_speed_limit`): the position loop's speed is capped at the
cruise speed, under `POS_VEL_MAX`, reached at `POS_ACC_HOR` from the
speed flown and shed at `POS_ACC_HOR` along the braking curve
(`sqrt(2 a d)`), so it stops on each waypoint. A fast mission on short
legs does not reach its cruise speed, and its waypoints are still
reached. Hold (a reposition) and Return keep the 3 m/s hold limit; a
`DO_CHANGE_SPEED` in Hold slows it, never past 3 m/s.

ADR-0056 section 7b makes the constants parameters, one `group!` per
navigator module, in the stage that first needs to change one.

## How to change it

- **A new mission item type**: a variant of `MissionItem`
  (`core-types`), its check in `core-mission`, its targets in
  `Navigator::item_setpoint` (its kind, point and radii) and its end in `Navigator::item_done`
  (`navigator/mission.rs`); if it needs the `Autopilot` to act (a mode
  change, an event), a new `ItemStart` value handled in
  `Autopilot::begin_item`. A scenario under `scenarios/mission/` flies
  it (the `mission` event), and its own fault scenarios (ADR-0056 7a).
- **A new Return type**: a value of a Return-type parameter (ADR-0056
  7b; today's direct return is the first), its phases in
  `navigator/rtl.rs`; the progress check measures per phase in
  `return_progress`.
- **A new class profile**: a `NavProfile` in the class's folder (a
  const as `multirotor/navigation.rs`, or built from parameters each
  step as `plane/nav.rs`), given to `Navigator::new` or set as
  `nav.profile` for that class; a number the navigator needs that differs between classes is a
  new profile field, never a branch on the class. The class decides how
  it reads the triplet (ADR-0056 section 5).
- **A slower rate**: the navigator runs in the step today; moving it to a
  slower rate is a change of where `advance_mission`, `advance_return`
  and `supervise_return` are called, with the scenario logs as the check.
- **Any change** keeps the proof of ADR-0056 section 6: the logs of every
  scenario (`sim-runner --scenario <file> --log <out> --log-out-every 1`)
  byte-equal before and after when nothing should change; a change that
  should change behaviour states which scenarios change and why.
