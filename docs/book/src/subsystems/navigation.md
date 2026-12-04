<!-- SPDX-License-Identifier: BSD-3-Clause -->
# Navigation

Module: `crates/core-autopilot/src/navigator/` (ADR-0056). The navigator
decides **where the vehicle should be** in the automatic modes; the
vehicle class (today the multirotor) decides how to get there. It is one
for every vehicle class, as PX4's navigator is.

Stage reached: **NV1, a move**. Today's navigation code was moved behind
the navigator without a behaviour change (every scenario log byte-equal
before and after). The class still reads its own position set point,
`pos_sp_ne` and `alt_sp`, which the navigator now writes; the set-point
triplet (previous, current, next) of ADR-0056 section 3 replaces them in
NV2.

## What it owns

| Topic | File | What |
|---|---|---|
| The state | `mod.rs` | `Navigator`, a field of `Autopilot` (`nav`): home, the mission's progress (item index, when a waypoint was reached, finished), Return's phase, its start, its altitude and its progress check; the fence ceiling cap on a target height |
| Home | `home.rs` | recorded at arming when the position is valid, else at the first valid position (on the ground with its altitude; in the air horizontally only, the vertical reference stays the arming point). While disarmed its altitude follows the estimate (`Autopilot::step`) |
| Mission execution | `mission.rs` | the current item, its targets, when it is done (take-off at its height; waypoint inside its radius and within 1 m of its height, then held `hold_s`), the next item, the end |
| Take-off item | `takeoff.rs` | climb in place to its height above home; done 0.5 m under it |
| Return | `rtl.rs` | the phases Climb (in place to `RTL_RETURN_ALT` above home, or higher if it already is, never above the fence ceiling), Return (to home), Loiter (`RTL_LOITER_T` over home), Descend; the progress check's measurement and count (D7c) |
| Land | `land.rs` | Land's point: where the vehicle is |
| Hold | `loiter.rs` | the failsafe's point: where the vehicle is, held and then descended at |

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
2. A command or a failsafe that enters Mission, Return, Land or the
   failsafe calls the navigator for the targets: `start_item` and
   `item_targets`, `begin_return`, `land_here`, `hold_here`.
3. The class's step in Mission calls `advance_mission`: the navigator
   says whether the current item is done (`item_done`) and which comes
   next (`next_item`); in Return `advance_return` moves through the
   phases and sets home as the target at the end of the climb.
4. An estimator reset moves "here" targets with the estimate
   (`follow_estimator_reset`, in `failsafe.rs`); home and waypoints stay.

## Parameters and numbers

| Name | Where | Effect |
|---|---|---|
| `RTL_RETURN_ALT` | `core-mission` `params.rs` | Return's height above home, m (it does not descend to it if higher) |
| `RTL_LOITER_T` | `core-mission` `params.rs` | the wait over home before the descent, s |
| `RTL_ARRIVE_RADIUS_M`, `RTL_ARRIVE_SPEED_MPS` | `lib.rs` constants | Return has arrived within 1 m of home under 0.5 m/s |
| `RTL_CHECK_PERIOD`, `RTL_CLIMB_MIN_M`, `RTL_CLIMB_STALL_S`, `RTL_PROGRESS_MIN_M`, `RTL_PROGRESS_STALL_S` | `lib.rs` constants | the progress check: once a second; 0.2 m of climb or 0.6 m of approach counts as progress; 10 bad climb seconds or 20 bad cruise seconds (net of good ones) end Return |
| `TAKEOFF_DONE_BELOW_M` | `navigator/takeoff.rs` | a take-off item is done 0.5 m under its height |
| a waypoint's `accept_radius_m` | the item (0: `core-mission`'s default) | its arrival radius; its height within 1 m |

ADR-0056 section 7b makes the constants parameters, one `group!` per
navigator module, in the stage that first needs to change one.

## How to change it

- **A new mission item type**: a variant of `MissionItem`
  (`core-types`), its check in `core-mission`, its targets in
  `Navigator::item_targets` and its end in `Navigator::item_done`
  (`navigator/mission.rs`); if it needs the `Autopilot` to act (a mode
  change, an event), a new `ItemStart` value handled in
  `Autopilot::begin_item`. A scenario under `scenarios/mission/` flies
  it (the `mission` event), and its own fault scenarios (ADR-0056 7a).
- **A new Return type**: a value of a Return-type parameter (ADR-0056
  7b; today's direct return is the first), its phases in
  `navigator/rtl.rs`; the progress check measures per phase in
  `return_progress`.
- **A new class profile**: NV2 adds `NavProfile`; until then the
  navigator has no class-specific number.
- **A slower rate**: the navigator runs in the step today; moving it to a
  slower rate is a change of where `advance_mission`, `advance_return`
  and `supervise_return` are called, with the scenario logs as the check.
- **Any change** keeps the proof of ADR-0056 section 6: the logs of every
  scenario (`sim-runner --scenario <file> --log <out> --log-out-every 1`)
  byte-equal before and after when nothing should change; a change that
  should change behaviour states which scenarios change and why.
