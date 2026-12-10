# Compliance: geofence, Remote ID, bench profile

Crate: `core-compliance`, which depends on `core-types` only, so it can be
analysed on its own for certification (plan §2, §6.4). Turkey's SHT-İHA
makes an actually-preventing geofence, Remote ID and traffic management
integration mandatory.

Evaluated every step after the estimator and before commands, so arming
sees the current decision. Configuration: `ComplianceConfig`, written in
the log header.

## Geofence

A cylinder (radius, ceiling, margin) around home (PX4's `GF_MAX_HOR_DIST`
and `GF_MAX_VER_DIST`), and the zones of the fence plan beside it:
polygons and circles, inclusion and exclusion ([below](#the-fence-plan-adr-0057-np6)). Near the boundary the
climb rate is limited in AltHold, PositionHold, Return and Mission
(`Compliance::limit_climb`) and the outward speed in PositionHold,
Return and Mission (`limit_velocity_ne`); AltHold, Stabilize and Manual
have no horizontal speed to limit, so they can fly through it. The
outward speed is capped at the speed from which the vehicle still stops
on a line half a margin inside the radius, braking at `POS_ACC_HOR`
(3 m/s², PX4 `MPC_ACC_HOR`) reached at `POS_JERK_MAX` (8 m/s³,
`MPC_JERK_MAX`): `max_speed_from_distance`, the rule PX4's collision
prevention applies to an obstacle in Position mode (`v² + v·4a²/j = 2ad`;
10 m/s needs 24.2 m). PX4's geofence itself does not slow the vehicle; it
acts on the breach. Beyond the stop line the vehicle is driven back in at
1 m/s per metre. Measured in SITL (`position_hold_stops_at_the_radius_with_full_stick`,
40 m radius, 5 m margin): from full stick at 9.86 m/s the farthest point is
37.43 m, the stop line 37.5 m (DL121); the linear limit used before
(1 m/s per metre left) let it through at 10 m/s (DL80). A
breach in the air forces the configured action (`FenceAction::Return`
when home and position are known, otherwise, and for
`FenceAction::Land`, the SafetyOverride descent, which brakes and lands
outside where the vehicle stopped, without the limiter pulling it back;
`FenceAction::Warn` only raises the event) and no mode change overrides
it while outside,
Manual and Return included (`supervise_fence`, ADR-0035). On the ground
a breach only raises `GeofenceBreach`. **An unknown position is
not a permission:** the verdict is `Unknown`, autonomous modes are not
entered. During the forced action the sticks may nudge the vehicle
sideways and inward, never further out (`limit_outward_ne`; in a forced
Return's cruise `sideways_only_ne`): see
[Modes](modes-and-failsafe.md#failsafe).

### Zones and what each needs

| Zone | Index | Needs | Without it |
|---|---|---|---|
| Radius | 0 (`ZONE_RADIUS`) | home and a horizontal position | not evaluated |
| Ceiling | 1 (`ZONE_CEILING`) | the vertical estimate only: the height above the arming point (the ground reference frozen at the arm) | not evaluated |
| Fence plan | 2 + the index of the shape's first item (`ZONE_PLAN_FIRST`) | the estimator's origin and a horizontal position | not evaluated; a plan without zones is never near |

`classify` gives the most severe zone; a zone that cannot be evaluated
makes the verdict `Unknown` unless another is outside. Before D7b the
ceiling needed home too, so a vehicle armed without a position had no
ceiling at all (review item F1).

### The breach is kept while it cannot be checked

`Compliance::evaluate` remembers, for each zone slot (radius, ceiling,
plan), the zone last found outside there (`held`); each is cleared only
when its own zone is evaluated inside again, so one breach ending does not
end another that cannot be checked (DL-new-heldzones: with one slot, a
plan breach, then a ceiling breach, then the plan distance lost back under
the ceiling declared the fence restored). While
a held zone cannot be evaluated (a GNSS dropout outside) the verdict stays
`Outside { zone }`: the action stays in force, a fix that comes back still
outside raises no second breach, and `restored` comes when that zone is
evaluated inside again (whatever the other zone says). PX4's fence check
returns without touching its last result while the position is invalid. Before
D7b the dropout cleared the memory: with the fix back outside the action
started again, and coming back inside during the dropout never restored
it (review item F4). The disarm clears the memory (`clear_breach`).
Tests: `a_breach_is_kept_while_the_position_is_unknown`,
`a_breach_ends_when_its_own_zone_is_inside_again`,
`the_disarm_forgets_a_held_breach`; scenario
`geofence_dropout_outside.toml`.

### The backup fence: escalation (D7c)

At a breach `evaluate` sets a backup `FENCE_BACKUP_M` (20 m) beyond where
the breached zone was found (the
radius and the ceiling alike); crossing it raises `StepResult::escalated`
once and sets the next backup 20 m further; the restore and the disarm
clear it, and a zone that cannot be evaluated does not cross it. The
autopilot turns the first escalation of a forced action into the forced
landing and the next into its level descent; never a motor cut
([Modes](modes-and-failsafe.md#failsafe), ADR-0035 amendment D7c). Tests:
`going_20_m_further_out_than_the_breach_escalates_and_again_20_m_on`,
`the_backup_fence_works_for_the_ceiling_and_a_dropout_does_not_cross_it`,
`a_restore_clears_the_backup_and_a_new_breach_sets_its_own`.

### The fence plan (ADR-0057 NP6)

The fence plan a ground station uploads (`MAV_MISSION_TYPE_FENCE`,
stored and served since NP1, [Missions](missions.md)) is measured every
step: `NAV_FENCE_POLYGON_VERTEX_INCLUSION` and `..._EXCLUSION` polygons,
`NAV_FENCE_CIRCLE_INCLUSION` and `..._EXCLUSION` circles
(`core_compliance::zones`). The rule is PX4's: inside at least one
inclusion zone when there is one, and outside every exclusion zone. Each
zone gives a signed distance to its boundary (a polygon's nearest edge,
the sign from a crossing count; a circle's from its centre); the plan's
is the best inclusion's against the worst exclusion's, and it is the
third zone slot of `evaluate`: breach, hold while it cannot be measured,
restore and backup fence work as for the radius. The zones are
horizontal; their ceiling is the cylinder's. The return point
(`NAV_FENCE_RETURN_POINT`) is stored, not used yet.

- **How the plan reaches the core** (as the mission, NP1): the owner
  lends the storage once (`Autopilot::lend_fence_storage`, one
  `FencePoint` per item: the item and its local position, 24 B; the
  F405's 64 items take 1.5 KB) and hands the plan in force as
  `Inputs::fence` whenever it changes and at boot, so the log has it and
  a replay flies the same fence. The board's link sets a flag when the
  shelf's fence changed (`Shelf::fence_version`); the control step takes
  the shelf's lock without waiting and reads it, or tries again at the
  next step. The SITL hands it over the same way. The local positions
  are worked out once per estimator origin (`FencePlan::place`), so a
  step measures in `f32` metres only, no `f64`.
- **Upload check.** A plan whose polygons are not whole (a vertex count
  that the items that follow do not match) is refused with
  `MAV_MISSION_INVALID` and the plan in force stays
  (`core_types::fence_plan_break`); the core checks again.
- **The prediction** (`GF_PREDICT`, default 1, PX4's): the plan is judged
  where the vehicle would stop, braking from its speed at `POS_ACC_HOR`
  with `POS_JERK_MAX` (`stop_distance_m`, the inverse of
  `max_speed_from_distance`), as well as where it is, so the action
  starts before the boundary. The backup fence counts from where the
  vehicle is. A breach of the plan ends only a margin back inside: the
  stop point comes back in as the vehicle brakes, and without the margin
  the action would flicker off. The cylinder is not predicted: its
  radius caps the outward speed in the position modes instead, and its
  scenarios are unchanged.
- **Pre-arm**: outside an inclusion or inside an exclusion zone the arm
  is refused with `OutsideFence` (`arm refused: outside the fence`),
  beyond the radius or the ceiling too (before NP6 those said
  `ComplianceDenied`).
- **Cost**: one pass over the stored items a step, every polygon edge
  measured for both points in one plain index loop, out of line
  (ADR-0026); bounded by the plan's capacity (64 items on the F405, 128
  on the H7).

Scenarios (`scenarios/fence/`): `polygon_inclusion_return.toml`,
`polygon_exclusion_land.toml`, `circles_return.toml`,
`predict_breach_return.toml` (turns back 20 m from home at a 30 m edge;
33 m out without the prediction), `prearm_outside_refused.toml`,
`backup_fence_escalates.toml`. Tests: `core_compliance::zones::tests`,
`a_plan_zone_breach_is_held_restored_and_backed_up_like_the_radius`,
`arming_inside_an_exclusion_zone_of_the_fence_plan_is_refused_with_its_reason`.

### Without a position

ADR-0035 amendment (the owner: a pilot with no computer must be able to
arm, fly and land; strict behaviour is a parameter):

`ARM_POS_REQ` has PX4 `COM_ARM_WO_GPS`'s values since 2026-11-24 (DL69;
a table saved before is converted on load, see
[Parameters](parameters.md#storage-format)):

- `ARM_POS_REQ` 1 (default): the vehicle arms without a horizontal
  position in Stabilize, AltHold or Manual; the arm raises
  `ArmedWithoutPosition` (`no position: horizontal fence and Return off`).
  The ceiling works. The firmware's OSD shows `no position` on its warning
  line while a GNSS receiver is fitted and there is no position.
- A position that arrives in the air sets home where the vehicle is then
  (`HomeSetInAir`, `home set in the air, not the take-off point`); the
  radius acts from there. The vertical reference stays the arming point,
  so the ceiling does not move up. On the ground the first position is
  home as before, without a message.
- `ARM_POS_REQ` 2: the same without the warning.
- `ARM_POS_REQ` 0: arming without a position is refused
  (`NoPosition`, `arm refused: no position (ARM_POS_REQ 0)`).

| Reference | Without a position at arming |
|---|---|
| PX4 | refused when `GF_ACTION` is Return ("Geofence Return action requires valid home"); otherwise allowed with a warning (`COM_ARM_WO_GPS` 1); in-air home only with `COM_HOME_IN_AIR` |
| Oxipilot | allowed with a warning, the ceiling works, home in the air; `ARM_POS_REQ` 0 refuses, 2 allows without the warning |

Scenarios: `ceiling_without_position.toml` (a full-throttle AltHold climb
stops at 17.6 m under a 20 m ceiling, no GNSS), `home_set_in_air.toml`
(home set 8.6 m from the take-off point, the 30 m fence breaches 40 m out
and Return lands 7.7 m from the take-off point), `strict_arm_needs_position.toml`.

The action and the cylinder are a boot configuration
(`ComplianceConfig`), not parameters yet: the firmware flies the
profile's 300 m / 120 m cylinder with Return (parameters: roadmap D12). Scenarios set their own
(`geofence = { ... }`, see [Testing](../contributing/testing.md)); the
D7 proof in SITL is `scenarios/position/geofence_*.toml`.

## Remote ID

When `remote_id_required` is set (the regulated profile, the firmware
default), arming waits for a healthy report from the Remote ID
transmitter (`Inputs::remote_id`); silence or an error report fails it.

## Traffic management (İHATTYS)

Modelled as a link state only; the protocol is not published yet. Its
adapter will live inside `core-compliance`.

## Profiles

| Profile | Geofence | Remote ID | Limits | Use |
|---|---|---|---|---|
| `ComplianceConfig::regulated()` | on | required | - | Firmware default, flight |
| `ComplianceConfig::without_remote_id()` | on | not required | - | Flight where the operator declared that none is needed (`RID_REQUIRED` false, ADR-0039) |
| `ComplianceConfig::sitl()` | on | not required | - | Simulation |
| `ComplianceConfig::bench()` | on | not required | motors scaled to <= 50 %, disarm after 60 s | Props-off desk tests, tethered first hops |

### Flying without Remote ID

A vehicle without a transmitter could not fly at all: the regulated
profile refuses to arm and the bench profile is built so that it cannot
fly. ADR-0039 makes the requirement a parameter:

- `RID_REQUIRED` (bool, default true; changed while disarmed, read at
  boot, stored in flash). False: arming does not look at Remote ID.
- Nothing else changes: geofence, arming checks and failsafes as in the
  regulated profile, no motor cap, no time limit, and the hold on USB
  power or charging stays.
- `BENCH_PROFILE` decides when both are set.
- The log header records it (`remote_id_required`) and the firmware
  sends the WARNING `REMOTE ID NOT REQUIRED (RID_REQUIRED 0)` every other
  second.
- The default is strict, unlike PX4 (`COM_ARM_ODID` 0): turning it off is the operator's declaration that
  the flight needs no Remote ID.

Host-tested and on the Crazyflie 2.1 (2026-11-21, DL55): with both
parameters off the board boots, reports the warning above and no bench
profile. Not flown.

### Bench profile

Without a Remote ID transmitter the board can never arm on the desk.
The bench profile makes that possible **without** creating a way around
Remote ID in flight:

- Chosen with the parameter `BENCH_PROFILE` (disarmed only, takes effect
  at the next boot, stored in flash).
- Recorded in the log header (`bench_profile`).
- The core squeezes every motor command between idle and full into idle
  .. `BENCH_MOTOR_MAX` (50 %): the highest output is 50 %, and the
  differences the controller asks for stay visible on the desk (cutting
  at the cap made every motor sit at the limit at mid throttle, so roll,
  pitch and yaw showed nothing; measured on the GEPRC F405 at the old
  30 %, 2026-11-16). The cap was 30 % until 2026-11-19; the owner raised
  it to 50 % because 30 % did not lift the Crazyflie, so a tethered first
  flight under the profile was not possible (ADR-0024 note of that day).
  `BENCH_MOTOR_MAX` in `core-autopilot` is the only place it is defined:
  the board's status line (`BENCH PROFILE: no Remote ID, motors 50%, 60
  s`) is written from it, and a test keeps the parameter's description in
  step. In SITL the 2 kg vehicle cannot take off with it. The core
  disarms after `BENCH_ARM_LIMIT` (60 s).
- A **thrust hop** under the profile (see
  [Modes](modes-and-failsafe.md#thrust-hop)) is allocated within the cap
  and handed to the squeeze through its exact inverse, so its ceiling is
  the output (at most the cap, clamped to it) and its roll and pitch
  authority is not squeezed; every other mode is squeezed as before.
- Two control rules change, because the propellers are off (2026-11-17,
  E17 notes): the hover thrust is not learned (the accelerometer's 1 g says
  nothing about the motors; the squeezed commands made the gain climb
  towards 5 and the roll difference shrink), and **landed does not cut the
  torque** in the stick modes, so roll, pitch and yaw move the motors at
  any throttle on the desk. Landing detection, the idle disarm and the
  other limits are unchanged. Off the bench both rules are as before.
- The firmware sends a WARNING STATUSTEXT every other second while on.
