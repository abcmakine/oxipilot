<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0060: Plane navigation: path guidance on the ground velocity, Hold, Mission and Return as circles and legs

**Status:** Proposed (2026-12-18). Written by a worker session from the
coordinator's brief; stage PN1 is built in the same PR, PN2 and PN3 in
the next one (section 8); PN4 and PN5 are planned here and not built.
Section 6's questions were decided on 2026-12-18. Builds on:
- ADR-0052: the plane class (Manual, Stabilize, AltHold, launch, the
  RC-loss circle); its section 10 points here.
- ADR-0056: the vehicle-independent navigator, its `NavProfile` and
  triplet; stage NV6 (the plane profile) is PN1 of this ADR; NV7 (the
  mission landing) is PN3.
- ADR-0057: parity with PX4's behaviour, measured in simulation.
- ADR-0043: parameters by group, the F405 store's budget.
- ADR-0026: the step's machine code (gate `hotpath`).

## 1. Context

After FW8 the plane flies Manual, Stabilize and AltHold, is thrown by hand
(launch detection) and, on RC loss, holds its wings level, circles at a
fixed bank and glides down. It has no use for a position: PositionHold
flew as Stabilize, and Return, Hold and Mission flew the failsafe circle.
The navigator of ADR-0056 already builds the triplet (previous, current,
next set point) for any class from a `NavProfile`; a class answers with
its own guidance. A multirotor flies to a point and stops there; a plane
cannot stop. It flies lines between points and circles around them, and
it turns by banking.

PX4's fixed-wing position control does this with NPFG (nonlinear path
following guidance, `lib/npfg`) feeding a roll set point to the attitude
controller, TECS for height and speed, and the navigator's fixed-wing
rules for when a waypoint is reached and what Return does (clean-room
log, 2026-12-18 rows: behaviour and defaults read, no code).

## 2. Decision

### 2.1 Lateral guidance: NPFG-lite on the ground velocity (`plane/guidance.rs`)

The guidance takes a path (a leg from one point to another, or a circle
around a point with a signed radius: positive clockwise, PX4's sign) and
the vehicle's horizontal position and ground velocity, and returns a roll
set point. It follows PX4's NPFG in shape:

- The **track error bound** is the ground speed times
  `NPFG_PERIOD · NPFG_DAMPING` (under 1 m/s, PX4's quadratic floor); it is
  how far off the path the vehicle still flies mostly along it.
- The **look-ahead angle** goes from 90° (straight at the path) far out
  to 0° (along it) on the path, as `π/2 · (e/bound − 1)²` inside the
  bound; the wanted bearing mixes the direction to the path and the
  path's tangent by that angle.
- The **lateral acceleration** is `4π·damping/period` times the cross
  product of the ground velocity and the wanted bearing (past 90° of
  bearing error, the full gain times the speed, turning the shorter way),
  plus a feed-forward of the path's curvature (`v²·κ` scaled near the
  centre), weighted towards the path.
- The **roll set point** is `atan(a/g)`, limited to `FW_R_LIM`; it goes
  to `plane/attitude.rs` as the stick's roll did.
- The **switch distance** (how early a leg's end counts as reached) is
  `0.32 · bound`, PX4's fraction, and enters the acceptance radius.
- Not taken from NPFG: the airspeed reference and its adaptation (no
  airspeed sensor, no wind estimate), the minimum ground speed, and the
  period's adaptation to the roll time constant.

**Wind.** Without a wind estimate (ADR-0056 D6) the guidance works on
the ground velocity from the estimator alone, as NPFG does at its core:
the track is held, the heading crabs into a crosswind by itself, and a
circle is flown at a bank that changes around it (steeper downwind).
What a wind estimate adds: the air-relative bearing NPFG commands when
the wind is close to the airspeed (it can then still make headway or
knows that it cannot), the minimum ground speed, and the loiter's bank
feed-forward on the air speed rather than the ground speed. A wind as
strong as a third of the airspeed is a scenario (section 5); a wind near
the airspeed is not flown well and is the case for the estimate.

### 2.2 Longitudinal: AltHold's energy loop with a height target

The height is the set point's altitude, given to the existing AltHold
controller (`plane/althold.rs`, ADR-0052 FW8) with the sticks at
centre: throttle around `FW_THR_TRIM`, pitch from the energy balance,
climb and sink limited by `FW_T_CLMB_MAX` and `FW_T_SINK_MAX`. No speed
control (no airspeed sensor): the trim throttle sets the speed, as in
AltHold. A mission's speed change is not flown by a plane.

### 2.3 Modes (`plane/nav.rs`, the profile)

The plane's `NavProfile` (set each plane step from its parameters):
cannot hold a point, does not land in place, acceptance radius
`max(NAV_ACC_RAD, switch distance)`, vertical acceptance `NAV_FW_ALT_RAD`,
circles of `NAV_LOITER_RAD`, Return ending in a circle over home, home
reached at `NAV_ACC_RAD + |NAV_LOITER_RAD|` whatever the speed.

- **PositionHold and Hold**: a circle of `NAV_LOITER_RAD` centred where
  the mode was selected, at the height of that moment (PX4's fixed-wing
  Hold; ADR-0056 Q1). The sticks do not move it in PN1.
- **Mission**: each waypoint is the end of a leg from the one before
  (the first from where the mission began); a waypoint is reached within
  the acceptance radius or when flown past (the leg's direction and the
  vector from its end to the vehicle point the same way, PX4's
  fixed-wing rule) and within the vertical acceptance. A waypoint with a
  hold time becomes a circle around it, reached on its radius, and the
  hold runs from then (PX4's `LOITER_TIME`; see section 6 Q2). At the
  end of a mission the plane circles the last waypoint.
- **Return**: the climb to `RTL_RETURN_ALT` is a circle around the point
  where Return began (PX4's loiter-to-altitude), done within
  `NAV_FW_ALT_RAD` under the return height; then a leg home at that
  height, and a circle over home, down to `RTL_DESCEND_ALT` when the
  return height is higher (PN3, Q3), until the pilot takes over
  (ADR-0056 Q4: no automatic landing).
- **Takeoff** (PN2, section 8): the motor waits for the throw, the
  climb-out holds the heading at the throw to the take-off height, then
  Takeoff circles the point reached in Hold; a mission goes on to its
  next item.
- **Land** (PN3, section 8): a mission's Land item lands straight ahead
  on the course flown, Land mode on a descending circle where it began;
  both flare and disarm once landed. Every navigating mode without a
  position flies ADR-0052's failsafe circle (Land and a critical battery
  glide down circling with the motor stopped).
- **RC loss** with a position: the shared failsafe's hold (`FS_HOLD_T`)
  circles where the link was lost, then Return (PX4's fixed-wing RC-loss
  action). Without a position, ADR-0052's circle is unchanged.
- **Battery** with a position (PN3, Q4): the critical level returns,
  whatever `BAT_CRIT_ACT` asks beyond warning (a plane cannot land in
  place); the emergency level lands (Land, with the motor). Without a
  position the forced landing is ADR-0052's gliding circle.

### 2.4 The shared navigator

The class difference stays in the profile; the navigator gains no class
branch. What it reads from the profile (`navigator/rtl.rs`,
`navigator/mission.rs`): the climb's kind (a point for a class that holds
one, a circle otherwise) and its vertical acceptance; whether the circle
over home ends in a descent (`return_end`); a waypoint with a hold as a
circle; a circle's radius in the reached test; the flown-past rule only
for a class that cannot hold a point. The multirotor's profile gives the
same set points and decisions as before.

### 2.5 Parameters (PX4 names, plane group "Plane navigation")

| Name | Default | Range | PX4 default |
|---|---|---|---|
| `NAV_ACC_RAD` | 10 m | 0.05..200 | 10 |
| `NAV_LOITER_RAD` | 80 m (negative: counter-clockwise) | −1000..1000 | 80 |
| `NAV_FW_ALT_RAD` | 10 m | 0.05..200 | 10 |
| `NPFG_PERIOD` | 10 s | 1..100 | 10 |
| `NPFG_DAMPING` | 0.7 | 0.1..1 | 0.7 |

Five new parameters, all in the plane build: the plane-and-NN build holds
216 of the F405 store's 243 (`Params::COUNT = 140 + plane 44 + nn 32`).
`FW_R_LIM` (45°, PX4 50°), `RTL_RETURN_ALT`, `FS_HOLD_T` and the AltHold
parameters are reused. Not added: `RTL_LOITER_RAD` (Return's circle is
`NAV_LOITER_RAD`), `RTL_DESCEND_ALT` (no descent over home in PN1, Q3;
added in PN3), `NAV_FW_ALTL_RAD` (no landing yet; PN3 does without it).

### 2.6 Size

The plane's navigation state in `Autopilot` is two fields (8 B): whether
PositionHold has placed its circle and the guidance's last switch
distance. The guidance itself keeps no state. The plane F405 image was
measured with a probe board file (the GEPRC F405 board file with
`classes = ["plane"]`, outside the repository) before and after PN1
(section 7): the stack's headroom over the 32768 B minimum goes from 604 B
to 468 B. No board file in `boards/` has the plane class yet, so the
`size` gate does not see this image.

## 3. Stages

| Stage | What | Gates | Done when |
|---|---|---|---|
| **PN1** | Guidance, the plane profile, Hold/PositionHold, Mission (legs, held waypoints as circles), Return to a circle over home, RC loss with position to Return (this PR; ADR-0056 NV6) | `core`, `quick`, `scenarios`, `size`, `hotpath`, `jsbsim` | SITL on the FW4 plant: circle radius, leg cross-track, Return home and circling, RC loss to Return, a crosswind mission, as numeric scenario bounds |
| **PN2** | Takeoff: hand or catapult launch with `plane/launch.rs`, climb at a fixed heading and pitch (FW_TKO_PITCH_MIN) to a clearance height, then a circle; a mission's take-off item; Takeoff mode | `core`, `scenarios` | SITL: a thrown plane climbs out straight and circles at its height |
| **PN3** | Land: approach leg, glide slope, flare (FW_LND_FLALT, FW_LND_ANG), landed detection for a plane, disarm; the mission landing with DO_LAND_START (ADR-0056 NV7); Return can end in it (RTL_TYPE) | `core`, `scenarios`, `jsbsim` | SITL: lands within a bound of the point at a sink rate a trainer survives |
| **PN4** | Geofence for a plane: a breach returns or circles inside the fence, never "hold here"; the fence's predicted breach uses the turn radius | `core`, `scenarios` | SITL: a fence breach turns back without crossing the margin |
| **PN5** | Wind estimate (airspeed-less, from GNSS and heading) and NPFG's air-relative parts; stick nudging of the circle in PositionHold (PX4's fixed-wing Position mode course hold if the owner asks for it) | `core`, `scenarios` | SITL: a wind at 70 % of the airspeed flown without losing the track |

PN2, PN3 and PN4 are independent of each other; PN5 refines PN1. Each
stage runs on the bench (step time and load, DL303) before it merges.

## 4. Not chosen

- **An L1 controller** (PX4's older one, ArduPilot's today): NPFG is
  PX4's current choice, handles circles and legs with one law and bounds
  its behaviour by a track error bound; L1's period and damping map onto
  the same two parameters.
- **TECS with a speed loop**: needs an airspeed sensor or a wind
  estimate; AltHold's energy loop is already flown and tested.
- **A plane navigation of its own** beside the shared navigator: two
  mission and Return logics would diverge; the profile carries the
  difference (ADR-0056).
- **PX4's fixed-wing Position mode** (course hold and height from the
  sticks) for PositionHold: ADR-0056 Q1 chose the circle; PN5 can add
  the course hold if asked.

## 5. Consequences

- A plane with GNSS flies Hold, Mission and Return; RC loss with a
  position brings it home and circles it there. Without a position
  nothing changes from ADR-0052.
- The plane scenarios (`scenarios/plane/nav_*.toml`) bound the circle's
  radius (±8 m at 80 m), the legs' cross-track (3 m in still air and in a
  5 m/s crosswind on the legs it has settled on), the heights and the
  bank. The sim runner's assertions gained a distance from a given point
  and a cross-track distance from a given leg.
- ADR-0052's RC-loss scenarios become `nav_rc_loss_return_*`; the
  RC-back scenario's hold now turns onto the circle.
- The multirotor's set points and decisions are unchanged; the shared
  navigator's code changes, so its machine code may move (gate
  `hotpath`).
- JSBSim's flying wing (gate `jsbsim`) now enters Return after its RC
  loss and is checked on Return's climbing circle (banked right within
  `FW_R_LIM`, in ReturnToLaunch) instead of ADR-0052's 15° circle; the
  Mission and Hold scenarios run on the FW4 plant only (the gate's
  external run takes no scenario file yet).

## 6. Questions (decided 2026-12-18)

Decided by the coordinator under the owner's standing order, on
2026-12-18, each as recommended:

- **Q1**: PositionHold stays a circle; PX4's course hold may come in PN5.
- **Q2**: a waypoint's hold time stays a circle until ADR-0056 NV4 adds
  loiter items.
- **Q3**: Return descends to `RTL_DESCEND_ALT` over home (PN3).
- **Q4**: the critical battery returns, the emergency level lands (glides
  without a position) (PN3).
- **Q5**: the shared Return progress check stays.

The questions as they were asked:

- **Q1 PositionHold**: a circle where it was selected (as built,
  ADR-0056 Q1) or PX4's fixed-wing Position mode (course hold, sticks
  steer)? Recommendation: keep the circle now, add the course hold in
  PN5 if wanted.
- **Q2 A waypoint's hold time**: PX4 ignores it on a plane (only
  `LOITER_TIME` circles); here it becomes a circle for that time, since
  the mission items have no loiter item yet. Recommendation: keep it
  until ADR-0056 NV4 adds loiter items, then follow PX4.
- **Q3 Return's end**: circle at the return height (as built) or PX4's
  descent to `RTL_DESCEND_ALT` before circling? Recommendation: add
  `RTL_DESCEND_ALT` with PN3, when Return can end in a landing.
- **Q4 Critical battery on a plane with a position**: today it glides
  down circling with the motor off (ADR-0052). PX4 returns on critical
  and lands on emergency. Recommendation: Return on critical with the
  motor, glide on emergency, in PN3 (when a plane can land).
- **Q5 Return's progress check**: the shared check (D7c) runs for a
  plane too; its climb rate floor (0.2 m/s) holds while the plane climbs
  on a circle, and its cruise floor is the multirotor's position speed
  share. Recommendation: keep it; revisit if a plane's Return is ever
  turned to Land by it in a long climb.

## 7. PN1 as built (2026-12-18)

Files: `plane/guidance.rs` (the guidance, no state), `plane/nav.rs` (the
profile, the plane's navigation step), `plane/mod.rs` (a `Navigate`
drive), `plane/params.rs` (the group), `navigator/rtl.rs` and
`navigator/mission.rs` (the profile's answers above).

Size of the plane F405 image (probe board file, `sizecheck --stack`):

| | Flash | RAM | Stack (min 32768 B) |
|---|---|---|---|
| before (main 5c0c2e0f) | 454968 B | 97700 B | 33372 B |
| after PN1 | 458700 B (+3732) | 97836 B (+136) | 33236 B (−136) |

## 8. PN2 and PN3 as built (2026-12-18)

Files: `plane/takeoff.rs` (the climb-out), `plane/land.rs` (the
approach, the glide, the flare), `plane/landed.rs` (the landed
detection), `plane/launch.rs` (`wait`), `plane/nav.rs` (`Vertical`, the
Takeoff's end, Return's descent), `plane/mod.rs` (the drives),
`plane/params.rs` (the group), `guided.rs` (the take-off height),
`failsafe.rs` (Q4). PX4's behaviour and defaults were read
(`FixedWingModeManager`, the navigator's `takeoff`, `land`, the
fixed-wing land detector and their parameter files; logged in
`docs/clean-room-policy.md`), not its code.

**Takeoff** (PN2). A take-off from the ground (Takeoff, or a mission's
take-off item while landed) waits for the throw whatever
`FW_LAUN_DETCN_ON` says: a plane cannot climb in place, so the motor
starting before the throw only spins it in the hand. In the hand: wings
level, the nose at `FW_TKO_PITCH_MIN`, the motor off, the plane landed.
From the throw: AltHold's climb at `FW_THR_MAX` with the pitch at least
`FW_TKO_PITCH_MIN`, towards 10 m above the take-off height (PX4's
clearance buffer), along the line from the take-off point on the heading
at the throw (PX4 holds the course from the launch point), the bank
limited from none at the launch height to `FW_R_LIM` 5 m above it (PX4's
`FW_LAUN_CLR_ALT`, a constant here). Done half a metre under the height
(the shared rule): Takeoff becomes Hold circling the point reached at
the height reached; a mission goes on. The height: the item's, or
`MIS_TAKEOFF_ALT` (PX4's fixed-wing default, 25 m) for the mode.

**Land** (PN3). A mission's Land item lands straight ahead (PX4 lands
straight when the item has a previous point): when it begins, the
approach runs from where the plane is on the course flown, the
touchdown point is where the `FW_LND_ANG` slope from the present height
meets home's height; the height is the slope's, or level until the slope
meets it. Land mode lands on a circle of `NAV_LOITER_RAD` around the
point where it began, sinking at the slope's rate at `FW_AIRSPD_TRIM`
(PX4's circular landing for Land). Both flare below
`max(FW_LND_FLALT, 1 s of the sink)`: the motor off, the pitch from the
sink rate above `FW_LND_FL_SINK`, within `FW_LND_FL_PMIN..FW_LND_FL_PMAX`,
latched until the landing ends. Landed (below), it disarms after
`DISARM_IDLE_T`.

**Landed detection** (PN3, PX4's fixed-wing detector's behaviour): still
is the ground speed under 0.7 of `LNDFW_VEL_XY_MAX` and the climb rate
within `LNDFW_VEL_Z_MAX`; still for 2 s is landed (PX4's
`LNDFW_TRIG_TIME`, a constant), one step that is not is in the air. A
plane waiting for its throw is landed; disarmed is landed. Without a
ground velocity only a rotation (over 0.5 deg/s) or a climb says "in the
air"; it never says landed, so a straight glide in calm air without a
position is not taken for the ground (it would hand the estimator its
ground hint).

**What waits** (PX4's `DO_LAND_START` and Return by the mission's
landing, ADR-0056 NV7): the mission has no `DO_LAND_START` item, and its
Land item carries no point (it lands where the vehicle is). Both are
changes to `core-types`' mission items, the log schema and the MAVLink
mission protocol (another area), so they are NV7's own stage. Return
therefore still ends circling over home; a planned landing is a mission
whose last item is Land.

**Parameters**: ten, in the plane group "Plane take-off and landing"
(PX4 names and defaults, a narrower range where the trainer cannot use
PX4's): `MIS_TAKEOFF_ALT` 25 m, `FW_TKO_PITCH_MIN` 10°, `FW_LND_ANG` 5°,
`FW_LND_FLALT` 0.5 m, `FW_LND_FL_PMIN` 2.5°, `FW_LND_FL_PMAX` 15°,
`FW_LND_FL_SINK` 0.25 m/s, `RTL_DESCEND_ALT` 30 m, `LNDFW_VEL_XY_MAX`
5 m/s, `LNDFW_VEL_Z_MAX` 1 m/s. The plane-and-NN build holds 226 of the
F405 store's 243 (`Params::COUNT = 140 + plane 54 + nn 32`).

**State** added to `Autopilot`: the take-off's course (4 B) and the
landing's phase (1 B); the landed timer is the multirotor's touchdown
timer, which a plane does not run.

**Not yet**: the hand-launch home is the hand's height, about 1.8 m above
the ground, so the flare starts that much higher and floats (seen in the
mission scenario: about 8 s); PX4 has the same home. A terrain or
range-finder height would fix it (not in this stage).

Size of the plane fixture image (`boards/example-wing.toml`, gate
`size`, measured in one checkout on main 427ec756, before PR 213 moved
two buffers to CCM):

| | Flash | RAM | Stack (min 32768 B) |
|---|---|---|---|
| before (main 427ec756) | 459284 B | 97940 B | 33132 B |
| after PN2 and PN3 | 465120 B (+5836) | 98180 B (+240) | 32892 B (−240) |
