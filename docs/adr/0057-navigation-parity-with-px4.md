<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0057: Navigation: parity with PX4's capabilities

**Status:** Accepted (2026-12-04). Written by the coordinator; the owner
accepted the five recommendations of section 6 the same day ("planı
uygulamaya başlayabilirsin"). The owner, on
2026-12-04, after a capability comparison with PX4 that set test maturity
aside: "navigasyon özelliklerimizi PX4'ün yeteneklerini de kapsayacak
şekilde genişletmeliyiz". This ADR is the plan for that; the owner decides
the open questions in section 6. It extends ADR-0056 (the navigator and
its set-point triplet, stages NV1..NV7) and does not replace it: NV2..NV7
stay as written, and the stages here (NP1..NP13) are placed around them.
Builds on ADR-0035 (geofence: detection in `core-compliance`, action in
the failsafe, not overridden), ADR-0043 (parameters), ADR-0048 (actuator
output functions), ADR-0050 (one parameter store over any medium),
ADR-0052 (the plane) and ADR-0053 (later vehicle classes). ADR-0056's
conditions hold for every stage here: strict simulation tests (its
section 7a) and every choice documented and changeable later (its 7b).

## 1. Context

On 2026-12-04 navigation was compared with PX4 by capability alone. What
the vehicle can do today (multirotor):

- **Mission items:** four. Take-off, waypoint (hold time and acceptance
  radius), land where it is, return to launch. 64 items at most, in RAM
  (`MAX_MISSION_ITEMS`), validated on upload; lost on reboot.
- **Set point:** one target (`pos_sp_ne`, `alt_sp`); the PX4-like triplet
  arrives with NV2. The vehicle flies straight to each point and stops.
- **Return:** direct to home (climb, cruise, loiter, descend) with a
  progress check (Betaflight's, ADR-0035).
- **Geofence:** a cylinder around home (radius and ceiling) with a backup
  fence 20 m beyond the breach.
- **Modes with navigation:** Mission, ReturnToLaunch, Land,
  PositionHold (a pilot mode).

PX4's navigation, as its user guide and its message set describe it
(capabilities only; no source read for this ADR), has in addition: dozens
of mission commands (jumps, delays, loiter types, speed changes, regions
of interest, camera, gimbal and payload commands); mission, fence and
rally plans stored on the vehicle and checked for feasibility; Hold,
Takeoff, Orbit, Follow Target, Precision Land and Offboard modes; four
Return types with rally points; polygon and circle fences, inclusion and
exclusion; terrain following; collision prevention; smooth jerk-limited
trajectories in the automatic modes.

ADR-0056 laid the layer for all of this (one navigator, one triplet, a
profile per class). Today's gap is the content on top of it.

## 2. Decision: parity is the goal, the architecture stays

1. **The target is PX4's capability set** for the classes we fly
   (multirotor now, plane after ADR-0052's FW8 and its navigation ADR).
   VTOL stays out until a VTOL class exists (ADR-0053).
2. **The architecture does not change.** Everything goes through the
   navigator of ADR-0056 inside the step (ADR-0002), as a plain function
   of the step's inputs, replayable from the log (ADR-0006). No uORB-like
   bus, no task of its own, no `f64` (positions stay `_1e7`), no
   allocation; storage sizes are fixed per MCU.
3. **Contracts are kept.** Mode numbers already in use (0..8) never
   change; new modes take new numbers (section 6, question 2). MAVLink
   commands and messages are `common.xml`'s, so QGroundControl and
   OxiDeck speak to it alike.
4. **Our additions stay** where PX4 has nothing: Return's progress check,
   the backup fence, bit-identical replay.
5. **Where PX4 and parity disagree with a binding rule** (rule 1..10 of
   `CLAUDE.md`), the rule wins and the difference is written in section 5.

## 3. Decision: what is added, by topic

| Topic | Added | PX4 name, for reference |
|---|---|---|
| Plans on the vehicle | mission, fence and rally plans over the MAVLink mission protocol (`MAV_MISSION_TYPE` 0, 1, 2); kept across a reboot; capacity per MCU | dataman, `MIS_*` |
| Feasibility | checks on upload and before a mission starts: take-off first when on the ground, first-waypoint distance, items inside the fence, a valid landing sequence, altitudes | mission feasibility checker, `MIS_DIST_1WP` |
| Mission flow | `DO_JUMP` with repeat count, `NAV_DELAY`, `CONDITION_DELAY`, `NAV_LOITER_TURNS`, `DO_SET_HOME`, `MISSION_SET_CURRENT`, `DO_PAUSE_CONTINUE`, resuming at the item left, waypoint yaw and the yaw mode, altitude frames relative and AMSL, `MISSION_CURRENT` and `MISSION_ITEM_REACHED` | `MIS_YAWMODE` |
| Hold, take-off, guided | a Hold mode (loiter at the point where it was selected), a Takeoff mode, `DO_REPOSITION` ("go here" from the map), `DO_CHANGE_ALTITUDE` | `AUTO_LOITER`, `AUTO_TAKEOFF`, `MIS_TAKEOFF_ALT` |
| Return | four types: home or the nearest rally point direct; the mission's landing sequence (NV7); along the mission path; the closest of these. Return altitude, descend altitude, land delay, the cone; a time-to-return estimate the battery failsafe can use | `RTL_TYPE`, `RTL_RETURN_ALT`, `RTL_DESCEND_ALT`, `RTL_LAND_DELAY`, `RTL_CONE_ANG` |
| Geofence | polygons and circles, inclusion and exclusion, from the fence plan; maximum distance and height kept; a predictive breach; pre-arm and mission checks against it | `GF_ACTION`, `GF_MAX_HOR_DIST`, `GF_MAX_VER_DIST`, `GF_PREDICT` |
| Trajectories | jerk-limited trajectories in the automatic modes, cruise speed, acceleration and jerk limits, together with NV5's line following and early turns | `MPC_XY_CRUISE`, `MPC_ACC_HOR`, `MPC_JERK_AUTO` |
| Offboard | set points from a companion or a ground station (`SET_POSITION_TARGET_LOCAL_NED`, `SET_POSITION_TARGET_GLOBAL_INT`: position, velocity, acceleration, yaw, yaw rate); a velocity kind in the triplet; loss of offboard as a failsafe | Offboard mode, `COM_OF_LOSS_T`, `COM_OBL_RC_ACT` |
| Orbit, Follow | `DO_ORBIT` with `ORBIT_EXECUTION_STATUS`; Follow Target from `FOLLOW_TARGET` | Orbit, Follow Target, `FLW_TGT_*` |
| Region of interest and payload | `DO_SET_ROI_LOCATION`, `DO_SET_ROI_NONE`, `DO_SET_ROI_WPNEXT_OFFSET` (yaw toward it); gimbal manager (`DO_GIMBAL_MANAGER_PITCHYAW`); camera (`DO_SET_CAM_TRIGG_DIST`, `IMAGE_START_CAPTURE`, `DO_TRIGGER_CONTROL`); `DO_SET_ACTUATOR`, gripper and winch through the output functions (ADR-0048) | gimbal v2, camera protocol |
| Terrain | a distance sensor driver (ADR-0047) and terrain-relative height in the position modes and in Land | `MPC_ALT_MODE` |
| Precision landing | `LANDING_TARGET` (companion or a sensor), search and precise descent in Land and in Return's landing | Precision Land, `PLD_*` |
| Collision prevention | distance sensors and `OBSTACLE_DISTANCE` limit the commanded velocity in the position modes | `CP_DIST` |

The plane's own guidance (path following, loiter circles, landing
approach and flare, runway take-off) is the plane navigation ADR that
ADR-0052 places after FW8; NV6 and NV7 connect it to the navigator.
Every row above that applies to a plane is taken up for the plane there.

## 4. Stages

One worker per stage, one PR each, area Core unless named. Every stage
updates its book page (`subsystems/navigation.md`,
`subsystems/missions.md`, `subsystems/modes-and-failsafe.md`,
`reference/mavlink.md`), adds its decision-log row, records its size and
`hotpath` change in a note under its row, and passes ADR-0056's
section 7a in simulation. A stage that runs on a board is benched by the
coordinator before the merge (DL303).

| Stage | What | Needs | Gates | Done when |
|---|---|---|---|---|
| **NP1** plans on the vehicle | Core and Protocols: mission, fence and rally plans in fixed arrays sized per MCU; the mission protocol for the three types; kept across a reboot on the parameter store's medium (ADR-0050) | - | `core`, `protocols`, `firmware` | each plan uploads, downloads and survives a reboot in SITL and on the Cube; a full store refuses with `MAV_MISSION_NO_SPACE` |
| **NP2** feasibility | Core: the checks of section 3 on upload and on mission start, each with its text | NP1 | `core`, `scenarios` | a scenario per refusal; existing missions still accepted |
| **NP3** mission flow | Core and Protocols: the items of the "Mission flow" row | NV2, NP1 | `core`, `protocols`, `scenarios` | a scenario per item, the jump's repeat count and a resume after Return among them |
| **NP4** Hold, Takeoff, guided | Core: Hold and Takeoff modes (new numbers), `DO_REPOSITION`, `DO_CHANGE_ALTITUDE`; Protocols: the commands | NV2 | `core`, `protocols`, `scenarios` | scenarios for each; OxiDeck's "go here" works in SITL |
| **NP5** Return types and rally points | Core: `RTL_TYPE` 0..3 with the altitudes, land delay and cone; rally points from NP1; the time-to-return estimate | NP1, NV7 for type 1 | `core`, `scenarios`, `jsbsim` | a scenario per type; the estimate within a stated tolerance of the flown time |
| **NP6** geofence parity | Core (`core-compliance`): polygons and circles, inclusion and exclusion, the predictive breach, the pre-arm and mission checks; the backup fence kept | NP1 | `core`, `scenarios` | a scenario per shape and action; today's cylinder scenarios unchanged |
| **NP7** trajectories | Core (`multirotor/`): jerk-limited automatic trajectories with cruise, acceleration and jerk limits | NV5 | `core`, `scenarios`, `jsbsim` | tracks within their tolerances; limits never exceeded in the logs; flight on the GEPRC (owner) |
| **NP8** offboard | Core and Protocols: an Offboard mode, the two set-point messages, the triplet's velocity kind, the offboard-loss failsafe; only from the configured companion system id | NV2 | `core`, `protocols`, `scenarios` | SITL: a client script flies a square by position and by velocity; loss handled as set |
| **NP9** Orbit and Follow | Core and Protocols: `DO_ORBIT`, `ORBIT_EXECUTION_STATUS`, Follow Target | NP4 | `core`, `protocols`, `scenarios` | scenarios: an orbit of given radius and speed; following a moving target |
| **NP10** ROI and payload | Core, Protocols, Firmware: the ROI commands and yaw toward the ROI; the gimbal manager and camera commands driving output functions (ADR-0048) | NP3 | `core`, `protocols`, `firmware` | SITL yaw toward the ROI; bench: a servo or trigger output moves on the Cube (owner's yes) |
| **NP11** terrain following | Firmware and Core: a distance sensor driver (ADR-0047), its simulated sensor, terrain-relative height | NV2 | `core`, `firmware`, `scenarios` | scenarios over sloped ground; bench with a sensor (hardware) |
| **NP12** precision landing | Core and Protocols: `LANDING_TARGET`, search and descent | NP4 | `core`, `protocols`, `scenarios` | SITL with a simulated target; bench later (hardware) |
| **NP13** collision prevention | Core and Protocols: velocity limited by distance sensors and `OBSTACLE_DISTANCE` | NP11 | `core`, `protocols`, `scenarios` | SITL: the vehicle stops at the set distance from a wall |

**NP6 note** (DL435, DL436, DL437,
DL438). Fence plan polygons and circles, inclusion and
exclusion, in `core_compliance::zones` as a third zone slot beside the
cylinder; `GF_PREDICT` (default 1) on the plan's zones only; pre-arm
`OutsideFence`; the plan reaches the core as `Inputs::fence` into lent
storage. The mission checks against the fence are NP2's. `hotpath`
(GEPRC F405): the control step reaches 211 functions, 49568
instructions (+963, +2.0 %; the step itself +150, the zones 600 out of
line), 157942 B; the other boards alike. Size: the core's fence copy is
24 B an item (F405 1.5 KB): GEPRC flash 413520 / 588288 B, RAM 94828 /
131072 B, 36244 B left for the stack (38004 before, 32768 required).

Order: NP1 first; NP2, NP6 and NP5 (types 0, 2, 3) after it; NP3, NP4
and NP8 need NV2 and run side by side where their files differ; NP7
follows NV5; NP9 follows NP4; NP10..NP13 last, as they need hardware for
the bench (each is tested fully in simulation first). NV3..NV7 of
ADR-0056 go on in their own order between these.

**NP4 note** (2026-12-04, DL431, DL432,
DL433, DL434). Modes 9 Hold and 10 Takeoff, fly the
multirotor's Mission branch without items; `DO_REPOSITION` and
`DO_CHANGE_ALTITUDE` (board and SITL, `COMMAND_LONG` and `COMMAND_INT`)
enter Hold at the point. Eight scenarios in `scenarios/guided/` (each
mode and command; disarmed, on the ground, no position, beyond the fence,
the position lost in Hold) and two SITL bridge tests of the ground
station's "go here"; the existing scenarios pass unchanged. Sizes: GEPRC
F405 flash 400580 B, RAM 93604 B; Cube Orange flash 449468 B, RAM
166588 B; every board within its regions. `hotpath` accepted with "NP4:
Hold, Takeoff and the guided commands are reached from the step's command
handling": about 2.6 % more instructions on every board (GEPRC 48605 to
49845, Cube 48902 to 50120), from the new handlers, not the per-step path.

## 5. Where we stay different from PX4, and why

| Topic | PX4 | Here | Why |
|---|---|---|---|
| Where navigation runs | its own task over uORB | inside the step | ADR-0002, ADR-0006: one loop, replayable |
| Plan storage | dataman, on an SD card where there is one | fixed arrays sized per MCU, on the parameter store's medium | no allocation after init; boards without an SD card |
| Coordinates | `f64` degrees | `i32` `_1e7` | rule 5 (no `f64`) |
| Return | no progress check | progress check kept | ADR-0035: a compass fault must not fly away |
| Geofence | no backup fence | backup fence 20 m beyond | the 2026-11-21 review, F2 |
| Mission altitude over terrain | not offered by PX4's missions (its guide) | not taken either | parity; terrain-relative height only in the position modes (NP11) |

## 6. Open questions for the owner: answered

The owner, 2026-12-04: "planı uygulamaya başlayabilirsin". Every
recommendation below is the decision.

1. **Plan capacity and storage.** PX4 keeps plans on an SD card, with
   room for thousands of items. *Recommendation:* the size per MCU from
   its table (for example 256 mission items on the F405, 1000 on the H7),
   fences and rally points in their own smaller arrays, all on the
   parameter store's medium (internal flash, or an SD card where the
   board file names one).
2. **New mode numbers.** ADR-0056 answered "no Hold mode now"; parity
   needs it. *Recommendation:* append, never renumber: 9 Hold,
   10 Takeoff, 11 Orbit, 12 Follow, 13 Offboard, 14 Precision Land.
   OxiDeck learns them in its own repository.
3. **Order.** *Recommendation:* the table's order: what needs no hardware
   first (NP1..NP9), then NP10..NP13.
4. **Offboard's source.** *Recommendation:* only the companion system id
   set by a parameter, refused from any other sender, as an arming and
   mode check.
5. **Mission altitude over terrain** (`MAV_FRAME_GLOBAL_TERRAIN_ALT`).
   PX4 does not fly it in missions; ArduPilot does. *Recommendation:*
   leave it out (parity), on the list for later.

## 7. Consequences

- The step's code grows with each stage; `size` and `hotpath` change at
  each one and are recorded with it. The F405's flash and RAM are the
  limit to watch from NP1 (the stores) and NP7 (trajectories).
- OxiDeck gains work in its own repository: the new modes, fence and
  rally editing, "go here", offboard status.
- The mission protocol carries three plan types; the existing mission
  upload keeps working unchanged.
- ADR-0056's answer to its question 1 (no Hold mode) is superseded by
  question 2 here once the owner answers it.

## 8. Alternatives and why they were rejected

- **Only what users ask for, case by case.** Rejected by the owner's
  decision: the goal is PX4's set.
- **ArduPilot's set instead.** PX4 is the single reference (DL57);
  ArduPilot is named only where PX4 has nothing (question 5).
- **A navigator task outside the step.** Rejected in ADR-0056.
