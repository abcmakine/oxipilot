<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0052: Fixed wing as the second vehicle class; the board and the vehicle described apart

**Status:** Proposed (2026-12-01), by a worker session for the
coordinator; decision-log row DL382. The owner answered the
open questions on 2026-12-01 (decision-log row DL383): the
conventional airframe is the standard, an extensible airframe structure
is required (section 3 item 2), and the other recommendations are
accepted as starting points, not as final ("I accept your other
recommendations as a starting point"); section 13 records each. A plan with no code change;
stages FW1..FW9 below. Starts the class the owner opened on 2026-12-01
("today let's make a small start on board-vehicle and second-vehicle
definitions, toward fixed-wing trials"). Amends ADR-0046 (section 9).
Builds on ADR-0016 and its amendment (DL71: classes as build features,
chosen per board), ADR-0019 (allocation), ADR-0043 (parameter groups),
ADR-0045 (mounting), ADR-0048 (output functions), ADR-0049 (built per
board file) and ADR-0051 (board defaults).

## 1. Context

What exists on `main` (2026-12-01):

- `core_vehicle::Vehicle` has one variant, `Multirotor(MultirotorParams)`;
  13 places in the workspace match on it (core, firmware setup, log,
  sim runner, logdec, replay). `core-types` already has the parts a
  plane would read: `DofSpec::fixed_wing()`, `AirspeedSample`,
  `ActuatorSet::servos` (8, `MAX_SERVOS`), and a comment on
  `ActuatorSet::disarmed()` that a plane's safe state differs. The
  flight modes (`FlightMode`: Manual, Stabilize, AltHold, PositionHold,
  Mission, Return, Land) are class-neutral names.
- The control law (ADR-0030), the take-off and landing detection, the
  guards and the SITL plants are multirotor; they live in
  `core-autopilot/src/multirotor/` and at the root of `core-autopilot`.
- A board file (`boards/*.toml`) describes the electronics: MCU, pins,
  buses, sensors, ports and their default roles, outputs (`[out.motor]`:
  pins, protocol, labels), storage, boot. ADR-0051 lets it carry the
  maker's parameter defaults (`[params]`, stage BD2, not built yet).
- The airframe is described by parameters: `FRAME_TYPE` (ADR-0016),
  `OUTn_FUNC` and the per-output values (ADR-0048), the board's mounting
  `BRD_*` (ADR-0045), and the tuning.
- DL71 decided how a second class is built and left four parts for the
  first one: the class tag on parameters, the board-file field, the boot
  check, and a size measurement.
- The owner has a SpeedyBee F4 Wing (STM32F405, a wing board with many
  PWM outputs, never connected, no board file; bench page
  `docs/bench/speedybee-f4-wing.md`, SW1 and SW2).
- `jsbsim` is a gate, on our own quad model (`sim/jsbsim/aircraft/oxiquad`).

The behaviour reference was read for ideas only (logged in
`docs/clean-room-policy.md`): a fixed-wing airframe there is a vehicle
type plus a list of control surfaces, each with a type (aileron, elevon,
V-tail, ...) and its roll, pitch and yaw torque, fed to the same control
allocation as the rotors; a flying wing is one rotor and two elevons; the
rate controller has a switch to run without an airspeed sensor, scaling
at the trim airspeed instead; launch is detected by acceleration above a
threshold for a time; the plane's start-up defaults are a separate
layer over the common ones.

## 2. Decision: what the board file describes and what the vehicle does

**The board file describes the electronics; the vehicle is parameters.**

| Fact | Where | Who sets it |
|---|---|---|
| MCU, pins, buses, sensors, chip rotation, ports, outputs and their timer groups, storage, boot | board file (as today) | board file author |
| Which vehicle classes the board is for (DL71) | board file, `[board] classes` (new, FW1) | board file author |
| The maker's starting values (class, airframe, default output functions, tuning for the carrier it ships with) | board file `[params]` (ADR-0051) | board maker |
| Class, frame or airframe, which output drives which motor or surface, servo ranges and reverse, trims, mounting, tuning | parameters (ADR-0016, ADR-0045, ADR-0048) | the user, starting from the board's defaults |

1. **No vehicle file.** A vehicle is not a new file type and not a
   board-file section. The same board flies different airframes, and a
   user changes the airframe without a build: that is what ADR-0016
   chose for frames and it extends to classes. A board maker who ships a
   board for a known airframe says so in `[params]` (`FRAME_CLASS`,
   `FW_AIRFRAME`, `OUTn_FUNC`), which is exactly ADR-0051's mechanism;
   no second place holds the same fact. A ground station may later offer
   airframe presets as lists of parameter values; the firmware only knows
   parameters.

2. **`[board] classes`.** A list of class names, `classes = ["plane"]`
   or `classes = ["multirotor", "plane"]`. Absent means
   `["multirotor"]`, so no existing board file changes. The names are
   DL71's: `multirotor`, `plane`, later `rover`. The first name is the
   board's default class. `boardlint` refuses an unknown name, a
   repeated name and an empty list; whether the image fits the flash is
   the `size` gate's (ADR-0049), which builds every board file with its
   classes.

   *Owner, 2026-12-01 (decision-log row DL385):* a class is not
   refused, nor warned about, because of the board's output count ("limiting
   by outputs can block experimental work"). The first text here had
   boardlint refuse a plane without one output beyond its motor and a
   multirotor with fewer than four motor outputs; that check was dropped
   in FW1. A board that can carry several classes (the Cube) switches
   between them by parameter without reflashing; a small board carries
   fewer and needs a new build to switch (confirmed by the owner the same
   day).

3. **How the build picks the classes.** `tools/fw-build.sh` reads
   `classes` the way it reads `mcu` and passes one cargo feature per
   class (`class-multirotor`, `class-plane`) with `mcu-<mcu>` (Cargo
   cannot pick a feature from an environment variable). The firmware's
   features enable the matching features of the core crates
   (`oxi-core-vehicle`, `oxi-core-autopilot`, the parameter groups).
   The host workspace builds every class (default features), so `cargo
   test` covers all of them. A class not selected is not compiled
   (DL71).

4. **The boot check.** The board image (ADR-0008) carries the class list.
   At boot the firmware compares it with the classes it was built with;
   an image asking for a class the firmware lacks is a boot fault and
   arming is refused, with one STATUSTEXT naming the class. Since
   ADR-0049 both come from one board file, so the check catches a
   firmware and an image flashed from different builds.

5. **The class tag lives on the parameter group.** ADR-0043's `group!`
   gains a class (`common`, `multirotor`, `plane`); `table!` includes a
   group only when its class is built. So every parameter carries a tag
   (DL71) at the cost of one word per group, and a ground station lists
   only what applies. `paramgen` writes the class as a column of the
   parameter page and builds the page from the all-classes host table.
   A board's `[params]` line naming a group of a class it does not list
   is already refused by ADR-0051 item 3.

6. **Choosing the class on a board with several.** `FRAME_CLASS`
   (`common`, next boot): 0 multirotor, 1 plane. It exists only in a
   build with more than one class (ADR-0016 item 6: no parameter with a
   single valid value); its default is the board's first class. A stored
   value naming a class this build lacks loads as the default and is
   named once, as ADR-0043 section 4 does for a parameter not in the
   build. A single-class build runs its class.

7. **No board-specific code.** Nothing in the firmware branches on a
   board name; the class reaches the code as a feature and a parameter
   value, the surfaces as output functions.

## 3. Decision: what `Vehicle` gains

1. **`Vehicle::Plane(PlaneParams)`**, under `cfg(feature = "plane")`;
   `Vehicle::Multirotor` goes under `cfg(feature = "multirotor")`. The
   `match` arms that exist today keep their shape (ADR-0007: enum
   dispatch, no vtables). In a multirotor-only build the enum has one
   variant, so the step's machine code is unchanged; `hotpath` checks it.
   Rust names say `Plane`; parameters keep the `FW_` prefix the ground
   stations already show for fixed wings.

2. **The airframe is a table chosen by data, and the conventional
   airframe is the standard** (owner, 2026-12-01: "an extensible
   structure is a requirement"). As multirotors come in frames, planes
   come in layouts, so no layout is written as control code.
   `core_vehicle::Airframe` is one `const` table entry per layout, read
   by one generic code path:

   - **actuators**: up to `MAX_SERVOS` surfaces and up to four motors.
     Each surface has a type (aileron, elevator, rudder, elevon, V-tail,
     flap, ...: a label for the ground station and the log, not a branch
     in the code) and its roll, pitch and yaw effect per unit
     deflection. Each motor has its thrust along body x and its yaw
     effect, so a twin-motor plane yaws by differential thrust with no
     new code;
   - **inputs that are not control axes**: a surface may follow a
     direct input instead (flaps from a flap channel, ADR-0048's code
     406), with its own range;
   - **the safe state**: per actuator, its disarmed and kill value
     (item 6).

   The control code produces roll, pitch and yaw demands and a throttle;
   the allocation (item 4) turns them into actuator commands from the
   table. **A new airframe is one table entry plus its tests** (signs:
   a roll demand moves each surface the right way; a pure pitch demand
   leaves roll at zero; saturation keeps roll first; the arming check
   finds every actuator an output), and, if it needs a new surface type,
   one label. The first entries:

   | `FW_AIRFRAME` | Airframe | Actuators |
   |---|---|---|
   | 0 (default) | conventional | motor 1; servos 1 left aileron, 2 right aileron, 3 elevator, 4 rudder |
   | 1 | flying wing | motor 1; servos 1 left elevon, 2 right elevon |
   | 2 | V-tail | motor 1; servos 1 left aileron, 2 right aileron, 3 left V-tail, 4 right V-tail |

   Later entries need no design: a twin-motor conventional, a
   conventional with flaps, a single-servo aileron, a flying wing with a
   rudder. **The same table filled from parameters** (a type and three
   effects per actuator) is the extension for a layout no entry covers:
   a "custom" airframe read at boot into the same table, so the control
   code and the allocation stay as they are. It is not in the first
   stages (as ADR-0048 question 6 kept custom rotor geometry out) and
   comes when a vehicle needs it.

3. **Outputs.** ADR-0048's codes keep their meaning: 1..12 motor *k*,
   33..40 servo *k*, where the airframe says what servo *k* is, as the
   frame says what motor *k* is. The arming check that every motor of the
   frame has exactly one output (`motor_outputs_valid`) extends to every
   surface of the airframe. A plane's motor output does not idle-spin:
   armed at zero throttle it is stopped (no `MOT_IDLE`, no airmode).

4. **Mixing reuses the allocation.** The airframe's table is turned
   into an effectiveness matrix (ADR-0019) at boot: surface columns for
   roll, pitch and yaw with a signed range -1..1, motor columns on
   thrust along x (and yaw, for differential thrust) with 0..1. The
   pseudo-inverse is computed at boot as for a multirotor, so a new
   table entry is mixed with no new code; for the three first entries
   it reduces to the familiar mixes (elevons: pitch plus or minus
   roll). The saturation order for a plane is roll, then pitch,
   then yaw; thrust is decoupled.

5. **Trim.** Three control-space trims, `FW_TRIM_ROLL`, `FW_TRIM_PITCH`,
   `FW_TRIM_YAW` (-0.25..0.25, default 0), added before the mixer. No
   per-output centre (`OUTn_CENT`) yet: ADR-0048 keeps a servo's centre
   at the middle of its range, and three trims cover a plane's
   mechanical offsets with fewer parameters. A per-output centre comes
   only if the bench shows it is needed.

6. **Safe state.** Disarmed, kill and the actuator test's idle: motor
   stopped, surfaces at their centre plus trim (`safe_state()` of the
   plane, the comment in `core-types` made true).

7. **Heartbeat.** `MAV_TYPE` 1 (fixed wing) when the class is plane, so
   the ground station shows a plane's pages.

8. **Mounting** stays ADR-0045's `BRD_*` (common), unchanged: a
   wing board is often mounted on its side or rotated, which those
   parameters already cover.

## 4. Decision: the plane's modes, in order

The plane's flight code lives in `core-autopilot/src/plane/`, beside
`multirotor/` (CLAUDE.md's rule for a new class); `step` dispatches on
the vehicle at one place. The common parts (arming, RC, the battery,
supervision, commands, the estimator) are shared.

1. **Manual** (FW2): the sticks drive the surfaces through the airframe's
   mixer and the throttle drives the motor; no stabilization, no sensor
   needed beyond the arming checks. It is the first thing a pilot needs
   and the first thing the bench can show (servos move the right way).
2. **Stabilize** (FW5): sticks set roll and pitch angles within limits
   (`FW_R_LIM`, `FW_P_LIM_MAX`, `FW_P_LIM_MIN`); an attitude P loop feeds
   a rate PI with feed-forward per axis (`FW_RR_*`, `FW_PR_*`,
   `FW_YR_*`); centred sticks hold wings level; the throttle is the
   stick's. Yaw: the rudder from the stick and a turn-coordination term
   when a rudder exists. This is the "fly by wire" mode hobby planes are
   flown in.
3. **Acro** (rate) is not planned: Manual and Stabilize cover the first
   flights; it can follow with no new design.
4. **AltHold** (FW8): pitch holds the barometric altitude, the throttle
   stick sets the throttle around `FW_THR_TRIM`, the roll stick banks;
   a small energy controller without airspeed (section 5).
5. **Position, Return, Mission, Land** need GNSS navigation for a plane
   (loiter circles, approach and flare): their own ADR when FW8 has
   flown.

## 5. Decision: airspeed without an airspeed sensor

The first stages fly with no airspeed sensor, which is how most hobby
wings are built.

1. **Rate control scaling** uses a fixed trim airspeed, `FW_AIRSPD_TRIM`
   (m/s): the gains are tuned at it and not rescaled. With a sensor
   later, the output is scaled by the square of trim over measured
   airspeed, clamped.
2. **No stall protection by speed**: limits do it. Bank and pitch limits
   (section 4), a minimum throttle in AltHold (`FW_THR_MIN`), and a pitch
   that follows the throttle (a climb demand with low throttle is capped)
   keep the plane in the flight envelope without measuring it.
3. **The estimator** (ADR-0041) needs nothing new for Manual and
   Stabilize (attitude) and AltHold (barometer). Wind and sideslip
   fusion, which a plane's navigation needs, belong to the navigation
   ADR.
4. **An airspeed sensor** (`AirspeedSample`, a driver per ADR-0047) is an
   option added in a later stage (FW9); every mode keeps working without
   one.

## 6. Decision: take-off, landing, failsafe

1. **Take-off: hand or bungee launch in Manual or Stabilize**, throttle
   up by the pilot. Automatic launch detection (acceleration above a
   threshold for a time, then the motor after a delay) comes with
   AltHold (FW8), off by default. No runway take-off in this ADR.
2. **Landing: by the pilot**, in Stabilize, and disarm by the switch.
   The multirotor's take-off and landing detection stay multirotor code.
   A plane's landed detection (ground speed and rotation low, altitude
   steady) comes with navigation, as does automatic landing.
3. **RC loss** without GNSS navigation: wings level, then a circle at a
   fixed bank (`FW_FS_BANK`, default 15 degrees) with the throttle at
   `FW_THR_TRIM` for `FW_FS_LOIT_T` seconds, then throttle off and a
   gliding circle down; RC back returns control as for a multirotor.
   With navigation later, Return replaces it.
4. **Battery critical**: the same descending circle; low: a warning as
   today.
5. **Kill switch**: motor stopped; the surfaces stay in the current
   stabilizing mode so the plane glides (question 5). The multirotor's
   kill is unchanged.
6. **Geofence**: needs position; with navigation.

## 7. Decision: simulation

1. **A plane plant of our own in `sim-physics`/`sim-vehicles`** (FW4):
   lift and drag linear in the angle of attack up to a stall angle and
   falling beyond it, control-surface moments proportional to deflection
   and dynamic pressure, damping, a propeller thrust that falls with
   airspeed. Its airframe is described by the same kind of table as the
   core's (section 3 item 2), so a new layout is a new parameter set,
   not new plant code; the conventional plane is the first set, the
   flying wing the second. Deterministic and fast, it runs in the `scenarios` gate: hand launch,
   level flight, bank and pitch steps, RC loss circle, battery descent.
2. **JSBSim** (FW7): an aircraft file of our own,
   `sim/jsbsim/aircraft/oxiwing/`, written from published rules of
   thumb, not copied from JSBSim's bundled aircraft (LGPL), and a plane
   profile in the `jsbsim` gate with its replay bit-exact, as for the
   quad. The independent engine checks what our own plant might share
   with our controller.

**FW7 as built (2026-12-04, decision-log row DL420).** The aircraft file
`sim/jsbsim/aircraft/oxiwing/oxiwing.xml` is the FW4 flying wing's
numbers (0.8 kg, 0.9 m span, 0.2 m2, stall at 12 degrees) in JSBSim's
coefficient form, with a 25 ms servo lag on each elevon; the propeller
and the hand launch are in the adapter, as the quad's rotors. The
external profile and its checks are sim-runner's
(`sim_runner::external_plane`, `--vehicle flying-wing --expect-plane`),
as the quad's, not the script's: the core is stepped there and the log
it writes is the one replayed. The conventional trainer has no JSBSim
file; the wing is the airframe with the weaker yaw stability and no fin.
Measured on the first run (seed 1): level roll 0.0 .. 0.1 degrees and pitch
3.0 .. 4.7, the full-stick bank 41.9 .. 43.2, the pitch step 7.7 .. 8.1
for 7.5 asked, the RC-loss circle 13.5 .. 15.1 for 15 asked, lowest 1.6 m
after the throw; replay identical.

## 8. Size

DL71 asked for a measurement when the split is made. FW2 measures on
the F405 (the SpeedyBee F4 Wing's chip): a multirotor-only build (must
equal today's), a plane-only build, and both, written in the notes of
this ADR. A board lists both classes only if both fit with the margin
the `size` gate requires.

**FW2 as built (2026-12-01, decision-log row DL387).** Measured in
one checkout on the GEPRC F405 board file: main 346112 B flash and
103612 B RAM; FW2 multirotor-only 346048 B and 103612 B (the step
unchanged, `hotpath` equal); multirotor and plane 352576 B and 103684 B;
the plane class alone 351184 B and 103684 B. The plane costs about 6.5 KB
of flash. Two deviations from the text above: the multirotor code is not
yet behind its own feature, so every build still carries it and the
"plane-only" number includes it (a firmware without the multirotor is a
later stage); and `FRAME_CLASS` takes -1 (its default) for the board's
default class, read from the board image, instead of a default fixed per
build.

## 9. Amendment of ADR-0046

ADR-0046 gets an amendment (written there in the same PR): on
2026-12-01 the owner started the plane class. Its rules 2 (no code,
parameters or board-file fields for another class) and 4 (no board file
for the SpeedyBee F4 Wing) no longer apply to the plane, under this ADR;
DL71's first step (rule 3) is FW1. Rover, VTOL and boat stay later
classes as ADR-0046 says. Rule 1's texts (`CLAUDE.md`, the README, the
book's introduction) say "multirotor; fixed wing in progress" from the
stage where Manual runs on a board (FW3), and "multirotor and fixed
wing" after the first plane flight (FW6).

## 10. Stages

One worker session per stage, one PR each; every stage updates its book
page and adds its decision-log row. A stage that runs on a board is
benched by the coordinator before the merge (DL303).

| Stage | Area and files | Gates | Bench |
|---|---|---|---|
| **FW1** class plumbing | Boards: `crates/board` (`[board] classes`, absent = multirotor), `tools/boardlint` (names, repeats; no output-count check, owner 2026-12-01); Firmware: `tools/fw-build.sh` (class features), `crates/firmware/Cargo.toml` features, the boot check; Core: `crates/params` (`group!` class tag), the multirotor groups tagged, `tools/paramgen` (class column) | `boards`, `firmware`, `core`, `docs` | GEPRC and Cube: boot unchanged, same parameters, `hotpath` and `size` equal |
| **FW2** plane vehicle, airframe table and Manual (host only) | Core: `core-vehicle` (`Vehicle::Plane`; the `Airframe` table format and its generic path to the effectiveness matrix; the entries conventional (default), flying wing and V-tail, each with the sign, saturation and output-check tests of section 3 item 2), `core-autopilot/src/plane/` (Manual, safe state, output check), the multirotor code behind its feature, `FRAME_CLASS`, `FW_AIRFRAME`, `FW_TRIM_*`, `MAV_TYPE` by class; size measurement (section 8) | `core`, `quick`, then `firmware` | none (host); multirotor boards' `hotpath` unchanged |
| **FW3** SpeedyBee F4 Wing board file | Boards: `boards/speedybee-f4-wing.toml` from the maker's documents and the board (DL290), `classes = ["plane"]`, `[params]` when BD2 is merged (output functions; `FW_AIRFRAME` stays at the conventional default unless the maker's documents show the board is sold for one layout; the owner's plane, if another layout, is a parameter, not a board-file line); `docs/bench/speedybee-f4-wing.md` | `boards`, `firmware`, `docs` | SpeedyBee: SW1, SW2 (boot, USB, loop line, sensors), outputs in Manual with servos and no propeller: each surface moves the right way |
| **FW4** plane plant in SITL | Simulation: `sim/physics`, `sim/vehicles`, `sim/runner` (`--vehicle plane`), the plant's airframe table with the conventional set first and the flying wing second, `scenarios/` (glide in Manual) | `quick`, `scenarios` | none |
| **FW5** Stabilize and the plane's failsafes | Core: `core-autopilot/src/plane/` (attitude and rate control, turn coordination, RC loss circle, battery descent, kill), the `FW_*` groups; scenarios on the FW4 plant | `core`, `quick`, `scenarios` | none (host) |
| **FW6** SpeedyBee in Stabilize | Firmware only if the bench needs it; bench page | `firmware` | SpeedyBee, no propeller: surfaces counter a tilt, failsafe on RC off; then the first hand-launched flight (owner) |
| **FW7** JSBSim plane | Simulation: `sim/jsbsim/aircraft/oxiwing/`, `oxi_jsbsim.py` plane mode, the gate's plane profile (a proposal to the coordinator, `tools/ci` is theirs) | `quick`, `jsbsim` | none |
| **FW8** AltHold and launch detection | Core: `plane/` (energy controller without airspeed, launch detection off by default) | `core`, `scenarios`, `jsbsim` | SpeedyBee flight: AltHold, then a detected launch |
| **FW9** airspeed sensor (optional) | Firmware and core: a driver (ADR-0047), the scaling of section 5 | `firmware`, `core` | the board with a sensor |

FW1 first. FW2 needs FW1. FW3 needs FW2 (a plane build to run) and can
run beside FW4 (other area). FW5 needs FW2 and FW4. FW6 needs FW3 and
FW5. FW7 and FW8 need FW5. Navigation (Position, Return, Mission, Land,
geofence) is its own ADR after FW8: ADR-0060 (stages PN1..).

**FW8 as built (2026-12-04, decision-log rows DL426 and
DL427).** AltHold (`plane/althold.rs`) is section 4 item 4 and
section 5 as written: pitch on the barometric height through a climb rate
(`FW_T_ALT_TC`, `FW_T_CLMB_MAX`, `FW_T_SINK_MAX`; the pitch stick moves
the target), an integrator for the level-flight pitch, the throttle
stick around `FW_THR_TRIM` plus the climb's energy (`FW_T_THR_CLMB`);
below the trim the stick's throttle shrinks the climb allowed and caps
the pitch down to `FW_FS_PITCH` at `FW_THR_MIN`. Launch detection
(`plane/launch.rs`, `FW_LAUN_*`, off by default) holds the motor of
every armed mode until the throw, read at arming. On the FW4 plant (five
new scenarios) the wing holds its height within 0.2 m and climbs 5.9 m
for 6 m asked; at idle it glides at -4 degrees above 17 m/s. In JSBSim,
first run (seed 1): motor 0.00 in the hand and 0.60 after the throw,
AltHold held +0.1 .. +0.2 m and climbed 5.8 .. 5.9 m, replay identical;
the profile's fence only warns (a plane without navigation has no
Return to fly). Open: 12 parameters more put a plane build with the
neural-network door at 205 parameters, past the F4 store's 194; the
plane board needs a larger store or no `nn`. AltHold entered in the hand
holds the hand's height: the throw is flown in Stabilize.

## 11. Consequences

- A board says which classes it is for; a build carries only those.
  Multirotor boards are untouched in behaviour, size and step code.
- The vehicle stays parameters: one airframe parameter and three trims
  added for a plane, the airframe a table entry chosen by it, so a new
  layout (twin motor, flaps, more surfaces) is one entry and its tests,
  not control code; beside the output parameters that exist; the board
  maker's file can ship a ready plane through `[params]`.
- The plane reuses the allocation, the output functions, the mounting,
  the estimator and the supervision; its own code is its modes, its
  failsafe behaviour and its safe state.
- `scenarios` and later `jsbsim` grow a plane profile.
- The first plane flies without an airspeed sensor, within limits, not
  with a measured stall margin.

## 12. Alternatives and why they were rejected

- **A vehicle file (`vehicles/*.toml`) compiled with the board**: one
  build per airframe, and a user could not change the airframe without
  reflashing; ADR-0016 rejected it for frames.
- **A `[vehicle]` section in the board file**: mixes the electronics with
  the airframe it happens to be fitted in; the maker's choice is already
  expressed by `[params]` (ADR-0051).
- **One build per class** (ArduPilot's way): rejected in ADR-0016 and
  DL71; it multiplies what is tested and flashed.
- **Each airframe as its own mixing code** (a `match` per layout
  writing the surfaces): the obvious start for three layouts, but every
  new layout would be new control code and new review of the step; the
  owner asked for an extensible structure. A table read by one path
  makes a layout data.
- **A custom surface list as parameters from the start** (type and three
  effects per actuator): the most general, but asks every user for what
  the table entries already know; it stays the later extension, filling
  the same table at boot.
- **A plane-only mixer outside the allocation**: simpler for three
  presets, but a second mixer to test, and VTOL later needs rotors and
  surfaces in one matrix.
- **Airspeed sensor required** (the reference's plane default): most
  hobby wings have none, and the owner's board ships without one.

## 13. Open questions for the owner: answered

The owner answered on 2026-12-01 (decision-log row DL383):
"just as a drone can have different features, a plane can too; we can
take a classic conventional type as the standard, but an extensible
structure is a requirement. I accept your other recommendations as a
starting point." Question 3 is decided as below; the other answers are
the recommendations, accepted **as starting points, not as final**: a
stage may revisit one with a reason, in its decision-log row.

1. **The class parameter: `FRAME_CLASS` (0 multirotor, 1 plane) existing
   only in a build with more than one class, beside `FRAME_TYPE` and
   `FW_AIRFRAME`?** Starting point: yes. It keeps ADR-0016's rule (no
   parameter with one valid value) and the names users of other ground
   stations recognise.
2. **The SpeedyBee F4 Wing's classes: `["plane"]` only, or
   `["plane", "multirotor"]`?** Starting point: plane only. Its outputs
   and power board are for a wing; one class keeps the image small and
   needs no class parameter. A second class is one line once FW2 has
   measured the size.
3. **Which airframe is the standard?** Decided: the conventional
   airframe (ailerons, elevator, rudder, one motor) is the default
   `FW_AIRFRAME` and the first SITL plant (FW4); the structure is
   extensible, a new layout being one table entry and its tests (section
   3 item 2, built in FW2). The SpeedyBee keeps the conventional default
   unless its maker's documents say otherwise (FW3).
4. **The vehicle as parameters, no vehicle file?** Starting point: yes
   (section 2); presets for a whole airframe can live in OxiDeck as
   parameter lists.
5. **The kill switch on a plane: motor only, surfaces keep stabilizing?**
   Starting point: motor only. A plane with dead surfaces falls; one
   that keeps its wings level glides down where the pilot can see it.
6. **RC loss without navigation: a level circle at trim throttle for a
   time, then a gliding circle down?** Starting point: yes,
   `FW_FS_LOIT_T` default 30 s.
7. **No airspeed sensor in the first stages?** Starting point: yes
   (section 5); the sensor is FW9, optional.
8. **SITL: our own plant first, JSBSim with our own aircraft file
   second?** Starting point: yes (section 7); no LGPL aircraft file
   copied into the repository.
9. **The Cube Orange as a plane board too?** Starting point: later,
   after the SpeedyBee has flown.
10. **Hand launch first, automatic launch detection later and off by
    default?** Starting point: yes.
