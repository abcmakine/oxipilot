# Decisions (ADRs)

Every architecture decision is a short numbered file in `docs/adr/`
(template `0000-template.md`): context, decision, consequences,
alternatives. They answer "why did we do it this way" six months later and
serve as requirement rationale in certification (plan §6.4). A decision
that changes is updated in place with the reason, not silently.

| ADR | Decision |
|---|---|
| 0001 | Rust as the language |
| 0002 | The control loop runs outside the async executor |
| 0003 | The core is independent of the RTOS and the HAL |
| 0004 | License layers (GPL core, Apache interfaces and models); superseded by 0040 |
| 0005 | Zephyr not used |
| 0006 | Determinism and replay |
| 0007 | Enum dispatch for drivers and vehicles |
| 0008 | Unified target: one binary, board definition at runtime |
| 0009 | Tier profiles |
| 0010 | HAL surface |
| 0011 | The ground station in its own repository |
| 0012 | Estimator rate split |
| 0013 | Flight logging: one format, one policy, pluggable storage |
| 0014 | Serial ports: the board states what each port can do, the user chooses |
| 0015 | Motor outputs, motor test, and RC arm and mode switches |
| 0016 | One firmware for every frame; the frame is a parameter |
| 0017 | Transmitter switches as in PX4; video transmitter control for any transmitter |
| 0018 | ESC link: bootloader passthrough on the motor signal wire |
| 0019 | Control allocation from an effectiveness matrix (replaces 0016 §2) |
| 0020 | Where the INDI control effectiveness comes from (superseded by 0030) |
| 0021 | The gyro filter chain |
| 0022 | Parameters the core writes (learned hover thrust since ADR-0030), and how the platform keeps them |
| 0023 | Battery monitoring and its place in the failsafe chain |
| 0024 | The Crazyflie as the first-flight vehicle |
| 0025 | Bidirectional DShot: reading the ESC's eRPM reply (timer-paced DMA capture) |
| 0026 | The control step's machine code does not depend on the rest of the binary (no machine outliner, out-of-line per-step drivers, the `hotpath` gate) |
| 0027 | Analog OSD on a MAX7456; its settings a table of the platform's own, in their own flash record, served as MAVLink component 157 |
| 0028 | Log destinations |
| 0029 | Level take-off: how PX4, ArduPilot, Betaflight and INAV do it (a study) |
| 0030 | PX4's rate loop, take-off handling and hover thrust estimate instead of INDI (supersedes 0020) |
| 0031 | The bus across cores and which task runs on which core: a topic's lane chosen at build time from the board's placement table, a lock-free single-writer sequence ring between cores, the control step whole on one core |
| 0032 | Where `unsafe` is allowed (what the language cannot express, and measured performance), the `SAFETY` note, and the per-file inventory gate |
| 0033 | A second MCU family (STM32H757, Cube Orange+): one cargo feature per MCU table chooses the embassy chip and the platform family, build.rs checks it against the board's MCU; F4 code stays at its paths byte for byte, H7 code behind `#[path]` in the same modules; per-MCU hotpath baselines; the staged BC7 plan |
| 0034 | A power-safe parameter store: two flash slots (sectors 10 and 9 on the F405, from the MCU table), a self-describing trailer at the sector's end (version, record places, sequence, CRC, magic programmed last; E1b), the newest slot whose record decodes at boot, the old single-slot store read for migration and when older firmware saved after a downgrade |
| 0035 | A geofence action in the air is not overridden while outside: no mode, Return included, replaces the forced Return or landing until the vehicle is back inside (stricter than PX4, which lets a mode change take over); the forced landing brakes and lands outside where it stopped, as PX4's Land; amended (D7c): an action that does not bring the vehicle back escalates 20 m further out to the forced landing and 20 m more to a level descent (ArduPilot's backup fence), and a Return with no progress for 20 s or no climb for 10 s lands (Betaflight) |
| 0036 | Touchdown handling: from a suspected touchdown on, the thrust ramps down, no airmode and a tilt limit in every automatic landing; a clipped accelerometer is trusted less; a descent without a height ends on the IMU (HL2) |
| 0037 | The horizontal position stays valid on dead reckoning as PX4's EKF2: while a GNSS position or horizontal velocity was fused within 5 s (a refused position flies on its fused velocity), 1 s once the receiver contradicts both; the uncertainty under 3 m to become valid, 7.5 m to stay; the reset to GNSS 7 s after the last position fused |
| 0038 | Optional host tools live in `extras/` (own workspaces, outside the gates and the main lock file); the first is a stick bridge: a radio as a USB game controller, `MANUAL_CONTROL` to the vehicle over a link the tool owns (serial or Bluetooth), all other MAVLink routed to a loopback UDP port; mapping in a data file; staged SB1 to SB4. The tool left the repository on 2026-11-26 (DL248; kept on the branch archive/stick-bridge) |
| 0039 | Whether arming needs Remote ID is a parameter, `RID_REQUIRED` (default true); off, the regulated profile runs without that one requirement, with a warning and a log entry; the bench profile is unchanged |
| 0040 | The whole repository is BSD-3-Clause, one licence text, all rights with the project; supersedes 0004. No copyleft (the commercial licence has no lever) and no explicit patent grant; the Apache-to-GPL direction rule is gone, the core still cannot see the HAL (0003); OxiDeck and the third-party dependency policy are unchanged |
| 0041 | The estimator follows EKF2 (DL59, DL78): 24 states by default, sets of 22, 18 and 16 from the board file; in the control step behind a boundary that lets the delayed half move to a task; covariance by hand, checked numerically; declination from a world magnetic model; replacement staged in ten packages |
| 0042 | The project's own bootloader, OxiBoot, on every board (chip ROM loader, OxiBoot, firmware); the boot layout per chip in the MCU table, the board's boot data in the board image; USB DFU 1.1, MCUboot's image format written in Rust, signature verification optional; GEPRC F405 first, the Cube by a one-time bridge, staged OB1 to OB10; supersedes ADR-0033's bootloader decision |
| 0043 | Parameters are declared beside the modules that use them, as typed groups (`group!` per module, `table!` composing a struct of groups at compile time, no registry, the step reads fields); the core, the platform and the OSD each own a table, one MAVLink list per boot; unknown saved names reported and dropped at the next Save, renames converted on load; inactive implementations not listed; metadata in MAVLink's component metadata schema for OxiDeck; staged PM1 to PM6, PM1 and PM2 before ADR-0041 E7 |
| 0060 | Proposed (worker, 2026-12-18): plane navigation: an NPFG-shaped path guidance on the ground velocity gives the roll set point, AltHold's energy loop the height; Hold and PositionHold circle at `NAV_LOITER_RAD`, Mission flies legs (a waypoint reached within `NAV_ACC_RAD` or flown past, a held one circled), Return climbs on a circle, flies home and circles there; RC loss with a position returns; stages PN1 (built) to PN5 (take-off, landing, geofence, wind estimate) |
| 0059 | Accepted (owner 2026-12-08): a third MCU family, TI K3 (AM67A) on the Gemstone O1: phase 1 the whole flight controller on the MAIN R5F with one undivided step, Linux on the A53 cores as the flight computer over RPMsg (MAVLink bridge, parameter and log services); phase 2 the MCU R5F as an independent supervisor; the family goes into the same firmware and platform layer as ADR-0033 did, on the `embassy-k3` HAL (MIT OR Apache-2.0); stages K1 to K8 |
| 0058 | Accepted (owner 2026-12-06): resource-based capability: placement by memory attribute (a static says what it needs, the MCU table what each region offers), plan capacities from the RAM budget with the MCU table as ceiling, optional features switched on by the board file and checked by a gate, navigator and fence rates in Hz from the step count, persistence by the medium's properties, a companion for what a board cannot carry; the core never sees a chip or board name; stages RC1 to RC5 |
| 0057 | Accepted (owner 2026-12-04): navigation parity with PX4's capabilities (owner 2026-12-04): the ADR-0056 navigator and triplet unchanged; plans (mission, fence, rally) stored on the vehicle per MCU, feasibility checks, mission flow commands, Hold, Takeoff, guided, Orbit, Follow, Offboard and Precision Land modes, four Return types with rally points, polygon and circle fences, jerk-limited trajectories, ROI and payload, terrain following, collision prevention; stages NP1 to NP13; differences from PX4 kept where a binding rule or our own safety addition requires |
| 0056 | Accepted (owner 2026-12-04, with strict simulation tests and every choice documented and changeable): navigation, a vehicle-independent navigator: a module `core-autopilot/src/navigator/` run inside the step every step after supervision, owning home, mission execution, Return, Land at a point, hold/loiter, the mission take-off and the routing of a geofence reaction (detection stays in `core-compliance`, the action in the failsafe, the mode with commands and failsafe); its only output a PX4-like set-point triplet (previous, current, next; position, loiter, takeoff, land, idle; acceptance and loiter radius; local NED and `_1e7` global, no `f64`) that each class reads; class differences through a `NavProfile`, no branch on the class; today's multirotor code moved behind it with bit-identical scenario logs; stages NV1 to NV7 |
| 0055 | Accepted (2026-12-04, the owner: PX4's HITL): hardware in the loop: a real board runs the real firmware, the host runs the physics; the run-time parameter `SYS_HITL` (0 off, 1 HITL, 2 reserved for SIH) read at boot in one image; with 1 the board's sensor drivers and the output driver are not started (outputs at disarmed values) and the sensors are substituted in `platform-hil` behind the IMU device and the existing OxiBus topics, so the core does not change; `common.xml` `HIL_SENSOR`, `HIL_GPS`, `HIL_ACTUATOR_CONTROLS`; the vehicle set up as it flies, no pack refusal; battery simulated on the board, Remote ID check off, mount rotation zero; the board's TIM6 loop is the clock, the host runs ahead by a fixed 5 ms into a jitter buffer (no lock-step); `sim-runner --hil` forwards the ground station; stages HL1 to HL7, SIH later (HL9) |
| 0054 | Proposed: neural networks, an open door in the loop (owner's direction 2026-12-03): Oxipilot provides only the infrastructure and documentation to connect a network, not the use cases; the door is OxiBus (`NN_SNAPSHOT` from the step, `NN_RESULT` from any task, core, NPU driver or MAVLink companion, read as `Inputs::nn_result` with `latest()`, lane from placement, one writer per instance per core); a standard versioned observation vector (at most 64 in, 8 out); bounded ports (monitor, rate feedforward, rate set-point residual, acceleration residual, hover-thrust correction) with hard bounds, slew and maximum age, clamp-slew-blend, decay over 0.1 s, latch on fault, classical path always computed; results logged as inputs so replay is bit-exact; sync, split, async or companion execution within an `[nn]` budget in the MCU table; on one core an own interrupt executor below the I/O executor; window models keep their window in the task; zero cost for a board without NN is a `hotpath`/`size` gate; `core-nn` and `nngen` an optional reference runner; stages NN1, NNa..NNd |
| 0053 | The later vehicle classes' layout (accepted; the classes proposed): rover (boats a rover frame), sub (ROV) and VTOL (multirotor and plane code plus the transition) each get a folder `core-autopilot/src/<class>/`, a feature of its name, a reserved board bit outside `NAMES` (boardlint still refuses it), a `Vehicle` variant and frame table at stage 2, a parameter prefix (`RV_`, `SUB_`, `VT_`); only the skeleton exists until each class's stage 1; stages R1 to R6, S1 to S5, V1 to V5; a checklist for a further class; helicopter and airship candidates; amends 0046 |
| 0052 | Proposed: fixed wing as the second vehicle class and the board and the vehicle described apart: the board file lists its classes (`[board] classes`, absent = multirotor), the build takes one feature per class and the boot refuses an image asking for a class not built; the vehicle stays parameters, no vehicle file (`FRAME_CLASS` only in a build with two classes, `FW_AIRFRAME` choosing an airframe table entry, conventional the default, flying wing and V-tail the next, a new layout one entry plus tests, three trims); the class tag on each parameter group; the plane reuses the allocation and output functions; Manual, then Stabilize, then AltHold, without an airspeed sensor; hand launch; RC loss circles down; own SITL plant, then JSBSim; stages FW1 to FW9; amends 0046 |
| 0051 | Proposed: parameter defaults come from the board file: `[params]` (name = value) compiled into the board's firmware and checked at build (unknown, wrong type, out of range, read-only refused); firmware default < board default < stored value; a Save writes only values that differ from the board's default (record `OXP3`), an `OXP2` value equal to the firmware default follows the board; reset to defaults (param1 = 2) gives the board's values; safety parameters allowed but flagged and listed in the board's bench page; the boot says when board defaults changed since the last Save; OxiDeck shows the board's default; stages BD1 to BD5 |
| 0050 | Proposed: one parameter store (ADR-0034's two slots) over interchangeable media chosen by data: the board file's `[storage.params]` first (FRAM, later NOR), else the MCU table's `[param_store]` internal flash (the H7 gets sectors 15 and 14); a save across a reset when the store shares the code's bank, at once then reset otherwise; format 3 with the medium's program unit written on every medium, format 2 read only; the spare slot erased in the background where the erase does not stall the loop; internal flash allowed on a board with an FRAM; no import after a medium change; stages PS1 to PS5, absorbs ADR-0033 FC5 |
| 0049 | Proposed: no gate, tool or bench script names a board or a chip family; each loops over `boards/*.toml` and `mcu/*.toml`. `h7` folds into `size` (every board against its own regions), `hotpath` gets one baseline per board, `oxiboot` builds every family from the tables (absorbs ADR-0042 OB-E3); stages G1 to G6 |
| 0048 | Accepted: every output gets one function (`OUTn_FUNC`: motors, servos, RC passthrough, peripheral; gimbal, landing gear, parachute, camera wait), per-output disarmed, minimum, maximum and failsafe values and range reversal, protocol and rate per timer group (`OUT_TIMk`), function and protocol at boot only; the core's allocation reaches the pins through the firmware's output table; OxiDeck's Actuators page reads `actuators.json` written at build from the board file; stages AO1 to AO8 |
| 0047 | Accepted: one driver per chip; each measurement (accelerometer, gyro, compass, barometer, temperature) returned separately; the bus an adapter (SPI, I2C, through another chip); a two-die chip two instances; the board file pairs accelerometer and gyro, read in the step with the gyro as trigger; an image compiles the board's own chips plus named external sets probed on external buses; the manifest tier goes; stages DM1 to DM9 |
| 0046 | The project is multirotor only today; plane, rover, VTOL and boat are later classes, each on DL71's build features and its own ADR; until then no code, parameter or board-file field for another class |
| 0045 | A board file's sensor rotation is the chip's placement on its board only; the board's mounting in the vehicle is the user's BRD_ROT and BRD_ROLL_OFF, BRD_PITCH_OFF, BRD_YAW_OFF, applied after it in PX4's order, read at boot; the alignment tool computes in the ground station from ATTITUDE (two poses) |
| 0044 | Proposed: redundant sensors, stage one. Every sensor is read with the id of its board-file key; the core keeps a health state per sensor (time-out, stale value, missed samples), feeds the estimator the one primary chosen by board priority while disarmed, and reports disagreeing IMUs (refusing arming, a warning in flight); no fail-over in flight, no filter per IMU; capacity one per kind unless the `multi-sensor` feature is built |

The ADR files are in the repository: `docs/adr/`.

An ADR is written only for an architectural change (DL300). Every
other decision (scope, order, a choice between two ways of doing a
package, a process rule), and who took it, is one row of the decision log,
pointing at the ADR or book page that carries the reasoning, if any. The
rows are in `docs/decisions/`, one file per hundred ids; `docs/decision-log.md`
is the index and holds the rules for writing a row (DL294).

A working session does not choose ids. It writes its row, the row's index
line and every reference with the placeholder `DL-new`; a branch with more
than one new row gives each a label, `DL-new-<label>` (lower-case letters
and digits, no hyphen: `DL-new-fw5tilt`; a token like `DL-new-fw5-tilt` is
refused by the script and the `docs` gate), the same in the row, the index line and the references. The
coordinator runs `bash tools/ci/dl-assign.sh` on the branch before the
merge: each placeholder row, in order, gets the next free id after the
highest on `origin/main`, the placeholders are replaced in the rows, the
index lines and every file the branch changed, and the rows move to their
hundred's file and section. The `docs` gate accepts placeholders on a
branch when they are consistent and refuses any with `DOCS_FINAL=1`, which
the coordinator sets before the merge. A placeholder written right after a
backtick is the placeholder's name in prose and is never replaced.

Plan conformance: at the start of each work package the relevant ADRs and
the plan are checked, and a deviation is stated **before** code is
written.
