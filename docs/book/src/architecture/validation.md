# Validation: SITL, replay, HIL

Plan §6.5 names four tools. Status:

| Tool | What it proves | Status |
|---|---|---|
| **SITL** (`sim-runner`) | The core flies a physics model, faster than real time, in CI | In use: flight, failsafe, compliance, mission, estimator and watchdog tests; TOML regression scenarios |
| **External simulator** (`oxi-simlink`) | The same core against an independent physics engine | JSBSim gate: the quad's hold and landing, the flying wing's launch detection, Stabilize and AltHold flight (FW7, FW8), and the replay of each bit-exact |
| **Replay** (`replay`) | A logged flight re-runs in the core and gives the same outputs | In use; the log header carries the whole `Config` (ADR-0006) |
| **SIH** (physics on the MCU) | The core on the real MCU without sensors | Not yet (`sim-physics` is already `no_std` for it) |
| **HIL** (`platform-hil`) | Real MCU, host physics over a link | ADR-0055 (PX4's HITL): the parameter `SYS_HITL` 1 in the flight image; the messages are in `oxi-mavlink` (HL1), the platform layer and the firmware switch are not yet written |
| **Comparison with PX4** (outside the repository) | The core's inputs and outputs against PX4's on the same flights, layer by layer, and the same scenarios closed loop | In use since 2026-12-15 (DL479): PX4 SITL with its SIH physics, in `Desktop\oxipilot-compare`; findings come back as fixes in this repository |
| **Bench on hardware** | Drivers, timing, storage on a real board | GEPRC F405; boot bench and step timing reported over MAVLink |

## The plants

The SITL's vehicles are ours, `no_std` and deterministic, in
`sim/vehicles` on the rigid body of `sim/physics`.

- **Multirotors** (`QuadX`): the frame table of every `FRAME_TYPE`
  (`sim_vehicles::frames`, equal to the core's, a test compares them),
  thrust in the square of the motor speed with a first-order lag and a
  command delay, rotor reaction torque, linear drag. Two parameter sets:
  the 2 kg quad X (the default) and the 30 g brushed nano.
- **Planes** (`Plane`, ADR-0052 FW4): lift linear in the angle of attack
  up to the stall angle, then falling over the next 10° towards a flat
  plate's `sin 2α`; drag `cd0 + k·CL²`, CL held at its stall value past
  the stall, with the flat plate's `sin²α` added there; surface moments
  proportional to the deflection and the dynamic pressure; static pitch
  and yaw stability, roll from sideslip, and damping in roll, pitch and
  yaw written without dividing by the airspeed; propeller thrust along
  the nose with a first-order lag, falling linearly with the forward
  airspeed to zero at the pitch speed. Which servo moves what is a
  layout table (`sim_vehicles::plane::airframes`): the core's airframe
  table in plant form, roll, pitch and yaw per unit deflection, one entry
  per `FW_AIRFRAME` (conventional, flying wing, V-tail); a test compares
  every entry with the core's. A new layout is a table entry, a new
  plane a parameter set (`PlaneParams::trainer_1kg`, the 1 kg
  conventional trainer: trimmed glide near 11 m/s at 3°, stall at 14°;
  `flying_wing_800g`: elevons, stall at 12°, weak yaw stability). These
  are rules-of-thumb values, not a measured airframe; JSBSim (FW7) is the
  independent check.

The core is told only what a board tells it: the frame code, or for a
plane `FRAME_CLASS` 1 and the layout's `FW_AIRFRAME`; nothing of the
plant's mass, size or coefficients (ADR-0030).

**Hand launch.** A plane in a scenario (`vehicle = "plane"` or
`"flying_wing"`) starts held still at `initial_alt_m`, so the core arms
and calibrates as in a hand; a `launch` event (`speed_mps`) pushes it
level along its nose to that speed over 0.2 s, which the accelerometer
sees as a real throw (an instant velocity step made the estimator reset
its position), then lets it go. `sim-runner --vehicle plane` (or
`flying-wing`) is the free run: thrown at 12 m/s from `--alt` (20 m by
default), the core disarmed, the surfaces at trim: a glide down. The
quad stays the default.

**Plane checks.** `max_pitch_deg`, `min_pitch_deg`, `max_roll_deg`,
`min_roll_deg` (the true attitude, signed), and for a plane
`max_alpha_deg`, `max_airspeed_mps`, `min_airspeed_mps` (a quad has no
air data: the check has no measurement and fails). The scenarios in
`scenarios/plane/` fly, in Manual, a hand launch at 70 % throttle that
climbs out, a neutral glide from 40 m that settles and lands about 380 m
out at a 1.2 m/s sink, a pitch and a roll stick that move the plane the
demanded way, full pitch-up held that stalls it (the angle of attack far
past 14°, the nose falling through the horizon), and the flying wing's
launch, glide and roll; Stabilize and the plane's failsafes (FW5);
AltHold's hold, climb, sink and turn, its idle-throttle glide, and the
launch detection's throw and no-throw (FW8).

## The external simulator: JSBSim

`sim-runner --external ADDR` serves the core over `oxi-simlink` to an
adapter that owns the physics; `sim/jsbsim/oxi_jsbsim.py` is the JSBSim
one. Two vehicles, each an aircraft file of our own in
`sim/jsbsim/aircraft/`:

- **The quad** (`oxiquad`): the rotors are external forces the adapter
  computes. sim-runner flies the hover profile (5 m in PositionHold, hold,
  land) and `--expect-hover` checks it.
- **The flying wing** (`oxiwing`, ADR-0052 FW7): the FW4 plant's
  `flying_wing_800g` numbers written as a JSBSim aerodynamics file
  (lift and drag tables in the angle of attack with the same stall,
  surface, stability and damping coefficients), the elevons behind a
  25 ms servo lag in the file's flight control, the propeller in the
  adapter (the plant's thrust law). Written from the coefficient form,
  not from any bundled aircraft. Run with `--vehicle flying-wing` on
  sim-runner and `--vehicle wing` on the adapter. The adapter holds the
  wing still and level 1.8 m up (the accelerometer reads gravity only),
  then at 6 s a 0.2 s push carries its weight and throws it level at
  11 m/s, as the FW4 hand. sim-runner's plane profile
  (`sim_runner::external_plane`), the core booted with launch detection
  on (`FW_LAUN_DETCN_ON` 1) and a fence that only warns (a plane is out
  of the quad's 300 m cylinder in under 20 s): arm, Stabilize, 60 %
  throttle at 5.5 s; level; full right roll 14 - 20 s; centred; pitch
  stick 30 % back 24 - 28 s (7.5° nose up); AltHold at 30 s; full back
  pitch stick 40 - 43 s (6 m asked); the transmitter silent from 52 s;
  72 s in all. `--expect-plane` checks on the true state: the motor
  stopped in the hand from 5.6 s to the throw and started within 0.15 s
  of it (FW8), wings level 8 - 14 s (roll within ±5°, pitch -3 .. 10°),
  the bank 16 - 20 s within 35 .. 50° (`FW_R_LIM` 45°), level again
  22 - 24 s, the pitch 25.5 - 28 s within 4.5 .. 10.5°, AltHold entered,
  the height 34 - 40 s within ±1.5 m of the height it was entered at
  and 48 - 52 s 4 .. 8 m above it (FW8), from 62 s Return after the RC
  loss, climbing on a right-hand circle banked 5 .. 50° (`FW_R_LIM` 45°;
  ADR-0060), never below 0.3 m after the throw (DL420, DL427).

The `jsbsim` gate runs both and replays each log with tolerance 0
(`target/jsbsim.oxl`, `target/jsbsim_wing.oxl`). JSBSim's wing and the FW4
plant share their numbers but not their code: the integration, the
atmosphere, the axes of lift and drag, the servo lag and the hand are
JSBSim's or the adapter's, so a controller that only flies because of a
quirk of our plant shows here.

## Comparison with PX4 SITL

The core is held against PX4 itself, not only against a physics model.
The harness lives outside this repository, in a folder of its own
(`Desktop\oxipilot-compare` on the owner's machine), so nothing it builds
or writes touches the project's files; it reads the core's crates by
path and builds into its own target folder (DL479).

- **PX4** is built from source as SITL (`px4_sitl_default`) in WSL 2
  (Ubuntu 24.04) and flown with its SIH physics, no Gazebo. PX4 runs as
  a black box: only its logs, its message definitions and its parameter
  metadata are read (the reads are in `docs/clean-room-policy.md`).
- **Open loop.** A ULog reader written for the harness takes the IMU,
  barometer, magnetometer, GNSS, battery and commands PX4 saw and feeds
  them to `Autopilot::step`. The estimator is compared against SIH's
  truth and against EKF2; each control layer (attitude, rate, mixer) is
  given PX4's own state and set points, so a difference belongs to that
  layer alone; mode and failsafe decisions are compared by time.
- **Closed loop.** The same scenario flies on our plant, matched to SIH's
  vehicle (mass, inertia, arms, thrust, drag, motor lag) and to the
  sensor noise measured in SIH's log, with PX4's commands, wind, offsets
  and injected failures replayed at the same times.
- **Scope.** Every vehicle class PX4's SIH has (quad, hex, airplane,
  tailsitter, standard VTOL, rover); the classes this project has not
  built yet keep PX4's logs as reference curves. Conditions: wind and
  gusts, sensor noise and bias, GNSS loss and 2D fixes, compass
  interference and a frozen compass, barometer drift, RC loss, low
  battery, fence breach, missions. Each board's build configuration
  (state set, loop rate, compiled functions) is run as its own case.
- **What comes back.** A confirmed bug becomes a fix here, with its own
  decision row and tests; a deliberate difference from PX4 is recorded
  as a decision. A closed-loop result rests on our plant matching SIH,
  so a finding that only shows there is confirmed in HIL before it is
  called settled.

## Determinism

Everything random in the core comes from one seed in `Config`
(ADR-0006); time is an argument; there is no global state. So the same
`Config` and the same `Inputs` give the same `Outputs`, which is what
replay checks with a tolerance of zero.

## What a result is allowed to say

A tool reports only what it looked at.

**A scenario run** (`sim-runner --scenario`) ends in one of three:
passed (exit 0), failed (1), invalid (2).

- **Every number finite, always** (DL255). After each step the runner
  looks at the motor and servo commands and at the plant's position,
  velocity, body rate and attitude. One value that is `NaN` or infinite
  stops the run and fails it (`[FAILED] every number finite`), whatever
  the scenario asserts: the plant reads a `NaN` command as zero. A `NaN`
  sample inside a `max_*` or `min_*` check fails that check; it used to
  be dropped by `f32::max`.
- **No evidence is not a pass** (DL256). A run is **invalid** when the
  scenario has no check, when a check's window held no step (`[NO
  EVIDENCE]`), or when an event was never applied. A file is refused at
  load when an event sits at or after `duration_s` (the last step is one
  period earlier) or a window starts there. A check with
  `after_touchdown_s` still fails without a touchdown: the missing
  touchdown is the failure.
- **Checks that only say "nothing bad happened"** (`events ... max = 0`,
  `no_touchdown`, an upper bound, `mode == Disarmed` at the end) also
  hold for a vehicle that never armed. A scenario needs a check its
  events must cause: an event with `min`, a height with `min` before the
  fault, a motor command with `min`. The survey
  `cargo test --release -p sim-runner evidence_survey -- --ignored --nocapture`
  lists the scenarios that still pass with none of their events applied;
  it listed five on 2026-11-26 and lists none now (DL257). It is a
  survey, not a gate: a scenario may pass it and still miss the evidence
  for one of its events.

**Replay** stops and reports instead of stepping on when the log is not
every step of one boot, and tells erased flash from damage
([log and replay](../subsystems/log-and-replay.md)).

**On another chip.** `extras/esp32-sih` runs the core with the simulated
vehicle in lockstep, as `sim-runner` does but with no `std` and no
allocation, on an ESP32 (Xtensa LX6), a chip the project has no board
for. The flight is one ground-station take-off to 2 m, a hover and a
landing; `cargo test` in that folder runs it on the host and the board
prints the same report on its serial port, so the heights, the
touchdown, the final mode and a sum of every motor command compare line
by line, beside the time of each step on that chip. The flight is two
halves, the plant (sensor models, physics) and the pilot (the core), that
exchange one plain message each way per step: on the chip they run on one
core, then on its two cores over `oxi-bus` `Smp` topics (the lane's first
run on silicon, ADR-0031), then with the pilot paced at a fixed tick as a
flight controller, and every run gives the host's flight bit for bit.
With the step's hot path placed in the chip's internal RAM by a linker
file (no source change) the paced run is a real 1 kHz loop. It
is a portability check outside the workspace and the gates (DL361); its
README has the commands and the bench numbers.

Not covered yet (audit plan J.2, J.3): sensor delay and phase, a
degraded GNSS fix, and checks on the estimate's height and attitude
error.
