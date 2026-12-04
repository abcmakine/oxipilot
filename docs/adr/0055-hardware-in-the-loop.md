<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0055: Hardware in the loop: the real board, host physics, no motor output

**Status:** Accepted (2026-12-04) by the owner: HITL is PX4's
equivalent (decision-log row DL-new). Proposed 2026-12-03 by a worker
session for the coordinator (DL399), kept for later the same day with a
vehicle profile as an option (DL400); the owner's decision of
2026-12-04 answers section 10 with PX4's choices and replaces the build
feature, the two profiles and the pack refusal of that proposal (section
11). Section 12 compares the result with PX4 row by row. Builds on ADR-0002 (the loop
outside the executor), ADR-0003 (the core sees no hardware), ADR-0010
(the HAL surface), ADR-0026 (the step's machine code), ADR-0031 (OxiBus)
and ADR-0049 (gates over every board file). Fills the placeholder crate
`crates/platform-hil`.

## 1. Context

The validation tools (book `architecture/validation.md`) cover the core
on the host (SITL, the external simulator, replay) and the board on the
bench (drivers, timing, storage). Between the two there is a gap: the
core has never flown on the real MCU. A bench board sits still on the
desk, so everything that needs flight stays unseen on real hardware:
take-off, the arming and mode state machine under real timing, the
failsafes, the log stream while the vehicle moves, and the ports that
only act in the air.

The neural-network door (ADR-0054, draft PR 160) showed the gap on
2026-12-03. On the Cube Orange the door was seen in shadow mode, with the
on-board runner and with a companion over USB. Active mode was seen only
in the SITL: an armed board on the ground keeps an active port in
`standby`, so the bench cannot show it. The same holds for any behaviour
that depends on being airborne.

Hardware in the loop (HIL) closes the gap:

- a real board (first the Cube Orange, H743) runs the real firmware;
- the physics and the sensor models run on the PC (`sim/*`, the models
  `sim-runner` already uses);
- simulated IMU, barometer, magnetometer and GNSS samples go to the board
  over USB as MAVLink, and the board's motor commands come back and drive
  the physics;
- no motor spins.

`sim-runner --external` (`sim/runner/src/external.rs`, `oxi-simlink`) is
the opposite arrangement: there the core runs on the host and an external
simulator (JSBSim) is the remote side, in lockstep, with time owned by
the simulator. HIL keeps the core on the board and the clock on the
board.

PX4 has the same tool under the name HITL (clean-room log 2026-12-03):
a run-time parameter, `SYS_HITL`, chosen before boot, makes the start-up
script skip the board's sensor drivers and start a simulated output
module in place of the real PWM/DShot outputs; the MAVLink receiver
accepts `HIL_SENSOR`, `HIL_GPS` and `HIL_STATE_QUATERNION` only while
HIL is enabled on that link; the outputs go back as
`HIL_ACTUATOR_CONTROLS`, with the heartbeat's `MAV_MODE_FLAG_HIL_ENABLED`
set.

## 2. Decision: where the sensor substitution lives

**In the HIL platform layer, `crates/platform-hil`, filling the same
places the real drivers fill.** The core sees `Inputs` as it does today
and knows nothing (ADR-0003). The same image serves both: what changes
with `SYS_HITL` 1 (section 4.1) is which tasks the start-up starts and
which source the IMU device reads, both chosen once at boot.

Today the firmware feeds the step from two kinds of source (`TIM6_DAC`
in `crates/firmware/src/main.rs`):

- **The IMU is read inside the step**, by the device object `c.imu`
  (type `ImuDev`), with `imu.read(t)` returning a sample or
  `DataNotReady`.
- **Everything else arrives on OxiBus topics** published by I/O tasks:
  `BARO`, `mag::SAMPLE`, `gnss::FIX`, `battery::SAMPLE`, `rc::FRAME`.
  The step takes a value only when the topic's count moved.
- **The outputs leave on a topic too**: `OUTPUTS.publish(o)` after every
  step, besides the motor segment `Motors::update`.

So the substitution is:

| Source today | With `SYS_HITL` 1 |
|---|---|
| `ImuDev`, the board's IMU driver | not started; `platform_hil::Imu`, chosen at boot and read out of line of the step (section 8): same `read(t) -> Result<ImuSample, DriverError>`, reading a stamped ring that the HIL link fills (section 5) |
| baro, mag, GNSS tasks (`setup_baro`, the mag and GNSS tasks) | not started; the HIL link task publishes `BARO`, `mag::SAMPLE`, `gnss::FIX` with the same types |
| the ADC battery monitor into `battery::SAMPLE` | the battery simulated on the board (`platform-hil`, section 4.5) into `battery::SAMPLE`; the real monitor does not feed the topic |
| `motors::Motors` (DShot, PWM, bidirectional capture, ESC link) | not started; held at its disarmed values (section 4.2) |
| `rc::FRAME` from the board's receiver | unchanged: a real receiver, or `MANUAL_CONTROL` from the ground station |

Why the platform layer and not a "HIL driver" chosen in the board file
(ADR-0047's driver per chip):

- A driver is a chip on a bus. The HIL data comes from the link, not
  from a bus, and a board file describes hardware. A `type = "hil"` in
  `boards/cube-orange.toml` would make a hardware description select a
  simulated vehicle, and a wrong file on a real vehicle would feed it
  simulated data.
- The platform layer is where ADR-0003 puts "who fills `Inputs`": SITL,
  SIH, HIL and flight differ only there. The placeholder crate already
  carries this name and purpose.
- The topics are OxiBus topics (ADR-0031): one writer each. With
  `SYS_HITL` 1 the real driver task for a topic is not started, so the HIL link
  task is that topic's only writer and `boardlint --statics` sees one
  writer, as today.

`platform-hil` is `no_std`, has no allocation and no `unsafe`
(`#![forbid(unsafe_code)]`), and depends on `core-types` and
`oxi-mavlink` only. It holds the frame-to-sample mapping, the IMU ring,
the frame filter (section 4.3), the battery simulator and the counters,
all host-tested. The firmware owns the
statics and the task (as for every topic, `tasks.toml`).

The board's mount rotation is not exercised: the host sends body-frame
(FRD) samples, as `HIL_SENSOR` defines them, and the board uses the
identity mount while `SYS_HITL` is 1 (section 4.5).

## 3. Decision: the message contract

**MAVLink 2 `common.xml` messages, the ones PX4's simulators speak; no
dialect of our own.**

| Direction | Message (id) | Use |
|---|---|---|
| host → board | `HIL_SENSOR` (107) | IMU every step; baro, mag, temperature at their own rates, flagged in `fields_updated`; `time_usec` is the **board time** the sample belongs to |
| host → board | `HIL_GPS` (113) | the GNSS fix at its rate (5 or 10 Hz), integer `lat`/`lon` in 1e-7 degree, `alt` in mm (no `f64`, as the core) |
| board → host | `HIL_ACTUATOR_CONTROLS` (93) | the core's motor and servo commands, every step, `time_usec` = the step's board time; `mode` carries the armed flag |
| board → host | `HEARTBEAT` | `base_mode` with `MAV_MODE_FLAG_HIL_ENABLED` (32) set while `SYS_HITL` is 1 |

Why `common.xml`:

- **Other tools speak it.** PX4's simulator interface (jMAVSim, Gazebo
  Classic's MAVLink plugin, and third-party simulators written for PX4
  HITL) sends exactly these messages. A developer who has one of them
  can try it against our board without a new adapter. A dialect of our
  own would be spoken by `sim-runner` alone.
- **QGroundControl and OxiDeck are not sources** of these messages; they
  connect beside the simulator as ground stations (section 5.4). A
  ground station that knows the heartbeat flag can show "HIL".
- **ArduPilot** dropped its HIL support and uses its own SITL interfaces
  (prior knowledge, no source read); it offers no contract to follow.
- The fields are enough for the core's inputs: specific force, body
  rate, field in gauss, pressure in hPa, temperature, a full GNSS fix
  with NED velocity and an optional yaw.

What the contract does not carry, and how it is handled:

- **Sensor flags** (`ImuSample::gyro_clipped`, `accel_clipped`, ADR-0010
  HL1/HL2): the HIL source sets them false, as the simulator's IMU never
  clips. A clipping scenario stays a SITL scenario.
- **The truth** (`HIL_STATE_QUATERNION`) is not sent: the board never
  needs it, and the checks run on the host, which has it.
- **Several instances** (two IMUs, two compasses) use the `id` field of
  `HIL_SENSOR` and `HIL_GPS`; the first stages send one of each.

The battery is not on the link: it is simulated on the board (section
4.5).

`oxi-mavlink` is hand-written; the three messages are added with their
`CRC_EXTRA` (HL1, `crates/mavlink/src/hil.rs`), tested against frames
laid out by hand. The parser validates them with the crate feature
`hil`, which every image turns on from HL4; with `SYS_HITL` 0 the link
drops them (section 4.3).

## 4. Decision: safety

### 4.1 A run-time parameter, `SYS_HITL`, in one image

**HIL is switched on by the parameter `SYS_HITL`, read once at boot, in
the same image that flies** (PX4's `SYS_HITL`; the owner, 2026-12-04).

| `SYS_HITL` | Meaning |
|---|---|
| 0 (default) | Flight: the board's sensor drivers and outputs start as today; every HIL frame is dropped (4.3) |
| 1 | HITL: the sensors come from the simulator over USB, the real outputs stay off (4.2), the commands go back as `HIL_ACTUATOR_CONTROLS` |
| 2 | Reserved for SIH (physics on the MCU), a later stage (HL9); until then the range is 0..1 and 2 is refused as out of range |

- **Read at boot.** A change takes effect after a reboot, as PX4's
  start-up reads it; the parameter page marks it so. The step never sees
  the value change while it runs.
- **One image.** There is no HIL build and no HIL artefact: the image
  seen in HIL is, byte for byte, the image that flies, and a simulator
  written for PX4's HITL follows the same procedure on our board.
- **A stale value fails to the safe side.** `SYS_HITL` 1 on a vehicle
  without a simulator gives no IMU and no outputs: the core refuses to
  arm (no IMU sample) and no motor pin is driven. `SYS_HITL` 0 on a HIL
  bench (a parameter reset) starts the real drivers and outputs, which
  is flight: the procedure's first line is to remove the propellers, as
  PX4's guide says.

### 4.2 The real motor outputs stay off (the critical rule)

**With `SYS_HITL` 1 the output driver is not started and the outputs
stay at their disarmed values**, as PX4 does.

1. **Not started.** The start-up does not start `motors` (DShot, PWM),
   `bdshot` (the capture) or `escid` (the ESC link session, which owns
   the motor lines). The motor timers and their DMA are never configured;
   the pins stay in their reset state (analog input on the STM32
   families), so an ESC sees no signal and never arms, with or without
   propellers.
2. **Held disarmed.** The motor segment the loop owns is built in its
   disarmed state and is not updated in HITL; nothing in the HIL path
   writes a value to it.
3. **The outputs leave only as data.** The core's `Outputs` are on
   `OUTPUTS` already; the HIL link task reads that topic and sends
   `HIL_ACTUATOR_CONTROLS`. No HIL code writes to a peripheral.
4. **Seen.** A host test of the start-up decision holds that `SYS_HITL`
   1 starts no output driver; the HL4 bench check (coordinator) sees no
   signal on the motor pins with `SYS_HITL` 1.

The output driver stays in the image (4.1), so this rule rests on the
start-up decision and its test, not on the binary; PX4 rests on the
same.

### 4.3 With HIL off, HIL sensor messages are never taken

With `SYS_HITL` 0 the link drops every `HIL_SENSOR` and `HIL_GPS` frame
before it reaches a topic, and counts them; the board's sensors are the
only writers of their topics (ADR-0031). With `SYS_HITL` 1 HIL frames
are taken only on the USB link (the radio's serial link never carries
them), only from the simulator's system id, and only after the first
`HIL_SENSOR` with the reset bit (bit 31 of `fields_updated`).

### 4.4 The set-up: the vehicle as it flies

PX4's set-up: the flight controller stays in the airframe, wired as it
flies, and the vehicle is on the bench as if live, with the receiver,
the radio, the GNSS and the power path in place. A board alone on a desk
on USB is the same image and the same parameter with fewer things
connected, not a separate profile.

- **No pack refusal.** PX4 has none; a pack and powered ESCs may be
  connected. The ESCs see no signal (4.2). The guide (HL6) begins with:
  remove the propellers.
- **The other peripherals run as in flight**: the receiver, the
  telemetry radio, the OSD, the buzzer. The board's sensor drivers (IMU,
  baro, mag, GNSS) are not started, as PX4 skips them, so the HIL link
  task is the only writer of their topics.

### 4.5 What else HITL changes on the board

- **The battery is simulated on the board** (PX4's battery simulator):
  a small model in `platform-hil` drains a pack from full with the
  commanded thrust and publishes `battery::SAMPLE`; the board's power
  monitor does not feed the topic. The battery input is never unknown
  (the NN ports refuse an unknown battery as out of distribution,
  ADR-0054 section 18) and the battery failsafes can be flown. Its
  parameters are settled in HL3. The host sends no `BATTERY_STATUS`.
- **The Remote ID arming check is off** while `SYS_HITL` is 1 (PX4's
  default), whatever `RID_REQUIRED` holds; the stored value does not
  change.
- **The mount rotation is zero**: the simulator sends body-frame (FRD)
  samples, as `HIL_SENSOR` defines them, and the board's rotation is not
  applied while `SYS_HITL` is 1; the stored rotation does not change.

### 4.6 What the board says

- **The boot line** (the first status text after boot, and the boot
  bench line) with `SYS_HITL` 1: `HIL: motors off, sensors from USB` (34
  bytes, under the 50-byte limit), then every 10 s in the status slots
  so a ground station that connects late sees it.
- **The heartbeat** has `MAV_MODE_FLAG_HIL_ENABLED` (32) set from the
  first frame while `SYS_HITL` is 1.
- **The log** (ADR-0006) carries the parameter table in its header
  (DL414), `SYS_HITL` among them, so a HIL log is never read as a flight
  log; `logdec` and `replay` say so.
- **OxiDeck** may show a HIL banner from the heartbeat flag (optional,
  separate repository); PX4's ground station shows nothing HIL-specific.

## 5. Decision: timing

### 5.1 The board's TIM6 loop is the clock

The control interrupt runs at the board's loop rate on its own timer, as
in flight (ADR-0002). It never waits for USB. Every time in the HIL
contract is board time: the step's `t` in `HIL_ACTUATOR_CONTROLS`, the
target `t` in `HIL_SENSOR` and `HIL_GPS`. The host follows the board;
the PC's own clock only paces when the host sends. Drift between the two
crystals does not matter, because the host never compares them.

### 5.2 Fixed delay with a jitter buffer, not lock-step

**The host runs ahead of the board by a fixed delay `D`.** Lock-step is
refused for the board side.

- The host keeps its plant at `t_b + D`, where `t_b` is the newest board
  time it has received in `HIL_ACTUATOR_CONTROLS`. It integrates with
  that newest command held (zero-order hold) and sends the samples for
  each board step up to `t_b + D`, stamped with their board time.
- The board keeps the IMU samples in a small ring (`platform_hil::Imu`,
  16 entries). Each step takes the newest sample stamped at or before
  its `t` and drops older ones; a sample stamped later waits. Baro, mag,
  GNSS and battery are published when they arrive, as their real tasks
  publish when a reading is ready; their age is within `D`, as a real
  sensor's latency is.
- **The cost of `D`** is an extra transport delay of `D` on the actuator
  path, as if the motors answered `D` later. With `D` = 5 ms against a
  motor time constant of 20 to 50 ms the loop is slightly slower, not
  different; the SITL can run the same flight with the same added delay
  as its reference (HL2).

Why not lock-step: in lock-step the board would wait for each sample
before its step. Then the USB link becomes the clock, the control
interrupt waits on I/O (ADR-0002 forbids it), and the step's timing on
the real MCU, the thing HIL is for, is lost. Lock-step is what SITL and
`--external` already give.

### 5.3 When USB data is late

ADR-0054 section 9 measured the USB companion: about 1 ms for USB
itself, a few ms of round trip through a desktop OS, with occasional
spikes above 10 ms.

- **Late within `D`:** absorbed by the ring; the board sees nothing.
- **Late beyond `D`:** the ring runs dry. The step gets
  `DataNotReady`, as from a real IMU that is not ready, and carries on
  with what the core does then. Past the core's own timeout this is an
  IMU loss, and the core does what it does in flight. HIL does not mask
  it.
- **Counted, not hidden.** `platform-hil` counts the dry steps, the
  longest dry run and the dropped samples; they are on the status line
  and in the log. The host reads them back and marks a run **invalid**
  (exit 2, book `architecture/validation.md`, "No evidence is not a
  pass") when the ring ran dry more often than the run allows (default:
  any dry run longer than 2 steps). Such a run measured the PC, not the
  board.
- **`D` is chosen on the host** (`--hil-delay-ms`, default 5) and the
  board does not know it. A host with a real-time kernel can lower it.

### 5.4 The sim side: a new mode, `sim-runner --hil`

`--external` stays as it is: there the core is on the host. HIL is a new
mode with the roles reversed:

```text
sim-runner --hil PORT [--gcs ADDR] [--hil-delay-ms D] [--scenario FILE] [--log FILE]
```

- **The plant without the pilot.** `Sim` today samples the sensors,
  calls `Autopilot::step` and feeds the motors to the plant in one call.
  HL2 splits it into the plant half (vehicle, physics, sensor models,
  battery, wind, the scenario's fault events) and the pilot half, joined
  by one plain message each way, as `extras/esp32-sih` already does
  (book `architecture/validation.md`, "On another chip"). SITL keeps
  calling both halves in lockstep; HIL puts the pilot on the board.
- **The port.** A USB CDC port opens as a file on Windows (`\\.\COMn`)
  and on Linux (`/dev/ttyACMn`) with `std` alone; no new crate.
- **The ground station shares the port** through the runner: every
  frame that is not a HIL frame is forwarded to `--gcs` (UDP, as
  `--mavlink`, OxiDeck or QGroundControl at `127.0.0.1:14550`) and back.
  One program owns the port.
- **The checks** run on the host's truth, as in a scenario run. The
  scenario's events that act on the vehicle (wind, GNSS loss, a sensor
  fault) act on the host's models; those that act on the core (a
  command, a parameter) go to the board as `COMMAND_LONG` or
  `PARAM_SET`.
- **The host log** holds the truth and the samples sent, stamped in
  board time, beside the board's own input-complete log.

## 6. What HIL proves, and what it does not

**It proves, on the real MCU:**

- the step: the same core compiled for the MCU, its FPU and its compiler
  flags, giving the same outputs as on the host. The board's HIL log
  replays on the host bit for bit (`replay`, tolerance zero), which is
  the strongest single check HIL gives;
- the scheduling: the control interrupt, the I/O tasks and their
  priorities, the load and the worst step while the vehicle flies and
  the link is busy;
- the link: MAVLink at the rates flight produces, the ground station
  beside a stream of sensor and actuator frames, parameters and commands
  in the air;
- the logging: the log stream (on the Cube over USB, ADR-0028) while the
  vehicle moves, and its completeness;
- the state machines that need flight: arming, take-off, the modes, the
  failsafes, landing and disarm, with real timing;
- the active neural-network ports (ADR-0054), the on-board runner and,
  sharing the USB link, a companion;
- the real RC path, when a receiver is connected.

**It does not prove:**

- the sensor drivers, their buses, their timing and their faults: the
  IMU read becomes a ring read, so **the HIL step is shorter than the
  flight step** by the IMU's bus time. Step timing from HIL is not a
  flight figure; the `hotpath` gate and the bench measure the real one;
- the GNSS receiver's parser and its UART (the fix arrives decoded);
- the motors, the ESCs, DShot and its replies, the output timers;
- vibration, power, magnetic interference, temperature on a real airframe;
- the board's mount rotation (section 4.5);
- the real battery and power path (the battery is simulated, 4.5);
- the physics: it is the SITL's, with the SITL's limits.

## 7. Stages

Each stage is one PR, gates run locally, the coordinator merges. A stage
that runs on a board is seen on the board before it merges (DL303).

| Stage | Area and files | Done when | Gates |
|---|---|---|---|
| HL1: the messages | Protocols: `crates/mavlink` (`hil.rs`) | `HIL_SENSOR`, `HIL_GPS`, `HIL_ACTUATOR_CONTROLS` encode and decode, tested against frames laid out by hand and `CRC_EXTRA` computed from the definitions; `mode_flag::HIL_ENABLED`; the parser validates them only with the crate feature `hil`, so no image moves before HL4 | `protocols` (`nostd`, `loom` and `quick`) |
| HL2: the plant on its own | Simulation: `sim/runner` (the plant/pilot split, the HIL wire mapping, the delay and the ring as a host model) | an in-process loopback (the core on the host behind encoded HIL frames, with `D` and jitter injected) flies the hover profile and matches the SITL with the same added delay; every scenario still passes | `quick`, then `scenarios`, `jsbsim` |
| HL3: the platform layer | Firmware and platform: `crates/platform-hil` | the IMU ring, the frame-to-sample mapping, the frame filter of 4.3 (`SYS_HITL` 0 drops, USB only, system id, reset bit), the battery simulator and the counters, host-tested (late, dry, early, reset, wrong system id, HIL off) | `firmware` (`size`, `hotpath` unchanged: nothing uses the crate yet) |
| HL4: `SYS_HITL` on the board | Core (`SYS_HITL` in its group, `paramgen`; the Remote ID check and the mount rotation off with it); Firmware: `crates/firmware` (the start-up decision, the IMU source chosen at boot with the HIL read out of line, the link task, the boot line and heartbeat flag, `oxi-mavlink/hil` on, `tasks.toml`) | with `SYS_HITL` 0 every board behaves as before (bench: drivers and outputs as today); a host test holds that 1 starts no output driver; `size` within every region and `hotpath` accepted once with the reason of section 8. Bench (coordinator): the Cube with `SYS_HITL` 1 shows the boot line and the heartbeat flag, and its motor pins carry no signal | `core`, `firmware` |
| HL5: the first closed loop | Simulation: `sim-runner --hil PORT --gcs ADDR` | Bench (coordinator, Cube, `SYS_HITL` 1, propellers off): arm, take-off to 2 m from the ground station, hover 30 s, land, disarm; dry steps counted; the board's log replays on the host bit for bit | `quick`, `scenarios` |
| HL6: scenarios, the NN door, the guide | Simulation (`--hil --scenario`); Docs: book `architecture/validation.md` row, a new guide `guides/hil.md` (propellers off, `SYS_HITL` 1, reboot, start the simulator) | a set of scenarios passes on the Cube; the NN hover port seen active in the air on the board (ADR-0054) | `quick`, `scenarios`; `docs` |
| HL7 (optional): other boards | Firmware and Boards | the GEPRC F405 (USB full speed, smaller RAM) runs HL5; the budget measured | `firmware` |
| HL8 | merged into the base set-up | DL400's vehicle profile is how every HITL run is set up now (4.4); the id is not reused | - |
| HL9 (later, own decision): SIH | Core and Firmware | `SYS_HITL` 2: the plant on the MCU, no link; needs its own decision row and budget before any code | - |

## 8. Gates: the HIL path is in every image

With a parameter the HIL code (`platform-hil`, the link's HIL handling,
the battery simulator) is linked into every image; there is no HIL
build.

- **`size`** builds every board's image as today. Its figures move once,
  in HL4, when the firmware links the HIL path; the move is accepted if
  every board stays within its regions, and HL4's notes in this ADR give
  the growth per board.
- **`hotpath`**: HL4 moves the step's machine code by one branch on a
  flag set at boot, around the IMU read and the motor update. The HIL
  read (the ring) is a function kept out of line of the step (ADR-0026:
  plain index loops, no inlining into the step), so the flight path's
  instructions are those of today plus the branch. HL4 accepts the
  baselines once with `HOTPATH_WRITE=1` and the reason
  `ADR-0055 HL4: SYS_HITL branch`; a later HIL change that moves the
  step's code beyond that needs its own reason. A HITL step is not a
  flight step (section 6), so no HITL timing is a baseline.
- **`boardlint --statics`**: the HIL statics are ordinary statics listed
  in `tasks.toml`; none is feature-only.
- **`unsafe`**: `platform-hil` has none.

## 9. Consequences

- The core runs in the air on the real MCU before any propeller turns;
  the first real flight starts from a step, a link and a log already
  seen flying.
- No extra image: the image tested in HIL is the image that flies. The
  price is the HIL path's flash in every image and one boot-flag branch
  in the step (section 8).
- The motor rule rests on the start-up decision and its test (4.2), as in
  PX4, not on code being absent.
- `sim-runner` gets a plant/pilot split that SITL also uses.
- The USB link carries about 77 KB/s of `HIL_SENSOR` in and 93 KB/s of
  `HIL_ACTUATOR_CONTROLS` out at a 1 kHz loop, beside telemetry and the
  log stream; HL5 measures what the Cube sustains, and the F405 in HL7.
- A HIL step is shorter than a flight step; every timing figure from HIL
  says so.

## 10. Questions answered by the owner (2026-12-04)

The owner decided that HITL is PX4's equivalent; each question takes
PX4's answer.

1. **Build feature or parameter:** the parameter `SYS_HITL` (0 off, 1
   HITL, 2 reserved for SIH) in one image (4.1).
2. **The default delay `D`:** 5 ms; real time, no lock-step; no
   real-time host kernel is expected (5.2, 5.3).
3. **The simulated battery:** on the board, as PX4 (4.5); the host sends
   no `BATTERY_STATUS`.
4. **Remote ID in HIL:** its arming check is off while `SYS_HITL` is 1
   (4.5).
5. **OxiDeck:** a HIL banner from the heartbeat flag is optional (4.6);
   a start button is not planned.
6. **The mount rotation:** zero in HITL; the simulator sends body frame
   (4.5).
7. **The ground station's way in:** forwarding through the simulator,
   `sim-runner` (5.4).
8. **The refusal threshold for a pack:** none; there is no refusal (4.4).
9. **The vehicle profile:** it is the set-up (4.4); separate profiles are
   dropped, and with them HL8. A variant where the motors follow the
   simulation is still not part of this ADR.

## 11. Alternatives and why they were rejected

- **A build feature `hil` with no output driver compiled** (this ADR's
  first proposal, 2026-12-03). Stricter on paper, but a second image per
  board to build, load and keep apart from the release, and the image
  seen in HIL would not be the one that flies. Rejected by the owner
  (2026-12-04): PX4 parity and one image.
- **A board profile and a vehicle profile with a pack refusal**
  (2026-12-03). PX4 has one set-up and no refusal; the ESCs see no
  signal either way (4.2), and the procedure removes the propellers.
- **The host's pack model in `BATTERY_STATUS`.** PX4 simulates the
  battery on the board; one source fewer on the link.
- **A HIL driver chosen in the board file.** Makes a hardware
  description mean a simulated vehicle; section 2.
- **Lock-step with the board waiting.** Makes USB the clock and
  contradicts ADR-0002; section 5.2.
- **Our own dialect.** Spoken only by `sim-runner`; `common.xml` already
  has the messages and other simulators speak them; section 3.
- **SIH (physics on the MCU) instead of HIL.** Not instead: kept as
  `SYS_HITL` 2 for a later stage (HL9). HIL comes first because the
  plant already exists on the host and the board's budget is untouched.
- **Raw sensor bytes (feeding the drivers simulated register reads).**
  Would exercise the drivers, but needs a simulated chip per driver and
  bus timing over USB that a desktop OS cannot give.

## 12. Comparison with PX4

PX4 here means its HITL as its user guide and sources describe it; the
reads are logged in `docs/clean-room-policy.md` (2026-12-03). Since the
owner's decision of 2026-12-04 every row is parity or a stated
difference.

| Topic | PX4 | This ADR | Parity or difference |
|---|---|---|---|
| How HIL is switched on | `SYS_HITL` on the flight firmware, read at start-up | `SYS_HITL` 0/1, read at boot, one image (4.1) | Parity |
| The set-up | The flight controller in the vehicle, wired as it flies | The same; a desk board on USB is a case of it (4.4) | Parity |
| Motor outputs | Real output driver not started, outputs at disarmed values | The same (4.2) | Parity |
| Sensor drivers | Skipped; the simulator's messages fill the sensor topics | The same; the HIL link task is the topics' only writer (2) | Parity |
| HIL frames with HIL off | Accepted only while HIL is on for the link | Dropped with `SYS_HITL` 0; with 1 only on USB, from the simulator's system id, after the reset bit (4.3) | Difference: our filter is narrower |
| Timing | Real time, no lock-step (lock-step is SITL's) | The same; the host runs ahead by a fixed `D` = 5 ms into a ring (5.2) | Parity; the margin `D` is our stated addition |
| Messages | `HIL_SENSOR`, `HIL_GPS`, `HIL_ACTUATOR_CONTROLS` | The same (3) | Parity |
| Battery | Simulated on the board | Simulated on the board (4.5) | Parity |
| Remote ID | Its arming check off | Off while `SYS_HITL` is 1 (4.5) | Parity |
| Mount rotation | Zero; the simulator sends body frame | The same (4.5) | Parity |
| Ground station | Connects through the simulator, which forwards | `sim-runner` forwards (5.4) | Parity |
| A pack connected | No refusal; the guide says remove the propellers | The same (4.4) | Parity |
| Ground station display | No HIL-specific view | An optional OxiDeck banner from the heartbeat flag (4.6) | Difference: optional extra |
| Simulator | jMAVSim, Gazebo Classic and third-party ones | `sim-runner --hil` (5.4); the others can speak the same messages | Difference: our own plant, same contract |
| Physics on the MCU | SIH (`SYS_HITL` 2) | Value 2 reserved, a later stage (HL9) | Difference: not yet |
