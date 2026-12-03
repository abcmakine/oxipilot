<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0055: Hardware in the loop: the real board, host physics, no motor output

**Status:** Proposed (2026-12-03), by a worker session for the
coordinator; decision-log row DL-new. Docs only, no code. The owner
decides the open questions in section 10. The owner (2026-12-03):
kept as a decision for later, not coded for now; the vehicle profile
(section 4.5) stays in it as an option. Section 12 compares the plan
with PX4 for when the topic is taken up again. Builds on ADR-0002 (the loop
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
and knows nothing (ADR-0003). The firmware's control interrupt keeps its
source text; what changes in a HIL image is which types and which tasks
the build puts behind the names it uses.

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

| Source today | In a HIL image |
|---|---|
| `ImuDev`, the board's IMU driver | `platform_hil::Imu`: same `read(t) -> Result<ImuSample, DriverError>`, reading a stamped ring that the HIL link fills (section 5) |
| baro, mag, GNSS tasks (`setup_baro`, the mag and GNSS tasks) | not started; the HIL link task publishes `BARO`, `mag::SAMPLE`, `gnss::FIX` with the same types |
| the ADC battery monitor into `battery::SAMPLE` | the host's simulated pack into `battery::SAMPLE`; the real monitor feeds only the HIL guard (section 4.4) |
| `motors::Motors` (DShot, PWM, bidirectional capture, ESC link) | not compiled; a stand-in whose `update` does nothing (section 4.2) |
| `rc::FRAME` from the board's receiver | unchanged: a real receiver, or `MANUAL_CONTROL` from the ground station |

Why the platform layer and not a "HIL driver" chosen in the board file
(ADR-0047's driver per chip):

- A driver is a chip on a bus. The HIL data comes from the link, not
  from a bus, and a board file describes hardware. A `type = "hil"` in
  `boards/cube-orange.toml` would make one board file mean two images, and
  a wrong file on a real vehicle would feed it simulated data.
- The platform layer is where ADR-0003 puts "who fills `Inputs`": SITL,
  SIH, HIL and flight differ only there. The placeholder crate already
  carries this name and purpose.
- The topics are OxiBus topics (ADR-0031): one writer each. In a HIL
  image the real driver task for a topic does not exist, so the HIL link
  task is that topic's only writer and `boardlint --statics` sees one
  writer, as today.

`platform-hil` is `no_std`, has no allocation and no `unsafe`
(`#![forbid(unsafe_code)]`), and depends on `core-types` and
`oxi-mavlink` only. It holds the frame-to-sample mapping, the IMU ring,
the HIL guard and the counters, all host-tested. The firmware owns the
statics and the task (as for every topic, `tasks.toml`).

The board's mount rotation is not exercised: the host sends body-frame
(FRD) samples, as `HIL_SENSOR` defines them, and the HIL image uses the
identity mount (open question 6).

## 3. Decision: the message contract

**MAVLink 2 `common.xml` messages, the ones PX4's simulators speak; no
dialect of our own.**

| Direction | Message (id) | Use |
|---|---|---|
| host → board | `HIL_SENSOR` (107) | IMU every step; baro, mag, temperature at their own rates, flagged in `fields_updated`; `time_usec` is the **board time** the sample belongs to |
| host → board | `HIL_GPS` (113) | the GNSS fix at its rate (5 or 10 Hz), integer `lat`/`lon` in 1e-7 degree, `alt` in mm (no `f64`, as the core) |
| host → board | `BATTERY_STATUS` (147) | the host's simulated pack, so the battery input is not "unknown" (the NN ports refuse an unknown battery as out of distribution, ADR-0054 section 18) |
| board → host | `HIL_ACTUATOR_CONTROLS` (93) | the core's motor and servo commands, every step, `time_usec` = the step's board time; `mode` carries the armed flag |
| board → host | `HEARTBEAT` | `base_mode` with `MAV_MODE_FLAG_HIL_ENABLED` (32) set in every HIL image |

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

`oxi-mavlink` is hand-written; the three messages (and `BATTERY_STATUS`
where it is missing) are added with their `CRC_EXTRA`, tested against
known frames. A non-HIL image does not compile their decoders, so a
flight image ignores a `HIL_*` frame as an unknown message (section 4.3).

## 4. Decision: safety

### 4.1 A build feature, not a run-time parameter

**HIL is an image, built with the firmware feature `hil`**
(`tools/fw-build.sh <board> --hil`), never a parameter.

- A parameter cannot remove code. PX4's `SYS_HITL` leaves the real
  output driver in the image and relies on the start-up script to start
  the simulated one instead; a stale parameter on a flight vehicle, or a
  HIL board reset to defaults, changes what the motor pins do. With a
  feature, the HIL image has no output driver to start and the flight
  image has no HIL decoder to accept fake sensors.
- A non-HIL image is untouched: no `cfg` branch reaches its control
  step, so `size` and `hotpath` stay byte-identical (section 8).
- The parameter store is shared between images on one board (ADR-0050).
  Nothing in it says HIL, so flashing a flight image back gives a flight
  vehicle with its parameters, no switch to forget.

The `hil` image is never a release artefact: `tools/release.sh` refuses
it, its version string carries `+hil`, and `fwstamp` packs it under a
name ending in `-hil`.

### 4.2 The real motor outputs stay off (the critical rule)

**In a HIL image no code exists that can drive a motor pin.** The rule
is enforced in layers, each one enough on its own:

1. **Not compiled.** With `hil` the modules `motors` (DShot, PWM),
   `bdshot` (the capture) and `escid` (the ESC link session, which owns
   the motor lines) are replaced by a stand-in with the same names: an
   `update` that returns at once, nothing else. The motor timers and
   their DMA are never configured; the pins stay in their reset state
   (analog input on the STM32 families), so an ESC sees no signal and
   never arms, with or without propellers.
2. **Refused at build.** `build.rs` refuses `hil` together with any
   feature or board setting that would bring an output driver back, and
   refuses `hil` without `class-multirotor` until the other classes have
   a plant.
3. **Checked on the binary.** A gate check (proposed for `size`, which
   already builds every image; `tools/ci` is the coordinator's) builds
   each board's HIL image and fails when its ELF holds any symbol of the
   output segment (`Motors::update`, `Dshot::send`, `TimerPwm::set`,
   `dshot::frame`, `send_bidirectional`) or any write to a motor timer's
   registers, found as `hotpath` finds its functions. The rule is then
   proven on every PR, not trusted.
4. **The outputs leave only as data.** The core's `Outputs` are on
   `OUTPUTS` already; the HIL link task reads that topic and sends
   `HIL_ACTUATOR_CONTROLS`. No HIL code writes to a peripheral.

### 4.3 The other direction: a flight image cannot be fed fake sensors

A non-HIL image has no `HIL_*` decoder, so a `HIL_SENSOR` on its link is
an unknown message and is dropped, as today. A HIL image takes HIL
frames only on the USB link (the radio's serial link never carries
them), only from the simulator's system id, and only after the first
`HIL_SENSOR` with the reset bit (bit 31 of `fields_updated`).

### 4.4 Refuse HIL with real propellers (the board profile)

A board cannot see a propeller, so the rule is a refusal on what it can
see, behind the first two layers above (no signal, no armed ESC):

- **A powered vehicle is refused.** The real power monitor still runs in
  a HIL image and feeds only the HIL guard. While it reads a pack (above
  2.5 V, where a USB-powered board reads near 0) the HIL source stops
  publishing: the step sees no IMU, the core refuses to arm and, armed,
  treats it as an IMU loss. A status text says
  `HIL refused: battery connected`.
- **ESC replies are refused.** A HIL image has no capture to see them;
  where an ESC sends telemetry on a serial port the board file names,
  any byte on it is refused the same way.
- **The procedure.** The book's HIL guide (HL6) begins with: propellers
  off, ESC power off, USB only.

### 4.5 Optional: the vehicle profile (the whole vehicle on the bench)

Section 4.4 describes the **board profile**: the flight controller alone
on a desk, USB only. PX4's HITL is set up the other way: the flight
controller stays in the airframe, wired as it flies, and the vehicle is
on the bench as if live, with the receiver, the radio, the GNSS and the
power path in place. The owner asked (2026-12-03) for that set-up as an
option beside the board profile, not instead of it.

**The vehicle profile is a second HIL image**, the firmware feature
`hil-vehicle` (it implies `hil`; `tools/fw-build.sh <board> --hil
vehicle`). It differs from the board profile in three ways only:

- **A connected pack is allowed.** The refusal of section 4.4 above
  2.5 V is dropped. The real power monitor feeds the core, so the
  battery input is the real pack, and the host sends no
  `BATTERY_STATUS` (open question 3 is then answered by the hardware).
- **ESC telemetry is read, not refused.** Where the board file names an
  ESC telemetry port, its bytes are decoded as in flight (voltage,
  current, temperature), still without any output driver.
- **The real peripherals stay live.** The receiver, the telemetry
  radio, the OSD, the GNSS receiver and the buzzer run as in flight.
  The GNSS still does not feed the estimator (the host's `HIL_GPS`
  does), but its parser and UART are exercised and logged.

**What does not change:** the motor rule of section 4.2 holds in full.
The vehicle profile has no output driver either, the binary check of
4.2 covers it, and an ESC with power sees no signal and does not arm.
PX4 does the same (its HITL disables the real outputs). The book's
procedure still begins with propellers off.

**Later, and only by the owner's decision:** a third variant in which
the motors follow the simulated outputs with propellers off (a sound and
current check of the whole chain). It would bring the output driver
back into a HIL image and so break the rule of 4.2; it is not part of
this ADR and needs its own decision row before any code.

### 4.6 What the board says

- **The boot line** (the first status text after boot, and the boot
  bench line): `HIL: motors off, sensors from USB` (34 bytes, under the
  50-byte limit), then every 10 s in the status slots so a ground station
  that connects late sees it.
- **The heartbeat** has `MAV_MODE_FLAG_HIL_ENABLED` set from the first
  frame.
- **The version** (`AUTOPILOT_VERSION`, the status line) ends in
  `+hil`.
- **The log** (ADR-0006) carries the version string in its header, so a
  HIL log is never read as a flight log; if the header has no such field
  today, HL4 adds one with a schema bump.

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
- the board's mount rotation (section 2);
- the physics: it is the SITL's, with the SITL's limits.

## 7. Stages

Each stage is one PR, gates run locally, the coordinator merges. A stage
that runs on a board is seen on the board before it merges (DL303).

| Stage | Area and files | Done when | Gates |
|---|---|---|---|
| HL1: the messages | Protocols: `crates/mavlink` | `HIL_SENSOR`, `HIL_GPS`, `HIL_ACTUATOR_CONTROLS` and `BATTERY_STATUS` encode and decode, tested against known frames and `CRC_EXTRA` | `protocols` (`nostd`, `loom` and `quick`) |
| HL2: the plant on its own | Simulation: `sim/runner` (the plant/pilot split, the HIL wire mapping, the delay and the ring as a host model) | an in-process loopback (the core on the host behind encoded HIL frames, with `D` and jitter injected) flies the hover profile and matches the SITL with the same added delay; every scenario still passes | `quick`, then `scenarios`, `jsbsim` |
| HL3: the platform layer | Firmware and platform: `crates/platform-hil` | the IMU ring, the frame-to-sample mapping, the HIL guard and the counters, host-tested (late, dry, early, reset, wrong system id, powered pack) | `firmware` (`size`, `hotpath` unchanged: nothing uses the crate yet) |
| HL4: the HIL image | Firmware: `crates/firmware` (`Cargo.toml` feature, `build.rs`, the stand-in modules, the link task, `tasks.toml`), `tools/fw-build.sh --hil`, `tools/release.sh` refusal; the proposed binary check in `gates.sh` (coordinator) | `fw-build.sh cube-orange --hil` builds; the HIL ELF has no output symbol; every non-HIL image's `size` figures and `hotpath` baselines byte-identical without `HOTPATH_WRITE`. Bench (coordinator): the Cube boots the HIL image, the boot line and heartbeat flag are seen, the motor pins carry no signal | `firmware` |
| HL5: the first closed loop | Simulation: `sim-runner --hil PORT --gcs ADDR` | Bench (coordinator, Cube, USB only, no ESC power): arm, take-off to 2 m from the ground station, hover 30 s, land, disarm; dry steps counted; the board's log replays on the host bit for bit | `quick`, `scenarios` |
| HL6: scenarios and the NN door on the board | Simulation (`--hil --scenario`); Docs: book `architecture/validation.md` row, a new guide `guides/hil.md` (the procedure of section 4.4) | a set of scenarios passes on the Cube; the NN hover port seen active in the air on the board (ADR-0054) | `quick`, `scenarios`; `docs` |
| HL7 (optional): other boards | Firmware and Boards | the GEPRC F405 (USB full speed, smaller RAM) runs HL5; the budget measured | `firmware` |
| HL8 (optional): the vehicle profile | Firmware (`hil-vehicle` feature, the power and ESC-telemetry paths kept live), `tools/fw-build.sh --hil vehicle`; Docs: the vehicle section of `guides/hil.md` | the binary check of 4.2 passes for the vehicle image too. Bench (coordinator, the owner's yes, propellers off): the Cube in an airframe with a pack and powered ESCs flies HL5's profile; the real pack and the ESC telemetry are logged; no ESC arms | `firmware`; `docs` |

## 8. Gates: non-HIL images stay byte-identical

- **`size`** builds every board's normal image as today; its figures do
  not move in HL3 and HL4. From HL4 it also builds each board's HIL
  image against the same regions (proposed; the coordinator's) and runs
  the binary check of section 4.2.
- **`hotpath`** compares every normal image with its baseline; a HIL PR
  that needs `HOTPATH_WRITE` for a normal image is wrong. The HIL image
  gets no baseline: its step is not the flight step (section 6).
- **`boardlint --statics`**: the HIL statics are listed in `tasks.toml`
  under the feature; how the manifest marks a feature-only static is
  settled in HL4.
- **`unsafe`**: `platform-hil` has none.

## 9. Consequences

- The core runs in the air on the real MCU before any propeller turns;
  the first real flight starts from a step, a link and a log already
  seen flying.
- One more image per board, never released; the HIL feature is one more
  build in `size`.
- `sim-runner` gets a plant/pilot split that SITL also uses.
- The USB link carries about 77 KB/s of `HIL_SENSOR` in and 93 KB/s of
  `HIL_ACTUATOR_CONTROLS` out at a 1 kHz loop, beside telemetry and the
  log stream; HL5 measures what the Cube sustains, and the F405 in HL7.
- A HIL step is shorter than a flight step; every timing figure from HIL
  says so.

## 10. Open questions for the owner

1. **Build feature or parameter.** Recommended: the feature (section 4.1).
   PX4 uses a parameter (`SYS_HITL`).
2. **The default delay `D`.** Recommended 5 ms; whether a real-time host
   kernel is expected for HIL work on the bench PC.
3. **The simulated battery.** Recommended: the host's pack model in
   `BATTERY_STATUS`. The alternative is a battery model on the board in
   the HIL image (PX4 does this).
4. **Remote ID in HIL.** `RID_REQUIRED` 0 for the bench, as on
   2026-12-03, or the host sends a simulated Remote ID report.
5. **OxiDeck.** A HIL banner from the heartbeat flag, and later a HIL
   button that starts `sim-runner --hil` (separate repository).
6. **The mount rotation.** Leave it out (recommended for HL5), or let the
   host apply the inverse of the board's rotation so the step's mount
   code is exercised too.
7. **The ground station's way in.** Forwarding through `sim-runner`
   (recommended), or a second USB CDC interface on the board.
8. **The refusal threshold** for a connected pack in the board profile (2.5 V proposed).
9. **The vehicle profile** (section 4.5). Recommended: as an optional
   second image after HL5, with motors still off. The variant in which
   the motors follow the simulation is left for a later decision.

## 11. Alternatives and why they were rejected

- **A run-time parameter (PX4's `SYS_HITL`).** Leaves the output driver
  in the image and lets a parameter decide what the motor pins do;
  section 4.1.
- **A HIL driver chosen in the board file.** Makes a hardware
  description mean a simulated vehicle; section 2.
- **Lock-step with the board waiting.** Makes USB the clock and
  contradicts ADR-0002; section 5.2.
- **Our own dialect.** Spoken only by `sim-runner`; `common.xml` already
  has the messages and other simulators speak them; section 3.
- **SIH (physics on the MCU) instead of HIL.** Stays on the validation
  list; it proves the step on the MCU without a link but takes flash,
  RAM and step time from the board and does not exercise the link or a
  companion. HIL comes first because the plant already exists on the
  host and the board's budget is untouched.
- **Raw sensor bytes (feeding the drivers simulated register reads).**
  Would exercise the drivers, but needs a simulated chip per driver and
  bus timing over USB that a desktop OS cannot give.

## 12. Comparison with PX4

Written 2026-12-03 for when the topic is taken up again. PX4 here means
its HITL as its user guide describes it; the reads are logged in
`docs/clean-room-policy.md`.

| Topic | PX4 | This ADR | Difference |
|---|---|---|---|
| How HIL is switched on | The parameter `SYS_HITL` on the flight firmware; the start-up script then starts the simulated drivers and keeps the real outputs off | A separate image (feature `hil`) with no output driver compiled (4.1, 4.2) | Stricter: a stale parameter cannot bring the motor pins back; the cost is a separate image to load |
| The set-up | The flight controller in the vehicle, wired as it flies, the vehicle on the bench as if live | The board profile (desk, USB only) first; the vehicle profile as an option (4.5) | The vehicle profile matches PX4; the board profile is ours |
| Motor outputs | Disabled in HITL | Not compiled, checked on the binary | Same result, enforced at build instead of at start-up |
| Timing | No lock-step in HITL (lock-step is SITL's), real time | No lock-step; the host sends ahead by a fixed delay `D`, 5 ms (5.2) | Same base; our margin is explicit |
| Messages | `HIL_SENSOR`, `HIL_GPS`, `HIL_ACTUATOR_CONTROLS` (`common.xml`) | The same, plus `BATTERY_STATUS` in the board profile (3) | Same contract, so other simulators can speak to the board |
| Battery | Simulated on the board | Board profile: the host's pack model; vehicle profile: the real pack (4.5) | Either way is possible (open question 3) |
| Remote ID | Its arming check is off by default | `RID_REQUIRED` 0 on the bench | Same result |
| Mount rotation | The simulator sends body-frame data; the board rotation stays zero in HITL | Left out at first (open question 6) | Same |
| Ground station | Connects through the simulator, which forwards | `sim-runner` forwards (open question 7) | Same |
| A pack connected | No refusal; the guide says to remove the propellers | Board profile: refused above 2.5 V (4.4); vehicle profile: allowed | Stricter in the board profile |
| Ground station display | No HIL-specific view | A HIL banner in OxiDeck from the heartbeat flag, later a start button (open question 5) | Ours is extra |
| Physics on the MCU | SIH (`SYS_HITL` 2) | Rejected for now, on the validation list (section 11) | PX4 has it; we do not yet |
