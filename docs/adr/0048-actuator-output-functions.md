<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0048: Actuator output functions: any output pin gets any function, timer groups, and the ground station's actuator page

**Status:** Accepted (2026-11-27, the owner took every recommendation
of section 10). Proposed the same day by a worker session for the
coordinator; decision-log row DL331. Written as design and staged plan; done
since: AO1 and AO2 (PR 115, DL337 to DL341), AO3 (PR 120, DL346), AO7
in OxiDeck (its PR 41); AO4 to AO6 and AO8 open. Records the owner's request of 2026-11-27: a board with
many outputs (the Cube Orange) can use each output as wanted, with the
output-pin to motor/servo mapping and the visual actuator setup that PX4
has. Extends ADR-0015 (outputs, motor test), keeps ADR-0016 (frame
presets) and ADR-0019 (allocation); touches ADR-0008 (board files),
ADR-0025 (bidirectional DShot), ADR-0026 (`hotpath`), ADR-0033 (the H7
and the Cube's IO co-processor), ADR-0043 (parameters) and ADR-0046
(multirotor only).

## 1. Context

### 1.1 What exists

- **`OUT1_FUNC` .. `OUT8_FUNC`** (`crates/core-autopilot/src/params/platform.rs`,
  group "Frame and outputs", ADR-0015): -1 board default, 0 none,
  1..8 the motor at that position of the frame. Read at boot
  (`DISARMED_ONLY`, "from the next boot"). Arming is refused
  (`RejectReason::MotorOutputs`) when a frame position has no output or two
  (`params::motor_outputs_valid`, fed with the board's output count and
  `board_positions`).
- **`MOT_REV`** (bit per output): the ESC's spin direction, sent as DShot
  commands while disarmed. **`MOT_BIDIR`**: bidirectional DShot for all
  motor outputs. **`MOT_IDLE`**: lowest armed command (PX4's `DSHOT_MIN`).
- **Board files** (`boards/*.toml`) declare `[out.motor]` and
  `[out.servo]` groups: pins in silkscreen order, one `protocol` per group
  (`pwm`, `oneshot125`, `dshot150/300/600`, `brushed`), an optional
  `pwm_hz`, and for a vehicle built as a product `positions` and `spin`.
  The board image (`crates/board/src/image.rs`) carries up to
  `MAX_OUTPUTS` = 16 outputs, each with group, protocol, pin, timer,
  channel, DMA, `pwm_hz` and position. boardlint already refuses outputs
  on one timer that disagree on frequency.
- **GEPRC F405**: four motor outputs, DShot600: PA8, PA9, PA10 (TIM1
  CH1..CH3) and PC8 (TIM8 CH3), so two timer groups.
- **Cube Orange / Orange+**: the six AUX outputs of the H743 (TIM1 CH4..CH1,
  TIM4 CH2..CH3) as `[out.motor]`, plain PWM. The eight MAIN outputs
  belong to the IO co-processor (an STM32F1 on USART6); this firmware has
  no driver for it (ADR-0033 question 5).
- **The core** produces `ActuatorSet` (`crates/core-types/src/actuator.rs`):
  `motors[MAX_MOTORS = 12]` in `[0, 1]`, `servos[MAX_SERVOS = 8]` in
  `[-1, 1]`, counts and saturation flags. The physical protocol is the
  driver layer's job; the core does not know it.
- **The firmware** (`crates/firmware/src/motors.rs`) maps outputs to core
  motors (`map: [Option<usize>; MAX_MOTORS]`), drives one protocol for the
  whole motor group (a `Dshot` driver over all its pins, or `TimerPwm` for
  brushed), and runs the motor test (`MAV_CMD_DO_MOTOR_TEST`, ADR-0015
  rule 5: one output, disarmed, not in the first 10 s, at most 3 s per
  command, stopped by arming, throttle up or the USB link going away).
  `SERVO_OUTPUT_RAW` reports the first outputs.
- **OxiDeck** (VEHICLE → Motors, `ui/js/vehicle.js`) draws the frame from
  `FRAME_TYPE`, spins one output at a time and lets the user click the
  motor that turned, which writes `OUTn_FUNC`. It cannot see the board
  image: "OUTn_FUNC -1" is a guess for it.

### 1.2 What is missing

1. An output can only be a motor. A servo, an RC passthrough channel or
   any other function has no code.
2. One protocol per board-file group, fixed at build time: the user cannot
   put a PWM servo on one timer and DShot motors on another.
3. No per-output disarmed, failsafe, minimum or maximum value; no range
   reversal for a servo.
4. The ground station does not know which outputs exist, which share a
   timer, or what protocols a timer can run.
5. The Cube's 14 outputs are 6 today; the 8 MAIN outputs wait for the IO
   co-processor.

### 1.3 The reference, verified

Read from PX4 (logged in `docs/temiz-oda-politikasi.md`), behaviour,
names and numbers only:

- **Output functions** (`src/lib/mixer_module/output_functions.yaml`): 0
  disabled, 1/2 constant min/max, 101..112 motor 1..12, 201..215 servo
  1..15, 301..306 peripheral via actuator set, 400 landing gear, 401
  parachute, 402..406 RC roll/pitch/throttle/yaw/flaps, 407..412 RC AUX
  1..6, 420..422 gimbal roll/pitch/yaw, 430 gripper, 440 landing-gear
  wheel, 450..453 IC engine; on FMU pins only: 2000+ camera trigger,
  2032+ camera capture, 2064+ PPS input, 2070+ RPM input. Numbers never
  change once given.
- **Per-channel parameters** (generated per output group from the
  module's `actuator_output` section, `Tools/module_config/generate_params.py`):
  `<prefix>_FUNCn`, `_DISn`, `_MINn`, `_CENTn`, `_MAXn`, `_FAILn`, and a
  `<prefix>_REV` bitmask ("only useful for servos"). PWM ranges: disarmed
  800..2200 (default 1000), min 800..1400 (1000), max 1600..2200 (2000),
  failsafe -1 or 800..2200 (-1: the function decides), centre -1 (unset).
- **Per-timer protocol and rate** (`src/drivers/pwm_out/module.yaml`,
  `output_groups_from_timer_config.py`): one parameter per timer,
  `<prefix>_TIMk`, an enum that is both protocol and rate: -8..-6
  bidirectional DShot 150/300/600, -5..-3 DShot 150/300/600, -1 OneShot,
  50/100/200/400 PWM Hz (default 400; any value > 0 a custom rate),
  reboot required. The disarmed/min/max parameters of a channel are shown
  only while its timer runs PWM or OneShot (`_TIMk >= -1`).
- **Output limiting** (`src/lib/mixer_module/mixer_module.cpp`,
  `limitAndUpdateOutputs`, `output_limit_calc_single`): kill or lockdown
  gives every output its disarmed value; flight termination its failsafe
  value; otherwise a non-finite value gives the disarmed value, the
  reverse bit negates, servos interpolate min/centre/max.
- **Actuator test** (`Commander::handleCommandActuatorTest`,
  `actuator_test.hpp`): `MAV_CMD_ACTUATOR_TEST` (310) is refused while
  armed or with the safety switch on; param5 is the MAVLink
  `ACTUATOR_OUTPUT_FUNCTION` (1.. motor, 33.. servo) or 1000 + a PX4
  function; param1 the value, param2 a timeout in seconds (0 releases).
  Several outputs can be under test at once.
- **The ground station's page** comes from actuator metadata
  (`Tools/module_config/generate_actuators_metadata.py`): a JSON document
  with `outputs_v1` (groups, subgroups per timer, per-channel parameters,
  the timer parameter), `functions_v1` (the function list) and
  `mixer_v1` (geometry: `CA_ROTOR_COUNT`, `CA_ROTORn_PX/PY/PZ`,
  `CA_ROTORn_KM`). The vehicle names it through `COMPONENT_METADATA`
  (type `COMP_METADATA_TYPE_ACTUATORS` = 5,
  `src/lib/component_information/CMakeLists.txt`), served from the
  vehicle's file system over MAVLink FTP or from a web address.

## 2. Decision: one function per output

### 2.1 Outputs are numbered once, from the board file

The outputs are numbered OUT1..OUTn in board-file order: the
`[out.motor]` pins, then the `[out.servo]` pins, each in silkscreen
order, as the image already lists them. That order never depends on a
parameter. Every output has one function, `OUTn_FUNC`. The board-file
group of a pin becomes only its **default**: a `[out.motor]` pin's
default is motor *k* (or its `positions` entry), a `[out.servo]` pin's is
servo *k*.

The book's board page gives each board's OUTn and silkscreen label
(the Cube: OUT1..OUT6 = AUX1..AUX6; the MAIN outputs get OUT7..OUT14 when
the co-processor is driven, AO8).

### 2.2 Function codes

`OUTn_FUNC` keeps its meaning for every value it has today (-1 board
default, 0 none, 1..8 motor at frame position), so no stored setting
changes. The codes follow MAVLink's `ACTUATOR_OUTPUT_FUNCTION` where it
has a value, so the actuator test command maps one to one, and PX4's
numbers for the functions MAVLink does not list:

| Code | Function | Today (multirotor) |
|---|---|---|
| -1 | board default (the board file's group and order) | yes |
| 0 | none: the output holds its disarmed value | yes |
| 1..12 | motor 1..12: frame position *k* of `FRAME_TYPE` (ADR-0016) | yes (8 positions in the presets, 12 = `MAX_MOTORS`) |
| 33..40 | servo 1..8: `ActuatorSet::servos[k]` | output exists; on a multirotor nothing in the core writes it, so it rests at its disarmed or centre value and moves only in the actuator test or by `MAV_CMD_DO_SET_ACTUATOR` (AO6) |
| 301..306 | peripheral via actuator set 1..6 (`MAV_CMD_DO_SET_ACTUATOR`, from a ground station or a mission item) | AO6 |
| 402..406 | RC roll, pitch, throttle, yaw, flaps passthrough | AO6 (flaps: no stick map yet, waits) |
| 407..412 | RC AUX 1..6 passthrough (a knob or switch to a camera tilt, a light) | AO6 |
| 400 | landing gear | waits: needs a gear state in the core (retract after take-off, extend for landing) |
| 401 | parachute | waits: needs flight termination, its own ADR (a parachute fired by a wrong output is the worst failure here) |
| 420..422 | gimbal roll, pitch, yaw | waits: needs a gimbal manager (MAVLink gimbal protocol v2, mount modes); RC AUX passthrough covers a manual tilt until then |
| 430 | gripper | waits: its own package (commands, mission item, states) |
| 2000.. | camera trigger (pins with a timer of their own) | waits: `TRIG_*` and the camera protocol |
| 1, 2 (PX4 constant min/max), 440, 450..453, 2032.., 2064.., 2070.. | constant, landing-gear wheel, IC engine, capture inputs | not taken: the codes 1 and 2 are motors here, the others are another class (ADR-0046) or inputs, not outputs |

Servo functions are not a second vehicle class: on a multirotor they are
the wiring a gimbal, a gripper or a passthrough needs. No control surface
or tilt mechanism is added (ADR-0046 rule 2).

`OUTn_FUNC`'s range becomes -1..=412 (the camera codes join when they
are written). A value in the range that is not in the table above is
treated as 0 at boot and named once in STATUSTEXT. Nothing else in the
code space is free-form.

### 2.3 Per-output parameters

| Parameter | Range | Default | Meaning | Takes effect |
|---|---|---|---|---|
| `OUTn_FUNC` | -1..412 | -1 | function (2.2) | next boot |
| `OUTn_DIS` | -1, 800..2200 µs | -1 | value while disarmed; -1: the function's (motor 1000, servo its centre, RC passthrough 1500) | motor: next boot; others: at once, disarmed only |
| `OUTn_MIN` | 800..1400 µs | 1000 | value at command 0 (motor) or -1 (servo) | as `OUTn_DIS` |
| `OUTn_MAX` | 1600..2200 µs | 2000 | value at command 1 | as `OUTn_DIS` |
| `OUTn_FAIL` | -1, 800..2200 µs | -1 | value when the output's source is lost (2.6); -1: the function's (motor its disarmed value, servo hold) | as `OUTn_DIS` |
| `OUT_REV` | bitmask, bit n-1 | 0 | servo range reversed (negates the command before min/max); has no effect on a motor | at once, disarmed only |

n runs 1..16 (`MAX_OUTPUTS`). A board with fewer outputs has the
parameters but ignores the ones past its last output; they are stored
only when changed (ADR-0034's store keeps non-default values).

The values are microseconds as PX4's. A OneShot125 output scales the
same range by 1/8 (1000..2000 µs is 125..250 µs), so a change of
protocol does not change the meaning of a setting. On a DShot output the
four µs values do not apply: a disarmed DShot motor gets the stop frame,
the armed minimum is `MOT_IDLE`, the maximum full throttle; OxiDeck shows
them only on a PWM or OneShot group, as PX4's page does.

No centre parameter in AO1..AO7: a servo's centre is the middle of
`MIN` and `MAX`. PX4's `CENTn` comes with the first function that needs
a trimmed centre (a gimbal).

`MOT_REV` stays: it is the ESC's spin direction, sent as DShot commands
(ADR-0015 rule 4). `OUT_REV` is a servo's range. They answer different
questions and both are named this way in PX4 (spin direction lives with
the rotor geometry there; `PWM_MAIN_REV` is the range).

### 2.4 Timer groups: protocol and rate

Outputs on one timer share its counter, so they share protocol and rate.
A **timer group** is the set of outputs on one timer, in order of their
first output. Its parameter is `OUT_TIMk` (k = 1..8), PX4's enum:

| Value | Protocol |
|---|---|
| 0 | board default (the board file's protocol for the group's pins) |
| -5, -4, -3 | DShot 150, 300, 600 |
| -1 | OneShot125 |
| 50, 100, 200, 400 | PWM at that rate, Hz (any value 50..490 accepted) |

Default 0, next boot only. PX4's bidirectional values (-8..-6) are not
taken: `MOT_BIDIR` stays the one switch (ADR-0025), applied to the
groups that run DShot and have capture (question 3). `brushed` stays a
board-file fact (a transistor, not an ESC): a brushed group has no
`OUT_TIMk` choice.

What a group can run is the board's: DShot needs a DMA stream for its
channels (or the timer's burst DMA), bidirectional DShot a capture. The
board image already holds the timer, channel and DMA of each pin; the
firmware derives each group's capability at boot. A refused choice
(DShot on a group without DMA, a rate the timer clock cannot make) keeps
the board default and says so in STATUSTEXT; arming is not refused for
it, because the board default is a working state.

Board files keep their schema: `[out.motor]` and `[out.servo]`, `pins`,
`protocol`, `pwm_hz`, `positions`, `spin`. boardlint adds one check:
pins of one timer carry the same `protocol` across both groups (today it
checks only `pwm_hz`).

### 2.5 Which value goes out

At each step the firmware's output stage computes, per output, from the
core's `Outputs` after `step()` returns:

1. **Disarmed** (the core reports disarmed, the motor test not running
   on this output): the disarmed value (DShot: stop frame or the
   direction and beep commands of ADR-0015).
2. **Armed**: the function's source value: motor *k* →
   `actuators.motors[k-1]` scaled to `MIN..MAX` (DShot: `MOT_IDLE`..full,
   as today); servo *k* → `actuators.servos[k-1]`, negated when the
   `OUT_REV` bit is set, scaled `-1..1` to `MIN..MAX`; RC passthrough →
   the core's last valid RC channel; peripheral → the last
   `MAV_CMD_DO_SET_ACTUATOR` value. A non-finite value gives the disarmed
   value (motors: the lowest throttle while armed, ADR-0015's safety rule
   4, unchanged).
3. **Function 0 or an output past the board's**: disarmed value always.

### 2.6 Failsafe value

`OUTn_FAIL` is the value an output takes when its source is lost while
the step runs: an RC passthrough output on RC loss, a peripheral output
when the ground station that set it is lost, and later flight
termination (its own ADR, as PX4's termination case). RC loss as a
flight failsafe stays the core's (modes and failsafe); only the
passthrough value is replaced. A motor's default failsafe is its
disarmed value (stop); a servo's default is to hold its last value.

A stopped step is not a failsafe value: the independent watchdog resets
the MCU within 50 ms, the pins carry no pulse until the output stage
starts again at its disarmed values, and an analog servo without pulses
holds where it is. Nothing in software can drive a chosen value then
(question 4).

## 3. Decision: how the core's output reaches the pins

### 3.1 The core does not change shape

The core keeps producing `ActuatorSet` (motors by frame position, servos)
in `Outputs`. It never sees a pin, a timer, a protocol or a microsecond
(ADR-0003; the HAL's surface stays ADR-0010's). What the core needs of
the outputs is already at init in its config: the board's output count
and default positions. That grows into one array set at init,
`board_functions: [u16; MAX_OUTPUTS]` (the board file's default function
per output), so `motor_outputs_valid` resolves `OUTn_FUNC` -1 for any
output and still refuses arming when a frame position has no output or
two. The check runs at arming only, not in the step.

The RC passthrough and peripheral values are read by the firmware's
output stage from two getters of `Autopilot` that run after `step()`
returns (`rc_channel(ch)`, `actuator_set(k)`), not from new fields of
`Outputs`: the step's machine code does not change for them.

### 3.2 The output stage is the firmware's, resolved at boot

`motors.rs` becomes the output stage (the module keeps its name or
becomes `outputs.rs`, decided in AO2):

- **At boot**: one table of at most 16 entries, built from the image and
  the parameters: per output its source (none, motor *k*, servo *k*, RC
  channel, peripheral *k*), its group, the four µs values and the reverse
  bit. One driver per timer group, chosen by the group's resolved
  protocol: a `Dshot` instance for the DShot groups (one bit rate per
  instance, so groups at two DShot rates get two), `TimerPwm` for PWM,
  OneShot and brushed groups. The table is a plain array in the control
  state, not a static (no new entry in `tasks.toml` beyond what AO2
  measures).
- **Each step** (inside the `TIM6_DAC` step, under `hotpath`): one plain
  index loop over the table (ADR-0026: out of line, no iterator chains),
  one load and one multiply-add per output, then each group driver's
  write. The DShot frame path (`dshot::esc_frames`, bidirectional
  frames, direction bursts, beeps) keeps its code; only the index of the
  motor value it reads comes from the table instead of `map`.

The step's machine code moves once, in AO2, when the per-group drivers
and the table replace `map` and the single `Out`; `hotpath` is rewritten
with that reason (`HOTPATH_WRITE=1`). AO3..AO7 add sources to the same
loop's `match` on a `u8` tag; each is checked against the AO2 baseline
and its growth stated in its PR. On the GEPRC (four DShot motors, two
timers, one DShot instance as today) the per-step cost is expected
within `hotpath`'s tolerances of today's; it is measured at AO2.

### 3.3 Safety

1. **No output moves on a parameter change while armed.** Every
   parameter of this ADR is `DISARMED_ONLY`: a set while armed is refused
   with the reason, as today.
2. **Function and protocol only at boot.** `OUTn_FUNC` and `OUT_TIMk`
   take effect at the next boot (ADR-0015's rule, PX4's
   `reboot_required` for the timer). OxiDeck says "reboot to apply" and
   offers the reboot.
3. **A motor output's disarmed value cannot spin an ESC.** For an output
   whose function is a motor, `OUTn_DIS`, `OUTn_MIN` and `OUTn_FAIL` take
   effect at the next boot only, and the disarmed value is clamped at
   boot to at most `OUTn_MIN` (a PWM ESC calibrated to 1000..2000 µs
   spins above its low end). Servo and passthrough outputs apply their
   values at once while disarmed, so a servo can be trimmed by eye.
4. **Actuator test** (AO5) keeps ADR-0015 rule 5 for every motor
   output: disarmed only, never in the first 10 s after boot, at most
   3 s per command, one motor at a time, stopped by arming, the RC
   throttle above the bottom, or the USB link going away. A servo or
   passthrough output may be tested several at once (no rotor behind
   it). The ground station's "propellers removed" switch stays.
5. **Bench.** Every stage that can move a motor is tried on the bench by
   the coordinator only, with the propellers off and under the bench
   rules of `docs/bench/` (the owner's word for each motor step). A worker
   never flashes, arms or sends a command.

## 4. Decision: how OxiDeck learns the outputs

What the page needs (which outputs exist, their order and labels, which
share a timer, what each timer can run, the function list) is fixed by
the board file and the firmware version: nothing of it changes at run
time. Each firmware image is already built for one board file
(`OXI_BOARD`). Three ways were weighed:

| Way | Cost on the vehicle | OxiDeck | Drift |
|---|---|---|---|
| A. **Actuator metadata written at build from the board file, named through `COMPONENT_METADATA`** (PX4's `actuators.json`, on ADR-0043's metadata path) | none beyond ADR-0043 PM5's one message: the general metadata file gains an entry | reads one more JSON from the same cache | none: the same build writes the image and the file, the CRC ties them |
| B. Read-only parameters filled at boot (`OUTn_TIM`, `OUT_TIMk_CAP`) | about 24 table entries and a "written at boot" mechanism the table lacks | reads them with the parameter list | none |
| C. OxiDeck bundles the board files, keyed by the board uid | none | a copy of `boards/` | a user's own board file is unknown; a changed file drifts |

**Chosen: A**, because ADR-0043 already chose MAVLink's component
metadata for the parameters (its 6.2: the release carries the JSON
beside the `.bin`; the vehicle answers `COMPONENT_METADATA`, message
397, with the general file's URI and CRC; OxiDeck finds the file by CRC
in its cache or in the folder of the firmware it flashed; FTP from flash
later). The actuator file is one more entry of that general file, as
PX4's `COMP_METADATA_TYPE_ACTUATORS` is.

**The file.** `actuators.json`, written by the build tool that already
reads the board file (boardlint's library, `crates/board`), in PX4's
schema version 1 where it fits, so the shape is a known one:

- `outputs_v1`: one group "Outputs", one subgroup per timer group
  (label "Group k (TIMx)"), each channel with its OUTn, the board file's
  label (a new optional `labels` list in `[out.motor]` and `[out.servo]`,
  for example `AUX1`..`AUX6` on the Cube; without it the pin name), its
  per-output parameters, the group's `OUT_TIMk` with the protocols the
  timer can run (DShot only where the pins have DMA, the bidirectional
  note only with capture), and the rule that `DIS`/`MIN`/`MAX`/`FAIL`
  are shown only while the group runs PWM or OneShot.
- `functions_v1`: the function codes of 2.2 that this firmware has;
  the waiting ones are absent, so the drop-down never offers them.
- `mixer_v1`: the frame presets by `FRAME_TYPE` value (rotor positions,
  spin directions, numbers), from the same table the allocation uses
  (ADR-0016), so OxiDeck stops keeping its own copy of the frames (its
  `FRAMES` table in `ui/js/vehicle.js` today). No `CA_ROTORn_*`
  parameters (question 6).

Without the file (firmware before AO1, file not found) OxiDeck keeps
today's Motors page, as ADR-0043 falls back to names and values.

ADR-0043 PM5 (the message and its handler) is the one dependency; if it
has not landed when AO1 starts, AO1 does PM5's message part and leaves
the parameter JSON to PM5.

Live values: `SERVO_OUTPUT_RAW` (#36, with its 9..16 extension) already
reports µs per output; it is sent for all outputs the board has. For a
DShot output it reports the throttle mapped to 1000..2000 µs, so the
page draws one scale. `ACTUATOR_OUTPUT_STATUS` (#375) is not needed.

Live values: `SERVO_OUTPUT_RAW` (#36, with its 9..16 extension) already
reports µs per output; it is sent for all outputs the board has. For a
DShot output it reports the throttle mapped to 1000..2000 µs, so the
page draws one scale. `ACTUATOR_OUTPUT_STATUS` (#375) is not needed.

### 4.1 The page (VEHICLE → Actuators)

The Motors page grows into an Actuators page; the motor identification
flow of ADR-0015 stays inside it. Layout (MIL-STD-1472 as OxiDeck's
standard asks):

1. **Geometry.** The frame of `FRAME_TYPE`, seen from above, nose up:
   each rotor with its motor number, its expected spin arrow (the
   preset's direction, flipped by `[out.motor] spin` and by `MOT_REV`),
   and the output that drives it. Geometry stays the preset's
   (ADR-0016): there are no `CA_ROTORn_*` parameters, so the picture is
   drawn from the same table as today's page. A custom geometry is
   question 6.
2. **Outputs, one card per timer group.** Header: "Group k (TIMx)", the
   protocol drop-down with the protocols the metadata gives for that timer (DShot 600/300/150, OneShot125,
   PWM 50/100/200/400 Hz; brushed shown fixed), a note that all outputs of
   the group share it. Rows: OUTn, its function drop-down (grouped:
   Motors, Servos, RC passthrough, Peripheral; the waiting functions are
   not listed), and on PWM/OneShot groups `DIS`, `MIN`, `MAX`, `FAIL`
   and the reverse box (servos). A motor or a servo already given to
   another output is marked; two outputs on one motor are shown as the
   arming refusal they cause.
3. **Identify and test.** The "propellers removed" switch, then one
   slider per output: motors 0..100 % with the hold-to-run behaviour of
   ADR-0015 (repeat every 250 ms, 0.5 s timeout), servos -1..1 that hold
   while dragged. "Identify" spins one motor at 5 % and asks the user to
   click the rotor that turned on the picture (today's flow), which
   writes `OUTn_FUNC`.
4. **Pending changes.** A banner listing the changes that wait for a
   reboot, with the reboot button (disarmed only).

## 5. Size (F405)

The F405 image is about a third of the 1 MB budget (329 176 B and
338 464 B in the builds ADR-0041 records). Estimates, each measured by
`boyut` at its stage:

| Part | Flash | RAM |
|---|---|---|
| Parameters: 16 × (`FUNC`, `DIS`, `MIN`, `MAX`, `FAIL`) + `OUT_REV` + 8 × `OUT_TIMk`, 89 entries (8 exist today); with their one-line descriptions until ADR-0043 takes those out of the image, about 15 bytes each after | 6..10 KB, then about 1.5 KB | under 0.4 KB |
| Output table, resolution at boot, per-group drivers | 2..3 KB | about 0.3 KB |
| `MAV_CMD_ACTUATOR_TEST`, `MAV_CMD_DO_SET_ACTUATOR`, RC passthrough | 1..2 KB | under 0.1 KB |

So about 10 to 15 KB of flash in all (under 5 KB once the descriptions leave the image), well inside the budget; the metadata file costs the image nothing. If a smaller
image is wanted, the per-output count can follow the board (question 2).

## 6. Staged plan

Each stage is one PR, gates of its area, the book page updated in the
same PR (`subsystems/` output page, `reference/parameters.md` by
paramgen, `reference/mavlink.md` for the commands). Board checks are the
coordinator's, propellers off.

| Stage | Changes | Checked on the host | Checked on a board |
|---|---|---|---|
| AO1 | `actuators.json` written at build from the board file (`crates/board`, the build of `crates/firmware`), named in the general metadata (ADR-0043 PM5; its message part done here if PM5 has not landed); optional `labels` in `[out.*]`; boardlint's same-protocol-per-timer check | `boards`, `docs`; the JSON checked against the schema; GEPRC gives groups TIM1 ×3 and TIM8 ×1 with DShot, the Cube TIM1 ×4 and TIM4 ×2 with PWM only | GEPRC and Cube: `COMPONENT_METADATA` answered with the CRC of the file the build wrote |
| AO2 | Output stage: the table and one driver per group; `OUTn_FUNC` range grows to 16 outputs with motor codes 1..12; `board_functions` in the core's config; `hotpath` rewritten once | `core`, `firmware`; resolution tests (defaults, duplicates, an output past the board) | GEPRC: motors as before, motor test per output, DShot frames unchanged on a scope or by the ESC beeps; Cube: AUX outputs PWM 1000 µs disarmed |
| AO3 | `OUT_TIMk` protocol and rate per group | `firmware`; a refused choice keeps the default | GEPRC: group 2 (PC8) to PWM 400 Hz, the others DShot600; Cube: group TIM4 at 50 Hz |
| AO4 | Servo functions 33..40, `OUTn_DIS/MIN/MAX/FAIL`, `OUT_REV`; the motor clamp of 3.3 rule 3 | `core`, `firmware`; scaling and reversal tests; a motor `DIS` above `MIN` is clamped | Cube: a servo on AUX5 at its disarmed value, moving with `MIN`/`MAX` changes while disarmed; an attempt while armed refused |
| AO5 | `MAV_CMD_ACTUATOR_TEST` (310) beside `DO_MOTOR_TEST` (kept for older stations), with 3.3 rule 4 | `protocols`, `firmware`; refusal while armed, in the first 10 s, a second motor | GEPRC: one motor at 5 % per command, a second refused; Cube: two servos together |
| AO6 | RC passthrough 402..405, 407..412 and peripheral 301..306 (`MAV_CMD_DO_SET_ACTUATOR`, 187, also as a mission item); the failsafe value on a lost source (2.6) | `core`, `senaryo`; RC lost → `OUTn_FAIL` | Cube: an RC AUX knob moves a servo; the receiver switched off → failsafe value |
| AO7 | OxiDeck Actuators page (separate repo, its own gates): reads `actuators.json` by CRC, falls back to today's Motors page | OxiDeck's tests | both boards through OxiDeck's MCP: groups shown, protocol change and reboot, identify flow, sliders |
| AO8 | The Cube's MAIN outputs (OUT7..OUT14) through the IO co-processor: its own ADR first (ADR-0033 question 5: protocol, its firmware, the safety switch) | - | Cube |

AO1..AO6 touch `crates/firmware/src/main.rs` (the command handler) and
`crates/core-autopilot/src/lib.rs` (arming check, getters): one writer
at a time, as the working rules say.

## 7. Comparison with PX4

| | PX4 | Here |
|---|---|---|
| Function per output | `<prefix>_FUNCn`, motor 101.., servo 201.. | `OUTn_FUNC`, motor 1.., servo 33.. (MAVLink's numbers; today's settings keep their meaning); PX4's numbers for the rest |
| Output groups | one per driver (MAIN, AUX, DShot, UAVCAN...), each its prefix | one flat OUT1..OUTn per board; the IO co-processor's outputs join it (AO8) |
| Timer protocol and rate | `<prefix>_TIMk`, incl. bidirectional DShot | `OUT_TIMk`; bidirectional stays `MOT_BIDIR` |
| Disarmed, min, max, failsafe, centre | per channel, µs | per output, µs; centre waits |
| Range reversal | `<prefix>_REV` | `OUT_REV`; spin direction `MOT_REV` |
| Function and timer changes | function live when disarmed; timer at reboot | both at reboot; motor limits at reboot |
| Geometry | `CA_ROTORn_*` parameters, drawn by the station | presets (`FRAME_TYPE`, ADR-0016), drawn by OxiDeck |
| Station metadata | `COMPONENT_METADATA` → `actuators.json` (FTP or web) | the same message → `actuators.json` written at build, found by CRC (ADR-0043 6.2) |
| Actuator test | `MAV_CMD_ACTUATOR_TEST`, several at once | the same command; one motor at a time |

## 8. Consequences

- The Cube's six AUX outputs can be motors, servos or passthrough in any
  order and protocol per timer; the MAIN outputs follow with AO8.
- A user rewires without a board file: an output is a function, a timer
  a protocol.
- The parameter list grows by 81 entries on every board; OxiDeck
  groups them on its page so the flat list is not the way in.
- The step's machine code moves once (AO2), then by a measured amount per
  source.
- The core gains a function table at init and two getters; its step and
  its outputs keep their form, and the log schema does not change.

## 9. Alternatives and why they were rejected

- **PX4's code space for `OUTn_FUNC` (motor 101..).** Rejected: every
  stored setting would change meaning, and the actuator test's MAVLink
  numbers (motor 1.., servo 33..) would need a table anyway.
- **Protocol per output.** Rejected: the hardware cannot; one timer is one
  counter.
- **Per-group prefixes as PX4 (`OUT_MAIN_*`, `OUT_AUX_*`).** Rejected for
  now: one MCU drives all outputs today; a second driver of outputs (the
  co-processor) is numbered after the H743's in the same list.
- **Read-only parameters filled at boot** (section 4, way B). Rejected:
  about 24 more table entries and a new "written at boot" mechanism, for
  facts the build already knows; and no labels or function list.
- **OxiDeck bundling the board files.** Rejected: a user's own board file
  is unknown to it and a changed one drifts.
- **Mapping in the core.** Rejected: the core would see output numbers,
  timers and µs, which are the platform's (ADR-0003), and the step's
  machine code would carry them.
- **Function changes live while disarmed (PX4).** Rejected: a motor
  function moved to a PWM output whose ESC sits at a wrong pulse can
  spin it; a reboot is cheap on the bench.

## 10. Open questions for the owner

Each with the recommended answer. **Answered 2026-11-27:** the owner
took every recommendation ("PX4 style, as recommended"); the answers
below are the decisions (DL332).

1. **Function codes: keep today's 1..8 motor and use MAVLink's 33.. for
   servos, or move to PX4's 101../201..?** Recommended: keep and use
   MAVLink's (2.2). Nothing stored changes, the actuator test needs no
   table, and the names on the page are the same either way.
2. **How many per-output parameters: 16 on every board, or as many as the
   board has?** Recommended: 16 on every board. The table is fixed at
   compile time (ADR-0043); a per-board count needs a build feature for
   each count and saves a few KB only on small boards that have room.
3. **Bidirectional DShot: keep `MOT_BIDIR` as one switch, or take PX4's
   per-timer values (-8..-6)?** Recommended: keep `MOT_BIDIR`. Arming
   already waits for every ESC's reply with it; per timer, a quad with
   one group bidirectional and one not would lose the rpm filter on half
   its motors without saying so.
4. **Is "the value the output had, or no pulse" acceptable after a
   watchdog reset, or must a payload output drive a chosen value even
   then?** Recommended: acceptable. The reset takes under 50 ms and the
   output stage starts again at its disarmed values; a chosen value
   through a reset would need hardware outside the MCU (PX4 boards get
   it from the IO co-processor, which is AO8's question).
5. **Which waiting function comes first after AO6?** Recommended: gimbal
   (420..422, with the MAVLink gimbal protocol), because a camera tilt is
   the most common use of a spare output on a multirotor; then gripper,
   landing gear, camera trigger; parachute last, with flight termination.
6. **Custom geometry (`CA_ROTORn_*` positions and yaw moments), so the
   page draws and the allocation uses any rotor layout?** Recommended: not
   in this ADR. ADR-0016 keeps the presets as the only geometry; a
   custom geometry is a change to the allocation's input and its own ADR,
   and the page can draw from it when it comes.
7. **The Cube's MAIN outputs: worth the IO co-processor work (AO8) now?**
   Recommended: after AO6. Six AUX outputs fly a hexacopter; the
   co-processor needs its own protocol and firmware decision and the
   safety switch it owns.
8. **Should DShot outputs also accept the µs values (as a 0..2000 scale)
   for a "motor limit" per output?** Recommended: no. `MOT_IDLE` and the
   allocation's limits are the motor range; a per-output cap would make
   the mixer's saturation wrong without the mixer knowing.
9. **How OxiDeck learns the outputs: actuator metadata written at build
   (on ADR-0043's `COMPONENT_METADATA` path), or read-only parameters
   filled at boot?** Recommended: the metadata (section 4). It is PX4's
   way, costs the image nothing beyond ADR-0043 PM5's one message, and
   carries labels, the function list and the frames; its one cost is the
   dependency on PM5, which AO1 takes on if needed.
