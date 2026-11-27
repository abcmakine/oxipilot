<!-- SPDX-License-Identifier: BSD-3-Clause -->
# Outputs

What drives the board's output pins, and how the ground station learns
them. Decided in ADR-0048
(staged AO1..AO8); motor safety and the motor test are ADR-0015's.

## Outputs and timer groups

The outputs are numbered OUT1..OUTn once, from the board file: the
`[out.motor]` pins, then the `[out.servo]` pins, each in pin order (the
board image's order). The board-file group of a pin is only its default
function.

A **timer group** is the set of outputs on one timer, in order of its
first output. Outputs on one timer share its counter, so they share
protocol and rate; boardlint refuses two protocols (or two PWM rates) on
one timer across every `[out.*]` group.

| Board | OUT1..OUTn | Timer groups |
|---|---|---|
| GEPRC GEP-F405-HD | PA8, PA9, PA10, PC8 (DShot600) | 1: TIM1 (OUT1..3), 2: TIM3 (OUT4; PC8 is TIM3 CH3 in boardlint's solution) |
| Cube Orange / Orange+ | AUX1..AUX6 = PE14, PE13, PE11, PE9, PD13, PD14 (PWM) | 1: TIM1 (OUT1..4), 2: TIM4 (OUT5..6) |

The Cube's eight MAIN outputs belong to its IO co-processor and get
OUT7..OUT14 when it is driven (ADR-0048 AO8).

## Output functions (ADR-0048 AO2)

Every output has one function, `OUTn_FUNC` (n = 1..16, read at boot,
`DISARMED_ONLY`): -1 the board default, 0 none, 1..12 the motor at that
frame position of `FRAME_TYPE`. A board with fewer outputs has all
sixteen parameters and ignores the rest. The servo codes (33..) and the
per-output values (`OUTn_DIS/MIN/MAX/FAIL`, `OUT_REV`) are AO4; the
protocol per timer group (`OUT_TIMk`) AO3.

The core sees no pin (ADR-0003): its config carries `board_outputs` (the
outputs the stage drives) and `board_functions`, the board file's default
function per output (a motor pin its `positions` entry or 0 for the
frame's default, a servo pin servo *k*, code 33 + k - 1).
`params::motor_outputs_valid` resolves -1 through it at arming and
refuses (`MotorOutputs`) when a frame position has no output or two, an
output names a motor position the frame lacks, or a motor is on an output
past the board's. A function that is not a motor is not counted.

## The output stage

`crates/firmware/src/motors.rs`, resolved once at boot from the board
image (`oxi_drivers::esc::plan`, host-tested): per output its driver and
its place there, with at most one DShot instance (one bit rate, the first
DShot output's; another rate waits for AO3 and that output stays silent)
and one timer-PWM instance for brushed, PWM and OneShot125 outputs. An
output that cannot be driven leaves a gap; nothing after it moves. Each
control step is one plain index loop over the table (ADR-0026), then each
driver's write: DShot frames from `dshot::esc_frames` as before (the
motor test, beeps and `MOT_REV` direction bursts mapped to the DShot
instance's order), brushed duty from `brushed::duties`, and a pulse from
`oxi_drivers::esc::pulse::pulse_us`.

Pulse outputs (`pwm`, `oneshot125`) run their timer at a tick that makes
the compare value the PWM-equivalent microseconds: 1 MHz for PWM (the
board file's `pwm_hz`, else 400 Hz), 8 MHz at 1 kHz for OneShot125
(125..250 us). A timer clock that is not a whole multiple of the tick is
refused at boot and those outputs stay silent (a F405 APB1 timer cannot
run OneShot125). Disarmed every pulse output is 1000 us, except the motor
test's one output (1000 us + throttle); armed a motor command `[0, 1]` is
1000..2000 us, a non-finite one 1000 us, an output without a motor
1000 us. The timers start with every compare at 0: no pulse until the
first step writes 1000 us; the panic handler turns them off again
(`pwm::stop_all`), and after a watchdog reset the pins carry no pulse
until the stage starts (ADR-0048 question 4).

| Board | Default table | What goes out disarmed |
|---|---|---|
| GEPRC GEP-F405-HD | OUT1..OUT4 DShot600 (one instance, as before) | DShot stop, beeps and direction bursts |
| Cube Orange / Orange+ | OUT1..OUT6 PWM at 400 Hz (TIM1, TIM4) | 1000 us on AUX1..AUX6 |

`SERVO_OUTPUT_RAW` reports OUT1..OUT8 as 1000 us + the per mille given;
the motor test (`DO_MOTOR_TEST`) takes OUT1..OUTn, any driven output.

## Ground station metadata

What the ground station's actuator page needs is fixed by the board file
and the firmware, so it is written at build, not sent at run time
(ADR-0048 section 4). `oxi_board::metadata::for_board` builds the board
image, reads it back and writes two files:

- `actuators.json`: `board` (uid, name); `outputs_v1`, one subgroup per
  timer group ("Group k (TIMx)", the board-file protocol, the protocols
  the timer can run: DShot only where every pin has a DMA stream in the
  image, `bidirectional` when the image can capture every pin's port;
  each channel's label (`labels`, else the pin), OUTn, pin, timer
  channel and board-file group; the per-channel parameters that exist,
  `OUT${i}_FUNC`); `functions_v1` (the `OUTn_FUNC` codes this firmware
  has); `mixer_v1` (the frame presets by `FRAME_TYPE`, rotors with
  position and spin, the board's `spin` applied).
- `general.json`: MAVLink's general metadata file (version 1), one
  `metadataTypes` entry of type 5 (actuators) with `uri`
  `actuators.json` and its `fileCrc`.

The firmware's `build.rs` writes them to `OUT_DIR/metadata/` and compiles
the general file's CRC-32 in; boardlint `--image-dir DIR` writes the same
files to `DIR/<uid>/`, and the Cube's bench command copies them to
`target/flash/metadata/`. On `MAV_CMD_REQUEST_MESSAGE` 397 the vehicle
answers `COMPONENT_METADATA` with `general.json` and that CRC
([MAVLink](../reference/mavlink.md)); the ground station finds the file
by CRC. Nothing is served from the vehicle yet (MAVLink FTP is ADR-0043
6.2's later stage); the parameter metadata (ADR-0043 PM5) will be a
second entry of the same general file.
