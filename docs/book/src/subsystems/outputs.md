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
one timer across every `[out.*]` group. Group *k* takes its protocol from
`OUT_TIMk` (below).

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
per-output values (`OUTn_DIS/MIN/MAX/FAIL`, `OUT_REV`) are AO4.

## Protocol and rate per timer group (ADR-0048 AO3)

`OUT_TIM1`..`OUT_TIM8` (read at boot, `DISARMED_ONLY`; PX4's
`PWM_MAIN_TIMx` values) choose each group's protocol: 0 the board file's,
-5 / -4 / -3 DShot150 / 300 / 600, -1 OneShot125, 50..490 PWM at that
rate in Hz. `oxi_drivers::esc::plan` numbers the groups (`groups`) and
decides (`resolve`, host-tested); a value the group cannot run keeps the
board file's protocol, so the outputs still work, and arming is not
refused for it:

| Refused | Why |
|---|---|
| -2, 1..49, -8..-6 | not a protocol (bidirectional DShot is `MOT_BIDIR`, not a value here) |
| any value on a `brushed` group | a transistor, not an ESC: the board file's frequency is the only one |
| DShot on a group whose pins have no DMA in the image | ADR-0048 2.4, as `actuators.json` offers it (the DShot is GPIO-timed today, so a DMA driver can replace it without a new rule) |
| a rate the group's timer clock cannot make | `pulse::pulse_setup` |

A group whose own board protocol its timer cannot make is silent. The
rotating status texts carry one line for the groups, in group order:
`OUT_TIM D600 P400` (DShot600, PWM 400 Hz; `O125` OneShot125, `B328k`
brushed, `-` silent), `!` after a refused group and the line then a
warning. A ninth output timer has no parameter: its outputs keep the
board file's protocol (boardlint warns).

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
image and `OUT_TIMk` (`oxi_drivers::esc::plan`, host-tested): per output
its driver and its place there, with one DShot instance per DShot bit
rate (at most three, eight DShot outputs in all; the places are numbered
instance by instance) and one timer-PWM instance for brushed, PWM and
OneShot125 outputs, each timer at its own rate. An output that cannot be
driven leaves a gap; nothing after it moves. Each control step is one
plain index loop over the table (ADR-0026), then each driver's write:
DShot frames from one `dshot::esc_frames` decision over every DShot place
(the motor test, beeps and `MOT_REV` direction bursts in place order),
each instance sending its run of them; brushed duty from
`brushed::duties`; a pulse from `oxi_drivers::esc::pulse::pulse_us`.
Bidirectional DShot (`MOT_BIDIR` 1) needs one DShot rate (one capture of
the replies): with two, every output stays plain DShot and the
bidirectional line says so. `MOT_REV` has a bit for each of the sixteen
outputs. The DShot drivers (about 1.3 KB each) live in one static,
`motors::DSHOT`, made in place by `Motors::start_dshot` before the loop
timer starts and touched only by the control interrupt after it: inside
`Motors` they were copied through the boot frames, and with `main`'s poll
frame (which thread mode keeps under every interrupt) the F405 stack ran
into `.bss` and USB never came up (AO3 bench). For the same reason the
control state is built out of line (`install_ctrl` in the firmware's `install.rs`).

Pulse outputs (`pwm`, `oneshot125`) run their timer at a tick that makes
the compare value the PWM-equivalent microseconds: 1 MHz for PWM (the
board file's `pwm_hz` or `OUT_TIMk`, else 400 Hz; 50..490 Hz, which
boardlint checks), 8 MHz at 1 kHz for OneShot125 (125..250 us). When the
timer clock is not a multiple of 8 MHz (an F405 APB1 timer, 84 MHz),
OneShot125 runs at 4, 2 or 1 MHz with the compare shifted right to match
(`TimerSetup::shift`): the same microseconds at a 0.25 us step on 84 MHz.
Disarmed every pulse output is 1000 us, except the motor
test's one output (1000 us + throttle); armed a motor command `[0, 1]` is
1000..2000 us, a non-finite one 1000 us, an output without a motor
1000 us. The timers start with every compare at 0: no pulse until the
first step writes 1000 us; the panic handler turns them off again
(`pwm::stop_all`), and after a watchdog reset the pins carry no pulse
until the stage starts (ADR-0048 question 4).

| Board | Default table | What goes out disarmed |
|---|---|---|
| GEPRC GEP-F405-HD | OUT1..OUT4 DShot600 (one instance, as before); `OUT_TIM2` 400 gives OUT4 PWM 400 Hz | DShot stop, beeps and direction bursts; PWM 1000 us |
| Cube Orange / Orange+ | OUT1..OUT6 PWM at 400 Hz (TIM1, TIM4) | 1000 us on AUX1..AUX6 |

`SERVO_OUTPUT_RAW` reports OUT1..OUT16 (9..16 in the extension fields)
as 1000 us + the per mille given;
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
