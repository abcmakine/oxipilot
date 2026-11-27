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
