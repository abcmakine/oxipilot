<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0045: A chip's rotation on its board and the board's mounting in the vehicle

**Status:** Accepted (2026-11-28, owner, DL-new-adr45; proposed 2026-11-26 by a worker session for the coordinator;
decision-log rows DL281 to DL288). Touches ADR-0008 (board files),
ADR-0014 (`MAG_ROT`), ADR-0022 (the calibrations), ADR-0043 (where the
new parameters live).

## 1. Context

The Cube Orange lying flat on the desk refused to arm with "not level (or
IMU rotation wrong)" (2026-11-26). Its board file set no IMU rotation, so
the firmware read the ICM-20602 as `cw0` (status line `imu icm20602 spi4
rot 0`). The GEPRC F405's file has `rotation = "cw180"`, found with the
board in the owner's frame, where it sits upside down: part of that value
may be the owner's mounting, not the chip's placement. There was no
parameter for how the flight controller sits in the vehicle; `MAG_ROT`
existed for the compass only.

What the code did before this ADR:

- The board file's `rotation` (`crates/board/src/board.rs`, `Sensor::rotation`;
  eight codes, Betaflight's `sensor_align_e`, `crates/board/src/lib.rs`
  `Rotation`) goes into the board image as a code
  (`crates/board/src/image.rs`, `rotation_code`, `mount_rotation`).
- The firmware applied it in the control interrupt to the gyro and the
  accelerometer of every sample (`crates/firmware/src/main.rs`,
  `TIM6_DAC`, `platform_embassy::board::rotate`: the code in the chip's
  z-up frame, then forward-left-up to forward-right-down). The drivers
  report the chip's own axes; the core receives the body frame
  (`core_types::ImuSample`: "board rotation has been applied").
- `MAG_ROT` (-1..=7, `crates/core-autopilot/src/params/platform.rs`)
  replaced the image's compass rotation, read on every sample in
  `crates/firmware/src/mag.rs`.
- The six-side accelerometer calibration (`core-autopilot` `accel_cal`)
  stores `ACC_OFF_*` and `ACC_SCALE_*` per **body** axis, applied by the
  estimator after the rotation. There is no level-horizon calibration.
- The arming check `NotLevel` (`core-autopilot` `lib.rs`, `tilt_rad`)
  refuses when the estimate's body z is more than 30 degrees from down.

## 2. The reference

PX4 (read for behaviour, names and numbers; reading log of 2026-11-26)
keeps two rotations apart:

- **The chip on its board** is fixed per board in the board's sensor start
  script (`-R n` of each driver); its drivers first turn the chip's
  forward-left-up into forward-right-down, then apply that rotation.
- **The board in the vehicle** is `SENS_BOARD_ROT` (an enumerated
  rotation, reboot required) and three fine angles `SENS_BOARD_X_OFF`,
  `SENS_BOARD_Y_OFF`, `SENS_BOARD_Z_OFF` (degrees, +-45, default 0). The
  sensor's total rotation is `Dcm(Euler(x, y, z)) * rot(board rotation
  and chip rotation)`: the fine angles are applied last, as Euler angles
  (roll, pitch, yaw), to gyro, accelerometer and the internal compass.
- Its level-horizon calibration averages the estimator's roll and pitch
  for 0.5 s at rest (refusing a spread over 0.5 degrees, or a mean above
  0.8 rad) and writes them, composed with the old offsets, into
  `SENS_BOARD_X_OFF` and `SENS_BOARD_Y_OFF`; the yaw offset is manual.

## 3. Decision

1. **The board file's `rotation` is the chip's placement on the board
   only**: with it, the board lying flat the way its maker intends it
   mounted (top side up, arrow forward) reads level and forward. A
   user's mounting is never written there. The schema text says so
   (`Sensor::rotation`, `Rotation`, the book's board pages).
2. **The board's mounting in the vehicle is the user's**, four
   parameters, defaults zero:

   | Name | Type | Range | Default | Meaning |
   |---|---|---|---|---|
   | `BRD_ROT` | i32 | 0..=7 | 0 | coarse turn of the board in the vehicle, the same eight names as the board file, in the vehicle's frame |
   | `BRD_ROLL_OFF` | f32 | -180..=180 deg | 0 | roll of the board in the vehicle |
   | `BRD_PITCH_OFF` | f32 | -180..=180 deg | 0 | pitch of the board in the vehicle |
   | `BRD_YAW_OFF` | f32 | -180..=180 deg | 0 | yaw of the board in the vehicle |

   The order is PX4's: `v_vehicle = R(roll, pitch, yaw) * C(BRD_ROT) *
   FRD * chip(rotation) * v_chip`, with `R = Rz(yaw) Ry(pitch) Rx(roll)`.
   The fine range is half a turn, not PX4's 45 degrees: our coarse set
   has eight turns, not PX4's thirty-odd, so a board on its side needs a
   fine 90. The arithmetic is `oxi_board::mounting`; it folds everything
   into one matrix, so a sample costs one 3x3 product. A value that is
   not finite counts as zero, an angle is held within 180 degrees and a
   code outside 0..=7 is `cw0` (the table already clamps the ranges).
3. **They take effect at the next boot** (`DISARMED_ONLY`, "from the next
   boot"), as PX4's `SENS_BOARD_ROT`. The estimator's attitude, the gyro
   bias and the accelerometer and compass calibrations (stored per body
   axis) are all in the frame the mounting gives; changing it under a
   running estimator would make the attitude jump and leave the stored
   offsets on the wrong axes. A reboot starts the estimator in the new
   frame. After a change of `BRD_ROT` the six-side accelerometer
   calibration and the compass calibration are repeated (the ground
   station says so); a few degrees of fine offset move an offset of at
   most 3 m/s^2 by a few hundredths and do not need it.
4. **The compass.** `MAG_ROT` -1 means the compass is fixed to the board:
   the image's rotation, then the board's mounting, as the IMU. A
   `MAG_ROT` code is a module's own mounting in the vehicle (a GNSS
   module) and is applied alone, now as before. So once `BRD_ROT` is not
   zero, a board whose compass is in a GNSS module sets `MAG_ROT` (0 for
   a module mounted arrow forward, top up).
5. **The alignment tool computes in the ground station**, from the
   `ATTITUDE` roll and pitch it already receives, and writes the four
   parameters with `PARAM_SET`; no new MAVLink command, no firmware code
   beyond reading the parameters at boot. The firmware needs no averaging
   loop, no progress texts and no new event, and the ground station can
   show the two poses live. The contract is in the book
   (`subsystems/board-image.md`, "Board mounting and the alignment
   tool"); its arithmetic is tested in `crates/board/src/mounting/tests.rs`
   (`two_pose`), the reference the ground station's code is written and
   checked against. `MAV_CMD_PREFLIGHT_CALIBRATION` stays as it is
   (param1 gyro, param5 1 six-side, param2 compass); param5 2 (PX4's
   level horizon) stays unsupported.

## 4. The Cube Orange and Orange+

From PX4's start scripts for these boards (`rc.board_sensors`), turned
into this schema's codes: a PX4 rotation `P` acts after forward-left-up
to forward-right-down (`F = diag(1, -1, -1)`), ours before it, so our
code is the one whose matrix is `F P F`.

| Board | Place | Chip | PX4 `-R` | Ours |
|---|---|---|---|---|
| Orange | SPI4 PC13 | ICM-20602 | 12, pitch 180 | `cw0_flip` |
| Orange | SPI4 PE4 | ICM-20948 | 10, roll 180 yaw 90 | `cw270_flip` |
| Orange | SPI1 PC2 | ICM-20649 | none | `cw0` |
| Orange+ | SPI4 PC15 | ICM-42688-P or ICM-45686 | 10, roll 180 yaw 90 | `cw270_flip` |
| Orange+ | SPI4 PC13 | ICM-42688-P or ICM-45686 | 6, yaw 270 | `cw270` |

All are marked UNVERIFIED in the board files until the bench check
(level, roll right, nose up, clockwise). The firmware reads the first
IMU that answers (BC7f), so only `imu0` is checked by a bench run; the
others stay unverified until they are read. The board files no longer
cite another project's rotation names.

## 5. The GEPRC F405

Its file keeps `cw180`, marked under review. The bench decides, with the
bare board (or the frame held so that the board is) flat, top side up,
arrow forward, `BRD_ROT` 0, reading `ATTITUDE` and the accelerometer:

| Observation | Board file | Owner's `BRD_ROT` in the frame |
|---|---|---|
| body z about -9.8 m/s^2, roll and pitch near 0; roll right, nose up, clockwise give `rollspeed`, `pitchspeed`, `yawspeed` all positive | stays `cw180` | 6 (`cw180_flip`) if the board is rolled over in the frame, 4 (`cw0_flip`) if pitched over (arrow backward) |
| body z about +9.8 (roll near 180); `rollspeed` +, `pitchspeed` -, `yawspeed` - | `cw0_flip` | 6 (`cw180_flip`) |
| body z about +9.8; `rollspeed` -, `pitchspeed` +, `yawspeed` - | `cw180_flip` | 4 (`cw0_flip`) |
| anything else | stop: not a flip of `cw180`; report the three signs | - |

Rows 2 and 3 keep the vehicle exactly as it reads today in the frame
(`C(6) chip(cw0_flip) = C(4) chip(cw180_flip) = chip(cw180)`). The
GNSS module's compass then needs `MAG_ROT` set (part 3.4).

## 6. Where the parameters live

ADR-0043 puts a group beside its reader; for the platform's groups that
is `crates/core-autopilot/src/params/platform.rs` until PM3
(`SensorParams`, beside `MAG_ROT`). The four fields are appended at the
end of that group, the last of the table, so no field the step reads
moves.

## 7. Size and hot path

The rotation is applied inside the step: the control interrupt's two
calls to `platform_embassy::board::rotate` (a match on the code) become
two calls to `platform_embassy::board::mount`, a 3x3 product with the
matrix held in `Ctrl` and built once at boot. Measured on the GEPRC
F405 release build (2026-11-26, `llvm-size`, the `boyut` gate's sums):

| | flash | RAM |
|---|---|---|
| before (`4876590`) | 319 120 B | 99 708 B |
| after | 321 172 B (+2 052) | 99 860 B (+152) |

`hotpath` (the tool run on both builds; the base build matches the
baseline): `TIM6_DAC` reaches 184 functions instead of 183, 39 977
instructions instead of 39 928. New are `board::mount` (27 instructions,
2 call sites, replacing `board::rotate`, 37) and `SensorParams::put`
(42 instructions, now out of line; `Params::put` shrank from 288 to 277).
The baseline was accepted with this ADR as the reason.
