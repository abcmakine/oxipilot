# Clean-room policy

Purpose: to protect copyright cleanliness, which is the precondition of dual
licensing. A single line of copied GPLv3 code permanently destroys the
possibility of a commercial license.

This policy is read and accepted by everyone who contributes to the project.

## Rules

1. **Code is not copied.** Source code cannot be copied from ArduPilot, PX4,
   Betaflight, INAV or any other autopilot project, translated line by line,
   or pasted and renamed. This also applies to comments and table data.

2. **Reading as reference is free.** Architectural ideas, protocol
   interpretations and algorithm approaches may be read. Ideas are not
   copyrighted; the expression is.

3. **Sensor datasheets are the primary source.** Register maps and
   initialization sequences are taken from the manufacturer's datasheet, not
   from another project's driver. The source is stated in the doc header of
   the driver module.

4. **A record is kept.** The table below records who read which source and
   what they wrote. In certification and in a possible copyright claim, this
   is the primary defense.

5. **If in doubt, ask.** If there is hesitation about the origin of a piece,
   it is not merged.

## Reading log

| Date | Person | Source read | Module written | Note |
|---|---|---|---|---|
| 2026-09-10 | (project owner) | Betaflight unified target — only the format approach | `boards/` TOML schema | No code was read; only the idea of defining a board through configuration was taken as a reference |
| 2026-11-01 | Claude (A8) | ST DS8626 (alternate function mapping), ST RM0090 (DMA request mapping) — the documents could not be opened in this session; from the author's knowledge of the ST documents | `mcu/stm32f405.toml` | No other autopilot project's target/pin file was read. All entries are `verified = false`; it does not go to hardware without being compared against the documents |
| 2026-11-01 | Claude (A8) | Plan §5.3 and §6.6 (in-project) | `oxi-board`, `tools/boardlint`, `boards/ornek-f405.toml` | The example board is fictional; the pin layout was not taken from a real product |
| 2026-11-11 | Claude (F12) | Public datasheets: TDK ICM-42688-P, Infineon DPS310, Bosch BMP280; u-blox interface descriptions; public SBUS/CRSF/DShot frame descriptions | `crates/drivers` | No driver code of another project read; ICM-42688-P and DPS310 traces written from datasheets, to be replaced by hardware recordings |
| 2026-11-11 | Claude (F13) | PX4 and ArduPilot user documentation on geofence actions (from prior knowledge) | `core-compliance` | Cause and effect only; no source file read |
| 2026-11-11 | Claude (owner decision) | INAV `src/main/target/GEPRCF405/target.h` and `target.c` (GPL-3.0), read only as a hint of which MCU pin each part of the GEPRC F405 board is wired to | `boards/geprc-f405-hd.toml`, new pin/DMA entries in `mcu/stm32f405.toml` | Owner decided on 2026-11-11 that reading the board's wiring as a hint is not copying. Nothing copied: the TOML uses Oxipilot's own schema; alternate functions and DMA come from ST DS8626/RM0090 knowledge (verified = false); every connection is to be confirmed on hardware by Oxipilot's own probe. Board identity read from the board itself (Betaflight `version`/`status`: ICM-42688-P, DPS310). |
| 2026-11-13 | Claude (owner request) | DPS310 drivers of Betaflight, INAV, PX4 and ArduPilot (GPL), read only for how they choose the temperature sensor and whether they apply a temperature workaround | `crates/drivers/src/baro/dps310.rs` | Owner asked to look at how other controllers handle this sensor after a wrong temperature on the GEPRC F405. Learned facts only: all four use COEF_SRCE; INAV and ArduPilot write Infineon's fuse-bit workaround (five register writes from Infineon's own public library) in idle mode. No code copied; the sequence is vendor knowledge, written in Oxipilot's own structure. |
| 2026-11-14 | Claude (owner request) | Betaflight `io/vtx_smartaudio.c` and INAV `io/vtx_smartaudio.c` (GPL), read for the SmartAudio line settings and frame details | `crates/drivers/src/vtx/smartaudio.rs`, `platform-embassy` UART options | Facts only: 4800 baud, 2 stop bits, one wire, Betaflight push-pull with pull-down, INAV no pull; request CRC from 0xAA, reply CRC from the command byte, echo has an odd command byte, v2.1 power in dBm with bit 7 set. Parser and frames written in Oxipilot's own structure; no code copied. |
| 2026-11-14 | Claude (owner request) | PX4 `land_detector/MulticopterLandDetector.cpp`, `mc_hover_thrust_estimator/zero_order_hover_thrust_ekf.{hpp,cpp}` (BSD-3); ArduPilot `ArduCopter/land_detector.cpp`, `AP_Motors/AP_MotorsMulticopter.cpp` `update_throttle_hover` (GPL), read for how they detect a landing and learn the hover throttle | `crates/core-autopilot/src/lib.rs` (`update_landed`, `learn_thrust_gain`) | Ideas only, no code or constants: landing is staged and needs low thrust before it is believed (PX4: ground contact, maybe landed, landed; ArduPilot: motors at the lower limit); the hover throttle is learned in flight instead of asked. Our form differs: a thrust ramp as the test, and a gain from the body-z accelerometer with a first-order filter (not PX4's EKF, not ArduPilot's throttle average). |
| 2026-11-14 | Claude (owner request) | ArduPilot `AP_BLHeli/AP_BLHeli.cpp` (`RVMASK`), `AP_HAL_ChibiOS/RCOutput_serial.cpp` (reversed mask), `AP_HAL/RCOutput.h` (DShot command codes), `RC_Channel/RC_Channel.cpp` (`read_6pos_switch`) (GPL), read for motor direction and the mode switch | ADR-0015 | Facts and ideas only: DShot commands 20/21 sent from the controller instead of stored in the ESC, ten repeats; a six-position mode switch on one channel. Our switch bands are our own. |
| 2026-11-15 | Claude (owner request) | Betaflight `flight/mixer_init.c` (`mixerQuadP`, `mixerHex6X`, `mixerHex6P`, `mixerOctoFlatP`, `mixerOctoFlatX`) (GPL), read for motor order, positions and spin of common frames | `core_vehicle::Frame`, `sim_vehicles::frames`, OxiDeck Motors picture (ADR-0016) | Facts only: which motor sits where and which way it spins, so boards wired for Betaflight need no reassignment. Positions normalised to a unit arm, our own allocation. |
| 2026-11-15 | Claude (owner request) | Betaflight `drivers/vtx_table.c` (band frequency table) and `io/vtx_smartaudio.c` (command numbers) (GPL), read for the SmartAudio "set channel" command and the 5.8 GHz band order | `smartaudio::set_channel`, `VTX_BAND`/`VTX_CHANNEL`, OxiDeck VTX frequency list | Facts only: set channel is command 3 with the index `band * 8 + channel`; bands A, B, E, F, R and their public frequencies. |
| 2026-11-16 | Claude (owner request) | Betaflight `io/vtx_tramp.c` and `io/vtx_smartaudio.c` (GPL), read for the Tramp frame and field order and the SmartAudio set-frequency, set-mode and v1/v2 power values; Betaflight `config` repository `configs/GEPR/GEPRCF405/config.h` (GPL) and INAV `target/GEPRCF405/target.h` (GPL), read for the board's UART, LED and motor pads | `oxi_drivers::vtx::tramp`, `smartaudio` additions, `boards/geprc-f405-hd.toml` | Facts only: Tramp is 16 bytes `0F cmd ... sum 00` at 9600 baud with `r`/`v` queries and `F`/`P`/`I` settings; SmartAudio command 4 sets a frequency, 2.1 enters pit mode with 0 dBm; UART3 PC10/PC11, UART4 PA0/PA1, UART5 PC12/PD2, LED0 PC14, LED1 PC15, beeper PC13, motor pads 5-7. Parsers and the level model are Oxipilot's own. |
| 2026-11-16 | Claude (owner request, audit fixes) | Betaflight `common/sensor_alignment.h` (`sensor_align_e`), `sensors/boardalignment.c` (`alignSensorViaRotation`), `io/vtx_smartaudio.c` (2.1 settings reply) and `drivers/vtx_table.h` (`VTX_TABLE_MAX_POWER_LEVELS`) (GPL), read to check our rotation codes and the SmartAudio power level list | `oxi_board::Rotation`, `oxi_board::image::mount_rotation`, `smartaudio` settings parser | Facts only: what each of the eight alignment names does to x, y, z (written as our own table and tests); a 2.1 reply carries count + 1 levels, the first being 0 dBm (pit mode). No code copied. |
| 2026-11-11 | Claude | MSP v1 framing and the `MSP_RAW_IMU`/`MSP_ATTITUDE`/`MSP_ALTITUDE` payloads as publicly documented | `tools/msp-bench` | Protocol facts only; no Betaflight code read. Accelerometer scale measured on the board (2048 counts per g in Betaflight 2025.12). |
| 2026-11-16 | Claude (owner request) | How others schedule the estimator: PX4 `ekf2/module.yaml` (`EKF2_PREDICT_US`), `EKF/ekf.cpp` (`Ekf::update` order), `EKF/imu_down_sampler`, `EKF/estimator_interface.cpp`, `WorkQueueManager.hpp` (BSD-3); ArduPilot `AP_NavEKF3.cpp` (`UpdateFilter`), `AP_NavEKF3_core.h` (`EKF_TARGET_DT`), `AP_NavEKF3_Measurements.cpp`, the `magFusePerformed` / `*FusionDelayed` lines of the fusion files (GPL); INAV `navigation_pos_estimator.c`, `fc_tasks.c`; Betaflight `imu.c` (GPL) | ADR-0012 (planned revision), `core-estimator` | Scheduling ideas only (filter rate, which work shares a step, what waits a frame); no code, constants or structure copied |
| 2026-11-17 | Claude (owner request, DShot root cause research) | Betaflight `pg/motor.c`, `config/config.c` (protocol/PID-denominator rules), `platform/common/stm32/dshot_bitbang_shared.c` (`isDshotBitbangActive`), `dshot_bitbang_impl.h`, `dshot_dpwm.h`/`.c`, `platform/STM32/pwm_output_dshot.c`, `drivers/dshot.c`, `fc/core.c`, `flight/pid.c`, `target/STM32F405/target.h` (GPL) and `betaflight/config` `configs/GEPR/GEPRCF405/config.h` (GPL, web); ArduPilot `AP_HAL/RCOutput.h`, `AP_HAL_ChibiOS/RCOutput.cpp`, `SRV_Channel/SRV_Channels.cpp` (GPL); PX4 `stm32_common/include/px4_arch/dshot.h` (BSD-3); INAV `drivers/pwm_output.c` (GPL); ESC side from the web: Bluejay `Bluejay.asm`, `Modules/Isrs.asm`, `DShot.asm`, `Macros.asm`, `CHANGELOG.md` (GPL-3.0), BLHeli_S `BLHeli_S.asm`, `A.inc` and the BLHeli_S / BLHeli_32 manuals (GPL-3.0 / documentation), AM32 `Src/signal.c`, `dshot.c`, `main.c`, `Mcu/f051/Src/IO.c` (GPL-3.0) | Motor output root cause; `platform_embassy::dshot`, `oxi_drivers::esc::dshot` (bit high times 7/20 and 14/20, Betaflight's ratio) | Timing behaviour and constants only (bit and high times, thresholds, detection order, frame-rate limits, what is sent while disarmed); no code copied |
| 2026-11-17 | Claude (owner request, ESC passthrough research) | Betaflight `io/serial_4way.c`, `serial_4way_avrootloader.c`/`.h`, `serial_4way_impl.h`, `serial_4way.h`, `msp/msp.c` (passthrough and `MSP_SET_ARMING_DISABLED`), `drivers/dshot.h`, `drivers/dshot_bitbang_decode.c` (GPL; the CRC routine in `serial_4way.c` is BSD by F. Nadeau); INAV `io/serial_4way.c` (GPL); ArduPilot `AP_BLHeli/AP_BLHeli.cpp`, `GCS_MAVLink/GCS.cpp` and `GCS_Common.cpp` (alternative protocol), `AP_HAL_ChibiOS/RCOutput.cpp` (serial output) (GPL); PX4 `drivers/dshot/DShot.cpp`, `DShotCommon.h`, `esc/AM32Settings.cpp`, `drivers/drv_dshot.h`, `module.yaml`, `VehicleCommand.msg` (BSD-3); from the web: esc-configurator `src/utils/Msp.js`, `Serial.js`, `FourWay.js`, `Hardware/Silabs.js`, `Hardware/Arm.js`, `sources/*/eeprom.js`, `Containers/App/index.jsx` (AGPL-3.0), AM32 configurator `components/SerialDevice.vue`, `src/communication/msp.ts`, `direct.ts` (no licence file found), AM32-bootloader `bootloader/main.c` (GPL-3.0); already in the scratchpad: Bluejay `Bluejay.asm`, `DShot.asm`, BLHeli_S `BLHeli_S.asm`, `A.inc`, AM32 `main.c`, `dshot.c` (GPL-3.0), BLHeli_S / BLHeli_32 manuals (documentation) | ADR-0018; `oxi_esc` (frames, CRC-16/ARC, client, identification, simulated bootloader), `platform_embassy::onewire`, firmware `escid.rs` (E14, 2026-11-17: the same files re-read for the connect string and its CRC over `BLHeli` only, the 9-byte connect reply and signature byte order, read reply layout, keep-alive answer, per-byte timeouts, AM32 flash-size codes and EEPROM addresses, Bluejay/BLHeli_S settings offsets and layout revisions) | Protocol behaviour only: 4-way frame layout, command and ACK numbers, timeouts, CRC kinds, bootloader baud rate, init string, device signatures, how each ESC family enters and leaves its bootloader, settings offsets, which MSP messages the configurators send, DShot command numbers and repeat rules. No code copied, no source file changed |

## Rule for adding dependencies

Adding a new crate is a license decision. Acceptance criteria:

- The license must be MIT / Apache-2.0 / BSD / ISC / Zlib.
- The dependency tree must also pass the same criterion (the CI scan enforces
  this).
- It must support `no_std` (for the core and driver layers).
- It must be maintained; abandoned crates are not vendored, and are rewritten
  if needed.
