<!-- SPDX-License-Identifier: BSD-3-Clause -->
# Bench: Holybro Kakute H7

Board file `boards/kakute-h7.toml` (STM32H743, BOOT button, MAX7456 OSD,
four of its eight outputs as DShot motors). The owner's unit is a v1.5
(Betaflight 4.5.5 on arrival: board KAKUTEH7, manufacturer HBRO). The board's wiring was
taken from PX4's configuration for the "KakuteH7v1" (DL57); nothing in
it has been seen on this unit. It is also the board OxiBoot's H7 port is
benched on: those steps are ADR-0042 "H7 family (OB6)", H7-B0 to H7-B7,
and are cited by those ids, not repeated here. What has run is in
[`../hardware-status.md`](../hardware-status.md); this page is the list
of checks still open, with ids that a pull request and a bench run cite.

Every check: propellers off. **WRITES** marks a check that writes flash,
**MOTOR** one that spins a motor; each needs the owner's word at the
bench. A check is recorded by its id, the commit, the date and what was
seen; the cells of the status page change with it. The way back at every
step is the BOOT button held at power-up (the ROM loader).

The generic sequence of a bench run is the book's
[On the board](../book/src/contributing/testing.md#on-the-board).

## Open

| Id | Check | Precondition | Source |
|---|---|---|---|
| KH1 | **USB and boot.** After H7-B4 (firmware packed for H7-AB under OxiBoot, vectors at `0x08020400`): the firmware's USB enumerates (the 8 MHz crystal is right if it does), the boot STATUSTEXT names `kakute-h7` and the ready message, `firmware crc ok`, loop 1 kHz, 0 overruns. USB VBUS on PA8 (the file's `[boot] vbus`): OxiBoot's DFU wait starts on USB power and not on battery alone. | **WRITES** (through OxiBoot); USB only | `[board] hse_mhz`, `[boot]`; ADR-0042 H7-B4 |
| KH3 | **IMU rotation.** Bare board flat, top up, arrow forward, `BRD_ROT` 0: level reads roll and pitch near 0, accelerometer near -9.8 m/s^2 on body z; roll right +, nose up +, clockwise from above yaw rate +. Pass: `cw270` (PX4's yaw 270) loses its UNVERIFIED mark; otherwise the file gets the rotation seen. | USB only, after KH2 | `[sensor.imu0] rotation`, ADR-0045 |
| KH5 | **OSD.** The MAX7456 on SPI2 (CS PB12) answers at boot; with a camera and battery it draws over the picture. | camera, battery | `[osd]`, PX4 spi.cpp |
| KH6 | **Outputs.** DShot frames on the four listed outputs with ESCs unpowered (`motors 4`, `SERVO_OUTPUT_RAW`); then the motor test per output, one owner yes per motor, to fix the maker's M1..M4 against PX4's channel order (PB0, PB1, PB3, PB10). DShot on the H7 has not run on any board before this one. M5..M8 are not in the file (DMA streams, see its header). | ESCs, battery, **MOTOR** | `[out.motor]`, PX4 timer_config.cpp |
| KH7 | **RC UART.** A CRSF receiver on USART6 (PX4's RC port, the file's `crsf` default): ping answered, channels move (`RC_CHANNELS`). Then the pad labels of every UART (TX1/RX1 ..) against the silkscreen. | receiver (battery-powered, ask before arming) | `[uart.usart6]`, PX4 default.px4board |
| KH8 | **Battery ADC.** PC0 voltage against a meter, PC1 current; PX4's scales (voltage divider 11.2, 59.5 A/V) set as `BAT_V_SCALE` and the current parameter by hand (the board file has no scale field). | battery | `[adc]`, PX4 rc.board_defaults |
| KH9 | **LED.** PC2 lights when low: OxiBoot's blink (H7-B3) and the firmware's status LED. | USB only | `[board] led` |
| KH10 | **GNSS on UART4** (PD0/PD1, `ubx` default) and a module's compass on I2C1. | GNSS module | `[uart.uart4]`, `[sensor.mag0]` |

## Done

| Id | Check | Seen |
|---|---|---|
| KH2 | **IMU identity** at SPI4 PE4 | 2026-12-01, coordinator, firmware from the board file of `claude/kakute-h7-board-44100e`: the `mpu6000` probe read WHO_AM_I 0x47 (`imu: none answered, probe 47`), so the v1.5 carries an ICM-42688-P. With a test board file (`type = "icm42688p"`): `imu icm42688p spi4 rot 3 ... probe ok`, loop max 307 us, 0 overruns. The board file now lists `icm42688p` first, then `mpu6000` and `icm20689`; the H7 sensor setup tries each in turn (DL-new-h7probe). |
| KH4 | **Barometer** on I2C1 (PB6/PB7) | 2026-12-01, coordinator: with `type = "bmp280"` the H7 setup never tried the alternative and counted `baro: starting, err 235`; with a test board file (`type = "spa06"`): `baro spa06 101304 Pa 46.5 C err 0`, at 0x76. The board file now lists `spa06` first, then `bmp280`; the H7 probe tries both chips at 0x76, then at 0x77 (DL-new-h7probe). |
