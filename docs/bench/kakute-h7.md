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
| KH5 | **OSD.** The MAX7456 on SPI2 (CS PB12) answers at boot; with a camera and battery it draws over the picture. | camera, battery | `[osd]`, PX4 spi.cpp |
| KH6 | **Outputs.** DShot frames on the four listed outputs with ESCs unpowered (`motors 4`, `SERVO_OUTPUT_RAW`); then the motor test per output, one owner yes per motor, to fix the maker's M1..M4 against PX4's channel order (PB0, PB1, PB3, PB10). DShot on the H7 has not run on any board before this one. M5..M8 are not in the file (DMA streams, see its header). | ESCs, battery, **MOTOR** | `[out.motor]`, PX4 timer_config.cpp |
| KH7 | **RC UART.** A CRSF receiver on USART6 (PX4's RC port, the file's `crsf` default): ping answered, channels move (`RC_CHANNELS`). Then the pad labels of every UART (TX1/RX1 ..) against the silkscreen. | receiver (battery-powered, ask before arming) | `[uart.usart6]`, PX4 default.px4board |
| KH8 | **Battery ADC.** PC0 voltage against a meter, PC1 current; PX4's scales (voltage divider 11.2, 59.5 A/V) set as `BAT_V_SCALE` and the current parameter by hand (the board file has no scale field). | battery | `[adc]`, PX4 rc.board_defaults |
| KH9 | **LED.** PC2 lights when low: OxiBoot's blink (H7-B3) and the firmware's status LED. | USB only | `[board] led` |
| KH1b | **OxiBoot's DFU wait not on battery alone:** powered from the battery without USB, the firmware starts at once (no 5 s wait). | battery | `[boot] vbus`, KH1 |
| KH3b | **`cw270` loses its UNVERIFIED mark** in the board file (KH3 passed). | a board-file change | KH3 |
| KH11 | **Parameter save.** Save answers `params: no store in the board image`: the H7 has no parameter store in its image yet (ADR-0050). Pass: a value saved survives a power cycle. | USB only, after ADR-0050's store reaches the H7 | ADR-0050 |
| KH12 | **Barometer I2C errors with the compass probe.** With the compass in the image the barometer counts about 2 errors per 25 s; without it, 0 for 2.5 min. A fix on branch `i2c-mag-baro-share` (not benched): pass is 0 errors over minutes with the compass in the image. | USB only | KH4, KH10 |
| KH10 | **GNSS on UART4** (PD0/PD1, `ubx` default) and a module's compass on I2C1. | GNSS module | `[uart.uart4]`, `[sensor.mag0]` |

## Done

| Id | Check | Seen |
|---|---|---|
| KH1 | **USB and boot** | 2026-12-01, coordinator: the firmware's USB enumerates (the 8 MHz crystal is right), `firmware crc ok; H7-AB slot A`, `reset: power-on`; from a real power-up on USB power OxiBoot's 5 s DFU window was seen (VBUS on PA8). Loop max 280 to 307 us, 0 overruns, load 17 %. The battery-alone half is KH1b |
| KH3 | **IMU rotation** | 2026-12-01: the orientation confirmed by the owner with `cw270`; the gyro calibration accepted. The board-file mark is KH3b |
| - | Temperatures on USB | 2026-12-01: barometer about 46 to 47 C, IMU about 48 to 49 C, stable over 3 min |
| KH2 | **IMU identity** at SPI4 PE4 | 2026-12-01, coordinator, firmware from the board file of `claude/kakute-h7-board-44100e`: the `mpu6000` probe read WHO_AM_I 0x47 (`imu: none answered, probe 47`), so the v1.5 carries an ICM-42688-P. With a test board file (`type = "icm42688p"`): `imu icm42688p spi4 rot 3 ... probe ok`, loop max 307 us, 0 overruns. The board file now lists `icm42688p` first, then `mpu6000` and `icm20689`; the H7 sensor setup tries each in turn (DL374). |
| KH4 | **Barometer** on I2C1 (PB6/PB7) | 2026-12-01, coordinator: with `type = "bmp280"` the H7 setup never tried the alternative and counted `baro: starting, err 235`; with a test board file (`type = "spa06"`): `baro spa06 101304 Pa 46.5 C err 0`, at 0x76. The board file now lists `spa06` first, then `bmp280`; the H7 probe tries both chips at 0x76, then at 0x77 (DL374). |
