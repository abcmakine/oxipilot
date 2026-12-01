<!-- SPDX-License-Identifier: BSD-3-Clause -->
# Bench: Cube Orange (and Orange+)

Board file `boards/cube-orange.toml` (STM32H743, one core; ICM-20602, ICM-20948 and an
MS5611 on SPI4; ICM-20649 and a second MS5611 on SPI1). The
second target of the roadmap after the GEPRC (DL296). What has run is in
[`../hardware-status.md`](../hardware-status.md). The Orange+
(`boards/cube-orange-plus.toml`, STM32H757) is not on the bench; its
file is data for the dual-core work (ADR-0033 BC8) and has no checks
here.

Every check: USB only, no battery, no RC, nothing on the outputs, no arm
command, unless the row says otherwise. **WRITES** marks a check that
writes flash; it needs the owner's word. Loading the firmware is item B5
of ADR-0033's "Bench list (coordinator)" in the BC7e notes; that list
also reads the bootloader first (B1 to B3).

The board file was written from another project's board definition;
by DL290 it is derived again from PX4's board support and from what
these checks measure, and another project's file is not opened for it.

## Open

| Id | Check | Source |
|---|---|---|
| CO2 | **Chip rotations.** The board level, then roll right, nose up, clockwise (ADR-0033 BC7f item S3): `imu0` (ICM-20602, `cw0_flip`) must read roll +, pitch +, yaw rate +. The ICM-20948 (`cw270_flip`) and ICM-20649 (`cw0`) are checked once the firmware reads them. Each code that passes is written into the board file and its UNVERIFIED mark removed. `imu0` passed on 2026-11-27 (see Done); the ICM-20948 and ICM-20649 remain. | DL286, ADR-0045 part 4 |
| CO3 | **Barometer out of the step.** Code first (the MS5611 is read with blocking SPI inside the step, about 245 us of the step's 257 us); then the loop line again: the step's worst without the barometer item, and the barometer's rate and error count unchanged. On 2026-11-27 (evening, `main` at ec14aeb) the line read `step max us baro 234 plain 232` and `baro ms5611 spi1 err 0`: the barometer adds about 2 us to the worst step. Whether that closes this item is to be checked against the code. | ADR-0033 BC7h notes |
| CO5 | **Heater.** The barometer read 48.9 C against the IMU's 41.8 C; the heater's state was not looked at. The board file says the heater is driven by the IO co-processor, for which the firmware has no driver (target 45 C). Read whether it runs under our firmware (it may be left on, or off), and the temperatures over ten minutes from a cold start. | ADR-0033 BC7h notes, question 5 |
| CO6 | **The other sensors.** The ICM-20948, the ICM-20649 and the MS5611 on SPI4 answer and give samples (ADR-0044 stage S0 reads all of them). | ADR-0044, DL280 |
| CO7 | **The step's time with the sensors in it**, measured on the board with CO1's firmware, before any step of ADR-0044 adds SPI bursts. | ADR-0033 BC7h notes |
| CO8 | **The registers behind the SPI fix.** The mode fault that the BC7h fix cured was inferred, not read from `SR`. Optional: read it once with the old order. | ADR-0033 BC7h notes |
| CO9 | **ADS-B traffic forwarded.** Outdoors, with an aircraft in range: the ADS-B line's `fwd` grows and OxiDeck shows `ADSB_VEHICLE` from the vehicle (5 Hz). Indoors on 2026-11-27 no report came, so forwarding is not yet seen end to end; there is no bench injector that proves it (PX4's fake traffic is flagged simulated and never forwarded). | DL318, `reference/mavlink.md` *ADS-B traffic* |
| CO10 | **Yaw without a compass**, the part not yet seen. Seen on 2026-11-27 (see Done): the yaw hold at rest and the alignment at start with the compass. Still to see: the position-mode refusal "no position, height or heading" (it needs the board armed; disarmed, "not armed" comes first), and a compass appearing after start that aligns the yaw with a heading reset (the Cube's compass is on the board, so this needs an external one on `i2c2`). | DL326, DL327 |
| CO14 | **USB link comes back without a power cycle** (DL-new, the stall of 2026-12-01). Seen on 2026-12-01 (see Done): a stall forced by a host that holds the port and stops reading; open: the cable flex below, which needs someone at the bench. Through `tools/bench/cube-flash.sh`, USB power, a capture script that keeps DTR on: (1) stream 30 s and turn the board by hand with the cable flexing, as during the compass calibration, then wiggle the plug in its socket a few times; (2) the stream either never stops or stops and comes back within about 5 s (the port may vanish and come back: the script reopens it); (3) the first `usbrx` line then shows `R` (re-attaches) and `k`; `R0` with a stream that never stopped means the stall was not reproduced; (4) with the port closed for 30 s (no program on it) and opened again, the stream comes back at once and `R` has not grown. Note `a`, `k`, `R` each time. | DL-new, book `getting-started/board.md` |

## Done

| Id | Check | Seen |
|---|---|---|
| CO13 | Vehicle class plumbing (ADR-0052 FW1, `4beef43`) through `tools/bench/cube-flash.sh`: bootloader CRC matched, `Oxipilot 0.1.0 (4beef433) cube-orange`, `params: loaded from FRAM`, no class fault at boot (the board file lists no `classes`, so multirotor). All 142 parameters read back the same as before the load (lists compared, 0 differences). Loop max 248 us, 0 overruns. | 2026-12-01, coordinator |
| CO14 (part) | USB re-attach (`2d5568c`) through `tools/bench/cube-flash.sh`: bootloader CRC matched, `Oxipilot 0.1.0 (2d5568c3) cube-orange`. (1) A 12 s capture with DTR on: normal stream (39 002 B), `usbrx ... a483 k0 R0` (the aborts are from before the port was opened). (2) The port opened with DTR on and not read for 30 s, so the host stopped taking packets: the board re-attached, Windows dropped the port under the open handle, and the read failed with "port closed". (3) A new 12 s capture right after: normal stream (39 282 B), `a738 k0 R1`. So a stopped IN direction with a host there comes back without a power cycle; `k0` means no abort left the endpoint enabled. The cable flex of the 2026-12-01 stall was not repeated (no one at the bench). A program that holds the port open without reading is dropped after 3 s and has to reopen it. | 2026-12-01, coordinator |
| CO12 | Parameter store PS1 (ADR-0050) with the first-flight fixes (`bf5757f`, merged as PR 146 and PR 147) through `tools/bench/cube-flash.sh`: the old format-2 FRAM table loaded, all 142 visible values the same as before the load (lists compared). Save, reset and reload work; both FRAM slots are now written by the new firmware (sequence numbers 2 and 3). The first boot printed `params: 1 stored values not applied`: one entry of the old table was not applied, not identified; the visible parameters are unchanged. | 2026-12-01, coordinator |
| CO11 | `main` 9023d64 (after PR 134 to 137) through `tools/bench/cube-flash.sh`: the bootloader CRC matched, `Oxipilot 0.1.0 (9023d642) cube-orange` (the version report of DL360), `firmware crc ok; slot A, interim`, params from FRAM, loop worst 249 us, 0 overruns, 0 IMU errors, `baro ms5611` err 0, 6 motor outputs framed; no RC on this board | 2026-12-01 |
| - | Bootloader read and first load (ADR-0033 BC7e B1 to B6) | 2026-11-26 (BC7e, BC7g notes) |
| - | First start: USB 0.5 s after start, loop at 1 kHz, heartbeat and status texts in OxiDeck, reboot through the bootloader | 2026-11-26 (BC7g, DL229) |
| - | ICM-20602 on SPI4 and the MS5611 on SPI1 answer, 0 errors, 101.07 kPa | 2026-11-26 (BC7h, DL231) |
| - | ADS-B receiver on UART7 (the standard carrier's): ports line `7:traffic` from the board file's default; at 57600 the receiver's MAVLink 1 heartbeat (`MAV_TYPE_ADSB`) parses, CRCs pass, and its message 203 (about 1 Hz, in no published MAVLink dialect) is skipped whole: `adsb7 1274B ok49 fwd0 sim0 unk48 crc0 FE/203 hb`. No `ADSB_VEHICLE` indoors | 2026-11-27 (DL318) |
| AO2 | Branch `feat/ao1-ao2-outputs` (40890c4) with `cube-flash.sh`: `COMPONENT_METADATA` CRC 0x664f8f1c (the build's); `motors 6`, AUX1..AUX6 now driven, `SERVO_OUTPUT_RAW` 1000 while disarmed; sensors and FRAM as before; 0 overruns, worst step 247 us. The pulse on a scope and a motor test per output not seen | 2026-11-27 |
| DM2 | Branch `feat/dm2-board-driver-sets` (03026f7), image with only the board file's drivers (8200 B smaller): `baro ms5611 100492 Pa` err 0, `imu icm20602 spi4 rot 4 probe ok`, `mag icm20948/ak09916 spi4 rot 7 612 mG err 0`, params from FRAM, ADS-B heartbeat parsed; 0 overruns, worst step 234 us | 2026-11-27 |
| CO1 | First run of everything merged since PR 95: an image of `main` with the FRAM store, the compass and ADS-B branches booted, 0 overruns, 0 IMU errors; the step peaks at about 262 us with the barometer in it (CO3 stays open) | 2026-11-27 |
| - | Drivers batch 1 and ADR-0047 on the board: an image of `main` at ec14aeb (PR 109, PR 110) loaded with `cube-flash.sh` after its sync fix (`bl-load.ps1`: the loop's `$ok` was the same PowerShell variable as the `OK` reply constant, so every good sync was refused). 1 kHz, 0 overruns, 0 IMU errors, worst step 234 us; `imu icm20602 spi4 rot 4 probe ok`, `mag icm20948/ak09916 spi4 rot 7 632 mG err 0`, `baro ms5611 spi1 err 0` (100510 Pa), params from FRAM, firmware CRC ok | 2026-11-27 |
| CO2 (imu0) | `imu0` (ICM-20602, `cw0_flip`): roll right gave roll +1.58 rad, nose up pitch +1.5 rad, clockwise from above yaw rate +0.47 and +0.98 rad/s with yaw increasing. The board file's UNVERIFIED mark is removed for `imu0` | 2026-11-27 |
| CO10 (part) | PR 108's image (merged with `main`) with no `[sensor.mag1]` (a local edit): `mag spi: not in board image`; at rest the yaw moved 0.008 rad in 60 s (gyro only; before the fix the filter turned it about 0.05 rad a minute). With the compass back the yaw aligns at start (-2.04 rad, where `main` read -1.93 in the same place). A disarmed PositionHold request was refused with "not armed" | 2026-11-27 |
| CO4 | On-board compass: `mag icm20948/ak09916 spi4 rot 7 637 mG err 0`, later 642 mG; yaw held at about 257 degrees for 15 s; the heading matched a phone compass (the owner). The external compass on I2C2 is not checked | 2026-11-27 (PR 105, DL311 to DL314) |
| - | Parameter store in the FRAM: `params: FRAM 32KB 25MHz A:old#1 B:ok#2`, "loaded from FRAM"; `BRD_ROLL_OFF` 10 saved, applied after a restart (roll -2.4 to -12.4 degrees), then set back to 0 | 2026-11-27 (PR 104, DL306 to DL310) |
| - | Image of `main` at e179301 (the code split PR 126, crash guards PR 127, small fixes PR 128, switch bands PR 129) loaded with `cube-flash.sh` (bootloader crc 0x96f14e8b matched): "firmware crc ok; slot A", "params: loaded from FRAM"; `loop us max 244 overruns 0 imu err 0`, step peak 244 us (baro 234); `imu icm20602 spi4 rot 4 probe ok`, `baro ms5611 101065 Pa err 0`, `mag icm20948/ak09916 spi4 rot 7 618 mG err 0`; the new `RC_KILL_LO`/`RC_KILL_HI` and `CRASH_AIR` are in the parameter list. Nothing armed, no motor test | 2026-11-29 |
