<!-- SPDX-License-Identifier: BSD-3-Clause -->
# Hardware status

What runs on which board, what was measured there, and what has never
been seen on it (DL292). This page holds facts already written in an ADR
note, the roadmap or the decision log, with the source next to each; it
does not hold new measurements. The open checks per board, with ids, are
in [`bench/`](bench/); their ids carry the board's prefix (`GP` GEPRC,
`CO` Cube Orange, `KH` Kakute H7, `SW` SpeedyBee Wing, `ES` ESP32, `GO` Gemstone O1) so that they never read as a
roadmap step.

A cell says one of: **ran** (date, what was seen), **failed** (date,
symptom), **never run** (the code exists, the board has not run it),
**n/a** (the board has no such part), **none** (no code for it).

State of 2026-12-07, `main` at 0326847 (PR 184) and the review fixes of
open PR 185 (`claude/review-fixes`, d030e98), benched on the GEPRC (GP28)
and the Cube (CO19). The first real flight was flown on 2026-12-01 on the
GEPRC F405 HD: two short flights, defects found (bench GP24); no flight
since.

## Boards

| Board | Board file | MCU | On the bench | Bench page |
|---|---|---|---|---|
| GEPRC GEP-F405-HD v1 | `boards/geprc-f405-hd.toml` | STM32F405 | yes; first real flight 2026-12-01: two flights of 4 to 5 s, a 13.5 Hz roll oscillation (tuning) and three code defects, fixed in PR 147 (GP24). Runs `main` with the NN door (PR 160) and the F405 RAM fix (PR 165, CCM RAM for the log rings), `NN_ENABLE` 0, with the second-flight parameters; the NN door seen on board and over USB in shadow (GP27); not yet flown on it. Since 2026-12-07 runs the review fixes of PR 185 (`b670f38c`), disarmed on USB: the loop time equal to `main`'s, the ROM loader entered and left (GP28) | [geprc-f405-hd.md](bench/geprc-f405-hd.md) |
| Cube Orange | `boards/cube-orange.toml` | STM32H743 | yes, USB only; since 2026-12-07 runs the review fixes of PR 185 (`d030e983`), 65 s disarmed, 0 overruns (CO19); on 2026-12-03 the neural-network image (`claude/nn-firmware`, firmware `7e9cab2`, `NN_ENABLE` 0): the on-board runner and a USB companion seen in shadow (CO17); `RID_REQUIRED` 0 saved for the bench (the owner, 2026-12-03). PR 158 (estimator) merged after the hand-turning test (CO16, the owner). CO14 closed: the cable flex did not stall the link. Open: a compass calibration (CO18: failed 2026-12-03, set aside); once, after a parameter save and restart, USB did not come back until the cable was re-plugged (looked at again only if it recurs) | [cube-orange.md](bench/cube-orange.md) |
| Holybro Kakute H7 (v1.5) | `boards/kakute-h7.toml` (from PX4's configuration, DL373; unverified) | STM32H743 | yes, USB only; 2026-12-01: OxiBoot's H7 port benched (ADR-0042 H7-B0..B4, PR 143, DL372) and seen from a real power-up; the firmware runs (KH1), ICM-42688-P and SPA06 found, the alternatives probe verified (PR 144, DL374); no parameter save (ADR-0050, KH11); barometer I2C errors from the compass probe, a fix on branch `i2c-mag-baro-share` not benched (KH12) | [kakute-h7.md](bench/kakute-h7.md) |
| MicoAir H743 v2 | on branch `claude/micoair-h743-board-440b02`, not merged | STM32H743 | paused: the owner's boards do not enumerate on USB | none |
| Cube Orange+ | `boards/cube-orange-plus.toml` | STM32H757 | yes, USB only, since 2026-12-09: both cores. The M7 runs the control loop: worst step 373 us, 0 overruns. The M4 runs the GNSS task (P8b): the receiver search was seen, no fix yet (no receiver plugged). Sensors read: IMU ICM-45686, internal compass AK09918 (I2C4), both MS5611 barometers. Parameters are stored in FRAM (ArduPilot's data overwritten with the owner's consent). Not calibrated; the compass rotation is not verified (CP5) | [cube-orange.md](bench/cube-orange.md) (CP*) |
| T3 Gemstone O1 | `boards/gemstone-o1.toml` | TI AM67A (MAIN R5F; Linux on the A53 cores) | yes, over SSH to its Linux (ADR-0059): the R5F image starts under remoteproc (GO1), the loop runs at 1 kHz with the IMU, steps 201..254 us, max 342 us, 0 overruns (GO2, GO13); ICM-20948 and its AK09916 on MCU_MCSPI0 (GO6); the IMU orientation set (`cw180_flip`, GO12); OxiDeck over UDP through k3-bridge, which a systemd user unit starts at every boot (GO15, PR 189). Open: CRSF on UART1 (GO7, its overlay installed), parameters on the Linux file service (GO8), the motor test (GO9) | [gemstone-o1.md](bench/gemstone-o1.md) |
| SpeedyBee F4 Wing | none | STM32F405 | in hand, never connected | [speedybee-f4-wing.md](bench/speedybee-f4-wing.md) |
| Crazyflie 2.1+ | `boards/crazyflie-2-1.toml` | STM32F405 | set aside (DL296) | none; its record is roadmap track CF |
| ESP-WROOM-32 (no sensors) | none (portability check, `extras/esp32-sih`) | ESP32, two Xtensa LX6 | yes, USB only; ran 2026-11-29: the core in a simulated flight, bit for bit the host's, two cores over `Smp`, a real 1 kHz loop (DL361); boots under OxiBoot (DL362, bench ES6), its flash at 80 MHz QIO with the CPU on the PLL, paced at 1000 us as under ESP-IDF's bootloader (DL363, bench ES7); re-run 2026-12-06 with `main` 9240c17d: still bit for bit the host's, the step dearer (387/1059 us on one core), paced at 1500 us with 0 overruns (ES9) | [esp32.md](bench/esp32.md) |

## What runs

| Code path | GEPRC F405 | Cube Orange |
|---|---|---|
| Boot under its loader | ran 2026-11-26 under OxiBoot (ADR-0042 OB4 notes) | ran 2026-11-26 under the shipped bootloader (ADR-0033 BC7g, DL229) |
| OxiBoot install and update | ran 2026-11-26: installed through the ROM loader, updated over USB DFU, 106 parameters unchanged (OB4) | none (no H7 family file in OxiBoot) |
| OxiBoot hand-over contract (PR 93, OB4b) | ran 2026-11-27 (bench GP2): reboot, USB replug and a 73 s ROM loader session; the firmware watchdog under it never run (GP2b) | none |
| USB MAVLink | ran (roadmap "Where we are") | ran 2026-11-26: enumerates 0.5 s after start (BC7g) |
| Control loop at 1 kHz | ran 2026-11-26: worst 498 us at rest, no overruns (OB4); 2026-12-07 with the review fixes: worst 705 us against `main`'s 703 us, load 32 % on both, 0 overruns (GP28) | ran 2026-11-27 with everything merged to PR 106: no overruns; the step peaks at about 262 us with the barometer in it (bench CO3); 2026-12-07 with the review fixes: max 399 us, 0 overruns over 65 s (CO19) |
| Reboot to the loader | ran (OB4 items 2 to 5) | ran 2026-11-26 (BC7g) |
| ROM loader address from the MCU table (PR 185, open) | ran 2026-12-07: param1 97 brought up the ROM loader (`0483:df11`), a leave request started the firmware again, nothing written (GP28) | never run: the H743's address not seen on a board; the Cube refuses the command under its interim bootloader (CO19) |
| SPI flag waits bounded (PR 185, open) | ran 2026-12-07: `imu err 0`, barometer `err 0`, the OSD answering on SPI, no timeout in over a minute (GP28) | n/a (the H7 bus was already bounded) |
| IMU | ran: ICM-42688-P; axes seen 2026-11-26 (roadmap A2) | ran 2026-11-26: ICM-20602 on SPI4 answers, 0 errors (BC7h). ICM-20948 and ICM-20649: never run |
| IMU rotation from the board file | `cw180` verified on the bare board 2026-11-27 (bench GP1); the frame's `BRD_ROT` is GP1b (DL287, ADR-0045 part 5) | `imu0` (`cw0_flip`): verified on the Cube 2026-11-27 (bench CO2: roll +, pitch +, yaw rate +). `cw270_flip`, `cw0`: never run |
| Barometer | ran: DPS310; found by the candidate probe 2026-11-27 (DM2; BMP280 candidate host-tested only) | ran 2026-11-26: MS5611 on SPI1, 101.07 kPa, 0 errors (BC7h); the MS5611 on SPI4 never run |
| Barometer read outside the step | n/a (DPS310 path) | none: the MS5611 is read inside the step; the step peaks at about 262 us (2026-11-27, bench CO3) |
| Compass | never run (D2 drivers and task, code only) | ran 2026-11-27 (PR 105): the on-board AK09916 behind the ICM-20948 on SPI4, 637 to 642 mG indoors, `err` 0; the heading matched a phone compass (the owner). External compass on I2C2: never run |
| Compass calibration | never run (D3) | failed 2026-12-03: all eight attitudes, "readings inconsistent" (residual above 6 %), likely nearby metal or the heater; set aside (CO18) |
| Yaw without a compass (merged in PR 108, DL326) | never run | ran 2026-11-27: yaw held at rest without a compass, aligned at start with it; the position-mode refusal while armed is not seen yet (bench CO10) |
| GNSS | never run (D1, code only) | never run |
| ADS-B receiver (traffic port) | n/a (no traffic role in its board file; not built) | ran 2026-11-27: UART7 at 57600, the receiver's MAVLink 1 heartbeat parses, its message 203 skipped; no `ADSB_VEHICLE` indoors, so forwarding not yet seen (bench CO9) |
| Heater | n/a | none: driven by the IO co-processor, which has no driver; its state was not looked at (BC7h) |
| RC (CRSF) | ran 2026-11-26: 16 channels, link quality 100 % (roadmap) | never run |
| Battery voltage | ran 2026-11-18 and 2026-11-26: 6S, 21.92 V; `BAT_V_SCALE` 11.19 fits the meter (roadmap B1) | never run |
| Motor outputs (DShot), motor test | ran before 2026-11-21 (roadmap "bench-verified"); 2026-11-27 the AO2 output stage drives 4 DShot outputs; 2026-11-28 motor test per output: all four spun on USB with battery, vehicle parameters OUT1..4_FUNC 2/3/4/1 match its wiring (bench GP6) | 2026-11-27: AUX1..AUX6 driven at 1000 us disarmed (AO2, read back, no scope); motor test never run |
| Bidirectional DShot (`MOT_BIDIR` 1) | never run (roadmap B11) | never run |
| ESC identification | ran: four Bluejay ESCs (roadmap) | never run |
| Parameter store | ran: Save and reload (roadmap); two slots on this board not recorded; 2026-12-01 the PS1 branch (ADR-0050) read a format-2 table and wrote format 3 (GP25) | ran 2026-11-27 (PR 104): two slots in the FRAM, "loaded from FRAM"; `BRD_ROLL_OFF` saved and applied after a restart. A power cut during a Save: never run |
| On-board log, download | ran 2026-11-18 (roadmap B3); 2026-12-03 a boot's flash log downloaded whole, 3.58 MB (GP27); 2026-12-07 written with the review fixes, `drop 0`, not downloaded (GP28) | never run |
| Watchdog | not recorded (item 8 of the book's testing page is the check) | never run |
| OSD (MAX7456) | never run (roadmap E21, code only) | n/a |
| Version report (`AUTOPILOT_VERSION`, 0.1.0 plus git hash and board name, DL360) | ran 2026-12-01 with `main` 9023d64: `Oxipilot 0.1.0 (9023d642) geprc-f405-hd`, loop worst 450 us, 0 overruns (bench GP23) | ran 2026-12-01 with `main` 9023d64: `Oxipilot 0.1.0 (9023d642) cube-orange`, loop worst 249 us, 0 overruns (bench CO11) |
| Kill and return switch bands (`RC_KILL_*`, `RC_RTL_*`, PR 129, DL357) | ran 2026-11-29: the kill switch on channel 8 cut the motors (the owner; before the bands), the band image booted (GP21); the band with a transmitter is not yet seen | booted 2026-11-29 with the parameters listed; no RC on this board |
| Crash and runaway guards (PR 127, DL355) | booted 2026-11-29 (GP20); the guards themselves are bench GP19 | booted 2026-11-29 (CO bench, Done) |
| Flight | ran 2026-12-01: two short flights in Stabilize; a 13.5 Hz roll oscillation, take-off not detected, a false 8S cell count in the air, integrator wind-up on the ground (GP24) | never run |
| Merges PR 177 to 183 (NV2, NP1, NP4, NP6, FW8, RC1, NN_STRICT) | booted 2026-12-07 in the review-fix image (GP28); their functions never run | booted 2026-12-07 in the review-fix image (CO19); their functions never run |
| Review fixes of PR 185 (open): fence at take-off, the step's clock re-anchor, the log split | booted and ran 2026-12-07 disarmed, no `TimeRegression` (GP28); nothing armed | booted and ran 2026-12-07 disarmed, 65 s, no `TimeRegression` (CO19); nothing armed |
| Audit fixes of PR 95 and later merges (PR 97 to 101) | never run as a whole | ran 2026-11-27 (bench CO1): an image of `main` with the FRAM store, the compass and ADS-B branches booted, no overruns, 0 IMU errors |

## Unverified data

- `mcu/stm32f405.toml` and `mcu/stm32h743.toml` were written without the
  ST documents beside them; every entry is `verified = false` (roadmap E8).
- The Cube Orange's and Orange+'s board files are to be derived again
  from PX4's board support and bench measurement (DL290); until then
  their pins and sensor order are not re-derived.

## Rule

A pull request that changes what a board runs (firmware, platform layer,
drivers, OxiBoot, board or MCU files) updates the rows it touches here;
code that has not run says **never run**, and the pull request names the
bench items that will prove it. A bench run cites item ids and the commit,
and changes the cells. Whether a gate checks this is decided a week after
the page was added (DL292).
