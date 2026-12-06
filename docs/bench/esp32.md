<!-- SPDX-License-Identifier: BSD-3-Clause -->
# Bench: ESP32 (ESP-WROOM-32, portability check)

An ESP-WROOM-32 (ESP32 rev 3.0, two Xtensa LX6 cores at 240 MHz, 4 MB
flash, CP2102 USB serial) with no sensors. There is no board file: the
core runs with the simulated vehicle on the chip (`extras/esp32-sih`,
its README has the commands), as a check that the core ports to a chip
family the project has no board for (DL361). It is not part of the
gates. Ids carry the prefix `ES`.

## Open

| Id | Check | Source |
|---|---|---|
| ES5 | The worst tick jitter of the paced run (519 us against 4 us mean): which code still in flash causes it | ES4 |
| ES8 | Updating the firmware through OxiBoot over UART (ADR-0042 OB-E2) | ES6 |

## Done (2026-11-29)

The flight: a ground station up from the start (`RC_NEED` 0), arm at 5 s,
take-off to 2 m at 5.5 s, land at 15 s, end at 22 s; 1 kHz model time,
22 000 steps; the 2 kg quad of `sim-vehicles`. The plant (sensor models,
physics) and the pilot (`Autopilot::step`) exchange one plain message
each way per step.

| Id | Check | Result |
|---|---|---|
| ES1 | The core builds for `xtensa-esp32-none-elf` unchanged and flies on one core | Ran: the host's flight bit for bit: highest 1.977 m, 1.916 m at 14 s, touchdown 17.697 s at 0.766 m/s, Disarmed, events 5/109/0, motor sum 2.978862e4. Core step 3680 us mean (flash DIO 40 MHz), 1246 us mean, 2275 us worst (QIO 80 MHz) |
| ES2 | The same flight on the two cores over `oxi-bus` `Smp` topics: plant on the APP core, pilot on the PRO core (the lane's first run on silicon, ADR-0031 decision 4) | Ran: the same flight bit for bit; motors to plant 11 us mean, 40 us worst |
| ES3 | The image uses the FPU | Yes: thousands of `mul.s` and `add.s`, no soft-float calls; the cost was code fetched from flash through the 32 KB cache |
| ES6 | OxiBoot as the second-stage bootloader (ADR-0042, DL362), booting the two-core `esp32-sih` image | Ran: flash id 0x5e4016; DIO 40 MHz: all three flights bit for bit the host's, core step 330 us mean, 1153 us worst; firmware QIO 40 MHz (OxiBoot's own header stays DIO): bit for bit, 285 us mean, 857 us worst, paced at 1500 us with 0 overruns, tick jitter 4/825 us. A QIO header on OxiBoot itself does not boot (the ROM reads it before QE is set) |
| ES7 | Flash at 80 MHz under OxiBoot (DL363): a firmware header asking for 80 MHz makes OxiBoot move the CPU to the PLL at 80 MHz before the jump, as ESP-IDF's bootloader leaves it, the extra dummy cycles found by read-back | Ran (oxiboot.bin of 9424cee, flash 0x5e4016). Round 1 (ESP-IDF's extra dummy cycles) was refused on the PLL; the restore put the CPU back on the XTAL and it booted at DIO 40 MHz, flights bit for bit. The diagnostic sweep (`esp32-diag`): the PLL and an 80 MHz APB work, and no extra dummy cycle reads right at 40 and 80 MHz, one or more wrong. Round 2, the extra cycles by read-back: DIO 80 (`oxiboot: firmware asks DIO 80 MHz: DIO 80 MHz, CPU on the PLL at 80 MHz (extra dummy 0, spi0 clock 0x80000000)`): core step 291/971 us on one core, 285/837 us on two; paced at 1500 us, 0 overruns, jitter 5/763 us. QIO 80 (the same line with QIO): core step 263/762 us on one core, 260/686 us on two (PRO), plant 92/545 us (APP), cross-core 2/32 us; paced at 1000 us, 0 overruns, 0 late readings, jitter 4/513 us, wall 21.999 s: ESP-IDF's bootloader at QIO 80 gave 261/682 us at 1000 us. Every flight bit for bit the host's (motor sum 2.978862e4, touchdown 17.697 s at 0.766 m/s, Disarmed) |
| ES4 | The step's hot path in IRAM (`ld/rwtext_hook.x`, placement only), the pilot paced at a fixed tick | Ran: core step 261 us mean, 682 us worst; plant 93/551 us; motors to plant 2/34 us; paced at 1000 us: 22 s of flight in 22.0 s, 0 overruns, 0 late readings, tick jitter 4 us mean, 519 us worst; the flight still bit for bit the host's |

For scale, the GEPRC F405 at 168 MHz: about 205 us typical, 603 us
worst for its control step ([timing](../book/src/architecture/timing.md)).

## Re-run (2026-12-06)

The same flight on main 9240c17d (the core with the navigator's triplet,
lent plan storage, the network checks and the plane code since ES7), the
image written to slot A under OxiBoot (`espflash write-bin 0x10000
target/esp32/sih.img`; OxiBoot at `0x1000` untouched), QIO 80 MHz.

| Id | Check | Result |
|---|---|---|
| ES9 | Today's core on the board: still the host's flight, and its cost | Ran: all three flights bit for bit the host's of the same commit (highest 1.977 m, 1.916 m at 14 s, touchdown 17.698 s at 0.766 m/s, Disarmed, events 5/109/0, motor sum 2.978986e4; the reference moved from ES7's because the core changed). Core step 387/1059 us on one core (ES7: 263/762), 308/982 us on two (260/686); plant 74/537 us; cross-core 2/38 us; paced at 1500 us: 0 overruns, 0 late readings, jitter 11/507 us. The core grew about 20 to 45 % in time since ES7; at 1000 us this board has little room left, which is what ADR-0058 RC2 (navigator and fence at a rate in Hz, staggered) is for |

## What it shows, and what it does not

- The core crates build for Xtensa with no change; the rules that made it
  possible were already in place (no `f64`, time as an argument, no
  allocation after init, no global state).
- x86-64 and Xtensa give the same outputs at every step.
- The `Smp` lane carried 44 000 messages across two cores with no torn or
  lost message (the flight would differ).
- At 1 kHz the pilot used 26 % of the period on average, 68 % at worst.
- Not exercised: a real IMU driver, a sensor bus, outputs, the firmware's
  tasks. IRAM is nearly full (all of libm overflowed it by 6.6 KB). The
  image boots through ESP-IDF's second-stage bootloader or through
  OxiBoot (ES6), at 80 MHz QIO under both (ES7).
