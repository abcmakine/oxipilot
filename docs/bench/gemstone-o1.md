<!-- SPDX-License-Identifier: BSD-3-Clause -->
# Bench: T3 Gemstone O1 (TI AM67A)

The flight controller on the AM67A's MAIN R5F, Linux on the A53 cores as
the flight computer (ADR-0059). Board file `boards/gemstone-o1.toml`,
MCU table `mcu/am67a.toml`, image built from `crates/firmware-k3`
(`cd crates/firmware-k3 && cargo build --release --target
armv7r-none-eabihf`). The board is reached over SSH to its Linux and the
image is started with embassy-k3's `r5f-run` (ADR-0059 Decision 15). Only
the coordinator loads images, arms and drives motors, and tells the
embassy-k3 session before using the board (that session tests on it
too). Ids carry the prefix `GO`.

Before the first run: the `gemstone-o1-r5f` device tree overlay of
embassy-k3 is installed (the R5F owns MCU_MCSPI0; `install-r5f-overlay.sh`)
and `r5f-run` is set up (`install-r5f-run.sh`).

## Open

Stage K1 only builds the image; nothing below has been run.

| Id | Check | Stage | Source |
|---|---|---|---|
| GO1 | The K1 image starts under remoteproc: the boot line `Oxipilot 0.1.0 (K3, stage K1)` in `/sys/kernel/debug/remoteproc/*/trace0`, and `stop` ends it cleanly | K1 image | ADR-0059 K1 |
| GO2 | The control loop at the image's `loop_hz` (`PeriodicTimer`, VIM priority 0): loop time and the overrun counter (`PeriodicTimer::overruns`) read over the link | K2 | Decision 6 |
| GO3 | The link over RPMsg: heartbeat and attitude at the ground station through the Linux bridge (`tools/k3-bridge`, MAVLink over UDP) | K2 | Decision 7 |
| GO4 | The watchdog trip: a step held past the RTI timeout cuts every EPWM output (FIQ callback, `Trip::trip`), Linux keeps running; `clear_trip` only on the arming path | K2 | Decision 10 |
| GO5 | The EPWM outputs on header pins 29, 31, 33, 32 with a scope or logic analyser, motors not powered: OneShot125 pulses, all low after a trip | K2 | Decision 12 |
| GO6 | The sensors answer on MCU_MCSPI0: ICM-20948 (CS3, 7 MHz), its AK09916, LPS22DF (CS1, 8 MHz, needs a driver first); the board's rotation measured by hand (the board file's `rotation` is `cw0`, unverified) | K3 | Decision 4 |
| GO7 | CRSF on UART1 (header pins 8 TX, 10 RX): sticks read. Needs the Linux overlay that reserves UART1 (`serial@2810000`) for the R5F; the owner installs it, not yet confirmed | K4 | Decision 12 |
| GO8 | A parameter written, the R5F image restarted, the parameter read back from the Linux file service; the uid (eFuse MAC) and the RNG seed from Linux | K4 | Decisions 8, 11 |
| GO9 | Motor test without propellers, one motor at a time on its own confirmation: OneShot125, then DShot300 | K5 | Decision 12 |
| GO10 | The log to a Linux file over its own endpoint | K6 | Decision 9 |
| GO11 | Watch, every K2+ run: any spontaneous reboot of the board (the whole SoC, Linux included) is noted and reported to the embassy-k3 session through the coordinator. On 2026-12-08 the board rebooted once by itself at the start of embassy-k3's `uart_loopback` test (rev 20db920); it did not recur in a second full run or alone, cause unknown. A SoC reset also resets the flight controller (ADR-0059 section 5) | K2+ | coordinator, 2026-12-08 |
