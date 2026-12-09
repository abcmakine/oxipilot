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

## Passed

Run by the coordinator on 2026-12-09 over SSH, images built from
`claude/k3-k2` (44d126a7 for K2, b84c5555 for K3 and K6), board on a desk,
no motors or ESCs connected.

| Id | Check | Result |
|---|---|---|
| GO2 | The control loop at 1 kHz (`PeriodicTimer`, VIM priority 0) | Without the IMU: step 32..37 us, max 141 us, overruns 0, load 3 %. With the IMU (b84c5555): step 201..254 us, max 342 us, overruns 0, load 21 % (see GO13) |
| GO3 | The link over RPMsg through `tools/k3-bridge` (MAVLink over UDP) | Heartbeat 1 Hz, attitude 26 Hz and status text at the ground station; rpmsg endpoint 14, 0 drops. The bridge is cross-built on the host (`aarch64-unknown-linux-musl`, linker `rust-lld`), no Rust on the board |
| GO10 | The log to a Linux file over its own endpoint | `k3-bridge --log DIR` wrote one `.oxl` per boot (24.7 KB in 30 s disarmed, 609 B/s, drop 0+0); `logdec` on the host decodes it: imu 392 rows, baro 39, outputs 39 |
| GO12 | The IMU's orientation on the board | The ICM-20948 faces down. With `cw0`, a flat board read roll 180 deg, and lifting the Ethernet/USB edge gave pitch -29 deg, so that edge is the chip's -x. Set to `cw180_flip` for imu0 and mag0 (forward is the edge opposite the Ethernet and USB connectors): a flat board reads roll 1, pitch 1 deg and the prearm "not level" is gone (2026-12-09) |
| GO15 | The link with no hand step: OxiDeck listening on UDP 14550 gets frames without a datagram first, and after a board reboot everything starts by itself | 2026-12-09, PR 189: with the bridge's first message, OxiDeck connected with no hand-sent heartbeat. With the `oxipilot-k3` user unit enabled, `sudo -n reboot` brought the R5F image and the bridge up by themselves, and OxiDeck showed Connected about 20 s after the reboot |

## Open

Not run, or run only in part (the note in the row says which part).

| Id | Check | Stage | Source |
|---|---|---|---|
| GO1 | The K1 image starts under remoteproc: the boot line `Oxipilot 0.1.0 (K3, stage K1)` in `/sys/kernel/debug/remoteproc/*/trace0`, and `stop` ends it cleanly | K1 image | ADR-0059 K1 |
| GO4 | The watchdog trip: a step held past the RTI timeout cuts every EPWM output (FIQ callback, `Trip::trip`), Linux keeps running; `clear_trip` only on the arming path. Run on 2026-12-09 in part: a step held on purpose (command 246, p1 99) silenced the link within 1 s, Linux kept running, the R5F restarted with `r5f-run`; the output level after the trip not measured (no scope) | K2 | Decision 10 |
| GO5 | The EPWM outputs on header pins 29, 31, 33, 32 with a scope or logic analyser, motors not powered: OneShot125 pulses, all low after a trip | K2 | Decision 12 |
| GO6 | The sensors answer on MCU_MCSPI0 (at 5 MHz): ICM-20948 (CS3), its AK09916 started beside it, LPS22DF (CS1, new driver); the board's rotation measured by hand (the board file's `rotation` is `cw0`, unverified); arming with healthy sensors releases a watchdog trip. Run on 2026-12-09 in part: all three answer with 0 errors (baro 100267 Pa, mag about 1460 mG, steady on a still board); orientation is GO12, the mag magnitude needs the board turned by hand, arming not tried | K3 | Decision 4 |
| GO7 | CRSF on UART1 (header pins 8 TX, 10 RX): sticks read. Needs the Linux overlay that reserves UART1 (`serial@2810000`) for the R5F; the owner installs it, not yet confirmed | K4 | Decision 12 |
| GO8 | A parameter written, the R5F image restarted, the parameter read back from the Linux file service; the uid (eFuse MAC) and the RNG seed from Linux | K4 | Decisions 8, 11 |
| GO9 | Motor test without propellers, one motor at a time on its own confirmation: OneShot125, then DShot300 | K5 | Decision 12 |
| GO13 | Step time with the IMU: loop 221..254 us, max 342 us, load 21 % (IMU read 84 us, core 208 us) against 32 us without the IMU. The FPU is used (VFPv3-D16, no soft-float calls); the baro and compass are read on the I/O executor, not in the step. Open: the step's code and data run from the DDR carve-out through the 32 KiB caches (about 180 KB of code reach the step); the IMU clock is the platform's 5 MHz (the chip allows 7) | K3 | coordinator, 2026-12-09 |
| GO14 | Stack depth by a paint check: the SYS stack (32 KiB, shared by thread mode, the I/O executor and the step, which nest on it) and the FIQ stack (4 KiB) filled with a pattern at start, the untouched depth read after a minute armed and a minute disarmed with the log running. The step's own depth is not known from the build (no stack-size section) | K3 | coordinator, 2026-12-09 |
| GO11 | Watch, every K2+ run: any spontaneous reboot of the board (the whole SoC, Linux included) is noted and reported to the embassy-k3 session through the coordinator. On 2026-12-08 the board rebooted once by itself at the start of embassy-k3's `uart_loopback` test (rev 20db920); it did not recur in a second full run or alone, cause unknown. A SoC reset also resets the flight controller (ADR-0059 section 5) | K2+ | coordinator, 2026-12-08 |

## Stage K2 on the bench (GO2..GO5)

Motors not powered: no ESC on the header, a scope or logic analyser only.

1. Build the image here: `cd crates/firmware-k3 && cargo build
   --release` (target and board from `.cargo/config.toml`), and copy the
   ELF (`target/armv7r-none-eabihf/release/firmware`, or the
   `--target-dir` used) to the board.
2. Build the bridge on the board from a checkout of the repository:
   `cargo build --release -p k3-bridge` (book `guides/k3-bridge.md`; no
   aarch64 linker on the build machine).
3. Start the image: `r5f-run firmware`. The trace
   (`/sys/kernel/debug/remoteproc/remoteproc*/trace0`) shows nothing of
   ours yet; the boot line comes over MAVLink.
4. `sudo modprobe rpmsg_ctrl` if `/dev/rpmsg_ctrl*` is missing, then
   `k3-bridge --to <ground station>:14550`. At the ground station: the
   heartbeat, attitude, and the boot line, which in K2 says "imu driver
   not in this firmware" (the sensors are stage K3, so arming is refused)
   (GO3). The `rpmsg a14 p...` line every 15 s gives the endpoint's
   counts.
5. Loop time and overruns from the status-text rotation's loop line, at
   the board file's `loop_hz` (GO2). Note the worst step and the overrun
   count after a minute.
6. Outputs (GO5): header pins 29, 31, 33, 32 on the scope; disarmed, the
   OneShot125 stop pulse at the loop rate.
7. Watchdog trip (GO4): `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN` param1 99 (the
   bench hang test) while disarmed. The loop stalls at its own priority,
   so the link goes silent too; within 50 ms the RTI's FIQ forces every
   output low (scope), and Linux keeps running. `r5f-run` stops and
   restarts the core. The trip's release on arming cannot be seen in K2
   (arming is refused without the IMU): it is checked in K3.
8. Every run: a spontaneous SoC reboot is noted (GO11).

## Stages K3 and K6 on the bench (GO6, GO10)

Motors not powered, as in K2. Build and start as in K2 (steps 1 to 3).

1. `k3-bridge --to <ground station>:14550 --log <dir>` (the directory
   must exist).
2. Boot line: no IMU fault. The sensor lines in the status-text rotation:
   `imu icm20948 spi3 rot 0 n <growing> probe ok`, `baro lps22df spi3
   (imu bus, held) err 0` with a plausible pressure on the `baro` line,
   `mag icm20948/ak09916 spi3 rot 0 <field> mG err 0/0` (GO6). The
   attitude at the ground station follows the board by hand: roll right,
   pitch up, yaw right; a wrong sign or axis is the board file's
   `rotation` (imu0 and mag0 together).
3. Arming (the trip's release, GO4 and GO6): set `RC_NEED` 0 and
   `RID_REQUIRED` 0 (in RAM: again after every start, there is no store
   until K4), keep the ground station's heartbeat, board level, then arm
   from the ground station. A refusal's text says why. Armed, the outputs
   leave the stop pulse; disarm. Then the hang test (K2 step 7) trips the
   outputs, `r5f-run` restarts the core, arm again: the outputs follow
   the arming (the trip released on the arming edge).
4. Log (GO10): after a minute, the newest file in `<dir>`;
   `logdec <file> --summary` shows one header, the IMU at the log rate
   and no corrupt bytes. The `log host ... drop a+b` status line gives the
   ring's drops (`a`) and the stream's (`b`, sends given up included).
5. Every run: a spontaneous SoC reboot is noted (GO11).

