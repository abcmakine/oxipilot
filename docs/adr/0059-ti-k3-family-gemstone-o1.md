<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0059: A third MCU family: TI K3 (AM67A) on the Gemstone O1, the flight controller on an R5F beside Linux

**Status:** Accepted (2026-12-08). The owner approved the architecture
summary (phase 1: the whole flight controller on the MAIN R5F with Linux on
the A53 cores as the flight computer over RPMsg; phase 2: the MCU R5F as an
independent supervisor). They then confirmed the start of the oxipilot side
in the coordinator's session on 2026-12-08. Nothing is coded in the PR that
adds this ADR. Builds on:
- ADR-0002: the loop is an interrupt, not async.
- ADR-0003 and ADR-0010: the core does not see the HAL, and the HAL is narrow.
- ADR-0033: a second MCU family, as a module boundary in the platform layer.
- ADR-0049: gates over every board file, with no chip or board name in a gate.
- ADR-0050: one parameter store over any medium.
- ADR-0051: parameter defaults come from the board file.
- ADR-0058: capability comes from resources.

## 1. Context

The Gemstone O1 is built around a TI AM67A (the J722S SoC of the K3
generation). It has four Cortex-A53 cores running Linux and three
Cortex-R5F cores:
- **MAIN R5F** (remoteproc3, `78400000.r5f`): free for us.
- **MCU R5F** (remoteproc2, `79000000.r5f`): free for us. It sits in the
  MCU domain, which can be isolated from the MAIN domain.
- **WKUP R5F**: runs TI's device manager firmware. It cannot be used.

Linux loads and stops both free R5F cores through remoteproc, as an ELF
image (`r5f-run <elf>`, `--stop`).

The owner's goal is that one board acts as a flight controller and a
companion computer together: the R5F is the flight controller and Linux is
the flight computer.

The Embassy HAL for the K3 R5F is a separate project, `embassy-k3`:
- Repository: `abcmakine/embassy-k3`, branch `embassy-conventions`.
- Licence: Apache-2.0 (MIT OR Apache-2.0 until 2026-12-21, DL-new).
- It is written by its own session and kept to the quality the Embassy
  community would take. Nothing specific to oxipilot goes into it.
- A problem in the HAL or in the board's Linux side goes to that project;
  a problem in oxipilot is ours.

As of 2026-12-08 (commit `20db920`), it offers the following, each tested on
the board by that project:

| Need | `embassy-k3` API | Measured there |
|---|---|---|
| Control loop interrupt | `timer::PeriodicTimer::new(p.TIMERn, Config { frequency, priority }, handler: fn())`, VIM priority 0 kept for the application, `overruns()`, `period_ns()` (25 MHz, 40 ns steps) | start jitter <= 60 ns at 1 kHz, a 12-byte IMU read inside the ISR about 40 us, deliberate overruns counted |
| Clock | `gtc::now_us() -> u64` (GTC 200 MHz, monotonic) | - |
| SPI | `BlockingSpiDevice` (embedded-hal 1.0 `SpiDevice`, usable from an ISR with `CriticalSectionRawMutex`) | 14-byte IMU read at 7 MHz from the MAIN R5F to `MCU_MCSPI0`: 44 us, about 32 us of it the SPI clock |
| I2C | `i2c::I2c::new_blocking` (embedded-hal 1.0 `I2c`); I2C0-4 and MCU_I2C0 | 100 and 400 kHz, NACK recovery |
| UART | async read/write, parity and stop bits, `parity_errors()` | CRSF 420k 8N1; SBUS 100k 8E2 in loopback |
| Link to Linux | `rpmsg::Router<M, N, Q>` plus `Endpoint`: `wait_connection()`, `send`, `recv`, embedded-io-async `Read`/`Write`, at most 496 B a message, `dropped()` | two endpoints at once, median round trip 45-50 us, p99 < 70 us |
| Watchdog | `watchdog::Watchdog` (RTI DWWD in interrupt mode), `on_expire: fn()` runs as an FIQ, `pet()`, window option | a 100 ms lock-up runs the callback once |
| Motor cut from the FIQ | `Pwm::trip_handle() -> pwm::Trip`, `Trip::trip()`: one register write, no lock, latched until `clear_trip()` | a tripped output reads 0 % high |
| PWM, OneShot | `Pwm::new(p.EPWMn, hz)`, `set_pulse_us`; duty 0 is a shadowed force-low since `20db920` | 125/187/250 us measured as 126.0/185.9/250.2 us |
| DShot | `pwm::Dshot::new(p.EPWMn, Speed::D150/D300/D600)`, `send([u16; 2])` takes ready frames, `Busy`, `dropped()`, `late()` | 3000 random frames each at DShot300 and DShot600, read back bit-exact, `late` 0 |
| Unique id | `uid::uid() -> [u8; 6]`, the factory MAC from eFuse | matches Linux `eth0` |

The Gemstone O1 differs from our STM32 boards in these ways:

- **Booting.** Linux loads the image into memory and starts it. There is
  no flash of ours, no bootloader (OxiBoot, ADR-0042) and no ROM DFU.
- **No USB device and no TRNG.** The R5F has no USB device. The TRNG belongs
  to the secure world (OP-TEE / TIFS), and touching it from the R5F would
  violate the firewall.
- **Link and storage go through Linux.** The ground link and any persistent
  storage pass through Linux over RPMsg.
- **Target and FPU.** The target is `armv7r-none-eabihf`. The R5F's FPU
  (VFPv3-D16) has double precision in hardware.
- **Reset coupling.** A reset or reboot of the SoC by Linux also resets the
  MAIN domain, and with it the flight controller.
- **Dependency versions.** `embassy-k3` uses embassy-sync 0.9 and
  embedded-io / embedded-io-async 0.7. The firmware and `platform-embassy`
  use embassy-sync 0.8, and `oxi-hal` uses embedded-io 0.6.

## 2. Decision

1. **Phase 1: one step, one core.** The whole flight controller runs on the
   MAIN R5F: sensors, `Autopilot::step`, motors, RC and the link. The step
   is not split across cores. It is one deterministic call on `(inputs, t)`,
   and log replay and the simulation scenarios depend on that. ADR-0033
   already chose "single-core first". The MAIN R5F is chosen because every
   peripheral the flight controller needs was measured there, and the
   cross-domain cost to the sensor SPI is negligible (section 1).

2. **Phase 2: the MCU R5F as an independent supervisor.** It watches the
   flight controller's heartbeat and cuts the motors when the heartbeat is
   lost. It is the place for reset isolation from Linux. It may later carry
   I/O, such as the Linux bridge.
   - Its scope is not decided: the owner is to settle it, and this ADR gets
     a section for it before stage K8.
   - It needs, from `embassy-k3`: the MCU R5F target, an inter-core channel
     (mailbox plus shared memory), and loading of both cores together.

3. **A third family in the same firmware and platform layer.** The family
   goes in as ADR-0033 Decision 1 put the H7 in: one MCU table, one cargo
   feature, one family directory. A second firmware crate is not created.
   - **MCU table.** `mcu/am67a.toml` has `family = "k3"`, and one `[[core]]`
     with `id = "r5f-main"`, `target = "armv7r-none-eabihf"`, `control =
     true`.
     - Its memory regions are those `embassy-k3` links into (TCM and the
       remoteproc carve-out), with a `source` line and `verified = false`
       until compared with the TRM.
     - It has no `[rom_loader]` and no `[boot_layout]`.
     - A phase 2 core is a second `[[core]]` (`r5f-mcu`) added in stage K8.
   - **Firmware feature.** The firmware gets the feature `mcu-am67a`, which
     enables `platform-embassy/k3`.
   - **Platform layer.** In `platform-embassy`, `embassy-stm32` becomes an
     optional dependency enabled by the `stm32f4` / `stm32h7` features, and
     `embassy-k3` is an optional dependency enabled by `k3`.
   - **Module boundary.** The family split is a module boundary that keeps
     every module path: the K3 files live in `platform-embassy/src/k3/` and
     are reached by `#[cfg_attr(feature = "k3", path = "k3/<module>.rs")]`.
     The firmware's few direct uses of `embassy_stm32` (`main.rs`,
     `setup.rs`, `io.rs`, `usb_io.rs`, `commands.rs`, `sensors_h7.rs`) get
     the same split: a `_k3` file beside the STM32 one, chosen by the
     feature.
   - **Board names.** Nothing branches on a board name.
   - **Where K3 code goes.** A module with no K3 meaning (USB, DFU, the boot
     request, OxiBoot hand-over, BDShot) compiles out of the K3 build. It is
     not stubbed with dead K3 code.
   - **The STM32 builds keep ADR-0033 Decision 2 as amended:**
     - `hotpath` passes on the existing baselines, with no rewrite;
     - `size` stays in budget;
     - the function set (names and sizes) of the F405 and H743 images is
       unchanged.

     A package that cannot meet this says so and stops for the
     coordinator.

4. **Dependency versions stay on each side of the boundary.**
   - The K3 family files use the versions `embassy-k3` exposes (embassy-sync
     0.9, embedded-io 0.7), under renamed dependencies where they meet the
     firmware's own (0.8, 0.6).
   - Types that cross the `embassy-k3` API come from its versions.
   - `oxi-hal` stays on embedded-hal 1.0 and embedded-io 0.6. A K3 UART meets
     the `oxi-hal` `SerialPort` through a small adapter in the K3 family
     file.
   - The drivers depend only on embedded-hal 1.0 `SpiDevice` / `I2c`, which
     both sides share. So the ICM-20948 driver (with its AK09916) we
     already have is used unchanged; `embassy-k3`'s async drivers in its
     board crate are not used.
   - The LPS22DF (SPI, its own WHO_AM_I) is a new driver, stage K3:
     `crates/drivers/src/baro/lps.rs` covers the LPS22HB, LPS33HW and
     LPS25H over I2C only. Whether it is a variant in `lps.rs` or a file
     of its own is decided by the driver-per-chip rule (ADR-0047).
     *(Corrected 2026-12-09, stage K1: this point said an LPS22DF driver
     existed.)*
   - Moving the whole tree to embassy-sync 0.9 / embedded-io 0.7 is a
     separate package, when `embassy-stm32` moves.

5. **The dependency on `embassy-k3`.**
   - It is a git dependency pinned to a revision at or after `20db920`,
     until it is published on crates.io.
   - Its licence (Apache-2.0 since 2026-12-21, DL-new) is allowed by `docs/licensing.md`.
   - **Rule:** an STM32 build must not need access to the `embassy-k3`
     repository, which is private today.
   - Cargo resolves optional dependencies into the lock file. Stage K1
     measures whether `--locked` STM32 builds stay offline-clean with the
     optional git dependency. If they do not, the K3 family gets its own
     manifest and lock file until `embassy-k3` is public: a sibling package
     that includes the firmware's sources, recorded in this ADR when K1
     chooses it.
   - The `licence` gate reads the offline registry cache, so it does not
     see a git dependency. Its change is the coordinator's (the gate rows
     of `CLAUDE.md`).
   - *Note (2026-12-09, stage K1): the sibling manifests were chosen.*
     Measured: with `embassy-k3` as an optional git dependency of
     `crates/platform-embassy` (feature `k3`), cargo wrote it and its
     tree into the lock file, and `cargo tree --locked` for the STM32
     features with a fresh `CARGO_HOME` (the registry only) and
     `CARGO_NET_OFFLINE=true` failed: "can't checkout from
     `https://github.com/abcmakine/embassy-k3`: you are in the offline
     mode". So the K3 family builds from `crates/platform-embassy-k3` (the
     library `platform_embassy` from `crates/platform-embassy/src`, feature
     `k3`) and `crates/firmware-k3` (the binary from
     `crates/firmware/src/main_k3.rs`, feature `mcu-am67a`), each with its
     own lock file. With them, the STM32 lock files are unchanged and the
     same offline check passes for `crates/firmware` and
     `crates/platform-embassy`. When `embassy-k3` is on crates.io the two
     manifests go and `k3` / `mcu-am67a` become features of the others.

6. **The control loop.**
   - `PeriodicTimer` at the board image's `loop_hz`, VIM priority 0, with a
     plain `fn()` handler that reads the sensors (blocking SPI) and calls
     `step` synchronously. ADR-0002 is unchanged: the loop is not a task on
     the `InterruptExecutor`.
   - `Clock::now_us` is `gtc::now_us()`.
   - The firmware's overrun counter reads `PeriodicTimer::overruns()`.
   - Async (RPMsg, UART, I2C devices off the loop) runs on `embassy-k3`'s
     executors.

7. **The link: `Transport::Rpmsg`.**
   - `mavlink_link` (firmware `link.rs`) gets a third transport beside USB
     and the radio tunnel. It is one RPMsg endpoint, one MAVLink 2 frame
     per message (280 B at most, under 496 B), with `wait_connection()`
     from the endpoint.
   - On Linux, a small bridge turns the endpoint into a UDP MAVLink port
     for mavproxy, MAVROS or a ground station. It lives in this
     repository as a host tool (`tools/k3-bridge`, Rust, std), together
     with the services of decisions 8, 9 and 12.
   - 2026-12-09 (K2, coordinator): "`mavlink_link` unchanged" means no
     new MAVLink logic. The transports are a family file
     (`link/transport.rs`, `link/transport_k3.rs`) and the USB receive
     counts the loop read directly became `Transport` methods
     (DL449).

8. **Parameters over a second endpoint.**
   - A `Storage` implementation sends read, write and erase requests to a
     Linux file service (one file on eMMC, the same image format as the
     flash store: ADR-0050).
   - The parameters are read once at start. A missing file, or a service
     that does not answer, starts the vehicle on the board file's defaults
     (ADR-0051).
   - A write that fails in flight returns an error and the flight goes on.

9. **The log.** The on-board log (ADR-0013) goes to a Linux file through
   the log's destination (`log/dest.rs`) over its own endpoint. Download
   over MAVLink stays as it is. This is stage K6, not phase 1's first
   flight.

10. **Watchdog and motor cut.**
    - The RTI watchdog runs in interrupt mode. Its `on_expire` FIQ calls
      `Trip::trip()` on every motor module; the handles are kept in a
      `OnceLock` that is set during setup.
    - The callback takes no lock and wakes no task.
    - `clear_trip()` is called only on the arming path.
    - The watchdog's SoC-reset reaction is not used: it would reset Linux
      too. Reset isolation is phase 2's.

11. **Identity and randomness.**
    - The MAVLink `uid` is the eFuse MAC widened to `u64`.
    - There is no hardware RNG on the R5F. A CSPRNG (ChaCha) is seeded at
      start from Linux `/dev/urandom` over the parameter service's
      endpoint.
    - Until it is seeded, nothing that needs randomness (link signing) is
      enabled.

12. **RC and motors.**
    - RC: CRSF on a UART is primary. SBUS needs an external inverter (the
      K3 UART cannot invert RX outside IrDA mode); the board file and book
      page say so.
    - Motors: PWM and OneShot first, then DShot300. DShot600 is used where
      measured.
    - Bidirectional DShot (RPM telemetry through ECAP) is phase 2 on the
      `embassy-k3` side. The API leaves room for it as a separate enable
      step, as on the STM32.

13. **FPU.** The no-`f64` rule is the core's own arithmetic rule and does
    not change. The R5F's hardware double only makes `libm`'s internal
    `f64` cheaper (ADR-0033 Decision 3).

14. **Gates (ADR-0049).**
    - `size` reads the K3 regions from the MCU table.
    - `hotpath` gets a baseline for the new family when its loop first
      builds (stage K2, with `HOTPATH_WRITE=1` and a reason).
    - `nostd` checks the core crates for `armv7r-none-eabihf` too.
    - `boardlint` covers the new board file.
    - No gate names the chip or the board. Gate changes are the
      coordinator's.

15. **The bench.** The Gemstone O1 is reached over SSH to its Linux. The
    image is started with `r5f-run`.
    - As on every board, only the coordinator loads images, arms, and
      drives motors.
    - The coordinator tells the `embassy-k3` session before using the
      board, since that session also tests on it.
    - The bench checks are in `docs/bench/gemstone-o1.md` with ids `GO*`.

## 3. Stages

| Stage | Content | Done when |
|---|---|---|
| K1 | Family plumbing: the feature `k3`, `embassy-stm32` optional, `embassy-k3` pinned, `mcu/am67a.toml`, `boards/gemstone-o1.toml`, the K3 module files compiling (the loop not yet running), the dependency measurement of Decision 5 | the K3 image builds for `armv7r-none-eabihf`; the STM32 builds meet ADR-0033 Decision 2; boardlint passes |
| K2 | Loop and link: `PeriodicTimer` loop with `step`, clock, watchdog with trip, PWM outputs, `Transport::Rpmsg`, the Linux bridge (MAVLink over UDP) | on the board: heartbeat and attitude at the ground station through the bridge, loop time and overruns read, watchdog trip seen, motors not powered |
| K3 | Sensors: ICM-20948 with AK09916 and LPS22DF on `MCU_MCSPI0` (the LPS22DF driver is new, Decision 4), board rotation | on the board: the sensors answer, attitude follows the board by hand |
| K4 | RC (CRSF), parameter service, uid, RNG seed | on the board: sticks read, a parameter survives a restart of the R5F image |
| K5 | Motors on the bench: OneShot then DShot300, motor test without propellers | on the board: each motor spins on its own confirmation (owner's rule) |
| K6 | Log to Linux, gates complete, book pages, hardware status | gates `full` pass with the K3 board file |
| K7 | First flight readiness review, the owner's call | owner |
| K8 | Phase 2: the MCU R5F supervisor (a section of this ADR first) | owner |

## 4. Not chosen

- **Splitting the step across the two R5F cores** (estimator and inner loop
  on one core, outer loops and navigation on the other). It breaks the
  single deterministic step that replay and the scenarios rest on, and it
  adds inter-core latency to a loop that fits one core.
- **A separate firmware crate for K3.** Almost all of the firmware
  (link, log, motors, RC, telemetry, parameters) is family-free. A copy
  would drift. The module-boundary split of ADR-0033 keeps one source.
  K1 may fall back to a sibling manifest for the reason in Decision 5,
  sharing the same sources.
- **The loop as a task on the `InterruptExecutor`.** ADR-0002: the loop is
  an interrupt that calls `step`. The executor is for I/O.
- **The secure-world TRNG from the R5F.** It is firewalled. Using it would
  be a security violation, and a blocked access could fault the core.
- **Parameters in the board's OSPI flash.** It is not confirmed to exist
  on the board. Linux is always up when it started the R5F, so a file on
  eMMC is simpler and is already the companion path of ADR-0058.

## 5. Consequences

- `platform-embassy` stops assuming STM32: `embassy-stm32` becomes
  optional. This is the largest mechanical change, in K1.
- The repository gains a Linux host tool (`tools/k3-bridge`). It is in the
  Firmware and platform area.
- Until phase 2, a Linux reboot resets the flight controller. The book
  page of the board and the bench file say so, and no flight is planned
  before K7.
- A HAL fault found here is reported to the `embassy-k3` session with the
  example, the command, what was expected, what was seen and a trace. It
  is fixed there, not patched around here.
