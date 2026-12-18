# Firmware boot and watchdog

Crates: `crates/firmware` (the binary), `crates/platform-embassy`.

## Where things are (`crates/firmware/src`)

Three execution contexts, by priority (ADR-0002):

| Context | Runs | Must not |
|---|---|---|
| TIM6 interrupt, the board's `loop_hz` (1 kHz by default), priority 0x10 | IMU read, `Autopilot::step`, DShot frames, log copy | wait, allocate, or take more than ~0.6 ms (worst measured armed: 603 us; an overrun skips a step and starves everything below) |
| I/O executor (UART4 interrupt, 0x70) | USB and MAVLink, RC, VTX, GNSS, baro, compass, syslink and the radio MAVLink link, log encoder | block the control loop (they only exchange data through topics, atomics and SPSC queues) |
| Thread mode | flight-log writer (flash erase and program) | - (lowest; stalls here only fill the ring) |

| File | What it does |
|---|---|
| `main.rs`, `main_m4.rs`, `main_k3.rs` | The three crate roots (`crates/firmware`, `crates/firmware-m4`, `crates/firmware-k3` build from this folder): each declares the shared topic modules it carries and mounts its target's folder as `crate::target`, nothing else |
| `targets/stm32/` | The STM32 image (F4, H7, the H757's M7): `mod.rs` the statics, boot sequence below and the TIM6 handler (`TIM6_DAC`); `setup.rs` clocks, the F4's IMU and baro set-up and probe, the loop timer; `io.rs` `io_main`; `transport.rs` the `Transport` (ADR-0024 D4: `Usb`, or `Radio` through `syslink::Tunnel`, which runs as its own task `radio_link` with a slower pace, no RC/servo/GPS streams and no log download); `reset.rs` the resets; `usb_io.rs` the USB link's recovery from a pulled cable: `write_packet` (100 ms bound, `USB_WRITE_TIMEOUT`), `abort_usb_in_transfers` and `UsbResetHook` (an embassy-usb handler that runs it at every bus reset), see [Running on a board](../getting-started/board.md#what-the-board-reports); `imu_i2c.rs`, `store_h7.rs` (H7); `dual_core.rs`, `hal_words.rs`, `remote.rs` (H757); `handover.rs`; `bench_rescue.rs` |
| `targets/m4/` | The H757's M4 image (`mod.rs`); it mounts `hal_words.rs` and `remote.rs` of `targets/stm32/` |
| `targets/k3/` | The K3 R5F image: `mod.rs` (boot, the loop, `main`), `transport.rs` (RPMsg), `reset.rs`, `imu_i2c.rs`, `log_host.rs` (the log's RPMsg endpoint); see "The K3 family" below |
| Shared topic files | `control.rs`: the step's body (`control_tick`); `boot.rs`: boot codes, loop rate, the platform-fault answer; `install.rs`: the image check and the control state's installation; `sensors.rs`: the H7 and K3 sensor bring-up and their baro probe; `baro.rs`: the barometer task; `link.rs`: the MAVLink loop (`mavlink_link`: telemetry, STATUSTEXT rotation) on the target's `Transport`, and beside it `link/frame.rs` (a received frame: commands, `MANUAL_CONTROL` as virtual sticks), `link/parameters.rs`, `link/download.rs` (log download), `link/stream.rs` (the log stream); `commands.rs`: `COMMAND_LONG` (resets: the target's `reset.rs`); `telemetry.rs`: heartbeat contract; `shared.rs`: the statics no target owns |
| `params.rs` | Parameter table at boot and save across a reset; read-only `SERn_ALLOW` served after the core's parameters |
| `targets/stm32/param_fram.rs`, `store_h7.rs` | The H7's parameter store (`crate::target::param_flash` on that family): the board's SPI FRAM, found by `store_h7::attach` from the image's `[storage]`, driven by `oxi_drivers::fram` on the platform layer's SPI bus; two slots of the same `oxi_params::store` layout as the F4's flash, the plans in the space after them. It lives in the firmware because the platform layer never depends on the drivers (DL477); on the other families `param_flash` is `platform_embassy::param_flash`, the MCU's own flash |
| `ports.rs` | Serial port roles at boot (ADR-0014): `SERn_FUNC` + `RC_PROTO` checked against the board, `Assignment` for the tasks |
| `rc.rs` | CRSF task: DMA receive, parse, ping; `FRAME` topic to the core, `RC_CHANNELS`; `virtual_sticks`: a ground station's `MANUAL_CONTROL` (`oxi_mavlink::ManualControl::sticks`, AETR) published on `FRAME` when no receiver task runs, so the core's RC timeout is the link-loss rule (ADR-0024 D2) |
| `syslink.rs` | Syslink task on the port whose function is `syslink` (ADR-0024): `oxi_crtp::link::Session` decides, the task moves bytes; flow pin honoured; battery reports to `battery::SAMPLE`; MAVLink tunnel pieces both ways (`Tunnel`); status slot 20 while it runs ([Drivers](drivers.md#the-syslink-task-firmware)) |
| `gnss.rs` | GNSS task on the port with the GPS role: u-blox baud search and configuration (`ubx::Setup`), DMA receive, `FIX` topic to the core, `GPS_RAW_INT`, status slot 18 ([Drivers](drivers.md#gnss-u-blox-ubx)) |
| `mag.rs` | Compass task on the image's `mag0` bus: probe once a second until a chip answers, 50 Hz, `MAG_ROT` or the image rotation, `SAMPLE` topic to the core, status slot 19 ([Drivers](drivers.md#compass-qmc5883l-ist8310)) |
| `vtx.rs` | Video transmitter task, SmartAudio or Tramp: frequency, power level, pit mode from `VTX_*` (ADR-0017) |
| `led.rs` | Status LED patterns (armed, failsafe, boot fault) |
| `motors.rs` | The one place that decides what goes to the motor outputs: output roles (`OUTn_FUNC`), direction (`MOT_REV`), motor test, beeps (ADR-0015); DShot or brushed PWM, as the image's protocol says ([Drivers](drivers.md#brushed-motor-output)) |
| `bdshot.rs` | Bidirectional DShot (`MOT_BIDIR` 1, ADR-0025; code only): switches the DShot output to inverted frames from the image's capture record, decodes the ESC replies in an I/O task into `EscRpmSample` for `Inputs::esc_rpm`, the `rpm ...` status line and `ESC_STATUS` |
| `escid.rs` | ESC identification session over the motor wires (ADR-0018): interlocks, pin handover with the control interrupt, one notice per ESC ([ESC link](esc-link.md)) |
| `notices.rs` | Arm refusals, refused commands and mode changes as one-shot STATUSTEXT |
| `log.rs` | Flight log: feed in the control interrupt, `encoder` task, `run` writer, `LOG_MODE` (ADR-0013) |
| `bench.rs` | Boot-time timing of the estimator on the board |
| `targets/stm32/handover.rs` | The core state at reset entry: `__pre_init` (before RAM is initialised) undoes what a bootloader left in `CONTROL`, `BASEPRI`, SysTick and the NVIC; `finish` unmasks interrupts once `VTOR` is set (boot sequence below) |

A file that one target alone compiles lives in that target's folder; a
shared file names what it uses (`crate::shared::NAME`,
`crate::target::transport::write`), no glob imports, and reaches the
target's part through `crate::target` (DL478). The `cfg`s left in
shared files are capabilities, not targets: `feature = "nn"`, `"shm"`,
`"plain-bench"`, `oxi_traffic`, `oxi_dual_core`, and the sensor bring-up
and internal SPI compass that the H7 and K3 have and the F4 lacks
(`not(oxi_family = "stm32f4")` in `mag.rs`, `link.rs`, `control.rs`).

Board-specific facts (pins, buses, sensors, ports, motor pins) never live
here: they come from the board image ([board definition](board-image.md)).

Outside `src`: `link/memory.x` describes the F405 (1 MB flash, 128 KB
SRAM; the 64 KB CCM RAM is added from the MCU table, see "CPU-only
statics" below); `build.rs` links a copy of it with the FLASH line replaced. It is
in `link/`, not the crate root, because the linker looks in its working
directory (the crate root) before the search paths, so a `memory.x`
there could not be replaced. The FLASH region comes from
`oxi_board::layout::firmware_link` (ADR-0042 OB3): slot A of the MCU
table's `[boot_layout]` after the image header (F405 layout L1: vector
table at `0x08010200`, 576 KB less the 512-byte header and 1 KB for the
TLVs), or slot A's start without a header when the board file has a
`[boot.interim]` (the Cube under its shipped bootloader). When
`OXI_BOARD` names a board file with a `board.app_offset` (a board that
keeps a foreign bootloader and is not on a layout: the Crazyflie) it
links at the flash region moved up and shortened by the offset, as
before. The script also defines `__oxi_board_image`, the layout's board
image address, for `platform_embassy::board`. `layout.rs` gives
`main.rs` the vector table's address, the region's length, slot A, the
layout's name, what starts the firmware and the stay word; `FLASH_BASE`
and `FIRMWARE_MAX` (boot CRC), the VTOR write, the boot text and the
reboot command follow it
([board definition](board-image.md#firmware-start-after-a-kept-bootloader-app_offset)).
The code knows no board: the layout is data. `.cargo/config.toml` makes
`thumbv7em-none-eabihf` the default target and links with `link.x`;
`Cargo.toml` builds everything at `opt-level = "z"` with fat LTO except
the control-path crates (`core-estimator`, `core-control`,
`core-allocation`, `core-math`, `core-autopilot`, `oxi-log`) at
`opt-level = 3`, because a step took ~2 ms at `"z"` on the board.

## Building for an MCU family

The firmware is built for one MCU table (`mcu/<name>.toml`) at a time,
chosen by a cargo feature named after it (ADR-0033 Decision 1, package
BC7c):

| Feature | Chip (`embassy-stm32`) | Family (`platform-embassy`) | State |
|---|---|---|---|
| `mcu-stm32f405` (default) | `stm32f405rg` | `stm32f4` | the flying firmware |
| `mcu-stm32h743` | `stm32h743zi` | `stm32h7` | builds and links for the Cube Orange (BC7d); nothing has run on the board yet |
| `mcu-am67a` (in `crates/firmware-k3`) | `embassy-k3` `am67a-main-r5f` | `k3` | builds for `armv7r-none-eabihf` (ADR-0059 K1): starts and parks, the loop does not run yet |

`cargo build --release` stays the F405 build. Another MCU says so on the
command line, because Cargo resolves features before any build script
runs and cannot take one from `OXI_BOARD`:

```
OXI_BOARD=../../boards/cube-orange.toml cargo build --release \
    --no-default-features --features mcu-stm32h743,class-multirotor --target-dir target/stm32h743-cube-orange
```

`tools/fw-build.sh cube-orange` runs exactly that, and the `size` gate
measures the result against the table's regions. `build.rs` takes the one `mcu-*` feature enabled (none
or two stop it), reads that table (with its `extends` family file) and
stops when the feature's chip is not the table's `embassy_chip`, its
family is not the table's `family`, the image's core is not built for the
target triple, or the board file names another MCU. A table without
`[param_store]` (the H7 tables) gets two empty parameter slots, which the
firmware reads as "no store".

**Link layout.** A table with `[link]` (the H7) gets a `memory.x`
generated from its `[[memory]]` regions: FLASH is the firmware's part
of the `[link] flash` region (the Cube under its shipped bootloader:
slot A, 0x08020000, 640 KB), RAM the `[link] ram` region (`AXISRAM`, 512 KB:
data, bss and the DMA buffers, the D-cache being off), and the stack
starts at the top of the `[link] stack` region (`DTCM`, 128 KB) with
`_stack_end` at its bottom. A table without `[link]` (the F405) links
with `link/memory.x` as before.

**CPU-only statics (DL401; placed by attribute, ADR-0058 RC1).** A
static says what it needs and the MCU table says what each region
offers: `oxi_board::mcu::place(table, Need::CpuOnly)` picks the first RAM
region with `offers = ["cpu_only"]` (which requires `dma = []`) that the
link does not already use (not the `[link]` data or stack region, not
`[shared]`). On the F405 that is the 64 KB CCM data RAM at `0x10000000`;
it is added to the generated `memory.x` with an output section `.oxi_cpu_bss` (NOLOAD) inserted before
cortex-m-rt's `.bss`. It takes the input sections `.bss.oxi_cpu.*`:
statics that are zero at start and only ever copied in and out by the
CPU, never handed to a DMA (today the log's frame ring `log::RING`,
16 KB, and its USB stream ring `log::STREAM`, 8 KB). cortex-m-rt zeroes
only `.bss`, so the start-up's `__pre_init` (`src/targets/stm32/handover.rs`) zeroes
`__soxi_cpu_bss..__eoxi_cpu_bss` before any Rust code runs; the region's
clock (`CCMDATARAMEN`) is on at reset and OxiBoot leaves it on. A table
without a spare CPU-only region gets the two symbols equal and the
statics fall into `.bss` as before: the H7's DTCM offers `cpu_only` but
is the stack's region, so on the H743 and H757 the rings stay in AXI
SRAM. `Need::DmaReachable` (a DMA buffer) always gets the default data
region, which the table check requires a DMA controller to reach; no
code branches on a chip name. The point is the stack: on the F405
it is what the 128 KB SRAM leaves above `.uninit`, and with the NN door
(ADR-0054) it had shrunk to about 19 KB and overflowed into `.bss` at
boot; with the two rings in CCM it is about 43 KB (GEPRC F405, 2026-12-03).

A CPU-only static whose initial value is not all zero (an enum
placeholder, an `Option` whose `None` is a niche) takes the input section
`.data.oxi_cpu.*` instead (DL-new): a second output section,
`.oxi_cpu_data`, in the same region, loaded from FLASH right after
`.data`'s image; `__pre_init` copies it from `__sioxi_cpu_data` to
`__soxi_cpu_data..__eoxi_cpu_data` before it zeroes `.oxi_cpu_bss`. Today
the log's step queue `log::feed::STEPS` (13.6 KB, the control interrupt
pushes, `log_encoder` pops) and the plans' storage `plans::STORAGE`
(15 KB, sized by the table's `[plans]`; the plan medium is written from
encoded copies on the stack) are there: with the rings, 53 220 of the
F405's 65 536 B of CCM, and 28.6 KB more SRAM for the stack (the plane
fixture `example-wing` went from 33 KB of stack to 61 KB). The flash
image is the same size: the bytes moved from `.data`'s image to
`.oxi_cpu_data`'s, and the `size` gate counts both in flash. Its line
prints the region's fill (`cpu-only N / 65536 B`); an overflow is a link
error. The control state `shared::CTRL` (11.5 KB) stays in SRAM: it holds
the driver handles (IMU, motors, watchdog), and a later driver that hands
one of its buffers to a DMA must not find it in CCM.

A new static goes there only if no DMA ever reads or writes it (an SPI,
UART, ADC or timer DMA cannot reach CCM, nor can the F4's bidirectional
DShot capture or the UART receive rings), and not into the step's own
state without measuring that the region still fits.

Inside `platform-embassy` the family is a module boundary that keeps every
module path, one family per folder (DL476): the modules whose IP differs
(`adc`, `i2c`, `param_flash`, `spi`, `uart`, and the STM32 clock enables
and timer bases in `rcc`) have a file in each family's folder, `src/f4/`,
`src/h7/`, `src/k3/`, chosen in `lib.rs` by
`#[cfg_attr(feature = "<family>", path = "<folder>/<module>.rs")]` the same
way for all three. The root keeps only what more than one family shares,
with no register address and no family branch: `board`, `boot_request`,
`cycles`, `dfu`, `dshot`, `gpio`, `onewire`, `periph`, `pwm`, `uid`,
`watchdog` (the STM32 ones read their addresses from the generated
`family.rs` and their clock enables from `rcc`; the K3 has its own files
for most of them). A capability the MCU cannot carry is absent from the
build, not a stub: bidirectional DShot capture (`bdshot`, `f4/bdshot.rs`)
is compiled only when the MCU table's `gpio_dma` names a DMA that reaches
the GPIO ports, the cfg `oxi_dshot_capture` that the platform layer's and
the firmware's `build.rs` set from that key (the F405 today; the H7 and
the K3 tables leave it empty), and with it `Dshot::enable_bidirectional`
and the firmware's reply task; there `MOT_BIDIR` 1 reports "no reply
capture" and the output stays plain DShot. The H7 has three modules of its own: `clock`
(embassy's configuration from the table's `[clock]`: PLL1 from a 2 MHz
reference made from the board image's crystal or the HSI, 400 MHz at
VOS1, AHB 200 MHz, every APB 100 MHz, timers 200 MHz, the LDO supply;
`timer_1mhz` for the control-loop timer), `memory` (I-cache on, the DWT
unlocked) and `dma` (a DMA1/2 stream behind the DMAMUX; the stream's flags are cleared in `LIFCR`/`HIFCR` before it is enabled, as the reference manual asks). On the H7:

| File | What it does |
|---|---|
| `h7/uart.rs` | USART v4: polled transmit, circular DMA receive on the stream and request number the board image's S1 block gives the UART; overrun detection off (`OVRDIS`: a late byte replaces the unread one and no `ORE` is left set, DL473); instance, clock enable and kernel clock (for the baud) from the table |
| `h7/spi.rs` | SPI v4 master, mode 3, polled, 8-bit `TXDR`/`RXDR` access; kernel clock / 8 by default |
| `h7/i2c.rs` | I2C v2 master, 400 kHz (`TIMINGR` worked out from the kernel clock), polled with bounded waits, `PE` reset on a stuck bus, the same control-interrupt hold as the F4 |
| `h7/rcc.rs` | the clock enables of the GPIO ports and timers, the timer bases and kernel clocks, the one-wire tick timer (TIM7) and the backup-domain unlock for the shared root files, all from the table's `[periph.*]` (the F4's `f4/rcc.rs` has the same functions with the reference manual's numbers) |
| `h7/adc.rs` | stub: no ADC reading yet, every conversion fails |

The shared modules take the family's numbers from `family.rs`, which the
layer's `build.rs` writes from every MCU table of the family (they must
agree): the GPIO base, stride and port clock bit, the IWDG base, the
reset register and flag masks, and for a table with `[clock]` the clock
tree and, per kind (USART, SPI, I2C, TIM), each instance's base, clock
enable and kernel clock. `gpio`, `pwm` (timer bases, clocks, enables),
`onewire` (TIM7), `watchdog` (reset cause) and `dshot` (core clock) use
them; on the F4 the same constants keep their old values, so the F405
binary is unchanged. The board image's place is the layout's on both
(H743: sector 6, `0x080C0000`). Not on the H7 yet: the ROM DFU, USB,
DShot and its capture.

### The K3 family (ADR-0059)

The TI AM67A's MAIN Cortex-R5F (the T3 Gemstone O1, `boards/gemstone-o1.toml`,
`mcu/am67a.toml`) runs the flight controller beside Linux on the A53
cores, which loads the image through remoteproc. Its HAL is `embassy-k3`,
a git dependency pinned by revision until it is published (ADR-0059
Decision 5).

**Its own manifests.** Cargo writes every optional dependency into a lock
file, so a `k3` feature in `crates/platform-embassy/Cargo.toml` would make
every STM32 `--locked` build resolve the (private) `embassy-k3`
repository; measured in stage K1, a fresh `CARGO_HOME` offline cannot
build the F405 then. So the family is built from two sibling manifests
over the same sources, each with its own lock file:

- `crates/platform-embassy-k3/Cargo.toml`: the library `platform_embassy`
  from `crates/platform-embassy/src/lib.rs`, feature `k3`, with
  `embassy-k3`, and the same `build.rs` (its K3 branch writes the table's
  pads as `family::PADS` and their McSPI chip selects as
  `family::SPI_CS`). In `crates/platform-embassy/Cargo.toml`,
  `embassy-stm32` is optional and enabled by `stm32f4` / `stm32h7`.
- `crates/firmware-k3/Cargo.toml`: the binary `firmware` whose crate root
  is `crates/firmware/src/main_k3.rs`, the K3 root beside `main.rs`
  (its body in `src/targets/k3/`);
  features `mcu-am67a` (enabling `platform-embassy/k3`) and the classes;
  its `build.rs` links with `aarch32-rt`'s `link.x` and the `memory.x`
  embassy-k3 writes, entry at the vector table (ATCM 0, the 1 MiB
  alignment remoteproc needs).

```
cd crates/firmware-k3 && cargo build --release --target armv7r-none-eabihf
```

The gates do not build it yet (stage K6): `tools/fw-build.sh gemstone-o1`
exits 3 (no `mcu-am67a` in `crates/firmware/Cargo.toml`), which `size`
and `hotpath` report as a board not built.

**Module files.** The K3 files are `src/k3/<module>.rs`, chosen by
`#[cfg_attr(feature = "k3", path = ...)]` with the module paths kept. They
have the STM32 modules' surface (ADR-0059 K2), so the firmware's shared
modules compile for the K3 root unchanged:

| File | What it does |
|---|---|
| `k3/gpio.rs` | `Pad` and `mux`; `Pin` is a pad of the table (`Pin::from_code` indexes `family::PADS`). No pad has a GPIO line in the table, so `output`, `set` and `input` leave the pad and `is_high` reads low |
| `k3/slot.rs` | a driver in a static, lent through a try-lock: a second user (an interrupt preempting a transfer) is refused, and no interrupt is masked during a transfer |
| `k3/spi.rs` | `SpiBus::init` from the image's bus (a copyable handle over a slot), `device(cs)`: the chip select is the controller line its pad carries (`family::SPI_CS`); `SpiDev` is the drivers' embedded-hal `SpiDevice` |
| `k3/uart.rs` | `Uart::init` from the image's UART (a copyable handle over a slot), `DmaRx` reading embassy-k3's interrupt ring; `try_write` and `tx_idle` wait (embassy-k3 has no non-blocking write or idle query), half duplex and pull-down are refused |
| `k3/i2c.rs` | `I2cBus::init` from the image's bus, forwarding to embassy-k3's blocking `I2c` |
| `k3/pwm.rs` | `TimerPwm` over the EPWM modules: the firmware's compare values (for `timer_clock_hz`) rescaled to each module's counts; every module's `Trip` in a `OnceLock`; `stop_all` (the watchdog's FIQ) trips them, `release_trips` (the arming edge) clears them at the next write |
| `k3/watchdog.rs` | `Loop` = `Rti`, the core's RTI in interrupt mode with `pwm::stop_all` as its expiry; no reset (it would reset Linux); it starts before the core's config is built, and one that does not start is the boot code `BOOT_NO_WATCHDOG` ("Oxipilot watchdog did not start"): a platform fault, arming refused (DL474) |
| `k3/loop_timer.rs` | the loop's DMTimer 3 at VIM priority 0 and its overrun count |
| `k3/rpmsg.rs` | embassy-k3's RPMsg router with two endpoints (`Link`): the MAVLink link and the flight log |
| `k3/cycles.rs`, `k3/uid.rs` | the step's counter (the GTC's low word); the chip id (eFuse MAC and JTAG id) |
| `k3/adc.rs`, `k3/onewire.rs` | absent on the family: no ADC (the battery monitor's "no ADC" path), no one-wire line |
| `k3/dshot.rs` | absent until stage K5: no DShot line; no reply capture is built (the table has no `gpio_dma`) |
| `k3/param_flash.rs` | no store until stage K4 (ADR-0059 Decision 8): the board file's defaults at every start, a Save refused with `NoStore`, no room for the plans |

`delay_ns` waits on the GTC. Not compiled for the K3: `dfu` and
`boot_request` (the R5F is restarted by Linux). `board.rs` is shared.

**The firmware side.** `main_k3.rs` declares the same shared modules as
`main.rs` and mounts `targets/k3/` (the boot status is `boot.rs`, the control state's
installation `install.rs`, the step `control.rs`) and adds the K3 parts:

- The board image is linked in: `build.rs` builds it from the board file
  (`OXI_BOARD`) and the static `OXI_BOARD_IMAGE` is where
  `__oxi_board_image` points, so `platform_embassy::board::load` reads it
  as on the STM32.
- Boot: `load_params` (board defaults), the image check
  (`fits_this_firmware`), the sensors from the image (`sensors.rs`, as on
  the H7: the IMU, the barometer chosen, the board compass started beside
  the IMU when the IMU holds it), `install_ctrl` (outputs, core, log feed,
  the RTI watchdog), then `loop_timer::start(loop_hz, control_irq)`.
- `control_irq` is the K3's `TIM6_DAC`: the bench hang test, then
  `control::control_tick()`, then `OVERRUNS` from the timer and, on the
  arming edge, `pwm::release_trips`.
- The I/O executor (an `InterruptExecutor` at VIM priority 8) runs the
  RPMsg router, the MAVLink link (`targets/k3/transport.rs`), the barometer
  and compass tasks and, when `host` is the log destination, the log's
  endpoint (`targets/k3/log_host.rs`); thread mode runs the log writer. The
  barometer's and the compass's SPI transactions hold interrupts off
  (`critical_section`), so the step never finds the bus taken; the
  watchdog's FIQ is not masked by them. An IMU on I2C is refused on the
  K3 (`targets/k3/imu_i2c.rs`).
- The log (destination `host`, ADR-0059 Decision 9): the writer queues the
  USB stream's frames (`log/stream.rs`) and `targets/k3/log_host.rs` sends them as
  LOGGING_DATA frames, one per RPMsg message, on the endpoint `oxi-log`
  (address 15), where `k3-bridge --log <dir>` writes one `.oxl` file per
  boot ([the K3 bridge](../guides/k3-bridge.md)). A send that finds no
  RPMsg buffer within 20 ms is dropped and counted with the stream's
  drops (the status line, and a note in the log); the step only fills the
  log's ring, as on every destination.
- Reboot commands are refused (`MAV_RESULT_UNSUPPORTED`,
  `targets/k3/reset.rs`): Linux starts and stops the core.

**What the K3 image does (stages K2, K3, K6):** the loop at the image's
rate with the outputs (PWM or OneShot on the EPWM pads), the watchdog,
the MAVLink link over RPMsg, the ICM-20948 with its AK09916 and the
LPS22DF on MCU_MCSPI0, and the log to a Linux file. Arming needs no RC
with `RC_NEED` 0 (the parameters are in RAM until K4: set at each start)
and a ground station's heartbeat. The board's ports (RC on UART1) come
in K4 (`todo(K4)` in `targets/k3/mod.rs`).

**Board pins on the K3.** A table whose `[pin]` keys are not of the port
form names pads (`MCU_PAD_034`, `MAIN_PAD_1B4`); boardlint takes any of
its keys as a pin and the image codes a pad by its index in the table.
An EPWM output is a timer to boardlint (`epwmN_a`, `epwmN_b`: one period
per module), and a table with no `[dma]` request places no DMA (the
McSPI FIFO and the EPWM bit handler need none).

## Platform layer (`crates/platform-embassy/src`)

`#![no_std]`, outside the workspace like the firmware
(depends on `core-types`, `oxi-hal`, `oxi-board`, `embassy-stm32` 0.6,
`cortex-m`). The layer names no chip: the firmware's MCU feature chooses
the `embassy-stm32` chip and one family feature here (`stm32f4` or
`stm32h7`; none or two stop the build), see
[Building for an MCU family](#building-for-an-mcu-family). Every peripheral is programmed at
register level from the pin, alternate-function and instance numbers in
the board image; only what the MCU fixes itself (USB on PA11/PA12) is
wired in code, and that lives in the firmware's `main.rs`, not here. The
layer owns no interrupts and no tasks: each function runs in the context
of whoever calls it, listed below. Clock assumptions are constants in the
files: 168 MHz system clock, APB1 42 MHz, APB2 84 MHz (set by the
firmware's clock configuration). The table below describes the F4 build:
the shared root files and the F4 files of `src/f4/` (written `f4/...`);
the H7 files and their clock tree from the MCU table are in
[Building for an MCU family](#building-for-an-mcu-family).

| File | What it does | Hardware | Called by (context) |
|---|---|---|---|
| `lib.rs` | Module list, `SYSCLK_HZ` (168 MHz), `delay_ns` (busy wait on the cycle count, meant for sensor timing at boot) | - | `spi.rs` for a driver's `DelayNs` operation |
| `board.rs` | The board image's address (`image_addr`: the link script's `__oxi_board_image`, the layout's `board_image`; F405 L1 sector 2 `0x08008000`), `IMAGE_MAX` 2048 B; the parameter sectors come from the MCU table, see `param_flash.rs`); `load` decodes the board image straight from memory-mapped flash; `rotate` applies the image's rotation code in the chip's z-up frame, then turns forward-left-up into the core's FRD (x forward, y right, z down) | on-chip flash (read only) | `main` at boot (`load`); TIM6 handler on every IMU sample (`rotate`, gyro and accel); the compass task on every compass sample |
| `dfu.rs` | Reboot into the chip's ROM loader without the BOOT button: `reboot_to_rom_loader` writes "DFU!" to a reset-surviving word (`.uninit.dfu`) and resets; `check`, first thing in `main`, clears it and jumps to the chip's system memory, the MCU table's `[rom_loader] address` passed in from the firmware's generated `layout.rs` (`ROM_LOADER`); a table without the section clears the request and boots on, and the firmware refuses param1 97 | SCB reset | `check`: `main` at boot; `reboot_to_rom_loader`: MAVLink link task on `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN` param1 97, the explicit second command (param1 3 on a board not on a layout; I/O executor, refused while armed) |
| `boot_request.rs` | The request word to the bootloader (ADR-0042, DL132) in RTC backup register 0: `write`, `reset_with` (param1 3: `STAY`, or an interim bootloader's stay value; param1 1: `BOOT`), `confirm` (clears OxiBoot's trial mark) | PWR (DBP), RTC backup register | MAVLink link task (reboot); `main` after the I/O executor started (`confirm`) |
| `gpio.rs` | `Pin` from the image's pin byte (port A = 0 in the high nibble, pin number in the low nibble; `None` for "no pin" or a port past K); clock enable and modes: alternate push-pull, alternate with pull-down (SmartAudio), alternate open-drain with pull-up (I2C), push-pull output, `set` through BSRR, `input` (floating or pull-up) and `is_high` (a flow-control line) | GPIOA..GPIOK, RCC AHB1ENR | every other file here; `led.rs`, `motors.rs`, `log.rs`, `main.rs` for chip selects and the LED |
| `f4/spi.rs` | Blocking polled SPI master (`SpiBus::init` from the image's bus), mode 3 at APB/8 (10.5 MHz on SPI1, 5.25 MHz on SPI2/3); `SpiDev` per chip select implements the `SpiDevice` trait, so the drivers in `oxi-drivers` run unchanged. Every flag wait is bounded, as in `h7/spi.rs`: a flag that never comes ends the transfer in `SpiTimeout`, a failed read for the driver, not a stalled loop interrupt (the chip select is still released). The image's SPI DMA slots are not used yet | SPI1 (APB2), SPI2/SPI3 (APB1), no DMA, no interrupt | `main` at boot for the IMU, then the TIM6 handler reads it every step; `log.rs` for the W25Q log flash (thread-mode writer) |
| `f4/i2c.rs` | Register-level F4 ("v1") I2C master, 400 kHz fast mode, polled; every wait bounded (~1 ms, `SPIN_LIMIT`), a stuck bus gives `Timeout` and the peripheral is reset; reads end with RM0090's sequences (1 byte, 2 bytes with POS, n > 2 stretched on BTF) so an interrupting control step cannot make it ACK one byte too many. Implements the HAL `I2c` trait | I2C1/2/3 (APB1), critical sections two register writes long | `main` builds the buses for the barometer and the compass at boot; their tasks (I/O executor) run every transaction, and since no transaction awaits, two tasks can share one bus. An IMU on I2C (`setup_imu`) is read from the TIM6 handler; its bus is then marked with `share_with_interrupt`, and every transaction on it holds TIM6 off in the NVIC while it runs (restored after), so the handler never cuts into the barometer's or compass's transaction |
| `f4/uart.rs` | Register-level USART: `Uart::init`/`init_with` (8N1 or `Options`: half-duplex on TX, two stop bits, pull-down), baud from APB1/APB2; `start_rx_dma` starts **circular DMA** receive into a `'static` buffer and returns `DmaRx` (`pop` reads behind the DMA's write position, old bytes are overwritten if the reader falls a whole buffer behind); `write` is blocking with a per-byte give-up (~1 ms); `try_write` queues what fits without waiting (two bytes at most), `tx_idle` says the last byte left, `set_baud` changes the rate (GNSS search) | USART1/6 (APB2), USART2/3, UART4/5 (APB1); DMA2 S2 ch4 (USART1), DMA1 S5 ch4 (USART2), DMA1 S1 ch4 (USART3), DMA1 S2 ch4 (UART4), DMA1 S0 ch4 (UART5), DMA2 S1 ch5 (USART6); no UART interrupt, so the firmware can use the UART4 vector for its I/O executor | `rc.rs` (CRSF, 420 kbaud), `vtx.rs` (SmartAudio 4800 / Tramp 9600), `gnss.rs` (9600..460800, searched) and `syslink.rs` (the board's `baud`, 1 Mbaud on the Crazyflie), all tasks on the I/O executor |
| `pwm.rs` | Timer PWM for brushed motors: `TimerPwm::new` from the image's outputs (timer, channel, AF solved by boardlint) and a prescaler/period per timer from `oxi_drivers::esc::brushed::timer_setup` (clock from `timer_clock_hz`: APB2 timers 168 MHz, APB1 84 MHz); compares at 0 and timers running before the pins become timer outputs; TIM5/6/7 refused (time driver, control loop, no channels); `set` writes compare values (preloaded); `stop_all` zeros every compare in use and turns the pins into inputs with the pull-down | TIM1-4, TIM8-14 registers, RCC APB1ENR/APB2ENR, GPIO | `motors.rs` at boot and from the TIM6 handler every step; `stop_all` from the panic handler |
| `f4/rcc.rs` | The F4 part of the shared GPIO, PWM, one-wire and boot-request files: GPIO port and timer clock enables (RCC AHB1ENR/APB1ENR/APB2ENR), the timer bases and clocks (`timer_clock_hz`), TIM7 (84 MHz) for the one-wire tick, the backup-domain unlock (PWR clock, DBP) | RCC, PWR | the shared files, at boot |
| `dshot.rs` | DShot by CPU-timed GPIO ("bitbang"): `Dshot::new` drives the motor pins low (no signal), up to 8 motors on up to 4 ports; `send` puts one 16-bit frame per motor on all pins in parallel, bit edges at 3/8 and 3/4 of the bit from the DWT cycle counter, with interrupts masked (~27 us at DShot600). Only puts frames on the wire: what is sent is decided by the caller | GPIO BSRR, DWT | `motors.rs` from the TIM6 handler, once per step |
| `f4/bdshot.rs` | Bidirectional DShot reply capture (built only with `oxi_dshot_capture`) (ADR-0025): per GPIO port of the motor pins a timer-paced DMA stream copies the input register after each frame into one of two buffers (free, filling, ready), handed to the decoder with `take`; resources from the image, none named in code |
| `onewire.rs` | One-wire half-duplex software UART on one motor pin for the ESC bootloader link (ADR-0018): 19200 baud, TIM7 ticks at 96 kHz, only during an identification session; see [ESC link](esc-link.md) | TIM7, one motor pin | TIM7 interrupt (priority 0x00); `escid.rs` starts and stops it |
| `watchdog.rs` | `take_reset_cause` reads and clears RCC_CSR (watchdog beats pin, power-on beats brown-out); `Iwdg::start` starts the independent watchdog, prescaler /32, 50 ms nominal (34-94 ms over the LSI tolerance), irreversible until reset; `feed` implements the HAL `Watchdog` trait | IWDG, RCC_CSR | `main` at boot (`take_reset_cause` first, `Iwdg::start` just before the control timer); TIM6 handler feeds it after every completed step |
| `f4/param_flash.rs` | The F4 flash behind `oxi_params::store::Flash` (ADR-0034): the two store sectors are passed in from `layout::PARAM_SLOTS` (MCU table `[param_store]`); `request_save` has the firmware encode the core's table straight into reset-surviving RAM (`.uninit.params`, magic "PSV!"), adds the OSD record and resets; `commit_pending`, at the next boot, runs `store::save` (erase the slot that is not current, payload, trailer, magic last) before the watchdog and the loop start (the single flash bank stalls code fetch for 1-2 s during an erase); `open` picks the newest valid slot, `stored` / `stored_osd` are memory-mapped slices of it (`MAX_LEN` 2048 B, `OSD_MAX_LEN` 512 B) | flash controller (FLASH_CR/SR/KEYR) | `params::boot` in `main` (`commit_pending`, `open`, `stored`); `osd::boot` (`stored_osd`); `params::save` from the MAVLink link on `MAV_CMD_PREFLIGHT_STORAGE` (`request_save`) |

## Boot sequence (GEPRC F405)

Before RAM is initialised, `handover.rs` (the runtime's `__pre_init`
hook, every family) puts the core where a reset puts it, whatever the
bootloader before it left (ADR-0033 "BC7g notes", DL229): interrupts
masked, `BASEPRI` and `CONTROL` cleared (main stack, privileged, no
floating-point context), the stack pointer loaded with the firmware's
stack top, SysTick off and un-pended, PendSV un-pended, every NVIC line
disabled and un-pended. The firmware does not assume a reset-like entry:
the Cube Orange's shipped bootloader enters it in thread mode on its own
process stack, with `BASEPRI` 0x20, `PRIMASK` 1 and its interrupts
enabled, one pending. After a plain reset this changes nothing.

0. **VTOR**, only in a build linked after a kept bootloader
   (`layout::APP_OFFSET` not 0): the vector table address is set to the
   firmware's own start, whatever the bootloader left there. Then
   interrupts are let through again (`handover::finish`); no NVIC line is
   enabled yet, so nothing fires until a driver enables its own. On the
   H7, before the HAL's start, every sleep-mode clock enable
   (`RCC_xxLPENR`) is set (`platform_embassy::clock::run_in_sleep`): the
   Cube's bootloader leaves `APB1LLPENR` at 0, and the time driver
   (TIM5) and the control timer (TIM6) then stop whenever the executor
   sleeps.
1. **DFU request?** A magic word in reset-surviving RAM means "enter the
   ST bootloader": jump to system memory (the MCU table's
   `[rom_loader] address`) before anything else.
2. **Reset cause** from `RCC_CSR` (power-on, pin, software, watchdog,
   brown-out), flags cleared. Every boot line ends with it (B7a): `Oxipilot
   ready, reset: pin`, and a boot problem too, `board image has no
   crystal; reset: power-on` (the problem texts are at most 33 characters
   so the cause always fits the STATUSTEXT).
3. **Parameters:** a pending save is written to the store slot that is
   not current, then the newest valid slot's table is loaded over the
   defaults ([storage](parameters.md)).
   `BENCH_PROFILE` from that table picks the compliance profile.
4. **Board image** from the layout's region (F405 L1: sector 2); clocks from its crystal value
   (168 MHz system, 48 MHz USB). Right after, the flash accelerator is
   switched on (prefetch, instruction and data cache in `FLASH_ACR`):
   embassy-stm32 sets only the wait states, and without it the worst
   control step was 804 us instead of 558 us. The DShot output's edges
   wait for absolute cycle-counter times, so its waveform does not depend
   on code speed ([Drivers](drivers.md#esc-output-dshot)).
5. **Firmware integrity:** CRC-32 of the flash against the stamp written
   by `fwstamp` (~20 ms). A mismatch is a CRITICAL STATUSTEXT, a
   critical heartbeat and a platform fault (arming refused, see below).
6. **Estimator bench:** the estimator's parts are timed on the board with
   the cycle counter (~0.5 s) and reported over MAVLink.
7. **Sensors from the image:** IMU on SPI (WHO_AM_I checked), barometer on
   I2C (initialised by its I/O task, retried while the chip boots). The
   serial ports get their roles (ADR-0014); the GNSS task starts on the
   GPS port and searches for the receiver in the background, the compass
   task probes the image's `mag0` bus the same way, so a missing or
   late-powered GNSS module delays nothing.
8. **Core:** `Autopilot::new(Config)` with the reset cause, the loaded
   parameters, the compliance profile, the vehicle on the `FRAME_TYPE`
   frame, the board's motor output count and `platform_fault`.
9. **Watchdog starts**, then the control timer at the board image's
   `loop_hz` (1 kHz without one; [Timing](../architecture/timing.md#loop-rate-from-the-board-image));
   then USB and the MAVLink link.

A failing step is reported, not hidden: the boot code goes into
STATUSTEXT and the heartbeat shows CRITICAL. A board image without a
crystal (`BOOT_NO_HSE`) is a warning everywhere: it arms, the boot
STATUSTEXT is WARNING, the heartbeat is not CRITICAL and the LED shows
the normal patterns (all follow `boot_fault`).

**Boot faults block arming.** `main.rs` `platform_fault()` sets
`Config::platform_fault` when the firmware CRC does not match its stamp
(an unstamped development build is not a fault), the board setup did not
finish (`boot_fault`: no board image, an image this build does not fit
(`board image app_offset mismatch`, `board image needs <class>`, `board image loop_hz unsupported`), IMU missing or not answering; no
crystal in the image, `BOOT_NO_HSE`, is only a warning), or the parameter store did not give
the last saved table (`params::store_fault`: corrupt store, failed save).
The core refuses every arm with `PlatformFault` for the whole run, and
the arm refusal says which fault and what to do
(`platform_fault_text`): `firmware CRC mismatch: reflash`, `board setup
fault (boot message)`, `params reset to defaults: check, Save`. The fact
is in the log header, so a replay refuses the same arms. Recovery: reflash
the firmware, fix the board image, or for the parameter store check the
values and Save ([storage](parameters.md)): the save restarts the board
and a store that then loads valid clears the fault.

## Sensor bring-up (H7 and K3 families, ADR-0033 BC7f)

`src/sensors.rs`, compiled for the H7 and the K3 (the F4 boards have
no S1 data and keep their own `setup_imu` / `setup_baro` in `targets/stm32/setup.rs`;
the F405 binary is byte for byte the one before). Between the clock
setup and the IMU, before the watchdog and the control timer:

1. **Rails and selects** (`power_up`): the steps of
   `oxi_board::bringup::plan` from the image and its S1 block. On the
   Cube Orange: `PA8` low (peripheral 5 V), `PE3` high (sensor 3.3 V),
   every chip select high (`PC14`, `PD7`, `PC13`, `PE4`, `PC2`, the idle
   `PC1`, `PC15`, the FRAM's `PD10`), 20 ms.
2. **IMU** (`setup_imu`): the image's IMUs in key order, each with its
   board file's `type`, then its `alternatives` in order; the first
   driver that passes `init` (reset, WHO_AM_I, configuration read back) is
   read in the control loop with its sensor's `rotation`. A chip that does
   not answer costs its driver's reset delays (200 ms for the MPU-style
   chips), then the next is tried. The status line lists the first three
   tries: `ok`, the identity byte read, or `?` (`imu: none answered, probe
   47`: the MPU-6000 probe read 0x47, an ICM-42688-P's id). Every SPI flag wait of the H7's SPI is
   bounded (`spin_until`, 20000 polls), so a dead bus ends in an error,
   not a hang; the SPI clock is the kernel clock / 16 (6.25 MHz, under
   the ICM-20948's and ICM-20649's 7 MHz).
3. **Barometer** (`setup_baro`): the image's barometers off the chosen
   IMU's bus first; the first whose bus comes up and that has a driver in
   the image is handed to the I/O task, which probes its `type` and
   `alternatives` every 100 ms until one answers
   (`oxi_drivers::baro::probe`, as on the F4: at the board's address, then
   at the other strap address on I2C). One on the IMU's SPI bus would be read with
   interrupts off around each transaction (`BaroSpi`, a few microseconds).
4. **Compass and GNSS**: as on the F405 (`mag::setup` on the image's
   `mag0` bus, `gnss::setup` on the port with the GPS role), on the H7's
   I2C v2 and USART v4 with DMA. The Cube board files pick `mag-common`, so the compass
   probe tries every compass driver.

Two status lines join the rotation (after the board's other extra
lines): `imu icm20602 spi4 rot 0 n 123456 probe ok` (the chosen IMU, its
rotation code, the samples read, one entry per probe: `ok`, the WHO_AM_I
byte read when it was wrong, `?` for a bus or configuration fault), or
`imu: none answered, probe 00 00 ff`; and `baro ms5611 spi1 err 0`. The
WHO_AM_I mismatch detail and the IMU temperature stay in the barometer
line as on the F405.

## Watchdog

**Hardware:** the independent watchdog (IWDG), 50 ms nominal (34-94 ms
over the LSI tolerance), is fed after every completed control step. A
stalled loop resets the board; a stalled USB task does not. A system
reset stops it, so the DFU path is unaffected.

**After a watchdog or brown-out reset** the core refuses to arm
(`UnexpectedReset`) until a deliberate restart; disarm is always allowed.
What to do after a reset *in the air* is an open decision (to be settled
against PX4's behaviour, DL57).

**Virtual:** `sim-runner` models the same watchdog on simulated time;
`Sim::hang_core` stops the core, and the restarted core is disarmed with
motors off and refuses to arm. The bench test on hardware is
`MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN` with `param1 = 99`, which spins the
loop on purpose. The other bench value, `param1 = 98`, does not touch the
loop: it takes the board off the USB bus for two seconds to test the link
recovery. Both are DENIED while armed and during an ESC link session.
