<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0033: A second MCU family (STM32H757 on the Cube Orange+), single-core first

**Status:** Accepted (2026-11-28, owner, DL348; BC7a to BC7i done). Proposed 2026-11-21 (BC7a: design and data only; BC7b:
schema S1 on the host, see "BC7b notes"; BC7c: build plumbing, see
"BC7c notes"; BC7d: the H7 platform, see "BC7d notes"; BC7e: boot under
the shipped bootloader, "BC7e notes"; BC7f: sensors, "BC7f notes"; BC7g:
the state a bootloader hands over, "BC7g notes", with the first start on
the board on 2026-11-26; BC7h: the sensors answer on the Cube, "BC7h notes", DL231; BC7i: the board's own compass, "BC7i notes", DL312 to DL314). Stage P7 of
ADR-0031. The bench board is a Cube Orange (STM32H743): see the note of
2026-11-21 at the end.
The bootloader decision (Decision 7, open questions 1 to 3, the packer and hand-over parts of BC7e) is superseded by ADR-0042 (own bootloader, OxiBoot; Accepted 2026-11-24, DL87).

## Context

- The firmware runs on one MCU, the STM32F405: `crates/platform-embassy`
  and `crates/firmware` (outside the workspace) are built with
  `embassy-stm32` feature `stm32f405rg`, and the platform layer programs
  F4 registers at fixed F4 addresses.
- The owner's Cube Orange+ carries an STM32H757 (Cortex-M7 480 MHz with a
  double-precision FPU, plus a Cortex-M4 240 MHz). It ran ArduPilot, so a
  serial bootloader sits at the start of its flash. ADR-0031 P7: first the
  H7 with everything on the M7, the M4 held off; P8 adds the M4 image.
- Owner's rules that bind the design: nothing board-specific in code (no
  `if board == ...`; pins, rates, addresses stay in `boards/*.toml`);
  MCU- and component-specific things stay in their own definition files;
  do not break the existing structure to a large extent; do not limit the
  design to the hardware at hand. `unsafe` is allowed for what the
  language cannot express and for measured performance, with a SAFETY note
  per use (owner, 2026-11-21; ADR-0032, in review).
- ADR-0026: the control step's machine code is compared with a committed
  baseline (`hotpath`); the F405 path must stay byte-identical where it can.

## Survey: what assumes the F405 today

Measured by reading and grepping the tree at 3aa0ecd (`crates/platform-
embassy/src`, `crates/firmware/{src,build.rs,link,.cargo}`, `crates/board`,
`tools/*`, `tools/ci/gates.sh`); there is no root `.cargo/config.toml`.
H7 facts come from `stm32-metapac` 21.0.0's chip metadata for the
STM32H757ZI (the data embassy-stm32 0.6.0 is built on, generated from ST's
CubeMX database) and from embassy-stm32 0.6.0's sources; they are to be
compared with ST RM0399 / DS12930 (not opened in this session).
"Shared" means the same code can serve both families with addresses and
bit positions moved into data; "per family" means a second implementation.

### Build, chip selection, entry

| Where | F405 assumption | H7 needs | Kind |
|---|---|---|---|
| `crates/firmware/Cargo.toml` | `embassy-stm32` features `stm32f405rg`, `time-driver-tim5`; `cortex-m` `critical-section-single-core` | chip `stm32h757??-cm7`; TIM5 exists (32-bit) on H7, keep; single-core critical section is right for P7 only | data (feature) |
| `crates/platform-embassy/Cargo.toml` | also names `stm32f405rg`: two chip features would unify into one build | the chip must be chosen in one place only (the firmware) | move |
| `crates/firmware/build.rs:47,273` | `const FIRMWARE_MCU = "stm32f405"`, asserts `board.mcu == FIRMWARE_MCU`, reads `mcu/stm32f405.toml` | the MCU of the enabled feature, checked against the board file | data |
| `crates/firmware/src/main.rs:985` | `embassy_stm32::init(config)` | with a `-cm7`/`-cm4` chip feature embassy-stm32 has no `init`; `init_primary(config, &'static MaybeUninit<SharedData>)` (verified in `src/lib.rs`, `_dual-core`) | per family |
| `crates/firmware/.cargo/config.toml` | triple `thumbv7em-none-eabihf`, rustflags `-Tlink.x`, no machine outliner | same triple (see Decision 3); per-family rustflags cannot key on the triple | data |

### Memory, link layout, flash layout

| Where | F405 assumption | H7 needs | Kind |
|---|---|---|---|
| `crates/firmware/link/memory.x` | FLASH `0x08000000`, 768 K ("sectors 0-9; 10 = parameters, 11 = board image"); RAM `0x20000000` 128 K | `0x20000000` is the H7's DTCM, which DMA1/DMA2 cannot reach; RAM for `.data/.bss` must be AXI SRAM (`0x24000000`, 512 K), stack and step state in DTCM (Decision 6). Flash 2 x 1 MB banks, 128 K sectors; the app starts at `0x08020000` | data (per MCU) |
| `crates/firmware/build.rs` (`flash_region`, `app_offset`) | moves FLASH by `board.app_offset`; writes `layout.rs` | works as is for the Cube's `0x20000` | shared |
| `crates/platform-embassy/src/board.rs:13,17` | board image at `0x080E0000` (sector 11), parameters at `0x080C0000` (sector 10) | the Cube's bootloader erases every sector above itself on each upload (bootloader section): the image cannot live in a sector of its own | data + design (Decision 7) |
| `crates/firmware/src/main.rs:451` | boot text "no board image in flash sector 11" | text names no sector | text |
| `crates/platform-embassy/src/param_flash.rs:21-44,160` | sector 10, F4 `FLASH` at `0x40023C00` (`KEYR` 0x04, `SR` 0x0C, `CR` 0x10; `SER` bit 1, `SNB` from bit 3, `STRT` bit 16, `LOCK` bit 31, `PSIZE` x32), save across a reset because one bank stalls on erase | H7 `FLASH` at `0x52002000`, per-bank `KEYR/CR/SR/CCR` (`LOCK` bit 0, `PG` 1, `SER` 2, `PSIZE` 4-5, `START` 7, `SNB` 8-10), 32-byte flash words with ECC; two banks, so an erase in bank 2 does not stall code in bank 1. On the Cube, parameters belong in the FRAM (Decision 7) | per family |
| `crates/platform-embassy/src/dfu.rs:14` | system memory (ROM DFU) at `0x1FFF0000` | H7 system memory at `0x1FF00000` (to confirm in RM0399); on the Cube the normal way back is the board's own bootloader (Decision 7) | data + per board kind |
| `crates/firmware/src/main.rs:960` | writes VTOR when `APP_OFFSET != 0` | needed on the Cube; unchanged | shared |
| `crates/board/src/fwstamp.rs`, `tools/fwstamp` | length + CRC of the `.bin`, found by magic | MCU-independent | shared |
| `crates/board/src/lint.rs:383` | `VECTOR_TABLE_ALIGN = 512` ("every STM32F4") | H757: 16 + 150 vectors = 664 bytes, VTOR alignment 1024; the Cube's `0x20000` passes either way | data (per MCU) |

### Clock tree and timing constants

| Where | F405 assumption | H7 needs | Kind |
|---|---|---|---|
| `crates/firmware/src/main.rs:494` (`clocks`) | HSE 4..26 MHz to a 1 MHz PLL input, `MUL336`, P /2, Q /7: 168 MHz, APB1 /4, APB2 /2, 48 MHz USB from Q | power supply first: the Cube's H757 is wired for direct SMPS (ArduPilot's hwdef: `SMPS_PWR`, which writes `PWR_CR3 = SMPSEN | USB33DEN`); embassy's default is `SupplyConfig::LDO`. The supply setting is write-once per power-up, and the bootloader has already written it: a different value is refused and can hang the boot. Then VOS, PLL1 from 24 MHz, 400 MHz at VOS1 first (480 needs VOS0), USB 48 MHz from HSI48 or PLL3, `USB33DEN` | per family |
| `crates/platform-embassy/src/lib.rs:24` | `SYSCLK_HZ = 168_000_000`, used by `delay_ns` | from the clock setup, one place | data |
| `crates/platform-embassy/src/{uart,i2c,spi,adc,pwm,onewire,dshot}.rs` | `PCLK1 42 MHz`, `PCLK2 84 MHz`, `PCLK1_MHZ 42`, `APB1_HZ`/`APB2_HZ`, timer clocks `SYSCLK` and `SYSCLK/2`, `TIMER_HZ 84 MHz` (exact ARR for 96 kHz), DShot bit `SYSCLK / rate` | H7 peripherals have kernel-clock muxes (`D2CCIP2R.USART234578SEL`, `SPI45SEL`, ...); every rate must come from the clock setup, not from literals | data |
| `crates/firmware/src/main.rs:665,836,887,908,922`, `bench.rs:46`, `plainbench.rs` | TIM6 prescaler 83 (84 MHz timer clock); cycles to us as `/ 168` | prescaler and cycles-per-us from the clock setup | data |
| `crates/firmware/src/main.rs:994` | F4 `FLASH.ACR` prefetch, I- and D-cache (the ART) | no ART on H7; the M7's L1 caches (16 K I, 16 K D) instead (Decision 6) | per family |

### Peripherals

| Peripheral | Where | F405 assumption | H7 (metadata) | Kind |
|---|---|---|---|---|
| GPIO | `gpio.rs:9,52`; `dshot.rs:74`; `bdshot.rs:45`; `onewire.rs` via `port_register` | base `0x40020000`, ports `0x400` apart, clock in `RCC_AHB1ENR` (through the F4 PAC) | GPIO v2 on both (same MODER/OTYPER/OSPEEDR/PUPDR/IDR/BSRR/AFR layout); base `0x58020000`, `0x400` apart, A..K; clock in `RCC_AHB4ENR` (`0x580244E0`), same bit per port | shared, data |
| USART | `uart.rs` | USART v1 (`SR` 0x00, `DR` 0x04, `BRR` 0x08, `CR1` 0x0C ...), bases and `RCC_APB1ENR`/`APB2ENR` bits per instance, 1..6 only | USART v4 (`CR1` 0x00, `CR2`, `CR3`, `BRR` 0x0C, `ISR` 0x1C, `RDR` 0x24, `TDR` 0x28, FIFO, `RXINV`/`TXINV`); USART2/3, UART4/5 and USART1/6 at the same addresses as on the F4, UART7 `0x40007800`, UART8 `0x40007C00`; enables in `APB1LENR`/`APB2ENR` | per family |
| USART RX DMA | `uart.rs:148-160` | the F405 request map is in code (USART1 DMA2 S2 ch4, ... USART6 DMA2 S1 ch5): MCU data that left its file | DMAMUX request numbers (USART2 43, USART3 45, UART4 63, USART6 71, UART7 79, UART8 81) | data (move to the MCU table) |
| I2C | `i2c.rs:23,49,158` | I2C v1 (`CR1/CR2/CCR/TRISE`, `SB/ADDR/BTF/POS`), instances 1..3 at `0x40005400..`, `PCLK1 42 MHz` | I2C v2 (`TIMINGR`, `CR2.NBYTES/AUTOEND`, `ISR.TXIS/RXNE/TC/NACKF`); I2C1..3 same addresses, I2C4 at `0x58001C00` (D3, `APB4`); the NVIC hold logic (`hold`/`release`) is ARMv7-M and shared | per family (+ shared NVIC part) |
| SPI | `spi.rs` | SPI v1 through the F4 PAC (`CR1.BR/CPOL/CPHA`, `SR.TXE/RXNE/BSY`, `DR`), SPI1..3, APB/8 | SPI v4 (`CFG1.MBR/DSIZE`, `CFG2`, `CR1.SPE/CSTART`, `SR.TXP/RXP/EOT`, `TXDR/RXDR`, `TSIZE`); SPI4 at `0x40013400`. `SpiDev::transaction` is in the step (hotpath baseline) | per family |
| DMA streams | `uart.rs:164-181`, `bdshot.rs:51-52,250-400` | DMA1 `0x40026000`, DMA2 `0x40026400`, stream registers at `0x10 + 0x18 n` with `CHSEL` in `CR` bits 25-27; clocks `AHB1ENR` bits 21/22 | same stream block at DMA1 `0x40020000`, DMA2 `0x40020400`, no `CHSEL`: the request is set in `DMAMUX1` (`0x40020800`, one channel register per stream); DMA1/2 do not reach DTCM/ITCM; the D-cache needs maintenance or a non-cacheable region | shared streams + per-family request select |
| Timers, PWM | `pwm.rs:84-126`, `onewire.rs:50,315` | bases for TIM1-4, 8-14, enables through the F4 PAC, clocks `SYSCLK`/`SYSCLK/2` | same addresses for TIM1-8, 12-14, same channel layout (CR1, EGR, CCMR1/2, CCER, PSC, ARR, CCR1..4, BDTR); TIM9-11 do not exist, TIM15-17 do; enables in `APB1LENR`/`APB2ENR` | shared, data |
| Control timer | `main.rs:662-689,941` | TIM6, `TIM6_DAC` vector, 84 MHz | TIM6 at the same address, vector also `TIM6_DAC`; clock differs | shared, data |
| ADC | `adc.rs` | ADC v2 (`ADCPRE`, `SMPR` 480 cycles, `CR2.SWSTART`), 12 bit | ADC v4 (16 bit, calibration, `DEEPPWD`/`ADVREGEN`, kernel clock mux); ADC12 inputs `INPn` | per family |
| Watchdog | `watchdog.rs:12` | IWDG at `0x40003000` | IWDG1 at `0x58004800`, same `KR/PR/RLR/SR` | shared, data |
| Reset cause | `watchdog.rs:21-29` | `RCC_CSR` `0x40023874`, flags 24..31 | `RCC_RSR` at `0x580244D0` (and per core `RCC_C1_RSR`): `RMVF` 16, `BORRSTF` 21, `PINRSTF` 22, `PORRSTF` 23, `SFTRSTF` 24, `IWDG1RSTF` 26, `WWDG1RSTF` 28, `LPWRRSTF` 30 (metadata) | shared decode, data |
| USB | `main.rs:76,1152,1200-1208,2247,2394` | `OTG_FS` on PA11/PA12, `pac::USB_OTG_FS` registers for the IN-endpoint abort | `USB_OTG_FS` at `0x40080000` on PA11/PA12 (AF10), vector `OTG_FS`: same names; same OTG IP (`otg v1`); needs `USB33DEN` and a 48 MHz kernel clock | shared |
| Cycle counter | `main.rs:681`, `dshot.rs:77`, `onewire.rs:61`, `bench.rs:55` | DWT `CYCCNT` at `0xE0001004`, enabled through `DCB`/`DWT` | the same, but the M7's DWT has a software lock (`DWT_LAR`): `cortex_m`'s `DWT::unlock()` before enabling (to confirm on silicon) | shared + one call |
| Executor interrupt | `build.rs` (`IO_SWI` from the MCU's `swi`) | `UART4` | data: `mcu/stm32h757.toml` gives `SPDIF_RX` | shared |

### Ports, parameters, board schema, tools

| Where | F405 assumption | H7 needs |
|---|---|---|
| `crates/firmware/src/ports.rs:20`, `core-autopilot` params `SER1_FUNC..SER6_FUNC` | UART instances 1..6: `assign` skips any higher instance, so the Cube's UART7 and UART8 (GPS2) are never offered | `SER7_FUNC`/`SER8_FUNC` (a core parameter change: its own package, outside BC7's platform work) |
| `crates/firmware/src/{main,mag}.rs` | status texts "bus is not i2c1..3" | the H757 has I2C4 (the Cube's internal compass) |
| `crates/board/src/lib.rs:157`, `mcu.rs:104`, `lint.rs` (DMA solver) | `DmaSlot { dma, stream, channel 0..7 }`; `gpio_dma` "STM32F4: DMA2 only"; every SPI bus and every DShot output needs fixed DMA slots | a DMAMUX form: any stream of the controllers the table names, with a request number (schema S1) |
| `crates/board/src/board.rs` | no power switches, no idle chip selects, no SDMMC, no FRAM kind, no memory regions | the Cube needs all of them to read a sensor (board file header) |
| `tools/ci/gates.sh:27-30,173-213` (`size`) | budget 1 MB / 128 KB (F405), one firmware build, sections `.vector_table/.text/.rodata/.data`, RAM `.data/.bss/.uninit` | per-MCU budgets from the MCU table; extra RAM sections (`.dtcm`, `.dma`) counted |
| `tools/ci/gates.sh:215-252`, `tools/hotpath` | one baseline (`baseline.txt`, root `TIM6_DAC`), "the default board"; `HOTPATH_BOARDS` against the same baseline | a baseline per MCU (Decision 5) |
| `tools/sizecheck` | a stub ("not implemented yet") | nothing |
| book (`guides/flash`, F15 notes) | dfu-util to `0x08000000` and the image to `0x080E0000` | the Cube is flashed through its bootloader (Decision 7) |

What the survey changes in the picture: register-level code is not only
addresses. GPIO, timers, DMA streams, IWDG, reset flags, USB and the DWT
can be shared once their numbers are data; USART, I2C, SPI, ADC, flash
programming, the clock and power setup, the caches/MPU and embassy's init
need an H7 implementation. Two F4 facts sit in code today and should move
into `mcu/stm32f405.toml` when the schema grows (the USART RX DMA map, the
vector-table alignment), without changing the F405 binary.

## Decision

1. **One MCU table, one cargo feature, one family directory.**
   - Each `mcu/<name>.toml` gets (schema S1) `family` (`stm32f4`,
     `stm32h7`) and `embassy_chip` (`stm32f405rg`, `stm32h757??-cm7`).
   - The firmware crate gets one feature per MCU table,
     `mcu-stm32f405` (in `default`, so `cargo build --release` stays the
     F405 build) and `mcu-stm32h757`; each enables exactly one
     `embassy-stm32/<chip>` and one `platform-embassy/<family>` feature.
     `platform-embassy` stops naming a chip; it refuses to build with no
     family or two (`compile_error!`).
   - `build.rs` replaces `FIRMWARE_MCU` with the one `mcu-*` feature
     enabled, reads that MCU table, and fails the build when the board
     file's `mcu`, the table's `embassy_chip` (checked against the
     feature's own entry in `Cargo.toml`) or the core's `target` (against
     `TARGET`) disagree. Nothing in code names a board; the only branch
     is the feature, and the feature is the MCU table's name.
   - Inside `platform-embassy` the family split is a module boundary
     that keeps every module path: `#[cfg_attr(feature = "stm32h7", path
     = "h7/uart.rs")] pub mod uart;` for the per-family modules
     (`uart`, `i2c`, `spi`, `adc`, `param_flash`, `clock`, `memory`), one
     shared file with family constants generated by `build.rs` from the
     MCU table for the shared ones (`gpio`, `pwm`, `dshot`, `bdshot`,
     `onewire`, `watchdog`). The F4 files stay where they are, untouched.
   - The H7 build is `OXI_BOARD=../../boards/cube-orange-plus.toml cargo
     build --release --no-default-features --features tier0,mcu-stm32h757
     --target-dir target/stm32h757`, run by `gates.sh` (Cargo cannot
     pick a feature from an environment variable; the script reads the
     board's `mcu`, `build.rs` checks it).

   Compared:

   | Mechanism | Chooses the embassy chip? | F405 symbols and bytes | Cost |
   |---|---|---|---|
   | cfg emitted by `build.rs` from `OXI_BOARD` | **no**: dependency features are resolved before any build script runs | unchanged | cannot work alone; used here only for generated constants |
   | per-family sub-crates (`platform-stm32f4`, `platform-stm32h7`) | yes, through optional dependencies | every platform symbol is renamed (`platform_embassy::spi::...` becomes `platform_stm32f4::spi::...`): the hotpath baseline must be rewritten, and shared code needs a third crate | three crates, a baseline rewrite |
   | **one feature per MCU table + `#[path]` family files (chosen)** | yes | module paths, symbols, file paths (panic locations in `.rodata`) unchanged | two features, one checked mapping |

   *Amended 2026-11-24 (BC7c, DL66):* "symbols unchanged" holds for the
   demangled paths, not for the symbol hashes. A new cargo feature, build
   script or build-dependency changes the crate's `-C metadata`, so its
   symbol hashes change and the linked layout of the F405 moves (measured
   in BC7c: an empty `mcu-stm32f405 = []` feature on the firmware alone,
   or an empty `build.rs` in `platform-embassy` alone, changes the `.bin`).
   The mechanism stays the chosen one; what the F405 is held to is
   Decision 2 as amended.

2. **The F405 keeps its code.** *Superseded wording (2026-11-21):* "The
   package that adds the features and the H7 directory (BC7c) is accepted
   only if the F405 `.bin` from `llvm-objcopy -O binary` is byte for byte
   the one before (as BC2 did), `hotpath` passes on the unchanged
   `baseline.txt`, and `size` reads the same flash and RAM."

   *Amended 2026-11-24 (owner, DL66):* BC7c and every later MCU-family
   package are accepted when the F405 build passes `hotpath` on the
   existing `baseline.txt` without rewriting it, stays inside the size
   budget (`size`), and has the same function set (names and sizes). The
   `.bin` need not be byte-identical: no second family can meet that,
   because the `mcu-*` feature changes the crates' metadata hashes and
   with them the link order (Decision 1, amendment). Measured on BC7c
   (commit 099f8ab, main checkout): hotpath 173 functions, 39693
   instructions, 126434 bytes, 1245 call sites, equal to the baseline
   with no baseline change; flash 328072 B against 328080 B on main; RAM
   99580 B on both; all 747 functions the same names and sizes.

   F4 facts that move into the MCU table become `const`s with the same
   values, which compile to the same code; where a move cannot be shown
   to keep the code, it is left for later.

3. **Target triple and the FPU.** Both families build for
   `thumbv7em-none-eabihf` (`[[core]] target`, already data; the M4 of
   P8 too). The triple's FPU is single precision; the M7 has FPv5 with
   double precision. The core's no-`f64` rule is about the core's own
   arithmetic and does not change. What does change: `libm`'s `f32`
   functions use `f64` inside (the F405 baseline's step reaches
   `__aeabi_dmul`, `__aeabi_dadd`, `__adddf3`, `__muldf3`, `__divdf3`
   from `sinf`, `cosf`, `k_sinf`, `k_cosf`, `rem_pio2f`, `cbrtf`, and
   `__aeabi_f2d`/`__aeabi_d2f` from `Quat::to_euler`), all soft-float
   today. Hardware double (`-C target-cpu=cortex-m7`, plus `+fp64` if the
   objdump shows no `vmul.f64` without it) is a separate, measured
   package (BC7 after the end point): IEEE-754 results are the same in
   software and hardware, which keeps replay (ADR-0006), and it is the
   first per-family rustflag, passed by `gates.sh` with `--config`
   because `.cargo/config.toml` keys on the triple both families share.
   P7 starts without it, so the core's part of the step compiles to the
   same instructions on both MCUs.

4. **What is data and what is code.** Data in `mcu/*.toml` (schema S1):
   memory regions, peripheral bases and RCC enable bits for the shared
   modules, DMA (fixed slots for F4, DMAMUX request numbers for H7), the
   vector-table alignment, the reset-flag bit map. Code per family: the
   IP drivers named in the survey. Board data in `boards/*.toml` (schema
   S1): power switches (pin, on level, settle time), idle chip selects
   per bus, the supply configuration (`supply = "direct_smps"`: it is a
   fact of the board's wiring, not of the MCU), storage kinds (FRAM;
   SDMMC later).

5. **hotpath gets a baseline per MCU.** `tools/hotpath/baseline.txt`
   stays the F405's (no rename, no churn); the H7 gets
   `tools/hotpath/baseline-stm32h757.txt`, written once with
   `HOTPATH_WRITE=1` by the first package whose H7 build runs the step
   (BC7e), with the reason in the PR. The gate builds each MCU's
   reference board (F405: the default build; H7: the Cube) and checks it
   against its own file. The step's driver code differs between the
   families (SPI v4, GPIO base), so one baseline cannot serve both; while
   the rustflags are equal, the `core_*` functions of the two baselines
   must have equal instruction counts, which the gate can assert as a
   cross-check.

6. **Memory, caches and the MPU on the M7.**
   - Flash: our image from `0x08020000`; code from bank 1; flash wait
     states set by embassy for the chosen clock.
   - DTCM (128 KB, zero wait, never cached, out of DMA1/2's reach): the
     stack (`_stack_start` at its top in `memory.x`) and, from BC7f, the
     control step's state (the `Autopilot`, the estimator, the IMU
     sample), placed in a `.dtcm` section and written at boot before the
     control interrupt starts.
   - AXI SRAM (512 KB): `.data`, `.bss`, `.uninit` (the DFU and
     save-pending words survive a system reset there).
   - SRAM1-3 (D2, next to DMA1/2): a `.dma` section for every DMA buffer
     (UART rings, the DShot capture), non-cacheable through the MPU.
   - SRAM4 (D3): the `[shared]` region of P8, non-cacheable.
   - ITCM (64 KB): the step reaches 118 KB of code (F405 baseline), so
     ITCM can hold only its hottest part; whether that buys anything over
     the 16 KB I-cache is measured (BC7f), not assumed.
   - Order: the first boot runs with the I-cache on and the D-cache off
     (no coherence question); the D-cache with the `.dma` MPU region
     comes with BC7f, with a boot-time read-back of the MPU regions.
   - `unsafe` (ADR-0032, a SAFETY note each): MPU region writes; the
     `#[unsafe(link_section)]` statics in `.dtcm` and `.dma`; cache clean
     and invalidate where a buffer is not in the non-cacheable region;
     DMAMUX and stream registers (raw volatile, as today); the RTC backup
     register and `PWR_CR1.DBP` for the bootloader handshake; H7 flash
     programming; the M4 park stub (below); `init_primary`'s shared data
     (P8).

7. **Bootloader, flashing and where things live on the Cube.**

   Known from documents (ArduPilot's bootloader and hwdef sources, read
   for facts; see the reading log):
   - The bootloader occupies the first 128 KB sector (bootloader hwdef:
     `FLASH_RESERVE_START_KB 0`, `FLASH_BOOTLOADER_LOAD_KB 128`; app hwdef:
     `FLASH_RESERVE_START_KB 128`): the application starts at
     `0x08020000`. Its board id is 1063 (`AP_HW_CUBEORANGEPLUS`), its USB
     ids `0x2DAE`/`0x1058`. *(Corrected in BC7e, DL210: those are the
     Orange+'s; the bench board is a Cube Orange, board id 140, USB
     `0x2DAE`/`0x1016`.)*
   - It boots the application only when the first words are programmed
     and the reset vector points inside `[0x08020000, 0x08020000 +
     fw_size)`; it sets VTOR to the application start before the jump.
     The firmware check of signed or "check firmware" builds (an app
     descriptor with CRCs) is a build option, off by default.
   - It waits for an uploader (by default 5 s), or stays when RTC backup
     register 0 holds `0xB0070001` ("hold"), or boots at once on
     `0xB0070002` and after a watchdog reset (fast-boot builds).
   - Its upload protocol, over USB CDC (and some UARTs): command byte,
     arguments, `EOC` `0x20`; replies `INSYNC` `0x12` then `OK` `0x10` /
     `FAILED` `0x11` / `INVALID` `0x13`. `GET_SYNC` `0x21`; `GET_DEVICE`
     `0x22` (bootloader revision, board id, board revision, flash size
     for the application, ...); `CHIP_ERASE` `0x23`, which erases
     **every** application sector; `PROG_MULTI` `0x27` (at most 64
     bytes); `GET_CRC` `0x29`; `BOOT` `0x30`. The first words are held
     back and written at `BOOT`, so an interrupted upload never boots.
   - Ground stations upload `.apj` files: JSON with `board_id`, `magic`
     `"APJFWv1"`, `image` (base64 of the zlib-compressed `.bin`),
     `image_size` and descriptive fields.

   Placement on the Cube (and on any board whose bootloader erases its
   whole application area):
   - `0x08000000`-`0x0801FFFF`: the board's bootloader, never written by us.
   - `0x08020000`: our vector table and firmware, the stamp inside it as
     today.
   - The **board image directly after the firmware**, at the next 32-byte
     boundary after the stamp's length; the packer (`fwstamp` grown into
     a packer, or a sibling tool) appends it and writes the `.bin` and an
     `.apj`. One upload carries both, so an erase never leaves a firmware
     without its board. The F405 keeps sector 11; where the image lives
     is a board/MCU layout fact in the table, not a branch on a board.
   - **Parameters in the FRAM** on SPI2 (CS PD10): they survive uploads,
     and writing them stalls nothing. Until the FRAM driver exists the
     table lives in RAM (defaults at each boot, said in the boot line).
   - The M4's default boot address is the start of bank 2, `0x08100000`
     (to confirm in the option bytes). Our link keeps a tiny park stub
     there (an initial stack pointer and a reset handler that waits for an
     event forever), so whatever the M4's boot option, it never runs our
     M7 code.
   - "Reboot to bootloader" on the Cube writes the hold value to RTC
     backup register 0 and resets: the board's bootloader stays on USB
     and the uploader takes over. The ROM DFU (`0x1FF00000`) stays
     reachable only as an explicit second command, because DFU can
     overwrite the board's bootloader.

   To confirm on the owner's board (read-only steps, the owner flashes):
   the bootloader's revision, board id and application size (`GET_DEVICE`),
   whether it is a firmware-checking or signed build, that the hold value
   keeps it on USB, the BCM4/BCM7 option bits and the M4 boot address, the
   chip's package (it selects the embassy feature), the direct-SMPS
   supply, the 24 MHz crystal, that the bootloader leaves the sensor rail
   (PE3) off.

## Staged plan for the rest of BC7

Each package lands alone; the F405 binary stays identical throughout.

| Package | What | What it proves | Gate |
|---|---|---|---|
| BC7a | This ADR, `mcu/stm32h757.toml`, partial `boards/cube-orange-plus.toml` | the survey; the data the schema carries | `boardlint`, `docs` |
| BC7b | Schema S1 (host): MCU `family`, `embassy_chip`, `vector_table_align`, `[[memory]]`, peripheral bases for the shared modules, the DMAMUX form (`dma_mux`, request numbers, stream pool); board power switches, idle chip selects, `supply`, FRAM kind; lint and image tags for them (optional, absent on the F405 boards). The Cube file completed: SPI buses, both ICM-42688-P, power switches, idle selects, AUX outputs | F405 images byte-identical (a test compares), the Cube passes, new invalid-board tests fail as meant | `boardlint`, `test` |
| BC7c | Build plumbing: `mcu-*` features, chip feature out of `platform-embassy`, `build.rs` checks, `#[path]` skeleton for `h7/`, family constants generated from the table, `gates.sh` builds both (done 2026-11-24, "BC7c notes") | ~~F405 `.bin` byte-identical,~~ (superseded by DL66: a feature moves the link order) F405 hotpath on the unchanged baseline, size in budget, same function set; the H7 firmware type-checks (`cargo check`) | `size`, `hotpath`, a new `h7` build step |
| BC7d | H7 platform on the host: clock and power setup (direct SMPS, 400 MHz), `init_primary`, GPIO/TIM/IWDG/reset decode through the shared modules, USART v4 + DMAMUX RX, I2C v2, SPI v4, `memory.x` from the table (AXI SRAM, DTCM stack), M4 park stub, VTOR, I-cache, DWT unlock (done 2026-11-24 for the H743, "BC7d notes"; the H757 parts, direct SMPS, `init_primary` and the M4 park stub, wait for P8) | the H7 firmware links; its size is in budget; unit tests for the data-driven parts (reset decode, DMAMUX channel index, register offsets against the metadata) | `size` (H7 budget), `test` |
| BC7e | Boot on the Cube: packer (image after the firmware, `.apj` with board id 1063; as built: the image at sector 6, board id 140, "BC7e notes"), reboot-to-bootloader by the RTC hold value, LED, watchdog and reset cause, USB CDC MAVLink heartbeat and boot STATUSTEXT, control loop running without sensors (arming refused) | **boots on the Cube, MAVLink over USB**; the hold handshake; the bootloader facts confirmed | `hotpath` baseline-stm32h757 written; owner's bench |
| BC7f | Sensors: power switches and idle chip selects from the image, ICM-42688-P on SPI4 read in the control loop, rotation measured on the bench, external compass on I2C1/2 with the existing drivers, GNSS on GPS1 by USART v4 DMA | **sensors read** (WHO_AM_I, samples in telemetry, IMU temperature) | `hotpath` (H7) updated with the reason; bench |

After the end point, still before a flight on the Cube: DTCM state,
D-cache with the `.dma` MPU region, ITCM measured; hardware double
(`target-cpu=cortex-m7`) measured; FRAM driver and parameter storage; DShot
on the six AUX outputs (bitbang at the H7's GPIO base, then the DMAMUX
capture); ADC v4 battery monitor; MS5611 driver and an SPI barometer path;
AK09916 on I2C4; `SER7_FUNC`/`SER8_FUNC`; the IO co-processor question
(open question 5).

### What P8 adds (BC8)

The M4 image: a second build (`OXI_CORE=m4`, chip `-cm4`, `init_secondary`)
with its own `memory.x` (code in bank 2 instead of the park stub, data in
SRAM1-3); the M7 releases the M4 (with BCM4 off: `RCC_GCR.BOOT_C2`, with
an HSEM handshake) after `init_primary` has written `SharedData` in SRAM4;
SRAM4 non-cacheable on the M7's MPU; the `Shm` topics attached there
(ADR-0031 P6); the HSEM doorbell; peripheral ownership checked by
boardlint; one `.apj` carrying both images at their addresses; GNSS,
compass and barometer moved to the M4 by the board's `[placement]`; a
critical section that is correct across cores where one is needed.

## Open questions for the owner

1. **Board image on a board whose bootloader erases everything.**
   Recommendation: directly after the firmware in the same upload
   (above). Alternatives: compiled into the firmware from `OXI_BOARD`
   (loses ADR-0008's "board without a rebuild"), or a fixed last sector
   (every upload pads to it: about 1 MB more per upload).
2. **Parameters on the Cube.** Recommendation: the FRAM (as the board's
   design intends). Alternative: the last flash sector of bank 2, saved
   without a reset but erased by every upload.
3. **Keep the Cube's bootloader?** Recommendation: yes; upload through it
   (`.apj` from Mission Planner or QGroundControl first, our own uploader
   later). Replacing it through ST's ROM DFU is possible but can leave the
   board without a recovery path.
4. **Clock.** Recommendation: 400 MHz at VOS1 first; 480 MHz at VOS0
   later, as a measured package.
5. **The eight MAIN outputs belong to the IO co-processor (an STM32F1 on
   USART6).** Recommendation: P7 and the first flights use only the six
   AUX outputs of the H757 (enough for a quad or hexa); a driver for the
   co-processor's protocol is a separate decision, after BC8.
6. **Hardware double precision on the M7.** Recommendation: a separate
   measured package after the end point, with its own hotpath baseline
   change.
7. **The gate's cost.** Building the H7 firmware in every gate run adds
   minutes. Recommendation: yes, from BC7c on; a firmware that only one
   family builds rots.
8. **ICM-45686 on newer Cube Orange+ units.** ArduPilot probes either an
   ICM-42688-P or an ICM-45686 at the same chip selects. Recommendation:
   the firmware reads WHO_AM_I and says which chip it found; a 45686
   driver only if the owner's unit has one.

## Consequences

- One MCU table and one feature decide a family; `boardlint` keeps
  checking every board, and a board file for an MCU the firmware is not
  built for is refused by `build.rs` with the command to use.
- Two builds in the gate, two hotpath baselines, two size budgets.
- The schema grows (S1) before any H7 code: the F405 board files and
  images do not change.
- `boards/cube-orange-plus.toml` is partial until S1: no SPI bus, no IMU,
  no outputs (its header lists what is left out and why). (BC7b: S1 is in;
  both Cube files carry their buses, IMUs, switches and outputs.)

## Alternatives and why they were rejected

- **A board-name branch or a `cfg(board)`**: forbidden by the owner's rule.
- **Per-family sub-crates**: rename every platform symbol (hotpath
  baseline rewrite for the F405) and need a third crate for shared code;
  the `#[path]` split gives the same boundary without either.
- **`build.rs`-emitted `cfg` alone**: cannot pick the embassy chip.
- **Bending the F4 DMA schema for DMAMUX** (writing request numbers into
  `channel`): would pass the lint with numbers that mean something else;
  rejected for the schema stage.
- **Flashing the Cube through ST's DFU and our own layout**: possible, but
  gives up the board's recoverable bootloader for no gain at this stage.

## Note (2026-11-21): the bench board is a Cube Orange

Read over USB while it runs ArduPilot (read-only): USB `0x2DAE:0x1016`,
banner "CubeOrange", `board_version` `0x8c0000`, an IO co-processor, and
ArduPilot's device ids of an ICM-20602, ICM-20948 and ICM-20649 and two
MS5611. The owner's board is a **Cube Orange (STM32H743, one Cortex-M7)**,
not a Cube Orange+ (STM32H757). Consequences, without rewriting the
decisions above (the owner will be asked):

- The staged plan BC7c..BC7f is for the H743 first: `mcu/stm32h743.toml`
  and `boards/cube-orange.toml` (completed in BC7b) are the reference MCU
  and board of the H7 build; where the text above says H757 or Cube
  Orange+, the same step applies to the H743 and the Cube Orange.
- The H743 has no SMPS: its supply is the LDO (`supply = "ldo"`; the
  direct-SMPS caution of the survey applies to the Orange+ only).
- The dual-core work (P8, BC8) has no board on the bench.
  `mcu/stm32h757.toml` and `boards/cube-orange-plus.toml` stay valid under
  schema S1, so the two-image placement keeps a real table to lint
  against, but they are no longer the completed target.
- The bootloader facts above were read from the CubeOrangePlus sources;
  the Cube Orange's hwdef keeps the same 128 KB bootloader and application
  start (`FLASH_RESERVE_START_KB 128`), its board id is
  `AP_HW_CUBEORANGE` and its USB product id `0x1016`: to confirm with
  `GET_DEVICE` as listed in Decision 7.

## BC7b notes (schema S1, 2026-11-21)

What the package added and the details the plan left open, decided here.

1. **The MCU table** gains, all optional: `[mcu] family`, `embassy_chip`,
   `vector_table_align` (absent: 128, the ARMv7-M minimum; the F405 table
   says 512, the H7 family 1024); `[[memory]]` (`name`, `kind` flash/ram,
   `origin`, `length`, `dma`: the controllers that reach it, absent = not
   said); `[periph.<name>]` (`base`, `stride` + `count` for the GPIO
   ports, `enable = { register, bit }` with an absolute register address,
   `ip` the IP block and version); `[reset]` (register, clear bit, one bit
   per cause); `[dma_mux] pool` (per controller: `dma`, `streams`, the
   multiplexer `channel` of stream 0); `[dma.<request>] request` (the
   DMAMUX request number) as the second form of a DMA entry; `[power]
   supplies`. Lint checks each against the table itself (`check_table`):
   one DMA form per table (fixed `options` without a pool, `request` with
   one), no overlapping memory, `[shared]` and `[flash]` inside a region,
   bits inside 32, known supply names.
2. **One family file** (`[mcu] extends = "family/stm32h7"`,
   `mcu/family/stm32h7.toml`): the H743 and H757 share pins, DMA requests,
   the pool, memory, peripheral bases and reset flags (compared in the
   metadata of both chips: equal); each chip file adds its cores, its
   `[shared]` region, its supplies and its embassy chip. Tables merge key
   by key, arrays replace; one level only. `oxi_board::mcu::load` reads
   it (boardlint uses it; `crates/firmware/build.rs` still reads the F405
   table with `parse`, which BC7c changes when it reads H7 tables).
3. **The board file** gains, all optional: `[board] supply`, required when
   the MCU offers more than one (a wrong value can hang the boot);
   `[[power]]` (`name`, `pin`, `active_low`, `settle_ms`; switched in file
   order, so the order is data); `[bus.spiN] idle_cs` (pins held high
   before the bus is used; an I2C bus refuses them); `[storage.<use>]`
   (`kind = "fram"`, `bus`, `cs`, optional `size`: absent means the driver
   reads the chip's identification); `[heater]` (`pin` + `active_low`, or
   `coprocessor = true` for a heater the IO co-processor drives, as on
   both Cubes; `target_c`). A storage chip must not share a bus with an
   IMU (the log-flash rule). Every new pin counts in the pin-conflict
   check.
4. **Open question 8, decided in the schema:** `[sensor.<x>] alternatives
   = ["icm45686"]`: the chips that may sit at the same chip select, tried
   after `type` by their own identity check at boot (the WHO_AM_I register
   and value are the driver's, not the board's). A known driver must fit
   the family and bus like `type`; an id with no driver yet is a warning
   (the firmware then reports "not a chip I drive" and leaves the sensor
   unused), so the Orange+ file can say it now. Different selects (the
   Orange+'s third IMU at PC2 or PG1) are not alternatives: they are two
   sensors or idle selects.
5. **A chip on an interface its driver does not read yet:** the driver
   manifest gains `other_buses` (`ms5611`: `["spi"]`, read by boardlint,
   ignored by the generator). A board may then wire the chip there: a
   warning, not an error; the image carries the sensor on its SPI bus.
6. **DMA with a multiplexer:** a request with a number may take any pool
   stream, in pool order; the solver's label is `dmaD.sS.rR` and the image's
   DMA triple carries the request number where the F4 carries the channel
   (the firmware is built for one family, so the byte's meaning is fixed by
   the build). On a pool table the solver also reserves every UART's
   receive stream (`<uart>_rx`), since nothing is fixed in platform code
   there; on fixed-slot tables the F4 map stays in `uart.rs` until BC7c can
   move it without changing the F405's picks.
7. **Board image: a separate S1 block**, not more records in the base
   payload: `OXS1`, `u16` version 1, `u16` length, records, CRC-32, placed
   right after the base image's CRC. `BoardImage::decode` reads only the
   length its header gives, so it, and the F405 firmware, are unchanged
   (the F405 `.bin` is byte-identical before and after this package); a
   board without S1 data has no block, so the three F405 images are
   byte-identical (a test compares them with the copies in
   `crates/board/tests/golden/`). `BoardSetup::decode` (no_std, fixed
   capacity) reads the block: supply, power switches, idle selects per
   bus, sensor alternatives, storage, heater, UART receive streams. The
   cost: a firmware from before S1 ignores the block instead of refusing
   it; it is refused anyway by the board's MCU name, and firmware and image
   are flashed together.
8. **Facts and their status.** H7 values were extracted by a script from
   `stm32-metapac` 21.0.0's metadata files (H743ZI, H743VI, H757ZI-CM7;
   RCC register files for the bit numbers), F405 S1 values from its F405RG
   metadata, and agree with the constants in today's F4 code (a test
   checks the GPIO, TIM8 and IWDG bases and the reset bits). ST's reference
   manuals and datasheets were not opened: every new entry is `verified =
   false`. The H743's package is not known (the `embassy_chip` is the ZI;
   ZI and VI agree on every listed entry the Cube Orange uses). Board
   facts are from ArduPilot's hwdef (reading log) and agree with the bench
   read above.
9. **Outputs:** the six AUX outputs are `protocol = "pwm"` on both Cubes
   (no DMA: DShot on the H7 is a later package); the stream pool then
   holds the six SPI and five UART receive streams (11 of 16).

## BC7c notes (build plumbing, 2026-11-24)

What the package built, and where it differs from the text above.

1. **Features.** `crates/firmware` has `mcu-stm32f405` (in `default`) and
   `mcu-stm32h743`; each enables one `embassy-stm32/<chip>` and one
   `platform-embassy/<family>` (`stm32f4`, `stm32h7`). `platform-embassy`
   names no chip and stops with `compile_error!` on no family or two. The
   H7 feature is the H743's, not the H757's (the Note of 2026-11-21): a
   feature exists only for a table the firmware is built for; the H757's
   comes with P8, which needs `init_primary` (DL60).
2. **`build.rs` checks.** `FIRMWARE_MCU` is gone: the firmware's build
   script takes the one `mcu-*` feature enabled (it lists them from its own
   `Cargo.toml`), loads `mcu/<name>.toml` with `mcu::load` (so `extends`
   works), and stops when the feature's chip is not the table's
   `embassy_chip`, its family not the table's `family`, the image's core
   not built for `TARGET`, or `OXI_BOARD` names another MCU (the message
   says which feature to pass). A table without `[param_store]` (both H7
   tables) gets two empty `PARAM_SLOTS`, which the firmware reads as "no
   store"; the compile-time size check in `params.rs` accepts that (DL64).
3. **`#[path]` skeleton.** `src/h7/{adc,i2c,param_flash,spi,uart}.rs`,
   chosen by `#[cfg_attr(feature = "stm32h7", path = "h7/<module>.rs")]`:
   the F4 modules' public surface with stub bodies that touch no register,
   use no `unsafe` and hold no `static`: every bus and USART returns its
   "bad instance" error, ADC reads fail, there is no parameter store (a
   save request returns `NoStore`). `clock` and `memory` are not created:
   they have no F4 counterpart yet and nothing to say before BC7d (DL62).
4. **Family constants.** `platform-embassy` has its own `build.rs`: it
   loads every `mcu/*.toml` of the enabled family, requires them to agree,
   and writes `family.rs` with `GPIO_BASE`, `GPIO_STRIDE`, `IWDG_BASE`,
   used by `gpio`, `dshot`, `bdshot` and `watchdog` in place of their
   literals (same values on the F405). The RCC enable bits, timer, DMA and
   USB addresses and the F4 UART DMA map stay in code: moving them to the
   table changes the F405's instructions, so they move with BC7d, whose H7
   code needs them anyway (DL61). In the shared modules the F4-only RCC
   enables (`gpio`, `pwm`, `onewire`) are family-gated, with empty H7
   stubs marked BC7d.
5. **`main.rs`.** Only what the H7 type-check forced, family-gated by
   `cfg(oxi_family = "...")`, which `build.rs` sets from the table's
   `family` (never a board or chip name): the RCC imports and `clocks()`
   (an H7 stub returning embassy's defaults), the TIM6 clock enable
   (`APB1LENR` on the H7) and the F4 flash accelerator. `params.rs`: the
   size assertion above (DL63).
6. **Gate `h7`** (`tools/ci/gates.sh`, after `hotpath`): for
   `cube-orange` (or `H7_BOARDS`) it reads the board's `mcu` and runs
   `OXI_BOARD=../../boards/<board>.toml cargo check --release
   --no-default-features --features tier0,mcu-<mcu> --target-dir
   target/<mcu>`. A check, not a build: the link layout is still
   `link/memory.x` (the F405's) for every MCU, and the H7's `memory.x`
   from the table is BC7d's, so an H7 link before then means nothing. Like
   `size` and `hotpath` it fails inside `.claude/worktrees/*` (DL65).
7. **The F405 keeps its code, not its bytes.** The four F405 `.bin`
   (default, `geprc-f405-hd`, `crazyflie-2-1`, `example-f405`) differ from
   the ones built from `main` (same path, same size, 328080 B in the
   worktree copy), and every function has the same name and size: the
   new features and the new build script change the crates' metadata
   hashes and the link order moves (Decision 1, amendment). The owner
   replaced the byte-identity condition (Decision 2, amended; DL66); the
   numbers are in Decision 2.

## BC7d notes (H7 platform on the host, 2026-11-24)

Target: the STM32H743 of the Cube Orange (one M7, LDO supply). What was
built, and what the row leaves to later packages.

1. **Table first.** Schema S1 grows three optional parts (`crates/board`
   `mcu.rs`, linted by `check_table`): `[clock]` (`sys_hz`, `ahb_div`,
   `apb_div`, `pll_q_hz`, `voltage_scale`), `[link]` (the `[[memory]]`
   regions of the flash image, the data and the stack) and a `clock` per
   `[periph.*]` (its kernel clock by name). `mcu/family/stm32h7.toml` gets
   them, and the USART/UART 1-8, SPI 1-6, I2C 1-4 and TIM 2, 3, 5, 7, 8,
   12 entries (bases, RCC enable bits, kernel clocks after reset),
   extracted by a script from `stm32-metapac` 21.0.0 like BC7b. The F405
   table gets none of them: its code keeps its own numbers (DL73).
2. **Clock and power** (open question 4 as recommended: 400 MHz at VOS1).
   `platform_embassy::clock::config` builds embassy's `Config`: PLL1 from
   a 2 MHz reference (the board image's crystal divided by half its MHz,
   or the 64 MHz HSI), VCO 800 MHz, P /2 = 400, Q /8 = 100; AHB /2, every
   APB /2, timers 200 MHz; `VoltageScale::Scale1`. The numbers are the
   table's; `const` asserts refuse a table the PLL cannot make. Supply:
   embassy-stm32 sets the LDO on RM0433 parts, which is the Cube's
   `supply = "ldo"` (DL72).
3. **Family constants** (`platform-embassy/build.rs`): besides BC7c's,
   the reset register and flag masks (both families; the F4 values are
   the ones `watchdog.rs` had), and for a table with `[clock]` the clock
   tree, the GPIO enable bit, DMA1/2 and DMAMUX1, and per kind an array of
   instances (base, enable register and bit, kernel clock) by number.
   All tables of the family must produce the same text.
4. **Shared modules through the table.** `gpio` (port clocks), `pwm`
   (timer bases, clocks and enables; TIM5-7 stay the platform's), `onewire`
   (TIM7 enable and its reload, rounded: 0.02 % fast), `watchdog` (reset
   cause from `[reset]`; the IWDG1 block is the F4's layout) and `dshot`
   (`SYSCLK_HZ`). On the F4 the same constants keep the same values.
5. **Drivers** (`h7/`), against the HAL traits (ADR-0010) and raw
   registers, no embassy driver type: USART v4 (polled transmit, circular
   DMA receive through the DMAMUX on the stream and request number the
   board image's S1 block gives the UART, `BoardSetup::uart_rx_dma`), SPI
   v4 (polled, mode 3, 8-bit `TXDR`/`RXDR` access, endless transfer
   started once), I2C v2 (polled, `TIMINGR` from the kernel clock,
   `AUTOEND`, `PE` reset on a stuck bus, the control-interrupt hold of
   the F4). `h7/dma.rs` programs a stream and its multiplexer channel.
   Every register offset and bit was checked against metapac's register
   files (read log); the write sequences are not yet run on a board.
6. **Memory and core.** The firmware's `build.rs` writes `memory.x` from
   `[link]` when the table has one: FLASH = `BANK_1` after the board's
   `app_offset` (0x08020000, 896 KB), RAM = `AXISRAM` (512 KB; the DMA
   buffers too, D-cache off), the stack at the top of `DTCM` with
   `_stack_end` at its bottom (cortex-m-rt's check). AXI SRAM is marked
   `dma = [1, 2]` (the RM0433 bus matrix; not in the metadata, DL74).
   `platform_embassy::memory::init` turns the I-cache on and unlocks the
   DWT; VTOR is written by `main` as for any board with an offset. The
   `.dma` region in SRAM1-3, the D-cache and the MPU stay BC7f's.
7. **New state.** `h7/i2c.rs` keeps the F4's two atomics under its own
   path (`platform_embassy::h7::i2c::LOOP_BUSES`, `LOOP_IRQ`), listed in
   the same `tasks.toml` row; totals 214 statics, 47 single-core until
   reworked. New `unsafe` (register access, each with a SAFETY note) is in
   the inventory, accepted with this reason (DL75).
8. **Gate `h7` builds.** `cargo build --release` for the Cube Orange,
   then flash and static RAM against the generated `memory.x` (DL76).
   Measured: flash 327384 / 917504 B, RAM 96972 / 524288 B (AXI SRAM;
   the stack is in DTCM).
9. **The F405** (DL66's measure): its release ELF from this branch is
   byte-identical to `main`'s (747 functions, flash 328080 B, RAM
   99580 B), since no crate's features or dependencies changed and the
   moved constants keep their values.
10. **Left to later packages** (DL77). BC7e: where the board image lives
    on the Cube (`board::IMAGE_ADDR` is still the F4's sector 11, which on
    the H743 lies inside the firmware region, so an H7 build finds no
    image), the ROM DFU address (`dfu.rs`), USB (the firmware's OTG code
    compiles for the H7 but its clock is not set), the packer and the
    bootloader hand-over. Later: DShot and the bidirectional capture on
    the H7 (`dshot`, `bdshot` keep F4 DMA addresses; the Cube's outputs
    are PWM), the ADC (still a stub), the parameter store (FRAM). The
    H757: its direct SMPS (embassy's `supply_config`), `init_primary` and
    the M4 park stub are not written; `mcu/stm32h757.toml` has the
    family's `[clock]` and `[link]` through `extends`, but no firmware
    feature (DL60), so nothing builds it until P8.

## BC7e notes (stage 1 on the Cube Orange, 2026-11-26)

Built by a worker session (decision-log rows DL210 to DL215); ADR-0042
part 9.2 stage 1. Nothing has been written to the Cube. The steps below
are the coordinator's, with the owner's word for each step marked
**WRITES**.

What the firmware does on the Cube, and where:

- **Clocks**: `platform_embassy::clock` from the MCU table's `[clock]`
  (400 MHz from the 24 MHz crystal, LDO supply, BC7d) and, new, the USB
  kernel clock: HSI48 synced by the clock recovery system to USB
  start-of-frame (DL213). Before this the H7's USB kernel clock was off at
  reset, so USB could never enumerate.
- **Watchdog and reset cause**: the shared IWDG module (50 ms) and the
  reset decode on `RCC_RSR` (BC7d, unchanged); the cause is in the
  rotating status text.
- **LED**: the board file's `led = "PE12"`, active low (the schema's
  default), the shared patterns (`led.rs`).
- **USB CDC, MAVLink 2**: heartbeat and the rotating STATUSTEXT, VID:PID
  `1209:0001`, as on the F405. The firmware line reads `firmware crc ok;
  slot A, interim`; the parameter line `params: defaults (nothing
  stored)` (stage 1 keeps the table in RAM).
- **Control loop without sensors**: the sensor rails (PE3, PA8) are not
  switched yet (BC7f), so the IMU probe on SPI4 reads nothing; the boot
  code and the IMU detail go into the status text and the core refuses
  arming for the missing IMU, with its pre-arm reason in the text.
- **Reboot into the shipped bootloader**: `PREFLIGHT_REBOOT_SHUTDOWN`
  param1 3 writes the board file's `stay_value` (`0xB0070001`) into RTC
  backup register 0 and resets (`platform_embassy::boot_request`, OB3).
  Param1 97 (the ROM loader) is refused here (DL214).
- **Upload file**: `fwstamp apj` (DL212), command in the book's
  [Running on a board](../book/src/getting-started/board.md).

**Never written by anything of this package** (DL214): the shipped
bootloader's sector 0 and the option bytes. Enforced by: no option-byte
register in the firmware or the platform layer (`grep -i
'optcr\|optsr\|optkey\|boot_add'` finds nothing); the H743's MCU table has
no `[param_store]`, so the H7 store's erase and write do nothing; the
ROM-loader command refused under `[boot.interim]`; the `.apj` has no
address (the shipped bootloader writes it at `0x08020000` and erases from
sector 1); `fwstamp apj` refuses a firmware whose reset vector is outside
slot A. The FRAM on SPI2 (where ArduPilot keeps its parameters) is not
touched: there is no FRAM driver.

Built (worktree, temporary `[workspace]` table, not committed): H7 for
`boards/cube-orange.toml`, text 290636, data 27296, bss 67756; the `.bin`
317936 bytes; `.apj` image 655808 bytes (firmware, `0xFF` to `0xA0000`,
the 431-byte board image), decoded with Python's `zlib` and `json`: board
id 140, `APJFWv1`, `image_maxsize` 1966080, initial SP `0x20020000`,
reset `0x08020299`. F405 release binary byte-identical before and after
this package (text 291360, data 27296, bss 72412).

Deviations from the row, with their reasons:

1. **Board id 140, not 1063** (DL210): 1063 is the Cube Orange+; this
   ADR's survey carried the Orange+ facts from before DL42 found the bench
   board to be an Orange. ADR-0042's mentions of 1063 mean this board.
2. **The board image is at sector 6 in the same upload**, not appended
   after the firmware (ADR-0042 part 10).
3. **Stay value kept at ArduPilot's `0xB0070001`** (DL211); PX4's
   bootloader would want `0xB007B007` in the same register. The bench
   check B3 decides; a change is the board file's one line.
4. **No H7 `hotpath` baseline** (DL215): the gate does not build the H7.
5. **The PX4 uploader's own reboot is MAVLink 1** (its fixed frame): our
   parser reads MAVLink 2 only, so the uploader does not reboot our
   firmware by itself; the bootloader is reached by our MAVLink 2 command
   (param1 3) or by the 5 s window at a replug (both below).

### Bench list (coordinator)

Tools: the PX4 uploader from the reference tree, run as a program (not
copied): `python Desktop/referans/PX4-Autopilot/Tools/px4_uploader.py
--port COMn FILE` (it needs `pyserial`); OxiDeck through MCP for MAVLink.
The PX4 bootloader logic waits 5 s at each start while USB is present
(`BOOTLOADER_DELAY 5000`); the logged ArduPilot read says the same
default. Every step keeps USB plugged in; no battery, no RC, nothing on
the outputs.

Read-only first:

- B1. Plug the Cube in with ArduPilot as it is. Note: USB ids
  `2DAE:1016`, the ArduPilot version and its `board_version`
  (`0x8c0000` expected) from `AUTOPILOT_VERSION`. Save its parameter file
  on the PC (Mission Planner or MAVProxy: a read of the board). Keep the
  firmware version for B9.
- B2. Unplug; run `python tools/blprobe/blprobe.py COMn`, then plug the
  Cube in. The script sends only `GET_SYNC` and `GET_DEVICE`
  (`GET_CHIP`, `GET_CHIP_DES` on revision 5+): no erase, program or
  `BOOT`. **Do not use the uploader for this**: it erases at once. The
  bootloader may enumerate on another COM number than the firmware
  (`python -m serial.tools.list_ports` during the 5 s window). Note: the
  bootloader's USB ids and product string, revision, board id (**140**
  expected), flash for the application (1966080 expected), the chip
  line. Afterwards the bootloader stays in its command loop: unplug and
  replug, ArduPilot starts after 5 s. Stop here if the board id is not
  140 or the bootloader is a "check firmware" or signed build (it would
  refuse our image; ADR-0042 C2).
- B3. Which bootloader: its USB product string and revision from B2.
  ArduPilot's keeps `0xB0070001`; PX4's wants `0xB007B007`. If it is
  PX4's, change `stay_value` in `boards/cube-orange.toml`, rebuild, and
  note it in DL211.

Load (each **WRITES** step needs the owner's word):

- B4. Build: the H7 firmware, the board image and the `.apj`, as in the
  book. Check the `fwstamp apj` line says board id 140.
- B5. **WRITES (flash sectors 1 to 15, not sector 0):** unplug the Cube,
  start `px4_uploader.py --port COMn target/flash/oxipilot-cube-orange.apj`,
  plug the Cube in: the uploader catches the bootloader in its 5 s window,
  erases, programs, checks the CRC and sends `BOOT`. ArduPilot is gone
  from flash; its parameters stay in the FRAM.
- B6. After the boot, look for: USB re-enumerates as `1209:0001` (CDC);
  the LED blinks the firmware's pattern (not the bootloader's);
  in OxiDeck a heartbeat at 1 Hz; status texts: `firmware crc ok; slot A,
  interim`, the boot code and reset cause (`power on` after the replug),
  `params: defaults (nothing stored)`, the IMU line (no sample: the
  sensor rail is off), the loop's timing line (the control loop runs);
  an arming refusal reason in the pre-arm text. Do not send an arm
  command (memory: ask first; it is refused anyway).
- B7. **WRITES (RTC backup register 0 only, not flash):** in OxiDeck,
  `COMMAND_LONG` 246 param1 3. Look for: ACK accepted, the board leaves
  USB and comes back with the bootloader's ids from B2 and **stays**
  (more than 5 s): the hold handshake works. If it boots our firmware
  again after 5 s, the hold value is the other bootloader's (B3). Then
  `px4_uploader.py` can load again without a replug (B5 without the
  plug step), or a replug boots our firmware after 5 s.
- B8. Param1 97 refused (`UNSUPPORTED`), param1 1 reboots into our
  firmware (after the 5 s window), param1 99 (watchdog test): the board
  comes back with reset cause watchdog. All read from the status text.

Putting the previous autopilot back (if B6 shows nothing, or at the end):

- B9. **WRITES (flash sectors 1 to 15):** the ArduPilot `.apj` for
  `CubeOrange` (board id 140) of the version from B1, from ArduPilot's
  firmware server (a download: owner's word), by the same B5 sequence
  (unplug, start the uploader, plug in). Mission Planner's "Load custom
  firmware" works the same way. ArduPilot then finds its parameters in
  the FRAM; if not, load the file saved in B1.
- If our image hangs before USB (no `1209:0001`, LED dark or steady):
  nothing is lost, the bootloader runs before our code at every start;
  B9's replug path needs nothing from our firmware. The image cannot
  stop the bootloader's 5 s window: it starts only after it.

Not done or not verified: anything on the board; the H7 USB clock and
the backup-domain write (RM0433 not read); whether embassy's start
resets the backup domain on the H7 (it would only matter for OxiBoot's
trial mark, not in stage 1); the SPI4 probe's behaviour with the sensor
rail off (a hang there, before the watchdog starts, would leave USB down:
recovery by B9); the ArduPilot bootloader's exact 5 s window and its
product string (from the 2026-11-21 read only).

## BC7f notes (sensors on the Cube Orange, 2026-11-26)

Built by a worker session (decision-log rows DL220 to DL228). Nothing has
been written to the Cube; the bench steps below are the coordinator's.

**The board is an Orange, so the row's chip is not there** (DL220). The
row names an ICM-42688-P on SPI4: that is the Orange+'s population (this
ADR's survey). The bench board reported ICM-20602 and ICM-20948 on SPI4,
ICM-20649 on SPI1 and two MS5611 (SPI4, SPI1) under its previous
autopilot (2026-11-21), and `boards/cube-orange.toml` already lists those.
All five have drivers in `crates/drivers` (the three IMUs since
2026-11-21, tier 1, host tests only; the MS5611 over I2C, now also over
SPI). Nothing new needed a datasheet register map except the MS5611's SPI
framing.

What the firmware does on the H7, before the watchdog and the control
timer (`crates/firmware/src/sensors_h7.rs`; book
[Firmware boot](../book/src/subsystems/firmware-boot.md)):

1. **Rails and idle selects from the image** (DL221):
   `oxi_board::bringup::plan` gives `PA8` low, `PE3` high, then every
   chip select of the board high (`PC14`, `PD7`, `PC13`, `PE4`, `PC2`,
   the idle `PC1`, `PC15`, the FRAM's `PD10`), then `PE3`'s 20 ms. The
   selects go high only after the last rail (never into an unpowered
   chip) and before any transfer (never two chips selected on one bus).
2. **Bounded probes** (DL223): every flag wait of the H7's SPI (TXP, RXP,
   TXC) and the I2C reset wait are bounded (`bringup::spin_until`, 20000
   polls): a bus that never clocks returns `SpiTimeout` and the chip
   select is released. A chip that does not answer costs its driver's
   reset delays (200 ms for the MPU-style chips) and the next is tried.
   The SPI divider on the H7 is now kernel / 16 (100 MHz -> 6.25 MHz;
   kernel / 8 was 12.5 MHz, over the ICM-20948's and ICM-20649's 7 MHz
   and the ICM-20602's 10 MHz).
3. **IMU** (DL222): the image's IMUs in key order (`imu0` ICM-20602 on
   SPI4, `imu1` ICM-20948 on SPI4, `imu2` ICM-20649 on SPI1); the first
   whose `init` passes (reset, WHO_AM_I, ranges read back) is read in the
   control loop with its own `rotation` from the board file.
4. **Barometer** (DL222, DL225): the image's barometers off the IMU's bus
   first: with the ICM-20602 on SPI4 that is `baro1`, the MS5611 on SPI1
   (`PD7`). One on the IMU's SPI bus would be read with interrupts off
   around each transaction (`BaroSpi`). The MS5611's SPI module is
   `baro::ms5611_spi`, the I2C driver's logic on an SPI device.
5. **Compass** on I2C2 (the GPS1 connector), `[sensor.mag0]` added
   (`ist8310`, 0x0E first; the probe then tries every compass driver of
   the tier-1 build) and **GNSS** on UART4 (GPS1, `default = "ubx"`) go
   through the existing `mag` and `gnss` tasks on the H7's I2C v2 and
   USART v4 with DMAMUX reception (BC7d). Nothing H7-specific was added
   there (DL227).
6. **Status texts**: as on the F405, the barometer line carries the IMU
   temperature and, when an IMU failed, `imu id want 0x12 got 0x00`; the
   loop line carries `imu err`. Two H7 lines join the rotation (after the
   board's other extra lines, so the numbered slots of the F405 are
   unchanged): `imu icm20602 spi4 rot 0 n 123456 probe ok` (chip, bus,
   rotation code, samples read, one entry per IMU tried: `ok`, the
   WHO_AM_I byte read when wrong, `?` for a bus or read-back fault) or
   `imu: none answered, probe 00 00 ff`; and `baro ms5611 spi1 err 0`.

Built (worktree, temporary `[workspace]` table, not committed): H7 for
`boards/cube-orange.toml`: text 298684, data 27296, bss 67764 (BC7e:
290636 / 27296 / 67756; the tier-1 drivers, about 8 KB). **F405 release
`.bin` byte-identical** to `main` (8e82e77), both built at the same path:
text 291360, data 27296, bss 72412 (DL226).

Deviations from the row, with their reasons:

1. **ICM-20602 (and two fall-backs), not an ICM-42688-P** (DL220): the
   bench board's population.
2. **The H7 build is tier 1** (DL224): the Cube's IMUs are tier-1
   drivers; `mcu-stm32h743` enables the firmware's `tier1`, which now
   forwards to `oxi-drivers/tier1`. The F405's default stays tier 0. The
   documented `--features tier0,mcu-stm32h743` builds them too.
3. **The MS5611 on SPI keeps its id** (DL225): an `spi_module` on the
   `ms5611` manifest entry, compiled from `spi_tier = 1`, not a new
   `ms5611-spi` id: a new id grows every image's `MANIFEST_IDS`, which
   moved the F405's `.rodata` by 120 bytes (measured).
4. **No H7 `hotpath` baseline yet** (DL228): the gate still builds only
   the default (F405) board, and the H7 step now reads an IMU and counts
   its samples. The F405's step is unchanged (its binary is).
5. **Not done** (DL228): the `.dtcm` placement of the control state, the
   D-cache with the `.dma` MPU region and the I-cache vs ITCM measurement
   (Decision 6 named them for BC7f); the ICM-20948's AK09916 (behind its
   I2C master); the IMU heater (the IO co-processor's); the FRAM; the
   IMU data-ready pin (`PD15`, the loop reads on its timer as on the
   F405); the second and third IMU as redundant inputs (one IMU is read);
   GPS2 on UART8 (`SERn_FUNC` covers 1..6 only, survey).

### Bench list BC7f (coordinator)

Prerequisite: BC7e's B4 to B6 (our firmware runs on the Cube, heartbeat
and status texts in OxiDeck). Load the BC7f build the same way (B5,
**WRITES** flash sectors 1 to 15, the owner's word). USB only; no
battery, no RC, nothing on the outputs; no arm command.

- S1. **IMU line**: `imu icm20602 spi4 rot 0 n ... probe ok`, `n`
  growing by about the loop rate per second (1000 at 1 kHz). `probe 00
  ok` or `probe 00 00 ok` means the first IMUs did not answer and a later
  one is read: note the bytes. The timing line `imu err 0` stays 0.
- S2. **Barometer line**: `baro <Pa> Pa <t> C imu <t> C err 0`, pressure
  near the local QNH-free value (about 101325 minus 12 Pa per metre of
  altitude), the IMU temperature a few degrees over the room (no heater
  runs). The H7 line: `baro ms5611 spi1 err 0`. A growing `err` with
  `baro: starting` means the PROM CRC does not check out (wrong select,
  no chip): note it.
- S3. **Rotation by hand** (the board level on the table first): in
  OxiDeck's ATTITUDE (or the horizon), roll and pitch near 0. Then, one
  at a time, each slowly and back:
  - tilt right (right side down): roll goes **positive**, `rollspeed`
    positive while moving;
  - nose up: pitch goes **positive**, `pitchspeed` positive while moving;
  - turn clockwise seen from above: `yawspeed` **positive** while
    turning, yaw grows.
  Upside down at rest (roll near 180 when level) means the chip's z is
  flipped; an axis swap (tilt right shows up as pitch) or a wrong sign
  means another mounting code. The codes are `cw0`, `cw90`, `cw180`,
  `cw270` and their `_flip` forms (`oxi_board::image::mount_rotation`,
  Betaflight's meaning): choose the one that maps the observed motion to
  the expected axis, write it as `rotation = "..."` under the IMU that
  the IMU line names in `boards/cube-orange.toml`, rebuild the board image
  and the `.apj` (book, Running on a board), load again (B5), repeat S3.
  ArduPilot's names for the same chips (board file header) are in its own
  axis convention and are not codes here. Record the code that passes and
  which IMU it belongs to; each IMU has its own.
- S4. **Compass** (only with a GNSS module on GPS1): `mag <chip> i2c2
  0x.. rot 0 ... mG err 0`, a field of a few hundred mG. Without a module
  `mag i2c2: no compass answers, probe N` is expected. A module whose
  compass is not found: note its make (its chip may be the ICM-20948's
  AK09916 behind a bypass, which the probe may not reach).
- S5. **GNSS** (only with the module): the `gps uart4` line goes from
  `starting` to a baud rate and satellites; `GPS_RAW_INT` in OxiDeck.
  Indoors a fix is not expected; the line moving past `starting` is.

If a sensor does not answer:

- `imu: none answered, probe 00 00 00` or `ff ff ff`: no chip drives
  MISO on either bus. Most likely the sensor rail: check with a meter
  that `PE3`'s rail is up (3.3 V on the sensor board), or that the
  board's previous autopilot sees its IMUs (BC7e B9 puts it back). The
  probe itself cannot hang (bounded); if USB does not come up at all,
  recovery is BC7e's B9.
- A byte that is not `00` or `ff` (say `47`, the ICM-42688-P's, or `e9`,
  the ICM-45686's): another chip at that select. Note it: the board is
  then another population, and the board file's `type` (or
  `alternatives`) changes, not the firmware.
- `?` for an IMU: it identified but a range register did not read back,
  or a bus fault; the barometer line's `imu reg 0x.. reads 0x..` gives
  the register.
- Barometer `err` growing on SPI1: the SPI4 one (`baro0`, `PC14`) is
  the other choice: swapping the two keys' order in the board file has
  no effect (the choice is by bus), so note it for a follow-up instead.

Not verified: anything on the board; the rail switch levels and the
20 ms settle (from the board file, ArduPilot's hwdef facts); the 6.25 MHz
SPI clock against the chips (inside the datasheet limits, unmeasured);
the MS5611 over SPI (host trace only); whether the shipped bootloader
starts the IWDG (it would reset during the 200 ms IMU resets per chip;
the BC7e boot reached the loop without sensors, so not before then); the
H7's I2C and UART under a real module.

## BC7g notes (the hand-over state, first start on the Cube Orange, 2026-11-26)

Decision-log row DL229. The first start of the firmware on the Cube
Orange under its shipped bootloader did not enumerate on USB: the
watchdog reset the board in a loop. Nothing could be seen from outside
(no debugger, no UART), so the state was read with a bare-metal probe
and a bench recorder: both wrote registers to flash, and the bench read
them back through the bootloader's CRC command over a flash range.

What was measured:

1. **The core is not handed over as a reset would.** At the firmware's
   reset vector: `CONTROL.SPSEL` 1 (thread mode on the bootloader's
   process stack; the firmware's own stack region was never used, and the
   bootloader's stack lies in RAM the firmware links its data into),
   `CONTROL.FPCA` 1, `BASEPRI` 0x20, `PRIMASK` 1, and the bootloader's
   interrupts still enabled in the NVIC (`ISER0` 0x008007c0, `ISER1`
   0x000401c0, `ISER2` 0x00040000, `ISER3` 0x04000020 after a download,
   0x04000000 after a watchdog reset) with IRQ 80 pending. `VTOR` already
   pointed at the firmware and `MSP` came from its vector table.
2. **Clocks**: PLL1 is the system clock; PLL1, PLL2, PLL3, HSE and HSI48
   run; `USBSEL` is PLL3 Q. The USB core is clocked and soft-disconnected
   after a download, unclocked after a watchdog reset. Nothing else
   differs between the two paths.
3. **The sleep-mode clock enables are cleared**: `RCC_APB1LLPENR` is 0 at
   entry, so TIM5 (the time driver) and TIM6 (the control loop) count
   only while the core is awake. The executor sleeps when idle: the
   control interrupt was entered 3 times in 12 s (1 ms apart, then
   220 ms, then never), and the 50 ms watchdog reset the board before USB
   enumerated. With the enables set: 11795 entries in 12 s (1 kHz), the
   longest gap 1.0 ms.

What was decided (DL229):

1. **The first instructions put the core where a reset puts it**
   (`crates/firmware/src/handover.rs`, the `__pre_init` hook of the
   runtime, before RAM is initialised): interrupts masked, `BASEPRI` 0,
   `CONTROL` 0 (main stack, privileged, no FP context), `SP` loaded with
   the firmware's stack top, SysTick off, the SysTick and PendSV pending
   bits cleared, every NVIC line disabled and un-pended. `main` lets
   interrupts through (`handover::finish`) right after it has written
   `VTOR`; no line is enabled then, so nothing fires before a driver
   enables its own. The code is family-independent: the F405 under
   OxiBoot runs it too, and after a plain reset it changes nothing.
2. **On the H7 every `RCC_xxLPENR` is set to all ones**
   (`platform_embassy::clock::run_in_sleep`, called in `main` before
   `embassy_stm32::init`): which peripherals keep their clock while the
   core sleeps is the firmware's choice, not the bootloader's. The HAL
   then clears the bits it means to (the OTG ULPI clock when the internal
   PHY is used); nothing else in it reads or clears them.

Result with both, watchdog on: the board enumerates 0.5 s after start
(`1209:0001`) and stays up; the loop takes 55 us (last) and 73 us (most),
0 overruns; heartbeat and status texts in OxiDeck. A reboot command
(`MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN` param1 1) resets it, the bootloader
shows its port for about 4.7 s and the firmware comes back.

Correction (2026-11-26, audit finding fw F-01, fixed in d97d54b): the
two loop times above are what the board's status text said, and that
firmware turned CPU cycles into microseconds with the F405's 168 MHz
constant on a 400 MHz core, so they are 400/168 = 2.38 times too high.
Corrected: about 23 us (last) and about 31 us (most). The step and
overrun counts and the times taken on the PC (0.5 s, 4.7 s) are not
affected.

Assumptions that turned out wrong:

1. "The bootloader hands over a reset-like core": see finding 1.
2. "A sync command to the bootloader stops its start timeout": it does
   not; it started the firmware about 9 s after power-on although the
   bench sent a sync every second.
3. Suspected and ruled out: the HAL's clock setup with PLL1 already the
   system clock. It switches to HSI first and works.

Open:

- The F405 with this change has not been run on a board. OxiBoot is
  getting a matching hand-over contract of its own (DL230, ADR-0042 "OB4b
  notes"); the firmware does not rely on it.
- Not normalised by `__pre_init`: the NVIC priorities and the system
  handler priorities (a driver that enables its interrupt without
  setting a priority gets what the bootloader left), the MPU and the
  caches, and peripherals or DMA streams the bootloader left running.
  None was seen to matter on the Cube; none was read either.
- The Cube's sensors: "imu did not answer (WHO_AM_I)", the barometer at
  "starting, err 57", no compass answer. BC7f's bring-up has not been
  checked on the board yet; not part of this change.

## BC7h notes (the sensors answer on the Cube Orange, 2026-11-26)

Decision-log row DL231. With the firmware running (BC7g) no sensor
answered: "imu did not answer (WHO_AM_I)" and a barometer that never
left "starting", on SPI4 and SPI1 alike. The same board's ArduPilot
parameter backup lists all five SPI parts, so the hardware and the board
file's sensor table were not the question.

Cause: the order of the H7 SPI start-up in `h7/spi.rs`. `CFG2` was
written with `SSM` and `MASTER` while `CR1.SSI` was still 0. With
software select management the internal select then reads "selected",
the peripheral raises a mode fault and clears `MASTER`, and every byte
ends in a timeout. `SSI` is now set first and `IFCR` is cleared after
`CFG2`.

Measured on the board with that one change: "imu icm20602 spi4 rot 0
probe ok" with the sample count rising, "baro ms5611 spi1 err 0",
101.07 kPa, IMU 41.8 C, IMU error count 0, 0 overruns.

Seen in the same run, not addressed here:

- The step's maximum rose from 73 us to 611 us, of which the barometer
  step is 584 us (blocking SPI inside the step), as the board reported
  them. These three figures are 2.38 times too high (the same wrong
  cycles-per-microsecond constant as in the BC7g notes, audit finding
  fw F-01, fixed in d97d54b). Corrected: from about 31 us to about
  257 us, the barometer step about 245 us. No overrun at 1 kHz. The
  barometer step is about a quarter of the 1 ms period and still the
  largest single item in the step; it is still to be moved out of the
  step, and it has to be measured again with the fix in the firmware.
- The barometer reads 48.9 C against the IMU's 41.8 C; the heater's
  state was not looked at.
- "mag i2c2: no compass answers": no GNSS module was attached. The
  board's own compass (the AK09916 inside the ICM-20948) is what
  ArduPilot used on this unit; the firmware does not read it yet.
- The registers were not read before the change: the mode fault is
  inferred from the fix working, not from `SR`.

## BC7i notes (the board's own compass on the Cube Orange, 2026-11-27)

Decision-log rows DL311..DL313. Not tried on the board; written from the
ICM-20948 datasheet (DS-000189) and checked against PX4's behaviour
(reading log in `docs/clean-room-policy.md`).

The Cube Orange's own compass is the AK09916 inside the ICM-20948 on
SPI4 (`imu1`, chip select PE4). It is not on the SPI bus: it hangs off
the ICM-20948's internal I2C master. `mag::icm20948_ak09916` configures
the ICM-20948 over SPI to reach it (slave 4 for the one-shot transfers,
slave 0 copying `ST1`..`ST2` at about 102 Hz; book `subsystems/drivers.md`)
and reports the field in the ICM-20948 accelerometer's axes, so the
board file's `[sensor.mag1]` carries the IMU's rotation (`cw270_flip`,
still unverified).

The firmware (`src/mag_spi.rs`, H7 family only) builds it at boot,
before the control loop starts, unless the ICM-20948 is the IMU the loop
reads (then its banks are the loop's and the compass is left alone). The
compass task steps its start every 20 ms tick (the waits are counted in
ticks: nothing blocks the I/O executor) and reads it at 50 Hz. Every
transaction runs with interrupts off, as the barometer on the IMU's bus,
so the control step never cuts into one; the step itself is unchanged
(the samples reach it through `mag::SAMPLE`, as the external compass's).

| | PX4 | Oxipilot |
|---|---|---|
| Both compasses present | both run; the selector takes the highest priority (external 75, internal 50) | both run; the external one is published while it answers, the board's while it does not |
| Rotation of the board's compass | follows the board rotation (`CAL_MAGn_ROT` -1) | the image's rotation, then `BRD_ROT` / `BRD_*_OFF`; `MAG_ROT` is an external module's and does not apply |
| Rotation given | the IMU's (`-R 10`, roll 180 yaw 90, on the `icm20948 -M` line) | the IMU's (`cw270_flip`), on its own `mag1` line |
| Axes | the AK09916's raw axes as forward-right-down; the accelerometer's with y, z negated | the AK09916's turned into the accelerometer's, `(x, -y, -z)`; the platform's rotation then as for every compass |
| Identity | `WIA1` 0x48 (company) | `WIA2` 0x09 (device), as the plain-I2C `ak09916` |
| AK09916 mode | continuous mode 3, 50 Hz | continuous mode 4, 100 Hz, read at 50 Hz |
| Master pacing | gyro at 9 kHz, slaves every 32nd slot | gyro at its reset 1125 Hz, slaves every 11th slot (about 102 Hz) |
| Transfers of the start | slave 0 | slave 0 (slave 4 until the second bench run, below), each read checked in the copy |

Bench (coordinator, no GNSS module on I2C2): the compass status line
should read `mag icm20948/ak09916 spi4 rot 7 <n> mG err 0` with `<n>`
about 200..600 (the Earth's field, 0.2..0.6 G) and nearly the same in
every attitude; a failed start reads `... spi4 probe N err ...` (`id XX`:
the identity read back; `no ack`: the AK09916 did not answer on the chip's
bus; `idle`: the master never ran the transfer; `reg 31=XX`: the mode was
not kept). The rotation is checked as the IMU's: level, then turn the
board clockwise seen from above, and the heading must increase. With a
GNSS module on I2C2 the external compass's line comes back and takes
over.

First bench run (2026-11-27, no GNSS module): the only compass line was
the external one's (`mag i2c2: no compass answers`): the board compass
had never started and its state had no line of its own. The compass line
shows the board compass only while it has a state, and its module had
none when the flashed image has no `mag` sensor on SPI (the image built
from `boards/cube-orange.toml` does carry `mag1`: host test
`the_cube_orange_image_carries_its_board_compass_on_spi`). The board
compass now has its own H7 sensor line, shown in every state: the line
above, or `mag spi: not in board image (N sensors, M mag)` (the flashed
image lacks `[sensor.mag1]`: with it the Cube has 7 sensors, 2 mag), or
`mag spi: not started (no board image)`. Its field strength is its own,
whether or not its samples are published.

Second bench run (2026-11-27, a fresh image): `mag icm20948/ak09916 spi4
probe 19 err idle`: the ICM-20948 answered, its I2C master never finished
a slave 4 transfer. The start now follows the sequence PX4 runs on this
chip (DL314): `LP_CONFIG` left at its reset value (0x40) instead of 0,
the master switched on in the same `USER_CTRL` write as its reset and
100 ms given, gyro and accelerometer explicitly on (`PWR_MGMT_2` 0: the
datasheet clocks the master from the gyro's rate when the gyro is on),
and every transfer through slave 0, each read checked in its copy. A
failed start's line is now short and carries the registers read at the
failing check: `mag ak09916 spi4 p<N> <why> u<USER_CTRL> p<PWR_MGMT_1>
s<I2C_MST_STATUS>` (hex; `u30 p01` is the master on and the chip awake;
`s01` the compass not acknowledging; `s20` lost arbitration). The
datasheet's note that `I2C_MST_RST` should only be set on a hung master
is kept in mind: PX4 sets it at every start and so does this one.

Third bench run (2026-11-27): `mag ak09916 spi4 p19 idle u00 p01 s00`:
`PWR_MGMT_1` held its wake value, `USER_CTRL` read 0x00, so the master
was never on. Another chip on SPI4 cannot change this chip's register
bank (the bank is the chip's own, and every transaction is whole with
interrupts held), so the write itself did not hold: it came right after
the wake. The start now waits 20 ms after the wake, writes `USER_CTRL`,
reads `REG_BANK_SEL` and `USER_CTRL` straight back, and writes it again
(without the master reset) up to three times until the master bits hold,
as PX4 writes its configuration until it reads back (DL314). The failure
line ends with both read-backs, `b<REG_BANK_SEL> w<USER_CTRL>`; a
`USER_CTRL` that never holds reads `r03=<value>`.

Fourth bench run (2026-11-27, e4201ab): the start works: `mag
icm20948/ak09916 spi4 rot 7 637 mG err 0`, then 642 mG, indoors (the
Earth's field plus the building's; 0.2..0.6 G was the outdoor
expectation); yaw steady at -1.80 rad (-103 deg) over 15 s on the still
board. Not checked yet: the heading against a real compass and its sign
when the board turns (the rotation `cw270_flip` stays unverified until
then). The start's retries are bounded: up to three `USER_CTRL` writes
per start, one start a second after a failure. Every status text of the
board compass fits 50 bytes (the longest failure line is 49).

## P7 on the Cube Orange+ notes (2026-12-09)

Decision rows DL454 and DL453. The owner put a Cube
Orange+ (STM32H757) on the bench for the dual-core work; ADR-0031 stage
P7 (everything on the M7) runs on it.

Read from the unit before anything was written (CP1): ArduPilot 4.7.3,
bootloader revision 5, board id 1063, 1966080 bytes of application flash
from 0x08020000 over both banks, IDCODE 0x20036450 (the H743's die id;
the chip cannot be told from the H743 by it). From our firmware's status
line (CP2): BCM4 0, BCM7 1, the M4's boot addresses 0x08100000 and
0x10000000. So the M4 does not start at reset: it waits until the M7
releases it (`RCC_GCR.BOOT_C2`), which is what P8 needs, and its boot
address is the start of bank 2, inside the shipped bootloader's
application area (the park stub of BC7d is not needed while BCM4 is 0).

What differs from the H743 build: the `-cm7` chip feature (no
`embassy_stm32::init`: `init_primary` with embassy's `SharedData`, in
`.bss` until P8 puts it in SRAM4), the supply from the board image
(`direct_smps`), and the USB kernel clock. With HSI48 (the H743's
choice) the OTG FS core was set up completely and still never pulled D+
up; with PLL3 Q at 48 MHz the board enumerates in about 1 s. Found with a
bench recorder (the method of the BC7g notes, written again small on the
branch `diag/cube-plus-rec`, never merged): a dump of 40 words written to
bank 2, read out one word per boot through GET_CRC.

Open: the IMUs do not answer (CP3).

P8a, the same day (DL455, CP4): the M4 runs. Its image is the
second build named in "What P8 adds", but from its own manifest
(`crates/firmware-m4`, entry `crates/firmware/src/main_m4.rs`): the
`-cm4` chip feature cannot sit beside `-cm7` in one crate's features (the
K3 family's reason, ADR-0059 Decision 5). Code at 0x08100000, data in
SRAM4 above embassy's `SharedData` (0x38000000, `.oxi_shared` in both
link scripts); the M7 releases the M4 after `init_primary` when bank 2
holds a vector table. Two traps found: the shared section placed after
`.bss` moved cortex-m-rt's `__ebss` into SRAM4 (the start-up faulted);
`SharedData` as an uninitialised static of the M4 image let the compiler
fold the wait for the M7 into an endless loop (a linker symbol now).
Next: P8b, the `Shm` topics and the HSEM doorbell in the shared region,
the M4's data in SRAM1-3, the packer carrying both images (the bench
splices them by hand); P8c, the link and the log on the M4.

Sensors and P8b, the same night (DL457, DL458,
DL456, DL459; CP3, CP5, CP6). The unit's IMUs are
ICM-45686s (open question 8: the newer chip), now with a driver of
their own. The internal compass is an AK09918 on I2C4, read by the
`ak09916` driver. The `[shared]` region gives its first 1 KB to the
HAL (`hal_bytes`); the bus starts after it. The GNSS task runs on the
M4: its topics cross through the region, the M7 formats the region and
writes its core time there each step, and the M4 stamps its fixes with
that time. Still to do:
- the HSEM doorbell (readers poll the topics today);
- the M4's data in SRAM1-3 (it is in SRAM4 today);
- a packer that carries both images (the bench uses
  `tools/bench/dual-pack.py`, called by `cube-flash.sh`);
- P8c, the compass on the M4; the link and the log come after it
  (ADR-0031, amendment of 2026-12-09).

## Family clean-up plan (FC1..FC6, 2026-12-01)

An audit with no code change (DL364). Decision 1 put the family split
inside `platform-embassy`, behind `#[path]` modules; the firmware was to
branch only through the `mcu-*` feature. On `main` at `b22c302` the
firmware still has 48 `cfg(oxi_family = ...)` lines in `src/` (`main.rs`
21, `setup.rs` 12, `mag.rs` 12, `link.rs` 3) and three modules compiled
for the H7 only (`sensors_h7.rs`, `store_h7.rs`, `mag_spi.rs`). Most of
them are not chip differences: they are board features that arrived with
the first H7 board and were gated by its family. The core is clean (no
family cfg in `core-*`), and so is `platform-embassy`'s own split.

Two kinds, as the brief asked:

- **(a) chip family.** The code differs because the silicon differs. It
  moves into `platform-embassy` behind one function with the same name on
  both families (Decision 1's `#[path]` modules), and the firmware calls
  it without a cfg.
- **(b) board feature.** The code exists because a board has the part
  (sensor rails, an FRAM, a compass inside an IMU). It is chosen by the
  board, not the family: run from the board image's data when the code is
  small and generic, or compiled in by a cfg that `build.rs` derives from
  the board file when it brings a driver and statics. The precedent is
  `oxi_traffic` (DL321): a board whose file gives a port the traffic role
  carries the ADS-B code, every other board carries none.

### The 48 lines

| Site (file:line on `b22c302`) | What | Kind | Goes to | Stage |
|---|---|---|---|---|
| `main.rs:64`, `:69` | F4 `rcc` and `Hertz` imports for `clocks` | a | `platform_embassy::clock` (new F4 file) | FC1 |
| `main.rs:907` | H7 `clock::run_in_sleep()` | a | `clock::run_in_sleep` on both; the F4 body empty in FC1 (its `RCC_xxLPENR`, audit F-14, later) | FC1 |
| `main.rs:919` | F4 flash accelerator (`FLASH_ACR` prefetch, I- and D-cache) | a | `platform_embassy::memory::init_flash()`, F4 body this, H7 body empty | FC1 |
| `setup.rs:22`, `:52` | `clocks`: F4 hard-coded 168 MHz (`MUL336`, `/2`, `/7`, APB `/4` `/2`); H7 `platform_embassy::clock::config` | a | `clock::config(hse)` on both; F4 numbers to `mcu/stm32f405.toml [clock]` in FC2 | FC1, FC2 |
| `setup.rs:274`, `:277`, `:280`, `:282` | TIM6 clock bit and prescaler: F4 `apb1enr` and literal 83; H7 `clock::timer_1mhz(6).unwrap_or(0)` | a | `clock::timer_1mhz(6)` on both (F4: sets the bit, 83 from the table); a missing timer is a boot fault, not 0 (audit F-22) | FC1, FC2 |
| `setup.rs:299` | H7 `memory::init(&mut SCB)` (I-cache, DWT unlock) at the loop's start | a | `memory::init` on both, F4 body empty | FC1 |
| `main.rs:44`, `:149` | `mod sensors_h7`, its `setup_imu`/`setup_baro` | b | one bring-up for both, `sensors.rs` | FC4 |
| `main.rs:59`, `:77`, `:81`, `:93`, `:96` | F4 imports for the F4 bring-up (`SensorId`, `BusKind`, `BusHandle`, `Pin`, `SpiBus`) | b | go with the F4 bring-up | FC4 |
| `main.rs:137`, `:140` | `BaroDev`: F4 I2C only (`NoSpi`), H7 SPI or I2C | b | `BaroDevice<BaroSpi, I2cBus>` on both: a barometer's bus is the board's | FC4 |
| `main.rs:145`, `:147` | `BaroStart`: F4 probes the board file's alternatives (ADR-0047 DM2), H7 takes one chip | b | probe on both | FC4 |
| `main.rs:644` | `sensors_h7::count_sample()` inside the step | b | on both (the step moves on the F405: see FC4) | FC4 |
| `main.rs:932` | `sensors_h7::power_up` (rails in file order, idle chip selects, settle) | b | on both, from the image's data: no rails, no work | FC4 |
| `setup.rs:63`, `:108`, `:117`, `:157`, `:174` | F4 `setup_imu`, `BaroProbe`, `setup_baro`, `start_baro`; H7 `start_baro` | b | `sensors.rs` | FC4 |
| `link.rs:230`, `:232`, `:249` | the bring-up's three status lines | b | on both (the GEPRC gains three lines in the rotation) | FC4 |
| `main.rs:46`, `:939` | `mod store_h7`; FRAM attach, then `load_params` after the rails | b | `store.rs` under `cfg(oxi_fram)` | FC5 |
| `main.rs:901` | F4 `load_params` before the watchdog (a pending save erases a sector and stalls the CPU) | b | ordered by the store, not the family: commit a pending save early on every board, load after the rails on every board | FC5 |
| `main.rs:34` | `mod mag_spi` | b | `cfg(oxi_mag_spi)` | FC6 |
| `mag.rs:63`, `:96`, `:98`, `:100`, `:104`, `:149`, `:151`, `:181`, `:188`, `:205`, `:237`, `:251` | the board compass on SPI beside the external one: setup, task loop, health, text | b | none: `mag_spi` gives an uninhabited `Internal` without `oxi_mag_spi`, so `mag.rs` has no cfg | FC6 |

The count: 11 lines of kind (a), 37 of kind (b).

**`platform-embassy` itself has one (b) dressed as (a).** Its
`param_flash` is the chip's internal flash on the F4 and the board's FRAM
on the H7 (`h7/param_flash.rs`, DL306). The FRAM is SPI over `SpiDev`
and has nothing of the H7 in it; an F4 board with an FRAM cannot use it,
and an H7 board without one has no store at all. FC5 splits it.

### The two asymmetries

**Sensor bring-up.** The F4 has `setup::setup_imu`/`setup_baro` (one IMU
on SPI or I2C, one barometer on I2C, the board file's alternatives probed
by chip id). The H7 has `sensors_h7` (rails and idle chip selects first,
every IMU in key order until one passes `init`, barometers off the IMU's
bus first, one on the IMU's SPI bus read with interrupts held off, three
status lines). `sensors_h7` is the superset and is written from the board
image alone; its own header says the F4 kept its path only so that the
F405 binary stayed as it was. The plan keeps `sensors_h7`'s logic as the
one path, adds the F4's alternatives probe to its barometer start, and
deletes the F4 one. What stops this today is the platform: the H7
`SpiDev` has bounded flag waits and the error `SpiTimeout`, the F4
`SpiDev` waits without a bound (audit F-16) and has another error type,
and `BaroSpi`/`mag_spi` are written against `SpiTimeout`. FC3 gives the
F4 the same surface first.

**Clocks.** The F4's tree is literal in `setup::clocks` and the TIM6
prescaler is the literal 83; the H7's comes from
`platform_embassy::clock` and `mcu/family/stm32h7.toml [clock]`. FC1 moves
the F4 code into an F4 `clock.rs` beside `h7/clock.rs` (the same
functions: `config`, `timer_1mhz`, `run_in_sleep`), unchanged. FC2 then
gives `mcu/stm32f405.toml` a `[clock]` and reads it as generated
constants with the same values (Decision 2: same values compile to the
same code). Two steps, so that a size or function-set change is found in
the step that made it.

### Stages

One worker session per stage. FC1 and FC2 are independent of the rest;
FC3 comes before FC4, FC5 and FC6 (all three use the bounded SPI
surface). FC4, FC5 and FC6 each change `main.rs`: one at a time (DL354).
Every stage runs the `firmware` tier; the coordinator benches before the
merge (DL303). "F405 held" means Decision 2 as amended: `hotpath` on the
existing baseline, inside `size`, the same function set. Sizes below are
expectations for the worker to measure, not measurements.

| Stage | Files | `hotpath` | `size` | Bench |
|---|---|---|---|---|
| **FC1** chip-family functions into the platform | `platform-embassy/src/lib.rs`, new `clock.rs` and `memory.rs` (F4) beside `h7/`; `h7/memory.rs` (`init_flash`, empty); `firmware/src/setup.rs`, `main.rs` | none: boot code only, the step is not reached. F405 held; `firmware::setup::clocks` becomes `platform_embassy::clock::config` (same size), named in the PR | F405 equal within a few bytes; H7 equal | GEPRC: boots under OxiBoot, USB, 1 kHz, worst step as before. Cube: boots, USB enumerates, 1 kHz |
| **FC2** F4 clocks from the MCU table | `mcu/stm32f405.toml` (`[clock]`), `platform-embassy/build.rs`, `platform-embassy/src/clock.rs`, the MCU table's schema in `crates/board` and `tools/boardlint`; book `guides/add-board.md` (`[clock]` for the F4 too) | none. F405 held: the same constants | F405 equal | GEPRC: as FC1, and the loop period read on the link is 1000 us. Cube: build only (`h7` gate) |
| **FC3** one SPI surface on both families | `platform-embassy/src/spi.rs` (F4: bounded waits, `SpiTimeout`), the drivers that name the F4 error type | **moves the F405 step**: the IMU read on SPI is in it. `HOTPATH_WRITE=1`, the reason in the PR, the new worst step measured | F405 a few hundred bytes up | GEPRC: IMU read for a minute, worst step against FC2's, no IMU errors; a pulled chip select (or a wrong one in a test image) ends in an error, not a watchdog loop. Cube: unchanged, build only |
| **FC4** one sensor bring-up | `firmware/src/sensors_h7.rs` renamed `sensors.rs`, `setup.rs` (F4 bring-up out), `main.rs`, `link.rs`, `tasks.toml` (the statics' path) | **moves the F405 step**: `count_sample` enters it (one relaxed counter). `HOTPATH_WRITE=1` with the reason | F405 up by the bring-up's superset (about 1 to 3 KB expected: rails, multi-IMU loop, SPI barometer, three lines) less the removed F4 path; RAM a few statics | GEPRC: the IMU and barometer lines on the link, the sample count rising, the barometer found through the alternatives probe, flight-mode loop as before. Cube: all three IMUs probed, the barometer on SPI, the same lines as before |
| **FC5** the parameter store by the board (absorbed by ADR-0050, stage PS2, 2026-12-01: the medium by the board file and the MCU table, one write format on every medium) | `platform-embassy/src/h7/param_flash.rs` split: the FRAM to a family-independent `param_fram.rs`, the H7 `param_flash` left as "no internal store"; `firmware/build.rs` (`oxi_fram` from `[storage.params] kind = "fram"`), `store_h7.rs` renamed `store.rs`, `params.rs`, `main.rs`, `tasks.toml` | none | F405 equal (cfg off); H7 equal | Cube: change a parameter, Save, power off and on, the value kept. GEPRC: the same on internal flash (the erase before the watchdog), and a Save while the bootloader's watchdog runs |
| **FC6** the SPI compass by the board | `firmware/build.rs` (`oxi_mag_spi` from a `mag` sensor on an SPI bus), `mag_spi.rs` (uninhabited `Internal` without it), `mag.rs`, `main.rs` | none: the compass task is I/O | F405 equal or a few bytes (the task's wait loop); H7 equal | Cube: the board compass line, the GNSS compass taking over when plugged. GEPRC: the external compass line as before |

After FC6 the firmware's `src/` has no `oxi_family` line; `build.rs`
stops emitting the cfg, and `crates/firmware/CLAUDE.md` loses its trap
line on family-dependent lines. A gate that refuses `oxi_family` in
`crates/firmware/src` (a pattern in `forbidden`) is the coordinator's to
decide (gates are `tools/ci`).

Out of this plan, noted for a later audit: `platform-embassy`'s shared
modules carry 25 `cfg(feature = "stm32...")` lines, and `bdshot` and
`onewire` use the F4 DMA and timer map while building for the H7 (audit
F-21).

