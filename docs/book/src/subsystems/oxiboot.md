# OxiBoot, the bootloader

OxiBoot is the project's own bootloader (ADR-0042). It sits in the first
flash sectors, decides at every reset whether to start the firmware, and
when asked (or when there is nothing valid to start) takes a new firmware,
board image or OxiBoot over USB DFU and writes it only into its own region.
Package OB2 built it for the STM32F4 family (the F405, layout L1); OB3
moved the firmware into slot A and gave it the request word (below,
"The firmware's side"). Nothing of it has run on a board yet. The data side (layout, image format,
`[boot]`) is on [Boot layout and image format](../reference/boot-layout.md).

The chain is: chip ROM loader (first install, recovery) → OxiBoot →
firmware. OxiBoot never writes its own sectors, the parameters or another
region than the one a download names, never drives a pin other than its
LED, and never stays on USB forever unless something asked it to.

## Start sequence

1. If the option bytes start the independent watchdog in hardware
   (`FLASH_OPTCR.WDG_SW` 0), stretch and feed it (it would otherwise
   reset during a 2 s sector erase). Otherwise it stays stopped: once
   started it cannot be stopped short of a reset.
2. Read the request word (RTC backup register 0).
3. Read the board image region (sector 2): crystal, LED, button, VBUS
   pin, wait. Without an image, or with one for another MCU or damaged:
   the chip's defaults (no LED, no button, VBUS on the chip's own pin from
   the MCU table, the crystal measured, 5 s wait).
4. Clocks: PLL to 168 MHz, 48 MHz for USB from the crystal. A crystal
   that the image does not give is measured against the internal 16 MHz
   oscillator (TIM11 counts it while its input sees the crystal divided
   by RTCPRE); none found: the PLL runs from the internal oscillator and
   USB is out of its specified accuracy.
5. Read the button and VBUS; check the firmware in slot A (header,
   identity, SHA-256, identity preview, vectors).
6. Decide (below). Start: write the trial mark, put the core, clocks
   and peripherals back to reset (the hand-over contract, below) and
   jump. DFU: run USB. Off: idle.

## The decision

| # | First that holds | Action |
|---|---|---|
| 1 | request word `OFF` | start nothing, no USB, until a reset |
| 2 | request word `STAY` | USB DFU, no timeout |
| 3 | the board's button pressed | USB DFU, no timeout |
| 4 | no valid firmware in slot A | USB DFU, no timeout |
| 5 | started 3 times without a confirm | USB DFU, no timeout |
| 6 | request word `BOOT` | start the firmware |
| 7 | USB power and a wait above 0 | USB DFU for the wait (5 s, or `[boot] wait_ms`); start the firmware when it runs out unless a download began |
| 8 | otherwise | start the firmware |

PX4's order of checks and its VBUS rule (ADR-0042 part 2). The table is
`oxiboot::decide::decide`; its test walks all 56 combinations.

### The request word

A word in RTC backup register 0 survives a system reset (and is lost
when the backup domain loses power). Values (`oxi_board::boot_request`,
shared with the firmware):

| Word | Written by | Means |
|---|---|---|
| `0xB007B007` `STAY` | firmware (reboot to bootloader) | stay in OxiBoot, no timeout |
| `0xB0070002` `BOOT` | firmware (plain reboot), OxiBoot after a firmware download | start the firmware at once |
| `0xB0070FF0` `OFF` | firmware (shutdown) | start nothing |
| `0xB0077A00` + n | OxiBoot before each start | the trial mark: n starts without a confirm |
| `0` | firmware after a healthy start | confirmed |

Every start writes the trial mark; a firmware that never clears it lands
in OxiBoot after three resets in a row (PX4's "boot fail detect" with a
count, so one crash-reset does not stop a vehicle). The firmware clears
it once its start went through (below). Any other value reads as "nothing asked". OxiBoot reads the word before
the HAL's clock setup and writes it after; it keeps the HAL's default
low-speed clock setting, the same as the firmware's, because the HAL
resets the backup domain (and the word with it) when that setting
changes.

## USB

One DFU 1.1 interface with three alternate settings, one per region; the
host names the region, OxiBoot knows its address:

| Alt | Name | Region (L1) | Takes |
|---|---|---|---|
| 0 | `firmware` | slot A, sectors 4-8 (576 KB) | a packed firmware (`fwstamp pack`) for this chip and layout |
| 1 | `board` | sector 2 (16 KB) | a board image (`.oxb`) for this MCU |
| 2 | `oxiboot` | sector 11 (spare, 128 KB), staged only | a packed OxiBoot: load address 0x08000000, at most 32 KB; installing it is OB5 |

```text
dfu-util -d 1209:0001 -a board    -D target/boards/geprc-f405-hd.oxb
dfu-util -d 1209:0001 -a firmware -D firmware.img
```

- **Identity before the download.** The product string reads
  `OxiBoot 0.1.0 dev=413 layout=L1-570b8902 board=geprc-f405-hd`: a host
  tool refuses an image for another chip or layout before it sends it.
- **USB ids.** The project's registry pair is not assigned yet (DL105),
  so OxiBoot uses the test pair the firmware uses today, `1209:0001`,
  with release number `0xB0xx` (DL131); the interface class (DFU) tells
  them apart, and Windows keys its descriptor cache on the release.
- **Windows without a driver install:** MS OS 2.0 descriptors (compatible
  id `WINUSB`, a device interface GUID) in the BOS, so Windows binds
  WinUSB by itself. The ROM loader has none (bench check G5).
- **After a download** the device detaches (DFU `bitWillDetach`) and
  OxiBoot resets: after a firmware with `BOOT` (it starts at once), after
  a board image or OxiBoot with `STAY` (back into OxiBoot for the next
  download).

## The write path

Every transport delivers bytes into one write path
(`oxiboot::writer::Writer`), which owns the checks:

1. Bytes are gathered into a 1024-byte chunk; nothing is erased until
   the first chunk is in.
2. The first chunk is checked: header, identity preview (device id,
   layout id, minimum OxiBoot), load address against the region, size
   against the region, stack pointer and reset vector. A foreign image
   (another chip, another layout, another region's image, a raw binary,
   too large) is refused here, with DFU status `errTARGET`, and **the
   flash is untouched**.
3. Chunks are programmed in order; each sector is erased just before the
   first chunk that reaches it. The image's first word (the magic) is
   held back.
4. At the end the whole image is checked in flash with the magic still
   missing (hash, identity, preview equal to the real TLVs, vectors);
   only then is the magic written, and the image checked again as at
   boot (`errVERIFY` otherwise).

So a power cut at any step leaves either the rest of the region as it
was, or a slot without a valid image (OxiBoot then stays on USB, row 4),
or the complete new image; the host test cuts the power at every one of
the ~140 erase and program steps of a 140 KB download and checks exactly
that, then repeats the download. A board image has no held word: its
CRC-32s make a cut one read as damaged (the defaults apply).

**Why an identity preview.** The image's identity TLVs come after the
firmware, so a stream cannot be checked by them before the first erase.
The packer copies the protected TLV area into the header's padding
(MCUboot's design only says the padding exists; standard readers ignore
it, the hash covers it), and OxiBoot reads it from the first block
(DL130).

## Hand-over contract

What the firmware finds at its reset vector when OxiBoot starts it, on
the start path and after a DFU wait that ran out (ADR-0042, "OB4b
notes"). The sequence is data in `oxiboot::handover` (host-tested: its
order, the words it covers, and the values it leaves on a model of the
F4's clock rules); `src/arm.rs` runs it and does the last core steps in
one asm block. A firmware may rely on every "as at reset" row.

| State | At entry | Note |
|---|---|---|
| PRIMASK, FAULTMASK | clear | as at reset |
| BASEPRI | 0 | as at reset |
| CONTROL | 0: privileged, main stack, FPCA clear | as at reset |
| MSP | the firmware's word 0 | as at reset |
| PSP, LR, other core registers | not set | UNKNOWN at reset too |
| VTOR | the firmware's vector table (slot A) | **deliberate**: a reset leaves 0, OxiBoot's table |
| SysTick | off, current value 0, not pending | as at reset |
| PendSV | not pending | as at reset |
| NVIC | all 240 lines disabled, not pending, priority 0 | as at reset |
| SHPR1-3, SHCSR | 0 (system priorities, fault handlers off) | as at reset |
| FPU | access off (CPACR 0), FPCCR lazy stacking on, LSPACT 0 | as at reset; the runtime enables the FPU |
| MPU, caches (M4: none) | never touched | as at reset |
| Clock | HSI 16 MHz; main PLL, I2S PLL, HSE, CSS off; PLL registers at reset; prescalers 1 | as at reset |
| Flash | 0 wait states, prefetch and caches off (caches reset), controller locked, flags clear | as at reset |
| Peripherals on AHB1, AHB2, APB1, APB2 | pulsed through their reset lines, clocks gated (AHB1: only CCM RAM) | as at reset: GPIO (SWD pins included), USB OTG FS (pull-up off, so the host sees OxiBoot leave), TIM11, PWR, SYSCFG |
| EXTI | masks, edges, pendings clear | as at reset (no reset line; written directly) |
| RCC flags, interrupts | ready and CSS flags clear, interrupts off | as at reset |
| Reset flags (`RCC_CSR`) | **kept** | the firmware reads why the chip started |
| Backup domain, RTC backup register 0 | **kept**: the trial mark just written | the request word is its purpose; PWR (DBP) itself is reset |
| Independent watchdog | stopped, unless the option bytes start it in hardware: then running at /256, reload 0xFFF (about 22 to 62 s) | **deliberate**: it cannot be stopped; the firmware's `Iwdg::start` reprograms it |
| DWT cycle counter, DEMCR | left as they were (enabled on the DFU path) | a system reset does not clear them either (debug domain) |
| RAM | OxiBoot's data, bss and stack (F405: 0x20000000 to 0x200000F8, and below 0x20020000) are overwritten | no word is promised kept; see below |

RAM: OxiBoot zeroes and uses its own `.data`/`.bss` at the bottom of SRAM1
and its stack from the top of SRAM2. A firmware word meant to survive a
reset (`platform_embassy::dfu`'s `.uninit.dfu`, the ROM-loader request)
survives only because it lies between the two (0x20018578 on today's
F405 build, about 31 KB below OxiBoot's stack top); nothing checks that.

Not shown on a host: that the chip honours each write (an RCC reset line
releasing USB's pull-up, the clock switch completing). The bench check
is in ADR-0042, "OB4b notes".

## Size

| Build | Flash | Static RAM |
|---|---|---|
| OxiBoot, F405 (gate `oxiboot`) | 30160 B of the 32768 B region (29528 B before the OB4b hand-over plan) | 248 B (stack excluded) |
| the same without the board-image reader (`measure-no-reader`) | 28156 B | 248 B |
| OxiBoot, H743 (gate `oxiboot`, not run on a board) | 33132 B of the 131072 B region (sector 0) | 260 B (stack excluded) |

The reader, with the LED and button code it feeds, costs 1372 B. The
largest parts are the USB stack and the DFU state machine (embassy-usb),
the HAL's clock setup, SHA-256 and the image parser.

## Code map

| File | What |
|---|---|
| `crates/oxiboot/src/decide.rs` | the decision table, the trial mark, the wait |
| `crates/oxiboot/src/bootdata.rs` | the board-image reader and its defaults |
| `crates/oxiboot/src/check.rs` | image checks at boot and before erase |
| `crates/oxiboot/src/writer.rs` | the write path, a simulated flash with power cuts in its tests |
| `crates/oxiboot/src/clock.rs` | the crystal estimate, the PLL for USB |
| `crates/oxiboot/src/ident.rs` | the identity string |
| `crates/oxiboot/src/handover.rs` | the hand-over sequence as data: the core's steps, the F4 plan, the watchdog option |
| `crates/oxiboot/src/arm.rs` | runs a hand-over plan, the last core steps and the branch (any Cortex-M4/M7 family) |
| `crates/oxiboot/src/f4.rs` | the F4 family: watchdog, request word, crystal measurement, clocks, flash, USB DFU, jump |
| `crates/oxiboot/src/h7_flash.rs` | the H7 family's flash rules: sector names from the table, flash words, the status rule, the IWDG1 option, the write buffer |
| `crates/oxiboot/src/h7_mark.rs` | the H7's ECC-fault mark: which region a fault names, what the next start skips |
| `crates/oxiboot/src/handover/h7.rs` | the H7 hand-over plan (caches off first) |
| `crates/oxiboot/src/stm32h7.rs` | the H7 family's start: watchdog, backup registers, fault handler, decision, jump |
| `crates/oxiboot/src/stm32h7_flash.rs` | the H7 flash controller (register access only) |
| `crates/oxiboot/src/stm32h7_usb.rs` | the H7 clocks (HSI, HSI48 with the CRS) and the USB DFU device |
| `crates/oxiboot/src/stm32h7_time.rs` | milliseconds from the M7's cycle counter |
| `crates/oxiboot/src/esp.rs` | the ESP32 family's payload check and load plan |
| `crates/oxiboot/src/esp32.rs` | the ESP32 family: watchdogs, cache MMU, copy, UART, jump (ROM functions) |
| `crates/oxiboot/src/esp_flash.rs` | the ESP32's SPI flash rules: header fields, dummy cycles, drive, the QE-bit table |
| `crates/oxiboot/src/esp32_flash.rs` | the ESP32's SPI flash set-up: SPI1 commands, QE bit, read mode |
| `crates/oxiboot/build.rs` | `chip.rs` and `memory.x` (ESP32: `oxiboot-esp32.x`) from the MCU table of the `mcu-*` feature |
| `crates/board/src/fwstamp/esp.rs` | the ESP app image: reader, the packer's re-layout, OxiBoot's ROM image |
| `crates/board/src/boot_request.rs` | the request word's values |

`cd crates/oxiboot && cargo test` runs the logic on the host; `cargo
build --release --target thumbv7em-none-eabihf` builds the F405 binary.
The crate has its own `[workspace]`, so both work inside a worktree.

## The firmware's side (OB3)

- **Link address.** `oxi_board::layout::firmware_link` is the one rule:
  the firmware's `build.rs` links by it, `fwstamp pack` writes its header
  by it, and an OxiBoot test checks that an image made by both starts at
  the address it was linked for. On the F405 (L1) the vector table is at
  `0x08010200`, after the 512-byte header at slot A's start `0x08010000`;
  on the H743 under OxiBoot at `0x08020400`. A board still under the
  bootloader it shipped with (`[boot.interim]`, the Cube Orange) links at
  slot A's start with no header, where that bootloader jumps. A board
  with `board.app_offset` (the Crazyflie) is not on the layout and links
  as before. `fwstamp pack` refuses a firmware whose reset vector is not
  in slot A as linked.
- **Board image.** Read from the layout's `board_image` (L1: sector 2,
  `0x08008000`; H743: sector 6), passed to the platform layer as the link
  script's symbol `__oxi_board_image`.
- **Request word** (`platform_embassy::boot_request`):
  `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN` param1 3 writes `STAY` and resets
  (under an interim bootloader its own stay value); param1 1 writes
  `BOOT`, so a plain reboot does not wait 5 s on USB. Both refused while
  armed or during an ESC link session.
- **The ROM loader** only by an explicit second command, param1 97: it
  can overwrite OxiBoot. On a board not on a layout param1 3 still goes
  there.
- **Confirm.** Once the control loop runs and the I/O executor is started,
  the firmware clears a trial mark (`confirm`; any other word is left).
  A firmware that resets before that three times in a row stays in
  OxiBoot.
- **Boot text.** The rotating firmware line names where it runs:
  `firmware crc ok; L1 slot A` (`; slot A, interim` on the Cube, `; at
  0x08004000` on the Crazyflie).
- **First install** on a board without OxiBoot: through the ROM loader,
  OxiBoot first (ADR-0042 part 9.1, and "OB3 notes" there). A firmware
  linked for slot A does not start without OxiBoot.

## ESP32 family (OB-E1)

On the classic ESP32 (ESP-WROOM-32, Xtensa LX6, no native USB), OxiBoot
is the **second-stage bootloader**. The mask ROM loads it from flash
`0x1000`, and it replaces ESP-IDF's bootloader altogether. The ROM and
its UART download mode (GPIO0 low at reset) stay the recovery path, and
`espflash` speaks to them. The design is in ADR-0042, "ESP32 family".
DL362 records the decisions.

- **Layout LE1** (`mcu/esp32.toml`):
  - erase units from `0x1000`: OxiBoot (60 KB), then 64 KB blocks;
  - slot A at `0x10000` (3712 KB);
  - spare (OxiBoot's staging) `0x3B0000`, board image `0x3C0000`, boot
    record `0x3D0000`, parameter slots `0x3E0000` and `0x3F0000`;
  - no ESP-IDF partition table.
- **Firmware image**: the same MCUboot container as on the STM32 (header
  `0x100`, identity TLVs, SHA-256). The payload is an ESP app image.
  `fwstamp pack --mcu mcu/esp32.toml` takes what `espflash save-image`
  writes and re-lays it under the header: the flash cache maps 64 KB
  pages, so every IROM and DROM segment lands on a flash address
  congruent to its load address, with padding segments in the gaps. The
  device id is Espressif's image chip id, `0x000`. The chip has no id
  register.
- **Check** (`src/esp.rs`, host-tested): the container's rules
  (`check::container`), then a load plan:
  - RAM segments only inside the table's RAM regions, outside OxiBoot's
    own RAM, on words;
  - one run of pages per bus;
  - the entry point inside an IRAM or IROM segment.
  Every refusal of the plan is `Refusal::Vectors`, so the STM32 binary
  stays byte for byte as it was.
- **Start** (`src/esp32.rs`):
  1. Turn off the ROM's flash-boot watchdogs. Mask and clear the RTC
     interrupts. Finish the SPI flash set-up for the mode in OxiBoot's own
     header (`src/esp32_flash.rs`, rules in `src/esp_flash.rs`). The ROM
     already applied the clock, the mode and its dummy cycles, and they
     stay: they fit the XTAL clock OxiBoot runs at, and ESP-IDF's values
     (tuned after its PLL switch) read one bit late here. Then:
     - the JEDEC id, taken only if plausible;
     - the flash size for the ROM;
     - nothing else at boot: OxiBoot's own header stays DIO (the ROM
       loads OxiBoot in its header's mode before any QE bit is set).
  2. Map slot A at `0x3F400000` through the PRO CPU's cache (the ROM's
     own MMU and cache routines) and check it there.
  3. Copy the RAM segments; OxiBoot runs from IRAM
     `0x40078000..0x40080000` (the APP CPU's cache block), with DRAM
     `0x3FFF0000..0x40000000` and the ROM's stack.
  4. Map the IROM and DROM runs into both CPUs' MMU tables. Unmask
     the cache's IRAM0 region (it holds `0x400D0000`; IROM0 is
     `0x40800000..`) and DROM0 for both. Only the PRO CPU's cache is
     turned on; esp-hal turns on the APP CPU's when it starts that core.
  5. If the firmware's own ESP header asks for QIO (`espflash
     save-image -m qio`): the chip's QE bit (only that bit, only when
     clear) and the ROM's quad read mode, kept only if read-backs match.
     If it asks for 80 MHz (`-f 80mhz`, ES7), OxiBoot first does what
     ESP-IDF's bootloader does: the BBPLL at 320 MHz and the CPU on it at
     80 MHz, so the APB is 80 MHz. The ROM's SPI clock divider (2, from
     OxiBoot's 40 MHz header) then gives 40 MHz, read back. Then the SPI
     clock is set equal to the APB (80 MHz) with ESP-IDF's drive and CS
     timing, and read back. QIO comes last, read back too. At each step
     the extra dummy cycles are found by the read-back: none first, up to
     ESP-IDF's count. On the bench board none was right, and ESP-IDF's
     were too many (ES7). A mismatch at any step puts every register back
     (the CPU on the XTAL, the ROM's timing) and the 40 MHz path above
     runs. The firmware's own clock init starts from the state ESP-IDF's
     bootloader leaves. The line on UART0 says what runs, for example
     `QIO 80 MHz, CPU on the PLL at 80 MHz (extra dummy 0, spi0 clock
     0x80000000)`. On the bench, QIO 80 gives the same core step and
     1 kHz paced run as under ESP-IDF's bootloader.
  6. Set UART0's divider for the firmware's 80 MHz APB.
  7. Jump.
  A refused image is reported on UART0. OxiBoot then stays: the UART
  update path is OB-E2.
- **OxiBoot's own image**: `fwstamp esp-boot [--flash-mode dio|dout]
  [--flash-freq 40|26|20] <elf> <bin>` writes it from the ELF's load
  segments (default DIO, 40 MHz; 4 MB). `espflash
  save-image` refuses an ELF without ESP-IDF's app descriptor.

Build and pack (no port is opened; `PATH` needs
`~/.rustup/toolchains/esp/xtensa-esp-elf/bin`):

```
cd crates/oxiboot && cargo +esp esp32
cargo run -p fwstamp -- esp-boot crates/oxiboot/target/xtensa-esp32-none-elf/release/oxiboot target/esp32/oxiboot.bin
cd extras/esp32-sih && cargo +esp esp
espflash save-image --chip esp32 -m qio -f 80mhz -s 4mb extras/esp32-sih/target/xtensa-esp32-none-elf/release/esp32 target/esp32/sih-app.bin
cargo run -p fwstamp -- pack --mcu mcu/esp32.toml --min-oxiboot 0.1.0 target/esp32/sih-app.bin target/esp32/sih.img
```

The firmware's header (`-m`, `-f`) chooses its flash mode and clock;
`-m dio -f 40mhz` is the slowest, safest one. `cargo +esp esp32
--features esp32-diag` builds the ES7 diagnostic: on the PLL it prints
the clock and SPI registers and a sweep of the flash's extra dummy
cycles, then runs as the release image does. It is for a new board or
flash chip whose 80 MHz switch is refused; it is never released.

`OXIBOOT_ESP_IMAGE=../../target/esp32/sih.img cargo test
--no-default-features --features mcu-esp32 -- --ignored` runs the
board's check on that file on the host.

## H7 family (OB6)

Prepared and tested on the host, **not yet run on a board** (ADR-0042
"H7 family" has the bench steps). The target is an H743 flight
controller with a BOOT button: OxiBoot goes to `0x08000000` through the
chip's ROM USB DFU loader, no option byte is written, and the button is
the way back. The Cube Orange keeps its shipped bootloader (stage 1).

- **Build:** `cargo build --release --target thumbv7em-none-eabihf
  --no-default-features --features mcu-stm32h743` (the `oxiboot` gate
  builds it and checks it fits sector 0).
- **Clocks:** the core on the HSI (64 MHz), USB on HSI48 trimmed by the
  CRS: no crystal is measured.
- **Flash:** sectors named by bank and number from the MCU table's list
  (`h7_flash::place`), whole 32-byte words (`h7_flash::words_ok`), the status read
  by `h7_flash::outcome`: a double ECC error refuses the download. The first
  flash word of an image is held back whole and checked through
  `check::image_held`; the write path gathers 2048 B before its first
  check, because the H7's 1024-byte header puts the vectors past the
  first 1024 B.
- **ECC-fault mark:** a read of a half-written word (a cut while
  programming) is a bus fault; the fault handler marks the region in RTC
  backup register 1 and resets; the next start skips it (board image:
  the defaults; slot A: DFU with no timeout) until a download rewrites
  it.
- **Hand-over:** `handover::h7::PLAN`: caches off first, then the peripherals
  OxiBoot used reset and unclocked, the clock tree back on the HSI, the
  flash locked at its reset latency. Kept: the reset flags, PWR_CR3
  (written once per power-up), the RTC's bus clock.
- **Firmware link:** under OxiBoot the H7 firmware's vectors are at
  `0x08020400` (after the 1024-byte header); a board file with
  `[boot.interim]` (the Cube) links at `0x08020000` as before.
- **Another H7:** a new board is a `boards/*.toml`. A new chip with the
  same flash controller (RM0433, RM0468) is its MCU table and one
  `mcu-<chip>` feature line; the two-core RM0399 parts also need the
  supply taken from the table; the H7A3/B0/B3 (RM0455) need a second
  flash variant. The ADR has the table.

## Not done yet

- `OFF` (shutdown) is not written by the firmware: it has no shutdown
  command yet.
- OxiBoot's self-install from sector 11 (OB5), two slots and rollback
  (OB8), signatures (OB9). The H7 build (OB6) is prepared, not run; its
  own-update staging region and the Cube installer are not done.
- ESP32: not yet on the board (OB-E1 waits for the bench); the UART
  update path (OB-E2); the `oxiboot` gate builds the ESP32 family where
  the `esp` toolchain is installed and reports it skipped elsewhere
  (OB-E3, absorbed by ADR-0049 G4).
- Nothing has run on a board. Unverified against ST's documents (RM0090,
  AN2606, DS8626 not opened): reading the backup register without
  enabling the PWR clock, TIM11's `HSE_RTC` input, PA9 as the OTG VBUS
  pin, the HSI's accuracy.
