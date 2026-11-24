<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0042: The project's own bootloader (OxiBoot)

**Status:** Proposed (2026-11-24: design and staged plan only, no code).
Supersedes the bootloader parts of ADR-0033 (Decision 7, open question 3,
and the packer and hand-over parts of BC7e) once accepted.

## 1. Context

Three boards boot three ways today:

| Board | MCU | What runs first | Firmware at | Update path |
|---|---|---|---|---|
| GEPRC F405 | STM32F405 (1 MB) | the chip's ROM loader only (entered by the BOOT button or by `platform_embassy::dfu`'s software jump to system memory `0x1FFF0000`) | `0x08000000` | `dfu-util` to `0x08000000`, the board image to `0x080E0000` (sector 11) |
| Crazyflie 2.1 | STM32F405 | Bitcraze's bootloader, first 16 KB (sector 0) | `0x08004000` (`app_offset = 0x4000`) | Bitcraze's tools |
| Cube Orange | STM32H743 (2 MB, two banks) | the bootloader it shipped with, first 128 KB | `0x08020000` (`app_offset = 0x20000`) | `.apj` through that bootloader, which erases every application sector on each upload and checks a board id (ADR-0033 Decision 7) |

ADR-0033 planned to keep each vendor bootloader and describe it in the
board file. On 2026-11-24 the owner rejected that: a second, foreign
bootloader on a board is a way around the problem. The project has its own
bootloader, fitted to the chip and the board, and solves what comes with
it. The owner also fixed where things belong: the chip's ROM loader and
flash geometry are properties of the chip (`mcu/*.toml`); how the ROM
loader is entered on a board, LEDs, buttons and USB identity are
properties of the board (`boards/*.toml`); the firmware never branches on
a board or chip name.

Requirements that still stand:

- One first-install and update flow for every board, no per-board
  procedure for the user (DL39, roadmap E2).
- A board changes without a firmware rebuild (ADR-0008, the board image).
- The parameter store is power-safe (ADR-0034: two slots, sectors 10 and 9
  on the F405, from the MCU table's `[param_store]`).
- The firmware checks its own integrity at boot (`oxi_board::fwstamp`:
  magic `OXFWSTMP`, length, CRC-32 over the image with the CRC field
  zero, written into the `.bin` by `tools/fwstamp`).
- Platform layer: Embassy is to this project what NuttX is to PX4 (DL58);
  PX4 is the single reference (DL57). Clean room: from PX4 only behaviour
  and numbers are read.

## 2. What PX4 does, and what we take

Read from `platforms/nuttx/src/bootloader` (`common/bl.c`,
`stm/stm32_common/main.c`, `common/image_toc.c`, `common/crypto.c`), the
board files of `boards/px4/fmu-v6x` (`src/hw_config.h`,
`bootloader.px4board`, `firmware.prototype`), the application side
(`platforms/nuttx/src/px4/stm/stm32_common/board_reset/board_reset.cpp`)
and the bootloader updater (`src/lib/bl_update`). Behaviour only:

- **A board selects its bootloader by data.** Each board has a bootloader
  build configuration and a `hw_config.h` of constants: application load
  address (`0x08020000` on an H7), wait time (`BOOTLOADER_DELAY` 5000 ms),
  interfaces (USB CDC, a UART at 1.5 Mbit/s), a board type number (53 for
  FMUv6X), the LEDs, the number of sectors the erase covers, the crystal,
  an optional force-bootloader pin. One common source, per-chip flash
  functions, per-board data. **Taken:** the split (and we go one step
  further: the board's data comes from the board image, not a rebuild).
- **When it starts the application.** It tries at once when nothing asks
  it to stay: no "stay" signature in an RTC backup register, no
  force-bootloader pin, no USB VBUS (with VBUS it does not try first: it
  runs the protocol with the 5 s timeout, then boots), no UART break.
  Before the jump, with "boot fail detect", it writes the stay signature,
  so an application that resets before clearing it lands in the
  bootloader with no timeout. **Taken:** the order of the checks, the
  VBUS rule and the trial mark.
- **What it checks before the jump.** The first word of the application
  is not erased; the reset vector points inside the application area
  (`[load address, load address + fw_size)`); then it sets VTOR. On H7 it
  first scrubs uncorrectable flash ECC errors. A table-of-contents build
  with signatures (ed25519 through a crypto backend) verifies each listed
  image first and stays in the bootloader if one fails. There is no CRC
  of the whole image in the default build. **Taken:** vector checks, the
  ECC scrub on H7; we add a mandatory integrity check (we already have one).
- **How it is entered from the application.** The application writes a
  signature into RTC backup register 0 and resets: "stay in the
  bootloader" `0xb007b007`, "boot straight to a valid application"
  `0xb0070002`, a CAN variant, "firmware ok". **Taken:** a word that
  survives reset, written by the firmware, read once and cleared by the
  bootloader.
- **The upload protocol** is its own byte protocol over USB CDC or a UART
  (revision 5): `GET_SYNC`, `GET_DEVICE` (bootloader revision, board id,
  board revision, size of the flashable area), `CHIP_ERASE`, `PROG_MULTI`
  (at most 64 bytes), `GET_CRC`, `GET_SN`, `GET_CHIP` (MCU IDCODE),
  `BOOT`. The host tool compares the board id of the `.px4` file
  (`board_id`, `image_maxsize`) with `GET_DEVICE` before it erases. The
  first word of the image is held back and written last, at `BOOT`, so a
  cut upload never boots. The erase skips sectors that already read
  erased, and the erase covers only the sectors the board configuration
  allows (`BOARD_FIRST_FLASH_SECTOR_TO_ERASE` up to
  `BOARD_FLASH_SECTORS`); `APP_RESERVATION_SIZE` keeps the end of flash
  out of the application area for flash-based parameters. **Taken:** the
  identity check before any erase, the "first word last" rule (in our
  header form), an application area that never covers the parameters.
  **Not taken:** the byte protocol itself (section 7).
- **How the bootloader itself is updated.** The application writes a new
  bootloader file into the first sector: it refuses a file larger than
  the bootloader area (16 KB on F4, 32 KB on F7, 128 KB on H7) or whose
  vector table is implausible (stack pointer outside RAM, reset vector
  outside the bootloader area), does nothing when flash already holds the
  same bytes, erases, programs even if the erase reported an error, and
  verifies. Nothing protects the window between erase and verify.
  **Taken:** the checks and the "unchanged, nothing done" rule. We make
  the window safe where the chip allows (section 9).

## 3. The boot chain

| Stage | What it is | Responsible for | Never does |
|---|---|---|---|
| ROM loader | the chip's system memory (ST USB DFU with the DfuSe extensions, also USART) | first install of OxiBoot; recovery when OxiBoot is damaged | (immutable) |
| OxiBoot | our bootloader, the first erase units of flash | deciding whether to start the firmware; checking the firmware's header and integrity; receiving a new firmware or board image over USB DFU and writing it only into its own regions; later the slot swap, rollback and signature check | write its own sectors (except the installer flow, section 9); erase or write the parameter store; drive a motor output, a power switch or any pin other than its LED, its button and USB; start an image that failed a check; stay on USB forever when nothing asked it to |
| Firmware | the autopilot | confirming itself after a healthy start (two-slot stage); asking for OxiBoot (a reset request word, MAVLink `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN` param 1 = 3, a DFU runtime detach); keeping its own stamp check | write OxiBoot's sectors or the other slot; jump into the ROM loader without an explicit second command (the ROM loader can overwrite OxiBoot) |

OxiBoot's start sequence: clocks for USB; read the request word (stay,
boot once to the new image, power-off); read the button and VBUS; on H7
scrub ECC errors in the regions it will read; read the firmware header,
check it and the CRC; if nothing asks it to stay, set the trial mark and
jump (VTOR, stack pointer, reset vector from the image's table); else run
USB DFU with the wait time when it came only from VBUS, without a timeout
when asked or when no valid firmware exists. A running independent
watchdog (a hardware-watchdog option bit) is fed while it waits.

## 4. What lives where

| Fact | Home | Why |
|---|---|---|
| ROM loader address, protocol (DfuSe), the ways it can be entered on this chip (BOOT0 pin, software jump, boot-address option bytes) | MCU table `[rom_loader]` | chip property |
| Device id (DBGMCU IDCODE `DEV_ID`: F405 `0x413`, H743 `0x450`) and its register | MCU table `[mcu]` | the chip proves what it is to OxiBoot and the host |
| Sectors (origin, length), program unit (4 B at x32 on F405, 32 B flash word on H7), erase time, ECC, banks with read-while-write | MCU table `[flash]` (F405 has the sector list; H7 needs one) | geometry |
| Boot layout: OxiBoot region, slot A (and B), board image, boot record, parameter store | MCU table `[boot_layout]` (with the existing `[param_store]`) | one layout per chip, so every board on the chip shares it; the firmware's `memory.x` and OxiBoot's come from it |
| How the ROM loader is entered on this board (BOOT button, pads, a co-processor, none) | board file `[boot]` | board property, for the guide and the host tool's prompt |
| OxiBoot's LED (and its active level), force-bootloader button/pin and level, VBUS sense pin | board file `[boot]`, carried in the board image | board property; OxiBoot reads it at run time |
| Crystal frequency (F405 USB needs the HSE) | board file (already in the image) | board property; fallback below |
| USB identity: vendor and product id, strings | one project-wide value in the OxiBoot build; the board name from the image in the product string | the host tool finds every board the same way (open question 3) |
| Wait time with VBUS | OxiBoot build default; a board may override in `[boot]` | PX4 makes it per board |
| OxiBoot version, layout id it was built for | OxiBoot build, readable over DFU | the host tool refuses a firmware for another layout |
| Firmware: header version, device id, layout id, load address, length, CRC (later hash and signature), firmware version, minimum OxiBoot version | firmware header (the grown `fwstamp`) | travels with the image |
| Board image: its MCU name (exists), schema version | board image | OxiBoot refuses an image for another chip |

When the board image is absent or damaged OxiBoot still works: no LED, no
button, VBUS read from the chip's fixed OTG pin, and on the F405 the HSE
measured against the HSI (or the ROM loader for recovery).

Schema additions for a later package (OB1):

1. `mcu/*.toml`: `[mcu] dev_id`; `[rom_loader]` (`address`, `protocol`,
   `entry = ["boot0", "jump", "boot_add"]`); a sector list and
   `program_bytes`, `erase_ms_max`, `ecc`, `rww_banks` in `[flash]` for
   the H7 (by family, through `extends`); `[boot_layout]` with
   `oxiboot`, `slot_a`, `slot_b` (optional), `board_image`, `boot_record`
   as sector lists; boardlint: no overlap, every region whole sectors,
   `[param_store]` and `board_image` outside every slot, slot B at least
   slot A plus one sector when present.
2. `boards/*.toml`: `[boot]` with `rom_entry` (`"button"`, `"pads"`,
   `"coprocessor"`, `"none"`), `led` (default the board's `led`),
   `button` and `button_level`, `vbus`, `wait_ms`; into the image as a
   new optional block (ADR-0033 S1 style: F405 images stay identical
   when it is absent).
3. `app_offset` leaves the board files: the firmware's load address is
   the layout's slot A (Crazyflie and Cube lose the line).
4. `oxi_board::fwstamp` grows a header version 2 (the 16-byte stamp
   stays readable as version 1).

## 5. Flash layout per chip

**STM32F405, 1 MB** (sectors 0-3 of 16 KB, 4 of 64 KB, 5-11 of 128 KB;
the firmware is 328080 B today):

| Sector | Address | Size | Layout L1 (single slot) | Layout L2 (two slots) |
|---|---|---|---|---|
| 0-1 | `0x08000000` | 32 KB | OxiBoot | OxiBoot |
| 2 | `0x08008000` | 16 KB | board image | parameter slot 1 |
| 3 | `0x0800C000` | 16 KB | boot record | parameter slot 0 |
| 4 | `0x08010000` | 64 KB | firmware (slot A start) | boot record |
| 5-7 | `0x08020000` | 384 KB | firmware | slot A (384 KB) |
| 8 | `0x08080000` | 128 KB | firmware (slot A: 576 KB in all) | slot B |
| 9-10 | `0x080A0000` | 256 KB | parameter slots 1 and 0 (ADR-0034, unchanged) | slot B (384 KB in all) |
| 11 | `0x080E0000` | 128 KB | free (spare) | board image |

L1 leaves 576 KB for the firmware (248 KB above today's) and 128 KB
spare, and changes nothing in ADR-0034. L2 gives two equal 384 KB slots
(56 KB above today's firmware) and moves the parameters to 16 KB sectors
(erase 250 ms typical instead of 1 s), but slot B is not one sector
larger than slot A, so L2 allows a verified staged install, not a swap
with rollback (section 6). Recommendation: L1 now (open question 1).

**STM32H743, 2 MB** (two banks of 8 x 128 KB, 32-byte flash word with
ECC; the firmware is 327384 B today):

| Sector | Address | Size | Use |
|---|---|---|---|
| bank 1, 0 | `0x08000000` | 128 KB | OxiBoot (the smallest erase unit; the code will use far less) |
| bank 1, 1-5 | `0x08020000` | 640 KB | slot A: the firmware runs here (the same address as under the shipped bootloader, so the firmware's link does not change) |
| bank 1, 6 | `0x080C0000` | 128 KB | board image |
| bank 1, 7 | `0x080E0000` | 128 KB | boot record |
| bank 2, 0-5 | `0x08100000` | 768 KB | slot B: 640 KB plus one sector, for a swap with rollback |
| bank 2, 6-7 | `0x081C0000` | 256 KB | parameter slots 1 and 0 |

Nothing is left over; the firmware may grow to 640 KB (313 KB above
today's). There is no on-chip log region on either chip: the GEPRC logs
to its external flash, the Crazyflie and the Cube stream over USB
(ADR-0028). The parameters in bank 2 are erased and written while the
code runs from bank 1 (read-while-write between banks): a Save needs no
reset there. On the STM32H757 the M4's default boot address is the start
of bank 2 (ADR-0033); its layout moves slot B up by one sector or sets
the M4 boot option, decided in P8.

**The board image and the parameters survive a firmware update** because
OxiBoot writes only the slot regions of the layout and the board image
region only when a board image is uploaded. The Cube's shipped bootloader
erases every sector above itself on each upload, which is why ADR-0033
had to append the image to the firmware and could not keep parameters in
flash; with OxiBoot both get their own sectors on every chip.

## 6. Update safety, staged

`embassy-boot` (read from its published 0.7.0 documentation, see
"Sources") gives: partitions BOOTLOADER, ACTIVE, DFU and STATE; DFU at
least one page larger than ACTIVE; a page-by-page swap whose progress is
kept in STATE so it resumes after a power cut; `mark_updated` (swap on
the next boot) and `mark_booted` (keep the new image); a revert when the
images were swapped and the application did not mark the boot
successful; an optional ed25519 check (`ed25519-dalek` or
`ed25519-salty`) of a 64-byte signature appended to the update. It does
not give an image header, a CRC, a version or downgrade rule, a chip or
board check, or (as far as the documentation shows) non-uniform sectors:
the page size is one const generic, which the F405's 16/64/128 KB
sectors do not fit.

| Stage | What | Cost | `embassy-boot` | We write |
|---|---|---|---|---|
| S1 Header and integrity | header v2, CRC-32 over the image; OxiBoot boots only a complete, matching image; the header's commit word is written last (PX4's "first word last") | ~1 KB in OxiBoot; `fwstamp` grows | nothing | all (the CRC exists) |
| S2 Identity | refuse an image whose device id, layout id or load address differs, before any erase (the host tool checks too); refuse a board image for another MCU | a few hundred bytes | nothing | all |
| S3 Staged install (two slots) | the new image goes into slot B, is checked there, then copied into A sector by sector; a cut during the copy resumes from B at the next boot (boot record) | slot B's flash; one copy per update | the swap machinery, if our layout fits its page rule (H7: yes, 128 KB pages; F405: no) | the boot record and the resume rule; on the F405 our own copier |
| S4 Rollback | swap instead of copy; a trial mark set before the jump; the firmware confirms after a healthy start (control loop running, sensors present); no confirm within N boots: swap back | one sector more in B; the confirm call in the firmware | `mark_booted`, the revert | the health rule in the firmware, N, the report of a rollback to the ground station |
| S5 Signed images | ed25519 over the header and image; the key in OxiBoot; an unsigned image only in a development build | the verify code (to measure) and key handling | the verify (`verify_and_mark_updated`, feature-gated) | key generation and the build's signing step |

Recommendation: S1 and S2 in the first OxiBoot; S3 and S4 on the H7
first (its layout fits `embassy-boot`'s rule); on the F405 S3 only with
layout L2; S5 when the project ships images to others.

## 7. The upload protocol

Options: standard USB DFU 1.1; ST's DfuSe extension of it (the ROM
loader speaks it: the host sets an address and erases by commands); a
byte protocol of our own over USB CDC (like PX4's).

Recommendation: **plain USB DFU 1.1 in OxiBoot**, through
`embassy_usb::class::dfu::dfu_mode` (embassy-usb 0.6.0, read locally:
DFU 1.1, `DNLOAD` blocks numbered from 0, a handler with `start`,
`write`, `finish`, `system_reset`; no upload yet), one alternate setting
per region (firmware, board image), so OxiBoot, not the host, decides the
address and the host can never write over OxiBoot or the parameters.
One host tool (`dfu-util` today, an `oxiflash` tool or OxiDeck later)
serves both the ROM loader (DfuSe, first install and recovery) and
OxiBoot (plain DFU, every update). The identity (device id, layout id,
OxiBoot version, board name) is in the USB strings and readable before
the download. The firmware side uses `dfu::app_mode` (detach) or MAVLink.
Serial (UART) and telemetry-link updates come later, as a second
transport into the same write path (OB10); the Crazyflie's radio goes
through its nRF51 (open question 5).

A byte protocol of our own would add a host tool nobody else has and
would not reach the ROM loader; DfuSe in OxiBoot would let the host
choose addresses, which is what section 3 forbids.

## 8. How OxiBoot is built

- **One crate**, `crates/oxiboot`, outside the main workspace like the
  firmware (embedded binary). Per chip family a small flash and clock
  part (`f4`, `h7`), selected like the firmware (`oxi_family` from the
  MCU table, DL66's rule: the F405 firmware's bytes are not touched,
  since OxiBoot is a separate binary). Per board only data: the board
  image's `[boot]` block, read at run time. No board name, no chip name in
  code.
- **What it shares**: `oxi-board` (the tables, the layout, the image
  decoder, the header and CRC; host-tested), `embassy-stm32` (flash,
  clocks, USB OTG) and `embassy-usb` (DFU class) at the firmware's
  versions. It does not link `platform-embassy` or the core: it has its
  own `memory.x` (generated from `[boot_layout]`) and its own size
  budget, so a bootloader change never moves the firmware's.
- **Logic as pure functions** (`decide(request, button, vbus, header) ->
  Action`, the boot-record transitions, the swap plan) live in
  `oxi-board` or a small `no_std` crate and are tested on the host,
  including a power cut at every program and erase step (as ADR-0034's
  tests do).
- **Gates**: a new gate `oxiboot` builds OxiBoot for every MCU table that
  has a `[boot_layout]` and checks its size against its region; the
  `unsafe` gate inventories it (the jump, VTOR, the request word, the
  option-byte write); `boardlint` checks the layout; `nostd`, `lint`,
  `test` as usual. `hotpath` does not apply (no control step).

## 9. First install on the three boards

What is dangerous: a moment in which the start of flash holds no
bootable code **and** the board's ROM loader cannot be entered by a pin.
Then only a debug probe (SWD) recovers it.

| Board | Route | Risk without a probe |
|---|---|---|
| GEPRC F405 | firmware's `reboot-to-DFU` (exists) or the BOOT button, then `dfu-util` writes OxiBoot at `0x08000000`, the board image at its new sector, the firmware through OxiBoot | none, **if** the ROM loader can be entered by a button or pads: a cut write is retried from the ROM. Without a button, a cut while sectors 0-1 are written needs a probe |
| Crazyflie 2.1 | firmware's software jump to the ROM loader (the F405 path, the STM32's USB is on the connector), `dfu-util` writes OxiBoot over Bitcraze's sector 0 | the ROM loader by hand on a Crazyflie goes through the nRF51 (it powers the STM32 and, as far as known, holds BOOT0): Bitcraze describes a button-held power-on for it, not read in this session. If that works: none. If not: a cut write needs a probe (the board has a debug connector, through Bitcraze's adapter) |
| Cube Orange | through the shipped bootloader: a one-time **installer** firmware (an `.apj` with board id 1063) that writes OxiBoot into sector 0 | the H743 has no "empty flash" fallback that we know of, and BOOT0 is not reachable on the Cube as far as known. Route (a), recommended if the chip allows: the installer writes a copy of OxiBoot into bank 1 sector 7, checks it, sets the boot-address option byte `BOOT_ADD0` to that copy, resets into it; the copy erases sector 0, writes and checks OxiBoot, sets `BOOT_ADD0` back, resets. Every step leaves bootable code, except the two option-byte writes. Route (b), PX4's way: erase and write sector 0 directly; a cut in that window (about 1-3 s, to measure) needs a probe. Route (c): a probe from the start |

Bench checks before anything is written (the coordinator, read-only,
with the owner's word for each step):

1. GEPRC: is there a BOOT button or pads; does the ROM loader come up
   from the button with the firmware erased (it does from the software
   jump today).
2. Crazyflie: does the ROM loader come up by the button sequence
   (`dfu-util -l` shows `0483:df11`); is the debug adapter at hand; the
   nRF51's version (it stays Bitcraze's in this ADR).
3. Cube: the read-out protection level and write protection of sector 0
   (option bytes, by the ROM loader's `dfu-util -l` or the installer's
   report over USB, never written); whether `BOOT_ADD0` is writable and
   what it holds; whether the carrier exposes SWD and a probe is at hand;
   the shipped bootloader's `GET_DEVICE` (revision, board id 1063, flash
   size) and whether it is a signed or "check firmware" build that would
   refuse our installer.

## 10. What this changes in ADR-0033

- **BC7e** keeps its goal (the firmware boots on the Cube, MAVLink over
  USB) and may still be run under the shipped bootloader, because slot A
  of the H7 layout is the same `0x08020000`. It loses: the board image
  appended to the firmware (the image goes to sector 6 at `0x080C0000`;
  while the shipped bootloader is in place it is uploaded in the same
  `.apj`, padded, and read from its final address from the start),
  the reboot-to-bootloader by RTC hold value as the permanent path (it
  stays only as the way to start the installer), and the `.apj` packer
  as a permanent tool (it stays for the installer only).
- **BC7f** is unchanged; OxiBoot leaves the sensor and peripheral rails
  in their reset state, so the firmware's power-switch handling is the
  same with either bootloader.
- **Open question 1** (board image on a board whose bootloader erases
  everything): answered by the layout, the image has its own sector on
  every chip.
- **Open question 2** (parameters on the Cube): flash becomes possible,
  bank 2 sectors 6-7, written without a reset; recommendation: flash
  with ADR-0034's store first (one store for every chip), the FRAM later
  as an option of the board file.
- **Open question 3** (keep the Cube's bootloader): superseded, replaced
  through the installer (section 9).

## 11. Staged plan

Each package fits one session. Gates always include `bicim`, `lint`,
`test`.

| Package | What, files | Tests | Gates | Done when |
|---|---|---|---|---|
| OB1 | Schema and layout: `crates/board` (`mcu.rs`, `fwstamp.rs` header v2, a `layout` module), `mcu/*.toml` (`[rom_loader]`, `dev_id`, H7 sector list, `[boot_layout]` L1 for the F405, the H7 layout), `boards/*.toml` `[boot]`, `tools/boardlint`, `tools/fwstamp` | layout overlap and alignment, a parameter sector inside a slot is refused, header v1 still read, v2 round trip, F405 board images identical without `[boot]` | `boardlint`, `docs` | tables carry the layout; nothing on a board changes |
| OB2 | OxiBoot for the F4 family: `crates/oxiboot` (decision logic, header check, jump, request word, LED and button from the image, HSE from the image or measured, USB DFU via embassy-usb, writes slot A and the board image) | `decide` table, power cut at each write step, an image for another device id or layout refused | new `oxiboot` gate, `unsafe`, `nostd` | OxiBoot builds for the F405 and fits 32 KB |
| OB3 | Firmware side: `memory.x` from the layout (slot A; `app_offset` gone), `platform_embassy::board::IMAGE_ADDR` from the layout, the request word and `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN` (param 1 = 3) into OxiBoot, the ROM jump kept as an explicit second command, book `getting-started/board.md` and `guides/flash` | host tests of the address source; boot text | `boyut`, `hotpath` (expect the baseline: the link address moves), `h7`, `boardlint`, `docs` | the firmware for L1 builds for every board |
| OB4 | **Bench, GEPRC (coordinator)**: the first board with OxiBoot. Bench check 1; `dfu-util` through the ROM loader writes OxiBoot, then the board image and the firmware through OxiBoot; power-cut test during a firmware download (unplug, replug: OxiBoot stays, retry works); reboot-to-OxiBoot from OxiDeck | on the board | all 16 (coordinator) | the GEPRC updates without the ROM loader; parameters survive an update |
| OB5 | **Bench, Crazyflie (coordinator)**: bench check 2, then the same image and flow as OB4 (same chip, same layout) | on the board | - | the Crazyflie boots OxiBoot; no Bitcraze bootloader left on the STM32 |
| OB6 | OxiBoot for the H7 family: HSI48 for USB, the 32-byte flash word, ECC scrub, two banks; the installer image and its `.apj` (one-time), route (a) if bench check 3 allows | host tests of the installer's step order with a cut at each step | `oxiboot` (H7), `h7`, `unsafe` | the installer and OxiBoot build for the H743 |
| OB7 | **Bench, Cube (coordinator)**: bench check 3 first (no writing); then the installer through the shipped bootloader, only with the owner's word and, for route (b), a probe at hand | on the board | all 16 | the Cube runs OxiBoot; board image and parameters survive an update |
| OB8 | Two slots and rollback (S3, S4), H7 first: boot record, swap, trial mark, the firmware's confirm after a healthy start, the rollback reported as a STATUSTEXT | power cut at every swap step; a firmware that never confirms is rolled back after N boots | `oxiboot`, `hotpath` if the confirm touches the step, `docs` | an update can be undone by the board itself |
| OB9 | Signed images (S5): build-time signing, key in OxiBoot, development builds unsigned | a flipped byte or a wrong key is refused | `oxiboot`, `bagimlilik`, `lisans` | a release image is refused when altered |
| OB10 | Other transports: a UART, then the telemetry link (MAVLink file transfer into slot B) | the same write path tests | `oxiboot`, `loom` if a queue is shared | a board without USB updates |

OB4 is the first package that puts OxiBoot on a board. The coordinator
needs for it: the GEPRC, USB, bench check 1 answered, `dfu-util`, the
firmware and board image built from OB3, the owner's word before the ROM
loader write, and before any arming afterwards (none is needed for the
package).

## 12. Open questions for the owner

1. **F405 layout.** L1 (one 576 KB slot, ADR-0034 unchanged) or L2 (two
   384 KB slots, parameters in 16 KB sectors, staged install without
   rollback). Recommendation: L1 now; rollback on the H7 first, where it
   costs nothing; L2 when an F4 update in the field must be power-safe
   without a cable.
2. **Cube first install.** Route (a) with the boot-address option byte,
   (b) PX4's direct rewrite, or (c) a probe. Recommendation: (a) if bench
   check 3 shows the option bytes writable and no protection, with a
   probe at hand anyway; otherwise (c).
3. **USB identity.** One project vendor and product id for OxiBoot on
   every board (a free code from an open registry such as pid.codes, or
   a bought one), or ST's DFU ids. Recommendation: one project id pair
   for OxiBoot and one for the firmware, on every board: the host tool
   then needs no per-board list, and the vehicle does not present itself
   under another project's or ST's name.
4. **Wait time with USB.** PX4 waits 5 s with VBUS. Recommendation: take
   PX4's rule; default 5 s in OxiBoot with a board override, since a host
   tool asks the firmware to reboot into OxiBoot anyway and seldom needs
   the window.
5. **The Crazyflie's nRF51.** It runs Bitcraze's firmware and bootloader
   (power, radio). Recommendation: out of this ADR; the STM32 gets
   OxiBoot now; the nRF51 is a separate decision when the radio update
   path (OB10) is planned.
6. **Where OxiBoot's board data comes from.** The board image at run time
   (one OxiBoot per chip) or the board file at build time (one OxiBoot
   per board). Recommendation: the board image, as ADR-0008 does for the
   firmware, with the chip defaults when the image is missing.

## 13. Alternatives rejected

- **Keep each vendor's bootloader** (ADR-0033's plan). Three upload
  protocols and file formats, a per-board procedure for the user (against
  DL39), the Cube's erase of every sector forces the board image into the
  firmware upload and the parameters out of flash, and a foreign
  bootloader decides what boots. Rejected by the owner, 2026-11-24.
- **Adopt another project's bootloader** (PX4's or ArduPilot's, or
  `embassy-boot` as a finished bootloader). PX4's and ArduPilot's are
  C on NuttX/ChibiOS and their protocol, and their identity and board-id
  registry are theirs; using them is the same foreign bootloader in a
  different form and cannot be copied (clean room). `embassy-boot` is a
  library, not a bootloader: it has no header, identity or board data,
  its page rule does not fit the F405's mixed sectors, and its swap is
  what we take as a part (S3, S4 on the H7), not the whole.
- **Only the ROM loader on every board** (the GEPRC today). No integrity
  check before start, no rollback, the host writes any address including
  the parameters, and on the Cube and the Crazyflie the ROM loader is not
  reachable by the user without opening the board.

## Sources

- PX4-Autopilot, read locally for behaviour and numbers (read log in
  `docs/temiz-oda-politikasi.md`).
- `embassy-usb` 0.6.0 `src/class/dfu/` from the local cargo registry
  (MIT OR Apache-2.0): confirmed.
- `embassy-boot` 0.7.0, `embassy-boot-stm32` 0.8.0 and `embassy-usb-dfu`
  0.3.0: not in the local registry; read from docs.rs and the embassy
  repository's README. The docs.rs builds of `embassy-boot-stm32` and
  `embassy-usb-dfu` had failed, so their API (the jump, VTOR, linker
  symbols, whether `embassy-usb-dfu` writes through `FirmwareUpdater`, F4
  support, mixed sectors) is **not confirmed**; the exact revert trigger
  and the signed payload format are not confirmed either.
- Not read in this session and to confirm: ST AN2606 (ROM loader entry
  and HSE detection on F405, H743 system memory address), RM0433
  (`BOOT_ADD0` granularity and power safety of option-byte programming,
  H7 sector erase time), Bitcraze's documentation of the Crazyflie's
  ROM-loader entry.
