<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0042: The project's own bootloader (OxiBoot)

**Status:** Accepted (2026-11-24, owner, decision-log row DL87: the nine
questions of the proposal answered, see part 12 "Decisions of the
owner"). Written as design and staged plan; since then OB1 to OB3 are
built ("OB1 notes" to "OB3 notes") and OB4 ran on the GEPRC F405 on
2026-11-26 ("OB4 notes"); the staged plan's table carries the state of
each package. Supersedes the
bootloader parts of ADR-0033 (Decision 7, open questions 1 to 3, and the
packer and hand-over parts of BC7e).

**Target boards (owner, 2026-11-24).** Ordinary flight controller
boards. The GEPRC F405 is the first board to get OxiBoot and the bench
board for its tests (its ROM loader, entered by its button, is the
recovery path); the Cube Orange is the H7 target after it, in two
stages (part 9.2): first under the bootloader it shipped with, as a
stated interim, then OxiBoot. The
Crazyflie 2.1 is treated as not at hand: every Crazyflie part below is
marked **deferred** and is off the staged plan's critical path.
Co-processors (the Crazyflie's nRF51, the Cube's IO processor) are one
later topic, outside this ADR.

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

Two design goals from the owner (2026-11-24), by which every choice
below is judged:

- **Our own path, also where one bootloader cannot solve everything.**
  Where chips differ, the answer is one design built per chip family, not
  a foreign bootloader and not one binary forced over every chip.
- **Ease for the user, and the industry's standards.** The user sees one
  flow; the formats and protocols are the established ones wherever one
  fits, so that common host tools, ground stations and a later
  certification phase can rely on them.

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

**One design, built per chip family.** OxiBoot is one contract (the image
header, the layout rules, the boot decision and update behaviour above,
the host flow of section 7a) and one crate, built once per chip family,
never one binary for all chips. The families must differ in: the clock
path to 48 MHz USB (the F4 needs the crystal; the H7 has HSI48), the
flash driver (program unit 4 B against a 32-byte ECC word, erase times,
one bank against two with read-while-write), the ECC scrub (H7 only), the
ROM loader address and how it is entered, and therefore the size of the
OxiBoot region and which update stages a layout allows (section 6). A
board needs its own build only if its boot path cannot be described by
the board image's `[boot]` block (for example a board whose USB goes
through a co-processor); such a variant is still the same crate and the
same contract, chosen by the host tool from the board's identity, so the
user never picks a file by hand.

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
| USB identity: vendor and product id, strings | two project-wide id pairs (one for OxiBoot, one for the firmware), constants in `oxi-board`; the board name from the image in the product string | the host tool finds every board the same way (Decision 3) |
| Wait time with VBUS | OxiBoot default 5000 ms with USB power, 0 without; a board may override in `[boot]` `wait_ms` | PX4's rule and value (Decision 4) |
| OxiBoot version, layout id it was built for | OxiBoot build, readable over DFU | the host tool refuses a firmware for another layout |
| Firmware: MCUboot header (magic, load address, sizes, version), protected TLVs (device id, layout id, board class, vehicle-class set, minimum OxiBoot version), the hash TLV, later the signature TLV | the image itself (`fwstamp` grows into the packer) | travels with the image (Decision 7) |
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
   `button` and `button_level`, `vbus`, `wait_ms`, and for a board still
   under a shipped bootloader an `interim` entry (its stay request, for
   example a backup register and value, and `params = "ram"`; the
   Cube's stage 1, part 9.2); into the image as a
   new optional block (ADR-0033 S1 style: F405 images stay identical
   when it is absent).
3. `app_offset` leaves the board files: the firmware's load address is
   the layout's slot A (the Cube loses the line in OB3; the Crazyflie's stays until its deferred package).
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
with rollback (section 6).

**Decided: L1** (Decision 1). Why: it leaves ADR-0034's store and its
format-version migration untouched, gives the firmware the most room on
a chip already a third full, and L2's second slot would buy a staged
install but no rollback, while the GEPRC's ROM loader by its button
already recovers a cut update. Sector 11 stays spare in L1 and is the
staging area for OxiBoot's own update (part 9). Condition to revisit
(move to L2): an F4 board that must update in the field without a cable
or a button (an update over the telemetry link, OB10), or a cut update
seen to strand a user in practice; and the firmware still under 384 KB.
The move is a layout change in the MCU table plus a one-time parameter
migration, done in its own package.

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
| S1 Header and integrity | MCUboot header and TLVs (Decision 7), the SHA-256 hash TLV over header and image; OxiBoot boots only a complete, matching image; the header's magic is written last (PX4's "first word last") | parser 1-2 KB, SHA-256 2-3 KB (estimates); `fwstamp` grows into the packer | nothing | all |
| S2 Identity | refuse an image whose device id, layout id or load address differs, before any erase (the host tool checks too); refuse a board image for another MCU | a few hundred bytes | nothing | all |
| S3 Staged install (two slots) | the new image goes into slot B, is checked there, then copied into A sector by sector; a cut during the copy resumes from B at the next boot (boot record) | slot B's flash; one copy per update | the swap machinery, if our layout fits its page rule (H7: yes, 128 KB pages; F405: no) | the boot record and the resume rule; on the F405 our own copier |
| S4 Rollback | swap instead of copy; a trial mark set before the jump; the firmware confirms after a healthy start (control loop running, sensors present); no confirm within N boots: swap back | one sector more in B; the confirm call in the firmware | `mark_booted`, the revert | the health rule in the firmware, N, the report of a rollback to the ground station |
| S5 Signed images | the signature TLV (its format fixed in S1) verified over the hash; off by default, required where a board file or a production setting asks (Decision 9) | the verify code (6-12 KB estimate) and key handling | an ed25519 implementation (its features pull `salty` or `ed25519-dalek`) | the TLV check, the requirement switch, key generation and the build's signing step |

**Decided** (Decisions 7 and 9): S1 and S2 in the first OxiBoot (the
GEPRC: one slot, no swap); S3 and S4 on the H743 when its two slots
arrive, following MCUboot's swap and confirm semantics and written by us
(so `embassy-boot`'s swap is not used; its column above is kept as the
comparison); on the F405 S3 only with layout L2; S5 as a later stage.
Why MCUboot's format and not a header of our own: it is the embedded
industry's common ground for A/B updates and signed images, its tools
(`imgtool`, `mcumgr`) and reviewers know it, and a certification phase
can take it as it is; our identity rides in protected TLVs, so nothing
of ours is lost. Alternatives: our own header v2 (smaller, would fit
`embassy-boot`'s swap as it is) and `embassy-boot`'s own scheme (no
header at all). **Unconfirmed until tried:** the 2-4 KB estimate for
our swap and that the standard tools accept our TLV types (OB1 tries
`imgtool` on a packed image). Revisit when: the standard tools reject
our TLVs and cannot be made to accept them, or the parser and swap do
not fit the F405's 32 KB region with DFU.

## 7. The upload protocol

Options: standard USB DFU 1.1; ST's DfuSe extension of it (the ROM
loader speaks it: the host sets an address and erases by commands); a
byte protocol of our own over USB CDC (like PX4's).

**Decided (Decision 8): plain USB DFU 1.1 in OxiBoot now**, through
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
**The upload path is a replaceable layer.** Every transport (DFU now;
UF2, a UART, the telemetry link later) only delivers bytes for a named
region into one write path that owns the checks (identity before any
erase, hash, signature when required) and the layout. Adding UF2 or a
UART therefore changes neither the image format nor the layout: it adds
a front end and its flash cost. The Crazyflie's radio path through its
nRF51 belongs to the deferred co-processor topic.

A byte protocol of our own would add a host tool nobody else has and
would not reach the ROM loader; DfuSe in OxiBoot would let the host
choose addresses, which is what section 3 forbids.

**The established standards, weighed.** Flash and RAM figures are
estimates from general knowledge, to be measured in OB2 (none was
measured or read in a source in this session); "Embassy gives" is from
the sources listed at the end.

| Standard | What it is | Embassy gives | We would write | OxiBoot cost (estimate) | One-button ground station | Verdict |
|---|---|---|---|---|---|---|
| USB DFU 1.1 | the USB class every flashing tool speaks (`dfu-util`, browser WebUSB tools, ST's tools); the ROM loader speaks its DfuSe form | the DFU class, device and runtime side (`embassy-usb` 0.6.0, confirmed); Microsoft OS 2.0 descriptors (`embassy_usb::msos`, confirmed), so Windows binds WinUSB without a driver install | the handler (regions, header check before erase), the identity strings, the MS OS descriptor set | USB stack plus class, the largest part of OxiBoot: about 10-16 KB flash, 1-2 KB RAM plus one write buffer (on the H7 one 32-byte word, on the F4 a few hundred bytes) | the station sends the MAVLink reboot-to-bootloader, finds the DFU device by the project's ids, downloads, OxiBoot boots the new image: no driver, no button | **adopted** (the transport, Decision 8) |
| UF2 | a mass-storage device that looks like a USB drive; the user drags a `.uf2` file (512-byte blocks, each with its target address and a chip-family id) onto it | nothing: `embassy-usb` 0.6.0 has no mass-storage class (its class list was read: CDC ACM, CDC NCM, CMSIS-DAP, DFU, HID, MIDI, UAC1, WebUSB) | a bulk-only mass-storage class, a small emulated FAT volume, the UF2 block decoder, the same region and header checks | about 6-10 KB flash more, a 512-byte block buffer; on the F405's 32 KB region together with DFU it may not fit (to measure) | no help: a ground station drives DFU or MAVLink, not a file drop; UF2 serves the user without any tool | **later, optional** (Decision 8): a second USB face of OxiBoot on chips whose region has room (the H7 first). It cannot do the first install: the ROM loader does not speak it |
| MCUboot image format and swap semantics | the embedded industry's common A/B ground (Zephyr, several RTOSes): a header (magic, load address, version, sizes), protected and unprotected TLVs (hash, signature, key hash, dependencies), a trailer at the slot's end (swap state, `image_ok`, copy done); upgrade "test" then confirmed by the application, else reverted; signing by `imgtool`; updates by `mcumgr` (SMP) over serial, BLE or UDP | nothing of the format: `embassy-boot` has its own state partition and no header (as far as its documentation shows) | header and TLV parser and writer, the trailer and a swap that follows MCUboot's semantics (swap-using-move needs one spare sector per slot, which the H7 layout has), the TLVs for our identity (device id, layout id, board class) in the protected area | parser about 1-2 KB; SHA-256 about 2-3 KB; the swap logic about 2-4 KB | the station can use existing `imgtool` and SMP tooling or our own; images are inspectable by anyone's tools | **adopted: the format and the semantics, written by us** (Decision 7) |
| Signed images and manifests (ed25519 or ECDSA P-256 signatures; IETF SUIT manifests; the loadable-software-part practice of airborne software: part number, configuration identity, load verification) | what a later certification phase asks: who built which image for which hardware, proved at load time | `embassy-boot`'s ed25519 features (`ed25519-salty`, `ed25519-dalek`) over its update partition | the signing step in the build, key handling, the verify in OxiBoot over the header and image (MCUboot's signature TLV), a release record (part identity, hash) per published image | ed25519 verify about 6-12 KB flash, about 1 KB stack | the station shows "signed by the project" and refuses others before the reset; nothing more for the user | **compatible** (Decision 9): the signature TLV format fixed in OB1, verification in S5, off by default; a full manifest only if a certification phase asks, the MCUboot TLVs carry the same facts |

### 7a. The user's side

- **One flow.** Install the ground station; plug the board in; press
  "Update". The station asks the firmware (MAVLink) to reboot into
  OxiBoot, checks the identity strings against the image (device id,
  layout id), downloads by DFU and waits for the new firmware's
  heartbeat. Without a station, `dfu-util` or (later, where present) the
  UF2 drive do the same.
- **The first install** is the only step that touches the ROM loader. It
  is one described procedure per chip family at most (section 9), run by
  the same station: "hold BOOT (or as the board's guide says), plug in,
  press Install". The station picks OxiBoot, board image and firmware
  from the board's identity; the user never chooses an address or a file.
- **Drivers:** none on Linux and macOS; on Windows OxiBoot's MS OS 2.0
  descriptors bind WinUSB by themselves. The ROM loader has no such
  descriptor: on Windows its first-install step may need a one-time
  driver binding (a bench check, part 9; if it does, the station ships it).
- **What the user sees on failure:** the station says which check failed
  (wrong chip, wrong layout, unsigned, cut download) in words; OxiBoot
  stays in update mode, so pressing "Update" again is always the remedy.

## 8. How OxiBoot is built

- **One crate**, `crates/oxiboot`, outside the main workspace like the
  firmware (embedded binary). Per chip family a small flash and clock
  part (`f4`, `h7`), selected like the firmware (`oxi_family` from the
  MCU table, DL66's rule: the F405 firmware's bytes are not touched,
  since OxiBoot is a separate binary). Per board only data: the board
  image's `[boot]` block, read at run time. No board name, no chip name in
  code.
- **Board data at run time (Decision 6).** One OxiBoot per chip family
  reads its LED, button, VBUS pin, crystal and wait time from the board
  image; when the image is missing or invalid it uses the chip defaults
  (no LED, no button, VBUS on the chip's OTG pin, the HSE measured
  against the HSI on the F4, 5 s wait). This departs from PX4 on purpose:
  PX4 compiles its board constants into one bootloader per board; we keep
  ADR-0008's rule that a board changes without a rebuild, so a new board
  needs no new OxiBoot and the release carries one per family. The cost
  is the image reader inside OxiBoot; its size in the F405's 32 KB is
  measured in OB2 (not yet known). Revisit when: the reader does not fit
  beside DFU, or a board's boot path cannot be described as data (then a
  variant, section 3).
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
- **Per family, not per board**: the gate and the release build one
  OxiBoot per chip family table with a `[boot_layout]` (today `stm32f4`
  for the GEPRC and the Crazyflie, `stm32h7` for the Cube). A board
  variant (section 3) is a build option of the same crate chosen by a
  board-file field, never a fork, and is listed in the release with the
  boards it serves.
- **Gates**: a new gate `oxiboot` builds OxiBoot for every MCU table that
  has a `[boot_layout]` and checks its size against its region; the
  `unsafe` gate inventories it (the jump, VTOR, the request word, the
  option-byte write); `boardlint` checks the layout; `nostd`, `lint`,
  `test` as usual. `hotpath` does not apply (no control step).

## 9. First install, and OxiBoot's own update

What is dangerous: a moment in which the start of flash holds no
bootable code **and** the board's ROM loader cannot be entered by a pin.
Then only a debug probe (SWD) recovers it.

**For the user, one procedure per chip family at most, never per
board.** On the F4 family: "enter the ROM loader, press Install"; the
station enters it by the firmware's software jump when a firmware runs,
and the board file's `rom_entry` (button, pads) is the fallback the
station shows. On the H7 family: "press Install" over the shipped
bootloader (the installer, below); a board that arrives without one uses
the ROM loader procedure. Per-board facts stay data in the board file;
the station turns them into the same few words.

| Board | Route | Risk without a probe |
|---|---|---|
| GEPRC F405 (first) | the ROM loader (software jump or BOOT button), then OxiBoot by DFU, then board image and firmware through OxiBoot | none if bench check G1 passes: the ROM loader by the button recovers any cut write |
| Cube Orange (second) | stage 1: the firmware through the shipped bootloader (ADR-0033 BC7e), nothing of it touched; stage 2: route (a), the installer through the shipped bootloader, a one-time bridge (Decision 2) | stage 1: none. Stage 2: none at any step except the two option-byte writes (steps 4 and 7 below); there is no probe, so a cut there can leave the Cube out of service until one is bought |
| Crazyflie 2.1 (**deferred**) | the ROM loader by the firmware's software jump; by hand only through the nRF51's power-button sequence, not confirmed | unknown until its bench check; off the critical path |

### 9.1 GEPRC F405, step by step

| Step | Action | Board state after it |
|---|---|---|
| 0 | bench checks G1 to G5 (below), including the full read-out backup | unchanged |
| 1 | the firmware reboots into the ROM loader (or the BOOT button) | ROM loader on USB, `0483:df11` |
| 2 | `dfu-util` writes OxiBoot at `0x08000000` (sectors 0-1); DfuSe erases only the sectors it writes | OxiBoot in 0-1; the old firmware's start is gone, so no valid firmware; parameters (9-10) and the old image (11) untouched. A cut here: button, repeat step 2 |
| 3 | leave the ROM loader (`:leave` or a power cycle) | OxiBoot finds no valid firmware and stays on USB under the project's ids, no timeout |
| 4 | the station (or `dfu-util`) downloads the board image (region "board", sector 2) | OxiBoot reads its LED and button from it from the next start |
| 5 | the station downloads the firmware (region "firmware", slot A, sectors 4-8) | OxiBoot checks header, identity and hash, boots it; the heartbeat appears; the parameters are the ones from before |
| 6 | the checks of "working" (below), then the old image in sector 11 is erased by OxiBoot (it becomes the staging area) | the board is entirely on our chain |

### 9.2 Cube Orange: stage 1 under the shipped bootloader, stage 2 by the bridge

**Stage 1, now (the owner's stated interim, not a design choice).** The
firmware is loaded through the bootloader the Cube shipped with, as
ADR-0033's BC7e plans it: an `.apj` packed with board id 1063 (140: the
Cube Orange's, DL210; 1063 is the Orange+), the board
image carried in the same upload at its final address (sector 6,
`0x080C0000`, the upload padded to it) because that bootloader erases
every application sector, the parameters not kept in flash (defaults at
each boot, said in the boot text). Nothing of the shipped bootloader is
touched. The purpose is to see our firmware run on the H7. The firmware
does not depend on which bootloader started it beyond what the tables
say: slot A is `0x08020000` and the board image is in sector 6 under
both; the Cube's board file carries, for stage 1 only, a `[boot]
interim` entry (how to ask the shipped bootloader to stay: RTC backup
register 0 and its hold value; parameters in RAM), and stage 2 deletes
that entry. DL86's principle stands: a foreign bootloader is never the
target state. **Stage 1 ends when stage 2 is verified** (9.3 passed on
sector 0's OxiBoot, step 8).

**Stage 2, later ("the proper version").** OxiBoot replaces the shipped
bootloader only after (i) OxiBoot is proven on the GEPRC (OB4, OB5),
where the ROM loader by its button recovers any failed write, and (ii)
the Cube's read-only bench checks C2 to C6 show route (a) possible.

**Risk statement.** The owner has no SWD probe. Route (c) therefore does
not exist, and route (b) stays excluded. If the bench checks show (a)
not possible, the Cube keeps its shipped bootloader (stage 1 continues)
until a probe is at hand. Even with (a), a power cut during one of the
two option-byte writes (steps 4 and 7) can leave the chip with no
bootable address and no way in by hand: the Cube would be out of service
until a probe is bought and connected, and its flash content (firmware,
board image) would have to be written again through the probe. Each
write takes a fraction of a second (to confirm in RM0433); the steps are
run on a bench supply, not a battery, with the owner's word for each.

The bridge exists only to cross from the shipped bootloader to OxiBoot;
after step 8 nothing of the shipped bootloader is relied on or kept, and
every later update, OxiBoot's own included, goes our way (9.4). The
installer and the staged OxiBoot are released together; the staged copy
is linked for bank 1 sector 7 (`0x080E0000`), the final one for
`0x08000000`.

| Step | Action | Board state after it | Way back |
|---|---|---|---|
| 0 | bench checks C2 to C6 passed; GEPRC packages OB4 and OB5 done | stage 1 (shipped bootloader, our firmware) | - |
| 1 | upload the installer `.apj` (board id 140, DL210) through the shipped bootloader | shipped bootloader in sector 0, installer in the application area (the shipped bootloader erased the rest) | re-upload any `.apj` |
| 2 | the installer reports over USB, read-only: read-out protection, write protection, `BOOT_ADD0`/`BOOT_ADD1`, flash size; it stops on anything that blocks the bridge (then route (c)) | unchanged | as step 1 |
| 3 | the installer writes the staged OxiBoot into sector 7 and checks its hash | sector 0 still the shipped bootloader, which still boots the installer | as step 1 |
| 4 | the installer sets `BOOT_ADD0` to sector 7 and resets | the chip boots the staged OxiBoot; the shipped bootloader is intact but unused. **A cut during the option-byte write: out of service until a probe** | station "abort bridge": `BOOT_ADD0` back, shipped bootloader again |
| 5 | the checks of "working" (below) on the staged OxiBoot, with a firmware downloaded into slot A by DFU | the board runs our chain from sector 7 | as step 4 |
| 6 | with the owner's word: the station downloads the final OxiBoot (region "oxiboot", staged in bank 2); the staged copy checks it, erases sector 0, writes it, checks it | sector 0 holds OxiBoot; the chip still boots from sector 7, so a cut in this step only repeats it | repeat step 6 |
| 7 | the staged copy sets `BOOT_ADD0` back to `0x08000000` and resets | OxiBoot boots from sector 0. **A cut during the option-byte write: out of service until a probe** | a probe (none at hand) |
| 8 | the short checks again on sector 0's OxiBoot, then it erases sector 7 (it becomes the boot record) and the bank-2 staging | the board is entirely on our chain; the shipped bootloader is gone | - |

### 9.3 What "working" means (before a bridge or an old image is removed)

All must pass, on the bench, in this order:

1. OxiBoot enumerates under the project's OxiBoot ids, its strings name
   the device id (`0x413` or `0x450`), the layout id and its version;
   on Windows without installing a driver.
2. It reads the board image (its LED shows the bootloader pattern).
3. It refuses, before any erase, an image for the other chip, for
   another layout and with a broken hash; the station reports which.
4. A firmware downloaded by DFU boots; its heartbeat and boot text reach
   OxiDeck; the parameters read back unchanged.
5. A power cycle without USB boots the firmware at once; with USB it
   waits 5 s, then boots.
6. The firmware's reboot-to-bootloader (MAVLink) brings OxiBoot up with
   no timeout; a download cut by unplugging is retried successfully.

### 9.4 How OxiBoot updates itself afterwards

An OxiBoot update is an image in the same format whose protected TLV
says "kind: OxiBoot" and whose load address is the OxiBoot region. Only
OxiBoot installs it, through its own region "oxiboot"; the firmware
still never writes OxiBoot's sectors. The slots, the parameters and the
board image are never touched.

- **F4 (layout L1):** the new OxiBoot is received into sector 11
  (spare), checked (identity, hash, signature when required); OxiBoot
  then runs its writer from RAM, erases sectors 0-1, writes and checks
  them, resets. The unprotected window is two 16 KB erases (250-500 ms
  each, ADR-0034's figures) plus programming; a cut in it is recovered by
  the ROM loader by the button and the F4 procedure, the new OxiBoot
  still in sector 11. The station offers it only on the bench, never
  with a battery armed.
- **H7:** the staged copy goes into bank 2 (only while no firmware
  update is pending there), and steps 4 to 8 of 9.2 run with OxiBoot in
  the installer's role: safe except the two option-byte writes. The
  release carries each H7 OxiBoot linked for both addresses.

### 9.5 Bench checks before anything is written

Read-only, by the coordinator, with the owner's word for each step.

GEPRC F405 (before OB4's first write):

- G1. The BOOT button (or pads) exists, and holding it at power-on
  brings up the ROM loader (`dfu-util -l` lists `0483:df11`) with the
  current firmware in place.
- G2. A full read-out of the 1 MB flash through the ROM loader
  (`dfu-util -U`), kept as the backup; the parameter sectors 9-10 and
  the board image in it are what a restore would write.
- G3. The option bytes through the ROM loader's option-byte region, read
  only: read-out protection level 0, no write protection on sectors 0-4.
- G4. The board file's crystal frequency matches the board (OxiBoot needs
  it for USB on the F4).
- G5. Which driver Windows binds to the ROM loader today (dfu-util works,
  so one is bound); whether a fresh Windows needs a one-time binding (the
  station then ships it).

Answers on the GEPRC (2026-11-25, DL97 and DL126):

| Check | Result |
|---|---|
| G1 | Passes: with the BOOT button held while the cable goes in, `dfu-util -l` lists `0483:df11` (serial `206A34763441`), the current firmware in place. Nothing was written. |
| G2 | Done (DL97): the whole 1 MB kept, with its SHA-256. |
| G3 | Done (DL97): read-out protection level 0, no write protection. |
| G4 | 8 MHz as the board file says. Seen indirectly: the firmware configures its clocks from that value and enumerates on USB, which it would not with a wrong crystal. Not measured on the part. |
| G5 | WinUSB, installed by hand (provider `libwdi`, as Zadig installs it), not by Windows itself. A fresh Windows therefore needs a one-time binding for the ROM loader, and the station has to ship it for the first install. OxiBoot's own USB device can carry the descriptors that make Windows bind WinUSB without an install. |

Cube Orange (before OB7, stage 2; stage 1 needs none of them beyond ADR-0033's BC7e checks):

- C1. No SWD probe is at hand (owner, 2026-11-24): there is no route
  (c), and the risk of the option-byte steps stands as stated in 9.2. If
  a probe is bought later, whether the Cube exposes the port is checked
  then.
- C2. The shipped bootloader's `GET_DEVICE`: revision, board id 140 (DL210),
  flash size; whether it is a signed or "check firmware" build that
  would refuse the installer.
- C3. Read-out protection and write protection of sector 0 (from the
  installer's report in step 2).
- C4. `BOOT_ADD0`'s value and that it is writable; its granularity and
  whether its programming is power-safe (RM0433, not read).
- C5. The H7 ROM loader's address and entry (AN2606, not read), as the
  fallback for route (c).
- C6. As G5, for the H7.

Crazyflie (**deferred**): whether the ROM loader comes up by the button
sequence, the debug adapter, the nRF51's version.

## 10. What this changes in ADR-0033

- **BC7e is not withdrawn: it is stage 1** (9.2), an interim under the
  shipped bootloader, with its goal unchanged (the firmware boots on the
  Cube, MAVLink over USB) and its `.apj` packer, board id 1063 and RTC
  hold value. One change: the board image is not appended after the
  firmware but uploaded in the same `.apj` at its final address (sector
  6, `0x080C0000`), so the firmware reads it from the same place under
  both bootloaders; slot A is `0x08020000` under both. The stage-1 facts
  are the board file's `[boot] interim` entry, nothing in code. After
  stage 1 the packer and the hold value stay in use only to start the
  installer of stage 2.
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
  through the one-time bridge of 9.2 (route (a), Decision 2).

## 11. Staged plan

Each package fits one session. Gates always include `fmt`, `lint`,
`test`. The GEPRC is first; the Crazyflie is off the critical path.

| Package | What, files | Tests | Gates | Done when |
|---|---|---|---|---|
| OB1 | Schema, layout and image format (with the board file's `[boot] interim` entry for the Cube's stage 1). `crates/board/src/mcu.rs` (`dev_id`, `[rom_loader]`, the H7 sector list, `[boot_layout]`), a new `crates/board/src/layout.rs`, `crates/board/src/fwstamp.rs` grown into the MCUboot header and TLV writer and reader (identity TLVs, hash TLV, the signature TLV's format fixed), the two USB id constants in `oxi-board`; `mcu/stm32f405.toml` (L1), `mcu/family/stm32h7.toml`, `mcu/stm32h743.toml`; `[boot]` in `boards/geprc-f405-hd.toml`, `boards/example-f405.toml`, `boards/cube-orange.toml`; `tools/boardlint`; `tools/fwstamp` as the packer; book `reference/` page for the layout | layout overlap and alignment, a parameter sector inside a slot refused, header and TLV round trip, the old 16-byte stamp still read, F405 board images identical without `[boot]`; `imgtool` reads a packed image (tried if available, else noted) | `boardlint`, `docs` | the tables carry the layout and the packer writes the format; nothing on a board changes |
| OB2 | OxiBoot for the F4 family. New `crates/oxiboot` (outside the workspace, in the `exclude` list of the root `Cargo.toml`): boot decision, header and identity check, jump, request word, wait rule, board-image reader with chip defaults, HSE from the image or measured, DFU through embassy-usb with MS OS 2.0 descriptors, regions "firmware" and "board" (and "oxiboot" staged in sector 11); `tools/ci/gates.sh` (gate `oxiboot`); the `unsafe` inventory; book `subsystems/` page | the decision table, a power cut at every write step, foreign images refused before erase | `oxiboot`, `unsafe`, `nostd` | OxiBoot builds for the F405 and fits 32 KB; the image reader's size is measured |
| OB3 | Firmware side for L1. `crates/firmware/build.rs` and `link/memory.x` (slot A from the layout), `crates/firmware/src/main.rs` (request word, `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN` param 1 = 3), `crates/platform-embassy/src/board.rs` (`IMAGE_ADDR` from the layout), `crates/platform-embassy/src/dfu.rs` (the ROM jump only as an explicit second command), `app_offset` removed from `boards/geprc-f405-hd.toml` and `boards/cube-orange.toml` (the Crazyflie's stays until its deferred package); book `getting-started/board.md` and the flashing guide | address source tests; boot text | `size`, `hotpath` (the link address moves: baseline with the reason), `h7`, `boardlint`, `docs` | the firmware builds for L1 and for the H7 layout |
| OB4 (done 2026-11-26, "OB4 notes") | **Bench, GEPRC (coordinator)**: G1 to G5, then 9.1 steps 1 to 6 | 9.3 on the board | all 16 (coordinator) | the GEPRC updates through OxiBoot; parameters survive |
| OB5 | OxiBoot's own update on the F4 (9.4): region "oxiboot", the RAM writer, the station's flow; then on the GEPRC (coordinator) | a cut at each step on the host; on the board, an OxiBoot update and a deliberate cut recovered by the button | `oxiboot`, `unsafe` | OxiBoot updates itself on the GEPRC |
| OB6 | OxiBoot for the H743 (H7 family build) (HSI48 USB, 32-byte word, ECC scrub, two banks) and the installer of 9.2 with its `.apj`. **2026-12-01: the H7 build is prepared and host-tested for a BOOT-button H743 board, not run ("H7 family"; an ECC-fault mark in place of the scrub); the installer waits for OB7** | the installer's step order with a cut at each step; the stop rules of step 2 | `oxiboot` (H7), `h7`, `unsafe` | the installer and both OxiBoot builds exist for the H743 |
| OB7 | **Bench, Cube stage 2 (coordinator)**: only after OB4 and OB5; C2 to C6 first (read-only); if they show route (a) possible, 9.2 with the owner's word at steps 1, 4, 6 and 7; if not, stop: stage 1 continues until a probe is at hand | 9.3 at step 5 and step 8 | all 16 | the Cube runs OxiBoot from sector 0; the bridge and stage 1 are gone, the `[boot] interim` entry deleted |
| OB8 | Two slots on the H743 (S3, S4) with MCUboot's swap and confirm, the firmware's confirm after a healthy start, a rollback reported as STATUSTEXT; OxiBoot's own update on the H7 (9.4) | a cut at every swap step; a firmware that never confirms is rolled back | `oxiboot`, `hotpath` if the confirm touches the step, `docs` | an update can be undone by the board itself |
| OB9 | Signature verification (S5), off by default; required by a board-file field or a production setting; build-time signing | a flipped byte or a wrong key refused when required; an unsigned own build accepted when not | `oxiboot`, `deps`, `licence` | a release image is refused when altered where signing is required |
| OB10 | Further faces of the upload layer: UF2 on chips with room, a UART, the telemetry link | the same write-path tests | `oxiboot` | a second transport without a format or layout change |
| deferred | Crazyflie: its bench check, then the F4 procedure; co-processors (the nRF51, the Cube's IO processor) as one later topic | - | - | - |

OB4 is the first package that puts OxiBoot on a board. The coordinator
needs for it: the GEPRC on USB, G1 to G5 answered, `dfu-util`, OxiBoot
from OB2 and the firmware and board image from OB3, and the owner's word
before step 2. No arming is needed.

The Cube's stage 1 is ADR-0033's BC7e and runs on its own schedule,
before or alongside OB1 to OB5; it touches nothing of this plan except
the board image's address (sector 6) and the `[boot] interim` entry.

## 12. Decisions of the owner

Answered on 2026-11-24 (DL87, recorded by the coordinator). Each: the
decision, why, what was weighed against it, when it is revisited.

1. **F405 layout: L1, one slot.** Why, the alternative L2 and the
   condition for L2: part 5 (both tables are kept there).
2. **Cube Orange: two stages.** Stage 1, now, a stated interim: the
   firmware through the bootloader the Cube shipped with (ADR-0033
   BC7e: `.apj` with board id 1063, the board image in the same upload,
   parameters not in flash), nothing of that bootloader touched, to see
   our firmware run on the H7. Stage 2, later, the proper version:
   OxiBoot replaces it by route (a), the one-time bridge (9.2), only
   after OxiBoot is proven on the GEPRC and the Cube's read-only checks
   show (a) possible. **Stage 1 ends when stage 2 is verified** (9.3 on
   sector 0's OxiBoot). Route (b), PX4's direct rewrite of sector 0, is
   excluded (seconds of unprotected window on a board whose ROM loader
   is not reachable by hand); route (c) does not exist, since the owner
   has no SWD probe. Why stage 1 at all: it is the owner's exception in
   time, not a design choice; DL86's principle stands (no foreign
   second bootloader as the target state), and the firmware is the same
   under both stages (slot A and the board image at the same addresses,
   the stage-1 facts only in the board file). Risk: a cut during either
   option-byte write of stage 2 can leave the Cube out of service until
   a probe is bought (9.2). Revisit when: the checks show (a) not
   possible (then the Cube stays in stage 1 until a probe is at hand),
   or a probe is bought (then (c) becomes the fallback).
3. **USB identity: one vendor and product id pair for OxiBoot and one
   for the firmware, the same on every board, from an open registry to
   start with.** Where from: a registry that gives product ids under its
   vendor id to open projects (pid.codes is the known one; its terms are
   not read in this session). The application is sent by the owner; the
   coordinator prepares its text. Why: the station finds every board by
   two pairs and needs no per-board list, and the vehicle presents itself
   under the project's name, not ST's or another project's. Alternatives:
   ST's DFU ids (a foreign name, and every ST device would match) and a
   vendor id of our own (a fee, later). Moving to an own vendor id later
   changes two constants in `oxi-board` (the OxiBoot pair and the
   firmware pair) and the station's match list, which accepts both for a
   transition; no image, layout or board file changes.
4. **Wait with USB: PX4's rule.** 5 s by default when USB power is
   present, no wait without it, overridable by `[boot] wait_ms` in the
   board file. Why: the reference's behaviour, and the station's
   reboot-to-bootloader request makes the window rarely needed.
   Alternative: a shorter default. Revisit when: bench use shows the 5 s
   in the way.
5. **The Crazyflie's nRF51: out of scope; more broadly, ordinary flight
   controller boards are the target.** The GEPRC is first, the Cube
   second, every Crazyflie part is deferred and off the critical path;
   co-processors are one later topic. Revisit when: the owner brings the
   Crazyflie back.
6. **Board data from the board image at run time**, one OxiBoot per
   chip family, chip defaults when the image is missing or invalid; a
   deliberate departure from PX4, why and the revisit condition in
   part 8.
7. **Image format: MCUboot's format with its swap and confirm
   semantics, written by us in Rust from its published design**, our
   identity (chip, board class, vehicle-class set) in protected TLVs.
   Staged: header and integrity check first (the GEPRC: one slot, no
   swap), the swap on the H743 when its two slots arrive. Reasons,
   alternatives, what is unconfirmed until tried and when to revisit:
   part 6.
8. **Upload: USB DFU now; UF2 later as an optional second face on chips
   with room.** The upload path is a replaceable layer (part 7), so UF2
   changes neither the format nor the layout. Why DFU first: every tool
   speaks it, the ROM loader speaks it, and it is the station's
   one-button path. The Windows driver binding for the ROM loader stays
   a bench check (G5, C6). Revisit when: users without the station ask
   for drag and drop, and the region has room.
9. **Signing: the signature TLV's format fixed in the first package;
   verification a later stage (OB9), off by default, required per board
   file or by a production setting; a full manifest only if a
   certification phase asks.** Why: images are signable from the start,
   and a user who builds their own firmware is not locked out by
   default. Alternative: verification always on (locks out own builds).
   Revisit when: a certification phase or a commercial release needs
   signed-only boards.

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
  what we take as a part (S3, S4 on the H7), not the whole. MCUboot
  itself is C and built on an RTOS's flash layer; we take its image
  format and semantics as a standard (Decision 7), not its code.
- **Only the ROM loader on every board** (the GEPRC today). No integrity
  check before start, no rollback, the host writes any address including
  the parameters, and on the Cube and the Crazyflie the ROM loader is not
  reachable by the user without opening the board.

## OB1 notes

Built (2026-11-25, worker session; decision-log rows DL100 to DL106): the
schema, the layout and the image format, described in full in the book's
[Boot layout and image format](../book/src/reference/boot-layout.md). No
bootloader code, no firmware change.

- **MCU tables.** `[mcu] dev_id` and `dev_id_register`, `[rom_loader]`,
  `[flash] program_bytes`, `erase_ms_max`, `ecc`, `rww_banks` and a
  per-sector `bank`; the H7 sector list in `mcu/family/stm32h7.toml`;
  `[boot_layout]` with `name`, `oxiboot`, `slot_a`, `slot_b`,
  `board_image`, `boot_record`, `params`, `spare`. F405: L1 as part 5;
  H743: part 5's two-slot table. All `verified = false` (AN2606, RM0090,
  RM0433 not opened).
- **Checks** (`crates/board/src/layout.rs`, reported by boardlint for
  every board on the chip): sectors exist and follow each other, no
  sector in two regions, a parameter sector inside a slot named as such,
  OxiBoot at sector 0, slot A on the vector-table alignment, slot B at
  least slot A plus its largest sector, every sector in a region or
  `spare`. The layout id is a CRC-32 of the regions.
- **Image format** (`crates/board/src/fwstamp/mcuboot.rs`): MCUboot's
  32-byte header and TLV areas as its design document describes them; our
  identity in vendor TLVs `0x00A0` to `0x00A4`; SHA-256 TLV; key hash and
  ED25519 TLVs carried and read, not verified. The 16-byte stamp
  (format 1) is unchanged and sits inside the packed firmware.
- **Board files.** `[boot]` on the GEPRC (`button`), the example F405
  (`pads`, `wait_ms = 3000`) and the Cube (`none`, with `[boot.interim]`:
  ArduPilot's bootloader, board id 1063, RTC backup register 0 hold value
  `0xB0070001`, parameters in RAM). The Crazyflie's file is unchanged.
- **Packer.** `tools/fwstamp pack` and `show`; the plain stamp mode as
  before.

Deviations and choices, with their reasons:

1. **The H743's parameter slots are `[boot_layout] params`, not a
   `[param_store]`** (DL102): the firmware's build script makes a flash
   store of any `[param_store]`, which would change the Cube's firmware
   (part 10 recommends flash with ADR-0034's store, but that is a
   firmware package).
2. **`ih_load_addr` holds slot A's start** although MCUboot reads the
   field only with `IMAGE_F_RAM_LOAD` (DL101): part 4 lists the load
   address in the header, and with the flag clear a standard reader
   ignores it. `ih_hdr_size` is the vector-table alignment (`0x200`,
   `0x400`), so the firmware's vectors land aligned after the header; the
   firmware's link moves by it in OB3.
3. **The design document does not say what ED25519 signs**; its diagram
   says the signature is over the hash ("only hash"), so the format fixes
   a 64-byte signature of the 32-byte SHA-256, with the key hash TLV.
   OB9 confirms this against `imgtool` before verification is written.
4. **The board image's `[boot]` block follows the S1 block** (DL103). Not
   a new record in the S1 block: a GEPRC with `[boot]` would then grow an
   S1 block. The F405 images are byte-identical without `[boot]`; with it
   the same bytes are followed by the block (22 bytes on the GEPRC), which
   today's firmware never reads. So the GEPRC's board image file grows,
   its behaviour does not change.
5. **SHA-256 is written in the crate** (DL104), not a dependency, so the
   firmware's lock file and its crates' build hashes stay as they are
   (the byte-identity rule of DL66).
6. **USB ids** (DL105): `0x0000:0x0000` and `0x0000:0x0001`, marked
   `assigned: false`; nothing enumerates with them.
7. Board class is `0` = any board of the chip for now (DL100): one
   firmware per chip family runs every board through its board image.

Not done or not verified: `imgtool` reading a packed image (not installed
on the machine; part 6's "unconfirmed until tried" stays open); every
chip value against ST's documents; nothing of it runs on a board.

## OB2 notes

Built (2026-11-25, worker session; decision-log rows DL130 to DL137):
OxiBoot for the F4 family in `crates/oxiboot` (outside the main workspace,
with its own `[workspace]` table), described in the book's
[OxiBoot, the bootloader](../book/src/subsystems/oxiboot.md). The decision,
the request word, the board-image reader, the image checks and the write
path are a `no_std` library tested on the host (35 tests: the decision
table over all 56 input combinations, a power cut at every one of the
erase and program steps of a 140 KB download followed by a retry, ten
foreign images refused with the flash untouched); `src/f4.rs` is the chip
part. Gate `oxiboot` (17 gates now). **Size on the F405: 29528 of
32768 bytes**, 248 bytes of static RAM; without the board-image reader
28156 bytes, so the reader (with the LED and button code it feeds) costs
1372 bytes (part 8's open measurement). Nothing has run on a board.

Deviations and choices, with their reasons:

1. **Identity preview** (DL130). Part 6 S2 asks for a refusal before any
   erase, but the identity TLVs follow the firmware, and OxiBoot receives
   the image as a stream with no room to hold it. The packer now copies
   the protected TLV area into the header's padding at offset 32;
   OxiBoot checks it from the first block and, after the download, that
   it equals the real area. A standard MCUboot reader ignores the
   padding, the hash covers it; an image without the copy is refused.
2. **USB ids** (DL131). The registry pair of Decision 3 is not assigned
   (DL105), and `usb_id` forbids enumerating with the placeholder, so
   OxiBoot uses the firmware's present test pair `1209:0001` with release
   `0xB0xx` until `OXIBOOT.assigned` is true; the product string carries
   version, device id, layout and board uid (part 9.3 step 1).
3. **Request word** (DL132): RTC backup register 0 (PX4's place), values
   `STAY` `0xB007B007` (PX4's number), `BOOT` `0xB0070002` (PX4's),
   `OFF` `0xB0070FF0` and the trial mark `0xB0077A00 + n` (ours), in
   `oxi_board::boot_request` for OB3. The trial mark counts: OxiBoot stays
   on USB after **three** unconfirmed starts, not one, so a single
   crash-reset in the air restarts the firmware instead of leaving the
   vehicle in its bootloader. Until OB3 the firmware never confirms.
4. **DFU** (DL133): embassy-usb's `dfu_mode::DfuState` serves one
   alternate setting and does not tell its handler which one the host
   chose; a small wrapper (`f4.rs`, `Regions`) adds three (`firmware`,
   `board`, `oxiboot`) with their names and forwards to it, so the DFU
   state machine is still embassy-usb's. Transfer size 1024; `WILL_DETACH`;
   after a firmware OxiBoot resets with `BOOT`, after a board image or an
   OxiBoot with `STAY`. Erases run inside the DNLOAD request (at most 2 s;
   the host's control timeout is longer).
5. **Crystal measurement** (DL134): TIM11 input 1 on `HSE_RTC` (the
   crystal / 31), every 8th edge captured, 64 captures counted in HSI
   ticks, rounded to a whole MHz within 2 %; no crystal: the PLL from the
   HSI and USB out of specification. AN2606's own method was not read.
6. **OxiBoot's own image** (DL135): told apart by its load address
   (OxiBoot's region), not by a "kind" TLV (part 9.4): a firmware's load
   address is slot A, so the two cannot be confused, and the format of
   OB1 needs no new TLV. Only its payload is ever installed at that
   address (its header is staged in sector 11). Region "oxiboot" stages
   and checks it; installing it is OB5.
7. **VBUS default** (DL136): the chip's VBUS pin is a new MCU-table key,
   `[periph.usb_otg_fs] vbus` (F405: `PA9`), not a constant in code. On
   the GEPRC PA9 is motor 2: read as a plain input it may read either
   way, which only adds or removes the 5 s wait.
8. **The write path** (DL137): sectors are erased lazily, just before the
   first chunk reaches them (a 330 KB firmware erases four sectors, not
   five); a board image has no held first word (its CRC-32s make a cut
   one read as damaged); the watchdog is stretched to its longest period
   at start and fed around every erase.

Not done or not verified: every register fact of `f4.rs` against
RM0090 (the backup register read without the PWR clock, TIM11's remap
value, the reset values written before the jump), the HSI's 1 %, the
erase time against the host's timeout, Windows binding WinUSB from the
descriptors, `dfu-util` against the three alternate settings; all of it
is for OB4 on the bench. The firmware must keep embassy's default
low-speed clock setting (OxiBoot's): another one makes the HAL reset the
backup domain at each start and wipe the trial mark. The firmware still links at `0x08000000` (OB3),
so no firmware built today starts under OxiBoot.

## OB3 notes

Built (2026-11-25, worker session; decision-log rows DL190 to DL196): the
firmware's side of layout L1, described in the book's
[OxiBoot, the bootloader](../book/src/subsystems/oxiboot.md) ("The
firmware's side") and [Running on a board](../book/src/getting-started/board.md).
Nothing has run on a board.

- **One address rule** (DL190): `oxi_board::layout::firmware_link` gives
  slot A, the header size (the vector table's alignment), the vector
  table's address, the link length (slot A less the header and 1 KB for
  the TLVs) and the board image's address. The firmware's `build.rs`
  links by it, `fwstamp pack` writes its header by it (and refuses a
  firmware whose reset vector is not in slot A as linked), and an
  OxiBoot test packs a firmware by it and checks that OxiBoot's chip
  facts start it at the address it was linked for. F405, L1: vector table
  `0x08010200`, `0x8FA00` bytes; H743 under OxiBoot: `0x08020400`.
- **Request word** (DL193): `platform_embassy::boot_request` writes RTC
  backup register 0. `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN` param 1 = 3
  writes `STAY` and resets; param 1 = 1 writes `BOOT` (no 5 s USB wait).
  The ROM loader only on param 1 = 97, the explicit second command.
- **Confirm** (DL194): once the control loop runs and the I/O executor is
  started, the firmware clears a trial mark (only a trial mark).
- **Boot text** (DL196): the rotating firmware line names the slot,
  `firmware crc ok; L1 slot A`.
- **Board files**: the GEPRC had no `app_offset`; the Cube's is removed;
  the Crazyflie's and the Cube Orange+'s (H757, no layout yet) stay.
- **Built** (in the worktree, with a temporary `[workspace]` table, not
  committed): F405 default build 333544 bytes (text 305004, data 28536,
  bss 73236), packed 334132 bytes, OxiBoot's check (`OXIBOOT_IMAGE=...
  cargo test built_image` in `crates/oxiboot`) accepts it: VTOR
  `0x08010200`, SP `0x20020000`, reset `0x08010389`. Cube Orange (H7)
  332344 bytes (text 303808, data 28536, bss 68580), linked at
  `0x08020000`, board image symbol `0x080C0000`.

Deviations and choices, with their reasons:

1. **The Cube links at slot A's start without a header** while it has
   `[boot.interim]` (DL191). Its shipped bootloader jumps to `0x08020000`
   and knows no MCUboot header, so "slot A from the layout" there means
   the slot's start; under OxiBoot (stage 2, when `[boot.interim]` is
   deleted) the same build links at `0x08020400`. `board.app_offset` next
   to `[boot.interim]` is now a boardlint error (it was required before).
2. **The board image's address reaches the platform layer through the
   link script** (`__oxi_board_image`, DL192), not a constant of the
   platform crate: the platform layer is built per family, and in one
   family the H757 has no layout and the Crazyflie is not on L1. A
   firmware not on a layout keeps the pre-OB3 place `0x080E0000`
   (`PRE_LAYOUT_BOARD_IMAGE` in `build.rs`), which goes with the last such
   board.
3. **The ROM loader's command is param 1 = 97** (DL193), a project value
   like the bench tests' 98 and 99, not a repeated param 1 = 3 or a
   param 2 (MAVLink's companion-computer field). On a board not on a
   layout (the Crazyflie) param 1 = 3 still enters the ROM loader: it has
   no other bootloader of ours.
4. **The confirm is at the end of the start, not after a healthy period**
   (DL194): a period needs a task or a timer of its own (a new static in
   the inventory) and is OB8's concern (two slots and rollback). What it
   catches: a firmware that cannot finish its start (clock, flash, a
   fault in setup) three times in a row stays in OxiBoot.
5. `OFF` is not written: the firmware has no shutdown command yet.
6. The ROM loader's address in `dfu.rs` stays the F405's constant (the
   MCU table's `[rom_loader]` is on the F405 and the H743 but not the
   H757, and the platform's family text must be the same for every table
   of a family).

**A board without OxiBoot yet** (the open point of the brief, DL195): a
firmware linked for slot A does not start there on its own, so OxiBoot
goes first, through the chip's ROM loader, as part 9.1 orders it: OxiBoot
at `0x08000000` by `dfu-util` (step 2), then the board image and the
packed firmware through OxiBoot (steps 4 and 5). No combined image is
built: it would write the firmware past OxiBoot's checks on its first
install, and needs a format of its own that the station would have to
carry. A fallback that needs nothing new: while still in the ROM loader,
`dfu-util` can also write the board image at `0x08008000` and the packed
image at `0x08010000` (DfuSe writes any address); OxiBoot then checks the
image at its first start as at every start.

Bench list for OB4 (GEPRC, coordinator; after G1 to G5 and 9.1 steps 1
to 5):

1. The firmware line reads `firmware crc ok; L1 slot A`; the control loop
   runs (interrupts through the vector table at `0x08010200`); the board
   image is read from sector 2 (the boot line is not "no board image").
2. Param 1 = 3: the board comes back as OxiBoot (`1209:0001`, release
   `0xB001`), no timeout: the firmware's write of RTC backup register 0
   (PWR clock, DBP) survived the reset.
3. Param 1 = 1: the firmware is back without OxiBoot's 5 s wait (`BOOT`).
4. Three plain reboots and three power cycles in a row never stop in
   OxiBoot: the trial mark is cleared (and the firmware's clock setup
   does not reset the backup domain).
5. Param 1 = 97: the ROM loader (`0483:df11`) comes up; leave it without
   writing; OxiBoot and the firmware start as before.
6. The parameters in sectors 9 and 10 read back as before the install.
7. Refused while armed: not tried on the bench (no arming); read from the
   code.

Cube Orange: built only. Its stage 1 (the shipped bootloader) and the H7
backup register write (RTC APB clock, DBP) are not tried.

Not done or not verified: anything on a board; the H7 boot request
registers against RM0433; OxiDeck's update flow (not read: outside this
package) may still expect the ST ROM loader after param 1 = 3.

## OB4 notes

Bench, GEPRC F405, 2026-11-26, by the coordinator with the owner's word
at each write. Propellers off, no battery, USB only. Files: OxiBoot and
the firmware built from `main` at 190f492 (after ADR-0043 PM2), the
packed image 319244 B, the board image 351 B.

What was done, in order (part 9.1):

1. The 106 parameters were read over MAVLink and kept before anything
   was written.
2. The running firmware (the old layout) went to the ROM loader; OxiBoot
   was written at `0x08000000`.
3. The ROM loader's leave request did not bring OxiBoot up on USB: the
   ROM loader stayed listed, in `dfuMANIFEST-WAIT-RESET`. After a power
   cycle OxiBoot enumerated (`1209:0001`, release `0xB001`, the three
   regions) and stayed, with no valid firmware. Windows bound it with no
   driver install.
4. The board image and then the firmware were downloaded through OxiBoot
   (16 s for the firmware). **The firmware did not come up**: the board
   was absent from USB for more than two minutes.
5. Cause: OxiBoot's `jump` masked interrupts and never unmasked them, so
   the firmware started with PRIMASK set and served no interrupt (no USB,
   no control loop). Fixed in `crates/oxiboot/src/f4.rs`: interrupts are
   unmasked just before the branch, after every interrupt line is
   disabled and cleared (DL197). The fixed OxiBoot was written through
   the ROM loader (BOOT button) and read back identical; slot A still
   held the firmware from step 4. After a power cycle the firmware
   started.

The bench list of the OB3 notes, on the fixed OxiBoot:

| Item | Result |
|---|---|
| 1. Firmware line, control loop, board image | `firmware crc ok; L1 slot A`; the loop runs (last 229 to 375 us, worst 498 us, no overruns, no IMU errors); no "no board image" text. |
| 2. Param 1 = 3 | OxiBoot on USB with its three regions; still there 25 s later. |
| 3. Param 1 = 1 | The firmware is back 1.1 to 1.3 s after the command, three times in a row; boot text `reset: software`. |
| 4. Three plain reboots and three power cycles | None stopped in OxiBoot; after the power cycles the boot text is `reset: power-on`. |
| 5. Param 1 = 97 | The ROM loader (`0483:df11`); a leave request without a write started OxiBoot and the firmware. |
| 6. Parameters | 106 before the install, 106 after the install, after an update through OxiBoot and after the power cycles; no name missing or new, no value changed. |
| 7. Refused while armed | Not tried (no arming on this bench run). |

An update through OxiBoot (the same image downloaded again from the
"stay" state) took 9 s and started the firmware. OB4's "done when"
holds: the GEPRC updates through OxiBoot and its parameters survive.

Found and open:

1. **The first install needs a power cycle after OxiBoot is written**
   (DL198). With a firmware in slot A the ROM loader's leave request
   works (item 5); with none, OxiBoot has to bring up USB itself on what
   the ROM loader left, and it did not show. The cause is not
   established. The book's install order says to replug.
2. `dfu-util` ends every download through OxiBoot with exit code 74
   ("unable to read DFU status after completion"): OxiBoot restarts
   before it answers the last status request. The download is complete;
   a station must not read that as a failure, or OxiBoot answers first.
3. OxiBoot's USB serial number reads `UNKNOWN`: two boards in OxiBoot on
   one computer cannot be told apart.
4. The firmware and OxiBoot enumerate with the same id pair
   (`1209:0001`); they differ in release number, name and interfaces.
5. The step's time with PM2's machine code on the board: worst 498 us
   here against 504 us read from the previous firmware the same hour, at
   rest on USB power. Not measured armed.
6. The cut-recovery cases of part 9.3 (a power cut during a download)
   were not tried on the board; they are host-tested.

## OB4b notes

Worker session, 2026-11-26 (DL230): an audit of every path on which
OxiBoot starts the firmware, after the OB4 bench found PRIMASK left set
and a probe on an H743 under a third-party bootloader showed what a
careless hand-over leaves (process stack selected, BASEPRI and PRIMASK
set, FPCA set, its NVIC lines enabled with one pending, PLLs selected, USB
clocked). OxiBoot builds for one family (F4); it has no path into the
ROM loader (the firmware's `platform_embassy::dfu` enters it, on the
state the firmware has). Two paths start the firmware, both through
`jump`: the decision's start, and a DFU wait that ran out with no
download (USB was running).

What `jump` left before, and now (the full contract is the book's
"Hand-over contract"):

| State | Before | Now |
|---|---|---|
| PRIMASK | clear (since DL197) | clear |
| BASEPRI, FAULTMASK, CONTROL | not written (0 in practice: OxiBoot never sets them); `bootload` cleared only SPSEL | 0, written; CONTROL.FPCA cleared |
| FPU | enabled (CPACR), FPCCR as left | CPACR 0, FPCCR at reset (LSPACT 0) |
| NVIC | ICER/ICPR words 0-7 cleared; priorities as embassy set them | the same, cleared after the peripherals; IPR 0-59, SHPR1-3, SHCSR 0 |
| SysTick | CSR 0 | CSR 0, CVR 0, not pending |
| Clocks | HSI selected, PLL, HSE, CSS off; PLLCFGR, I2S PLL as left | also the I2S PLL off, PLLCFGR and PLLI2SCFGR at reset once stopped, HSEBYP cleared |
| Flash | 5 wait states, prefetch and caches on (embassy's), controller as left | 0 wait states once on the HSI, caches off and reset, flags clear, locked |
| Peripheral clocks | **left enabled** (GPIO, USB, PWR, SYSCFG): only the reset lines were pulsed | reset lines pulsed, then the enable registers at reset |
| EXTI | not written (no reset line) | at reset |
| Independent watchdog | **always started** by OxiBoot at /256, reload 0xFFF (about 32 s) | started only when the option bytes start it in hardware |
| Reset flags, backup register 0 | kept | kept (deliberate) |

Findings:

1. **The watchdog.** Part 3 says a watchdog that the option bytes start
   is fed; `watchdog_stretch` started it on every boot. Once started an
   IWDG cannot be stopped, so every firmware started by OxiBoot ran
   under a ~32 s watchdog until its own `Iwdg::start` reprogrammed it,
   and so did the ROM loader the firmware enters (param 1 = 97): a ROM
   session longer than the period ends in a watchdog reset (OB4's item 5
   left the ROM loader within seconds, so the bench did not see it).
   Now gated on `FLASH_OPTCR.WDG_SW`.
2. **Peripheral clocks** stayed enabled after their reset pulse; a reset
   gates them.
3. **Flash latency and caches** stayed at embassy's 168 MHz setting.
   Safe, but not what a reset leaves; the firmware's HAL sets them again.
4. **NVIC words.** A first version of the shared plan computed the word
   count as 240 / 32 = 7 and missed lines 224 to 239; its host test caught
   it. The F405 has 82 lines, so it did not matter there.

The sequence is now data (`oxiboot::handover`): `QUIET` (SysTick off,
every line disabled), the family's plan (`handover::f4::PLAN`), `CLEAR`
(pendings, priorities, FPU). `src/arm.rs` runs it and, in one asm block,
writes VTOR, BASEPRI 0, CONTROL 0 with an ISB, MSP from the firmware's
table, clears FAULTMASK and PRIMASK and branches. An H7 family file (OB6)
reuses both and adds its own plan; the M7 adds cache clean and disable and
the MPU off before `CLEAR`, which this package does not write.

Host tests: the order of the three parts; SysTick first; ICER/ICPR words
0-7 and IPR 0-59 covered; ICSR only clears; the FPU's access last; every
address aligned and in the core's or the peripherals' space, VTOR not in
a plan; each reset line pulsed then released; clocks gated after their
reset; on a model of RM0090's clock rules (a PLL in use cannot stop, its
configuration is written only when stopped, latency drops only on the
HSI, cache reset only with the caches off), the F4 plan run from 168 MHz
on the crystal (HSI on or off) ends with every register it owns at its
reset value and `RCC_CSR` untouched; the watchdog option decoded.

Not verified on a board; the bench check (GEPRC F405, OxiBoot rebuilt
from this branch, firmware in slot A):

1. Param 1 = 1 and a power cycle: the firmware comes up as in OB4 items
   3 and 4 (USB, loop running, boot text `reset: software` and
   `reset: power-on`).
2. Param 1 = 3, then let OxiBoot's DFU wait run out with no download: the
   firmware starts from the DFU path (USB was running) and enumerates.
3. Param 1 = 97: the ROM loader stays on USB for more than 70 s (beyond
   the longest old watchdog period) with no reset.
4. After 1, the firmware's own watchdog still trips (the stuck-loop bench
   test) and the boot text names it.
5. If a probe is ever at hand: at the firmware's reset vector, CONTROL,
   BASEPRI, PRIMASK 0; RCC_CR 0x....83, RCC_CFGR 0, FLASH_ACR 0; NVIC
   ISER0-2 and ISPR0-2 0.

Bench, GEPRC F405, 2026-11-27, by the coordinator (bench GP2): this
branch's OxiBoot installed through the ROM loader (param 1 = 97), then
`main`'s firmware loaded with `dfu-util -a firmware`.

- Step 3 passed: the ROM loader stayed on USB for 73 s with no reset.
- Step 1 passed: a plain reboot (param 1 = 1) came back in about 6 s
  through the DFU wait with `reset: software`. A USB unplug and replug
  (no battery) came back by itself with `reset: power-on` (uptime 27 s
  when read), with no download.
- Step 2 as written does not hold, by design: param 1 = 3 writes `STAY`,
  and the decision table keeps OxiBoot on USB with no timeout (row 2).
  The DFU-wait path ran in step 1's reboot (row 7), which is what step 2
  meant to show. Leaving `STAY` takes a download.
- Step 4 not run (no bench command for a stuck loop); step 5 not run
  (no probe).

## ESP32 family (OB-E1..)

**Why (owner, 2026-11-29).** To show that OxiBoot's contract is not
an STM32 contract, it also runs on the classic ESP32 (ESP-WROOM-32,
Xtensa LX6, 4 MB flash, no native USB). There it **replaces ESP-IDF's
second-stage bootloader** (the owner's choice). The bench board has no
sensors and runs `extras/esp32-sih` (the core in a simulated flight).
Nothing in this section changes the STM32 builds.

**Boot chain.** The mask ROM reads an ESP image from flash `0x1000`,
copies its segments into RAM and jumps to its entry. That image is
OxiBoot. OxiBoot checks the firmware in slot A, loads its RAM segments,
maps its flash segments through the flash cache's MMU and jumps to its
entry. The ROM and its UART download mode (GPIO0 low at reset) are never
touched. They are the recovery path, as the STM32's ROM loader is, and
`espflash` speaks to them. Section 3's table holds unchanged: the ROM
loader row reads "ESP serial protocol on UART0", and OxiBoot's row reads
"UART" where it says USB.

**Flash layout LE1** (`mcu/esp32.toml`). The erase units are listed from
`0x1000`, where the chip boots, so OxiBoot starts at unit 0 as part 5's
rule says. `0x0000..0x1000` is in no unit and is never written. Every
unit after the first is 64 KB: that is the flash cache's page, and the
ROM erases a 64 KB block in one command.

| Unit | Address | Size | Use |
|---|---|---|---|
| 0 | `0x001000` | 60 KB | OxiBoot (an ESP image, loaded by the ROM) |
| 1-58 | `0x010000` | 3712 KB | slot A: the firmware (the same address ESP-IDF's app uses) |
| 59 | `0x3B0000` | 64 KB | spare: OxiBoot's own staging (part 9.4) |
| 60 | `0x3C0000` | 64 KB | board image |
| 61 | `0x3D0000` | 64 KB | boot record |
| 62-63 | `0x3E0000` | 128 KB | parameter slots 0 and 1 (reserved; `esp32-sih` keeps none) |

There is no ESP-IDF partition table. Nothing reads one: the firmware's
place is the layout's slot A, as on the STM32. A firmware that wants
ESP-IDF's partition API is outside this ADR.

**Firmware image.** It keeps part 6's MCUboot container (Decision 7)
unchanged: the header at slot A (`hdr_size` = the table's
`vector_table_align`, `0x100`, room for the identity preview), the
payload, then the protected identity TLVs and the SHA-256 TLV. The
payload is an **ESP app image**: the 24-byte common header (magic
`0xE9`, segment count, flash mode and size, entry point) and its
segments, each an 8-byte header (load address, length) with its data.
The packer (`fwstamp pack` with an ESP32 table) takes the image that
`espflash save-image` writes and **re-lays it** for its place in flash.
The flash cache maps 64 KB pages, so every segment that runs from flash
needs `flash address % 64 KB == load address % 64 KB`. `espflash`
assumes the image starts on a page, but under the header it starts at
`0x10100`. The packer moves those segments and puts padding segments
(load address 0) in the gaps. It drops ESP-IDF's appended digest: the
MCUboot hash covers everything. No new crate and no ELF reader are
needed.

**What `check` accepts** (host-tested, new module `esp`). It takes
everything of part 6's S1 and S2 as it is: the header, the identity
(device id, layout id, minimum OxiBoot), the size, the preview, the
hash, the first word written last. The STM32 vector check is replaced by
a **load plan**:

- the ESP common header's magic, and at most 16 segments;
- each segment is one of four kinds:
  - RAM: inside one of the table's `[[memory]]` RAM regions, which are
    the RAM a firmware may load into. These exclude OxiBoot's own IRAM
    and DRAM and the ROM's data and stacks.
  - IROM: `0x400D0000..0x40400000`.
  - DROM: `0x3F400000..0x3F800000`.
  - padding: load address 0.
  Anything else is refused.
- every mapped segment keeps the page rule, and lies inside slot A;
- the IROM pages and the DROM pages each form one run (the cache maps
  one run per bus);
- the entry point is inside a code segment (IRAM or IROM).

The device id is Espressif's image chip id, `0x000` for the ESP32 (the
same id its own images carry). The chip has no id register, so
`dev_id_register` is left out: the schema allows that now.

**Hand-over** (`src/esp32/`, binary only, `unsafe` inventoried):

1. Turn off the flash-boot watchdogs the ROM armed: the timer group 0
   watchdog and the RTC watchdog. The firmware arms its own; esp-hal
   turns them off at `init` too.
2. Map slot A into the data bus window (`0x3F400000`) through the PRO
   CPU's cache, using the ROM's `mmu_init`, `cache_flash_mmu_set` and
   `Cache_Read_Enable`. The check then reads slot A as a byte slice, as
   it does on the STM32.
3. Run the check. Any refusal stays in OxiBoot, says why on UART0, and
   waits for an update (OB-E2).
4. Copy the RAM segments to their addresses. OxiBoot itself runs from
   IRAM `0x40078000..0x40080000`, the APP CPU's cache block, which is
   unused while that cache is off. Its data and stack are DRAM
   `0x3FFF0000..0x40000000` and the ROM's own stack. Neither is a load
   region.
5. Remap: DROM and IROM runs from their flash pages, every other entry
   invalid, in **both** CPUs' MMU tables. The cache's IRAM0 and DROM0
   masks are cleared for both CPUs. IRAM0 covers `0x40000000..0x40400000`,
   so it holds the code window `0x400D0000`; IROM0 is `0x40800000..`.
   Only the PRO CPU's cache is on. esp-hal turns the APP CPU's cache on
   when it starts that core and relies on the table. The OB-E1 bench
   showed the first build masking IRAM0 by mistake: an IllegalInstruction
   at the firmware's first fetch from flash.
6. Program UART0's divider for the 80 MHz APB clock the firmware runs
   at. ESP-IDF's bootloader leaves it that way, and `esp-println`
   prints through the ROM's `uart_tx_one_char` without setting it.
7. Jump to the entry point on the ROM's stack. The firmware's startup
   code sets its own stack, `VECBASE` and clocks.

The SPI flash read mode and clock are the ones OxiBoot's own image
header asks for: the ROM applies them, and OxiBoot finishes the set-up
as ESP-IDF's bootloader does (table below).

**What ESP-IDF's bootloader sets up, and OxiBoot's answer** (OB-E1
round 3). The source is ESP-IDF v5.3's `bootloader_support`, read for
behaviour, not copied; the read log is in `docs/clean-room-policy.md`.

| ESP-IDF's bootloader | OxiBoot |
|---|---|
| RTC watchdog's flash-boot mode off, then (option) armed again for the app; TIMG0's flash-boot mode off | both off; the firmware arms its own |
| `rtc_clk_init`: the CPU on its bootloader clock, UART divided for that APB | the CPU stays on the ROM's XTAL clock; UART0's divider set for 80 MHz at the jump (esp-hal moves the APB to 80 MHz in `init`). A firmware header asking for 80 MHz (ES7): the CPU on the PLL at 80 MHz just before the jump, as ESP-IDF leaves it, see below |
| RTC interrupts masked and cleared | the same |
| MMU reset for both CPUs, with `APP_CACHE_MMU_IA_CLR` held set while `mmu_init(1)` runs (a hardware-fault work-around) | the same |
| SPI clock and read mode from its own header (the ROM applies them); dummy cycles for that clock (`g_rom_spiflash_dummy_len_plus`, SPI0 `USER1`); clock pad drive 3 at 80 MHz, else 2; CS hold and setup on SPI0 and SPI1 | the clock and mode from its own header too (the ROM applies them); **the ROM's dummy cycles, drive and CS timing kept**. ESP-IDF tunes them for the clock after its PLL switch; OxiBoot stays on the XTAL, where the ROM's "clock div:2" is 20 MHz, and ESP-IDF's values are one cycle too many (round 3 bench: the JEDEC id `0x5E4016` read as `0xBC802C`, one bit late, and every cache read wrong, so the hash failed) |
| QIO/QOUT: its own header stays DIO for the ROM; the chip's QE bit by its JEDEC id (a vendor table), then `esp_rom_spiflash_config_readmode` and the quad pins | OxiBoot's header stays DIO too (round 4 bench: with a QIO header the ROM reads OxiBoot in QIO before any QE bit is set, and it never boots). The **firmware's** ESP header asks for QIO (`espflash save-image -m qio`); OxiBoot checks and copies in DIO, then, just before the jump, sets the QE bit (after a plausible JEDEC id, only that bit, only when clear) and lets the ROM switch, kept only if read-backs through the cache and by the ROM equal the ROM's reads from before; else every register it touched is put back |
| flash size and id to the ROM (`esp_rom_spiflash_config_param`) | the same (needed by OB-E2's writes) |
| app mapping for both CPUs, IRAM0/DROM0 unmasked; only the PRO cache on | the same (round 2) |
| flash unlock (block-protect bits cleared), write protect after | not done: OxiBoot writes no flash in OB-E1; OB-E2 decides |
| eFuse-based flash pins, chip revision and rated clock checks, secure boot, flash encryption, random number setup, brown-out and glitch detectors | not done: the WROOM-32's default pins only; none of the rest is used |

OxiBoot's own header, written by `fwstamp esp-boot`, is DIO at 40 MHz
or slower; the tool refuses a quad mode and 80 MHz there. The firmware's
header chooses QIO and 80 MHz. ESP-IDF's bootloader never changes the
ROM's SPI clock divider on its normal path: the divider (1 for an
80 MHz header, 2 for 40 MHz) is a divider of the APB, and the speed
doubles when `rtc_clk_init` moves the CPU to the PLL (APB 80 MHz); its
dummy cycles (`ESP_ROM_SPIFLASH_DUMMY_LEN_PLUS_*`: 80 MHz 2, 40 MHz 1,
26 and 20 MHz 0, on a base of QIO 3, DIO 1) are for that speed. ES7
(DL363) does the same for a firmware whose header asks for
80 MHz, just before the jump: the BBPLL at 320 MHz from the 40 MHz
crystal (only when the ROM detected 40 MHz), the CPU on it at 80 MHz,
UART0 and the ROM's delay loop following; the flash read back at the
speed the ROM's divider gives there (40 MHz); then the SPI clock equal
to the APB with ESP-IDF's 80 MHz drive and CS timing, read back; then
QIO, read back. At each step the extra dummy cycles are found by the
read-back, not taken from ESP-IDF: none first, up to ESP-IDF's count,
the first that reads back kept. A mismatch puts every register back,
the CPU on the XTAL first, and the 40 MHz path runs. OxiBoot cannot
instead stay on the XTAL with SPI0 pre-set for an 80 MHz APB: the dummy
cycles are for the speed the clock runs at, so every read before the
firmware's PLL switch would be wrong, and nothing could be read back
before the jump.

ES7 on the bench board (flash `0x5E4016`): round 1, with ESP-IDF's extra
cycles, was refused on the PLL, and the restore booted it at DIO 40 MHz
(the fallback works on silicon). The diagnostic build (feature
`esp32-diag`: the clock and SPI registers on the PLL, and a sweep of the
extra cycles through the cache and by the ROM) showed the PLL and the
80 MHz APB right and no extra cycle right at 40 and 80 MHz: ESP-IDF's
are one or two too many there, as round 3 found on the XTAL (with none,
its DIO timing of 28 address bits and two dummy cycles takes as many
clocks as the ROM's 24 and four). Round 2, by read-back: DIO 80 and
QIO 80 both run, extra dummy 0, SPI0's clock `0x80000000`; QIO 80 gives
a core step of 260/686 us on two cores and the paced run at 1000 us
with no overrun, as under ESP-IDF's bootloader (261/682 us). Earlier
bench rounds The bench
showed the difference: DIO 40 MHz gives a 3635 us core step and QIO
80 MHz under ESP-IDF 1246 us. The second bench firmware hung after its
first line with the round-2 OxiBoot (no panic, no reset) and printed its
first report under ESP-IDF's bootloader. The APP CPU's MMU reset without
the work-around is the suspect: that firmware starts the APP core in its
second run, and prints only after all three runs.

**Chip family.** `mcu/esp32.toml` holds `family = "esp32"`, the units,
the layout, the RAM regions, and `[rom_loader] protocol = "esp-serial"`
with `entry = ["boot0"]` (GPIO0 is the ESP32's BOOT0). OxiBoot gets a
feature `xtensa-esp32`. `build.rs` takes the same table path for both
families and writes `chip.rs` the same way. For this family the linker
script it writes is an ESP bootloader's: IRAM and DRAM regions only, no
flash. The binary is `src/esp32/`, chosen by `oxi_family`, beside
`src/f4.rs`. `src/arm.rs` and the STM32 crates are limited to
`target_arch = "arm"`, so the STM32 builds stay byte for byte the same.
OxiBoot's own image is written from its ELF's load segments by
`fwstamp esp-boot`. `espflash save-image` refuses an ELF without ESP-IDF's
app descriptor, which a bootloader has no use for. The image's flash mode
and size bytes (DIO, 40 MHz, 4 MB) are what the ROM reads. The load
plan's refusals reuse `Refusal::Vectors`, and the library's `esp` module
builds only for this family and the tests. A new variant or a split of
`check::image` would have moved the F405 binary (by 3 and 76 bytes). The
record is DL362.

**Reused unchanged:** `decide` (no button, no VBUS, request word in an
RTC register that survives a reset: OB-E2), `bootdata`, the MCUboot
reader, `check`'s identity and header rules, `writer` (OB-E2), `ident`,
`layout`. **New:** `esp` (the image format, the load plan, the packer's
re-layout, all host-tested), `src/esp32/` (the ROM calls, the MMU, the
copy, the jump, the UART), the `esp32` family in `build.rs` and in the
table schema (`FAMILIES`, `ROM_PROTOCOLS`, `dev_id_register` optional).

**Update transport (OB-E2).** The WROOM-32 has no native USB. Updates
travel over UART0 through the board's USB-serial bridge, as a new front
end of part 7's write path ("the upload path is a replaceable layer").
It carries the same regions (firmware, board image, OxiBoot staged) and
the same identity-before-erase rule. The framing is our own: a request
byte, a length and a CRC-32 per block, one acknowledgement per block. No
standard protocol fits. ESP's serial protocol is the ROM's and would let
the host choose addresses, which section 3 forbids. SMP and `mcumgr`
would need a CBOR encoder in OxiBoot. The host side is a small tool in
`tools/`. OxiBoot enters update mode when the request word asks for it
or when no valid firmware exists. It listens for a short window after
reset, which also lets the host catch it after `espflash` resets the
board by DTR and RTS.

**Staged plan.**

| Stage | What | Done when |
|---|---|---|
| OB-E1 | the table, the `esp` module, the packer's ESP mode, `src/esp32/` and the build; OxiBoot boots `esp32-sih` from slot A | the coordinator sees the sih report on COM13 through OxiBoot |
| OB-E2 | the UART front end of the write path and its host tool; the request word | the coordinator updates the firmware over COM13 without `espflash` |
| OB-E3 | the gate: `oxiboot` builds the ESP32 family too (a proposal to the gate owner). **Absorbed by ADR-0049 G4 (2026-12-01, DL371):** feature `mcu-esp32`, target and toolchain from the table's `[[core]]`; 11776 of 61440 B | `gates.sh oxiboot` covers it |

**Not yet confirmed (bench):** that the ROM leaves SPI0 able to serve
the cache without ESP-IDF's extra flash setup; that `esp-hal`'s
clock init works from the XTAL clock the ROM leaves; that the ROM
stack (`0x3FFE1320..0x3FFE3F20`, esp-hal's reservation) is the one the
ROM jumps with. If one fails, OxiBoot says so on UART0 before it jumps,
or the firmware's report does not come. Recovery is always `espflash`
through the ROM.

## H7 family (OB6)

**Why (owner, 2026-12-01).** OxiBoot's H7 side is prepared now, tested
on the host and committed, and benched later on an STM32H743 flight
controller **with a BOOT button**. There OxiBoot is written through the
chip's ROM USB DFU loader at `0x08000000`, with no option-byte write,
and the button is the way back after any failed write, as on the GEPRC
F405. **The Cube Orange is not the target**: its shipped bootloader and
its option bytes are never written (9.2 stage 1 stays as it is, OB7 is
unchanged). More H7 boards may come later (owner, 2026-12-01), so
nothing here names a board or the H743: a new H7 board is a
`boards/*.toml`, a new H7 chip of the same flash family is its MCU table
and one Cargo feature line.

This narrows OB6 of part 11: the H7 build of OxiBoot, without the Cube
installer of 9.2 (that waits for OB7's preconditions) and with an
ECC-fault mark instead of an ECC scrub (below).

**Layout.** Part 5's H7-AB, unchanged (`mcu/stm32h743.toml`; the
geometry in `mcu/family/stm32h7.toml`): bank 1 sector 0 OxiBoot (128 KB,
the build uses 33132 B), sectors 1-5 slot A, 6 the board image, 7 the
boot record; bank 2 slot B and the parameters. H7-AB has no spare sector,
so OxiBoot's own update has no staging region yet: a download to the
`oxiboot` region is refused as "no region" (OB5 for the H7 decides
where it is staged, bank 2 being the natural place). **The firmware's
link follows the layout** (OB3, `oxi_board::layout::firmware_link`):
under OxiBoot its vector table is at `0x08020400`, after the 1024-byte
image header (one vector-table alignment); a board file with `[boot.
interim]` links at `0x08020000` without a header, which is what the Cube
builds today and keeps building.

**Clocks.** The core stays on the HSI at 64 MHz (no PLL, voltage scale
3, the reset value). USB takes HSI48, trimmed by the CRS from the host's
start-of-frame, so OxiBoot measures no crystal and needs none; the board
image's crystal field is not read on the H7. embassy-stm32 writes the
supply setting (PWR_CR3: LDO on RM0433 parts), which can be written once
per power-up; the firmware writes the same value after the jump.

**Flash.** The library names a layout sector as the controller does
(bank, sector within the bank) from the table's sector list, so any
sector count or bank count of the same controller needs no code. A
program is whole 32-byte flash words inside one bank; each word is
eight aligned writes with PG set, then the bank's status is read. The
status rule (`h7_flash::outcome`): busy, protection, sequence and operation
errors fail the write; a corrected single ECC error does not; **a double
ECC error refuses the download**. The program parallelism is x32, as in
embassy-stm32.

**The held word.** The write path holds back an image's first program
unit and writes it last (part 7). On the H7 that unit is a whole flash
word, which cannot be programmed twice, so the whole first 32 bytes wait
in RAM, and the check before sealing reads the header and the hash
through them (`mcuboot::parse_held`, `check::image_held`). The write
path's buffer is two chunks on the H7 (2048 B, DFU blocks stay 1024 B):
the vectors after a 1024-byte header must be in the first check.

**The ECC-fault mark.** A power cut while a word is programmed can
leave a word that does not read back; reading it is a double ECC error,
which the H7 delivers as a bus fault. OxiBoot's fault handler reads both
banks' status and fail-address registers, adds the region the address
falls in (board image, slot A) to a mark in RTC backup register 1 and
resets. The next start skips that region: the chip's defaults instead of
the board image, no firmware (so USB DFU with no timeout) instead of
slot A. A download that rewrites the region clears its bit. Bits add up,
so two damaged regions cannot make the chip alternate between them. A
fault anywhere else (OxiBoot's own code) only resets. This replaces the
"ECC scrub" of part 11's OB6 row: OxiBoot does not erase on its own; the
user's next download repairs the region, as a cut download does on the
F405.

**Hand-over.** `handover::h7::PLAN` between the core's steps (`handover::QUIET`,
`CLEAR`, unchanged): both caches off first (OxiBoot never turns the data
cache on, so there is no dirty line to clean; the instruction cache is
invalidated), then only the peripherals OxiBoot used (USB OTG FS, GPIO
A..K, CRS, SYSCFG) pulsed through their reset lines and unclocked, backup
access off, the core back on the HSI with HSI48 off and the USB kernel
clock deselected, flash at its reset latency with both banks locked.
Kept on purpose: the reset flags, PWR_CR3, the RTC's bus clock.
`arm.rs` then sets VTOR to the firmware's table and branches, as on the
F4.

**The F405 does not move.** The F405 OxiBoot is byte-identical before
and after this package (sha256 of the `objcopy` binary `903a9a66...`,
30160 B). Two measures keep it so: the H7-only code is behind
`cfg(oxi_family = "stm32h7")` (and the tests), and `parse_held` is
behind the `oxi-board` feature `held-word`, which the H7 feature turns on
and the F4 build leaves off: giving the parser's private helpers a
second caller changed their inlining and moved the F405 binary by 4 B,
even with `parse_with` untouched (the same reason as `bringup`). The
held-word walk is therefore a second copy of the parser's TLV walk, held
to the first by a test.

**Fitting another H7.**

| Chip family (reference manual) | Flash controller (metapac) | What OxiBoot needs |
|---|---|---|
| H742, H743, H750, H753 (RM0433) | `flash_h7` | its MCU table with `[flash]` and `[boot_layout]`, one `mcu-<chip>` line in `crates/oxiboot/Cargo.toml` |
| H723, H725, H730, H733, H735 (RM0468) | `flash_h7` | the same (one bank: the sector list says so) |
| H745, H747, H755, H757 (RM0399, two cores) | `flash_h7` | the same, plus the supply: these parts have an SMPS, and embassy-stm32 writes PWR_CR3 from its configuration, which OxiBoot must then take from the table's `[power]` (an LDO write on a board wired for the SMPS is wrong, and the register is written once per power-up); and the M4's boot address (ADR-0033) |
| H7A3, H7B0, H7B3 (RM0455) | `flash_h7ab` | a second flash variant in `h7`: 8 KB sectors, 128 per bank, a 16-byte word, a wider sector field |
| H750 with 128 KB | `flash_h7` | no room for OxiBoot and a slot in one sector: a layout in external flash, not planned |

**Not verified** (RM0433, AN2606 and DS12110 not opened in this
package; the register offsets and bit positions are stm32-metapac
21.0.0's, everything else as RM0433 describes it from the author's
reading):

1. The reset values the plan restores: FLASH_ACR `0x37`, FLASH_CRx
   `0x31`; RCC_CR with only the HSI on; voltage scale 3 at reset.
2. A double ECC error on a read is a bus fault (taken as HardFault, the
   BusFault handler being off), with DBECCERR and the fail address set by
   the read; FARx counts flash words within the bank (bits 14:0).
3. OPTSR bit 4 set means IWDG1 under software control (metapac names the
   field `iwdg1_hw`; the sense is to be read on the bench, read-only,
   before relying on it).
4. The RTC's bus clock and the backup registers after RTCAPBEN and DBP;
   the firmware's request word survives embassy-stm32's start-up.
5. USB OTG FS on HSI48 with the CRS and no crystal, and enumeration at
   64 MHz on the HSI.
6. The ROM loader's DfuSe writes sector 0 with BOOT0 held, and the
   option bytes as shipped (`BOOT_ADD0` at the flash, no write
   protection, read protection level 0) let OxiBoot start there.
7. The sector erase time (the IWDG stretch, 32 s, and the DFU poll).
8. The Cortex-M7's DWT needs its lock access register written.

**Staged plan (bench, a BOOT-button H743 board; none run).** Every step
is the coordinator's, with the owner's word for each write. The way back
at every step is the BOOT button: held at power-up, the ROM loader
starts, whatever the flash holds.

| Step | Action | Pass | Way back |
|---|---|---|---|
| H7-B0 | Read only, through the ROM loader (BOOT held): device id `0x450`, the option bytes read out (RDP 0, no write protection, `BOOT_ADD0`, IWDG1 bit), the flash content saved | the values match the "not verified" list (items 3, 6) | nothing written |
| H7-B1 | Through the ROM loader: OxiBoot to `0x08000000` | dfu-util's read-back matches | BOOT, write again |
| H7-B2 | Power up without BOOT, no firmware, no board image | OxiBoot enumerates (WinUSB, the identity string), stays in DFU with no timeout (item 5) | BOOT |
| H7-B3 | Download a board image (alt 1) | read back through the ROM loader; after a reset OxiBoot blinks the board image's LED | BOOT |
| H7-B4 | Download an H7 firmware packed for H7-AB under OxiBoot (vectors at `0x08020400`, no `[boot.interim]` in its board file) | the firmware starts: VTOR, caches off, PRIMASK clear, the RCC enables as at reset (read from the firmware); its own USB enumerates; PWR_CR3 accepted | BOOT |
| H7-B5 | Request word: "reboot to bootloader" from the firmware; the trial mark | OxiBoot stays; the trial word cleared by the firmware | BOOT |
| H7-B6 | Pull USB in the middle of a firmware download, then power up | OxiBoot in DFU; if a torn word was read, RTC backup register 1 holds the mark and the start skipped slot A; a new download clears it (item 2) | BOOT |
| H7-B7 | Time a sector erase (DFU timestamps) | under the IWDG stretch and the host's poll limit (item 7) | - |

**First bench (2026-12-01, Holybro Kakute H7 v1.5, `boards/kakute-h7.toml`).**
The board came with Betaflight; its CLI command `bl rom` started the ROM
loader without the button. H7-B0: device `0x450`, `FLASH_OPTSR_CUR`
`0x0BD6AAF0` (RDP level 0, IWDG1 started by software, no SECURITY, no
bank swap), no write protection (`WPSN` `0xFF`), no PCROP or secure area,
`BOOT_ADD0` `0x0800`, `BOOT_ADD1` `0x1FF0`: items 3 and 6 as expected.
H7-B1: OxiBoot (33 KB) written at `0x08000000`, read back identical, 10 s
with the sector erase. H7-B2 first failed: no USB device at all. A
bench-only build that wrote a flash word per stage, logged `RCC_RSR` per
start and stored the panic location showed a reset loop (software reset,
no watchdog) from a panic in `embassy_stm32::init`: `rcc/h.rs`
`assert!(apb1 <= pclk_max)`. The clock configuration left the four APB
prescalers at 1, so the 64 MHz HSI exceeded the 50 MHz APB limit of voltage
scale 3. Fixed by halving them (`stm32h7_usb::config`); the hand-over plan
already returns the prescalers to their reset values. After the fix,
started from the ROM loader's leave: OxiBoot enumerated
(`OxiBoot 0.1.0 dev=450 layout=H7-AB-87260e7e board=-`, WinUSB, alts
firmware, board, oxiboot), and stayed in DFU with no firmware (item 5).
H7-B3: the board image (353 B) downloaded on alt 1; OxiBoot has no upload,
so it was not read back. H7-B4: the Kakute firmware packed for H7-AB
downloaded on alt 0 in 7 s; the firmware started from slot A (`firmware crc
ok; H7-AB slot A`), its own USB enumerated, loop max 74 us, 0 overruns.
Not yet run: H7-B2 from a real power-up, B5, B6, B7. The bench-only build
was not committed.

What "working" means here is 9.3's list on this board. Nothing in this
plan writes option bytes or touches any board's shipped bootloader.

## Sources

- PX4-Autopilot, read locally for behaviour and numbers (read log in
  `docs/clean-room-policy.md`).
- `embassy-usb` 0.6.0 `src/class/dfu/` from the local cargo registry
  (MIT OR Apache-2.0): confirmed.
- OB2: `embassy-usb` 0.6.0 (`dfu_mode`, `msos`, the builder) and
  `embassy-stm32` 0.6.0 with `stm32-metapac` 21.0.0 (flash, clocks, GPIO,
  USB OTG, register names), their APIs read from the local registry;
  RM0090, AN2606 and DS8626 still not opened.
- `embassy-boot` 0.7.0, `embassy-boot-stm32` 0.8.0 and `embassy-usb-dfu`
  0.3.0: not in the local registry; read from docs.rs and the embassy
  repository's README. The docs.rs builds of `embassy-boot-stm32` and
  `embassy-usb-dfu` had failed, so their API (the jump, VTOR, linker
  symbols, whether `embassy-usb-dfu` writes through `FirmwareUpdater`, F4
  support, mixed sectors) is **not confirmed**; the exact revert trigger
  and the signed payload format are not confirmed either.
- Not read in this session, written from general knowledge and to
  confirm before OB1: the UF2 specification (block layout, family ids),
  MCUboot's design documentation (header and TLV layout, trailer, swap
  types, `imgtool`, SMP), IETF SUIT, the airborne loadable-software
  practice; every flash and RAM cost in section 7. Reading MCUboot's
  documentation (Apache-2.0) for the format is a spec read and gets a
  read-log row; its code is not read.
- Not read in this session and to confirm: ST AN2606 (ROM loader entry
  and HSE detection on F405, H743 system memory address), RM0433
  (`BOOT_ADD0` granularity and power safety of option-byte programming,
  H7 sector erase time), Bitcraze's documentation of the Crazyflie's
  ROM-loader entry.
