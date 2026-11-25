# Boot layout and image format

The data side of OxiBoot, the project's own bootloader (ADR-0042): where
each thing lives in flash, what the tables say about the chip and the
board, and the format a firmware is packed in. Built in package OB1;
OxiBoot itself (OB2) reads it, see [OxiBoot, the bootloader](../subsystems/oxiboot.md);
the firmware does not read any of it yet (OB3). This page is enough to
follow the design without the code.

The chain is: the chip's ROM loader (first install, recovery), then
OxiBoot, then the firmware. Facts of the chip are in `mcu/*.toml`, facts
of the board in `boards/*.toml`; the firmware never branches on a chip or
board name.

## Chip facts (`mcu/*.toml`)

| Field | Meaning | F405 | H743 |
|---|---|---|---|
| `[mcu] dev_id` | `DEV_ID` the chip reports (DBGMCU IDCODE bits 11:0) | `0x413` | `0x450` |
| `[mcu] dev_id_register` | address of that register | `0xE0042000` | `0x5C001000` |
| `[rom_loader] address` | start of the system memory holding the ROM loader | `0x1FFF0000` | `0x1FF00000` |
| `[rom_loader] protocol` | its protocol over USB; known: `dfuse` | `dfuse` | `dfuse` |
| `[rom_loader] entry` | ways in: `boot0` (pin), `jump` (from software), `boot_add` (option bytes) | `boot0`, `jump` | `boot0`, `jump`, `boot_add` |
| `[flash] sectors` | every erase sector, `origin` and `length`; `bank` on multi-bank chips | 12 (16/64/128 KB) | 16 x 128 KB, banks 1 and 2 (family file) |
| `[flash] program_bytes` | smallest program unit | 4 | 32 |
| `[flash] erase_ms_max` | longest sector erase (datasheet maximum) | 2000 | not read yet |
| `[flash] ecc`, `rww_banks` | error correction; banks readable while another is written | no, 1 | yes, 2 |
| `[boot_layout]` | the layout below, every region as sector numbers | L1 | H7-AB |
| `[periph.usb_otg_fs] vbus` | the chip's own VBUS sense pin, OxiBoot's default when the board names none | `PA9` | - |

Every value is marked `verified = false` until it is compared with ST's
documents (AN2606, RM0090, RM0433); the source of each is in the file's
comments.

### `[boot_layout]`

| Key | Meaning |
|---|---|
| `name` | short name (1-16 characters); part of the layout id |
| `oxiboot` | OxiBoot's region; must start at sector 0 (the chip boots there) |
| `slot_a` | the firmware slot the firmware runs from |
| `slot_b` | optional second slot; at least slot A plus one sector (MCUboot's swap with rollback) |
| `board_image` | the board image's sector |
| `boot_record` | OxiBoot's state (swap progress, from OB8; unused in L1 so far: the request word is in RTC backup register 0) |
| `params` | the two parameter slots, slot 0 first; left out when the chip has a `[param_store]` (it is used instead) |
| `spare` | sectors deliberately left free |

boardlint (through `oxi_board::layout::resolve`) refuses a layout where a
sector does not exist, a region's sectors do not follow each other, two
regions share a sector, a parameter sector is inside a slot, OxiBoot is
not at sector 0, slot A is off the vector table's alignment, slot B is too
small for a swap, or a sector is in no region and not `spare`.

The **layout id** is the CRC-32 of the name and every region's name,
origin and length, in the order oxiboot, slot A, slot B, board image,
boot record, parameter slots, spare. A firmware carries
it; OxiBoot and the host tool refuse a firmware packed for another layout.

### The two layouts as resolved

STM32F405, layout **L1** (one slot; id `0x570B8902`):

| Region | Sectors | Address | Size |
|---|---|---|---|
| oxiboot | 0-1 | `0x08000000` | 32 KB |
| board_image | 2 | `0x08008000` | 16 KB |
| boot_record | 3 | `0x0800C000` | 16 KB |
| slot_a | 4-8 | `0x08010000` | 576 KB |
| params[1] | 9 | `0x080A0000` | 128 KB |
| params[0] | 10 | `0x080C0000` | 128 KB |
| spare | 11 | `0x080E0000` | 128 KB |

The parameter slots are the existing `[param_store]` (ADR-0034,
unchanged). Since OB3 the firmware links in slot A
(`oxi_board::layout::firmware_link`): its vector table at `0x08010200`,
after the 512-byte header, and it reads the board image from sector 2.
A board with `board.app_offset` (the Crazyflie) is not on the layout and
keeps the old places (`0x08004000`, sector 11).

STM32H743, layout **H7-AB** (two slots; id `0x87260E7E`):

| Region | Sectors | Address | Size |
|---|---|---|---|
| oxiboot | bank 1, 0 | `0x08000000` | 128 KB |
| slot_a | bank 1, 1-5 | `0x08020000` | 640 KB |
| board_image | bank 1, 6 | `0x080C0000` | 128 KB |
| boot_record | bank 1, 7 | `0x080E0000` | 128 KB |
| slot_b | bank 2, 0-5 | `0x08100000` | 768 KB |
| params[1] | bank 2, 6 | `0x081C0000` | 128 KB |
| params[0] | bank 2, 7 | `0x081E0000` | 128 KB |

Slot A is where the firmware runs under the Cube's shipped bootloader too,
so its link does not change between the two stages. The parameters are in
`[boot_layout] params`, not a `[param_store]`: the firmware's build script
turns a `[param_store]` into a flash store, and the Cube keeps its
parameters in RAM until a later package.

## Board facts (`[boot]` in `boards/*.toml`)

| Key | Meaning | Default |
|---|---|---|
| `rom_entry` | how the ROM loader is entered on this board: `button`, `pads`, `coprocessor`, `none` (required) | - |
| `led` | OxiBoot's LED pin | `board.led` |
| `led_active_low` | the LED lights when low | `board.led_active_low` |
| `button` | a pin held at reset to stay in OxiBoot | none |
| `button_level` | `low` or `high` when pressed (required with `button`) | - |
| `vbus` | USB VBUS sense pin | the chip's own OTG pin |
| `wait_ms` | wait for the host with USB power, at most 60000 | OxiBoot's 5000 (Decision 4) |
| `[boot.interim]` | the board still runs under the bootloader it shipped with | absent |

`[boot.interim]` (the Cube's stage 1, ADR-0042 part 9.2): `loader`
(`ardupilot`), `board_id` (its upload file's board id, 140: the Cube Orange's, DL210), `stay_register`
(`rtc_bkp0`, RTC backup register 0), `stay_value` (`0xB0070001`, "stay on
USB"), `params` (`ram`). The firmware then links at slot A's start
with no image header (where that bootloader jumps) and writes the stay
value for "reboot to bootloader"; `board.app_offset` is refused next to
it (OB3). Stage 2 deletes it.

The `[boot]` pins are OxiBoot's, used before the firmware runs: boardlint
checks that they are pins of the MCU table, not whether the firmware also
uses them (the LED is the same pin).

Today: GEPRC F405 `rom_entry = "button"`; the example F405 `pads` with
`wait_ms = 3000`; the Cube Orange `none` with its interim.

### In the board image

`[boot]` travels as a separate block after the base image and its S1
block (if any), in the S1 block's form (`oxi_board::image::boot`):

```text
"OXBT"  u16 version = 1  u16 length   records...   CRC-32 of the block
record 1 (8 bytes):  rom_entry, led pin, led flags (bit 0 active low),
                     button pin, button level (0 low, 1 high, 0xFF none),
                     vbus pin, wait_ms u16 (0xFFFF: OxiBoot's default)
record 2 (12 bytes, interim only): loader, stay register, params, 0,
                     board_id u32, stay_value u32
```

Pins are the board image's pin byte (`(port - 'A') << 4 | number`,
`0xFF` none). A board without `[boot]` has no block, so its image is byte
for byte what it was (the golden test of the F405 images builds them
without `[boot]` and compares). With `[boot]` the image is the same bytes
followed by the block (22 bytes on the GEPRC, 36 on the Cube); the
firmware's decoders stop before it.

## Firmware image format

MCUboot's image format (ADR-0042 Decision 7), written from its published
design document, not its code. All fields little endian.

```text
offset 0          header, 32 bytes
offset 32         identity preview: a copy of the protected TLV area
then              zero padding up to hdr_size
offset hdr_size   the firmware, img_size bytes (its 16-byte stamp inside)
then              protected TLV area: info 0x6908, our identity TLVs
then              TLV area: info 0x6907, SHA-256 [, key hash, ED25519]
```

### Header

| Offset | Field | Value written |
|---|---|---|
| 0 | `ih_magic` u32 | `0x96F3B83D` |
| 4 | `ih_load_addr` u32 | the layout's slot A (no `RAM_LOAD` flag, so MCUboot readers ignore it) |
| 8 | `ih_hdr_size` u16 | the vector table's alignment: `0x200` (F405), `0x400` (H743) |
| 10 | `ih_protect_tlv_size` u16 | the protected area, its 4-byte info included (0: none) |
| 12 | `ih_img_size` u32 | the firmware's length, header not included |
| 16 | `ih_flags` u32 | 0 |
| 20 | `ih_ver` | `major` u8, `minor` u8, `revision` u16, `build` u32 |
| 28 | `_pad1` u32 | 0 |

**Identity preview** (OB2, DL130). The packer writes a byte-for-byte copy
of the protected TLV area (info header included) at offset 32, inside
the header's padding. MCUboot's design only says the header is padded
to `ih_hdr_size`, so a standard reader ignores the copy; the SHA-256
covers it. OxiBoot receives an image as a stream and must refuse a
foreign one before it erases anything, but the protected TLVs arrive
last: it reads the preview from the first block
(`oxi_board::fwstamp::mcuboot::preview`) and, after the download, checks
that the copy and the real area are the same bytes (`preview_matches`).
An image without a preview (packed by another tool) is refused by
OxiBoot.

**First word last.** OxiBoot writes everything but the magic, checks the
image in flash with `parse_unsealed` (the first four bytes taken to be
the magic), and writes the magic last, so a cut download never reads as
an image.

A TLV is `type` u16, `length` u16 (data only), data. An area starts with
an info header: magic u16 and the area's total length including the info.

### TLVs

| Type | Name | Area | Data |
|---|---|---|---|
| `0x00A0` | device id | protected | u32: `[mcu] dev_id` |
| `0x00A1` | layout id | protected | u32: the layout id above |
| `0x00A2` | board class | protected | u32: 0 = any board of the chip |
| `0x00A3` | vehicle classes | protected | u32 bit set: bit 0 copter, 1 plane, 2 vtol, 3 rover, 4 boat |
| `0x00A4` | minimum OxiBoot | protected | u32: `major << 24 \| minor << 16 \| revision` (optional) |
| `0x0010` | SHA-256 | unprotected | 32 bytes over header, padding, firmware and the whole protected area |
| `0x0001` | key hash | unprotected | 32 bytes: SHA-256 of the signing public key |
| `0x0024` | ED25519 | unprotected | 64 bytes: signature of the 32-byte SHA-256 |

`0x00A0`-`0x00FF` is the range MCUboot's design reserves for vendors. A
reader skips a TLV type it does not know (a later firmware may carry
more) and refuses one of ours that appears twice. The key hash and the
signature come together or not at all; their format is fixed now and
they are read, but nothing verifies a signature yet (ADR-0042 S5, OB9),
and the packer signs nothing.

### Example

`fwstamp pack --mcu mcu/stm32f405.toml --version 0.4.0+7 --vehicles copter`
on a 4096-byte firmware gives a 4684-byte image. Its header:

```text
3d b8 f3 96  00 00 01 08  00 02 24 00  00 10 00 00
00 00 00 00  00 04 00 00  07 00 00 00  00 00 00 00
```

magic; load `0x08010000`; header `0x200`; protected area 36 bytes;
firmware 4096 bytes; flags 0; version 0.4.0+7. The next 36 bytes (offset
`0x20`) are the identity preview, the same bytes as the protected area
after the firmware, at `0x1200`:

```text
08 69 24 00                       protected info, 36 bytes
a0 00 04 00  13 04 00 00          device id 0x413
a1 00 04 00  02 89 0b 57          layout id 0x570B8902
a2 00 04 00  00 00 00 00          board class: any
a3 00 04 00  01 00 00 00          vehicles: copter
07 69 28 00                       TLV info, 40 bytes
10 00 20 00  b9 2b 77 fe ...      SHA-256 (32 bytes)
```

### Tools

- `fwstamp <firmware.bin>`: fills the 16-byte stamp in place, as before
  (format 1).
- `fwstamp pack --mcu <table> [--version V] [--vehicles LIST]
  [--board-class N] [--min-oxiboot V] <firmware.bin> <out.img>`: stamps
  the firmware (in memory) and packs it (format 2). Refuses a chip with
  no `[boot_layout]` or `dev_id`, and a firmware that does not fit slot A.
- `fwstamp show <file>`: reads either format and prints its fields; for a
  packed image also the inner stamp's check.

In code: `oxi_board::fwstamp::mcuboot::{pack, parse, parse_unsealed,
preview, preview_matches}` (all but `pack` are `no_std` and allocate
nothing, for OxiBoot), `oxi_board::fwstamp::format`
tells the two formats apart, `oxi_board::sha256` is the hash (written
from FIPS 180-4, so the firmware's dependencies do not change).

The USB identities (`oxi_board::usb_id::OXIBOOT`, `FIRMWARE`) are
placeholders marked `assigned: false`: not yet assigned by a registry,
and nothing uses them on a device.

Not tried: reading a packed image with MCUboot's own `imgtool` (it is
not installed on the machine OB1 was built on).
