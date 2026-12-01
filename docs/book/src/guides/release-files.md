<!-- SPDX-License-Identifier: BSD-3-Clause -->
# Release files and board pages

Each board gets two kinds of file (DL-new): one **without the bootloader**,
for a board that already has one, and one **with the bootloader**, written
from flash address 0, for a board that has none yet. Many boards (the
Cube Orange among them) have no BOOT button, so a first install cannot
always go through the chip's ROM loader by hand.

```text
bash tools/release.sh [board...]   # every boards/*.toml by default
perl tools/release/site.pl         # site/boards/<uid>.html and index.html
```

Nothing is flashed and no port is opened. The built files stay in
`target/release/<uid>/` and are never committed; the generated pages are,
and their download links point into `target/release/` of the same
checkout (the site is local and is not deployed).

## What the script makes

Everything comes from the board file, its MCU table and the build
outputs (`tools/fw-build.sh`'s `memory.x`, `fwstamp`'s report); no board
or chip is named in the scripts.

| File | Made when | Contents |
|---|---|---|
| `oxipilot-<uid>.bin` | always, if the firmware builds | under OxiBoot: the packed slot-A image (`fwstamp pack`, header and firmware); under a shipped bootloader (`[boot.interim]`): the raw image that bootloader programs, firmware and board image, as `cube-flash.sh` loads it; otherwise the stamped firmware at its link address (`board.app_offset`) |
| `oxipilot-<uid>.apj` | `[boot.interim]` with an upload format | `fwstamp apj`, for OxiDeck or the shipped bootloader's uploader |
| `oxipilot-<uid>-board.oxb` | under OxiBoot | the board image, OxiBoot's `board` DFU region |
| `oxipilot-<uid>-with-bl.bin`, `.hex` | the board is on its MCU's `[boot_layout]` (no `[boot.interim]`, no `board.app_offset`) and OxiBoot has an `mcu-<mcu>` feature | OxiBoot for the chip family, the board image and the packed firmware, each at its layout address; the `.bin` starts at OxiBoot's address and fills the gaps with 0xFF, the `.hex` carries only the three parts |
| `manifest.json` | always | version, commit, chip, flash size, bootloader, addresses, sizes, CRC-32s, and the reason for a missing file |

Where no with-bl file can be made, the manifest and the page say why, and
no such file is written: a board still on its shipped bootloader waits
for OxiBoot's installer for it (ADR-0042 OB7); a board that keeps its
maker's bootloader (`board.app_offset`) is not on the layout; a chip
without a layout or without an OxiBoot build has none. A board whose MCU
has no firmware feature yet (`fw-build.sh` exit 3) gets a manifest and a
page that say "not built".

The CRC is CRC-32 as zip and 7-Zip print it. The scripts are
`tools/release.sh` (the loop), `tools/release/image.pl` (merge, Intel
HEX, CRC) and `tools/release/site.pl` (the pages).

## Which file a user needs

- **The board already has a bootloader** (OxiBoot, the one it shipped
  with, or the maker's): the file without the bootloader, through
  OxiDeck.
- **A BOOT button or pads**: the with-bl file from address 0 through the
  chip's ROM DFU loader.
- **No button, like the Cube**: the with-bl file through SWD, or later
  through OxiBoot's installer (ADR-0042 OB6/OB7).

## Not verified

No release file has been loaded on a board, and no with-bl image (OxiBoot,
board image and firmware in one file) has been written to any board yet:
OxiBoot was installed on its own through the ROM loader and the firmware
loaded over its DFU (ADR-0042 OB4, OB6). Each page also shows the board's
row of `docs/hardware-status.md`.
