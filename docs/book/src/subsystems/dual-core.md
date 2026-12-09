<!-- SPDX-License-Identifier: BSD-3-Clause -->
# Two cores: the Cube Orange+ (STM32H757)

The Cube Orange+ carries an STM32H757: a Cortex-M7 at 480 MHz and a
Cortex-M4 at 240 MHz in one chip, with separate flash banks and RAM. It
is the project's first two-core board. This page explains how the two
images are built, started and connected. The plan behind it is ADR-0031
(stages P7 and P8). The board-file side is in
[Task placement](board-image.md#task-placement-placement).

## Who runs what

| Core | Image | Runs |
|---|---|---|
| M7 | `crates/firmware` (feature `mcu-stm32h757`, built by `tools/fw-build.sh`) | the control loop and every task not placed elsewhere: IMU, barometers, the compass's frame (`mag_frame`: `MAG_ROT`, the board's mounting), RC, outputs, MAVLink over USB, the log |
| M4 | `crates/firmware-m4` (its own manifest, `OXI_BOARD` names the board) | the tasks the board's `[placement]` gives it: today `gnss` (P8b) and `mag`, the I2C compass on I2C4 (P8c) |

The control loop stays on the M7 (`control = "m7"`). The M4 takes slow
I/O whose readers can wait milliseconds. The GNSS task came first: it
needs one UART and no interrupt, and it publishes three small topics
(DL459). The compass came second: I2C4 carries nothing else, and the
control step reads its topic the way it reads the GNSS fix. The M4
publishes the compass's readings in the chip's frame; the M7 turns them
into the body frame, because the parameters live on the M7
(board-image page, "GNSS and compass on the M4").

The barometers stay on the M7. `baro0` shares SPI4 with the IMUs, and one
bus cannot be driven from both cores without a lock between them. The
placement lint refuses such a placement ("a bus is driven from one
core").

## Memory map

| Address | What |
|---|---|
| `0x0800_0000` | the shipped bootloader (kept, never written) |
| `0x0802_0000` | the M7 image (`app_offset`) |
| `0x0810_0000` | the M4 image (flash bank 2) |
| `0x3800_0000` | `[shared]`, SRAM4: the first 1 KB is the HAL's (`hal_bytes`), the bus region follows |

The HAL's kilobyte holds the following:
- embassy's `SharedData`;
- the M4's alive word (`0x3800_0100`) and its state (`0x3800_0104`);
- the M7's core time (`0x3800_0108`);
- the M7's ready word (`0x3800_0114`).

The bus region starts at `0x3800_0400`. Its layout comes from the
placement, and both images carry the layout's hash (ADR-0031 P6).

## Start-up

1. The bootloader starts the M7 image. The option bit `BCM4` is clear,
   so the M4 waits at reset.
2. The M7 runs `init_primary`, sets the clocks and the direct SMPS
   supply, and formats the bus region.
3. If bank 2 holds a vector table, the M7 releases the M4
   (`RCC_GCR.BOOT_C2`).
4. The M4 runs `init_secondary` and waits for the M7's ready word. That
   word says the pins are set up and the region is formatted.
5. The M4 attaches to the region and spawns its tasks.

An M4 that never starts does not stop the M7. The GNSS topics stay
empty, so the core sees no fix and prearm says so. The `m4` line of the
board's status text says whether the M4 was released and is alive
(`m4 released alive N run shm ok`).

## Time

Only the M7 has the control step's clock. Each step, the M7 writes its
step time into the HAL's kilobyte. The M4 stamps its samples with that
time, so a GNSS fix or a compass sample carries the same time base as the IMU sample the
step reads.

## Building and loading on the bench

```
bash tools/bench/cube-flash.sh --board cube-orange-plus --features bench-rescue --pack-only
```

For a two-core MCU (more than one `[[core]]` in `mcu/<mcu>.toml`), the
script also builds `crates/firmware-m4`. Then `tools/bench/dual-pack.py`
puts its image at `0x0810_0000` in the same upload and rewrites the CRC.
The upload goes through the shipped bootloader. Neither the bootloader
nor the option bytes are written.

`bench-rescue` is a bench feature, not a flight feature. A fault, a
panic or a watchdog reset returns to the bootloader, so a board that
cannot be unplugged can still be loaded again.

## Not done yet

- The HSEM doorbell: readers poll the topics today.
- The M4's own data in SRAM1-3 (it is in SRAM4 today).
- A release packer that carries both images.
- The link and the log on the M4.
- The compass's readings reach the step through the M7's 5 ms poll of
  `mag_raw` (the doorbell would end it).
- A "live" flag that goes stale when the M4 stops (today it stays set).

Bench records: `docs/bench/cube-orange.md`, ids `CP1` to `CP8`.
