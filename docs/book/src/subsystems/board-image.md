# Board definition and board image

Crate: `oxi-board` (Apache-2.0), tool `boardlint`. Plan §5.3, ADR-0008.

One firmware binary runs on every supported board. A board is described
once, as data:

1. **Board TOML** (`boards/*.toml`): buses with pins, UARTs and their
   roles, sensors (driver, bus, chip select or address, rotation),
   outputs (timer, channel, protocol), crystal frequency.
2. **MCU capability table** (`mcu/stm32f405.toml`): which pin can do what
   (alternate functions, timers, DMA), from the datasheet. Entries are
   `verified = false` until confirmed on hardware.
3. **Driver manifest** (`crates/drivers/manifest.toml`): which drivers
   exist, on which bus, in which tier.

`boardlint` checks a board against the MCU table and the manifest
(pin conflicts, a pin that cannot do the function, unknown drivers) and
writes a **board image** (`OXB1`, CRC-32) that is flashed to sector 11.
At boot the platform layer configures GPIO, SPI, I2C and clocks from the
image; Embassy is used for clocks, time and USB only.

Adding a board is one TOML file, no code change and no rebuild - as long
as its drivers are in the binary. When the driver set outgrows Tier 0
flash, plan Phase 2 foresees custom builds (Betaflight moved to per-board
builds for the same reason).

The reference board file `boards/geprc-f405-hd.toml` documents where its
pin assignments came from.
