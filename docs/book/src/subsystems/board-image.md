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

## Serial ports: what a port can do, what the user chose (ADR-0014)

The board file describes each UART physically - which pins reach a pad,
`rx_inverted` (a hardware inverter on the RX pad, as for SBUS) and the
silkscreen `label` - and the MCU table says whether the MCU's UART can
invert by itself (`uart_invert`; STM32F4 cannot). One rule,
`oxi_board::ports::check`, decides what fits:

| Function | Needs |
|---|---|
| MAVLink 2, UBX | TX and RX, a normal RX |
| CRSF | a normal RX (TX optional, for telemetry) |
| SBUS | an inverted RX: an inverter pad, or an MCU that inverts |
| SmartAudio | TX only (one wire) |

The board's `default` is only a suggestion. The user's choice is the
parameter `SERn_FUNC` for UART n (-1 board default, 0 none, 1 MAVLink 2,
2 CRSF, 3 SBUS, 4 UBX, 5 SmartAudio), stored in flash and applied at the
next boot. At boot the firmware checks it against the port; an unfit
choice leaves the port off with the reason in STATUSTEXT (for example
`port 6: sbus needs an inverted RX`), and a function claimed twice runs on
the first port only. The firmware publishes what each port can carry as
read-only `SERn_ALLOW` parameters (a bit per function code), so the ground
station offers only those - no copy of the board file needed.
`boardlint` applies the same rule to the board's defaults. Board image
version 2 carries the flags.
