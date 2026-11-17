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
pin assignments came from. Adding a board step by step: [Add a board](../guides/add-board.md).

## IMU axes and `rotation`

A sensor's `rotation` is its mounting with Betaflight's names and
meaning (`sensor_align_e`; Betaflight's `CW180_DEG` is our `cw180`), in
the chip's own frame: right-handed, z out of the package top, so x
forward, y left, z up. For a chip vector `(x, y, z)`
(`oxi_board::image::mount_rotation`, one host test per code against
Betaflight's table):

| `rotation` | code | Betaflight | result |
|---|---|---|---|
| `cw0` (default) | 0 | `CW0_DEG` | `( x,  y,  z)` |
| `cw90` | 1 | `CW90_DEG` | `( y, -x,  z)` |
| `cw180` | 2 | `CW180_DEG` | `(-x, -y,  z)` |
| `cw270` | 3 | `CW270_DEG` | `(-y,  x,  z)` |
| `cw0_flip` | 4 | `CW0_DEG_FLIP` | `(-x,  y, -z)` |
| `cw90_flip` | 5 | `CW90_DEG_FLIP` | `( y,  x, -z)` |
| `cw180_flip` | 6 | `CW180_DEG_FLIP` | `( x, -y, -z)` |
| `cw270_flip` | 7 | `CW270_DEG_FLIP` | `(-y, -x, -z)` |

`_flip` is the chip upside down (180 degrees about y). So the value in a
Betaflight target's `GYRO_1_ALIGN` (or `align_gyro` in its CLI dump)
carries over by name. Before 2026-11-16 the names were `yaw90` .. and
`roll180_yaw270`, and `yaw90`/`yaw270`, `roll180`/`roll180_yaw180` did
not match Betaflight; the old names are now rejected, not reinterpreted.
`platform_embassy::board::rotate` applies the mounting and then turns
that frame into the body frame the core uses (FRD: x forward, y right, z
down) by 180 degrees about x.

How to verify a new board: level on the desk the estimate reads roll and
pitch near 0 (not 180) and the accelerometer about -9.8 m/s^2 on body z;
roll the board right and roll goes positive, lift the nose and pitch goes
positive, turn it clockwise seen from above and yaw rate is positive. If
one of these is wrong, the rotation is wrong; do not fly.
Until 2026-11-16 the last turn was missing and the GEPRC F405
estimate held the vehicle upside down on the desk (roll 179 deg); arming
is now refused when the vehicle is not level (`NotLevel`).

## Battery inputs

`[adc] battery = "PC1"` and `current = "PC0"` name the pins of the
battery monitor's voltage divider and current sensor (roadmap B1). Each
must have an ADC channel in the MCU table (`adc = 11` under `[pin.PC1]`);
boardlint refuses a pin without one, or a pin used twice. Image version
4 carries the pin and channel of each (`BoardImage::battery_adc`,
`current_adc`); a board image of version 3 does not boot with this
firmware. The firmware reads the battery pin only (`battery.rs`); the
current input is not read yet.

## Status LED

`[board] led = "PC14"` (and `led_active_low`, default true) names the
board's status LED; image version 3 carries it. The firmware's `led.rs`
shows the vehicle state on it:

| Pattern | Meaning |
|---|---|
| short flash once a second | disarmed, ready |
| two short flashes a second | disarmed, motor test running or bench profile on |
| on | armed |
| fast blink (5 Hz) | failsafe (SafetyOverride) |
| very fast blink (10 Hz) | boot or firmware check failed: do not fly |

## Serial ports: what a port can do, what the user chose (ADR-0014)

A board file lists **every** UART the board brings out, used on the
maker's reference build or not (the GEPRC F405: USART1, 2, 3, UART4, 5,
USART6); a port without a `default` is simply free. The ground station
shows them all, so a user never wonders whether a pad exists.
`platform-embassy` drives USART1/2/3/6 and UART4/5 (polling transmit,
DMA receive, no UART interrupt).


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
| SmartAudio, Tramp | TX only (one wire) |

The board's `default` is only a suggestion. The user answers two separate
questions, as in Betaflight's Ports and Receiver tabs:

- **What is plugged into the port** - a role, `SERn_FUNC` for UART n:
  -1 board default, 0 none, 1 telemetry, 2 RC receiver, 3 GPS, 4 VTX
  (`oxi_board::ports::Role`).
- **Which protocol that device speaks** - a setting of the device:
  `RC_PROTO` (0 board default, 1 CRSF, 2 SBUS). Telemetry is MAVLink 2,
  GPS is UBX and VTX is SmartAudio; a role gets its own `*_PROTO` when a
  second protocol arrives (`Role::protocol`).

Both are stored in flash and applied at the next boot. The flow at boot
(`crates/firmware/src/ports.rs`, `assign`):

1. role = `SERn_FUNC`, or the role of the board's default when it is -1;
2. protocol = `Role::protocol` (for a receiver: `RC_PROTO`, else the
   protocol the board file names on its receiver port, else CRSF);
3. `oxi_board::ports::check(protocol, port)`: an unfit choice leaves the
   port off with the reason in STATUSTEXT (for example
   `port 6: sbus needs an inverted RX`);
4. a role claimed twice runs on the first port only;
5. the task for the protocol gets the port (`Assignment`).

The firmware publishes what each port can carry as read-only `SERn_ALLOW`
parameters (a bit per protocol code: 1 MAVLink 2, 2 CRSF, 3 SBUS, 4 UBX,
5 SmartAudio, 6 Tramp), so the ground station offers only the roles and protocols
that fit - no copy of the board file needed.
`boardlint` applies the same rule to the board's defaults. Board image
version 2 carries the flags.
