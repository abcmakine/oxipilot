# Drivers

Crate: `oxi-drivers`. Drivers are generic over the `oxi-hal` bus traits
(`SpiDevice`, `I2c`, serial) and produce measurement types
(`ImuSample`, `BaroSample`, `GnssFix`, `RcInput`) - the core never sees a
bus. Which drivers exist is declared in `manifest.toml`; a build script
generates the `ImuDevice` / `BaroDevice` / ... enums (enum dispatch,
ADR-0007), and `create(id, bus)` builds the one the board image names.

| Kind | Drivers | On the board |
|---|---|---|
| IMU | ICM-42688-P | Yes, SPI3, 1 kHz |
| Barometer | DPS310, BMP280 | DPS310 on I2C2, 32 Hz |
| GNSS | u-blox (UBX) | Host tests only |
| RC | SBUS, CRSF | CRSF link on USART2 (420 kbaud, DMA): receiver answers pings; channels not yet given to the core |
| VTX | SmartAudio 1 / 2 / 2.1 | USART1, one wire: power from `VTX_POWER` / `VTX_LOW_DISARM` |
| ESC | DShot | DShot600 on 4 outputs, ESC beep verified with a battery |

Driver tests replay register traces (`TraceI2c` and friends) written from
the datasheets, to be replaced by hardware recordings.

## ESC output (DShot)

The board is powered through its ESCs, so with a battery a wrong frame can
spin a motor. The output is built so that cannot happen by mistake:

- **One decision, host-tested:** `oxi_drivers::esc::dshot::esc_frames`.
  Throttle goes out only while the core reports armed; otherwise every
  output gets `0` (motor stop). Only the beep commands (1..=5) pass the
  disarmed path; spin direction, 3D mode and save commands are never sent.
  A non-finite command is the lowest throttle.
- **Arming needs RC**, and the receiver's channels are not handed to the
  core yet, so today only stop frames and beeps can leave the board.
- **Pins start low** (no signal, never throttle).
- **Transport:** CPU-timed GPIO in the control interrupt
  (`platform_embassy::dshot`): all motors in parallel, bit timing from the
  cycle counter, ~27 us per frame at DShot600 with interrupts masked. The
  DShot encoder's comments describe a timer + DMA transport; that can
  replace this one later without changing the caller.
- **Bench check:** `COMMAND_LONG` 31010 (`MAV_CMD_USER_1`, param1 = tone
  1..5) beeps every ESC, refused while armed.

Open before the first arm (props off): motor order against the core's
X-quad numbering, and spin direction.

## RC link (CRSF / ExpressLRS)

The board image names the UART with function `crsf` (USART2 on the
GEPRC F405). Reception is by **circular DMA** (`platform_embassy::uart`):
the USART holds one byte and at 420 kbaud a byte arrives every 24 us,
while the control interrupt runs up to ~750 us and the DShot frame masks
interrupts for ~27 us. The first, interrupt-driven version lost bytes
(every frame failed its CRC); with DMA no frame is bad.

The flight controller pings the receiver once a second (`DEVICE_PING`,
0x28) and keeps its `DEVICE_INFO` (0x29) answer. That works without a
bound transmitter, so it proves wiring and baud rate in both directions.
GEPRC F405 bench: "BFPV Nano 2G4RX", ExpressLRS 4.0.0, every ping
answered, 0 bad frames.

**Channels are not handed to the core yet.** Next: channels and link
quality into `Inputs::rc`, the arm switch, then motor order and direction
with props off. An unbound ExpressLRS receiver enters bind mode on its own
at power-up; that is expected.

## Video transmitter (SmartAudio)

`oxi_drivers::vtx::smartaudio` builds requests and parses replies; it is a
plain module like DShot, not a manifest family, and `smartaudio` is a
built-in UART function of the board format. The line is one wire on the
TX pin: 4800 baud, 2 stop bits, push-pull with a pull-down (the settings
Betaflight uses; INAV uses no pull), received by DMA. Our own request comes
back on the shared wire and is told apart by its odd command byte.

The power follows two parameters, as Betaflight, ArduPilot and PX4 do it
(all three use parameters, not a separate tool):

- `VTX_POWER` (mW, default 25 - the 5.8 GHz limit in Turkey and the EU):
  the power when armed, rounded down to a level the transmitter lists
  (ArduPilot's rule).
- `VTX_LOW_DISARM` (default on): the lowest level while disarmed
  (Betaflight's `vtx_low_power_disarm`); on the desk a VTX without airflow
  heats up.

The firmware asks for the settings once a second and sets the power when
it differs (SmartAudio 2.1 sets power in dBm). GEPRC F405 bench: 29 dBm
(800 mW, the old Betaflight setting) lowered to 14 dBm at boot; with
`VTX_LOW_DISARM = 0` and `VTX_POWER = 200` it went to 23 dBm and back to
14 dBm when restored, the VTX's LEDs following. Band, channel and
frequency stay as the VTX has them (parameters can follow).

## Known chip behaviour

- **DPS310 on the GEPRC F405:** the coefficient-source register names the
  internal temperature sensor, which reads about 22 C low; the external
  one reads plausibly. Infineon's fuse-bit workaround (used by INAV and
  ArduPilot, applied by our driver) does not change it on this chip.
  Altitude is unaffected (it is relative to the boot reference); absolute
  pressure is about 340 Pa off. Details: `docs/is-paketleri.md`.
