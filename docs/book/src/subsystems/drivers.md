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
| RC | SBUS, CRSF | Host tests only |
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
- **Arming needs RC**, and there is no RC on the board yet, so today only
  stop frames and beeps can leave the board.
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

## Known chip behaviour

- **DPS310 on the GEPRC F405:** the coefficient-source register names the
  internal temperature sensor, which reads about 22 C low; the external
  one reads plausibly. Infineon's fuse-bit workaround (used by INAV and
  ArduPilot, applied by our driver) does not change it on this chip.
  Altitude is unaffected (it is relative to the boot reference); absolute
  pressure is about 340 Pa off. Details: `docs/is-paketleri.md`.
