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
| RC | SBUS, CRSF | CRSF on USART2 (420 kbaud, DMA): channels and link to the core (`rc::FRAME`), arm and mode switches verified on the bench; SBUS has no task yet |
| VTX | SmartAudio 1 / 2 / 2.1 | USART1, one wire: power from `VTX_POWER` / `VTX_LOW_DISARM`, channel from `VTX_BAND` / `VTX_CHANNEL` |
| ESC | DShot | DShot600 on 4 outputs, ESC beep verified with a battery |

Driver tests replay register traces (`TraceI2c` and friends) written from
the datasheets, to be replaced by hardware recordings.

## ESC output (DShot)

The board is powered through its ESCs, so with a battery a wrong frame can
spin a motor. The output is built so that cannot happen by mistake:

- **One decision, host-tested:** `oxi_drivers::esc::dshot::esc_frames`.
  Armed: each output with a motor gets its throttle, an output without a
  motor gets stop. Disarmed: stop, except what `Disarmed` allows - a beep
  (1..=5), the spin-direction commands (20/21), or one output's motor
  test. 3D mode and save commands are never sent. A non-finite command is
  the lowest throttle.
- **Arming needs RC** (the arm switch, ADR-0015) and passes the core's
  checks, Remote ID included, so on the bench `BENCH_PROFILE` is needed
  (motors capped at 30 %, 60 s).
- **Pins start low** (no signal, never throttle).
- **Transport:** CPU-timed GPIO in the control interrupt
  (`platform_embassy::dshot`): all motors in parallel, bit timing from the
  cycle counter, ~27 us per frame at DShot600 with interrupts masked. The
  DShot encoder's comments describe a timer + DMA transport; that can
  replace this one later without changing the caller.
- **Bench check:** `COMMAND_LONG` 31010 (`MAV_CMD_USER_1`, param1 = tone
  1..5) beeps every ESC, refused while armed.

### Motor outputs, direction and the motor test (ADR-0015)

`crates/firmware/src/motors.rs`, with the rules in the core
(`core_autopilot::params::motor_outputs`):

- **Which motor an output drives** is `OUTn_FUNC` (n = the board's M1..M8):
  -1 board default, 0 none, 1..8 the motor position of the frame (quad X:
  1 front right, 2 rear left, 3 front left, 4 rear right; the core's
  allocation order). The default maps Betaflight's printed numbering (M1
  rear right, M2 front right, M3 rear left, M4 front left); on the other
  frames output n drives motor n (ADR-0016). The core refuses to arm
  (`MotorOutputs`) unless every motor of the frame has exactly one output
  and none is beyond the board's motor outputs.
- **Spin direction** is `MOT_REV`, a bit per output. While disarmed the
  firmware sends a burst of ten "normal"/"reversed" commands every 2 s:
  ESCs are usually powered after the board (USB first, battery later).
  Nothing is stored in the ESC.
- **Motor test** (`MAV_CMD_DO_MOTOR_TEST`, 209: param1 output, param2 0 =
  percent, param3 percent, param4 seconds): one output while disarmed,
  not in the first 10 s after boot, at most 3 s per command, stopped by
  arming, by the throttle stick above 1100 us and by the USB link going
  away. OxiDeck repeats it every 250 ms with 0.5 s while its button is
  held, so a lost link stops the motor within 0.5 s.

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

Every decoded frame is published on `rc::FRAME`; the control interrupt
hands each new one to the core as `Inputs::rc` (sticks through
`RC_MAP_*`, the arm and mode switches of
[Modes, arming and failsafe](modes-and-failsafe.md)). The same channels go
to the ground station as `RC_CHANNELS`. An unbound ExpressLRS receiver
enters bind mode on its own at power-up; that is expected. After the
board restarts, the transmitter link takes a few seconds: until then the
receiver answers pings but sends no channels (`rc dev ... ch 0 0 0 0`).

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
14 dBm when restored, the VTX's LEDs following.

- `VTX_BAND` (0 leave the transmitter as it is, 1 A, 2 B, 3 E, 4 F, 5 R)
  and `VTX_CHANNEL` (1..8): the channel of the standard 5.8 GHz table.
  With a band chosen the firmware sends "set channel" (index
  `(band - 1) * 8 + channel - 1`) whenever the transmitter reports another
  one; with 0 the channel set on the transmitter's own button stays. The
  status line shows what the transmitter reports
  (`vtx sa2.1 A1 5865MHz 14dBm ...`). Host-tested; **not yet tried on the
  transmitter**. OxiDeck: VEHICLE → VTX.

## Known chip behaviour

- **DPS310 on the GEPRC F405:** the coefficient-source register names the
  internal temperature sensor, which reads about 22 C low; the external
  one reads plausibly. Infineon's fuse-bit workaround (used by INAV and
  ArduPilot, applied by our driver) does not change it on this chip.
  Altitude is unaffected (it is relative to the boot reference); absolute
  pressure is about 340 Pa off. Details: `docs/is-paketleri.md`.
