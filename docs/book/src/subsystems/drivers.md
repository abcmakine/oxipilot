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
| GNSS | u-blox (UBX), M8, M9, M10 | Task on the port with the GPS role (USART6 on the GEPRC F405 by default): baud search, configuration, `NAV-PVT` to the core; host-tested against a simulated receiver, not yet tried on the board |
| RC | SBUS, CRSF | CRSF on USART2 (420 kbaud, DMA): channels and link to the core (`rc::FRAME`), arm and mode switches verified on the bench; SBUS has no task yet |
| VTX | SmartAudio 1 / 2 / 2.1, IRC Tramp | USART1, one wire: frequency, power level and pit mode from the `VTX_*` parameters; SmartAudio 2.1 on the board, the rest host-tested |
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
- **Arming needs a live RC link** (the arm switch or the ground station,
  ADR-0015) and passes the core's checks, Remote ID included, so on the bench `BENCH_PROFILE` is needed
  (motors scaled to at most 30 %, 60 s).
- **Pins start low** (no signal, never throttle).
- **Transport:** CPU-timed GPIO in the control interrupt
  (`platform_embassy::dshot`): all motors in parallel, bit timing from the
  cycle counter, ~27 us per frame at DShot600 with interrupts masked. The
  DShot encoder's comments describe a timer + DMA transport; that can
  replace this one later without changing the caller.
- **Duty ratio 7/20 and 14/20 of the bit** (583 / 1167 ns at DShot600),
  Betaflight's and INAV's, not the textbook 3/8 and 3/4. BLHeli_S and
  Bluejay ESCs decide a bit by a fixed high-time threshold (653 ns at
  DShot600, 1306 ns at DShot300), never by the bit period; a 3/8 zero
  (625 ns) sits one ESC timer tick under it. On the GEPRC F405 3/8 frames
  did not spin the motors at DShot600 and made them twitch while disarmed
  at DShot300 (misread zeros passing the 4-bit CRC). Do not change the
  ratio without a battery test. `oxi_drivers::esc::dshot::pulse_widths`
  (for a future timer + DMA output) uses the same ratio.
- **Edges independent of code speed:** each of the 48 edges waits for its
  absolute time, then runs the same four BSRR writes from a table built at
  construction, and a warm-up pass runs that code once before the frame
  so no edge waits on a flash-cache miss. Status slot 7 reports `edge
  spread`, the largest spread of edge lateness in one frame (CPU cycles;
  a few when nominal).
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
  Nothing is stored in the ESC. `MOT_REV` is relative to the direction
  stored in the ESC: changing that setting in an ESC tool flips the
  output again (ADR-0018).
- **Which ESC firmware** is on each output: [ESC link and
  identification](esc-link.md) asks the ESC bootloaders over the same
  wires (`COMMAND_LONG` 31011, read-only); DShot stops for that session.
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
while the control interrupt runs up to ~600 us and the DShot frame masks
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

## GNSS (u-blox UBX)

`oxi_drivers::gnss::ubx` has two parts, both without I/O and host-tested:

- **`Driver`**, the stream parser. Every byte goes through a UBX frame
  parser and an NMEA sentence scanner side by side. `NAV-PVT` becomes a
  `GnssFix` (latitude/longitude `_1e7`, ellipsoid height in mm, velocity
  NED in m/s, horizontal/vertical/speed accuracy, fix type, satellites,
  UTC when fully resolved); `ACK-ACK`, `ACK-NAK` and `MON-VER` (the
  receiver generation) go to the setup; other valid frames and NMEA
  sentences are counted and skipped. A wrong checksum drops the frame; a
  length above `MAX_LEN` (1024) is noise, and the parser looks for the
  next sync at once instead of swallowing up to 64 KB.
- **`Setup`**, the state machine that finds and configures the receiver.
  It is told the time and each decoded message, and answers with a baud
  rate for the UART and bytes to send:
  1. listen at 115200, 38400, 9600, 57600, 230400, 19200, 460800 baud,
     1.2 s each, with a `MON-VER` poll at the start and the middle of each
     dwell; two valid frames (UBX or NMEA) prove the rate. If nothing
     answers anywhere, the change to 115200 is sent blind at every rate
     and the search starts again;
  2. at the found rate, the change to 115200 in three forms (NMEA
     `PUBX,41`, `CFG-PRT`, `CFG-VALSET` `CFG-UART1-BAUDRATE`), then the UART
     follows and a `MON-VER` poll must be answered; if not, the receiver
     is used where it was found;
  3. `CFG-VALSET` in the RAM layer (UBX in and out, NMEA out off,
     `NAV-PVT` every epoch, 100 ms epoch) for M9/M10, or `CFG-PRT`,
     `CFG-MSG`, `CFG-RATE` for M8 (and when `CFG-VALSET` is refused or
     not answered), each waiting for its `ACK`. A refused 10 Hz falls
     back to 5 Hz, then 1 Hz; a link slower than 38400 baud starts at the
     rate it can carry (1 Hz at 9600);
  4. no `NAV-PVT` for 3 s starts the search again (a module that lost
     power comes back at its factory rate).

What differs between the generations:

| | M8 (and 6/7) | M9 / F9 | M10 |
|---|---|---|---|
| `MON-VER` hardware | `00080000` | `00190000` | `000A0000` |
| factory UART1 baud | 9600 | 38400 | 38400 |
| configuration | `CFG-PRT`, `CFG-MSG`, `CFG-RATE` | both | configuration keys (`CFG-VALSET`) only |

Nothing is written to the receiver's battery-backed or flash memory: the
setup runs at every boot and the module keeps its own saved settings.

The firmware task (`crates/firmware/src/gnss.rs`) owns the UART with the
GPS role (`SERn_FUNC` 3 or the board default `ubx`, ADR-0014), receives
by circular DMA (1 KB, drained every 5 ms) and sends at most two bytes per
pass (`Uart::try_write`), so a configuration frame at 9600 baud never
blocks the I/O executor. Each solution goes to the control loop
(`gnss::FIX` → `Inputs::gnss`, so it is in the flight log too) and to the
ground station as `GPS_RAW_INT` at 5 Hz. Status line (rotation slot 18):
`gps6 115200 m10 10Hz 3d sat 14 hacc 1.2 bad 0`, or
`gps usart6: searching, 38400 baud, nmea 0 bad 0` while it looks.

## Video transmitter (SmartAudio and Tramp, ADR-0017)

`oxi_drivers::vtx` (plain modules like DShot, not a manifest family):
`smartaudio` (versions 1, 2, 2.1) and `tramp`. `smartaudio` and `tramp`
are board-file UART functions; the port with the VTX role speaks the one
`VTX_PROTO` names. Both are one wire, half duplex: SmartAudio 4800 baud
with 2 stop bits and a pull-down, Tramp 9600 baud 8N1.

Everything a transmitter-specific table would hold is reduced to three
things in `vtx/mod.rs`:

- **a frequency** (MHz). `BANDS_MHZ` is the standard five-band table,
  used to turn `VTX_BAND`/`VTX_CHANNEL` into a frequency and to print the
  channel name;
- **`Levels`**: the power levels the transmitter has, as mW and as the
  value that selects each on the wire. SmartAudio 2.1 reports its own
  (dBm); versions 1 and 2 have 25/200/500/800 mW by a table value (v1)
  or an index (v2); Tramp has 25/100/200/400/600 mW capped by the limit
  it reports. `Levels::pick` chooses by `VTX_LEVEL` or rounds `VTX_POWER`
  down;
- **pit mode**.

The firmware task (`crates/firmware/src/vtx.rs`) asks the transmitter once
a second and sends one correction when the report differs from what the
parameters and the arm state ask for:

| Parameter | Meaning |
|---|---|
| `VTX_PROTO` | 0 board default, 1 SmartAudio, 2 Tramp (next boot) |
| `VTX_FREQ` | frequency in MHz; 0: use the next two |
| `VTX_BAND`, `VTX_CHANNEL` | standard table (A, B, E, F, R; 1..8); band 0 leaves the transmitter alone |
| `VTX_LEVEL` | the transmitter's nth power level; 0: by `VTX_POWER` |
| `VTX_POWER` | mW, rounded down to a level (default 25, the limit in TR/EU) |
| `VTX_LOW_DISARM` | lowest level while disarmed (default on) |
| `VTX_PIT` | pit mode while disarmed (SmartAudio 2.1, Tramp) |

SmartAudio is told the table channel when the frequency is in the
standard table (works with locked user frequencies) and the frequency
otherwise; Tramp always the frequency. Status lines:
`vtx sa2.1 A1 5865MHz 25mW L1/4 q N bad B` and
`vtx levels 25 100 400 800 mW`.

The band table with its names and the power labels live in the ground
station (OxiDeck: VEHICLE → VTX, standard table or an imported Betaflight
VTX table file), not in the vehicle.

Measured on the GEPRC F405 with a SmartAudio 2.1 transmitter: power
29 dBm → 14 dBm at boot and back by parameter. **Host-tested only:**
Tramp, SmartAudio 1/2 power, frequency, channel and pit commands.

## Known chip behaviour

- **DPS310 on the GEPRC F405:** the coefficient-source register names the
  internal temperature sensor, which reads about 22 C low; the external
  one reads plausibly. Infineon's fuse-bit workaround (used by INAV and
  ArduPilot, applied by our driver) does not change it on this chip.
  Altitude is unaffected (it is relative to the boot reference); absolute
  pressure is about 340 Pa off. Details: `docs/work-packages.md`.

Adding a driver: [Add a sensor driver](../guides/add-sensor-driver.md).
