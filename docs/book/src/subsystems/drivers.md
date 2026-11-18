# Drivers

Crate: `oxi-drivers`. Drivers are generic over the `oxi-hal` bus traits
(`SpiDevice`, `I2c`, serial) and produce measurement types
(`ImuSample`, `BaroSample`, `GnssFix`, `RcInput`) - the core never sees a
bus. Which drivers exist is declared in `manifest.toml`; a build script
generates the `ImuDevice` / `BaroDevice` / ... enums (enum dispatch,
ADR-0007), and `create(id, bus)` builds the one the board image names.

| Kind | Drivers | On the board |
|---|---|---|
| IMU | ICM-42688-P, BMI088 | ICM-42688-P on SPI3, 1 kHz; BMI088 (Crazyflie, ADR-0022) host tests only, not created by the firmware yet (`setup_imu` builds SPI devices only) |
| Barometer | DPS310, BMP280, BMP388/BMP390 | DPS310 on I2C2, 32 Hz; BMP388 (Crazyflie) host tests only |
| GNSS | u-blox (UBX) | Host tests only |
| RC | SBUS, CRSF | CRSF on USART2 (420 kbaud, DMA): channels and link to the core (`rc::FRAME`), arm and mode switches verified on the bench; SBUS has no task yet |
| VTX | SmartAudio 1 / 2 / 2.1, IRC Tramp | USART1, one wire: frequency, power level and pit mode from the `VTX_*` parameters; SmartAudio 2.1 on the board, the rest host-tested |
| ESC | DShot | DShot600 on 4 outputs, ESC beep verified with a battery |

Driver tests replay register traces (`TraceI2c` and friends) written from
the datasheets, to be replaced by hardware recordings. An I2C trace line
may name its address (`> @0x69 R 0x00 -> 0x0F`) for chips that answer on
two addresses, and `> @0x68 N` makes an address not acknowledge, as a
missing device would.

## Crazyflie sensors (ADR-0022)

- **BMI088** (`imu::bmi088`): accelerometer and gyroscope are separate
  devices. On I2C the board image gives the accelerometer's address
  (0x18 on the Crazyflie 2.1); the driver finds the gyroscope at 0x68 or
  0x69 by its chip id. On SPI (`Bmi088::new_spi`, not in the manifest)
  each part has its own chip select, and the accelerometer's dummy read
  and dummy byte are handled. The accelerometer is switched on with the
  datasheet's two writes and 450 µs pauses; on I2C, which has no delay,
  a pause is five chip-id reads (each at least 95 µs at 400 kHz).
  Settings: gyro ±2000 °/s, 2 kHz, 230 Hz filter; accel ±24 g, 1600 Hz,
  normal filter; temperature every 256th sample. A sample costs two I2C
  reads of 6 bytes, about 0.42 ms at 400 kHz (computed): the firmware
  will need to read it outside the control interrupt or run slower
  (ADR-0022 D8).
- **BMP388 / BMP390** (`baro::bmp388`): chip id 0x50 or 0x60; the
  datasheet's drone setting (pressure x8, temperature x1, IIR 3, 50 Hz);
  calibration converted with the datasheet's scale factors; compensation
  in `f32`. Status and data in one 7-byte read; no new pressure, no
  sample. The datasheet has no worked example, so the test compares with
  the formulas evaluated in double precision outside the crate.

## Crazyflie link (`oxi-crtp`)

Apache-2.0 protocol crate next to `oxi-mavlink` and `oxi-esc`, `no_std`,
no allocation, no dependencies:

- `syslink`: `BC CF type len data ck_a ck_b` frames between the STM32
  and the nRF51 (Fletcher-8 over type, length, data; 64-byte payload at
  most), a byte-at-a-time parser that resynchronises after garbage, a bad
  checksum or an overlong length, and counts what it dropped.
- `crtp`: the packet a `RADIO_RAW` frame carries (header port 7..4,
  channel 1..0, up to 30 bytes); the null packet; console text split into
  packets. Crazyradio and BLE peers look the same here.
- `commander`: the stock 14-byte setpoint (roll, pitch, yaw rate, thrust,
  as on the wire) and the generic stop setpoint into `Message`;
  non-finite values are not setpoints; `ThrustLock` keeps thrust at zero
  until a zero-thrust setpoint arrives, as the stock firmware does.
- `pm`: the battery report (flags, voltage, charge current, optional
  temperature), the RSSI byte, and the frames the STM32 sends
  (`RADIO_READY`, `PM_BATTERY_AUTOUPDATE`, `PM_SHUTDOWN_ACK`).

Not wired into the firmware yet (ADR-0022, CF4).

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
