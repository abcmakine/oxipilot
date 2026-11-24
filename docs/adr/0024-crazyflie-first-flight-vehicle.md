<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0024: Crazyflie as the first-flight vehicle

**Status:** Accepted with the recommendations, 2026-11-18: the owner
took every open decision (D1..D8, end of this ADR) as recommended. Part 1
(this study) and the host-side pieces that are the same for every
Crazyflie model (BMI088 and BMP388 drivers, the `oxi-crtp` syslink/CRTP
crate, host-tested) were done first; the board schema, the
`boards/crazyflie-2-1.toml` file, the build at 0x08004000 and the brushed
PWM output followed (roadmap CF2, CF3, CF5; host and build only, nothing
run on a vehicle). Written as 0022 on its own branch; renumbered 0024 at
the merge. **D2 changed 2026-11-19** to option B (on-board take-off,
arming without RC, the ground station's heartbeat supervising), see 6.6
and D2. **First flight by thrust hop, 2026-11-19** (the barometer is not
usable under the propellers near the ground; bench cap raised to 50 %
by the owner), see 6.7.

## Context

The owner wants the first flights of Oxipilot on a Bitcraze Crazyflie
borrowed from an acquaintance: about 30 g, harmless indoors. The model is
not known for sure; the owner thinks it is the brushed **Crazyflie 2.1+**,
so that model is the primary target. The **Crazyflie 2.1 Brushless** is
kept viable as a shorter secondary section. Which decks and which radio
come with it is unknown, so both are planned: height from the barometer
alone and from a time-of-flight sensor; link over a Crazyradio and over
Bluetooth Low Energy (BLE).

The owner's flight goal changed during this study: **no manual flying is
required.** The first goal is a take-off, a short hover and a landing
started from the ground station ("even a take-off and land test would be
a big achievement"). Stick flight with the stock PC client and a gamepad
is optional.

Constraints from the owner:

- The drone is borrowed: going back to the stock firmware must always be
  possible.
- The existing structure is not to be reworked. A brushed PWM output is
  accepted as a small additive step (PWM is needed for servos later
  anyway). Every firmware change must be stated as additive (behind the
  board image) or as a restructuring with its size; anything that cannot
  be additive is an owner decision, not chosen here.
- The core stays untouched apart from the vehicle model question; core
  changes are owner decisions.

Facts below come from Bitcraze's public documents and schematics and the
Bosch datasheets; each is marked with its source number from the
"Sources" list at the end. Behaviour facts from the Crazyflie firmware
(GPL-3.0), the nRF51 firmware (LGPL-3.0), the Python library (GPL-2.0+)
and PX4's Crazyflie board (BSD-3) were read for facts only and are in the
reading log of `docs/temiz-oda-politikasi.md` (2026-11-18). **Unconfirmed**
means not found in a public document or not legible there; nothing is
guessed.

## 1. How to tell the models apart by looking at the drone

| Look at | Crazyflie 2.1 / 2.1+ (brushed) | Crazyflie 2.1 Brushless |
|---|---|---|
| Motors | 7 mm coreless DC motors pushed into plastic motor mounts at the arm ends [S3, S4] | 08028 brushless outrunners (10000 KV) screwed to round pads at the arm ends [S5] |
| Propellers | small two-blade, black; on the 2.1+ marked "47-17" (CCW) and "47-17R" (CW) [S9, S10]; the older 2.1 kit came with 45-17 propellers [S10] | 55 mm, 35 mm pitch ("55-35"), green on the datasheet photo [S5] |
| Frame | PCB arms with motor mounts; 92 x 92 mm motor to motor including mounts [S3] | PCB arms with round motor pads and an "ESC" area on each arm, 100 mm motor to motor diagonal, landing legs or propeller guards [S5] |
| Weight | 29 g take-off [S3, S4] | 34 g with legs, 37 g with guards [S5] |
| Battery | 250 mAh 1S in the kit [S3, S4] | 350 mAh 1S [S5] |
| Print on the PCB | "Crazyflie 2.1" on the arms [S3, S4] | "CF2.1 BL" on the arms [S5] |

The 2.1+ and the 2.1 share the **same control board**: the 2.1+ datasheet
lists "1 x Crazyflie 2.1 control board" and says it "originates from
Crazyflie 2.1 rev 3 with a few updates" [S4]; its product page links the
2.1 schematic Rev.B as its schematic [S6]. What changed is the propeller
(47-17) and a battery about 1 g lighter with the same capacity [S10]. So
the 2.1+ and the 2.1 are one target for Oxipilot; only the vehicle model
(propeller) differs.

## 2. Hardware facts, Crazyflie 2.1 / 2.1+ (primary)

### 2.1 MCU and clocks

- STM32F405RG (Cortex-M4, 168 MHz, 192 KB SRAM, 1 MB flash) as the
  application MCU, nRF51822 (Cortex-M0) as radio and power MCU [S3, S4].
  Same F405 as the GEPRC: same firmware target, same size budget.
- **HSE: 8 MHz crystal X1 on PH0/PH1** [S1 sheet 1]. PX4's Crazyflie 2.1
  board also uses an 8 MHz HSE [S16]. The board image's `hse_mhz = 8`
  covers it; USB needs it (as on the GEPRC).
- 3.0 V logic: "a high output will be 3.0V" [S3].

### 2.2 Pin map (schematic Rev.B, the 2.1+ schematic [S1, S6])

| Function | STM32 pin | Notes |
|---|---|---|
| Motor M1 | PA1 | TIM2_CH2 in the stock firmware [S13] |
| Motor M2 | PB11 | TIM2_CH4 [S13] |
| Motor M3 | PA15 | TIM2_CH1 [S13] |
| Motor M4 | PB9 | TIM4_CH4 [S13] |
| Motor driver | — | each pin through 47 Ω to the gate of an N-MOSFET (CJ2302), **10 kΩ gate pull-down to ground**, BAT54 flyback diode across the motor [S1] |
| IMU/baro I2C SCL | PA8 | net `IMU_SCL`; with PC9 this is I2C3 (AF4 on the F405; the alternate function is boardlint's to check) |
| IMU/baro I2C SDA | PC9 | net `IMU_SDA`; 2.2 kΩ pull-ups [S1] |
| BMI088 accel INT1 | PC13 | net `INT_ACC` |
| BMI088 gyro INT3 | PC14 | net `INT_GYR` |
| BMI088 interface | — | PS tied to VDD (I2C), SDO1 to GND, SDO2 to VDD [S1 sheet 2] → accelerometer 0x18, gyroscope 0x69 [S11] |
| BMP388 interface | — | SDO and CSB tied to VDDIO [S1 sheet 2] → I2C, address 0x77 [S12] |
| Syslink TX (STM → nRF) | PC6 | USART6_TX; net `NRF_RX` [S1, S14] |
| Syslink RX (nRF → STM) | PC7 | USART6_RX; net `NRF_TX` [S1, S14] |
| Syslink flow control | PA4 | net `NRF_FLOW_CTRL`, from nRF P0.14; the stock firmware reads it as an input with pull-up: **high = the nRF's buffer is full, stop sending** [S1, S14] |
| USB | PA11 (DM), PA12 (DP), PA10 (ID) | [S1] |
| LEDs | PC0 red L, PC1 green L, PC2 green R, PC3 red R, PD2 blue L | red/green: anode to VCC, so **lit when low**; blue: through 47 Ω to ground, **lit when high** [S1] |
| EEPROM 24AA64 (8 KB) | PB6 (SCL), PB7 (SDA) | I2C1 of the expansion connector, address 0x50 [S1, S3] |
| Expansion | UART1 PC10/PC11, UART2 PA2/PA3, SPI1 PA5/PA6/PA7, IO1..4 PB8/PB5/PB4/PC12, I2C1 PB6/PB7 | [S3]; decks sit on these |
| nRF control of the STM32 | `STM_NRST` (nRF P0.21), `STM_BOOT0` (nRF P0.22) | the nRF resets the STM32 and chooses its boot mode [S1 sheet 3] |
| STM32 power | `VEN_D` (nRF P0.10) | enables the 3.0 V regulator (LP2985) that powers the STM32 and sensors [S1 sheet 3] |

**Unconfirmed:** the timer alternate-function numbers (boardlint's MCU
table has them; not re-checked against ST for these pins), the BMI088
interrupt polarity setting the stock firmware uses (Oxipilot polls, so
the interrupts are not needed for the first flights), whether PA4 has an
external pull-up.

### 2.3 What the nRF51 does, and what the STM32 must do for it

The nRF51 owns power: the ON/OFF button, the charger (BQ24075), the
battery measurement and the STM32's supply [S1 sheet 3, S19]. The STM32
does **not** need a power-hold pin; it is switched by the nRF.

Over syslink (USART6, 1 Mbaud [S7, S14]) the STM32 is the master [S7].
What the STM32 should send:

- `PM_BATTERY_AUTOUPDATE` (0x14) once: the nRF then sends
  `PM_BATTERY_STATE` (0x13) and `RADIO_RSSI` (0x04) every 10 ms [S7, S15].
- `RADIO_READY` (0x0B) when it can take radio packets; the nRF otherwise
  opens the radio after a timeout anyway [S7, S15].
- One `RADIO_RAW` (0x00) **after each received `RADIO_RAW`** (flow
  control: the STM32 may send one only after receiving one [S7]); when it
  has nothing to say, a CRTP null packet (header 0xF3 [S18]).
- `PM_SHUTDOWN_ACK` (0x16) when it gets `PM_SHUTDOWN_REQUEST` (0x15, a
  short button press); without it the nRF shuts down after 100 ms
  anyway [S7].

There is **no keep-alive** the nRF demands of the STM32: no general
syslink watchdog was found in the nRF firmware [S15].

`PM_BATTERY_STATE` carries flags (bit 0 charging, bit 1 USB powered,
bit 2 can charge), the battery voltage (f32, V), the charge current (f32,
mA) and optionally a temperature [S7]. This is the 1S battery voltage
Oxipilot needs; it arrives with no ADC on the STM32 side.

### 2.4 Bootloader, flashing, restoring stock

- nRF51: MBR, SoftDevice, firmware, bootloader and a write-protected
  "MBS" that reads the button: short press boots the firmware, **long
  press (> 3 s) boots the bootloaders** (blue LED blinks slowly), **very
  long press (> 5 s) powers the STM32 in USB DFU** (fast blink) [S19].
- STM32: Bitcraze's bootloader occupies the first 16 KB; the application
  starts at **0x08004000** [S8, S16]. Firmware is loaded over the radio
  with the PC client's bootloader (`make cload` / "Cold boot (recovery)"
  in cfclient) after a 3 s button press [S20], or over USB DFU.
- USB DFU (the STM32's ROM bootloader, 0483:df11): battery out, hold the
  button while plugging USB, release at the 1 Hz blink;
  `dfu-util -d 0483:df11 -a 0 -s 0x08004000:leave -D cf2.bin` writes the
  application after the bootloader; the bootloader itself can be
  rewritten at 0x08000000 from Bitcraze's release `.bin` [S8].
- **Restoring stock:** flash Bitcraze's release (STM32 + nRF51) with the
  PC client over a Crazyradio (cold boot), or `cf2.bin` at 0x08004000
  with `dfu-util`; if the bootloader was overwritten, DFU at 0x08000000
  with `cf2loader-*.bin` first [S8, S20]. The ROM DFU cannot be lost: the
  nRF's write-protected MBS forces it [S19]. BLE-only owners cannot use
  the radio bootloader from a PC; DFU over USB needs only a cable.

What it means for Oxipilot:

- Our firmware links at 0x08000000 (`crates/firmware/memory.x`) and the
  boot CRC assumes it (`FLASH_BASE` in `main.rs`). On the Crazyflie it
  must link at **0x08004000** and keep Bitcraze's bootloader. This is a
  link-time choice (see §5, row "application offset"). As built (CF3):
  the board file says it (`[board] app_offset = 0x4000`), the firmware
  build reads it from there (`OXI_BOARD=<board.toml>`, `build.rs`) and
  the image carries it too, so a firmware linked for another offset
  refuses to arm; no code names the board.
- Parameters (sector 10) and the board image (sector 11) are above the
  stock firmware's flash use only if the stock image is smaller than
  768 KB; their content is harmless to stock firmware, which stores its
  configuration in the EEPROM [S3]. Flashing stock back does not need
  them erased (unconfirmed whether the stock bootloader erases them; it
  does not matter for stock operation).
- DFU flow: `dfu-util -s 0x08004000:leave -D oxipilot-cf.bin` for the
  firmware, then the board image at 0x080E0000 as today. Our
  `reboot_to_bootloader` jumps to the ROM DFU, which works the same here.
- Vector table: the image must set VTOR to 0x08004000 itself
  (`cortex-m-rt` can do it); whether Bitcraze's bootloader sets VTOR
  before jumping is unconfirmed, so we do not rely on it.

## 3. Hardware facts, Crazyflie 2.1 Brushless (secondary)

Schematic Rev.G [S2], datasheet [S5]. Same MCU pair, same BMI088, same
I2C3 sensor bus on PA8/PC9, same syslink pins (PC6/PC7, flow control
PA4), same USB, LEDs, EEPROM and expansion pins as the 2.1. Differences:

| Item | Brushless |
|---|---|
| Motors | M1 PA1 (TIM2_CH2), M2 PB11 (TIM2_CH4), M3 PA15 (TIM2_CH1), **M4 PB10 (TIM2_CH3)** [S2, S13]: all four on TIM2 |
| ESCs | four EFM8BB21 ESCs on the board running BLHeli_S/Bluejay [S2, S5]; signal `RC_IN` with a 1 kΩ pull-up to battery and 10 Ω series [S2]; the stock firmware drives the pins open-drain and uses (bidirectional) DShot [S13] |
| ESC reset | `ESC_RST` on PC15 to every ESC's reset [S2, S13] |
| Barometer | the schematic shows a **BMP390** (U10), the datasheet says BMP388 [S2, S5]; same register map, chip id 0x60 instead of 0x50 [S12, S12b]. The Oxipilot driver accepts both |
| Clock | the nRF can output an 8 MHz clock to the STM32 (`STM_HLCK` on PH0) "only on brushless and without BLE" [S19, S2]; an 8 MHz crystal X1 is also drawn. **Unconfirmed:** whether the STM32 runs from the crystal or from the nRF's clock (HSE bypass); this decides the clock setup and must be settled before the first flash |
| Propellers, mass | 55-35 propellers, 08028 10000 KV motors "up to 30 grams thrust each", 34..37 g [S5] |

DShot on TIM2 CH1..4 is what Oxipilot already does on the GEPRC (DShot600
in software timing); the board image can state it today.

## 4. Link: Crazyradio and BLE, vehicle side

What the STM32 sees (stock nRF51 firmware [S15]):

- **Same packets for both peers.** ESB packets from a Crazyradio and
  packets from BLE go "through the same forwarding path" and arrive as
  syslink `RADIO_RAW` carrying one CRTP packet (header byte + up to 30
  bytes [S18]). Broadcasts arrive as `RADIO_RAW_BROADCAST` (ESB only).
- **One peer at a time.** Any ESB packet disables BLE until restart [S15,
  S17].
- **Downlink.** A `RADIO_RAW` from the STM32 goes to the ESB transmit slot
  if free and to BLE if enabled [S15]. Over ESB the PC is the
  transmitter and the drone answers in the acknowledgement, so the drone
  can only send when the PC sends (the null packet exists to poll [S18]).
  Over BLE the nRF segments CRTP packets into 20-byte notifications [S17].
- **Link quality.** `RADIO_RSSI` every 10 ms after autoupdate, **ESB only**:
  BLE packets do not update it [S15]. There is no explicit "connected"
  state for either peer; the STM32 knows the link only by packets
  arriving.
- **Rates.** Not documented by Bitcraze. Assumption (to be measured on
  the desk): the uplink rate is whatever the ground side sends (the PC
  client streams setpoints continuously, cflib also polls with null
  packets), the downlink is at most one 30-byte payload per uplink packet
  on ESB; on BLE it is bounded by the connection interval (unknown on
  the ground station's BLE stack).

**Telemetry: recommendation.** Tunnel MAVLink 2 in CRTP, one port, as a
byte stream. Reasons: OxiDeck speaks MAVLink 2 already; the firmware's
MAVLink handling (commands, parameters, telemetry) is reused unchanged
behind a second transport; a native CRTP subset would be a second
protocol on both sides. CRTP keeps order within a port and Safelink
removes loss on ESB [S18]; BLE has a packet id to detect loss [S17]; the
MAVLink parser already recovers from gaps.

Bandwidth budget for the tunnel (MAVLink 2 header 10 + CRC 2 bytes, no
signing; payload lengths from our `oxi-mavlink`; assumes the ground side
sends at least 50 packets per second so there are 50 downlink slots of 30
bytes, 1500 B/s):

| Message | Bytes | Rate | B/s |
|---|---|---|---|
| HEARTBEAT | 21 | 1 Hz | 21 |
| ATTITUDE | 40 | 10 Hz | 400 |
| altitude and climb (VFR_HUD 20 + 12) | 32 | 5 Hz | 160 |
| SYS_STATUS (battery) | 43 | 1 Hz | 43 |
| STATUSTEXT, COMMAND_ACK | ≤ 66 | on events | ~100 |
| **Total** | | | **~720 (half the slots)** |

Uplink: MANUAL_CONTROL (11 + 12 = 23 bytes, one CRTP packet) at 10..20 Hz
plus commands. The firmware sends telemetry only into free downlink slots
(the flow control gives that for free) and drops, never queues, stale
telemetry. The port number is an assumption to be agreed with the
OxiDeck BLE plan: CRTP ports 1, 10, 11 and 12 are not used by Bitcraze
[S18]; **port 11, channel 0** is proposed. *Update 2026-11-18 (CF4):*
port **10**, channel 0, with 18-byte pieces, to match OxiDeck's BLE plan
(its assumption A1); the stream has no header of its own.

The stock commander port (3) stays decodable so that the stock PC client
and a gamepad can fly too (optional): packet 14 bytes, roll f32 (deg),
pitch f32 (deg), yaw rate f32 (deg/s), thrust u16 [S21, S22]; the stock
firmware needs a zero-thrust packet first (thrust lock), treats roll and
pitch as angles and yaw as a rate by default, inverts yaw, and the Python
library negates pitch before sending [S21, S22]. Oxipilot maps these to
RC-style sticks (the same `RcInput` the CRSF path produces); signs are to
be checked on the desk with the stick-direction test before any flight.

**Link-loss rule (feeds the existing RC failsafe, no core change).** Every
uplink that carries pilot or ground-station intent (a MANUAL_CONTROL in
the tunnel, or a commander setpoint) becomes an `RcInput` for the core
with its arrival time, exactly as the SITL MAVLink bridge already does
(`sim/runner/src/mavlink_link.rs`: joystick → RC channels, cut after
0.5 s). When they stop, the core's `RC_TIMEOUT_T` (0.5 s) declares RC
lost and runs the existing chain: Hold for `FS_HOLD_T`, then Land, or
Descend without a height estimate (F7). On the Crazyflie, with no
position, `FS_HOLD_T` should be 0 (land at once instead of drifting for
5 s): a parameter value, not code. Null packets and telemetry polls do
not count as intent. The kill path is the existing `EmergencyStop`
(confirmed) and the existing disarm, both through COMMAND_LONG in the
tunnel; a lost link always ends in a landing, never in "keep the last
setpoint".

**BLE only vs Crazyradio.** With a Crazyradio the stock tools work
(cfclient, cold-boot recovery, gamepad flight). With BLE only, flight is
possible (same packets), but there is no RSSI, the downlink rate is
unknown, and recovery of stock firmware is by USB DFU only (§2.4). The
vehicle side is the same either way.

## 5. Gap table and what each firmware change touches

Effort is a rough count of new or changed lines, measured against the
current files; "additive" means new code selected by the board image (or
a new file) with no change to the existing paths' behaviour.

| Item | What exists | What is missing | Additive? | Size | Risk |
|---|---|---|---|---|---|
| BMI088 driver | IMU trait, I2C/SPI drivers, trace player | — | additive (new module + manifest entry; the trace player gained `@addr` and `N` lines) | **done** (`imu::bmi088`, 601 lines with tests) | I2C bus time, see "loop rate" |
| BMP388/390 driver | baro trait, BMP280/DPS310 | — | additive (new module + manifest entry) | **done** (`baro::bmp388`, 351 lines with tests) | prop-wash pressure offsets unmeasured |
| Syslink + CRTP codec | — | — | additive (new Apache crate) | **done** (`oxi-crtp`, 953 lines with tests) | none on the host |
| IMU on I2C in the firmware | `setup_imu` builds an SPI device only | create the IMU on an I2C bus when the image says so | additive (one match arm in `setup_imu`, the I2C master exists) | ~20 lines, `main.rs` | the IMU read then blocks ~0.4 ms per step (below) |
| Brushed / servo PWM output | DShot path; `protocol = "pwm"` exists in the board schema and image (code 0) but the firmware has no PWM driver | one timer-PWM output path (below) | additive: a new output kind next to DShot, chosen per output by the image; DShot path and GEPRC image unchanged | ~250 lines: `platform_embassy::pwm` (timer setup, compare writes), a branch in `motors.rs`, schema fields (§7) | medium: first timer code on this platform |
| Syslink pilot input | RC task for CRSF on a UART | a syslink task on the UART the image names: parse with `oxi-crtp`, answer flow control, publish `RcInput` | additive: a new UART function (`syslink`) and task, like `rc.rs`/`vtx.rs` | ~250 lines (new `syslink.rs`, ~10 lines in `main.rs`/`ports.rs`) | flow-control pin (PA4) needs a GPIO input in the image (§7) |
| MAVLink over CRTP | MAVLink over USB in `mavlink_link` | the same handler fed from a second byte transport | **not purely additive**: `mavlink_link` is written around the USB class; it needs a small transport split (read bytes / write frame) | ~80..150 lines changed in `main.rs` | owner decision D4 |
| No RC UART | arming needs RC (`RcMissing`), all stick modes need RC | RC comes from the link (above) | additive (no core change) as long as the ground station streams MANUAL_CONTROL | 0 extra | if the stream stops, RC loss → land (intended) |
| Commanded take-off without sticks | `Command::Takeoff` exists but is refused outside Mission; Mission needs a position (refused without GNSS); AltHold climbs with the throttle stick | see §6 | ground-station "virtual stick" take-off: additive, no core change; on-board take-off: **core change** | 0 / ~120 lines in `core-autopilot` + tests | owner decision D2 |
| No log flash | log writer needs a W25Q in the image | — | additive: no `flash0` in the image = no on-board log (the writer is already optional) | 0 | no flight log for the first hops (owner decision D6) |
| Application offset | links at 0x08000000, boot CRC uses `FLASH_BASE` | link at 0x08004000 and set VTOR | **not behind the board image** (link time): a second link variant (build feature choosing `memory.x`, `FLASH_BASE` from the linker) | ~30 lines (`build.rs`, `memory.x` variant, 2 lines in `main.rs`) | breaks "one binary for every board" (ADR-0008): owner decision D1 |
| Battery from syslink | the battery work on another branch adds an ADC task and a battery field to `Inputs` | the syslink task fills the same field from `PM_BATTERY_STATE` | additive once that field exists | ~15 lines in `syslink.rs` | 1S thresholds (§8) |
| HSE on the brushless | `clocks(hse_mhz)` with a crystal | HSE bypass if the nRF clock is used | additive (one image flag) if needed | ~10 lines | unconfirmed clock source (§3) |
| Vehicle model for INDI | `VEH_PROP_IN` 2..30, power law between 5 and 10 inch | a nano class model | **core change** (`core-vehicle`) | ~40 lines + tests | owner decision D3 (§9) |
| Height from a range sensor | — (barometer only) | `Inputs` range field, estimator fusion, VL53L1x driver | **core change** for the input and fusion | ~150 lines core + driver | owner decision D5 (§6.2) |

## 6. The no-stick take-off, hover, land

### 6.1 What the core does today

(As written on 2026-11-18, before D2 changed; what changed on
2026-11-19 is in 6.6.)

- **Arming** needs a fresh RC frame and the throttle stick low
  (`arm_reject_reason`: `RcMissing`, `ThrottleNotLow`). "No RC ever" is
  refused.
- **Arm** goes to Stabilize. AltHold holds height with the throttle stick
  centred and climbs/descends with it; a take-off from the ground in
  AltHold happens when the stick is raised (`manual_takeoff_landing`).
- **Land** (`Command::Land`) works from any armed mode with a height
  estimate, descends at `FS_DESCENT_VEL`, detects touchdown and disarms.
- **Take-off command**: `Command::Takeoff` is in `core-types` but is
  refused (`ModeUnsupportedForVehicle`) outside Mission; Mission needs a
  horizontal position (`can_return`), which the Crazyflie does not have.
- **RC loss** while armed: Hold for `FS_HOLD_T`, then Return (needs
  position), else Land, else Descend (F7, F10).

### 6.2 Two ways to a commanded take-off

**A. Virtual sticks from the ground station (no core change).** OxiDeck
streams MANUAL_CONTROL at 10..20 Hz through the tunnel; the firmware turns
it into `RcInput` as the SITL bridge does. The "take-off" button is a
ground-station sequence: arm (throttle low), AltHold, throttle above
centre until the telemetry height reaches the target, centre (hold),
after the hover time `Land`. Link loss at any point → RC lost → Land. Cost:
none in the core; the height loop's set point is closed through the link
(the climb rate itself is on board), so a slow or jittery BLE link makes
the reached height less exact, not unsafe.

**B. On-board take-off in AltHold (core change, owner decision D2).**
Accept `Command::Takeoff { alt_m }` when armed, landed and in Stabilize or
AltHold with a height estimate: enter AltHold with the height set point
at landed height + `alt_m` (clamped to a parameter ceiling), climb at the
AltHold climb rate, hold; an optional time limit ends in Land. Uses only
what AltHold already has (height set point, climb controller, landing
detection); about 120 lines in `core-autopilot` plus SITL tests, one new
parameter (take-off hover time limit). It still needs RC presence
(stream) for arming unless D2 also relaxes that.

Recommendation (2026-11-18): **start with A** (it needs nothing from the
core and exercises the link-loss path), and take B if the owner wants the
height loop on board before the first hop. **Changed 2026-11-19: B**, with
arming without RC, see 6.6 and D2.

### 6.3 Height sensing on a 30 g vehicle indoors

- **Barometer alone.** BMP388 at the datasheet's "drone" setting (normal
  mode, pressure x8, temperature x1, IIR 2, 50 Hz) has a typical RMS
  noise of **11 cm** [S12]. Ground effect and propeller wash change the
  static pressure at the board when the motors run near the floor; the
  size of that offset on a Crazyflie is not documented by Bitcraze and is
  **unmeasured**. Bench step before flight: hold the vehicle at 5, 20 and
  50 cm above the floor with the motors at hover thrust and log the
  barometer (propellers on, vehicle restrained). A hover at 0.3..1 m on
  the barometer alone is possible only if that offset is a few cm.
- **What Bitcraze relies on.** Autonomous flight on the stock firmware
  uses the **Flow deck v2**: a VL53L1x time-of-flight sensor (up to 4 m,
  "within a few millimeters") and a PMW3901 optical-flow sensor, fused in
  the stock EKF; 1.6 g, mounted under the drone [S23]. The Z-ranger deck
  v2 (ToF only) is now listed under old products [S24].
- **Minimum recommended:** a ToF height sensor (Flow deck v2) for anything
  above a 0.3 m hop; barometer alone only for the first hop at 0.3 m with
  the limits of §6.5.
- **Supporting the ToF sensor.** The deck's I2C bus is the expansion
  I2C1 (PB6/PB7), shared with the EEPROM [S3]. A range input is general
  (also a downward rangefinder on other vehicles): a `RangeSample`
  (distance m, quality, timestamp, sensor id) in `Inputs` and a height
  fusion in the estimator (height above ground, gated by tilt and range).
  That is a **core change** (owner decision D5). The VL53L1x itself: ST
  publishes no register map; the datasheet points to ST's driver, and
  open-source drivers (Linux IIO, a Rust port) take the start-up
  configuration bytes from ST's "Ultra Lite Driver" (STSW-IMG009) [S25].
  So a driver cannot be written from register-level documentation alone;
  it would mean porting the ULD's configuration table, whose licence
  terms were not confirmed here. Not written in this work (owner decision
  D5, together with the licence check).

### 6.4 Horizontal drift without position sensing

Without flow or GNSS the horizontal velocity is not measured; the
estimator's drag fusion (F8) bounds the tilt error, not the drift.
Attitude is held level, so the vehicle drifts with its trim error and
any air movement: expect it to wander by tens of centimetres in a few
seconds (not measured; it depends on the accelerometer calibration and
the level trim). Bounding the risk, since nobody is on the sticks:

- low height (0.3 m first, 0.5..1 m later), short hover (3..5 s), then
  Land;
- limits that end the test: tilt above 20° or height above target + 0.3 m
  → Land; the existing geofence ceiling at 1.5 m (parameter);
  `FS_HOLD_T` 0;
- a tether (a light thread to a weight on the floor, length = target
  height + 0.2 m), or a net around a 2 x 2 m area, soft floor (foam mat),
  people outside the area, the kill command one key away;
- the six-side accelerometer calibration and a level-surface gyro
  calibration just before the hop.

### 6.5 The link's minimum guarantee

Latency matters little. The link must guarantee: (1) the kill/disarm and
the Land command reach the vehicle (acknowledged by COMMAND_ACK; the
ground station repeats until acknowledged); (2) a silent ground station
makes the vehicle land on its own within `RC_TIMEOUT_T` + `FS_HOLD_T`
(0.5 s + 0 s) with virtual sticks (A), or within the heartbeat timeout
+ `FS_HOLD_T` (3 s + 0 s) with the commanded flight (B, `RC_NEED` 0);
(3) telemetry of height, attitude, mode and battery at a few Hz. Over
either Crazyradio or BLE.

### 6.6 The commanded flight (D2 option B, 2026-11-19)

Implemented on the host (core, firmware build, SITL; not run on a
vehicle):

- **`RC_NEED`** (default 1, today's behaviour). With 0 the ground
  station is the supervising link: arming needs no RC frame and no
  throttle stick, but a ground-station HEARTBEAT (`MAV_TYPE_GCS`) within
  3 s (`RejectReason::NoGroundStation`); the platform feeds each one as
  `Inputs::gcs_heartbeat`. While armed, 3 s without one
  (`Event::GroundStationLost`) takes the RC loss's path: from a mode the
  operator flies or Mission the hold for `FS_HOLD_T`, then Return when
  possible, else the landing in place, else the level descent; on the
  ground the disarm 1 s later. The 3 s is a constant (`GCS_TIMEOUT`:
  three missed 1 Hz heartbeats; the parameter table is nearly full and
  `RC_TIMEOUT_T` is the RC frame rate's). A transmitter that is there
  keeps its rules and, once used in a flight, its own loss.
- **No sticks**: an RC stick is read only from a fresh frame. Arming
  enters Stabilize, where no stick is the throttle at the bottom: the
  motors idle on the ground and the idle disarm (`DISARM_IDLE_T`) runs.
  Stick modes stay refused without fresh frames (`RcMissing`), so none
  can be entered in the air; a lost height in AltHold goes to the
  failsafe's level descent instead of Stabilize when there are no
  sticks.
- **`Command::Takeoff { alt_m }`** (MAVLink `NAV_TAKEOFF`, param7):
  armed, landed, Stabilize or AltHold, height estimate; AltHold with the
  set point at the ground reference (`home_alt_m`, where
  `Outputs::height_m` is zero) plus `alt_m`, clamped to **`TKO_ALT_MAX`**
  (default 2 m: a commanded flight with no pilot on the sticks and no
  position stays low, where a fall is short and a barometer-only height
  is still close to the truth) and the fence ceiling. AltHold's own climb
  control and landing detection, level attitude, no time limit (the
  ground station sends Land; the "optional time limit" sketched in 6.2 B
  was not added, so `RC_NEED` and `TKO_ALT_MAX` are the only new
  parameters). Amended 2026-11-24 (DL70): `TKO_ALT_MAX` is no longer a
  ceiling but PX4's take-off altitude (`MIS_TAKEOFF_ALT`, 2.5 m), the
  height a take-off without a height climbs to; the Crazyflie keeps 2 m
  as its own setting (`docs/vehicles/crazyflie-2-1.md`).
- **Bench profile**: a take-off with the propellers off is accepted; the
  climb controller winds the motors up to the bench limit (30 % then, 50 % since 2026-11-19), Land
  brings them down, the 60 s arm limit still holds.
- **SITL** (nano plant, 500 Hz, barometer only): take-off to 0.3 m,
  height error 0.046 m in a 5 s hover, touchdown 0.65 m/s; ground station
  closed in the hover or silent in the climb: landed by itself. Scenarios
  in `scenarios/gcs/`. Horizontal drift in the 5 s hover: 4.7 m in the
  simulation with 0.2 m/s gusts, far more than 6.4 guessed: the tether
  or net of 6.4 is not optional.
- **Virtual sticks (A) still work** with either `RC_NEED`: they are an
  RC transmitter to the core.

### 6.7 First flight by thrust hop (2026-11-19)

**Why.** The commanded dry run on the Crazyflie (work-packages, "Bench
notes (2026-11-19): commanded flight, first steps on the Crazyflie")
showed the barometer reading 0.8..1.2 m low with the motors at 25..29 %
(propeller wash raises the pressure, thrust-dependent): a height loop
near the ground keeps adding thrust, and Land did not end on the desk.
The owner's first flight is therefore: leave the ground by a few
centimetres, stay level, come down, commanded from the computer, no RC,
on the USB tether. Implemented on the host (core, firmware build, SITL;
not run on a vehicle):

- **`Command::ThrustHop { ceiling, ramp_s, hold_s }`** (MAVLink 31012,
  `MAV_CMD_USER_3`: param1 ceiling, param2 ramp s, param3 hold s; no
  standard command has an open-loop thrust form). No height estimate is
  used. Accepted armed, landed, in Stabilize, with a valid attitude, no
  failsafe, no hop running, battery not critical, no fence action.
  Arguments clamped: the ceiling to idle .. 1 (and the bench cap under
  the bench profile), the ramp to 0.2..5 s, the hold to 0..10 s; not
  finite, or a ceiling not above zero, is refused. The ceiling is the
  **motor command every motor gets when level** (`cmd = sqrt(thrust /
  max)`, so collective = n x max x ceiling^2): what the ESCs receive.
- **Profile**: linear from `MOT_IDLE` to the ceiling over the ramp,
  hold, the same rate down, then the core disarms. Level target, yaw rate
  zero, no tilt compensation, the sticks not read.
- **Where it lives**: an internal state of Stabilize (`Autopilot::hop`),
  not a new flight mode: no flight-mode wire tag, no `custom_mode`, no
  guide steps, the operator's mode stays Stabilize. Seen through the
  events `ThrustHopStarted` (the clamped arguments) and `ThrustHopEnded
  { reason }` (log tags 31, 32) and their STATUSTEXT lines (`thrust hop:
  to 45%, ramp 1.5 s, hold 2.0 s`, `thrust hop: <why>, ramping down`).
- **Superseded in part by ADR-0030 (2026-11-19):** the hop is flown by
  PX4's rate loop (a PID) like every mode, its integrator frozen only at
  idle + 0.01 (PX4's maybe-landed rule); the proportional-only law below
  and the thrust-gain learning went with INDI. The ceiling is still the
  motor command every motor gets when level.
- **Superseded in part by HL1 (2026-11-21)**, after three tip-overs of
  three at 70 % on the bench: the rate integrator is held at zero until
  the level reaches 90 % of hover (ArduPilot's take-off rule), and the
  end of a hop that left the ground is no longer the same-rate ramp
  down (a fall, 2.0 m/s in SITL at 0.72): with a valid attitude and
  vertical estimate it is Land (the mode turns Land), without a vertical
  estimate a slow ramp from just under hover. A hop still on the ground
  ramps down as before. This puts the barometer back in the loop at the
  end of a hop, which 6.7 avoided because of the propeller-wash error
  seen on 2026-11-19; so the estimator now has PX4's and ArduPilot's
  ground-effect dead zone (a barometer reading up to 4 m below the
  estimate is not believed during a hop, a take-off or a landing
  descent, and 10 s after). In SITL with a wash model fitted to that
  bench observation it lets Land end; on the vehicle it is to be seen
  (work-packages, HL1).
- **Spin direction and output order (2026-11-19):** the board file states
  them (`[out.motor] positions = [1, 4, 2, 3]`, `spin = "frame"`, image
  record 8), so a fresh board needs neither `OUTn_FUNC` nor any direction
  parameter. The Crazyflie's rotors turn as the core's quad X table
  (front right and rear left counter-clockwise), the directions PX4's
  Crazyflie 2.1 airframe (4901) gives; the bench note that read a reversed
  yaw from `MOT_REV` 1 is not explained by it: `MOT_REV` is sent as DShot
  direction commands and does nothing on brushed outputs. To be checked
  on the next logged hop (the yaw torque against the yaw acceleration).
- **Ground and integrators**: the core cannot tell the ground from the
  air without a height, and INDI builds up moment while the ground holds
  the vehicle (in a host test a 2-degree attitude error held against the
  ground gave a 59 times larger moment after 0.5 s than the proportional
  law, more than half the nano's roll authority). So the hop runs the
  rate loop **without its increment** (`update_yaw_rate_direct`: moment =
  I x K_rate x (rate target - filtered gyro), the attitude P loop on top),
  on the ground and in the air alike: it cannot wind up; the price is
  INDI's disturbance rejection (a steady asymmetry leaves a small steady
  tilt, about 1 degree estimated for a 2 % motor mismatch on the nano). No
  thrust-gain learning during a hop. `landed` turns false (no zero-speed
  hint, a plain disarm refused) once the level thrust reaches 90 % of the
  model's hover. Airmode stays `ALLOC_AIRMODE`; the proportional moments
  on the ground are a fraction of a percent of the authority, so the
  airmode's thrust raise is negligible there.
- **Ends early** by ramping down from where it is at the same rate:
  `Land` (no Land mode is entered), the supervising link lost (ground
  station, or RC once it supervises; no failsafe mode), battery critical
  (whatever `BAT_CRIT_ACT`), attitude lost (rate damping only on the way
  down). Disarm, forced disarm, kill switch, the 60 s bench limit and the
  tilt cut-off stop the motors at once (`Disarmed`); another mode taking
  over drops it (`ModeChanged`). A second hop and a take-off are refused
  while one runs.
- **Bench profile**: a hop is allocated within the cap and handed to
  the squeeze through its exact inverse: its ceiling is the output (at
  most the cap) and its roll and pitch authority inside the cap is whole
  (squeezed it would be about a fifth).
- **Bench cap 30 % to 50 % (owner, 2026-11-19)**: 30 % did not lift the
  vehicle, so a tethered first flight under the profile was not possible,
  and without the profile the board does not arm on the cable (USB power
  hold) nor without Remote ID. `BENCH_MOTOR_MAX` is 0.5; everything else
  of the profile stays (no Remote ID, 60 s, the USB power hold waived,
  the armed log pace for the USB stream).
- **Tilt cut-off** (new, every multirotor): armed in a self-levelling mode
  (not Manual), with a valid attitude, a tilt beyond 60 degrees (or
  `STAB_TILT_MAX` + 20 if that is more) for 0.3 s in a row disarms
  (`Event::TiltCutoff`, critical, log tag 33, `TILT CUT-OFF: <deg> deg,
  motors stopped`).
- **SITL** (nano plant, 500 Hz, barometer only, no RC): the plant hovers
  at a level command of 0.70 (sqrt(0.294 N / 0.6 N)); ceiling 0.72, ramp
  1.5 s, hold 0.3 s: up 0.055 m, tilt under 0.1 degree, touchdown 0.60
  m/s, disarmed by itself. Open loop is sensitive: 0.74 with a 0.6 s hold
  went to 0.45 m and touched down at 2.3 m/s; 0.73 without a hold stayed
  down. Scenarios `thrust_hop`, `thrust_hop_link_loss`,
  `thrust_hop_tip_over` in `scenarios/gcs/`.
- **Bench procedure** (not run yet): `BENCH_PROFILE` 1 (cap 50 %),
  `RC_NEED` 0, `FS_HOLD_T` 0, gyro calibrated, the USB cable as the
  tether, the log streamed (`logget --stream`), OxiDeck's Hop panel on
  "Thrust hop". (1) Propellers on, the vehicle **weighted down** on a flat
  desk: 20 %, ramp 1.5 s, hold 1 s; then 30, 40, 50 %. Pass: the `thrust
  hop: to` line, the four outputs together within a few percent through
  the whole hold (no drift between them: nothing winds up), the disarm by
  itself. Then Land in the hold, OxiDeck closed in the hold (ramp down
  3 s later), Stop motors: each stops it as described. (2) **Free**, on
  the tether with slack, in a net or a clear area: start about 10 points
  under the level where the weighted vehicle got light, ramp 1.5 s, hold
  0.5 s; raise in steps of 2..3 points until it leaves the ground by a few
  centimetres; keep the hold at 0.5 s or less near the hover (open loop:
  in SITL 2 points over hover with a 0.6 s hold went to 0.45 m). Land or
  Stop motors on any tilt or drift. The nano model hovers at 0.70; if the
  real vehicle does not lift at the 50 % cap, raising the cap again or
  flying without the profile is the owner's decision.

## 7. The PWM output path (brushed motors now, servos later)

One timer-PWM output kind next to DShot, selected **per output in the
board image**; the DShot path and the GEPRC image do not change.

- **Modes of the same path:** brushed (high frequency, duty 0..100 %) and
  servo / PWM ESC (50..400 Hz, 1000..2000 µs pulses). The stock Crazyflie
  firmware runs its brushed motors at **84 MHz / 256 ≈ 328 kHz with 8-bit
  resolution** [S13, S13b]. Oxipilot does not have to copy that: the
  MOSFET stage has a 10 kΩ gate pull-down and 47 Ω series resistor [S1],
  which a lower frequency drives as well; the choice (e.g. 32 kHz with
  11-bit resolution, still above hearing) is made on the desk by measuring
  hover current and smoothness. To be decided with D7.
- **Board schema additions (needed, not made yet):** the output protocol
  list gets `brushed` (today `pwm` exists and means servo-type PWM);
  optional `pwm_hz` per output group; boardlint checks that every output
  on one timer has the same frequency (timers are shared). The image
  format gains one byte per output (frequency class) and a version bump.
  A UART function `syslink` and a GPIO input for its flow-control pin
  (`[uart.usart6] flow = "PA4"`) are the other schema additions.
- **Thrust to duty:** the core's motor command is normalised thrust
  (`[0, 1]`, thrust proportional to the command squared in the vehicle
  model). For a brushed motor the platform maps the command to duty with
  battery compensation: the stock firmware converts the requested thrust
  to a motor voltage through a cubic fit and divides by the measured
  battery voltage, and below 2.0 V it outputs zero [S13]. Oxipilot's own
  form: duty = command × V_ref / V_batt, clamped to 1, V_batt from
  `PM_BATTERY_STATE` filtered, V_ref the 1S full-charge reference
  (parameter). The core's learned thrust gain absorbs the rest.
- **Safety on a brushed vehicle** (motors cannot be disarmed at an ESC):
  - At reset and in DFU the STM32 pins are inputs (high impedance); the
    10 kΩ gate pull-down holds every MOSFET off [S1]. So zero output at
    boot, in ROM DFU, during the bootloader and after a watchdog reset is
    guaranteed by the hardware, not by software.
  - The firmware configures the pins as timer outputs only after the duty
    registers are 0, and on a fault (panic, platform fault, watchdog)
    the pins go back to inputs or low. The panic handler and the
    watchdog's reset already stop the loop; the PWM path adds "compare =
    0, then pins to input" in the panic handler.
  - Disarmed means compare = 0, every step; the motor test keeps its
    interlocks.
  - Pins must never float high: with the pull-down they cannot drive the
    gate on; push-pull output when active.
- **Brushless model:** no PWM; DShot as on the GEPRC. The stock firmware
  uses bidirectional DShot and open-drain pins [S13]; Oxipilot's DShot
  (push-pull, unidirectional) is to be checked against the ESC's 1 kΩ
  pull-up to battery on `RC_IN` [S2] before connecting: **unconfirmed**
  whether push-pull 3.0 V against a pull-up to the 1S battery is safe for
  the pin (the F405 pins are 5 V tolerant except PA5 [S3]; PA1, PB11,
  PA15, PB10 are not PA5).

## 8. Battery (1S)

`PM_BATTERY_STATE` gives the voltage at 100 Hz [S7]. 1S thresholds for the
low-battery work on the other branch (parameters there): warn at 3.5 V,
land at 3.3 V, both under load; the stock brushed bench data shows the
supply falling to 3.30 V at 93.75 % duty on a bench supply with cable
loss [S26], so thresholds must be compared to voltage under hover load,
not at rest. Charging state (flag bit 0) and USB power (bit 1) refuse
arming, except under the bench profile (owner, 2026-11-19: bench runs
are done on the cable). All values are proposals to be set in that branch's parameters.

## 9. Vehicle model for INDI

**Superseded by ADR-0030 (2026-11-19):** there is no vehicle model in the
control path any more; `VEH_PROP_IN` is gone. The numbers below stay as
the simulator's nano plant (`sim_vehicles::QuadParams::quad_nano`).

`VEH_PROP_IN` has a lower bound of 2 inches; the Crazyflie's propellers
are 47 mm (1.85 in) on the 2.1+ and 55 mm (2.17 in) on the brushless.
`MultirotorParams::for_prop` extrapolates the 5- and 10-inch anchors.
Measured on the host (`for_prop` called with these sizes, 2026-11-18):

| `prop_in` | mass | arm | Ixx | max thrust / motor | thrust·arm/Ixx |
|---|---|---|---|---|---|
| 1.85 (clamped to 2) | 0.147 kg | 0.039 m | 5.7e-5 kg·m² | 7.86 N | 5420 rad/s² |
| 2.17 | 0.168 kg | 0.043 m | 7.6e-5 kg·m² | 8.03 N | 4519 rad/s² |

The real vehicles: 29 g (2.1+) [S4] and 34..37 g (brushless) [S5]; the
brushless motors give "up to 30 grams thrust" each, 0.29 N [S5]. The
Bitcraze thrust-stand table for the brushed motors reaches 57.9 g at
93.75 % duty [S26] (the page does not say whether per motor or for the
vehicle; for a 29 g vehicle per motor would mean thrust/weight 8, so it
reads as the whole vehicle: about 0.14 N per motor). A paper citing the
ETH identification gives an arm of 39.73 mm and principal inertias around
1.4e-5 kg·m² for the Crazyflie 2.0 [S27] (secondary source). With those,
thrust·arm/Ixx is about 400 rad/s² for the brushed vehicle against the
model's 5420: the extrapolated model is **about 13 times too large**, and
`for_prop`'s own documentation says a model larger than the vehicle
oscillates. Extending the power law below 2 inches makes it worse, not
better (the 5→10 inch law does not hold for coreless motors).

Decision proposed (owner decision D3, core change): add an explicit
**nano anchor** to `core-vehicle` (Crazyflie-class numbers: mass,
arm, inertia, thrust, motor time constant, from the sources above and
measured on the desk where possible) used for `VEH_PROP_IN` below 3,
with the power law between it and the 5-inch anchor; lower the bound to
1.5. Simulation needs the same anchor in `sim_vehicles` (a nano plant)
and SITL tests of take-off, hover and land on it before any flight.

**As built (CF6, 2026-11-18):** the anchor `quad_x_nano` (30 g, arm
46 mm, inertia 1.66e-5 / 1.66e-5 / 2.93e-5 kg·m², 0.15 N per motor,
0.006 m, 30 ms) at 1.77 inches (45 mm) is used **below 2 inches**, not
below 3: from 2 inches up every model keeps its numbers (existing
vehicles and their SITL tests unchanged), at the price of a step at the
class boundary. The bound of `VEH_PROP_IN` is 1. The class is chosen
by that parameter only, never by the board.

## 10. Loop rate and size budget

- **Flash/RAM:** same F405; the current image is 220960 B flash / 61468 B
  RAM of 1 MB / 128 KB (work-packages size history). The application
  offset costs 16 KB of flash. The drivers and `oxi-crtp` add an
  estimated 5..10 KB when linked (not linked yet, so not measured).
- **I2C bus time (computed, to be measured):** the IMU is on I2C at
  400 kHz. Reading accelerometer (6 bytes) and gyro (6 bytes) is two
  write-read transfers of 9 bytes each (address, register, address, 6
  data) = about 2 x 83 bit times = **~0.42 ms per sample**. In a 1 kHz
  step whose worst case is 0.47 ms today (GEPRC), a blocking read leaves
  about 0.1 ms margin. Options, in order: (a) read the IMU in the I/O
  executor with the I2C interrupt/DMA and hand the sample to the loop
  through a `Topic` as the barometer already does; (b) a 500 Hz loop on
  the Crazyflie. Owner decision D8 after measuring on the desk. The
  barometer shares the bus at 50 Hz (one 9-byte read).

## 11. Staged plan

Steps, with who can do them (code = host, desk = drone on the desk with
propellers off unless stated, flight). Stages marked **both** are the same
for both models.

| Id | Step | Who | Models | Done when |
|---|---|---|---|---|
| CF0 | This ADR, BMI088 and BMP388 drivers, `oxi-crtp` | code | both | **done** 2026-11-18 (host tests only) |
| CF1 | Owner answers D1..D8; identify the model (§1) and the radio/decks | owner | both | answers written into this ADR |
| CF2 | Board schema: `brushed` protocol, `pwm_hz`, `syslink` UART function with flow pin; `boards/crazyflie-2-1.toml` (and `-bl`) accepted by boardlint; image v4 | code | both | boardlint green with the new boards; GEPRC image byte-identical |
| CF3 | Link variant at 0x08004000 (D1) | code | both | `dfu-util -s 0x08004000:leave` image builds; size row |
| CF4 | IMU on I2C in `setup_imu`; syslink task (flow control, autoupdate, battery, RSSI, `RcInput` from commander setpoints and MANUAL_CONTROL); MAVLink over CRTP (D4) | code | both | host tests of the task logic; firmware builds |
| CF5 | Brushed PWM output (2.1+) / DShot on TIM2 (brushless) | code | differ | host tests of duty mapping and safe states |
| CF6 | Nano vehicle model + nano SITL plant (D3); on-board take-off if D2 | code | both | SITL take-off/hover/land at 0.3 m and link-loss landing pass. Virtual sticks done 2026-11-18; commanded take-off (D2 B, `RC_NEED` 0) done 2026-11-19 in SITL and scenarios |
| CF7 | Desk: stock firmware backed up? (Bitcraze release version noted), flash Oxipilot by DFU at 0x08004000, USB MAVLink, IMU/baro values, battery over syslink, link over the owner's radio or BLE, LEDs | desk | both | each item seen in OxiDeck; stock firmware restored once and Oxipilot flashed again |
| CF8 | Desk: motor order and direction (props off, `MAV_CMD_DO_MOTOR_TEST`), PWM frequency and hover current, stick/axis signs, kill command, link-loss → motors stop on the ground | desk | differ (PWM vs DShot) | each check logged |
| CF9 | Desk: barometer offset with props on, vehicle restrained, at 5/20/50 cm (§6.3) | desk | both | offset measured; decides baro-only vs ToF for CF10 |
| CF10 | First hop: tethered, 0.3 m, 3 s hover, Land; then 0.5 m | flight | both | landed by itself three times; log or telemetry kept |
| CF11 | Flow deck v2 height (D5) and longer hovers | code + flight | both | hover at 1 m for 20 s |

**Bench procedure before CF10:** fresh battery (> 4.0 V at rest);
calibrations done on a level surface; telemetry shows level attitude and
a steady height; motor test with props on at 10 % while held; kill
command tested on the ground with motors spinning at idle; link-loss
tested (ground station closed) → motors stop on the ground; area netted
or tethered, floor soft, people outside; geofence ceiling 1.5 m;
`FS_HOLD_T` 0; take-off height 0.3 m; for the commanded flight
`RC_NEED` 0 and a dry run with the propellers off first (bench profile:
arm, `NAV_TAKEOFF` 0.3, motors rise to at most 50 %, `NAV_LAND`, disarm;
then the ground station closed after a take-off: the vehicle lands and
disarms by itself).

**What can be host-tested now:** everything in CF0, the schema and lint
work (CF2), the syslink task logic and RC mapping (CF4) against
`oxi-crtp`, the duty mapping and safe states (CF5), the nano model and
SITL (CF6). The desk is needed from CF7 on.

## 12. Recommendation: which model first

**The brushed Crazyflie 2.1+.** It is the one the owner probably has, it
is the lightest (29 g, smallest energy in a crash), and its motor stage
is safe by hardware: a gate pull-down holds the motors off in every state
where the STM32 is not actively driving them (reset, bootloader, DFU,
fault). Its cost is the one new output path (PWM), which the project
wants for servos anyway. The brushless model is the better flyer and
needs no new output path (DShot exists), but it adds four ESCs with their
own firmware, an unconfirmed clock source and an unconfirmed DShot
electrical compatibility, and more energy (37 g, 55 mm propellers at
10000 KV). Everything except the motor output and the vehicle numbers is
shared, so choosing the 2.1+ first does not cost the brushless path.

## Decision

Make the Crazyflie 2.1+ the first-flight vehicle, the brushless model
the second; take off by command with the height loop on board (D2 B,
changed 2026-11-19 from virtual sticks), the ground station's heartbeat
as the supervising link with the RC-loss chain's structure as the
link-loss rule (`RC_NEED` 0), and MAVLink 2 tunnelled in CRTP as the
telemetry and command link. Add only
additive pieces behind the board image; the items marked as owner
decisions below are not done until answered.

## Open decisions for the owner

**Answered 2026-11-18: accepted with the recommendations.** D1 keep
Bitcraze's bootloader, firmware at 0x08004000 (a second link variant,
chosen by the board file's `app_offset`); D2 ground-station virtual
sticks first (**changed 2026-11-19 to B**, below); D3 add the nano
vehicle class; D4 the MAVLink transport
split is accepted; D5 barometer first, no range input yet; D6 no
on-board log at first; D7 the stock 328 kHz / 8-bit PWM (`pwm_hz =
328125`); D8 a 500 Hz loop on the Crazyflie (`loop_hz = 500`). The
questions as they were asked:

- **D1** Application offset: second link variant at 0x08004000 (proposed),
  or one binary for every board at 0x08004000 with a small boot stub on
  other boards, or overwriting the Bitcraze bootloader (recoverable only
  by DFU)?
- **D2** Take-off: ground-station virtual sticks first (no core change),
  or an on-board `Takeoff` in AltHold now (~120 lines in the core)?
  **Answered again 2026-11-19: B, with arming without RC.** The owner
  prefers commands from the computer (arm, take off to a height, land)
  over streamed sticks; and the Bluetooth tunnel measured about 470 B/s
  (book, MAVLink contract, radio transport), so closing the height loop
  on board, with only commands and a 1 Hz heartbeat on the link, is also
  the robust choice. Done as 6.6.
- **D3** Vehicle model: add a nano anchor to `core-vehicle` (core change)?
- **D4** MAVLink over CRTP needs a small transport split in
  `mavlink_link` (~100 lines changed in `main.rs`): accept, or a native
  CRTP command subset instead (a second protocol in OxiDeck)?
- **D5** Range sensor: add a range input and height fusion to the core,
  and port ST's VL53L1x configuration after a licence check, or stay on
  the barometer for the first hops?
- **D6** Flight log: no on-board log for the first hops (telemetry only),
  a low-rate log over the radio, or the microSD deck?
  **Superseded 2026-11-19 for a tethered flight by ADR-0028:** the log
  streams over the USB cable (the board file declares the USB stream as
  the Crazyflie's log destination); a free flight still has no log, and
  the radio never carries it.
- **D7** Brushed PWM frequency: copy the stock 328 kHz / 8 bit, or choose
  on the desk (e.g. 32 kHz / 11 bit)?
- **D8** IMU on I2C: move the IMU read to the I/O executor (proposed) or
  run the Crazyflie at 500 Hz?

## Consequences

- One more output kind and one more UART function in the board schema;
  a second link variant if D1 is taken as proposed.
- The Crazyflie flies without a position source; drift is bounded by
  procedure, not by control.
- The firmware gets a second MAVLink transport; OxiDeck needs a CRTP
  transport (its own plan).

## Alternatives and why they were rejected

- **Port to the stock Crazyflie firmware's structure** (use its commander
  and stabiliser): not Oxipilot.
- **A native CRTP telemetry subset** instead of the MAVLink tunnel: a
  second protocol on both sides for the same content (kept as D4's
  alternative).
- **Brushless first:** see §12.
- **Overwriting Bitcraze's bootloader** to keep one link address: works,
  but every return to stock then needs DFU at two addresses; kept as a D1
  option, not proposed.

## Appendix A: draft board files

The draft as written before CF2, kept for the record. The schema can
express it now (`brushed` with `pwm_hz`, UART `syslink` with `flow`,
`flow_pull_up` and `baud`, `[board] app_offset` and `loop_hz`,
`[led.<name>]`), and the file is `boards/crazyflie-2-1.toml`. It differs
from the draft by D7 (`pwm_hz = 328125`, not 32000), D1 (`app_offset =
0x4000`), D8 (`loop_hz = 500`), the 1 Mbaud and the pull-up on the
syslink port, and the four further LEDs. The brushless file is not added
yet: its clock source (§3) and DShot against the ESC's pull-up are
unconfirmed, and its TIM2 motor channels have no DMA entries in the MCU
table. Before CF2 a `pwm` motor output and a UART without function would
have passed boardlint but meant something else (servo PWM; an unused
port), which would have been bending the schema silently.

```toml
# SPDX-License-Identifier: BSD-3-Clause
# DRAFT, needs CF2 schema changes. Crazyflie 2.1 / 2.1+ (brushed),
# schematic Rev.B (ADR-0024 sources S1, S3).
[board]
name = "Bitcraze Crazyflie 2.1"
mcu = "stm32f405"
uid = "crazyflie-2-1"
hse_mhz = 8           # X1 8 MHz (S1)
led = "PC1"           # green L, lit when low (S1)

[bus.i2c3]            # BMI088 + BMP388 (S1)
scl = "PA8"
sda = "PC9"

[bus.i2c1]            # expansion I2C, EEPROM 0x50, decks (S1, S3)
scl = "PB6"
sda = "PB7"

[uart.usart6]         # syslink to the nRF51, 1 Mbaud (S7, S14)
label = "nRF51"
tx = "PC6"
rx = "PC7"
default = "syslink"   # NEW function (CF2)
flow = "PA4"          # NEW: input, high = stop sending (S14)

[uart.usart3]         # expansion UART1 (S3); instance to be checked by boardlint
label = "E_TX1/E_RX1"
tx = "PC10"
rx = "PC11"

[uart.usart2]         # expansion UART2 (S3)
label = "E_TX2/E_RX2"
tx = "PA2"
rx = "PA3"

[sensor.imu0]
type = "bmi088"
bus = "i2c3"
addr = 0x18           # accelerometer; the gyroscope (0x68/0x69) is found by the driver
rotation = "cw0"      # to be confirmed on the desk

[sensor.baro0]
type = "bmp388"
bus = "i2c3"
addr = 0x77

[out.motor]
pins = ["PA1", "PB11", "PA15", "PB9"]   # M1..M4 (S1, S13)
protocol = "brushed"  # NEW (CF2)
pwm_hz = 32000        # NEW (CF2), D7
```

Brushless (Rev.G): the same with `uid = "crazyflie-2-1-bl"`, M4 on
`"PB10"`, `protocol = "dshot600"` (all on TIM2, S2/S13), `type =
"bmp388"` (the driver accepts the BMP390's id), and the HSE question of
§3 settled first.

## Sources

- [S1] Bitcraze, Crazyflie 2.1 schematics Rev.B (2018-12-07), CC-BY-NC-SA 4.0: <https://www.bitcraze.io/documentation/hardware/crazyflie_2_1/crazyflie_2.1_schematics_rev.b.pdf>
- [S2] Bitcraze, Crazyflie 2.1 Brushless schematics Rev.G (2024-08-12): <https://www.bitcraze.io/documentation/hardware/crazyflie_2_1_brushless/cf2.1_bl_schematics_Rev.G.pdf>
- [S3] Bitcraze, Datasheet Crazyflie 2.1, Rev 3: <https://www.bitcraze.io/documentation/hardware/crazyflie_2_1/crazyflie_2_1-datasheet.pdf>
- [S4] Bitcraze, Datasheet Crazyflie 2.1+, Rev 1 (reseller copy): <https://cdn.robotshop.com/media/B/BCZ/RB-Bcz-25/pdf/crazyflie_2_1_plus-datasheet.pdf>
- [S5] Bitcraze, Datasheet Crazyflie 2.1 Brushless, Rev 3 (reseller copy): <https://cdn.robotshop.com/media/B/BCZ/RB-Bcz-25/pdf/crazyflie_2_1_brushless-datasheet.pdf>
- [S6] Bitcraze, Crazyflie 2.1+ product page (links the 2.1 Rev.B schematic): <https://bitcraze.io/products/crazyflie-2-1-plus/>
- [S7] Bitcraze, Syslink protocol: <https://www.bitcraze.io/documentation/repository/crazyflie2-nrf-firmware/master/protocols/syslink/>
- [S8] Bitcraze, DFU update of the STM32F405: <https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/development/dfu/>
- [S9] Bitcraze, Getting started with the Crazyflie 2.x: <https://www.bitcraze.io/documentation/tutorials/getting-started-with-crazyflie-2-x/>
- [S10] Bitcraze blog, Introducing the new Crazyflie 2.1+ (2024-08): <https://www.bitcraze.io/2024/08/introducing-the-new-crazyflie-2-1>
- [S11] Bosch Sensortec, BMI088 datasheet BST-BMI088-DS000-19, Rev 1.9: <https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmi088-ds001.pdf>
- [S12] Bosch Sensortec, BMP388 datasheet BST-BMP388-DS001-07, Rev 1.7: <https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmp388-ds001.pdf>
- [S12b] Bosch Sensortec, BMP390 datasheet BST-BMP390-DS002-07: <https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmp390-ds002.pdf>
- [S13] Crazyflie firmware `src/drivers/src/motors_def.c`, `motors.c` (GPL-3.0, facts only): <https://github.com/bitcraze/crazyflie-firmware>
- [S13b] Crazyflie firmware `src/drivers/interface/motors.h` (GPL-3.0, facts only)
- [S14] Crazyflie firmware `src/drivers/src/uart_syslink.c`, `interface/uart_syslink.h` (GPL-3.0, facts only)
- [S15] Crazyflie nRF51 firmware `src/main.c`, `interface/syslink.h` (LGPL-3.0, facts only): <https://github.com/bitcraze/crazyflie2-nrf-firmware>
- [S16] PX4 `boards/bitcraze/crazyflie21/nuttx-config/scripts/script.ld` and `include/board.h` (BSD-3, local checkout)
- [S17] Bitcraze, Crazyflie 2.X BLE protocol: <https://www.bitcraze.io/documentation/repository/crazyflie2-nrf-firmware/master/protocols/ble/>
- [S18] Bitcraze, CRTP: <https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/functional-areas/crtp/>; Crazyflie firmware `src/modules/interface/crtp.h` (GPL-3.0, facts only)
- [S19] Bitcraze, nRF51 firmware architecture and index pages: <https://www.bitcraze.io/documentation/repository/crazyflie2-nrf-firmware/master/development/architecture/>, <https://www.bitcraze.io/documentation/repository/crazyflie2-nrf-firmware/master/>
- [S20] Bitcraze, Building and flashing (bootloader mode, `cload`): <https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/building-and-flashing/build>
- [S21] Crazyflie firmware `src/modules/src/crtp_commander_rpyt.c` (GPL-3.0, facts only)
- [S22] Crazyflie Python library `cflib/crazyflie/commander.py` (GPL-2.0+, facts only): <https://github.com/bitcraze/crazyflie-lib-python>
- [S23] Bitcraze, Flow deck v2: <https://www.bitcraze.io/products/flow-deck-v2/>
- [S24] Bitcraze, Z-ranger deck v2 (moved to old products): <https://www.bitcraze.io/products/z-ranger-deck-v2/>
- [S25] ST, STSW-IMG009 (VL53L1X Ultra Lite Driver): <https://www.st.com/en/embedded-software/stsw-img009.html>; UM2510: <https://www.st.com/resource/en/user_manual/um2510-a-guide-to-using-the-vl53l1x-ultra-lite-driver-stmicroelectronics.pdf>; Linux IIO VL53L1X patch noting the default configuration is taken from the ULD: <https://lkml.iu.edu/hypermail/linux/kernel/2603.1/07993.html>
- [S26] Bitcraze, PWM to thrust: <https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/functional-areas/pwm-to-thrust/>
- [S27] C. Luis, J. Le Ny, "Design of a trajectory tracking controller for a nanoquadcopter", arXiv:1608.05786 (parameters attributed to J. Förster, ETH 2015): <https://arxiv.org/abs/1608.05786>
