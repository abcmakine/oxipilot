# Drivers

Crate: `oxi-drivers`. Drivers are generic over the `oxi-hal` bus traits
(`SpiDevice`, `I2c`, serial) and produce measurement types
(`ImuSample`, `BaroSample`, `MagSample`, `GnssFix`, `RcInput`) - the core never sees a
bus. Which drivers exist is declared in `manifest.toml`; a build script
generates the `ImuDevice` / `BaroDevice` / ... enums (enum dispatch,
ADR-0007), and `create(id, bus)` builds the one the board image names.

**Status** says whether a driver has run on a real board ("verified on a
board") or was written from the datasheet and tested on the host only
("host tests only"). The manifest carries the same mark (`verified =
true`; absent means host tests only) and boardlint warns about a board
file that names a driver without it. **F405** says whether the driver is
in the GEPRC F405 image, the default board's: since ADR-0047 DM2 an image
carries the chips its board file names and the driver sets it picks
("What an image compiles" below), and a host build carries every driver.

| Kind | Driver | Bus | Status | F405 | On the board |
|---|---|---|---|---|---|
| IMU | ICM-42688-P (`icm42688p`) | SPI | verified on a board | yes | GEPRC F405, SPI3, 1 kHz |
| IMU | BMI088 (`bmi088`) | I2C (SPI by `new_spi`) | host tests only | no | Crazyflie (ADR-0024): `setup_imu` creates it on the I2C bus the image names (build only) |
| IMU | MPU-6000 (`mpu6000`) | SPI | host tests only | no | - |
| IMU | ICM-20602 (`icm20602`) | SPI | host tests only | no | Cube Orange (H7 build): `imu0` on SPI4, tried first (ADR-0033 BC7f); not yet run on the board |
| IMU | ICM-20948 (`icm20948`), accel and gyro | SPI | host tests only | no | Cube Orange: `imu1` on SPI4, tried second |
| IMU | ICM-20649 (`icm20649`) | SPI | host tests only | no | Cube Orange: `imu2` on SPI1, tried third |
| IMU | MPU-6500 (`mpu6500`) | SPI | host tests only | no | - |
| IMU | MPU-9250 (`mpu9250`), accel and gyro | SPI | host tests only | no | - |
| IMU | ICM-20608-G (`icm20608g`) | SPI | host tests only | no | - |
| IMU | ICM-20689 (`icm20689`) | SPI | host tests only | no | - |
| IMU | IAM-20680HP (`iam20680hp`) | SPI | host tests only | no | - |
| IMU | ICM-42605 (`icm42605`), ICM-40609-D (`icm40609d`), IIM-42652 (`iim42652`), IIM-42653 (`iim42653`): one module, `imu::icm426xx` | SPI | host tests only | no | - |
| IMU | ICM-42670-P (`icm42670p`) | SPI | host tests only | no | - |
| IMU | ICM-45686 (`icm45686`) | SPI | host tests only | no | Cube Orange+: the board file's alternative at `imu0` and `imu1` on SPI4 (newer units carry it) |
| IMU | LSM6DSV16X / LSM6DSV32X (`lsm6dsv`) | SPI | host tests only | no | - |
| IMU | LSM9DS1 (`lsm9ds1`), accel and gyro | SPI | host tests only | no | - |
| IMU | ADIS16470 (`adis16470`), ADIS16477 (`adis16477`), ADIS16507 (`adis16507`): one module, `imu::adis16xxx` | SPI | host tests only | no | - |
| Barometer | DPS310 (`dps310`) | I2C | verified on a board | yes | GEPRC F405, I2C2, 32 Hz |
| Barometer | BMP280 (`bmp280`) | I2C | host tests only | yes | GEPRC F405: the board file's alternative to the DPS310 (the maker ships either by batch), probed by chip id at boot |
| Barometer | BMP388 / BMP390 (`bmp388`) | I2C | host tests only | no | Crazyflie, by the same `setup_baro` (build only) |
| Barometer | MS5611 (`ms5611`) | I2C; SPI (`baro::ms5611_spi`) | host tests only | no | selectable from the board image; Cube Orange (H7): the one on SPI1, off the IMU's bus (BC7f) |
| Barometer | LPS22DF (`lps22df`, from ST's DS13316 Rev 3; not the LPS22HB's map: id 0xB4) | SPI | host tests only | no | Gemstone O1 (K3): `baro0` on MCU_MCSPI0, chip select 1; 50 Hz, 32 averaged, block data update with `PRESS_OUT_H` read last |
| Barometer | BMP581 / BMP585 (`bmp581`), ICP-101xx (`icp101xx`), ICP-20100 (`icp201xx`), LPS22HB (`lps22hb`), LPS33HW (`lps33hw`), LPS25H (`lps25h`), MS5837-30BA (`ms5837`), SPL06-001 (`spl06`), SPA06-003 (`spa06`), MPC2520 (`mpc2520`), TCBP001TA (`tcbp001ta`), MPL3115A2 (`mpl3115a2`) | I2C | host tests only | no | in `baro-common` (all but the MS5837, which a board file names), so the Cube images; none on our boards |
| Compass | QMC5883L (`qmc5883l`), IST8310 (`ist8310`), QMC5883P (`qmc5883p`), HMC5883L (`hmc5883l`): the set `mag-small` | I2C | host tests only | yes | task on the image's `mag0` bus (I2C1, PB8/PB9 on the GEPRC F405): probe, 50 Hz, `MAG_ROT`; not yet tried on the board |
| Compass | LIS3MDL (`lis3mdl`), AK09916 (`ak09916`), RM3100 (`rm3100`), AK8963 (`ak8963`), AK09940A (`ak09940a`), IST8308 (`ist8308`), IIS2MDC (`iis2mdc`), LSM303AGR magnetometer (`lsm303agr`), MMC5983MA (`mmc5983ma`), BMM150 (`bmm150`) | I2C | host tests only | no | in `mag-common`: the probe of the Cube images and of host builds |
| Compass | AK09916 inside an ICM-20948 (`ak09916` on SPI, `mag::icm20948_ak09916`) | SPI, through the ICM-20948's I2C master | read on a board (Cube Orange, 2026-11-27: about 640 mG indoors; heading not checked) | no | Cube Orange (H7): `mag1`, read while no compass answers on I2C2 (BC7i) |
| GNSS | u-blox UBX (`ubx`), M8, M9, M10 | UART | host tests only | yes | task on the port with the GPS role (USART6 on the GEPRC F405): baud search, configuration, `NAV-PVT` to the core; host-tested against a simulated receiver |
| RC | CRSF (`crsf`) | UART | verified on a board | yes | USART2 (420 kbaud, DMA): channels and link to the core (`rc::FRAME`), arm and mode switches on the bench |
| RC | SBUS (`sbus`) | UART | host tests only | yes | no task yet |
| Flash | W25Q (`w25q`) | SPI | verified on a board | yes | GEPRC F405, SPI2: flight log (F15n) |
| VTX | SmartAudio 1 / 2 / 2.1, IRC Tramp | UART | SmartAudio 2.1 verified on a board, the rest host tests only | yes | USART1, one wire: frequency, power level and pit mode from the `VTX_*` parameters |
| ESC | DShot | timer pins | verified on a board | yes | DShot600 on 4 outputs, ESC beep with a battery |

MPU-6000, ICM-20602, ICM-20948, ICM-20649, MS5611, LIS3MDL, HMC5883L,
AK09916 and RM3100 were added on 2026-11-21 from the manufacturers'
datasheets; "Common flight controller chips" below says what each one
does and what could not be confirmed.

## The manifest: chips and driver sets (ADR-0047 DM1)

Every sensor chip is one `[[chip]]` entry in `crates/drivers/manifest.toml`
that says what its driver returns and which buses it is read over:

```toml
[[chip]]
id       = "ms5611"
module   = "baro::ms5611"
buses    = ["i2c", "spi"]          # the first is `module`'s; SPI by `spi_module`
measures = ["baro", "temp"]
spi_module = "baro::ms5611_spi"     # compiled whenever the chip is
```

- `measures` lists what the driver reads (`accel`, `gyro`, `mag`, `baro`,
  `temp`), not everything the silicon has: the LSM9DS1 and the ICM-20948
  list `accel` and `gyro`, since their compasses are read elsewhere or not
  at all. Until the per-measurement contracts (DM4) a chip still lands in
  one enum, from its measurements: `accel` + `gyro` is `ImuDevice`, `baro`
  is `BaroDevice`, `mag` is `MagDevice`; any other mix (a lone gyro, an
  accelerometer with a compass) is refused until the stages that read it
  (DM5-DM7).
- `buses` is `["spi"]`, `["i2c"]` or, while a second bus needs its own
  module, `["i2c", "spi"]` with `spi_module` (until the bus adapters, DM4).
- `dies` (optional) gives a two-die package its die table, every
  measurement on one die; no entry uses it yet (the BMI088 becomes two
  dies in DM6). `hosts` names the chips reached through this one
  (`icm20948` hosts `ak09916`); an `spi_via` must name a chip that hosts it.
- `test_only`, `verified`, `other_buses` mean what they meant. `tier` and
  `spi_tier` went in DM2 (the board file selects); a manifest that still
  has them is refused.

GNSS and RC protocols and the flash stay in their family tables
(`[[gnss]]`, `[[rc]]`, `[[flash]]`, with `bus`), and the generator and
boardlint still read `[[imu]]`, `[[baro]]` and `[[mag]]` until DM9. A
chip moved from a family table to `[[chip]]` generates the same code: in
DM1 the generated `devices.rs` was byte for byte that of before.

The manifest also names the **driver sets** a board picks for its
external buses (ADR-0047 §4.1):

| Set | Chips |
|---|---|
| `mag-small` | QMC5883L, QMC5883P, IST8310, HMC5883L (the owner's choice for the F405 boards) |
| `mag-common` | every compass driver |
| `baro-common` | every barometer driver but the MS5837 (a water-depth sensor at the MS5611's address; a board file names it) |

A set lists compass or barometer drivers only (an IMU enters through a
board file), each once; the generator checks that.

## What an image compiles (ADR-0047 DM2)

The board file chooses, not a cargo feature (the `tier0` / `tier1`
features are gone). The drivers crate's build script reads the board named
by `OXI_BOARD` (the path the firmware's build takes, relative to
`crates/firmware`; a bare-metal build without it takes the default board,
`boards/geprc-f405-hd.toml`) through `oxi_board::drivers::image_chips`,
and the enums get:

1. the chip of every `[sensor.*]` entry's `type` and `alternatives`, and
2. the chips of every set in the board's `[drivers] external`.

```toml
[drivers]
external = ["mag-small"]      # GEPRC F405; the Cubes: ["mag-common", "baro-common"]

[bus.i2c1]
scl = "PB8"
sda = "PB9"
external = true               # the bus leaves the board: the sets are probed here
```

A host build (tests, simulator, replay) compiles every driver. GNSS, RC
and the flash are always compiled (a port's role changes by parameter).
Every compiled id is also `cfg(oxi_driver = "<id>")`, which the compass
probe's per-driver arms use; each enum has `id()`, the manifest id of the
driver in use, for status lines. boardlint checks that every set in
`external` exists and is listed once, that an `external` bus is I2C, and
warns about a board with sets and no `external` bus (nothing probes them).
In DM2 the probe itself is unchanged: the compass on the bus of the
board's `mag0`, every compiled compass after the board's choice (DM3
probes the `external` buses from the sets).

**A chip that changes by batch.** A maker may fit different chips in
different batches of one board. The board file names them in order,
`type` first, then `alternatives`:

```toml
[sensor.baro0]
type = "dps310"
alternatives = ["bmp280"]     # GEPRC GEP-F405-HD: either, by batch
bus = "i2c2"
addr = 0x76
```

On the F4 the barometer task probes them (`oxi_drivers::baro::probe`):
every candidate at the board's address in order, then every one at the
address with its low bit flipped (the strap pin's other choice); the
first whose `init` passes (chip identity, then configuration) is used.
A round that finds none is counted and repeated every 100 ms (a chip still
booting fails a round too); the status line says
`baro i2c2: no barometer answers, probe N` and the vehicle runs without a
barometer, as it did when its one chip did not answer. The running line
names the chip: `baro dps310 101325 Pa 24.5 C imu 31.0 C err 0`. The
H7 and the K3 choose among the board's SPI and I2C barometers themselves (`sensors`),
then probes the chosen one's candidates the same way, on either bus; while
it probes, its line lists them (`baro spa06/bmp280 i2c1 err N`), then names
the chip found. On the H7 an IMU's `alternatives` are tried too: each IMU's
`type`, then each alternative, by its identity register at boot (the
Holybro Kakute H7 v1.5: `icm42688p`, then `mpu6000`, `icm20689`).

**Gyro and accelerometer clipping (HL1, HL2; ADR-0010 update,
ADR-0036).** An IMU driver sets `ImuSample::gyro_clipped` when a raw gyro
axis is at 99.9 % of its 16-bit converter's limit or beyond, and
`ImuSample::accel_clipped` when a raw accelerometer axis is (one rule for
both: `imu::clipped`, `CLIP_COUNTS`; PX4's driver library uses the same
margin for both counters): the driver is the only place that knows the
range it configured, and a clipped axis reads the full scale, never more.
The flags are any axis, so the board rotation applied after the driver
does not change them. The estimator does not integrate a gyro-clipped
sample, and trusts an accelerometer-clipped one less (estimator page);
the land detector does not act on the vertical speed for 0.3 s after an
accelerometer clip (modes page). A new driver of a 16-bit part calls
`clipped` on its raw gyro words and on its raw accelerometer words.

Driver tests replay register traces (`TraceI2c` and friends) written from
the datasheets, to be replaced by hardware recordings. An I2C trace line
may name its address (`> @0x69 R 0x00 -> 0x0F`) for chips that answer on
two addresses, and `> @0x68 N` makes an address not acknowledge, as a
missing device would.

## Crazyflie sensors (ADR-0024)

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
  reads of 6 bytes, about 0.42 ms at 400 kHz (computed). The firmware
  reads it in the control interrupt, like an SPI IMU, and the board runs
  a slower loop (ADR-0024 D8, `loop_hz`).
- **BMP388 / BMP390** (`baro::bmp388`): chip id 0x50 or 0x60; the
  datasheet's drone setting (pressure x8, temperature x1, IIR 3, 50 Hz);
  calibration converted with the datasheet's scale factors; compensation
  in `f32`. Status and data in one 7-byte read; no new pressure, no
  sample. The datasheet has no worked example, so the test compares with
  the formulas evaluated in double precision outside the crate.

## Common flight controller chips (2026-11-21)

Written from the datasheets for the chips most boards on the market
carry, and for the Cube Orange+ port to come (ICM-20948, ICM-20649).
None has run on a board; each file starts with "Not verified on
hardware as of 2026-11-21". Every driver identifies the chip and treats
a wrong identity as an error, configures it, reads one or more
registers back, converts with the datasheet's scale factors and returns
bus errors as `DriverError` (the firmware's tasks count them, as for the
other drivers). Host tests per driver: the boot sequence as a register
trace, a wrong identity, a raw sample from the datasheet's numbers
converted to the expected value, and a bus error.

- **MPU-6000 / ICM-20602** (`imu::mpu6000`, `imu::icm20602`): the
  original InvenSense map, shared in `imu::mpu_map`; each chip's file
  gives its identity (0x68 / 0x12), clock choice, signal-path reset
  bits and temperature scale. Device reset, 100 ms, path reset, 100 ms;
  ±2000 °/s, ±16 g, `DLPF_CFG` 1, 1 kHz; I2C interface off; data-ready
  flag, then 14 bytes. The MPU-6000 takes register writes at 1 MHz SPI
  at most. Only the first 25 pages of the ICM-20602 datasheet could be
  fetched: its identity and temperature scale were checked against
  Betaflight and ArduPilot (reading log); its undocumented quirks
  (an accelerometer offset register that changes by itself) are not
  handled.
- **ICM-20948 / ICM-20649** (`imu::icm20948`, `imu::icm20649`): the
  user-bank map, shared in `imu::icm_bank_map`; identity 0xEA / 0xE1
  and the codes of ±2000 °/s and ±16 g (3 / 2: the ICM-20649's ranges
  start one step higher). Bank 0 reset and 100 ms, wake with the
  automatic clock, bank 2 ranges and low-pass setting 0 (1125 Hz),
  ranges read back, back to bank 0. The ICM-20948's AK09916 behind its
  own I2C master is read by its own module (below), not by this driver.
- **MS5611** (`baro::ms5611`, I2C): no id register, so the PROM's CRC-4
  is the identity check; the PROM is read first and the reset (which
  needs 2.8 ms an I2C transaction cannot wait) is sent only when it does
  not check out, and the task retries 100 ms later. OSR 4096; each
  `read` collects the conversion the previous one started (one
  temperature, seven pressures). The datasheet's integer compensation,
  first and second order; the test reproduces its example (20.07 °C,
  1000.09 mbar) exactly.
- **MS5611 over SPI** (`baro::ms5611_spi`, ADR-0033 BC7f): the same
  chip with its PS pin low. Its commands are the same on both
  interfaces, so the module carries the I2C driver's commands on an SPI
  device (`SpiPort`: one selection per command, the reply clocked out in
  it, the address ignored) and keeps all of its logic. The manifest
  entry stays `ms5611`; its `spi_module` makes the generator add an
  `Ms5611Spi` variant and a `("ms5611", BusHandle::Spi(..))` arm wherever
  the chip is compiled, so a board says `type = "ms5611"` on either bus
  (no new id). Tests replay the datasheet's example over SPI and refuse a
  bus that reads zeros.
- **LIS3MDL** (`mag::lis3mdl`): ultra-high performance, 80 Hz, ±8 G
  (3421 LSB/G), block data update, burst read with auto-increment.
- **HMC5883L** (`mag::hmc5883l`): "H43" identity, 75 Hz, 8 averaged,
  ±1.9 G (820 LSB/G); data in X, Z, Y order; -4096 on an axis = overflow,
  dropped; the first sample after the gain change is dropped.
- **AK09916** (`mag::ak09916`): on a plain I2C bus at 0x0C (standalone,
  or an ICM-20948 with its bypass on); `WIA2` 0x09, continuous mode 4,
  one 9-byte burst ending at `ST2` as the datasheet requires, 0.15 µT
  per count.
- **AK09916 inside an ICM-20948** (`mag::icm20948_ak09916`, ADR-0033
  BC7i): the compass sits on the ICM-20948's internal I2C bus, so the
  driver configures the ICM-20948 over SPI (its chip select) to reach it.
  Reset and 100 ms, `WHO_AM_I` 0xEA, wake, gyro and accelerometer on
  (the master runs at the gyro's rate), master on with its reset in the
  same `USER_CTRL` write (20 ms after the wake, read back and written
  again until the master bits hold) and 100 ms, `LP_CONFIG` left at its reset value
  (PX4's sequence; a first start with `LP_CONFIG` 0 and slave 4 never saw
  slave 4 finish). Master at 345.6 kHz with a stop between reads, slave
  0 every 11th slot of the gyro's 1125 Hz (about 102 Hz). Everything goes
  through slave 0: it reads `WIA2` (0x09), writes `CNTL2` power-down then
  mode 4, reads `CNTL2` back, each check reading the copy in
  `EXT_SLV_SENS_DATA_00` (`SLV0_NACK`: an absent compass; a copy that
  stays 0: the master did not run, "idle"; `USER_CTRL`, `PWR_MGMT_1`
  and `I2C_MST_STATUS` are kept for the status line); then slave 0
  copies `ST1`..`ST2` at every slot, and `read` checks `SLV0_NACK`
  (a compass that stopped answering is an error, not a frozen copy) and
  fetches the 9 bytes in one burst. The start is a list of steps with
  their waits (`init_step`), so the firmware waits between them without
  blocking; `Mag::init` runs the same steps with SPI delays. The field is
  reported in the ICM-20948 accelerometer's axes, `(x, -y, -z)` of the
  AK09916's, so the board file gives `mag1` the IMU's rotation. When the
  same chip is the vehicle's IMU (the Gemstone O1), `Driver::beside_imu`
  starts at the wake instead of the reset, so the IMU driver's
  configuration stays; the firmware runs that start once, before the
  loop, and never again (its bank-3 writes would cut into the step's
  reads), and the reads after it stay in bank 0. The
  manifest entry stays `ak09916`, with `spi_module` (as `ms5611`) and `spi_via = "icm20948"`: boardlint then accepts the
  compass at the IMU's chip select, and refuses it when no `icm20948` is
  listed there. On the Cube Orange (2026-11-27, no GNSS module) it reads
  `mag icm20948/ak09916 spi4 rot 7 637 mG err 0` and the yaw holds still
  on the still board; the heading against a real compass and its sign
  when turning are not checked yet, so `cw270_flip` is still unverified.
  **The strength that changed (CO16, 2026-12-01):** turned by hand it read
  353 to 1147 mG, steady at each attitude, against the Earth's 450..480.
  Checked against the datasheet and PX4's driver (DL392): the
  scale (1.5 mG per count, gauss into the estimator), the burst reading
  through `ST2` (which releases the AK09916's data lock), `DRDY` and
  `HOFL`, the little-endian words, the axes (`(x, -y, -z)` and
  `cw270_flip` give the AK09916 PX4's `-R 10` on the Cube: roll 180,
  yaw 90 of its forward-right-down axes) and one rotation only
  (`mag_spi` turns by the chip's mounting, then the board's). The read
  rate (50 Hz against the master's ~102 Hz copy) cannot give one copy
  twice. None of them changes a magnitude (the axis change is a signed
  permutation; raw words of one field in 48 attitudes give one strength,
  `raw_words_of_one_field_in_every_attitude_give_one_strength`). A field
  fixed to the board at the chip, about 0.67 G, does
  (`a_field_fixed_to_the_chip_makes_the_strength_follow_the_attitude`):
  an uncalibrated hard iron offset, which only `MAG_OFF_*` (calibration)
  or an external compass removes; the estimator now refuses such a
  compass ([Compass heading reset](estimator.md#compass-heading-reset)).
  The status line counts overflows (`HOFL`) beside the read errors:
  `err 0/0`. Not changed: torn copies (the ICM-20948's `DELAY_ES_SHADOW`
  is not set, as in PX4) would show as single outliers, not as a steady
  strength.
- **RM3100** (`mag::rm3100`): `REVID` 0x22, cycle count 200 (75 counts
  per µT), ~75 Hz, continuous mode started last and never read back
  (reading it stops the mode), 24-bit results.

- **Compasses added on 2026-11-27** (in `mag-common`, from PX4's drivers for the
  register facts and the makers' datasheets as known, none fetched; each
  module's header gives its sources). Every one reports the field in
  its data registers' axes, made right-handed where those are not.
  - **AK8963** (`mag::ak8963`): `WIA` 0x48 at 0x0C, fuse ROM sensitivity
    per axis read at start, continuous mode 2 (100 Hz) in 16-bit output,
    `HOFL` and a lost 16-bit mode dropped. Its own module: the map is
    not the AK09916's.
  - **AK09940A** (`mag::ak09940a`): `WIA1` 0x48, `WIA2` 0xA3, mode 3
    (50 Hz), 18-bit data at 10 nT per count; `INV` and a saturated code
    dropped.
  - **IST8308** (`mag::ist8308`): `WAI` 0x08 at 0x0C, continuous 50 Hz,
    ±200 µT (13.2 counts per µT); no overflow flag, a count at the range
    edge is dropped.
  - **QMC5883P** (`mag::qmc5883p`): id 0x80 at 0x2C, continuous 200 Hz,
    ±8 G (3750 counts per G), `OVFL` dropped.
  - **IIS2MDC and LSM303AGR** (`mag::iis2mdc`, two manifest ids): one
    map, `WHO_AM_I` 0x40 at 0x1E, 100 Hz, 1.5 mG per count; z negated to
    make the set right-handed. The probe reports an IIS2MDC.
  - **MMC5983MA** (`mag::mmc5983ma`): product id 0x30 at 0x30; single
    measurements in SET/RESET pairs whose half difference removes the
    offset, started by `read` without waiting (25 Hz at the 50 Hz poll);
    y negated to make the set right-handed.
  - **BMM150** (`mag::bmm150`): chip id 0x32 at 0x10..0x13, the factory
    trims and the hall resistance compensate every axis (Bosch's
    published formula), 20 Hz high-accuracy preset. Out of suspend it
    needs 3 ms, so the first start after power-up is refused and the
    probe's next round, a second later, finds it.

The compass probe tries every compass compiled into the image (the
board's set; every driver in host builds); HMC5883L, LIS3MDL and IIS2MDC share 0x1E,
IST8310, IST8308 and the AKM chips share 0x0C, and the identity check
tells them apart. The AK8963 shows only AKM's company code, which the
AK09916 and AK09940A also give, so it is tried after them.

**Not in the F405 image.** The four IMUs: an IMU is read in the control
interrupt, and each extra IMU variant grows that code (with the MPU-6000
in the image, `TIM6_DAC` grew from 2397 to 2472 instructions and gained
the driver's read). Since DM2 an image has only its board's IMUs: the
GEPRC's step lost the BMI088's I2C read (2479 to 2319 instructions, the
`hotpath` baseline rewritten once). Of the compasses the F405 image has
`mag-small`, of the barometers the GEPRC's two candidates.

**Skipped:** BMI270 (needs Bosch's 8 KB configuration file uploaded at
every boot; including that file is a licence decision for the owner),
SPL06 (no public datasheet could be fetched; the one copy found is a
Goertek document marked confidential, which was not used), iBUS (no
manufacturer document). BMM350 (its start is a sequence of power-mode
commands and OTP word reads with waits of up to 30 ms between them,
which a start without a clock cannot express), AF9838 (no public
datasheet, "contact" only, and PX4's driver checks no identity value,
so at the crowded address 0x0C it could not be told from other chips),
VCM1193L (no datasheet found; PX4's driver contradicts itself on the
required start pattern of `CNTL2` and has no data-ready flag). SBUS, W25Q, u-blox UBX and the MAX7456 / AT7456E
already existed.

## Sensor drivers of 2026-11-27 (batch 1)

Written from facts only (DL323, clean-room rule 7): register
addresses and values, init order, delays, ranges and scales from the
chip maker's datasheet and from PX4's drivers, cross-checked where
needed against ArduPilot or Betaflight driver files read one at a time;
every read is in the reading log. None is in the F405 image (no board
file of ours names them), none has run on a board, and each file says so. Host tests per
driver: the boot sequence as a register trace, a wrong identity
refused, a not-ready sample, a raw value converted to the expected one.

- **MPU-6500** (`imu::mpu6500`): the MPU-6000 map (`imu::mpu_map`);
  identity 0x70, path reset of gyro, accel and temperature, temperature
  raw / 333.87 + 21 °C.
- **MPU-9250** (`imu::mpu9250`): accel and gyro on the MPU-6000 map; identity 0x71, the MPU-6500's temperature scale; its AK8963 is not read here.
- **ICM-20608-G** (`imu::icm206xx::icm20608g`): the MPU-6000 map; identity 0xAF, temperature raw / 326.8 + 25 °C, accel and temperature path reset.
- **ICM-20689** (`imu::icm206xx::icm20689`): the MPU-6000 map; identity 0x98, temperature raw / 326.8 + 25 °C.
- **IAM-20680HP** (`imu::icm206xx::iam20680hp`): the MPU-6000 map; identity 0xF8, temperature raw / 326.8 + 25 °C.
- **ICM-426xx family** (`imu::icm426xx`, one submodule and manifest id
  per chip): the ICM-42688-P's bank-0 map, which keeps its own
  module. Soft reset, 1 ms, identity (ICM-42605 0x42, ICM-40609-D 0x3B,
  IIM-42652 0x6F, IIM-42653 0x56), full-scale code 000 (each chip's
  widest: ±2000 °/s or ±4000 °/s on the IIM-42653, ±16 g or ±32 g on the
  ICM-40609-D and IIM-42653), 1 kHz, low-noise; data-ready flag, then 14
  bytes; the reset value 0x8000 is not a sample.
- **ICM-42670-P** (`imu::icm42670p`): its own map (soft reset through
  `SIGNAL_PATH_RESET`, configuration at 0x1F..0x21, data from 0x09),
  ±2000 °/s, ±16 g, 1600 Hz, temperature raw / 128 + 25 °C. The
  data-ready register (`INT_STATUS_DRDY` 0x39) is from the author's
  knowledge of the TDK map, since PX4 reads the FIFO only: to be checked
  on a board first.
- **ICM-45686** (`imu::icm45686`): its own map again (identity 0x72 =
  0xE9, soft reset through `REG_MISC2` 0x7F, configuration at
  0x1B/0x1C, data ready enabled in `INT1_CONFIG0` 0x16 and read from
  `INT1_STATUS0` 0x19 bit 2). ±2000 °/s, ±16 g, 1600 Hz (the chip has no
  1 kHz rate), low-noise; the ranges are read back after writing. The 14
  data bytes from 0x00 (accel, gyro, temperature) are little endian, the
  chip's reset default; temperature raw / 128 + 25 °C. The on-chip
  anti-alias filter (indirect registers) stays off for now. The data
  block's addresses are from the author's knowledge of the TDK map (PX4
  reads the FIFO): to be checked on a board first.
- **LSM6DSV16X / LSM6DSV32X** (`imu::lsm6dsv`): identity 0x70 for both;
  after a software reset (both sensors powered down first, `SW_RESET`
  polled 1 ms apart) `CTRL8` bit 2 says which part it is: 16X ±2000 °/s
  (70 m°/s per count) and ±16 g, 32X ±4000 °/s (140 m°/s) and ±32 g;
  960 Hz; gyro data-ready, then 14 little-endian bytes.
- **LSM9DS1** (`imu::lsm9ds1`): the accel and gyro part (identity 0x68)
  behind its own chip select; reset, 100 ms, I2C off at once, 952 Hz,
  ±2000 °/s (70 m°/s), ±16 g (0.732 mg); temperature, status and gyro in
  one burst, then the accelerometer. Its magnetometer is not read.
- **ADIS16470 / ADIS16477 / ADIS16507** (`imu::adis16xxx`): the 16-bit
  word protocol (a read answers in the next word, 16 µs stall between
  words), software reset and its recovery time, `PROD_ID` check, the
  gyro model from `RANG_MDL` on the 16477 and 16507; one 176-bit burst
  per sample, refused when `DATA_CNTR` did not move, the checksum does
  not add up or `DIAG_STAT` is set. ±40 g at 800 counts per g. Tested
  against a simulated ADIS bus in the module's tests.

**Not in this batch, and why.** ICM-45686: PX4 reads its FIFO only, and
the data-register layout and data-ready status outside the FIFO were not
in the sources read. BMI055 and BMI085: two dies behind two chip selects
on SPI, and the manifest's SPI factory hands a driver one device (the
BMI088 has `new_spi` outside the factory for that reason); BMI270 as
before (Bosch's configuration file). L3GD20, FXAS21002C (gyro only) and
LSM303D, FXOS8701CQ (accelerometer and compass): one chip cannot fill an
IMU sample, and pairing two chips is not something the IMU contract
expresses. ADIS16448 (CRC-16 burst with a compass and barometer),
ADIS16497 (320-bit burst, paged map), ADIS1650x other than the 16507 and
ADIS1657x (32-bit bursts), SCH16T and IIM-20670 (48-bit and 32-bit
CRC-framed protocols, the IIM-20670 with an unlock sequence for its
ranges): each needs more than this batch had room for, not a contract
change.

## More barometers (2026-11-27)

Twelve chips, all in `baro-common` (not in the F405 image), I2C only for now (the manifest's `other_buses`
lists SPI where the chip has it), written from the datasheets and PX4's
drivers (facts only; reading log in `docs/clean-room-policy.md`) and
tested on the host against bus traces. None has run on a board. Chips
that share a register map share a module; each keeps its own manifest id
through a small submodule (`baro::lps::lps22hb`), a type alias of the
family driver with the chip's `Model` constants.

- **LPS22HB, LPS33HW, LPS25H** (`baro::lps`): `WHO_AM_I` 0xB1 for the
  first two (which cannot tell each other apart), 0xBD for the LPS25H.
  Continuous mode with block data update: 50 Hz with the low-pass filter
  (LPS22HB/LPS33HW), 25 Hz with averaging code 01 (LPS25H, which also
  needs address bit 7 for a burst and has its own temperature scale,
  42.5 °C + raw / 480). One burst from `STATUS`; no pressure-ready bit,
  no sample.
- **BMP581 / BMP585** (`baro::bmp581`): id 0x50 or 0x51 at register
  0x01; waits for the NVM (`DataNotReady`) and leaves a running mode
  through standby across two `init` calls (the 2.5 ms wait). Normal mode,
  50 Hz, pressure 16x, temperature 1x; the data-ready status is read
  (and so cleared) before the data. The chip compensates itself.
- **MS5837-30BA** (`baro::ms5837`): the MS5611's command set; the PROM's
  CRC-4 (in word 0) and the version 0x1A are the identity, the 02BA is
  refused. The datasheet's integer compensation with arithmetic shifts,
  which reproduces its worked example (19.81 °C, 3999.8 mbar) exactly.
- **SPL06-001, SPA06-003, MPC2520, TCBP001TA** (`baro::spl`): the DPS310's
  register map and coefficient layout; the SPA06 adds `c31` and `c40`.
  Ids 0x10 (SPL06, TCBP001TA), 0x11 (SPA06), product nibble 0 (MPC2520).
  `TMP_CFG` bit 7: set (SPL06, MPC2520), clear (SPA06), from `COEF_SRCE`
  (TCBP001TA). Pressure 32 Hz 8x, temperature 32 Hz 1x, as the DPS310.
- **MPL3115A2** (`baro::mpl3115a2`): its continuous mode steps at a second
  or more, so it runs one shot per `read`: `OST` still set is no sample,
  clear means the result is taken and the next conversion started
  (ratio 4, 18 ms).
- **ICP-101xx** (`baro::icp101xx`): 16-bit commands, a CRC-8 per word,
  no ready flag: `read` starts a low-noise conversion and takes it on a
  call at least 23.8 ms later by its timestamp, then starts the next. The
  datasheet's three-point conversion in `f32`.
- **ICP-20100** (`baro::icp201xx`): started in steps, one per `init`
  call, because each mode change waits for `mode_sync` and the first
  silicon (version 0x00) is trimmed from its OTP in active mode entered
  4 ms before; the B2 version starts in one call. Mode 2 (40 Hz) into
  the FIFO; the first 14 samples are dropped, a read averages up to four
  pairs.

The trace format (`trace`) gained I2C reads after a multi-byte write
(`> R 0xEF 0xC8 -> ..`) and plain reads (`> R -> ..`) for the ICP-101xx.

## Crazyflie link (`oxi-crtp`)

Protocol crate next to `oxi-mavlink` and `oxi-esc`, `no_std`,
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
- `link`: the STM32's side of the syslink conversation as a pure state
  machine, `Session` (`receive(frame, now)`, `poll(now, flow_stop,
  piece)`): nothing is sent while the flow line says stop; autoupdate at
  start and every second until the first battery report, `RADIO_READY`
  once; one `RADIO_RAW` answer per received unicast radio packet (a tunnel
  piece, else the null packet; at most 4 credits kept); a shutdown request
  is acknowledged first; the link is alive while radio packets arrive at
  most 1 s apart; battery reports passed on at most every 100 ms; RSSI
  kept for 0.5 s.
- `tunnel`: MAVLink 2 in CRTP (ADR-0024 D4), port 10 channel 0, a plain
  byte stream in pieces of at most 18 bytes (one BLE write each, as
  OxiDeck's BLE plan assumes); `TxQueue` takes whole frames or refuses
  them whole and gives pieces; the receiver concatenates pieces and lets
  the MAVLink parser resynchronise after a lost one.

Host tests (`tests_link.rs`): the session's rules, and the tunnel through
the real MAVLink parser with a lost piece, a receiver that starts in the
middle of a frame, a frame that does not fit, ring wrap-around.

### The syslink task (firmware)

`crates/firmware/src/syslink.rs` runs on the UART whose function is
`syslink` (any board, any instance): the line rate is the board file's
`baud` (else syslink's own 1 Mbaud, `oxi_crtp::syslink::BAUD`), reception
by DMA, the flow pin an input with the pull-up the board file asks for
(`flow_pull_up`). Every millisecond it parses what arrived, routes it, and
writes what `Session::poll` returns:

- tunnel bytes up into a 256-byte pipe for the radio MAVLink link, pieces
  down from a 512-byte queue (cleared while the link is down);
- battery reports into `battery::SAMPLE`, the path the ADC battery pin
  uses, so `Inputs::battery`, the cell count, warnings and `SYS_STATUS`
  work unchanged; the report's charging and USB-power flags hold the
  motor outputs (`syslink::power_hold` into `Inputs::motor_outputs_held`,
  kept until a report clears them), so arming is refused with
  `charging or on USB power: unplug` (CF6);
- RSSI for the status text and the virtual sticks' `LinkQuality`.

Commander setpoints (CRTP port 3) are not mapped to RC: the pilot input is
MAVLink `MANUAL_CONTROL` in the tunnel. A status slot (`sysl rx dr up
hb`) is added to the rotation while the port runs.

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
  (motors scaled to at most 50 %, 60 s).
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

## Bidirectional DShot: motor speed from the ESCs (B11)

ADR-0025. With `MOT_BIDIR` 1 (from the next boot; default 0) the ESCs
answer every frame with their motor speed on the same wire. **Code only:
nothing of it has run on a board yet.**

- **Off by default, unchanged when off.** With `MOT_BIDIR` 0 the output is
  the plain DShot above: the same edge table, code path and duty, pins
  low between frames.
- **Frames:** the same 48 edges at the same times with the levels swapped
  (idle high, each bit starts low, a 0 returns high at 7/20, a 1 at
  14/20), from the same `esc_frames` decision with the checksum inverted
  (`oxi_drivers::esc::bdshot::to_bidirectional`).
- **Capture without CPU:** right after the frame (still masked) the pins
  become inputs with the pull-up and one DMA stream per GPIO port of the
  motor pins copies the port's input register at a timer's request, 256
  samples at 4 per reply bit (`platform_embassy::bdshot`). The stream,
  timer request and channel come from the board image's capture record
  (boardlint, [Board image](board-image.md#bidirectional-dshot-capture));
  a board without one keeps plain DShot and says so. The capture exists
  only in an image whose MCU table names a DMA that reaches the GPIO
  ports (`gpio_dma`, today the F405's DMA2): the build sets
  `oxi_dshot_capture` from it, and without it the capture module, the
  bidirectional frames and the reply task are not compiled at all
  (DL-new-layering); `MOT_BIDIR` 1 then reports "no reply capture".
- **Decoding outside the control interrupt:** an I/O task
  (`firmware/src/bdshot.rs`) decodes each finished capture with the pure,
  host-tested `oxi_drivers::esc::bdshot::decode_reply` (run lengths
  rounded to whole bits, so one sample of jitter is fine and a
  one-sample spike is rejected; GCR, checksum; extended telemetry frames
  recognised but not interpreted) and hands an `EscRpmSample` to the
  core in `Inputs::esc_rpm` the next step (logged, replayed).
- **Before arming:** with `MOT_BIDIR` 1 the core refuses to arm until
  every output answered within 500 ms (`no ESC rpm reply (MOT_BIDIR 1)`):
  an ESC that does not know bidirectional DShot does not spin on inverted
  frames, and that must show on the bench, not on the first throttle.
  Once armed nothing changes; lost replies only show in the status line.
- **Shown:** the rotating status line `rpm 8571 8600 - 8540 err 0% skip 0
  cut 0` (motor rpm from `MOT_POLES`, `-` for an output silent for 1 s,
  rejected replies since the last line, frames not captured, captures cut)
  or a warning naming what is missing; MAVLink `ESC_STATUS` at 5 Hz over
  USB.
- **Used for the RPM notch only** (ADR-0030: no INDI actuator state); no other control use yet.

Computed (not measured) cost: under 1.5 us more with interrupts masked,
2 to 4 us more per control step, about 40 us per step of decoding in the
I/O executor for a quad, 4 KB of SRAM for two capture buffers.

Measured on the GEPRC F405 (2026-11-18), a build with this driver flashed
with `MOT_BIDIR` 0: load 25 %, worst step 489 us, motor segment 58 us.
The first build measured 28 % and 75..79 us: at `opt-level = "z"` the
second user of the plain path's iterator adapters made the compiler call
them out of line (64 calls a step); `send_bidirectional` uses index loops
and a volatile read now, which restored the plain path. Nothing with
`MOT_BIDIR` 1 has run on a board.

**Bench procedure (props off, battery):** set `MOT_BIDIR` 1, Save,
reboot; plug the battery. Watch the `rpm ...` status line: four numbers
of 0 (stopped motors answer "stopped") and `err 0%`, and the `prearm:`
line must not say `no ESC rpm reply`. A motor test at 10 % must show that
output's rpm rising well above 0 while it runs and back to 0 after, the
others staying at 0 (that output is the motor that turned). A line `bdshot: no ESC replies` or a
refused arm means the ESCs did not answer: set `MOT_BIDIR` 0 and report.

## Brushed motor output

A board whose `[out.motor] protocol` is `brushed` drives each motor's
transistor straight from a timer pin (the Crazyflie 2.1, ADR-0024 §7);
the output stage (`motors.rs`, [Outputs](outputs.md)) puts these outputs
on its timer-PWM driver by their protocol. With no ESC in
between, 0 % duty is the only safe state, and the flight controller
alone holds it:

- **One decision, host-tested:** `oxi_drivers::esc::brushed::duties`.
  Disarmed: 0 on every output, except one output's motor test (same
  interlocks as with DShot). Armed: each output with a motor gets its
  command `[0, 1]` as duty, linearly; a non-finite or negative command,
  or an output without a motor, gets 0 (a brushed motor's lowest power is
  off). Beeps and spin-direction commands do not exist; an ESC
  identification session is refused (`outputs drive no ESC`).
- **Duty to compare value:** `brushed::compare` (rounded, clamped to the
  period; a compare equal to the period is 100 %).
- **Boot:** at reset the pins are inputs and the board's gate pull-downs
  hold the motors off. `platform_embassy::pwm::TimerPwm::new` checks every
  output first (timer with channels and not one the platform uses: TIM5
  is the time driver, TIM6 the control loop), then starts each timer with
  every compare at 0, and only then drives the pins low and hands them to
  the timer.
- **Fault:** the panic handler calls `pwm::stop_all`: every compare to 0
  and the pins back to inputs with the pull-down (a running timer would
  otherwise keep the last duty with the loop stopped). A watchdog reset
  returns the pins to inputs by itself. A platform fault keeps the core
  disarmed, so duty 0.
- **Battery compensation (ADR-0024 §7), no parameter:** while armed the
  duty is scaled by `brushed::battery_factor`, full charge (cells x
  4.2 V, the cell count from the battery monitor: `BAT_CELLS` or counted)
  over the monitor's filtered pack voltage, clamped to 1..1.3, then
  clamped to 100 % (`brushed::compensate`; 0 stays 0). No compensation
  (factor 1) when the voltage is unknown or stale (the monitor drops a
  voltage that stopped for 1 s), the cell count is unknown, or the voltage
  is outside 2.5..4.5 V a cell. The motor test is not scaled. DShot
  outputs never are (an ESC regulates by itself).
- **With the learned hover thrust (`THR_HOVER`, ADR-0030):** the core
  works on the command, before the scaling. With compensation a command
  gives its full-pack thrust at any charge, so the hover estimate sees one
  steady command-to-thrust relation and `THR_HOVER` holds the full-pack
  value, not the state of charge; the factor takes the fast, known part,
  the estimate the slow rest. Below 1/1.3 of full (about 3.2 V a cell) or
  where a scaled duty reaches 100 %, the thrust falls short and the
  estimate follows it.

Nothing of this has run on a board (host tests and builds only).

### Motor outputs, direction and the motor test (ADR-0015)

`crates/firmware/src/motors.rs`, with the rules in the core
(`core_autopilot::params::motor_outputs`):

- **Which motor an output drives** is `OUTn_FUNC` (n = OUT1..OUT16 in the
  board image's order, [Outputs](outputs.md)):
  -1 board default, 0 none, 1..12 the motor position of the frame (quad X:
  1 front right, 2 rear left, 3 front left, 4 rear right; the core's
  allocation order). The default maps Betaflight's printed numbering (M1
  rear right, M2 front right, M3 rear left, M4 front left); on the other
  frames output n drives motor n (ADR-0016). The core refuses to arm
  (`MotorOutputs`) unless every motor of the frame has exactly one output
  and none is beyond the board's driven outputs.
- **Spin direction** is `MOT_REV`, a bit per output. While disarmed the
  firmware sends a burst of ten "normal"/"reversed" commands every 2 s:
  ESCs are usually powered after the board (USB first, battery later).
  Nothing is stored in the ESC. `MOT_REV` is relative to the direction
  stored in the ESC: changing that setting in an ESC tool flips the
  output again (ADR-0018). It reverses a motor so it turns the frame's way; it
  does not tell the core anything, and on brushed outputs it does nothing
  (no ESC to command). Rotors that turn the other way from the frame table
  on purpose are the board file's `spin = "reversed"`
  ([Board definition](board-image.md)), which flips the mixer's yaw
  sign.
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

## Compass (QMC5883L, IST8310)

Family `mag` (`oxi_drivers::mag`, trait `Mag`, enum `MagDevice`). The
choice of chips follows what the GNSS/compass modules for small vehicles
carry: the QMC5883L (QST, 0x0D) is on most of them (Matek, GEPRC, HGLRC,
BN-880 class); the IST8310 (iSentek, 0x0E or 0x0C) on Pixhawk-class
modules (Holybro, CUAV, the Cube's ecosystem). The HMC5883L, the
QMC5883P and the modules' IMU-integrated compasses are not written yet.

| | QMC5883L | IST8310 |
|---|---|---|
| identity | `0x0D` reads `0xFF`, and the configuration reads back | `WAI` (`0x00`) reads `0x10` |
| mode | continuous, 200 Hz, ±8 G (3000 counts/G), 512x oversampling | single measurement started after every read, 16x averaging (0.3 uT = 3 mG per count) |
| no sample | `DRDY` clear, or `OVL` set (saturated: dropped, never clipped) | `DRDY` clear; after five empty reads the measurement is started again |

A driver reports the field **in the chip's own axes**, in Gauss. The
mounting goes the same way as the IMU's: the board file's `rotation`
(`mount_rotation`, Betaflight's names) and then forward-left-up to FRD
(`platform_embassy::board::rotate`); with `MAG_ROT` -1 the compass is
fixed to the board and the board's mounting in the vehicle (`BRD_ROT`,
`BRD_*_OFF`, read at boot, ADR-0045) follows, as for the IMU. A compass
in a GNSS module is mounted however the module is, which the board file
cannot know: a `MAG_ROT` code (0..7, the names meaning what Betaflight's
`align_mag` does) is the module's own mounting in the vehicle, applied
alone and at once while disarmed so it can be found on the bench. That the chips' register axes
are the z-up frame `rotate` expects is taken from the datasheets and not
yet checked on a module.

`mag::probe` finds the chip: the board file's driver at its address
first, then every compass driver of this family at its usual addresses;
each must answer its identity and take its configuration; on failure the
bus comes back. The GEPRC board file names a QMC5883L on I2C1, and an
IST8310 module works there unchanged.

The firmware task (`crates/firmware/src/mag.rs`) probes once a second
until a chip answers (a GNSS module powered from the battery may come
later), then reads at 50 Hz, rotates and publishes on `mag::SAMPLE` →
`Inputs::mag`. Half a second of bus errors counts as unplugged and the
probing starts again. An absent compass is harmless: no boot fault, no
arm refusal (only the position modes need a heading, and they ask for
the estimator's heading flag). The bus may be the barometer's: both tasks
run on the I/O executor and a transaction never awaits. Status line
(rotation slot 19): `mag qmc5883l i2c1 0x0d rot 0 484 mG err 0`, or
`mag i2c1: no compass answers, probe N err E`.

What the core does with it: the estimator fuses the tilt-compensated
heading through an innovation gate (a disturbed reading is refused, tested
with a field turned by 60 degrees for 2 s), resets the heading to the
compass after 5 s of continuous refusal (F9), and ignores non-finite or
zero readings. Hard and soft iron: [Estimator](estimator.md#compass-calibration).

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
`vtx levels 25 100 400 800 mW`. When no answer came since the line
before, the line reads `vtx silent, was sa2.1 5865MHz, q N bad B`; the
receiver's device line likewise reads `rc dev silent, was <name>` when
no byte arrived since it was last written (both are powered by the
battery on a typical quad, so they fall silent when it is pulled).

The band table with its names and the power labels live in the ground
station (OxiDeck: VEHICLE → VTX, standard table or an imported Betaflight
VTX table file), not in the vehicle.

Measured on the GEPRC F405 with a SmartAudio 2.1 transmitter: power
29 dBm → 14 dBm at boot and back by parameter. **Host-tested only:**
Tramp, SmartAudio 1/2 power, frequency, channel and pit commands.

## Analog OSD (MAX7456)

`oxi_drivers::osd::max7456`, against `SpiDevice` like the flash. Detect by
OSDM's reset value, software reset, configure, a once-a-second check and
`flush`, which writes only changed cells in auto-increment runs (at most
128 bytes per chip-select period). The layout, the settings and the task
are on the [Analog OSD](osd.md) page.

## A dead SPI line is not a sample (DL472)

An SPI read whose MISO line is stuck high (a broken trace, a chip
without power) returns `0xFF` in every byte: the status register then
shows its data-ready bit and every data word reads -1, which would pass
as a sample. The IMU drivers that read a status register and then the
data (`icm42688p`, `icm426xx`, `icm42670p`, `icm45686`, the ICM-20948
bank map, the MPU-6000/6500/9250 and ICM-206xx map, `lsm6dsv`,
`lsm9ds1`, `bmi088`) return `DriverError::BusStuckHigh` when the status
and the data are all ones (`imu::stuck_high`). The firmware counts it as
an IMU error, like a bus error, and no sample reaches the step, so the
step's silent-IMU detection takes over. A real sample is never all ones:
the accelerometer reads gravity. The ADIS16xxx burst already fails its
checksum and its zero first word on all ones.

## Known chip behaviour

- **DPS310 on the GEPRC F405:** the coefficient-source register names the
  internal temperature sensor, which reads about 22 C low; the external
  one reads plausibly. Infineon's fuse-bit workaround (used by INAV and
  ArduPilot, applied by our driver) does not change it on this chip.
  Altitude is unaffected (it is relative to the boot reference); absolute
  pressure is about 340 Pa off. Details: `docs/work-packages.md`.

Adding a driver: [Add a sensor driver](../guides/add-sensor-driver.md).
