<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0047: One driver per chip, measurements published separately, drivers chosen by the board file

**Status:** Accepted (2026-11-27, by the owner, with the three open
questions answered as proposed: see "Owner's answers" at the end;
written by a worker session for the coordinator; decision-log row
DL324). Written as design and staged plan; done since: DM1 (PR 112, DL328 to DL330) and DM2 (PR 114, DL333 to DL336); DM3 to DM9 open. Records two owner decisions of
2026-11-27: driver selection "PX4's method" and the driver model "PX4's
logic". Replaces the driver `tier` of ADR-0007's consequences and of
`crates/drivers/manifest.toml`; keeps ADR-0007's enum dispatch. Touches
ADR-0008 (board files), ADR-0009 (tiers), ADR-0010 (HAL), ADR-0026
(`hotpath`), ADR-0033 BC7f and BC7i (the Cube's SPI barometers and its
AK09916), ADR-0044 (instances and priority), ADR-0045 (rotation) and DL66.

## 1. Context

### 1.1 Drivers are grouped by output family

`crates/drivers/manifest.toml` has one table per family: `imu`, `baro`,
`mag`, `gnss`, `rc`, `flash`. A family is a contract: an `imu` driver
implements `Imu::read(t) -> ImuSample`, which is gyro **and**
accelerometer **and** temperature from one driver. `build.rs` turns each
family into an enum (`ImuDevice`, `MagDevice`, ...) with a `create()`
factory that hands a driver **one** bus handle (`BusHandle::Spi(dev)` or
`BusHandle::I2c(bus, addr)`). That shape does not fit four kinds of chip:

| Misfit | Chips | What breaks |
|---|---|---|
| One measurement of a pair only | L3GD20, FXAS21002C (gyro only) | cannot fill an `ImuSample`; nothing in the contract pairs two chips |
| Measurements of two families in one die | LSM303D, FXOS8701CQ (accelerometer and compass) | the accelerometer half is not an IMU, the compass half sits in another family's enum; one die, two drivers |
| Two dies, two chip selects or addresses | BMI055, BMI085, and the BMI088 today | the factory gives one device; `bmi088` works around it with a `new_spi(acc, gyr)` constructor outside the factory and, on I2C, a search for the gyro's address |
| A chip behind another chip | AK09916 inside the ICM-20948 | done with the manifest keys `spi_module` / `spi_via` and a board-file entry that repeats the IMU's chip select (ADR-0033 BC7i); boardlint carries a special case for the shared pin |

The bus kind also leaks into module names: `baro::ms5611` and
`baro::ms5611_spi` are the same chip, `mag::ak09916` and
`mag::icm20948_ak09916` the same compass, each pair selected by the board
file's bus kind (`spi_module`, `spi_tier`).

The driver batch of 2026-11-27 (on its worker branches, book page
`subsystems/drivers.md`) wrote 5 IMU modules, 8 compasses and several
barometers, and left these chips out for the reasons above:

- **ICM-45686**: PX4 reads its FIFO only; the data registers and the
  data-ready status outside the FIFO were not in the sources read. Not a
  model problem but a read mode (section 3.6). It is the Cube Orange+'s
  `alternatives` entry for both IMUs.
- **BMI055, BMI085**: two dies behind two chip selects.
- **L3GD20, FXAS21002C**: gyro only.
- **LSM303D, FXOS8701CQ**: accelerometer and compass.
- The batch's LSM9DS1 driver reads the accelerometer-and-gyro die and
  leaves its magnetometer die (its own chip select) unread for the same
  reason.

### 1.2 Drivers are chosen by tier

Every manifest entry has `tier` 0 or 1; the drivers crate's `tier0` /
`tier1` features choose what is compiled. The F405 firmware builds `tier0`,
the H7 `tier1`. So the GEPRC image carries the BMI088 (the Crazyflie's)
and four barometers while the board has one ICM-42688-P and one DPS310,
and a new compass in tier 0 would be probed on every F405 board ("a
change for the existing ones", the manifest's note on `lis3mdl`). The
tier says nothing about what a board has.

### 1.3 What the control step does with the IMU today

The control interrupt (`TIM6_DAC`, `crates/firmware/src/main.rs`) reads
the IMU inside the step at 1 kHz: `c.imu.read(t)` on the one `ImuDev`
chosen at boot (`setup_imu`, the first `imu*` entry that answers on the
H7, `sensors_h7::setup_imu`), the board rotation applied to `gyro_rps` and
`accel_mps2` with one `mount`, then `Autopilot::step`. `DataNotReady`
gives a step without a sample; another error counts `IMU_ERRORS`. The
read is part of the step's function set that `hotpath` (ADR-0026) pins;
DL66 asks that the F405 step and its function set stay as they are where
a change is not about them. On I2C (the Crazyflie's BMI088) the read is
two transfers in the step (ADR-0024 §10, D8).

## 2. The reference, verified

Read in the PX4 tree on 2026-11-27 (reading log, row "ADR-0047"); facts
only, no code.

| Topic | PX4 | Where |
|---|---|---|
| Measurement publishing | a driver holds one helper object per measurement it has (`PX4Accelerometer`, `PX4Gyroscope`, `PX4Magnetometer`, ...) and calls its `update(timestamp_sample, x, y, z)`; each helper publishes its own multi-instance topic (`sensor_accel`, `sensor_gyro`, `sensor_mag`) with a device id | `src/lib/drivers/accelerometer/PX4Accelerometer.hpp`, `gyroscope/` |
| Gyro only, accel+mag | `l3gd20` holds a gyroscope helper only; `lsm303d` an accelerometer and a magnetometer helper; `fxas21002c`, `fxos8701cq` likewise | `src/drivers/imu/st/l3gd20/L3GD20.hpp`, `st/lsm303d/LSM303D.hpp`, `imu/nxp/*` |
| Two dies | one driver directory, two classes (`BMI055_Accelerometer`, `BMI055_Gyroscope`); the start command's `-A` / `-G` picks the device type, so a board starts it twice, one instance per die and chip select | `src/drivers/imu/bosch/bmi055/bmi055_main.cpp` |
| Chip behind a chip | the ICM-20948 driver starts its AK09916 through the IMU's I2C master (`-M`); externally `icm20948_i2c_passthrough` opens the path and `ak09916` is started last | `boards/cubepilot/cubeorange/init/rc.board_sensors`, `ROMFS/px4fmu_common/init.d/rc.sensors` |
| Pairing | the sensors module makes one `VehicleIMU(i, accel i, gyro i)` per uORB instance index where both an accelerometer and a gyro topic exist; the gyro subscription drives it, the accelerometer is consumed to catch up with the gyro's sample time | `src/modules/sensors/sensors.cpp` (`InitializeVehicleIMU`), `vehicle_imu/VehicleIMU.cpp` |
| Rate loop input | `VehicleAngularVelocity` reads the selected gyro's topic directly (by device id from `sensor_selection`) | `src/modules/sensors/vehicle_angular_velocity/VehicleAngularVelocity.cpp` |
| Per-board selection | a board's `default.px4board` enables the drivers of its own chips (Cube Orange: `ICM20602`, `ICM20649`, `ICM20948`, `MS5611`, ...) and common sets; `COMMON_MAGNETOMETER` selects 15 compass drivers, `COMMON_BAROMETERS` the barometers; the 1 MB `fmu-v2` takes `HMC5883` alone instead of the common set, and its own `MPU6000`, `L3GD20`, `LSM303D` | `boards/*/default.px4board`, `src/drivers/magnetometer/Kconfig` |
| External probing | with `SENS_EXT_I2C_PRB` set, the start script starts every compiled-in external compass with `-X -q` (external buses, quiet when absent), the AK09916 last | `ROMFS/px4fmu_common/init.d/rc.sensors` |

## 3. Decision: the driver model

### 3.1 One driver per chip, measurements declared

A driver module is one chip (or one chip family with one register map, as
the batch's `icm426xx`). Its manifest entry says what it measures:

```toml
[[chip]]
id       = "lsm303d"
module   = "chip::lsm303d"
buses    = ["spi", "i2c"]          # adapters the module accepts
measures = ["accel", "mag", "temp"]
```

Measurements are `accel`, `gyro`, `mag`, `baro`, `temp` (and later
`range`, `airspeed`, ...). Each has its own sample type in `core-types`
or the drivers crate (gyro and accelerometer as vectors with their clip
flag and range, the compass as `MagSample`, the barometer as
`BaroSample`), and a driver returns each one separately. The family
contracts `Imu`, `Mag`, `Baro` become per-measurement contracts; the
`ImuSample` the core takes does not change: the platform assembles it
(3.4).

### 3.2 Dies are instances

A package with two dies is one manifest entry with a die table:

```toml
[[chip]]
id    = "bmi055"
module = "chip::bmi055"
buses = ["spi", "i2c"]
dies  = { accel = ["accel", "temp"], gyro = ["gyro"] }
```

The factory creates **one driver instance per die**, each with its own
bus handle (chip select or address), as PX4 starts the BMI055 twice. The
BMI088 moves to the same shape (DM6); its gyro-address search on I2C is
replaced by the board file's address table.

### 3.3 The bus is an adapter

A driver is written against a small register interface, not against SPI
or I2C:

- `SpiRegs<D>`: an `oxi_hal::spi::SpiDevice` plus the chip's SPI
  convention, declared by the driver (read bit, auto-increment bit, dummy
  bytes before data: the BMI088 accelerometer's one byte, the MS5611's
  commands);
- `I2cRegs<B>`: an `oxi_hal::i2c::I2c` bus and an address;
- `Via<H>`: a chip reached through another chip's I2C master (the AK09916
  through the ICM-20948). The host chip's driver declares the chips it can
  host (`hosts = ["ak09916"]`) and provides the adapter.

So `ms5611` and `ms5611_spi` become one module, `ak09916` and
`icm20948_ak09916` one module plus the ICM-20948's `Via` adapter. The
manifest keys `spi_module`, `spi_tier`, `spi_via` go. Adapters are
`#[inline(always)]` wrappers of the HAL calls they stand for, so a driver
on `SpiRegs` compiles to the transfers it makes today (checked by
`hotpath`, DM4 and DM5).

### 3.4 The sensor layer pairs accelerometer and gyro

What the core calls an IMU (one `SensorId`, ADR-0044 §3) is a **pair**: a
gyro source and an accelerometer source. The board file names it (4.2).
A chip that measures both is its own pair, which is every board file
today.

The platform's sensor layer holds, per pair, the gyro instance, the
accelerometer instance when it is another one, and a rotation per part.
In the step it produces the `ImuSample` the core reads, as today.

### 3.5 Reading a split pair in the step (the hot path)

The read stays in the control step at the loop rate (no topic between the
driver and the step, as today):

1. **The gyro triggers.** The gyro instance is read first; its data-ready
   decides whether the step has an IMU sample, as the one chip's does
   today (`DataNotReady`: no sample this step). PX4's `VehicleIMU` is
   driven by the gyro the same way, and the rate loop runs on the gyro.
2. **The accelerometer follows in the same step,** right after the gyro,
   without a wait: its newest output registers. If its status says no new
   data, the last accelerometer value is held. A held value older than
   `IMU_ACC_HOLD` steps (4 proposed, open question 2) drops the pair's
   sample and counts as an IMU error, so a dead accelerometer is a failed
   IMU for ADR-0044's health state, not a frozen one.
3. **One time.** The sample is stamped with the step's `t`, as today; the
   two reads are a few microseconds apart on SPI, against 1 ms between
   steps. Each part's rotation is applied to its own vector; the step
   already makes two `mount` calls (gyro, accelerometer), so a split pair
   changes their operand, not their number.
4. **Temperature** comes from the part whose die declares `temp`, the
   gyro's first.
5. **Rates.** Each die is set to an output rate at or above the loop rate
   where the chip can (the BMI055's gyro at 2 kHz); a gyro
   slower than the loop (the L3GD20's 760 Hz) gives steps without a
   sample, which the core already handles.

**Built only where used.** The split path (second instance, hold counter,
second rotation) is compiled only into an image whose board file has a
split pair: the firmware's build script emits `cfg(oxi_split_imu)` from
the board file, as it emits `cfg(oxi_traffic)` (DL321). On the GEPRC F405
the pair is one ICM-42688-P, the accelerometer slot is a zero-sized
"same chip" type, and the step keeps its structure: one out-of-line read,
two `mount` calls.

**A die with a slow second measurement in the loop** (the LSM303D's
compass when its accelerometer is in a pair): its instance lives in the
loop's context and publishes the slow measurement to the existing topic
(`mag`) at its own divider, in an out-of-line call after the step's
outputs are written, so the step's measured segments do not include it.
That call is generated only when the image has such a die. A chip whose
measurements are all slow (a compass, a barometer) lives in its task as
today.

**Cost.** GEPRC (no split pair, no slow second measurement): the step's
function set and instruction counts stay within `hotpath`'s tolerances
from DM4 on; DM2 shrinks it (fewer `ImuDevice` variants in the image) and
rewrites the baseline once with that reason. A board with a split pair
pays a second SPI transfer per step (estimate: under 10 µs at the
F405's SPI clock, measured on the first such board) and a few hundred
bytes of flash; the H7 boards are not size-bound. The F405 size budget
can only fall in this ADR's stages: the image loses the drivers its board
does not have.

### 3.6 FIFO is a read mode, not a model

A chip read through its FIFO (the ICM-45686) returns the newest complete
frame from `read` and drops the rest, so the step sees one sample per
step as from the data registers. Reading every FIFO frame (PX4's way,
with integration) is a later change to the core's input, not part of this
ADR.

### 3.7 Instances and priority

A pair, a compass and a barometer are each one instance with the id of
its board-file key and the `priority` key of ADR-0044 §4. The parts of a
pair have no id of their own; a failure of either part is a failure of
the pair. PX4 votes accelerometers and gyros separately; ADR-0044 keeps
one id per IMU and this ADR follows it.

## 4. Decision: drivers chosen by the board file

### 4.1 What an image compiles

An image compiles exactly:

1. the chips of the board's own entries (`[sensor.*]`, their `type` and
   their `alternatives`), with every die and every adapter they need, and
2. the chips of the board's **external sets**, probed at boot on the
   board's external buses.

Sets are defined once, in the manifest:

```toml
[set.mag-small]      # F405: the common GNSS-module compasses (owner's answer 1)
chips = ["qmc5883l", "qmc5883p", "ist8310", "hmc5883l"]

[set.mag-common]     # large-flash boards: every compass driver
chips = ["qmc5883l", "ist8310", "lis3mdl", "hmc5883l", "ak09916", "rm3100", "..."]

[set.baro-common]
chips = ["dps310", "bmp280", "bmp388", "ms5611", "..."]
```

and a board picks them:

```toml
[drivers]
external = ["mag-small"]                     # GEPRC F405
# external = ["mag-common", "baro-common"]   # Cube Orange, Orange+
```

The drivers crate's build script reads `OXI_BOARD` (the variable the
firmware build already takes, with the same default board) and the board
file through `oxi-board` as a build-dependency (it reads the manifest as
data and does not depend on the drivers crate, so there is no cycle).
Without `OXI_BOARD` in a host build (tests, simulator, replay) every
driver is compiled, as `tier1` does today. The manifest's `tier` and the
`tier0` / `tier1` features of the drivers crate go; ADR-0009's tiers of
the core (ADR-0044's `multi-sensor`) are not touched. Serial protocols
(GNSS, RC) and storage stay as they are: a port's role can change by
parameter, so every protocol of a role the board has is compiled.

### 4.2 Board file schema

Keys stay `[sensor.<kind><n>]`; `n` is the instance id (ADR-0044 §3).
Existing entries keep their meaning; what is new:

```toml
[bus.i2c1]
external = true              # the probe of the external sets runs here
                             # (today a comment says "external")

[sensor.imu0]                # one chip, both measurements: unchanged
type = "icm42688p"
bus = "spi3"
cs = "PA15"

[sensor.imu1]                # two dies, one package: a select per die
type = "bmi055"
bus = "spi1"
cs = { accel = "PC14", gyro = "PC15" }     # I2C: addr = { accel = 0x18, gyro = 0x68 }

[sensor.imu2]                # two chips: the pair names its parts
gyro  = "gyro0"
accel = "accel0"

[sensor.gyro0]
type = "l3gd20"
bus = "spi1"
cs = "PC13"
rotation = "cw270"

[sensor.accel0]
type = "lsm303d"
bus = "spi1"
cs = "PE4"
rotation = "cw90"

[sensor.mag1]                # another measurement of a listed chip
from = "accel0"

[sensor.mag2]                # a chip behind a chip: no bus or select of its own
type = "ak09916"
via = "imu1"                 # replaces the repeated chip select of BC7i
```

A `gyro*` or `accel*` entry is a part, never an instance: it gets no
`SensorId` and only a pair refers to it. A compass on an external bus
keeps today's form (`[sensor.mag0] type = ... bus = ... addr = ...`):
the board's expected chip, tried first, then the set.

### 4.3 boardlint

New or changed checks (`crates/board/src/lint.rs`, against the manifest):

1. a `type` is a manifest chip; the key's kind is a measurement it has
   (an `imu` entry with a `type` needs `accel` and `gyro` from that chip;
   `mag` needs `mag`; `baro` needs `baro`);
2. a chip with `dies` has a `cs` or `addr` table with exactly those die
   names; a one-die chip a scalar;
3. a pair names one `gyro*` and one `accel*` entry, each used by one pair
   only; a part no pair uses is a warning;
4. `from` names an entry whose chip measures the kind; `via` names an
   entry whose chip `hosts` this one, and the entry has no bus of its own;
   the shared-pin exception for `spi_via` goes;
5. every set in `external` exists; a board with sets and no `external`
   bus is a warning;
6. a chip on a bus kind its `buses` lacks is an error, one in
   `other_buses` a warning (as today); an unverified chip a warning (as
   today).

### 4.4 Firmware statics (`tasks.toml`)

No new topic for the IMU: the step reads its pair directly. The
`ImuDev` in `CTRL` becomes the pair type (the same static). New: one
counter of held accelerometer values (`IMU_ACC_HELD`, status and log),
under `cfg(oxi_split_imu)` and listed in `tasks.toml`; the `mag` topic
gains the control task as a writer where a loop die publishes a compass
(LSM303D, FXOS8701CQ). Per-pair statics for several IMUs come with
ADR-0044's stages, not here. `boardlint --statics` and the counts in
`tools/boardlint/tests/boards.rs` and `crates/board/src/placement/tests.rs`
follow the manifest as usual (DL301).

## 5. Migration plan

Each stage is one PR, passes its area's gates, and changes what runs on a
board only where it says so. "Bench" is the coordinator's.

| Id | Stage | Gates and what must hold | Bench |
|---|---|---|---|
| DM1 | Manifest: `[[chip]]` entries with `buses`, `measures`, `dies`, `hosts`; `[set.*]`; the generator reads both forms; generated code unchanged | `firmware` tier; `hotpath` and `boyut` equal to main | none (no change in the image) |
| DM2 | Selection by board file: `[drivers] external`, `[bus.*] external`, the drivers build script reads `OXI_BOARD`; `tier`, `tier0`, `tier1` removed; board files get their sets (F405: `mag-small`, Cube: `mag-common`, `baro-common`) | `firmware`, `boards`; `hotpath` rewritten once (fewer variants in the image, reason in the PR); `boyut` within budget (the image drops other variants and gains the QMC5883P and HMC5883L of `mag-small`) | GEPRC: boot, IMU, DPS310, external compass found as today; Cube: three IMUs, two barometers, compasses |
| DM3 | External probe on `external = true` buses from the image's sets, the board's chip first (`mag::probe` generalised; barometers on large boards) | `firmware`, `boards`; `hotpath` equal | GEPRC compass on I2C1; Cube GPS1 compass |
| DM4 | Bus adapters (`SpiRegs`, `I2cRegs`, `Via`) and per-measurement contracts; every existing driver wrapped so it compiles unchanged; `ms5611` + `ms5611_spi` and `ak09916` + `icm20948_ak09916` merged; `spi_module`, `spi_tier`, `spi_via` gone | `firmware`, `boards`, `quick`; `hotpath` equal for GEPRC (the ICM-42688-P not yet moved) | Cube: both MS5611 on SPI, the AK09916 through the ICM-20948 |
| DM5 | The pair in the step: pair type, two rotations, `cfg(oxi_split_imu)`; the ICM-42688-P on `SpiRegs` and the motion contract | `firmware`; `hotpath` within tolerance without a rewrite (DL66), or a rewrite with the measured difference | GEPRC: worst step and load lines equal within noise; Cube: three IMUs |
| DM6 | BMI088 as two die instances; the Crazyflie board file's address table replaces the gyro search | `firmware`, `boards`; GEPRC `hotpath` equal | none now (the Crazyflie is set aside); host trace tests |
| DM7 | The skipped chips: BMI055, BMI085 (two dies), L3GD20, FXAS21002C (gyro), LSM303D, FXOS8701CQ (accelerometer and compass, the slow-measurement path), the LSM9DS1's magnetometer die | `quick`, `boards` (a test board file per shape); GEPRC `hotpath` equal | none (no board here has them; manifest `verified` absent) |
| DM8 | FIFO read mode; the ICM-45686 | `quick`, `firmware`; GEPRC `hotpath` equal | Cube Orange+: both IMUs if they are ICM-45686 |
| DM9 | The family contracts and the old manifest tables removed; book pages `subsystems/drivers.md`, `subsystems/board-image.md`, `guides/add-board.md` rewritten for the new model | `full` | none |

**The drivers of the 2026-11-27 batch.** Merged before DM1, they carry
`tier = 1` and their family; DM1 gives each `measures` mechanically, DM2
turns `tier = 1` into set membership (compasses into `mag-common`,
barometers into `baro-common`; IMUs are never in a set, they enter
through a board file). DM4 wraps them like every other driver; a module
moves to the adapter interface when it is next touched, not in one sweep.
Merged after DM2, a new driver has no `tier` and joins a set or a board
file.

## 6. PX4 and Oxipilot

| Topic | PX4 | Oxipilot after this ADR |
|---|---|---|
| Driver unit | one driver per chip | the same |
| Measurement output | one helper and one uORB topic per measurement | one return per measurement; the gyro and accelerometer go straight to the step, slow ones to their topics |
| Two dies | one driver, two classes, started twice | one manifest entry with a die table, two instances |
| Chip behind a chip | the host driver starts it (`-M`), or a passthrough | `via` in the board file, the host's `Via` adapter |
| Bus | `device::SPI` / `device::I2C` base classes | `SpiRegs` / `I2cRegs` / `Via` adapters over the HAL traits |
| Pairing | accelerometer and gyro of the same instance index, gyro-driven | named in the board file (a one-chip IMU pairs itself), gyro-triggered, read in the step |
| Rate loop input | the selected gyro's topic | the pair read in the step at the loop rate |
| Per-measurement voting | accelerometers and gyros separately | one id per pair (ADR-0044) |
| Read mode | FIFO for every IMU | data registers; FIFO where a chip needs it (newest frame) |
| Selection | `default.px4board` per board: own chips and common sets (Kconfig) | the board file: own chips and named sets (manifest) |
| External probing | `SENS_EXT_I2C_PRB`, every compiled-in compass started with `-X -q` | every chip of the image's sets probed on `external` buses, always on |
| Dispatch | C++ classes, virtual calls | generated enums (ADR-0007) |

## 7. Consequences

- A board file says what its image contains; a new F405 board does not
  carry another board's chips, and adding a compass to `mag-common`
  changes no F405 board.
- Every chip shape in section 1.1 fits without a special case; boardlint
  loses the `spi_via` exception and gains the pair and die checks.
- The GEPRC step is unchanged in structure; its baseline is rewritten
  once (DM2, smaller) and held after that.
- Building the firmware for a board now needs that board's file to
  choose drivers (it already needs it for pins); a host build without a
  board compiles all drivers.
- More instance types in the platform layer (pair, part, slow-measurement
  service), each built only where a board uses it.

## 8. Alternatives and why they were rejected

- **Keep the tiers and add tier 2.** Still not what a board has; every new
  compass in the F405's tier changes every F405 board.
- **Per-driver cargo features.** A build script cannot enable a
  dependency's features, so every build entry would have to spell out the
  board's list; the board file is the one place.
- **A topic between the IMU driver and the step** (PX4's shape). Adds a
  copy and a hand-over in the 1 kHz path and changes the F405 step for no
  gain on its one-chip IMU; ADR-0024 D8's I/O-executor read stays an
  option for I2C IMUs only.
- **Pairing by index order (PX4's `i, i`).** Our parts are soldered and
  named; a board file pairing them is explicit and checked by boardlint.
- **Two board entries for a two-die chip.** The dies are one part with one
  rotation; a die table keeps one entry and one rotation.

## Owner's answers (2026-11-27)

1. `mag-small` is QMC5883L, QMC5883P, IST8310 and HMC5883L. The F405
   image grows by the QMC5883P and HMC5883L drivers in DM2; the size is
   measured there.
2. A split pair holds the accelerometer value up to 4 steps.
3. No parameter: the external probe always runs on `external` buses.

The questions as they were asked:

1. **The F405 compass set.** Proposed `mag-small` = today's tier-0 pair
   (QMC5883L, IST8310), so the F405 probe does not change. Add the
   QMC5883P (newer GNSS modules) and the HMC5883L as well?
2. **Accelerometer hold on a split pair.** Proposed: hold the last value
   up to 4 steps, then drop the pair's sample (counted as an IMU error).
   PX4 does not hold: it integrates whatever accelerometer samples
   arrived. Accept 4?
3. **External probe switch.** PX4 gates the probe with `SENS_EXT_I2C_PRB`.
   Proposed: no parameter, the probe always runs on `external` buses (as
   ours does today on the compass's bus). Agree?
