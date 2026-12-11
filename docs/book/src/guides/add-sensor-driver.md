# Add a sensor driver

Drivers live in `crates/drivers` (`oxi-drivers`). They are generic
over the HAL bus traits and produce core measurement types; the core
never sees them. Background: [Drivers](../subsystems/drivers.md) and
ADR-0007 (enum dispatch from a manifest).

## A chip in an existing family (IMU, barometer, log flash)

1. **Sources.** Write it from the datasheet only, and say so in the
   module comment ([Clean-room policy](../contributing/clean-room.md)).
   If you read another project's driver for a chip quirk, record it in the
   reading log of `docs/clean-room-policy.md`.
2. **Module.** `crates/drivers/src/<family>/<chip>.rs`, declared in the
   family's `mod.rs`. It exposes `pub struct Driver` and a constructor of
   the shape the manifest's bus asks for:
   - `spi`: `Driver::new(bus, sensor)` with `bus: impl oxi_hal::spi::SpiDevice`
     (the chip select is inside the device);
   - `i2c`: `Driver::new(bus, addr, sensor)` with `bus: impl oxi_hal::i2c::I2c`;
   - `uart`: `Driver::new(sensor)`; the platform owns the UART and pushes
     bytes.
3. **Contract.** Implement the family trait: `imu::Imu` (`init`, `read(t)`,
   `caps`), `baro::Baro`, `flash::Flash`; `gnss::Gnss` and `rc::Rc` for
   stream drivers. `read` returns the chip's own axes (z out of the
   package top) and stamps the sample with the `t` it is given; it never
   reads a clock. "No new sample" is `DriverError::DataNotReady`, which
   the firmware does not count as an error.
4. **Manifest.** A `[[chip]]` entry in `crates/drivers/manifest.toml`
   (ADR-0047 DM1): `id` (stable, lowercase, unique across families; board
   files name the driver by it), `module`, `buses` (`["spi"]`, `["i2c"]`)
   and `measures` (`["accel", "gyro"]` is an IMU, `["baro"]` a barometer,
   `["mag"]` a compass); `verified` once it ran on a board. There is no
   `tier`: what an image compiles is chosen by its board file (DM2, see
   [What an image compiles](../subsystems/drivers.md#what-an-image-compiles-adr-0047-dm2)).
   A compass or barometer that a board should find on an external bus
   also goes into the fitting `[set.*]` list (`mag-small`, `mag-common`,
   `baro-common`). GNSS, RC and flash drivers stay in their family tables
   (`[[gnss]]`, `[[rc]]`, `[[flash]]`, with `bus`). `build.rs`
   (`build/gen.rs`) turns the manifest into the family enum
   (`ImuDevice`, `BaroDevice`, `MagDevice`, `FlashDevice`, ...), its
   `create(id, bus, sensor)` and the forwarding trait implementation.
   Nothing is written by hand.
5. **Tests without hardware.** Replay the register sequence from the
   datasheet with the trace devices in `crates/drivers/src/trace.rs`
   (`mock` feature): the test fails when the driver deviates. Put the
   tests next to the driver or in `crates/drivers/src/tests.rs`; recorded
   traces go to `crates/drivers/tests/traces`.
6. **Board file.** `type = "<id>"` in the sensor's table of a board file
   (see [Add a board](add-board.md)). `boardlint` reads the manifest
   (`oxi_board::drivers::DriverCatalog`) and rejects an unknown id or a
   driver on the wrong kind of bus.
7. **Firmware.** Nothing to change for an IMU on SPI or a barometer on
   I2C: `setup_imu` and `setup_baro` (`crates/firmware/src/targets/stm32/setup.rs`) take
   the first sensor of family `imu` / `baro` from the board image and call
   `create` with its driver id. **Limits today:** the firmware's IMU type
   is `ImuDevice<SpiDev, NoI2c>` and its barometer type
   `BaroDevice<NoSpi, I2cBus>`, so an I2C IMU or an SPI barometer cannot be
   built on the board without changing those types; only the first IMU is
   read.
8. **Document** the chip in the table of [Drivers](../subsystems/drivers.md),
   with what was verified on hardware and what only on the host.

## A new family (a rangefinder, ...; `mag` was added this way)

1. A trait module (`crates/drivers/src/<family>/mod.rs`) with the
   contract.
2. A `Kind` constant in `crates/drivers/build/gen.rs` (key, enum name,
   trait path, `Attach::Bus` or `Attach::Stream`, forwarded methods) and
   its table in the `Manifest` struct there, then the manifest table.
3. Re-export the new enum in `crates/drivers/src/lib.rs`.
4. A measurement type in `core-types` if none exists (`MagSample`,
   `RangeSample` already do), and the input slice in `Inputs` (both are
   logged: any change to `Inputs` raises `oxi_log::SCHEMA_VERSION`).
5. The firmware task or control-loop read that feeds it (I/O-bound reads
   go to an I/O task and a `Topic`, as `baro_task` does; only the IMU is
   read in the control interrupt).
6. `boardlint`'s family list (`oxi_board::drivers::family_of`) if board
   files must name it.

## HAL traits

The driver sees only `oxi-hal` (ADR-0010): `spi::SpiDevice`
and `i2c::I2c` are `embedded-hal` 1.0 re-exported, serial is
`embedded-io`. If a driver needs something the HAL does not offer, the
HAL surface is a decision (ADR-0010), not a quick addition: the HAL must
stay small.

## Gates that catch a miss

| Miss | Caught by |
|---|---|
| Manifest entry wrong or module missing | build (`build.rs` reports it): every gate that builds |
| Driver uses `std`, `alloc` or a clock | `nostd` (thumbv7em build of `oxi-drivers`) |
| Register sequence wrong | `test` (trace tests), if you wrote them from the datasheet |
| Board names an unknown driver | `boardlint` |
| Firmware size | `size` |
| Real chip behaviour | only the desk ([Testing](../contributing/testing.md#on-the-board)) |
