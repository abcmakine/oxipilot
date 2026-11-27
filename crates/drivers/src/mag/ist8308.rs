// SPDX-License-Identifier: BSD-3-Clause
//! iSentek IST8308 three-axis magnetometer over I2C.
//!
//! Not verified on hardware; written from the register facts in PX4's
//! IST8308 driver (BSD-3-Clause, read for facts only) and iSentek's
//! IST8308 datasheet as the author knows it (not fetched in this session).
//! No code was copied (clean room).
//!
//! Not the IST8310's register map (status and data at 0x10, a continuous
//! mode, a range setting), so it is its own module. The field is given in
//! the data registers' axes, as for the IST8310; the board file's
//! rotation turns it.
//!
//! Identity: `WAI` (0x00) reads 0x08. Configuration, in this order:
//! `ACTR` (0x20) 0 (not suspended), `CNTL1` (0x30) 0 (noise suppression
//! filter bits clear), `CNTL4` (0x34) 0x01 (±200 µT, 13.2 counts per µT),
//! `OSRCNTL` (0x41) 0x2D (32x over-sampling on every axis, which allows up
//! to 50 Hz), then `CNTL2` (0x31) 0x06 (continuous measurement at 50 Hz),
//! read back. No soft reset (`CNTL3`; the chip needs up to 50 ms after
//! it, a wait an I2C transaction cannot express).
//!
//! Data: one 7-byte burst from `STAT` (0x10, `DRDY` bit 0): X, Y, Z
//! little-endian. The chip has no overflow flag: a count at or beyond the
//! ±200 µT range (2640) is taken as saturated and dropped.

use core_types::{MagSample, SensorId, Timestamp, Vec3};
use oxi_hal::i2c::I2c;

use crate::DriverError;
use crate::mag::{Mag, MagCaps, le_i16};

/// 7-bit address.
pub const ADDRESS: u8 = 0x0C;
/// Who-am-I register.
pub const WAI: u8 = 0x00;
/// Expected who-am-I.
pub const WAI_VALUE: u8 = 0x08;
/// Status: `DRDY` bit 0, `DOR` bit 1; the data follows.
pub const STAT: u8 = 0x10;
/// Action register: `SUSPEND_EN` bit 1.
pub const ACTR: u8 = 0x20;
/// Control 1: noise suppression filter [6:5].
pub const CNTL1: u8 = 0x30;
/// Control 2: `MODE` [4:0].
pub const CNTL2: u8 = 0x31;
/// Control 4: dynamic range [1:0].
pub const CNTL4: u8 = 0x34;
/// Over-sampling ratio: y [5:3], x and z [2:0].
pub const OSRCNTL: u8 = 0x41;
/// Continuous measurement at 50 Hz.
pub const MODE_CONTINUOUS_50HZ: u8 = 0x06;
/// ±200 µT range.
pub const RANGE_200UT: u8 = 0x01;
/// 32x over-sampling on every axis.
pub const OSR_32: u8 = 0x2D;
/// Gauss per count: 13.2 counts per µT.
pub const GAUSS_PER_LSB: f32 = 0.01 / 13.2;
/// The ±200 µT range in counts: a reading at or past it is saturated.
const FULL_SCALE: f32 = 2640.0;
const DRDY: u8 = 0x01;

/// IST8308 driver.
pub struct Driver<B> {
    bus: B,
    address: u8,
    sensor: SensorId,
    ready: bool,
}

impl<B: I2c> Driver<B> {
    /// Creates the driver for the chip at `address`; does not touch the
    /// bus.
    pub fn new(bus: B, address: u8, sensor: SensorId) -> Self {
        Self {
            bus,
            address,
            sensor,
            ready: false,
        }
    }

    /// Returns the bus.
    pub fn release(self) -> B {
        self.bus
    }

    fn read_regs(&mut self, reg: u8, buf: &mut [u8]) -> Result<(), DriverError> {
        self.bus
            .write_read(self.address, &[reg], buf)
            .map_err(DriverError::i2c)
    }

    fn write_reg(&mut self, reg: u8, value: u8) -> Result<(), DriverError> {
        self.bus
            .write(self.address, &[reg, value])
            .map_err(DriverError::i2c)
    }
}

impl<B: I2c> Mag for Driver<B> {
    fn init(&mut self) -> Result<(), DriverError> {
        self.ready = false;
        let mut id = [0u8];
        self.read_regs(WAI, &mut id)?;
        if id[0] != WAI_VALUE {
            return Err(DriverError::WhoAmI {
                expected: WAI_VALUE,
                got: id[0],
            });
        }
        self.write_reg(ACTR, 0)?;
        self.write_reg(CNTL1, 0)?;
        self.write_reg(CNTL4, RANGE_200UT)?;
        self.write_reg(OSRCNTL, OSR_32)?;
        self.write_reg(CNTL2, MODE_CONTINUOUS_50HZ)?;
        let mut c = [0u8];
        self.read_regs(CNTL2, &mut c)?;
        if c[0] != MODE_CONTINUOUS_50HZ {
            return Err(DriverError::ConfigNotKept {
                reg: CNTL2,
                got: c[0],
            });
        }
        self.ready = true;
        Ok(())
    }

    fn read(&mut self, t: Timestamp) -> Result<MagSample, DriverError> {
        if !self.ready {
            return Err(DriverError::NotInitialized);
        }
        let mut b = [0u8; 7];
        self.read_regs(STAT, &mut b)?;
        if b[0] & DRDY == 0 {
            return Err(DriverError::DataNotReady);
        }
        let raw = [le_i16(&b, 1), le_i16(&b, 3), le_i16(&b, 5)];
        if raw.iter().any(|r| r.abs() >= FULL_SCALE) {
            return Err(DriverError::DataNotReady);
        }
        let [x, y, z] = raw.map(|r| r * GAUSS_PER_LSB);
        Ok(MagSample {
            t,
            id: self.sensor,
            field_gauss: Vec3::new(x, y, z),
        })
    }

    fn caps(&self) -> MagCaps {
        MagCaps {
            sample_rate_hz: 50.0,
            range_gauss: 2.0,
        }
    }
}

#[cfg(test)]
mod tests {
    use oxi_hal::i2c::ErrorKind;

    use super::*;
    use crate::trace::TraceI2c;

    const BOOT: &str = "> R 0x00 -> 0x08\n> W 0x20 0x00\n> W 0x30 0x00\n> W 0x34 0x01\n\
                        > W 0x41 0x2D\n> W 0x31 0x06\n> R 0x31 -> 0x06\n";

    fn driver(trace: &str) -> Driver<TraceI2c<'_>> {
        Driver::new(TraceI2c::new(trace, ADDRESS), ADDRESS, SensorId(0))
    }

    #[test]
    fn boot_sets_range_and_over_sampling_before_the_50_hz_mode() {
        let mut d = driver(BOOT);
        assert_eq!(d.init(), Ok(()));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_sample_is_scaled_at_13_2_counts_per_microtesla() {
        // x 660 counts = 50 uT = 0.5 G; y -330 = -0.25 G; z 132 = 0.1 G.
        let t = format!("{BOOT}> R 0x10 -> 0x01 0x94 0x02 0xB6 0xFE 0x84 0x00\n");
        let mut d = driver(&t);
        d.init().unwrap();
        let s = d.read(Timestamp::from_micros(2)).unwrap();
        assert!((s.field_gauss - Vec3::new(0.5, -0.25, 0.1)).max_abs() < 1e-6);
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn stale_or_saturated_data_is_not_a_sample() {
        // Not ready; then z at -2640 counts, the edge of the range.
        let t = format!("{BOOT}> R 0x10 -> 0x00 0 0 0 0 0 0\n> R 0x10 -> 0x01 0 0 0 0 0xB0 0xF5\n");
        let mut d = driver(&t);
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn an_ist8310_at_the_same_address_is_refused() {
        let mut d = driver("> R 0x00 -> 0x10\n");
        assert_eq!(
            d.init(),
            Err(DriverError::WhoAmI {
                expected: 0x08,
                got: 0x10
            })
        );
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_missing_chip_is_a_bus_error() {
        let mut d = driver("> N\n");
        assert_eq!(d.init(), Err(DriverError::I2c(ErrorKind::Other)));
    }
}
