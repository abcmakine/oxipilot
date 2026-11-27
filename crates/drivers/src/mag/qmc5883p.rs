// SPDX-License-Identifier: BSD-3-Clause
//! QST QMC5883P three-axis magnetometer over I2C.
//!
//! Not verified on hardware; written from the register facts in PX4's
//! QMC5883P driver (BSD-3-Clause, read for facts only) and QST's QMC5883P
//! datasheet as the author knows it (not fetched in this session). No code
//! was copied (clean room).
//!
//! Not the QMC5883L's register map (another address, the chip id at
//! 0x00, data from 0x01, status at 0x09), so it is its own module. The
//! field is given in the data registers' axes; the board file's rotation
//! turns it.
//!
//! Identity: `CHIP_ID` (0x00) reads 0x80. Configuration: the axis sign
//! register 0x29 = 0x06 (the datasheet's start sequence), `CNTL2` (0x0B)
//! = 0x08 (±8 G, 3750 counts per Gauss), then `CNTL1` (0x0A) = 0x8F
//! (continuous mode, 200 Hz, over-sampling 8 and down-sampling 4), read
//! back. No soft reset (`CNTL2` bit 7; it needs a wait an I2C transaction
//! cannot express).
//!
//! Data: one 9-byte burst from 0x01: X, Y, Z little-endian, two unused
//! bytes, `STATUS` (0x09: `DRDY` bit 0, `OVFL` bit 1).

use core_types::{MagSample, SensorId, Timestamp, Vec3};
use oxi_hal::i2c::I2c;

use crate::DriverError;
use crate::mag::{Mag, MagCaps, le_i16};

/// 7-bit address.
pub const ADDRESS: u8 = 0x2C;
/// Chip id register.
pub const CHIP_ID: u8 = 0x00;
/// Expected chip id.
pub const CHIP_ID_VALUE: u8 = 0x80;
/// First data register (X LSB); `STATUS` is the ninth byte from here.
pub const DATA: u8 = 0x01;
/// Control 1: down-sampling [7:6], over-sampling [5:4], rate [3:2], mode [1:0].
pub const CNTL1: u8 = 0x0A;
/// Control 2: soft reset bit 7, self-test bit 6, range [3:2].
pub const CNTL2: u8 = 0x0B;
/// Axis sign register.
pub const AXIS_SIGN: u8 = 0x29;
/// The axis sign value of the datasheet's start sequence.
pub const AXIS_SIGN_VALUE: u8 = 0x06;
/// ±8 G.
pub const RANGE_8G: u8 = 0x08;
/// Continuous mode, 200 Hz, over-sampling 8, down-sampling 4.
pub const CONTINUOUS_200HZ: u8 = 0x8F;
/// Gauss per count at ±8 G (3750 counts per Gauss).
pub const GAUSS_PER_LSB: f32 = 1.0 / 3750.0;
const DRDY: u8 = 0x01;
const OVFL: u8 = 0x02;

/// QMC5883P driver.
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
        self.read_regs(CHIP_ID, &mut id)?;
        if id[0] != CHIP_ID_VALUE {
            return Err(DriverError::WhoAmI {
                expected: CHIP_ID_VALUE,
                got: id[0],
            });
        }
        self.write_reg(AXIS_SIGN, AXIS_SIGN_VALUE)?;
        self.write_reg(CNTL2, RANGE_8G)?;
        self.write_reg(CNTL1, CONTINUOUS_200HZ)?;
        let mut c = [0u8];
        self.read_regs(CNTL1, &mut c)?;
        if c[0] != CONTINUOUS_200HZ {
            return Err(DriverError::ConfigNotKept {
                reg: CNTL1,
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
        let mut b = [0u8; 9];
        self.read_regs(DATA, &mut b)?;
        let status = b[8];
        if status & DRDY == 0 || status & OVFL != 0 {
            return Err(DriverError::DataNotReady);
        }
        let g = GAUSS_PER_LSB;
        Ok(MagSample {
            t,
            id: self.sensor,
            field_gauss: Vec3::new(le_i16(&b, 0) * g, le_i16(&b, 2) * g, le_i16(&b, 4) * g),
        })
    }

    fn caps(&self) -> MagCaps {
        MagCaps {
            sample_rate_hz: 200.0,
            range_gauss: 8.0,
        }
    }
}

#[cfg(test)]
mod tests {
    use oxi_hal::i2c::ErrorKind;

    use super::*;
    use crate::trace::TraceI2c;

    const BOOT: &str = "> R 0x00 -> 0x80\n> W 0x29 0x06\n> W 0x0B 0x08\n> W 0x0A 0x8F\n\
                        > R 0x0A -> 0x8F\n";

    fn driver(trace: &str) -> Driver<TraceI2c<'_>> {
        Driver::new(TraceI2c::new(trace, ADDRESS), ADDRESS, SensorId(0))
    }

    #[test]
    fn boot_sets_the_axis_signs_and_the_8_gauss_range_before_the_mode() {
        let mut d = driver(BOOT);
        assert_eq!(d.init(), Ok(()));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_sample_is_scaled_at_3750_counts_per_gauss() {
        // x 1875 = 0.5 G; y -750 = -0.2 G; z 375 = 0.1 G.
        let t = format!("{BOOT}> R 0x01 -> 0x53 0x07 0x12 0xFD 0x77 0x01 0 0 0x01\n");
        let mut d = driver(&t);
        d.init().unwrap();
        let s = d.read(Timestamp::from_micros(5)).unwrap();
        assert!((s.field_gauss - Vec3::new(0.5, -0.2, 0.1)).max_abs() < 1e-6);
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn stale_or_overflowed_data_is_not_a_sample() {
        let t = format!(
            "{BOOT}> R 0x01 -> 0 0 0 0 0 0 0 0 0x00\n> R 0x01 -> 0xFF 0x7F 0 0 0 0 0 0 0x03\n"
        );
        let mut d = driver(&t);
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_wrong_chip_id_is_refused() {
        let mut d = driver("> R 0x00 -> 0xFF\n");
        assert_eq!(
            d.init(),
            Err(DriverError::WhoAmI {
                expected: 0x80,
                got: 0xFF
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
