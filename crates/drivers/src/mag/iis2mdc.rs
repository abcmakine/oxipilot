// SPDX-License-Identifier: BSD-3-Clause
//! ST IIS2MDC three-axis magnetometer over I2C, and the identical
//! magnetometer of the LSM303AGR.
//!
//! Not verified on hardware; written from the register facts in PX4's
//! IIS2MDC and LSM303AGR drivers (BSD-3-Clause, read for facts only) and
//! ST's datasheets as the author knows them (not fetched in this
//! session). No code was copied (clean room).
//!
//! The two chips have one register map, one identity value and one scale
//! (the IIS2MDC is the industrial grade of the same magnetometer), so one
//! driver reads both; the manifest gives each its own id and the board
//! file names the one it carries. The probe cannot tell them apart and
//! reports an IIS2MDC. The LSM303AGR's accelerometer (another address) is
//! not read.
//!
//! **Axes.** The data registers' z points the other way from a
//! right-handed set on x and y (PX4 negates it for both chips); the driver
//! negates z, so the field comes out right-handed, z on the side of the
//! accelerometer's z in an LSM303AGR.
//!
//! Identity: `WHO_AM_I` (0x4F) reads 0x40. Configuration: `CFG_REG_C`
//! (0x62) 0x10 (block data update), `CFG_REG_B` (0x61) 0x02 (offset
//! cancellation), then `CFG_REG_A` (0x60) 0x8C (temperature compensation,
//! 100 Hz, continuous), read back. No soft reset (it needs a wait an I2C
//! transaction cannot express).
//!
//! Data: `STATUS_REG` (0x67, `Zyxda` bit 3), then X, Y, Z little-endian
//! from 0x68 in a second read (the chip's address increment wraps inside
//! the data registers, so the two are not one burst). 1.5 mG per count,
//! ±50 G. The chip has no overflow flag: an axis at the 16-bit limit is
//! taken as saturated and dropped.

use core_types::{MagSample, SensorId, Timestamp, Vec3};
use oxi_hal::i2c::I2c;

use crate::DriverError;
use crate::mag::{Mag, MagCaps, le_i16};

/// 7-bit address.
pub const ADDRESS: u8 = 0x1E;
/// Who-am-I register.
pub const WHO_AM_I: u8 = 0x4F;
/// Expected who-am-I.
pub const WHO_AM_I_VALUE: u8 = 0x40;
/// Configuration A: temperature compensation bit 7, rate [3:2], mode [1:0].
pub const CFG_REG_A: u8 = 0x60;
/// Configuration B: offset cancellation bit 1.
pub const CFG_REG_B: u8 = 0x61;
/// Configuration C: block data update bit 4.
pub const CFG_REG_C: u8 = 0x62;
/// Status: `Zyxda` bit 3.
pub const STATUS_REG: u8 = 0x67;
/// First data register (X LSB).
pub const OUTX_L: u8 = 0x68;
/// Temperature compensation, 100 Hz, continuous mode.
pub const CFG_A_VALUE: u8 = 0x8C;
/// Offset cancellation.
pub const CFG_B_VALUE: u8 = 0x02;
/// Block data update.
pub const CFG_C_VALUE: u8 = 0x10;
/// Gauss per count (1.5 mG).
pub const GAUSS_PER_LSB: f32 = 0.0015;
const ZYXDA: u8 = 0x08;

/// A 16-bit limit code: the axis is saturated.
fn saturated(b: &[u8], i: usize) -> bool {
    let v = le_i16(b, i);
    v >= 32767.0 || v <= -32768.0
}

/// IIS2MDC (and LSM303AGR magnetometer) driver.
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
        self.read_regs(WHO_AM_I, &mut id)?;
        if id[0] != WHO_AM_I_VALUE {
            return Err(DriverError::WhoAmI {
                expected: WHO_AM_I_VALUE,
                got: id[0],
            });
        }
        self.write_reg(CFG_REG_C, CFG_C_VALUE)?;
        self.write_reg(CFG_REG_B, CFG_B_VALUE)?;
        self.write_reg(CFG_REG_A, CFG_A_VALUE)?;
        let mut c = [0u8];
        self.read_regs(CFG_REG_A, &mut c)?;
        if c[0] != CFG_A_VALUE {
            return Err(DriverError::ConfigNotKept {
                reg: CFG_REG_A,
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
        let mut st = [0u8];
        self.read_regs(STATUS_REG, &mut st)?;
        if st[0] & ZYXDA == 0 {
            return Err(DriverError::DataNotReady);
        }
        let mut b = [0u8; 6];
        self.read_regs(OUTX_L, &mut b)?;
        if saturated(&b, 0) || saturated(&b, 2) || saturated(&b, 4) {
            return Err(DriverError::DataNotReady);
        }
        let g = GAUSS_PER_LSB;
        Ok(MagSample {
            t,
            id: self.sensor,
            field_gauss: Vec3::new(le_i16(&b, 0) * g, le_i16(&b, 2) * g, -le_i16(&b, 4) * g),
        })
    }

    fn caps(&self) -> MagCaps {
        MagCaps {
            sample_rate_hz: 100.0,
            range_gauss: 49.15,
        }
    }
}

#[cfg(test)]
mod tests {
    use oxi_hal::i2c::ErrorKind;

    use super::*;
    use crate::trace::TraceI2c;

    const BOOT: &str = "> R 0x4F -> 0x40\n> W 0x62 0x10\n> W 0x61 0x02\n> W 0x60 0x8C\n\
                        > R 0x60 -> 0x8C\n";

    fn driver(trace: &str) -> Driver<TraceI2c<'_>> {
        Driver::new(TraceI2c::new(trace, ADDRESS), ADDRESS, SensorId(0))
    }

    #[test]
    fn boot_selects_100_hz_continuous_with_block_data_update() {
        let mut d = driver(BOOT);
        assert_eq!(d.init(), Ok(()));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_sample_is_scaled_at_1_5_milligauss_and_z_is_made_right_handed() {
        // x 200 = 0.3 G; y -100 = -0.15 G; z register 400 = -0.6 G.
        let t = format!("{BOOT}> R 0x67 -> 0x08\n> R 0x68 -> 0xC8 0x00 0x9C 0xFF 0x90 0x01\n");
        let mut d = driver(&t);
        d.init().unwrap();
        let s = d.read(Timestamp::from_micros(6)).unwrap();
        assert!((s.field_gauss - Vec3::new(0.3, -0.15, -0.6)).max_abs() < 1e-6);
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn stale_or_saturated_data_is_not_a_sample() {
        let t =
            format!("{BOOT}> R 0x67 -> 0x00\n> R 0x67 -> 0x08\n> R 0x68 -> 0 0 0x00 0x80 0 0\n");
        let mut d = driver(&t);
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn an_lis3mdl_at_the_same_address_is_refused() {
        // An LIS3MDL has nothing of its own at 0x4F.
        let mut d = driver("> R 0x4F -> 0x00\n");
        assert_eq!(
            d.init(),
            Err(DriverError::WhoAmI {
                expected: 0x40,
                got: 0x00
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
