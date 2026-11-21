// SPDX-License-Identifier: GPL-3.0-or-later
//! ST LIS3MDL three-axis magnetometer over I2C.
//!
//! Not verified on hardware as of 2026-11-21; written from the datasheet.
//!
//! Written from the datasheet (DocID024204 rev 4); no vendor or third-party
//! driver code was used (clean room).
//!
//! Configuration: X/Y and Z in ultra-high-performance mode, 80 Hz, ±8 G
//! (3421 LSB/G), block data update (the output registers hold a sample
//! until both of its bytes are read), continuous conversion. No soft reset
//! (it needs a wait an I2C transaction cannot express). Every
//! configuration register is written, then `CTRL_REG1` is read back.
//!
//! Data: `STATUS_REG` first (`ZYXDA` bit 3), then X, Y, Z little-endian
//! from `OUT_X_L`, read in one burst with the sub-address MSB set
//! (auto-increment). The chip has no saturation flag; a reading at the
//! 16-bit limit on any axis is dropped instead.
//!
//! Address 0x1E with SA1 high, 0x1C with SA1 low.

use core_types::{MagSample, SensorId, Timestamp, Vec3};
use oxi_hal::i2c::I2c;

use crate::DriverError;
use crate::mag::{Mag, MagCaps, le_i16};

/// 7-bit addresses: SA1 high, SA1 low.
pub const ADDRESSES: [u8; 2] = [0x1E, 0x1C];
/// `WHO_AM_I`.
pub const WHO_AM_I: u8 = 0x0F;
/// Expected `WHO_AM_I`.
pub const WHO_AM_I_VALUE: u8 = 0x3D;
/// `CTRL_REG1`: `TEMP_EN` 7, `OM` [6:5], `DO` [4:2], `FAST_ODR` 1, `ST` 0.
pub const CTRL_REG1: u8 = 0x20;
/// `CTRL_REG2`: `FS` [6:5], `REBOOT` 3, `SOFT_RST` 2.
pub const CTRL_REG2: u8 = 0x21;
/// `CTRL_REG3`: `LP` 5, `SIM` 2, `MD` [1:0].
pub const CTRL_REG3: u8 = 0x22;
/// `CTRL_REG4`: `OMZ` [3:2], `BLE` 1.
pub const CTRL_REG4: u8 = 0x23;
/// `CTRL_REG5`: `FAST_READ` 7, `BDU` 6.
pub const CTRL_REG5: u8 = 0x24;
/// `STATUS_REG`: `ZYXOR` 7, `ZYXDA` 3.
pub const STATUS_REG: u8 = 0x27;
/// `OUT_X_L`, first of six data bytes.
pub const OUT_X_L: u8 = 0x28;
/// Sub-address MSB: increment the register address in a burst.
pub const AUTO_INCREMENT: u8 = 0x80;

/// `OM` = ultra-high performance, `DO` = 80 Hz.
pub const CTRL1_UHP_80HZ: u8 = 0x7C;
/// `FS` = ±8 G.
pub const CTRL2_8G: u8 = 0x20;
/// `MD` = continuous conversion.
pub const CTRL3_CONTINUOUS: u8 = 0x00;
/// `OMZ` = ultra-high performance.
pub const CTRL4_UHP: u8 = 0x0C;
/// `BDU` on.
pub const CTRL5_BDU: u8 = 0x40;
/// Counts per Gauss at ±8 G.
pub const LSB_PER_GAUSS: f32 = 3421.0;
const ZYXDA: u8 = 0x08;

/// LIS3MDL driver.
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
        self.write_reg(CTRL_REG1, CTRL1_UHP_80HZ)?;
        self.write_reg(CTRL_REG2, CTRL2_8G)?;
        self.write_reg(CTRL_REG4, CTRL4_UHP)?;
        self.write_reg(CTRL_REG5, CTRL5_BDU)?;
        self.write_reg(CTRL_REG3, CTRL3_CONTINUOUS)?;
        let mut c = [0u8];
        self.read_regs(CTRL_REG1, &mut c)?;
        if c[0] != CTRL1_UHP_80HZ {
            return Err(DriverError::ConfigNotKept {
                reg: CTRL_REG1,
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
        self.read_regs(OUT_X_L | AUTO_INCREMENT, &mut b)?;
        let (x, y, z) = (le_i16(&b, 0), le_i16(&b, 2), le_i16(&b, 4));
        let limit = |v: f32| v >= f32::from(i16::MAX) || v <= f32::from(i16::MIN);
        if limit(x) || limit(y) || limit(z) {
            return Err(DriverError::DataNotReady);
        }
        let g = 1.0 / LSB_PER_GAUSS;
        Ok(MagSample {
            t,
            id: self.sensor,
            field_gauss: Vec3::new(x * g, y * g, z * g),
        })
    }

    fn caps(&self) -> MagCaps {
        MagCaps {
            sample_rate_hz: 80.0,
            range_gauss: 8.0,
        }
    }
}

#[cfg(test)]
mod tests {
    use oxi_hal::i2c::ErrorKind;

    use super::*;
    use crate::trace::TraceI2c;

    const BOOT: &str = "\
> R 0x0F -> 0x3D         # WHO_AM_I
> W 0x20 0x7C            # CTRL_REG1: UHP, 80 Hz
> W 0x21 0x20            # CTRL_REG2: +-8 G
> W 0x23 0x0C            # CTRL_REG4: Z in UHP
> W 0x24 0x40            # CTRL_REG5: BDU
> W 0x22 0x00            # CTRL_REG3: continuous
> R 0x20 -> 0x7C
";

    fn driver(trace: &str) -> Driver<TraceI2c<'_>> {
        Driver::new(TraceI2c::new(trace, 0x1E), 0x1E, SensorId(1))
    }

    #[test]
    fn boot_writes_every_configuration_register() {
        let mut d = driver(BOOT);
        assert_eq!(d.init(), Ok(()));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_sample_is_scaled_to_gauss_with_the_datasheet_sensitivity() {
        // x 3421 (1 G) = 0x0D5D, y -1710 (about -0.5 G) = 0xF952, z 0.
        let t = format!("{BOOT}> R 0x27 -> 0x08\n> R 0xA8 -> 0x5D 0x0D 0x52 0xF9 0 0\n");
        let mut d = driver(&t);
        d.init().unwrap();
        let s = d.read(Timestamp::from_micros(2)).unwrap();
        let want = Vec3::new(1.0, -1710.0 / 3421.0, 0.0);
        assert!((s.field_gauss - want).max_abs() < 1e-6);
        assert_eq!(s.id, SensorId(1));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_reading_at_the_limit_is_dropped() {
        let t = format!("{BOOT}> R 0x27 -> 0x08\n> R 0xA8 -> 0xFF 0x7F 0 0 0 0\n");
        let mut d = driver(&t);
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
    }

    #[test]
    fn no_sample_before_all_three_axes_are_new() {
        let t = format!("{BOOT}> R 0x27 -> 0x07\n");
        let mut d = driver(&t);
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_wrong_chip_id_is_refused_and_nothing_is_written() {
        let mut d = driver("> R 0x0F -> 0x33\n");
        assert_eq!(
            d.init(),
            Err(DriverError::WhoAmI {
                expected: 0x3D,
                got: 0x33
            })
        );
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_missing_chip_is_a_bus_error() {
        let mut d = driver("> N\n");
        assert_eq!(d.init(), Err(DriverError::I2c(ErrorKind::Other)));
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::NotInitialized));
    }
}
