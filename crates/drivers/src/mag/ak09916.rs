// SPDX-License-Identifier: BSD-3-Clause
//! AKM AK09916 three-axis magnetometer on a plain I2C bus.
//!
//! Not verified on hardware as of 2026-11-21; written from the datasheet.
//!
//! Written from the magnetometer section of the ICM-20948 datasheet
//! (DS-000189 rev 1.3, section 13), which documents the AK09916 inside
//! that chip; AKM's own AK09916 datasheet was not fetched. No vendor or
//! third-party driver code was used (clean room).
//!
//! This driver talks to the chip directly at I2C address 0x0C: a
//! standalone AK09916, or the one inside an ICM-20948 whose interface
//! bypass is on. Reaching it through the ICM-20948's own I2C master over
//! SPI is not done.
//!
//! The AK09918 (the Cube Orange+'s internal compass) has the same
//! register map, modes and scale and reads 0x0C in `WIA2`; this driver
//! takes it as well (its id from AKM's AK09918C datasheet; PX4's Cube
//! Orange+ start script starts its `ak09916` driver for that chip).
//!
//! Identity: `WIA2` (0x01) reads 0x09 (0x0C: AK09918); `WIA1` (company id) is not in the
//! fetched document and is not checked. Configuration: continuous
//! measurement mode 4 (`CNTL2` = 0x08), read back. The mode's rate,
//! 100 Hz, is from AKM's mode numbering, not from the fetched document.
//! No soft reset (`CNTL3`; it needs a wait an I2C transaction cannot
//! express).
//!
//! Data: one 9-byte burst from `ST1` (0x10) through `ST2` (0x18): ST1
//! (`DRDY` bit 0), X, Y, Z little-endian, a dummy byte, ST2 (`HOFL` bit
//! 3, sensor overflow). The datasheet requires ST2 to be read after the
//! data, which the burst does. 0.15 µT per count (0.0015 G), ±4912 µT.

use core_types::{MagSample, SensorId, Timestamp, Vec3};
use oxi_hal::i2c::I2c;

use crate::DriverError;
use crate::mag::{Mag, MagCaps, le_i16};

/// 7-bit address.
pub const ADDRESS: u8 = 0x0C;
/// `WIA2`: device id.
pub const WIA2: u8 = 0x01;
/// Expected `WIA2`.
pub const WIA2_VALUE: u8 = 0x09;
/// `WIA2` of the AK09918, which this driver also reads.
pub const WIA2_AK09918: u8 = 0x0C;
/// `ST1`: `DOR` bit 1, `DRDY` bit 0; the data and `ST2` follow.
pub const ST1: u8 = 0x10;
/// `CNTL2`: `MODE` [4:0].
pub const CNTL2: u8 = 0x31;
/// Continuous measurement mode 4.
pub const MODE_CONTINUOUS_4: u8 = 0x08;
/// Gauss per count (0.15 µT).
pub const GAUSS_PER_LSB: f32 = 0.0015;
const DRDY: u8 = 0x01;
const HOFL: u8 = 0x08;

/// AK09916 driver.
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
        self.read_regs(WIA2, &mut id)?;
        if id[0] != WIA2_VALUE && id[0] != WIA2_AK09918 {
            return Err(DriverError::WhoAmI {
                expected: WIA2_VALUE,
                got: id[0],
            });
        }
        self.write_reg(CNTL2, MODE_CONTINUOUS_4)?;
        let mut c = [0u8];
        self.read_regs(CNTL2, &mut c)?;
        if c[0] != MODE_CONTINUOUS_4 {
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
        let mut b = [0u8; 9];
        self.read_regs(ST1, &mut b)?;
        if b[0] & DRDY == 0 || b[8] & HOFL != 0 {
            return Err(DriverError::DataNotReady);
        }
        let g = GAUSS_PER_LSB;
        Ok(MagSample {
            t,
            id: self.sensor,
            field_gauss: Vec3::new(le_i16(&b, 1) * g, le_i16(&b, 3) * g, le_i16(&b, 5) * g),
        })
    }

    fn caps(&self) -> MagCaps {
        MagCaps {
            sample_rate_hz: 100.0,
            range_gauss: 49.12,
        }
    }
}

#[cfg(test)]
mod tests {
    use oxi_hal::i2c::ErrorKind;

    use super::*;
    use crate::trace::TraceI2c;

    const BOOT: &str = "> R 0x01 -> 0x09\n> W 0x31 0x08\n> R 0x31 -> 0x08\n";

    fn driver(trace: &str) -> Driver<TraceI2c<'_>> {
        Driver::new(TraceI2c::new(trace, ADDRESS), ADDRESS, SensorId(2))
    }

    #[test]
    fn boot_selects_continuous_mode_4() {
        let mut d = driver(BOOT);
        assert_eq!(d.init(), Ok(()));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_sample_is_scaled_at_0_15_microtesla_per_count() {
        // x 200 counts = 30 uT = 0.3 G; y -100 = -0.15 G; z 0.
        let t = format!("{BOOT}> R 0x10 -> 0x01 0xC8 0x00 0x9C 0xFF 0x00 0x00 0x00 0x00\n");
        let mut d = driver(&t);
        d.init().unwrap();
        let s = d.read(Timestamp::from_micros(4)).unwrap();
        assert!((s.field_gauss - Vec3::new(0.3, -0.15, 0.0)).max_abs() < 1e-6);
        assert_eq!(s.id, SensorId(2));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn an_overflow_or_stale_data_is_not_a_sample() {
        let t = format!(
            "{BOOT}> R 0x10 -> 0x01 0 0 0 0 0 0 0 0x08\n> R 0x10 -> 0x00 0 0 0 0 0 0 0 0\n"
        );
        let mut d = driver(&t);
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn an_ak09918_is_taken_too() {
        let mut d = driver(
            "> R 0x01 -> 0x0C
> W 0x31 0x08
> R 0x31 -> 0x08
",
        );
        assert_eq!(d.init(), Ok(()));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_wrong_device_id_is_refused() {
        let mut d = driver("> R 0x01 -> 0x10\n");
        assert_eq!(
            d.init(),
            Err(DriverError::WhoAmI {
                expected: 0x09,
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
