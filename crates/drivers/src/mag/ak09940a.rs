// SPDX-License-Identifier: BSD-3-Clause
//! AKM AK09940A three-axis 18-bit magnetometer on a plain I2C bus.
//!
//! Not verified on hardware; written from the register facts in PX4's
//! AK09940A driver (BSD-3-Clause, read for facts only) and AKM's AK09940A
//! datasheet as the author knows it (not fetched in this session). No
//! code was copied (clean room).
//!
//! Its register map is not the AK09916's (18-bit data in three bytes per
//! axis, a temperature byte, the mode in `CNTL3`), so it is its own
//! module.
//!
//! Identity: `WIA1` (0x00) reads 0x48 (AKM), `WIA2` (0x01) 0xA3.
//! Configuration: power-down, then continuous measurement mode 3 (50 Hz,
//! low-power drive: `CNTL3` = 0x06), read back. The chip wants 100 µs in
//! power-down between two modes; the driver spends it on the two-byte
//! identity read (112 µs at 400 kHz), no clock is read. No soft reset
//! (`CNTL4`; it needs a wait an I2C transaction cannot express).
//!
//! Data: one 12-byte burst from `ST1` (0x10) through `ST2` (0x1B): ST1
//! (`DRDY` bit 0), X, Y, Z as 18-bit two's complement in three bytes each,
//! low byte first, the temperature byte, ST2 (`INV` bit 1: the data is
//! invalid). Reading ST2 ends the data read. 10 nT (0.1 mG) per count;
//! a saturated axis reads its largest code (positive or negative) and is
//! taken as an overflow.

use core_types::{MagSample, SensorId, Timestamp, Vec3};
use oxi_hal::i2c::I2c;

use crate::DriverError;
use crate::mag::{Mag, MagCaps};

/// 7-bit address (the CAD pins low; 0x0D..0x0F with them strapped).
pub const ADDRESS: u8 = 0x0C;
/// `WIA1`: AKM's company code; `WIA2` follows.
pub const WIA1: u8 = 0x00;
/// Expected `WIA1`.
pub const WIA1_VALUE: u8 = 0x48;
/// Expected `WIA2`.
pub const WIA2_VALUE: u8 = 0xA3;
/// `ST1`: `DRDY` bit 0; the data, the temperature and `ST2` follow.
pub const ST1: u8 = 0x10;
/// `CNTL3`: drive `MT` [6:5], `MODE` [4:0].
pub const CNTL3: u8 = 0x32;
/// Power-down.
pub const MODE_POWER_DOWN: u8 = 0x00;
/// Continuous measurement mode 3 (50 Hz), low-power drive.
pub const MODE_CONTINUOUS_3: u8 = 0x06;
/// Gauss per count (10 nT).
pub const GAUSS_PER_LSB: f32 = 1.0e-4;
const DRDY: u8 = 0x01;
const INV: u8 = 0x02;
/// Largest positive and negative 18-bit codes: a saturated axis.
const CODE_MAX: i32 = (1 << 17) - 1;
const CODE_MIN: i32 = -(1 << 17);

/// The 18-bit two's-complement value at `b[i]` (low, middle, high byte).
fn le_i18(b: &[u8], i: usize) -> i32 {
    match (b.get(i), b.get(i + 1), b.get(i + 2)) {
        (Some(&l), Some(&m), Some(&h)) => {
            let raw = (i32::from(h & 0x03) << 16) | (i32::from(m) << 8) | i32::from(l);
            // Shift the sign bit (17) to the top and back.
            (raw << 14) >> 14
        }
        _ => 0,
    }
}

/// AK09940A driver.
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

    fn identify(&mut self) -> Result<(), DriverError> {
        let mut id = [0u8; 2];
        self.read_regs(WIA1, &mut id)?;
        if id[0] != WIA1_VALUE {
            return Err(DriverError::WhoAmI {
                expected: WIA1_VALUE,
                got: id[0],
            });
        }
        if id[1] != WIA2_VALUE {
            return Err(DriverError::WhoAmI {
                expected: WIA2_VALUE,
                got: id[1],
            });
        }
        Ok(())
    }
}

impl<B: I2c> Mag for Driver<B> {
    fn init(&mut self) -> Result<(), DriverError> {
        self.ready = false;
        self.identify()?;
        self.write_reg(CNTL3, MODE_POWER_DOWN)?;
        self.identify()?;
        self.write_reg(CNTL3, MODE_CONTINUOUS_3)?;
        let mut c = [0u8];
        self.read_regs(CNTL3, &mut c)?;
        if c[0] != MODE_CONTINUOUS_3 {
            return Err(DriverError::ConfigNotKept {
                reg: CNTL3,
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
        let mut b = [0u8; 12];
        self.read_regs(ST1, &mut b)?;
        if b[0] & DRDY == 0 || b[11] & INV != 0 {
            return Err(DriverError::DataNotReady);
        }
        let raw = [le_i18(&b, 1), le_i18(&b, 4), le_i18(&b, 7)];
        if raw.iter().any(|&r| r == CODE_MAX || r == CODE_MIN) {
            return Err(DriverError::DataNotReady);
        }
        // An 18-bit count is exact in an f32.
        #[allow(clippy::cast_precision_loss)]
        let [x, y, z] = raw.map(|r| r as f32 * GAUSS_PER_LSB);
        Ok(MagSample {
            t,
            id: self.sensor,
            field_gauss: Vec3::new(x, y, z),
        })
    }

    fn caps(&self) -> MagCaps {
        MagCaps {
            sample_rate_hz: 50.0,
            // The largest 18-bit code at 10 nT per count.
            range_gauss: 13.1,
        }
    }
}

#[cfg(test)]
mod tests {
    use oxi_hal::i2c::ErrorKind;

    use super::*;
    use crate::trace::TraceI2c;

    const BOOT: &str = "> R 0x00 -> 0x48 0xA3\n> W 0x32 0x00\n> R 0x00 -> 0x48 0xA3\n\
                        > W 0x32 0x06\n> R 0x32 -> 0x06\n";

    fn driver(trace: &str) -> Driver<TraceI2c<'_>> {
        Driver::new(TraceI2c::new(trace, ADDRESS), ADDRESS, SensorId(1))
    }

    #[test]
    fn boot_selects_continuous_mode_3_from_power_down() {
        let mut d = driver(BOOT);
        assert_eq!(d.init(), Ok(()));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn an_18_bit_sample_is_scaled_at_10_nanotesla_per_count() {
        // x 5000 counts = 0.5 G; y -2500 = -0.25 G (0x3F63C); z 0.
        let t = format!("{BOOT}> R 0x10 -> 0x01 0x88 0x13 0x00 0x3C 0xF6 0x03 0 0 0 0x20 0x00\n");
        let mut d = driver(&t);
        d.init().unwrap();
        let s = d.read(Timestamp::from_micros(1)).unwrap();
        assert!((s.field_gauss - Vec3::new(0.5, -0.25, 0.0)).max_abs() < 1e-6);
        assert_eq!(s.id, SensorId(1));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn stale_invalid_or_saturated_data_is_not_a_sample() {
        let t = format!(
            "{BOOT}> R 0x10 -> 0x00 0 0 0 0 0 0 0 0 0 0 0\n\
             > R 0x10 -> 0x01 0 0 0 0 0 0 0 0 0 0 0x02\n\
             > R 0x10 -> 0x01 0xFF 0xFF 0x01 0 0 0 0 0 0 0 0\n\
             > R 0x10 -> 0x01 0 0 0 0x00 0x00 0x02 0 0 0 0 0\n"
        );
        let mut d = driver(&t);
        d.init().unwrap();
        for _ in 0..4 {
            assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        }
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn another_akm_chip_is_refused_by_its_device_id() {
        // An AK09916 at the same address: company 0x48, device 0x09.
        let mut d = driver("> R 0x00 -> 0x48 0x09\n");
        assert_eq!(
            d.init(),
            Err(DriverError::WhoAmI {
                expected: 0xA3,
                got: 0x09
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
