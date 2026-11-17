// SPDX-License-Identifier: GPL-3.0-or-later
//! QST QMC5883L three-axis magnetometer over I2C.
//!
//! Written from the public datasheet (QMC5883L, rev 1.0); no vendor or
//! third-party driver code was used (clean room). The most common compass
//! of small GNSS modules (the HMC5883L's successor at another address).
//!
//! Configuration: continuous mode, 200 Hz output, ±8 G range (3000 LSB/G),
//! 512x oversampling; SET/RESET period register 0x01 as the datasheet
//! recommends. No soft reset (it needs a wait an I2C transaction cannot
//! express). Data: X, Y, Z little-endian from 0x00, status at 0x06 (DRDY
//! bit 0, overflow bit 1). The status is read first, so a burst read
//! cannot clear the ready flag of a sample it did not take.

use core_types::{MagSample, SensorId, Timestamp, Vec3};
use oxi_hal::i2c::I2c;

use crate::DriverError;
use crate::mag::{Mag, MagCaps, le_i16};

/// 7-bit address (fixed).
pub const ADDRESS: u8 = 0x0D;
/// First data register (X LSB).
pub const DATA: u8 = 0x00;
/// Status: DRDY bit 0, OVL bit 1, DOR bit 2.
pub const STATUS: u8 = 0x06;
/// Control 1: OSR [7:6], RNG [5:4], ODR [3:2], MODE [1:0].
pub const CONTROL1: u8 = 0x09;
/// SET/RESET period.
pub const SET_RESET: u8 = 0x0B;
/// Chip id register.
pub const CHIP_ID: u8 = 0x0D;
/// Expected chip id.
pub const CHIP_ID_VALUE: u8 = 0xFF;
/// OSR 512 (00) | RNG 8 G (01) | ODR 200 Hz (11) | continuous (01).
pub const CONTROL1_RUN: u8 = 0x1D;
/// Recommended SET/RESET period.
pub const SET_RESET_VALUE: u8 = 0x01;
/// Counts per Gauss at ±8 G.
pub const LSB_PER_GAUSS: f32 = 3000.0;
const DRDY: u8 = 0x01;
const OVL: u8 = 0x02;

/// QMC5883L driver.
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
        self.write_reg(SET_RESET, SET_RESET_VALUE)?;
        self.write_reg(CONTROL1, CONTROL1_RUN)?;
        // Read back: a chip that answers the id but takes no
        // configuration is not one.
        let mut c = [0u8];
        self.read_regs(CONTROL1, &mut c)?;
        if c[0] != CONTROL1_RUN {
            return Err(DriverError::WhoAmI {
                expected: CONTROL1_RUN,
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
        self.read_regs(STATUS, &mut st)?;
        if st[0] & DRDY == 0 {
            return Err(DriverError::DataNotReady);
        }
        let mut b = [0u8; 6];
        self.read_regs(DATA, &mut b)?;
        if st[0] & OVL != 0 {
            // Saturated (a magnet or a motor wire next to it): no sample.
            return Err(DriverError::DataNotReady);
        }
        let g = 1.0 / LSB_PER_GAUSS;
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
    use super::*;
    use crate::trace::TraceI2c;

    const BOOT: &str = "> R 0x0D -> 0xFF\n> W 0x0B 0x01\n> W 0x09 0x1D\n> R 0x09 -> 0x1D\n";

    #[test]
    fn boot_follows_the_datasheet_sequence() {
        let mut d = Driver::new(TraceI2c::new(BOOT, ADDRESS), ADDRESS, SensorId(0));
        assert_eq!(d.init(), Ok(()));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_sample_is_scaled_to_gauss_in_the_chip_axes() {
        // x 1500 (0.5 G), y -750 (-0.25 G), z 3000 (1 G).
        let trace = format!(
            "{BOOT}> R 0x06 -> 0x01\n> R 0x00 -> 0xDC 0x05 0x12 0xFD 0xB8 0x0B\n> R 0x06 -> 0x00\n"
        );
        let mut d = Driver::new(TraceI2c::new(&trace, ADDRESS), ADDRESS, SensorId(3));
        d.init().unwrap();
        let s = d.read(Timestamp::from_micros(9)).unwrap();
        assert!((s.field_gauss - Vec3::new(0.5, -0.25, 1.0)).max_abs() < 1e-6);
        assert_eq!((s.id, s.t), (SensorId(3), Timestamp::from_micros(9)));
        assert_eq!(
            d.read(Timestamp::from_micros(10)),
            Err(DriverError::DataNotReady)
        );
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_saturated_reading_is_not_a_sample() {
        let trace = format!("{BOOT}> R 0x06 -> 0x03\n> R 0x00 -> 0xFF 0x7F 0xFF 0x7F 0xFF 0x7F\n");
        let mut d = Driver::new(TraceI2c::new(&trace, ADDRESS), ADDRESS, SensorId(0));
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
    }

    #[test]
    fn a_wrong_chip_id_is_refused_and_nothing_is_written() {
        let mut d = Driver::new(
            TraceI2c::new("> R 0x0D -> 0x10\n", ADDRESS),
            ADDRESS,
            SensorId(0),
        );
        assert_eq!(
            d.init(),
            Err(DriverError::WhoAmI {
                expected: 0xFF,
                got: 0x10
            })
        );
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::NotInitialized));
        assert_eq!(d.release().finish(), Ok(()));
    }
}
