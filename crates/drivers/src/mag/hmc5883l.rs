// SPDX-License-Identifier: GPL-3.0-or-later
//! Honeywell HMC5883L three-axis magnetometer over I2C.
//!
//! Not verified on hardware as of 2026-11-21; written from the datasheet.
//!
//! Written from the datasheet (HMC5883L, "Advanced Information"); no vendor
//! or third-party driver code was used (clean room). Many "HMC5883L"
//! modules carry a QMC5883L instead, which `mag::qmc5883l` drives; the two
//! answer at different addresses and identities, so the probe tells them
//! apart.
//!
//! Identity: the three identification registers read "H43" (0x48, 0x34,
//! 0x33). Configuration: 8-sample averaging, 75 Hz, normal measurement
//! (`CRA` 0x78); ±1.9 G (820 LSB/G, `CRB` 0x40); continuous mode. `CRA`
//! is read back. The datasheet says the first measurement after a gain
//! change still uses the old gain, so the first sample is dropped.
//!
//! Data: status first (`RDY` bit 0), then six bytes from 0x03, big-endian
//! and in X, Z, Y order. An axis that overflowed reads -4096; such a
//! sample is dropped.

use core_types::{MagSample, SensorId, Timestamp, Vec3};
use oxi_hal::i2c::I2c;

use crate::DriverError;
use crate::mag::{Mag, MagCaps};

/// 7-bit address (fixed).
pub const ADDRESS: u8 = 0x1E;
/// Configuration register A: averaging [6:5], rate [4:2], mode [1:0].
pub const CRA: u8 = 0x00;
/// Configuration register B: gain [7:5].
pub const CRB: u8 = 0x01;
/// Mode register: [1:0], 0 = continuous.
pub const MODE: u8 = 0x02;
/// Data output X MSB, first of six data bytes (X, Z, Y).
pub const DATA: u8 = 0x03;
/// Status: `LOCK` bit 1, `RDY` bit 0.
pub const STATUS: u8 = 0x09;
/// Identification register A; B and C follow.
pub const ID_A: u8 = 0x0A;
/// Identification bytes, "H43".
pub const ID_VALUE: [u8; 3] = [0x48, 0x34, 0x33];
/// 8 samples averaged (11), 75 Hz (110), normal measurement (00).
pub const CRA_RUN: u8 = 0x78;
/// Gain 010: ±1.9 G.
pub const CRB_1G9: u8 = 0x40;
/// Continuous measurement.
pub const MODE_CONTINUOUS: u8 = 0x00;
/// Counts per Gauss at ±1.9 G.
pub const LSB_PER_GAUSS: f32 = 820.0;
/// Value of an axis that overflowed.
pub const OVERFLOW: i16 = -4096;
const RDY: u8 = 0x01;

/// HMC5883L driver.
pub struct Driver<B> {
    bus: B,
    address: u8,
    sensor: SensorId,
    ready: bool,
    first: bool,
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
            first: true,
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
        self.first = true;
        let mut id = [0u8; 3];
        self.read_regs(ID_A, &mut id)?;
        let mut i = 0;
        while i < id.len() {
            if id[i] != ID_VALUE[i] {
                return Err(DriverError::WhoAmI {
                    expected: ID_VALUE[i],
                    got: id[i],
                });
            }
            i += 1;
        }
        self.write_reg(CRA, CRA_RUN)?;
        self.write_reg(CRB, CRB_1G9)?;
        self.write_reg(MODE, MODE_CONTINUOUS)?;
        let mut c = [0u8];
        self.read_regs(CRA, &mut c)?;
        if c[0] != CRA_RUN {
            return Err(DriverError::ConfigNotKept {
                reg: CRA,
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
        if st[0] & RDY == 0 {
            return Err(DriverError::DataNotReady);
        }
        let mut b = [0u8; 6];
        self.read_regs(DATA, &mut b)?;
        let w = |i: usize| i16::from_be_bytes([b[i], b[i + 1]]);
        let (x, z, y) = (w(0), w(2), w(4));
        if self.first {
            // Measured with the gain before ours.
            self.first = false;
            return Err(DriverError::DataNotReady);
        }
        if x == OVERFLOW || y == OVERFLOW || z == OVERFLOW {
            return Err(DriverError::DataNotReady);
        }
        let g = 1.0 / LSB_PER_GAUSS;
        Ok(MagSample {
            t,
            id: self.sensor,
            field_gauss: Vec3::new(f32::from(x) * g, f32::from(y) * g, f32::from(z) * g),
        })
    }

    fn caps(&self) -> MagCaps {
        MagCaps {
            sample_rate_hz: 75.0,
            range_gauss: 1.9,
        }
    }
}

#[cfg(test)]
mod tests {
    use oxi_hal::i2c::ErrorKind;

    use super::*;
    use crate::trace::TraceI2c;

    const BOOT: &str = "\
> R 0x0A -> 0x48 0x34 0x33   # 'H' '4' '3'
> W 0x00 0x78
> W 0x01 0x40
> W 0x02 0x00
> R 0x00 -> 0x78
";

    fn driver(trace: &str) -> Driver<TraceI2c<'_>> {
        Driver::new(TraceI2c::new(trace, ADDRESS), ADDRESS, SensorId(0))
    }

    #[test]
    fn boot_follows_the_datasheet() {
        let mut d = driver(BOOT);
        assert_eq!(d.init(), Ok(()));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn samples_come_in_x_z_y_order_and_the_first_is_dropped() {
        // x 820 (1 G) = 0x0334, z -410 (-0.5 G) = 0xFE66, y 205 (0.25 G) = 0x00CD.
        let sample = "> R 0x09 -> 0x01\n> R 0x03 -> 0x03 0x34 0xFE 0x66 0x00 0xCD\n";
        let t = format!("{BOOT}{sample}{sample}");
        let mut d = driver(&t);
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        let s = d.read(Timestamp::from_micros(1)).unwrap();
        assert!((s.field_gauss - Vec3::new(1.0, 0.25, -0.5)).max_abs() < 1e-6);
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn an_overflowed_axis_drops_the_sample() {
        let ok = "> R 0x09 -> 0x01\n> R 0x03 -> 0 0 0 0 0 0\n";
        let over = "> R 0x09 -> 0x01\n> R 0x03 -> 0 0 0xF0 0x00 0 0\n";
        let t = format!("{BOOT}{ok}{over}");
        let mut d = driver(&t);
        d.init().unwrap();
        let _ = d.read(Timestamp::ZERO);
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_wrong_identity_byte_is_refused() {
        // A chip at 0x1E that is not an HMC5883L (e.g. an LIS3MDL).
        let mut d = driver("> R 0x0A -> 0x48 0x34 0x00\n");
        assert_eq!(
            d.init(),
            Err(DriverError::WhoAmI {
                expected: 0x33,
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
