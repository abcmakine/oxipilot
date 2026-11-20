// SPDX-License-Identifier: GPL-3.0-or-later
//! PNI RM3100 three-axis magneto-inductive magnetometer over I2C.
//!
//! Not verified on hardware as of 2026-11-21; written from the datasheet.
//!
//! Written from the RM3100 & RM2100 Sensor Suite User Manual (doc 1017252
//! R07); no vendor or third-party driver code was used (clean room). The
//! manual's read flag (register | 0x80) is the SPI form; over I2C the
//! register is sent as is (the manual's I2C sequence; checked against
//! ArduPilot, see the reading log).
//!
//! Identity: `REVID` (0x36) reads 0x22. Configuration: cycle count 200 on
//! every axis (the reset default, written anyway and read back: 75 counts
//! per µT), `TMRC` 0x95 (~75 Hz), then continuous measurement of X, Y and
//! Z (`CMM` 0x71). `CMM` is written last and never read: the manual says
//! reading it, or writing `TMRC`, ends continuous mode.
//!
//! Data: `STATUS` (0x34, `DRDY` bit 7), then nine bytes from `MX` (0x24):
//! X, Y, Z, each 24-bit two's complement, big-endian. 7500 counts per
//! Gauss at cycle count 200; linear range ±800 µT (8 G).
//!
//! Addresses 0x20..0x23 (`01000` + SA1, SA0).

use core_types::{MagSample, SensorId, Timestamp, Vec3};
use oxi_hal::i2c::I2c;

use crate::DriverError;
use crate::baro::sign_extend;
use crate::mag::{Mag, MagCaps};

/// 7-bit addresses (SA1, SA0 = 00, 01, 10, 11).
pub const ADDRESSES: [u8; 4] = [0x20, 0x21, 0x22, 0x23];
/// `CMM`: continuous measurement mode.
pub const CMM: u8 = 0x01;
/// `CCX` MSB; `CCX` LSB, `CCY`, `CCZ` follow (six bytes).
pub const CCX: u8 = 0x04;
/// `TMRC`: continuous mode rate.
pub const TMRC: u8 = 0x0B;
/// `MX` MSB, first of nine result bytes.
pub const MX: u8 = 0x24;
/// `STATUS`: `DRDY` bit 7.
pub const STATUS: u8 = 0x34;
/// `REVID`.
pub const REVID: u8 = 0x36;
/// Expected `REVID`.
pub const REVID_VALUE: u8 = 0x22;
/// Cycle count 200 on X, Y, Z (MSB first).
pub const CYCLE_COUNTS: [u8; 6] = [0x00, 0xC8, 0x00, 0xC8, 0x00, 0xC8];
/// ~75 Hz.
pub const TMRC_75HZ: u8 = 0x95;
/// `CMX` | `CMY` | `CMZ` | `START`.
pub const CMM_XYZ: u8 = 0x71;
/// Counts per Gauss at cycle count 200 (75 per µT).
pub const LSB_PER_GAUSS: f32 = 7500.0;
const DRDY: u8 = 0x80;

/// RM3100 driver.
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

    fn write_regs(&mut self, bytes: &[u8]) -> Result<(), DriverError> {
        self.bus
            .write(self.address, bytes)
            .map_err(DriverError::i2c)
    }
}

impl<B: I2c> Mag for Driver<B> {
    fn init(&mut self) -> Result<(), DriverError> {
        self.ready = false;
        let mut id = [0u8];
        self.read_regs(REVID, &mut id)?;
        if id[0] != REVID_VALUE {
            return Err(DriverError::WhoAmI {
                expected: REVID_VALUE,
                got: id[0],
            });
        }
        let [a, b, c, d, e, f] = CYCLE_COUNTS;
        self.write_regs(&[CCX, a, b, c, d, e, f])?;
        let mut back = [0u8; 6];
        self.read_regs(CCX, &mut back)?;
        let mut i = 0;
        while i < back.len() {
            if back[i] != CYCLE_COUNTS[i] {
                #[allow(clippy::cast_possible_truncation, reason = "i < 6")]
                return Err(DriverError::ConfigNotKept {
                    reg: CCX + i as u8,
                    got: back[i],
                });
            }
            i += 1;
        }
        self.write_regs(&[TMRC, TMRC_75HZ])?;
        self.write_regs(&[CMM, CMM_XYZ])?;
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
        let mut b = [0u8; 9];
        self.read_regs(MX, &mut b)?;
        let axis = |i: usize| {
            let raw = (u32::from(b[i]) << 16) | (u32::from(b[i + 1]) << 8) | u32::from(b[i + 2]);
            #[allow(clippy::cast_precision_loss, reason = "24-bit values")]
            let v = sign_extend(raw, 24) as f32;
            v / LSB_PER_GAUSS
        };
        Ok(MagSample {
            t,
            id: self.sensor,
            field_gauss: Vec3::new(axis(0), axis(3), axis(6)),
        })
    }

    fn caps(&self) -> MagCaps {
        MagCaps {
            sample_rate_hz: 75.0,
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
> R 0x36 -> 0x22                              # REVID
> W 0x04 0x00 0xC8 0x00 0xC8 0x00 0xC8        # cycle counts 200
> R 0x04 -> 0x00 0xC8 0x00 0xC8 0x00 0xC8
> W 0x0B 0x95                                 # TMRC ~75 Hz
> W 0x01 0x71                                 # CMM: X, Y, Z, start
";

    fn driver(trace: &str) -> Driver<TraceI2c<'_>> {
        Driver::new(TraceI2c::new(trace, 0x20), 0x20, SensorId(0))
    }

    #[test]
    fn boot_starts_continuous_mode_last() {
        let mut d = driver(BOOT);
        assert_eq!(d.init(), Ok(()));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_sample_is_24_bit_signed_at_75_counts_per_microtesla() {
        // x 3750 (50 uT = 0.5 G) = 0x000EA6, y -7500 (-1 G) = 0xFFE2B4, z 0.
        let t =
            format!("{BOOT}> R 0x34 -> 0x80\n> R 0x24 -> 0x00 0x0E 0xA6 0xFF 0xE2 0xB4 0 0 0\n");
        let mut d = driver(&t);
        d.init().unwrap();
        let s = d.read(Timestamp::from_micros(8)).unwrap();
        assert!((s.field_gauss - Vec3::new(0.5, -1.0, 0.0)).max_abs() < 1e-6);
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn no_sample_without_drdy() {
        let t = format!("{BOOT}> R 0x34 -> 0x7F\n");
        let mut d = driver(&t);
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_cycle_count_not_kept_fails_the_boot() {
        let t = "> R 0x36 -> 0x22\n> W 0x04 0x00 0xC8 0x00 0xC8 0x00 0xC8\n> R 0x04 -> 0x00 0xC8 0x00 0x64 0x00 0xC8\n";
        let mut d = driver(t);
        assert_eq!(
            d.init(),
            Err(DriverError::ConfigNotKept {
                reg: 0x07,
                got: 0x64
            })
        );
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_wrong_revision_id_is_refused() {
        let mut d = driver("> R 0x36 -> 0x1B\n");
        assert_eq!(
            d.init(),
            Err(DriverError::WhoAmI {
                expected: 0x22,
                got: 0x1B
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
