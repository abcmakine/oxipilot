// SPDX-License-Identifier: BSD-3-Clause
//! AKM AK8963 three-axis magnetometer on a plain I2C bus.
//!
//! Not verified on hardware; written from the register facts in PX4's
//! AK8963 driver (BSD-3-Clause, read for facts only) and AKM's AK8963
//! datasheet as the author knows it (not fetched in this session). No
//! code was copied (clean room).
//!
//! The AK8963 is the compass of the MPU-9250; this driver talks to it
//! directly at 0x0C (a standalone chip, or the one in an MPU-9250 whose
//! interface bypass is on). Its register map is not the AK09916's (status
//! at 0x02, control at 0x0A, a fuse ROM with per-axis sensitivity), so it
//! is its own module.
//!
//! Identity: `WIA` (0x00) reads 0x48. That is AKM's company code, which
//! the AK09916 and AK09940A also give at 0x00: the probe tries those two
//! first (their device id at 0x01 tells them apart), and this driver also
//! insists that `CNTL1` keeps the mode written to it, which a later AKM
//! chip (control at 0x30 and up) does not.
//!
//! Start: power-down, fuse ROM access, the three sensitivity bytes
//! `ASAX..ASAZ` (0x10..0x12), power-down, then continuous mode 2 (100 Hz)
//! with 16-bit output (`CNTL1` = 0x16), read back. The chip wants 100 µs
//! in power-down between two modes; the driver spends it on a two-byte
//! read of `WIA` (45 bit times: 112 µs at 400 kHz), no clock is read. No
//! soft reset (`CNTL2`; it needs a wait an I2C transaction cannot
//! express).
//!
//! Data: one 8-byte burst from `ST1` (0x02) through `ST2` (0x09): ST1
//! (`DRDY` bit 0), X, Y, Z little-endian, ST2 (`HOFL` bit 3 overflow,
//! `BITM` bit 4 set in 16-bit output). Reading ST2 ends the data read.
//! 0.15 µT (1.5 mG) per count, times the axis's sensitivity factor
//! `(ASA - 128) / 256 + 1`; ±4912 µT.

use core_types::{MagSample, SensorId, Timestamp, Vec3};
use oxi_hal::i2c::I2c;

use crate::DriverError;
use crate::mag::{Mag, MagCaps, le_i16};

/// 7-bit address (the CAD pins low; 0x0D..0x0F with them strapped).
pub const ADDRESS: u8 = 0x0C;
/// `WIA`: AKM's company code.
pub const WIA: u8 = 0x00;
/// Expected `WIA`.
pub const WIA_VALUE: u8 = 0x48;
/// `ST1`: `DRDY` bit 0; the data and `ST2` follow.
pub const ST1: u8 = 0x02;
/// `CNTL1`: `BIT` bit 4 (16-bit output), `MODE` [3:0].
pub const CNTL1: u8 = 0x0A;
/// First fuse ROM sensitivity byte (`ASAX`; `ASAY`, `ASAZ` follow).
pub const ASAX: u8 = 0x10;
/// Power-down.
pub const MODE_POWER_DOWN: u8 = 0x00;
/// Fuse ROM access.
pub const MODE_FUSE_ROM: u8 = 0x0F;
/// Continuous measurement mode 2 (100 Hz) with 16-bit output.
pub const MODE_CONTINUOUS_2_16BIT: u8 = 0x16;
/// Gauss per count in 16-bit output (0.15 µT), before the fuse ROM factor.
pub const GAUSS_PER_LSB: f32 = 0.0015;
const DRDY: u8 = 0x01;
const HOFL: u8 = 0x08;
const BITM: u8 = 0x10;

/// The fuse ROM byte's sensitivity factor: 0.5 to just under 1.5.
fn sensitivity(asa: u8) -> f32 {
    (f32::from(asa) - 128.0) / 256.0 + 1.0
}

/// AK8963 driver.
pub struct Driver<B> {
    bus: B,
    address: u8,
    sensor: SensorId,
    ready: bool,
    /// Gauss per count of each axis, the fuse ROM factor included.
    scale: [f32; 3],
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
            scale: [GAUSS_PER_LSB; 3],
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

    /// Reads `WIA` and the byte after it: the identity check, and the
    /// 100 µs the chip wants in power-down between two modes.
    fn identify(&mut self) -> Result<(), DriverError> {
        let mut id = [0u8; 2];
        self.read_regs(WIA, &mut id)?;
        if id[0] == WIA_VALUE {
            Ok(())
        } else {
            Err(DriverError::WhoAmI {
                expected: WIA_VALUE,
                got: id[0],
            })
        }
    }
}

impl<B: I2c> Mag for Driver<B> {
    fn init(&mut self) -> Result<(), DriverError> {
        self.ready = false;
        self.identify()?;
        self.write_reg(CNTL1, MODE_POWER_DOWN)?;
        self.identify()?;
        self.write_reg(CNTL1, MODE_FUSE_ROM)?;
        let mut asa = [0u8; 3];
        self.read_regs(ASAX, &mut asa)?;
        self.write_reg(CNTL1, MODE_POWER_DOWN)?;
        self.identify()?;
        self.write_reg(CNTL1, MODE_CONTINUOUS_2_16BIT)?;
        let mut c = [0u8];
        self.read_regs(CNTL1, &mut c)?;
        if c[0] != MODE_CONTINUOUS_2_16BIT {
            return Err(DriverError::ConfigNotKept {
                reg: CNTL1,
                got: c[0],
            });
        }
        for (s, &a) in self.scale.iter_mut().zip(asa.iter()) {
            *s = GAUSS_PER_LSB * sensitivity(a);
        }
        self.ready = true;
        Ok(())
    }

    fn read(&mut self, t: Timestamp) -> Result<MagSample, DriverError> {
        if !self.ready {
            return Err(DriverError::NotInitialized);
        }
        let mut b = [0u8; 8];
        self.read_regs(ST1, &mut b)?;
        let st2 = b[7];
        // Not ready, an overflow, or 14-bit output (the mode was lost: the
        // scale would be four times off) is not a sample.
        if b[0] & DRDY == 0 || st2 & HOFL != 0 || st2 & BITM == 0 {
            return Err(DriverError::DataNotReady);
        }
        let [sx, sy, sz] = self.scale;
        Ok(MagSample {
            t,
            id: self.sensor,
            field_gauss: Vec3::new(le_i16(&b, 1) * sx, le_i16(&b, 3) * sy, le_i16(&b, 5) * sz),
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

    /// Start with fuse ROM bytes 128 (factor 1), 192 (1.25) and 64 (0.75).
    const BOOT: &str = "> R 0x00 -> 0x48 0x9A\n> W 0x0A 0x00\n> R 0x00 -> 0x48 0x9A\n\
                        > W 0x0A 0x0F\n> R 0x10 -> 0x80 0xC0 0x40\n> W 0x0A 0x00\n\
                        > R 0x00 -> 0x48 0x9A\n> W 0x0A 0x16\n> R 0x0A -> 0x16\n";

    fn driver(trace: &str) -> Driver<TraceI2c<'_>> {
        Driver::new(TraceI2c::new(trace, ADDRESS), ADDRESS, SensorId(3))
    }

    #[test]
    fn boot_reads_the_fuse_rom_and_selects_100_hz_16_bit_output() {
        let mut d = driver(BOOT);
        assert_eq!(d.init(), Ok(()));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_sample_is_scaled_by_count_and_by_each_axis_fuse_rom_factor() {
        // 200 counts on every axis = 0.3 G before the factors 1, 1.25, 0.75.
        let t = format!("{BOOT}> R 0x02 -> 0x01 0xC8 0x00 0xC8 0x00 0x38 0xFF 0x10\n");
        let mut d = driver(&t);
        d.init().unwrap();
        let s = d.read(Timestamp::from_micros(9)).unwrap();
        assert!((s.field_gauss - Vec3::new(0.3, 0.375, -0.225)).max_abs() < 1e-6);
        assert_eq!(s.id, SensorId(3));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn stale_data_an_overflow_or_a_lost_16_bit_mode_is_not_a_sample() {
        let t = format!(
            "{BOOT}> R 0x02 -> 0x00 0 0 0 0 0 0 0x10\n> R 0x02 -> 0x01 0 0 0 0 0 0 0x18\n\
             > R 0x02 -> 0x01 0 0 0 0 0 0 0x00\n"
        );
        let mut d = driver(&t);
        d.init().unwrap();
        for _ in 0..3 {
            assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        }
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_wrong_company_code_is_refused() {
        let mut d = driver("> R 0x00 -> 0x10 0x00\n");
        assert_eq!(
            d.init(),
            Err(DriverError::WhoAmI {
                expected: 0x48,
                got: 0x10
            })
        );
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_chip_that_does_not_keep_the_mode_is_refused() {
        // Another AKM chip answering 0x48: its 0x0A is not a mode register.
        let t = "> R 0x00 -> 0x48 0x09\n> W 0x0A 0x00\n> R 0x00 -> 0x48 0x09\n\
                 > W 0x0A 0x0F\n> R 0x10 -> 0x00 0 0\n> W 0x0A 0x00\n\
                 > R 0x00 -> 0x48 0x09\n> W 0x0A 0x16\n> R 0x0A -> 0x00\n";
        let mut d = driver(t);
        assert_eq!(
            d.init(),
            Err(DriverError::ConfigNotKept { reg: 0x0A, got: 0 })
        );
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::NotInitialized));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_missing_chip_is_a_bus_error() {
        let mut d = driver("> N\n");
        assert_eq!(d.init(), Err(DriverError::I2c(ErrorKind::Other)));
    }
}
