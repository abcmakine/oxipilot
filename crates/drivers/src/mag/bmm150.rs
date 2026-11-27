// SPDX-License-Identifier: BSD-3-Clause
//! Bosch BMM150 three-axis magnetometer over I2C.
//!
//! Not verified on hardware; written from the register facts in PX4's
//! BMM150 driver (BSD-3-Clause, read for facts only), Bosch's BMM150
//! datasheet as the author knows it (not fetched in this session), and
//! the trim compensation published by Bosch in its BMM150 sensor API
//! (BSD-3-Clause), as PX4 states it. No code was copied (clean room).
//!
//! **Start from suspend.** After power-up the chip is suspended and
//! answers only `POWER_CONTROL` (0x4B); its chip id reads 0 until 3 ms
//! after the power bit is set. `init` sets the bit and then checks the id
//! without waiting, so the first `init` after power-up fails with
//! `WhoAmI` (got 0) and the next one, the probe's next round a second
//! later, finds the chip awake. The write is the only one made before the
//! identity is known; no other compass of this family uses 0x10..0x13.
//!
//! Identity: `CHIP_ID` (0x40) reads 0x32. Then the factory trim bytes
//! (0x5D..0x71) are read once; a trim set with `dig_z1`, `dig_z2` or
//! `dig_xyz1` zero cannot be compensated and is refused. Configuration:
//! the high-accuracy preset (`REPXY` 0x51 = 0x17, 47 repetitions; `REPZ`
//! 0x52 = 0x52, 83), then `OP_MODE` (0x4C) = 0x28 (normal mode, 20 Hz),
//! read back. No soft reset.
//!
//! Data: one 8-byte burst from 0x42: X and Y as 13-bit signed values
//! (five low bits in bits 7:3 of the low byte), Z 15-bit signed (bits 7:1),
//! the hall resistance 14-bit unsigned (bits 7:2) with data ready in bit 0
//! of its low byte. The overflow codes (-4096 on X or Y, -16384 on Z) are
//! not a sample. Each axis is compensated with the trim bytes and the
//! hall resistance into µT, the field given in the data registers' axes.

use core_types::{MagSample, SensorId, Timestamp, Vec3};
use oxi_hal::i2c::I2c;

use crate::DriverError;
use crate::mag::{Mag, MagCaps};

/// 7-bit addresses the SDO and CSB pins select, the usual one first.
pub const ADDRESSES: [u8; 4] = [0x10, 0x11, 0x12, 0x13];
/// Chip id register.
pub const CHIP_ID: u8 = 0x40;
/// Expected chip id.
pub const CHIP_ID_VALUE: u8 = 0x32;
/// First data register (X LSB); 8 bytes through the hall resistance.
pub const DATA: u8 = 0x42;
/// Power control: bit 0 leaves suspend.
pub const POWER_CONTROL: u8 = 0x4B;
/// Operation mode: rate [5:3], mode [2:1] (0 = normal).
pub const OP_MODE: u8 = 0x4C;
/// X and Y repetitions.
pub const REPXY: u8 = 0x51;
/// Z repetitions.
pub const REPZ: u8 = 0x52;
/// First trim register (`dig_x1`); 21 bytes through `dig_xy1`.
pub const TRIM: u8 = 0x5D;
/// Normal mode at 20 Hz.
pub const NORMAL_20HZ: u8 = 0x28;
/// High-accuracy preset: 47 X/Y repetitions.
pub const REPXY_HIGH_ACCURACY: u8 = 0x17;
/// High-accuracy preset: 83 Z repetitions.
pub const REPZ_HIGH_ACCURACY: u8 = 0x52;
/// X or Y overflow code.
const OVERFLOW_XY: i16 = -4096;
/// Z overflow code.
const OVERFLOW_Z: i16 = -16384;
const DRDY: u8 = 0x01;

/// The factory trim values.
#[derive(Clone, Copy, Default, Debug, PartialEq)]
struct Trim {
    x1: f32,
    y1: f32,
    x2: f32,
    y2: f32,
    z1: f32,
    z2: f32,
    z3: f32,
    z4: f32,
    xy1: f32,
    xy2: f32,
    xyz1: f32,
}

impl Trim {
    /// The trim bytes read from `TRIM` on.
    fn parse(b: &[u8; 21]) -> Self {
        let i8_at = |i: usize| f32::from(b[i].cast_signed());
        let i16_at = |i: usize| f32::from(i16::from_le_bytes([b[i], b[i + 1]]));
        let u16_at = |i: usize, mask: u8| f32::from(u16::from_le_bytes([b[i], b[i + 1] & mask]));
        Self {
            x1: i8_at(0),
            y1: i8_at(1),
            z4: i16_at(5),
            x2: i8_at(7),
            y2: i8_at(8),
            z2: i16_at(11),
            z1: u16_at(13, 0xFF),
            xyz1: u16_at(15, 0x7F),
            z3: i16_at(17),
            xy2: i8_at(19),
            xy1: f32::from(b[20]),
        }
    }

    /// X or Y in µT from its raw count, the hall resistance and that
    /// axis's two trims.
    fn xy(&self, raw: f32, rhall: f32, t1: f32, t2: f32) -> f32 {
        let r = self.xyz1 * 16384.0 / rhall - 16384.0;
        let gain = self.xy2 * (r * r / 268_435_456.0) + r * self.xy1 / 16384.0 + 256.0;
        (raw * gain * (t2 + 160.0) / 8192.0 + t1 * 8.0) / 16.0
    }

    /// Z in µT from its raw count and the hall resistance.
    fn z(&self, raw: f32, rhall: f32) -> f32 {
        let num = (raw - self.z4) * 131_072.0 - self.z3 * (rhall - self.xyz1);
        let den = (self.z2 + self.z1 * rhall / 32768.0) * 4.0;
        num / den / 16.0
    }
}

/// The signed value whose low part sits above `shift` unused bits of
/// `lo`.
fn signed(lo: u8, hi: u8, shift: u32) -> i16 {
    // The 16-bit word shifted right keeps its sign.
    i16::from_le_bytes([lo, hi]) >> shift
}

/// BMM150 driver.
pub struct Driver<B> {
    bus: B,
    address: u8,
    sensor: SensorId,
    ready: bool,
    trim: Trim,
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
            trim: Trim::default(),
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
        self.write_reg(POWER_CONTROL, 0x01)?;
        let mut id = [0u8];
        self.read_regs(CHIP_ID, &mut id)?;
        if id[0] != CHIP_ID_VALUE {
            return Err(DriverError::WhoAmI {
                expected: CHIP_ID_VALUE,
                got: id[0],
            });
        }
        let mut b = [0u8; 21];
        self.read_regs(TRIM, &mut b)?;
        let trim = Trim::parse(&b);
        // A zero divisor trim: the chip's compensation cannot be done.
        for (reg, v) in [(0x6A, trim.z1), (0x68, trim.z2), (0x6C, trim.xyz1)] {
            if v == 0.0 {
                return Err(DriverError::ConfigNotKept { reg, got: 0 });
            }
        }
        self.write_reg(REPXY, REPXY_HIGH_ACCURACY)?;
        self.write_reg(REPZ, REPZ_HIGH_ACCURACY)?;
        self.write_reg(OP_MODE, NORMAL_20HZ)?;
        let mut c = [0u8];
        self.read_regs(OP_MODE, &mut c)?;
        if c[0] != NORMAL_20HZ {
            return Err(DriverError::ConfigNotKept {
                reg: OP_MODE,
                got: c[0],
            });
        }
        self.trim = trim;
        self.ready = true;
        Ok(())
    }

    fn read(&mut self, t: Timestamp) -> Result<MagSample, DriverError> {
        if !self.ready {
            return Err(DriverError::NotInitialized);
        }
        let mut b = [0u8; 8];
        self.read_regs(DATA, &mut b)?;
        if b[6] & DRDY == 0 {
            return Err(DriverError::DataNotReady);
        }
        let x = signed(b[0], b[1], 3);
        let y = signed(b[2], b[3], 3);
        let z = signed(b[4], b[5], 1);
        let rhall = u16::from_le_bytes([b[6], b[7]]) >> 2;
        if x == OVERFLOW_XY || y == OVERFLOW_XY || z == OVERFLOW_Z || rhall == 0 {
            return Err(DriverError::DataNotReady);
        }
        let tr = self.trim;
        let r = f32::from(rhall);
        let ut = Vec3::new(
            tr.xy(f32::from(x), r, tr.x1, tr.x2),
            tr.xy(f32::from(y), r, tr.y1, tr.y2),
            tr.z(f32::from(z), r),
        );
        Ok(MagSample {
            t,
            id: self.sensor,
            field_gauss: ut * 0.01,
        })
    }

    fn caps(&self) -> MagCaps {
        MagCaps {
            sample_rate_hz: 20.0,
            // X and Y measure ±1300 µT (Z ±2500 µT).
            range_gauss: 13.0,
        }
    }
}

#[cfg(test)]
mod tests {
    use oxi_hal::i2c::ErrorKind;

    use super::*;
    use crate::trace::TraceI2c;

    const A: u8 = 0x10;
    /// Trims that make every axis a quarter µT per count at a hall
    /// resistance of 8192: x2 = y2 = -32, z1 = 16384, z2 = 4096,
    /// xyz1 = 8192, the rest 0.
    const BOOT: &str = "> W 0x4B 0x01\n> R 0x40 -> 0x32\n\
        > R 0x5D -> 0 0 0 0 0 0 0 0xE0 0xE0 0 0 0x00 0x10 0x00 0x40 0x00 0x20 0 0 0 0\n\
        > W 0x51 0x17\n> W 0x52 0x52\n> W 0x4C 0x28\n> R 0x4C -> 0x28\n";

    fn driver(trace: &str) -> Driver<TraceI2c<'_>> {
        Driver::new(TraceI2c::new(trace, A), A, SensorId(0))
    }

    #[test]
    fn boot_wakes_the_chip_reads_the_trims_and_selects_20_hz_high_accuracy() {
        let mut d = driver(BOOT);
        assert_eq!(d.init(), Ok(()));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_sample_is_compensated_with_the_trims_and_the_hall_resistance() {
        // x 400 counts = 100 uT = 1 G; y -200 = -0.5 G; z 800 = 2 G;
        // hall resistance 8192 with data ready.
        let t = format!("{BOOT}> R 0x42 -> 0x80 0x0C 0xC0 0xF9 0x40 0x06 0x01 0x80\n");
        let mut d = driver(&t);
        d.init().unwrap();
        let s = d.read(Timestamp::from_micros(7)).unwrap();
        assert!((s.field_gauss - Vec3::new(1.0, -0.5, 2.0)).max_abs() < 1e-5);
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn stale_data_or_an_overflow_code_is_not_a_sample() {
        // Not ready; then x at the overflow code -4096.
        let t = format!(
            "{BOOT}> R 0x42 -> 0 0 0 0 0 0 0x00 0x80\n> R 0x42 -> 0x00 0x80 0 0 0 0 0x01 0x80\n"
        );
        let mut d = driver(&t);
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_chip_still_waking_from_suspend_is_refused_until_the_next_start() {
        let t = format!("> W 0x4B 0x01\n> R 0x40 -> 0x00\n{BOOT}");
        let mut d = driver(&t);
        assert_eq!(
            d.init(),
            Err(DriverError::WhoAmI {
                expected: 0x32,
                got: 0x00
            })
        );
        assert_eq!(d.init(), Ok(()));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_trim_set_that_cannot_be_compensated_is_refused() {
        let t = "> W 0x4B 0x01\n> R 0x40 -> 0x32\n> R 0x5D -> 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0\n";
        let mut d = driver(t);
        assert!(matches!(d.init(), Err(DriverError::ConfigNotKept { .. })));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_missing_chip_is_a_bus_error() {
        let mut d = driver("> N\n");
        assert_eq!(d.init(), Err(DriverError::I2c(ErrorKind::Other)));
    }
}
