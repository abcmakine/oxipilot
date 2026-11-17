// SPDX-License-Identifier: GPL-3.0-or-later
//! iSentek IST8310 three-axis magnetometer over I2C.
//!
//! Written from the public datasheet (IST8310); no vendor or third-party
//! driver code was used (clean room). Common in Pixhawk-class GNSS/compass
//! modules.
//!
//! The chip has no continuous mode: every measurement is started by
//! writing single-measurement mode to `CNTL1` and is ready a few
//! milliseconds later (about 6 ms with 16x averaging). `read` takes a
//! finished measurement and starts the next, so a caller polling at 50 Hz
//! gets 50 Hz. Configuration: 16x averaging on all axes, normal pulse
//! duration. Data: X, Y, Z little-endian from 0x03, 0.3 uT (3 mG) per
//! count.

use core_types::{MagSample, SensorId, Timestamp, Vec3};
use oxi_hal::i2c::I2c;

use crate::DriverError;
use crate::mag::{Mag, MagCaps, le_i16};

/// 7-bit addresses the strap pins select, the usual ones first.
pub const ADDRESSES: [u8; 2] = [0x0E, 0x0C];
/// Who-am-I register.
pub const WAI: u8 = 0x00;
/// Expected who-am-I.
pub const WAI_VALUE: u8 = 0x10;
/// Status 1: DRDY bit 0, DOR bit 1.
pub const STAT1: u8 = 0x02;
/// First data register (X LSB).
pub const DATA: u8 = 0x03;
/// Control 1: operating mode.
pub const CNTL1: u8 = 0x0A;
/// Single measurement mode.
pub const SINGLE: u8 = 0x01;
/// Averaging control: y [5:3], x and z [2:0]; 0b100 = 16 times.
pub const AVGCNTL: u8 = 0x41;
/// 16x averaging on every axis.
pub const AVG16: u8 = 0x24;
/// Pulse duration control.
pub const PDCNTL: u8 = 0x42;
/// Normal pulse duration.
pub const PD_NORMAL: u8 = 0xC0;
/// Gauss per count.
pub const GAUSS_PER_LSB: f32 = 0.003;
/// Reads without a finished measurement before one is started again (a
/// start lost to a bus error would otherwise never finish).
const RESTART_AFTER: u8 = 5;
const DRDY: u8 = 0x01;

/// IST8310 driver.
pub struct Driver<B> {
    bus: B,
    address: u8,
    sensor: SensorId,
    ready: bool,
    waiting: u8,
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
            waiting: 0,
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
        self.read_regs(WAI, &mut id)?;
        if id[0] != WAI_VALUE {
            return Err(DriverError::WhoAmI {
                expected: WAI_VALUE,
                got: id[0],
            });
        }
        self.write_reg(AVGCNTL, AVG16)?;
        self.write_reg(PDCNTL, PD_NORMAL)?;
        self.write_reg(CNTL1, SINGLE)?;
        self.ready = true;
        self.waiting = 0;
        Ok(())
    }

    fn read(&mut self, t: Timestamp) -> Result<MagSample, DriverError> {
        if !self.ready {
            return Err(DriverError::NotInitialized);
        }
        let mut st = [0u8];
        self.read_regs(STAT1, &mut st)?;
        if st[0] & DRDY == 0 {
            self.waiting = self.waiting.saturating_add(1);
            if self.waiting >= RESTART_AFTER {
                self.waiting = 0;
                self.write_reg(CNTL1, SINGLE)?;
            }
            return Err(DriverError::DataNotReady);
        }
        let mut b = [0u8; 6];
        self.read_regs(DATA, &mut b)?;
        self.waiting = 0;
        self.write_reg(CNTL1, SINGLE)?;
        let g = GAUSS_PER_LSB;
        Ok(MagSample {
            t,
            id: self.sensor,
            field_gauss: Vec3::new(le_i16(&b, 0) * g, le_i16(&b, 2) * g, le_i16(&b, 4) * g),
        })
    }

    fn caps(&self) -> MagCaps {
        MagCaps {
            sample_rate_hz: 50.0,
            range_gauss: 16.0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::trace::TraceI2c;

    const A: u8 = 0x0E;
    const BOOT: &str = "> R 0x00 -> 0x10\n> W 0x41 0x24\n> W 0x42 0xC0\n> W 0x0A 0x01\n";

    #[test]
    fn boot_configures_averaging_and_starts_a_measurement() {
        let mut d = Driver::new(TraceI2c::new(BOOT, A), A, SensorId(0));
        assert_eq!(d.init(), Ok(()));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_finished_measurement_is_read_in_gauss_and_the_next_one_started() {
        // x 150 (0.45 G), y -50 (-0.15 G), z 100 (0.3 G).
        let trace = format!(
            "{BOOT}> R 0x02 -> 0x01\n> R 0x03 -> 0x96 0x00 0xCE 0xFF 0x64 0x00\n> W 0x0A 0x01\n"
        );
        let mut d = Driver::new(TraceI2c::new(&trace, A), A, SensorId(1));
        d.init().unwrap();
        let s = d.read(Timestamp::from_micros(3)).unwrap();
        assert!((s.field_gauss - Vec3::new(0.45, -0.15, 0.3)).max_abs() < 1e-6);
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_lost_start_is_repeated_after_five_empty_reads() {
        let mut trace = String::from(BOOT);
        for _ in 0..5 {
            trace.push_str("> R 0x02 -> 0x00\n");
        }
        trace.push_str("> W 0x0A 0x01\n");
        let mut d = Driver::new(TraceI2c::new(&trace, A), A, SensorId(0));
        d.init().unwrap();
        for _ in 0..5 {
            assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        }
        assert_eq!(d.release().finish(), Ok(()));
    }
}
