// SPDX-License-Identifier: BSD-3-Clause
//! MEMSIC MMC5983MA three-axis 18-bit magnetometer over I2C.
//!
//! Not verified on hardware; written from the register facts in PX4's
//! MMC5983MA driver (BSD-3-Clause, read for facts only) and MEMSIC's
//! MMC5983MA datasheet (rev A) as the author knows it (not fetched in this
//! session). No code was copied (clean room).
//!
//! **Set and reset.** Every field value is two single measurements, one
//! after a SET pulse (+H + offset) and one after a RESET pulse
//! (-H + offset); half their difference is the field with the sensor's
//! offset and its temperature drift removed. `read` is a small state
//! machine with no waiting: it takes a finished measurement and starts the
//! next one with the other pulse, and every second finished measurement
//! gives a sample. Polled at 50 Hz, that is 25 Hz.
//!
//! **Axes.** The data registers' axes are left-handed (PX4 inverts y);
//! the driver negates y, so the field comes out right-handed.
//!
//! Identity: `PRODUCT_ID` (0x2F) reads 0x30. Configuration: `CTRL1`
//! (0x0A) = 0x01 (200 Hz bandwidth: a measurement takes 4 ms); then the
//! first measurement is started, `CTRL0` (0x09) = `TM_M` with the SET
//! pulse. The control registers cannot be read back. No software reset
//! (it needs 10 ms an I2C transaction cannot express).
//!
//! Data: `STATUS` (0x08, `Meas_M_Done` bit 0), then seven bytes from 0x00:
//! bits 17..2 of X, Y and Z (high byte first), then one byte with their
//! two low bits (X in 7:6, Y in 5:4, Z in 3:2). Unsigned, 131072 at zero
//! field, 16384 counts per Gauss, ±8 G; a measurement at either end of
//! the code range is taken as saturated and its pair dropped.

use core_types::{MagSample, SensorId, Timestamp, Vec3};
use oxi_hal::i2c::I2c;

use crate::DriverError;
use crate::mag::{Mag, MagCaps};

/// 7-bit address.
pub const ADDRESS: u8 = 0x30;
/// Product id register.
pub const PRODUCT_ID: u8 = 0x2F;
/// Expected product id.
pub const PRODUCT_ID_VALUE: u8 = 0x30;
/// First data register (X bits 17..10).
pub const XOUT0: u8 = 0x00;
/// Status: `Meas_M_Done` bit 0.
pub const STATUS: u8 = 0x08;
/// Control 0: `TM_M` bit 0, SET bit 3, RESET bit 4 (write only).
pub const CTRL0: u8 = 0x09;
/// Control 1: bandwidth [1:0] (write only).
pub const CTRL1: u8 = 0x0A;
/// 200 Hz bandwidth.
pub const BW_200HZ: u8 = 0x01;
/// One measurement after a SET pulse.
pub const MEASURE_SET: u8 = 0x09;
/// One measurement after a RESET pulse.
pub const MEASURE_RESET: u8 = 0x11;
/// Gauss per count (0.0625 mG).
pub const GAUSS_PER_LSB: f32 = 1.0 / 16384.0;
/// Largest 18-bit code.
const CODE_MAX: u32 = (1 << 18) - 1;
const DONE: u8 = 0x01;
/// Reads without a finished measurement before one is started again (a
/// start lost to a bus error would otherwise never finish).
const RESTART_AFTER: u8 = 5;

/// The three unsigned 18-bit codes of a 7-byte data read.
fn codes(b: &[u8; 7]) -> [u32; 3] {
    let low = b[6];
    let axis = |hi: u8, mid: u8, shift: u8| {
        (u32::from(hi) << 10) | (u32::from(mid) << 2) | u32::from((low >> shift) & 0x03)
    };
    [
        axis(b[0], b[1], 6),
        axis(b[2], b[3], 4),
        axis(b[4], b[5], 2),
    ]
}

/// MMC5983MA driver.
pub struct Driver<B> {
    bus: B,
    address: u8,
    sensor: SensorId,
    ready: bool,
    waiting: u8,
    /// The SET measurement waiting for its RESET partner, or `None` while
    /// the SET one is measured.
    set_half: Option<[u32; 3]>,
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
            set_half: None,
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

    /// Starts the measurement the pair needs next.
    fn start(&mut self) -> Result<(), DriverError> {
        let cmd = if self.set_half.is_some() {
            MEASURE_RESET
        } else {
            MEASURE_SET
        };
        self.write_reg(CTRL0, cmd)
    }
}

impl<B: I2c> Mag for Driver<B> {
    fn init(&mut self) -> Result<(), DriverError> {
        self.ready = false;
        let mut id = [0u8];
        self.read_regs(PRODUCT_ID, &mut id)?;
        if id[0] != PRODUCT_ID_VALUE {
            return Err(DriverError::WhoAmI {
                expected: PRODUCT_ID_VALUE,
                got: id[0],
            });
        }
        self.write_reg(CTRL1, BW_200HZ)?;
        self.set_half = None;
        self.waiting = 0;
        self.start()?;
        self.ready = true;
        Ok(())
    }

    fn read(&mut self, t: Timestamp) -> Result<MagSample, DriverError> {
        if !self.ready {
            return Err(DriverError::NotInitialized);
        }
        let mut st = [0u8];
        self.read_regs(STATUS, &mut st)?;
        if st[0] & DONE == 0 {
            self.waiting = self.waiting.saturating_add(1);
            if self.waiting >= RESTART_AFTER {
                self.waiting = 0;
                self.start()?;
            }
            return Err(DriverError::DataNotReady);
        }
        self.waiting = 0;
        let mut b = [0u8; 7];
        self.read_regs(XOUT0, &mut b)?;
        let now = codes(&b);
        let Some(set) = self.set_half.take() else {
            self.set_half = Some(now);
            self.start()?;
            return Err(DriverError::DataNotReady);
        };
        // The pair is complete: the next one starts with a SET pulse.
        self.start()?;
        let edge = |c: &u32| *c == 0 || *c == CODE_MAX;
        if set.iter().any(edge) || now.iter().any(edge) {
            return Err(DriverError::DataNotReady);
        }
        // Half the SET minus RESET difference; 18-bit codes are exact in f32.
        #[allow(clippy::cast_precision_loss)]
        let half = |i: usize| (set[i] as f32 - now[i] as f32) * 0.5 * GAUSS_PER_LSB;
        Ok(MagSample {
            t,
            id: self.sensor,
            field_gauss: Vec3::new(half(0), -half(1), half(2)),
        })
    }

    fn caps(&self) -> MagCaps {
        MagCaps {
            sample_rate_hz: 25.0,
            range_gauss: 8.0,
        }
    }
}

#[cfg(test)]
mod tests {
    use oxi_hal::i2c::ErrorKind;

    use super::*;
    use crate::trace::TraceI2c;

    const BOOT: &str = "> R 0x2F -> 0x30\n> W 0x0A 0x01\n> W 0x09 0x09\n";

    fn driver(trace: &str) -> Driver<TraceI2c<'_>> {
        Driver::new(TraceI2c::new(trace, ADDRESS), ADDRESS, SensorId(0))
    }

    #[test]
    fn boot_sets_the_bandwidth_and_starts_a_set_measurement() {
        let mut d = driver(BOOT);
        assert_eq!(d.init(), Ok(()));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_set_and_reset_pair_gives_the_field_without_the_offset() {
        // Offset +1000 counts on every axis. SET: x 131072 + 8192 + 1000
        // (0x223E8), y 131072 - 4096 + 1000 (0x1F3E8), z 131072 + 1000
        // (0x203E8). RESET: x 0x1E3E8 (-8192), y 0x213E8 (+4096), z 0x203E8.
        // x = 8192 counts = 0.5 G; register y -4096 = -0.25 G, made +0.25 G.
        let t = format!(
            "{BOOT}> R 0x08 -> 0x01\n> R 0x00 -> 0x88 0xFA 0x7C 0xFA 0x80 0xFA 0x00\n\
             > W 0x09 0x11\n\
             > R 0x08 -> 0x01\n> R 0x00 -> 0x78 0xFA 0x84 0xFA 0x80 0xFA 0x00\n\
             > W 0x09 0x09\n"
        );
        let mut d = driver(&t);
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        let s = d.read(Timestamp::from_micros(40)).unwrap();
        assert!((s.field_gauss - Vec3::new(0.5, 0.25, 0.0)).max_abs() < 1e-6);
        assert_eq!(s.t, Timestamp::from_micros(40));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn the_two_low_bits_of_each_axis_are_read() {
        let b = [0x80, 0x00, 0x80, 0x00, 0x80, 0x00, 0b1110_0100];
        assert_eq!(codes(&b), [0x20003, 0x20002, 0x20001]);
    }

    #[test]
    fn a_saturated_measurement_drops_its_pair() {
        let t = format!(
            "{BOOT}> R 0x08 -> 0x01\n> R 0x00 -> 0xFF 0xFF 0x80 0 0x80 0 0xC0\n> W 0x09 0x11\n\
             > R 0x08 -> 0x01\n> R 0x00 -> 0x80 0 0x80 0 0x80 0 0\n> W 0x09 0x09\n"
        );
        let mut d = driver(&t);
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn an_unfinished_measurement_is_not_ready_and_is_restarted_after_five_reads() {
        let mut t = String::from(BOOT);
        for _ in 0..5 {
            t.push_str("> R 0x08 -> 0x00\n");
        }
        t.push_str("> W 0x09 0x09\n");
        let mut d = driver(&t);
        d.init().unwrap();
        for _ in 0..5 {
            assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        }
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_wrong_product_id_is_refused() {
        let mut d = driver("> R 0x2F -> 0x00\n");
        assert_eq!(
            d.init(),
            Err(DriverError::WhoAmI {
                expected: 0x30,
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
