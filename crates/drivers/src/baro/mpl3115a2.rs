// SPDX-License-Identifier: BSD-3-Clause
//! NXP MPL3115A2 barometer over I2C.
//!
//! Written from the NXP datasheet (MPL3115A2 rev 4) and PX4's
//! `mpl3115a2` driver (BSD-3-Clause, read for facts only: registers, the
//! one-shot use, the conversion time). No code was taken (clean room;
//! reading log in `docs/temiz-oda-politikasi.md`).
//!
//! The chip compensates itself. Its own continuous mode steps at one
//! second or slower, so it is used one shot at a time: setting `OST` in
//! `CTRL_REG1` starts one conversion and the chip clears the bit when the
//! result is in. Every `read` looks at `OST`: still set is
//! [`DriverError::DataNotReady`]; clear, it takes the result and starts
//! the next conversion. Nothing waits.
//!
//! - **Identity**: `WHO_AM_I` (0x0C) is 0xC4.
//! - **Configuration**: barometer mode (`ALT` clear), oversampling ratio 4
//!   (`OS` 010, at least 18 ms per conversion), standby between one-shot
//!   conversions. `init` writes `CTRL_REG1` in full, so a chip left in
//!   active mode by an earlier run is put back to standby.
//! - **Results**: pressure is 20 bit unsigned in quarter pascals
//!   (`OUT_P_MSB`..`OUT_P_LSB` bits 7..4), temperature 12 bit two's
//!   complement in 1/16 °C (`OUT_T_MSB`, `OUT_T_LSB` bits 7..4).
//!
//! Address 0x60 (fixed).

use core_types::{BaroSample, SensorId, Timestamp};
use oxi_hal::i2c::I2c;

use crate::DriverError;
use crate::baro::{Baro, BaroCaps};

/// 7-bit address.
pub const ADDRESS: u8 = 0x60;
/// `OUT_P_MSB`, followed by `OUT_P_CSB`, `OUT_P_LSB`, `OUT_T_MSB`, `OUT_T_LSB`.
pub const OUT_P_MSB: u8 = 0x01;
/// `WHO_AM_I`.
pub const WHO_AM_I: u8 = 0x0C;
/// Expected `WHO_AM_I`.
pub const WHO_AM_I_VALUE: u8 = 0xC4;
/// `CTRL_REG1`: ALT [7], RAW [6], OS [5:3], RST [2], OST [1], SBYB [0].
pub const CTRL_REG1: u8 = 0x26;
/// Shortest time between samples at the oversampling used, s.
pub const CONVERSION_S: f32 = 18e-3;

/// Barometer mode, OS 010 (ratio 4), standby.
const CTRL1_STANDBY: u8 = 0x10;
/// The same with `OST`: one conversion.
const CTRL1_ONE_SHOT: u8 = CTRL1_STANDBY | OST;
const OST: u8 = 0x02;

/// `(pressure_pa, temp_c)` from the five result bytes.
#[must_use]
pub fn convert(b: &[u8; 5]) -> (f32, f32) {
    let quarter_pa = ((u32::from(b[0]) << 16) | (u32::from(b[1]) << 8) | u32::from(b[2])) >> 4;
    let sixteenth_c = i16::from_be_bytes([b[3], b[4]]) >> 4;
    #[allow(clippy::cast_precision_loss, reason = "20-bit value, exact in f32")]
    let p = quarter_pa as f32 / 4.0;
    (p, f32::from(sixteenth_c) / 16.0)
}

/// MPL3115A2 driver.
pub struct Driver<B> {
    bus: B,
    address: u8,
    sensor: SensorId,
    ready: bool,
    /// A conversion was started (the `OST` write went through).
    started: bool,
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
            started: false,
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

    fn start(&mut self) -> Result<(), DriverError> {
        self.started = false;
        self.write_reg(CTRL_REG1, CTRL1_ONE_SHOT)?;
        self.started = true;
        Ok(())
    }
}

impl<B: I2c> Baro for Driver<B> {
    fn init(&mut self) -> Result<(), DriverError> {
        self.ready = false;
        self.started = false;
        let mut id = [0u8];
        self.read_regs(WHO_AM_I, &mut id)?;
        if id[0] != WHO_AM_I_VALUE {
            return Err(DriverError::WhoAmI {
                expected: WHO_AM_I_VALUE,
                got: id[0],
            });
        }
        // Standby first: OS may only change outside active mode.
        self.write_reg(CTRL_REG1, CTRL1_STANDBY)?;
        self.start()?;
        self.ready = true;
        Ok(())
    }

    fn read(&mut self, t: Timestamp) -> Result<BaroSample, DriverError> {
        if !self.ready {
            return Err(DriverError::NotInitialized);
        }
        if !self.started {
            self.start()?;
            return Err(DriverError::DataNotReady);
        }
        let mut ctrl = [0u8];
        self.read_regs(CTRL_REG1, &mut ctrl)?;
        if ctrl[0] & OST != 0 {
            return Err(DriverError::DataNotReady);
        }
        let mut b = [0u8; 5];
        self.read_regs(OUT_P_MSB, &mut b)?;
        // The sample is good even if the next start is lost: `started`
        // stays false and the next call sends it again.
        let _ = self.start();
        let (pressure_pa, temp_c) = convert(&b);
        Ok(BaroSample {
            t,
            id: self.sensor,
            pressure_pa,
            temp_c,
        })
    }

    fn caps(&self) -> BaroCaps {
        // One conversion per `read`; the upper bound when `read` is called
        // as fast as the conversions finish.
        BaroCaps {
            sample_rate_hz: 1.0 / CONVERSION_S,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::trace::TraceI2c;

    const BOOT: &str = "> R 0x0C -> 0xC4\n> W 0x26 0x10\n> W 0x26 0x12\n";

    #[test]
    fn results_scale_to_pascal_and_celsius() {
        // 101325 Pa = 405300 quarter pascals; 25.5 °C = 408 sixteenths.
        let (p, t) = convert(&[0x62, 0xF3, 0x40, 0x19, 0x80]);
        assert!((p - 101_325.0).abs() < 1e-3, "{p}");
        assert!((t - 25.5).abs() < 1e-6);
        // -5.25 °C = -84 sixteenths (0xFAC0 with the low nibble unused).
        let (_, t) = convert(&[0, 0, 0, 0xFA, 0xC0]);
        assert!((t + 5.25).abs() < 1e-6, "{t}");
    }

    #[test]
    fn a_finished_conversion_is_read_and_the_next_one_started() {
        let trace = format!(
            "{BOOT}> R 0x26 -> 0x10\n> R 0x01 -> 0x62 0xF3 0x40 0x19 0x80\n> W 0x26 0x12\n"
        );
        let mut d = Driver::new(TraceI2c::new(&trace, ADDRESS), ADDRESS, SensorId(6));
        d.init().unwrap();
        let s = d.read(Timestamp::from_micros(40_000)).unwrap();
        assert!((s.pressure_pa - 101_325.0).abs() < 1e-3);
        assert!((s.temp_c - 25.5).abs() < 1e-6);
        assert_eq!((s.id, s.t), (SensorId(6), Timestamp::from_micros(40_000)));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_conversion_still_running_is_not_a_sample() {
        let trace = format!("{BOOT}> R 0x26 -> 0x12\n");
        let mut d = Driver::new(TraceI2c::new(&trace, ADDRESS), ADDRESS, SensorId(0));
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_lost_start_is_sent_again_before_any_result_is_taken() {
        // The next one-shot write is lost after a good sample: the sample
        // is still delivered, and the next read starts a conversion
        // instead of taking the old result again.
        let trace = format!(
            "{BOOT}> R 0x26 -> 0x10
> R 0x01 -> 0x62 0xF3 0x40 0x19 0x80
> N
> W 0x26 0x12
"
        );
        let mut d = Driver::new(TraceI2c::new(&trace, ADDRESS), ADDRESS, SensorId(0));
        d.init().unwrap();
        assert!(d.read(Timestamp::ZERO).is_ok());
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_wrong_id_is_refused_and_nothing_is_configured() {
        let mut d = Driver::new(
            TraceI2c::new("> R 0x0C -> 0x00\n", ADDRESS),
            ADDRESS,
            SensorId(0),
        );
        assert_eq!(
            d.init(),
            Err(DriverError::WhoAmI {
                expected: WHO_AM_I_VALUE,
                got: 0x00
            })
        );
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::NotInitialized));
        assert_eq!(d.release().finish(), Ok(()));
    }
}
