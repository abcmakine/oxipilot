// SPDX-License-Identifier: BSD-3-Clause
//! Bosch BMP581 (and the register-compatible BMP585) barometer over I2C.
//!
//! Written from the Bosch datasheet (BST-BMP581-DS004) and PX4's
//! `bmp581` driver (BSD-3-Clause, read for facts only: registers, ids,
//! measurement times). No code was taken (clean room; reading log in
//! `docs/temiz-oda-politikasi.md`).
//!
//! The chip compensates itself: temperature is 24 bit two's complement in
//! 1/65536 °C, pressure 24 bit unsigned in 1/64 Pa, so there is no
//! calibration to read.
//!
//! - **Identity**: `CHIP_ID` (0x01) is 0x50 for the BMP581, 0x51 for the
//!   BMP585. The NVM must be loaded (`STATUS.nvm_rdy` set, `nvm_err`
//!   clear) before the chip is configured; until then `init` returns
//!   [`DriverError::DataNotReady`] and is called again.
//! - **Mode changes** go through standby, and leaving a running mode
//!   needs a 2.5 ms wait the bus cannot give: when `init` finds the chip
//!   in a mode other than standby (a restart of the firmware, not of the
//!   chip) it puts it in standby and fails; the next call configures it.
//! - **Configuration**: normal mode at 50 Hz, pressure 16x and
//!   temperature 1x oversampling (12.5 ms per measurement, inside the
//!   20 ms period), IIR filter bypassed (its reset value), deep standby
//!   disabled. The data-ready source is enabled so `INT_STATUS.drdy` says
//!   when a new sample is there; reading `INT_STATUS` clears it.
//!
//! Addresses: 0x46 with SDO low, 0x47 with SDO high.

use core_types::{BaroSample, SensorId, Timestamp};
use oxi_hal::i2c::I2c;

use crate::DriverError;
use crate::baro::{Baro, BaroCaps, sign_extend};

/// 7-bit addresses: SDO low, SDO high.
pub const ADDRESSES: [u8; 2] = [0x46, 0x47];
/// `CHIP_ID`.
pub const CHIP_ID: u8 = 0x01;
/// Expected `CHIP_ID` of the BMP581.
pub const CHIP_ID_BMP581: u8 = 0x50;
/// Expected `CHIP_ID` of the BMP585.
pub const CHIP_ID_BMP585: u8 = 0x51;
/// `INT_CONFIG`: int_en [3], int_od [2], int_pol [1], int_mode [0].
pub const INT_CONFIG: u8 = 0x14;
/// `INT_SOURCE`: drdy_data_reg_en [0].
pub const INT_SOURCE: u8 = 0x15;
/// `TEMP_DATA_XLSB`, followed by temperature then pressure (3 bytes each).
pub const TEMP_DATA: u8 = 0x1D;
/// `INT_STATUS`: drdy_data_reg [0]; cleared by reading it.
pub const INT_STATUS: u8 = 0x27;
/// `STATUS`: nvm_err [2], nvm_rdy [1].
pub const STATUS: u8 = 0x28;
/// `OSR_CONFIG`: press_en [6], osr_p [5:3], osr_t [2:0].
pub const OSR_CONFIG: u8 = 0x36;
/// `ODR_CONFIG`: deep_dis [7], odr [6:2], pwr_mode [1:0].
pub const ODR_CONFIG: u8 = 0x37;

const NVM_RDY: u8 = 0x02;
const NVM_ERR: u8 = 0x04;
const DRDY: u8 = 0x01;
const PWR_MODE_MASK: u8 = 0x03;
/// Pressure on, osr_p 16x (100), osr_t 1x (000).
const OSR_P16_T1: u8 = 0x60;
/// Deep standby off, odr 50 Hz (0x0F), standby.
const ODR_50HZ_STANDBY: u8 = 0xBC;
/// Deep standby off, odr 50 Hz (0x0F), normal mode.
const ODR_50HZ_NORMAL: u8 = 0xBD;
/// Interrupt enabled, push-pull, active high, pulsed.
const INT_CONFIG_VALUE: u8 = 0x0A;
/// Data-ready source only.
const INT_SOURCE_DRDY: u8 = 0x01;

/// `(pressure_pa, temp_c)` from the raw 24-bit outputs.
#[must_use]
pub fn convert(raw_p: u32, raw_t: u32) -> (f32, f32) {
    #[allow(clippy::cast_precision_loss, reason = "24-bit values, exact in f32")]
    let (p, t) = (raw_p as f32, sign_extend(raw_t, 24) as f32);
    (p / 64.0, t / 65536.0)
}

/// BMP581 / BMP585 driver.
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

    fn read_reg(&mut self, reg: u8) -> Result<u8, DriverError> {
        let mut b = [0u8];
        self.read_regs(reg, &mut b)?;
        Ok(b[0])
    }

    fn write_reg(&mut self, reg: u8, value: u8) -> Result<(), DriverError> {
        self.bus
            .write(self.address, &[reg, value])
            .map_err(DriverError::i2c)
    }
}

impl<B: I2c> Baro for Driver<B> {
    fn init(&mut self) -> Result<(), DriverError> {
        self.ready = false;
        let id = self.read_reg(CHIP_ID)?;
        if id != CHIP_ID_BMP581 && id != CHIP_ID_BMP585 {
            return Err(DriverError::WhoAmI {
                expected: CHIP_ID_BMP581,
                got: id,
            });
        }
        if self.read_reg(STATUS)? & (NVM_RDY | NVM_ERR) != NVM_RDY {
            return Err(DriverError::DataNotReady);
        }
        if self.read_reg(ODR_CONFIG)? & PWR_MODE_MASK != 0 {
            // Running from before: to standby now, configured next call.
            self.write_reg(ODR_CONFIG, ODR_50HZ_STANDBY)?;
            return Err(DriverError::DataNotReady);
        }
        self.write_reg(ODR_CONFIG, ODR_50HZ_STANDBY)?;
        self.write_reg(OSR_CONFIG, OSR_P16_T1)?;
        self.write_reg(INT_SOURCE, INT_SOURCE_DRDY)?;
        self.write_reg(INT_CONFIG, INT_CONFIG_VALUE)?;
        // Clear what power-on left in the status.
        self.read_reg(INT_STATUS)?;
        self.write_reg(ODR_CONFIG, ODR_50HZ_NORMAL)?;
        self.ready = true;
        Ok(())
    }

    fn read(&mut self, t: Timestamp) -> Result<BaroSample, DriverError> {
        if !self.ready {
            return Err(DriverError::NotInitialized);
        }
        if self.read_reg(INT_STATUS)? & DRDY == 0 {
            return Err(DriverError::DataNotReady);
        }
        let mut b = [0u8; 6];
        self.read_regs(TEMP_DATA, &mut b)?;
        let u24 =
            |i: usize| u32::from(b[i]) | (u32::from(b[i + 1]) << 8) | (u32::from(b[i + 2]) << 16);
        let (pressure_pa, temp_c) = convert(u24(3), u24(0));
        Ok(BaroSample {
            t,
            id: self.sensor,
            pressure_pa,
            temp_c,
        })
    }

    fn caps(&self) -> BaroCaps {
        BaroCaps {
            sample_rate_hz: 50.0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::trace::TraceI2c;

    /// From standby: id, NVM ready, mode standby, then configuration.
    fn boot(id: u8) -> String {
        format!(
            "> R 0x01 -> 0x{id:02X}\n> R 0x28 -> 0x02\n> R 0x37 -> 0x70\n\
             > W 0x37 0xBC\n> W 0x36 0x60\n> W 0x15 0x01\n> W 0x14 0x0A\n\
             > R 0x27 -> 0x10\n> W 0x37 0xBD\n"
        )
    }

    #[test]
    fn raw_outputs_scale_to_pascal_and_celsius() {
        // 101325 Pa x 64 = 0x62F340; 25 °C x 65536 = 0x190000.
        let (p, t) = convert(0x62_F340, 0x19_0000);
        assert!((p - 101_325.0).abs() < 1e-3);
        assert!((t - 25.0).abs() < 1e-6);
        // -10.5 °C, two's complement.
        let (_, t) = convert(0, 0x100_0000 - 688_128);
        assert!((t + 10.5).abs() < 1e-6, "{t}");
    }

    #[test]
    fn boot_and_read_give_the_sample() {
        let trace = format!(
            "{}> R 0x27 -> 0x01\n> R 0x1D -> 0x00 0x00 0x19 0x40 0xF3 0x62\n",
            boot(0x50)
        );
        let mut d = Driver::new(TraceI2c::new(&trace, 0x47), 0x47, SensorId(3));
        d.init().unwrap();
        let s = d.read(Timestamp::from_micros(7)).unwrap();
        assert!((s.pressure_pa - 101_325.0).abs() < 1e-3);
        assert!((s.temp_c - 25.0).abs() < 1e-6);
        assert_eq!((s.id, s.t), (SensorId(3), Timestamp::from_micros(7)));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn bmp585_is_accepted() {
        let trace = boot(0x51);
        let mut d = Driver::new(TraceI2c::new(&trace, 0x46), 0x46, SensorId(0));
        assert_eq!(d.init(), Ok(()));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_wrong_id_is_refused_and_nothing_is_configured() {
        // A BMP388's id register is at 0x00; at 0x01 it reads something else.
        let mut d = Driver::new(TraceI2c::new("> R 0x01 -> 0x00\n", 0x47), 0x47, SensorId(0));
        assert_eq!(
            d.init(),
            Err(DriverError::WhoAmI {
                expected: CHIP_ID_BMP581,
                got: 0x00
            })
        );
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::NotInitialized));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn an_unloaded_nvm_waits_for_the_next_init() {
        let trace = "> R 0x01 -> 0x50\n> R 0x28 -> 0x00\n> R 0x01 -> 0x50\n> R 0x28 -> 0x06\n";
        let mut d = Driver::new(TraceI2c::new(trace, 0x47), 0x47, SensorId(0));
        assert_eq!(d.init(), Err(DriverError::DataNotReady));
        // NVM error: still not configured.
        assert_eq!(d.init(), Err(DriverError::DataNotReady));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_running_chip_goes_to_standby_before_it_is_configured() {
        let trace = format!(
            "> R 0x01 -> 0x50\n> R 0x28 -> 0x02\n> R 0x37 -> 0xBD\n> W 0x37 0xBC\n{}",
            boot(0x50)
        );
        let mut d = Driver::new(TraceI2c::new(&trace, 0x47), 0x47, SensorId(0));
        assert_eq!(d.init(), Err(DriverError::DataNotReady));
        assert_eq!(d.init(), Ok(()));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn no_new_sample_is_not_a_sample() {
        let trace = format!("{}> R 0x27 -> 0x00\n", boot(0x50));
        let mut d = Driver::new(TraceI2c::new(&trace, 0x47), 0x47, SensorId(0));
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(d.release().finish(), Ok(()));
    }
}
