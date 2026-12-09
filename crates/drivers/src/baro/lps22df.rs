// SPDX-License-Identifier: BSD-3-Clause
//! STMicroelectronics LPS22DF barometer over SPI.
//!
//! Written from ST's datasheet DS13316 Rev 3 (April 2025) alone: the
//! register map (its table 16), the register descriptions (section 9) and
//! the SPI protocol (section 6.2). No vendor or third-party driver code
//! was read (clean room; reading log in `docs/clean-room-policy.md`). Not
//! run on a board yet (ADR-0059 stage K3).
//!
//! Not the LPS22HB's register map, though the two share the result block:
//! `WHO_AM_I` (0x0F) is 0xB4; `CTRL_REG1` (0x10) holds the rate in
//! `ODR[3:0]` (bits 6..3) and the averaging in `AVG[2:0]` (bits 2..0);
//! `CTRL_REG2` (0x11) the low-pass filter, block data update and reset;
//! `CTRL_REG3` (0x12) the address increment (`IF_ADD_INC`, bit 0, on at
//! reset); `IF_CTRL` (0x0E) turns the I2C and I3C interfaces off
//! (`I2C_I3C_DIS`, bit 6), as the datasheet asks on a chip read over SPI.
//! `STATUS` is at 0x27 (`P_DA` bit 0), then the pressure (24 bit, two's
//! complement, 4096 LSB per hPa) and the temperature (16 bit, two's
//! complement, 100 LSB per °C).
//!
//! SPI: the first byte is the register with bit 7 set for a read; with
//! `IF_ADD_INC` a burst reads the following registers. Modes 0 and 3; at
//! most 10 MHz, 8 MHz recommended up to 50 Hz (the board file's rate).
//!
//! Configuration: continuous at 50 Hz with 32 samples averaged (the
//! datasheet's power table allows up to 128 at 50 Hz), the low-pass filter
//! on at ODR/9, block data update on. With block data update the
//! datasheet asks that `PRESS_OUT_H` (0x2A) be the last register read, so
//! a sample is two bursts: the temperature (0x2B, 0x2C), then the status
//! and the pressure (0x27..0x2A). No new pressure is not a sample. No
//! software reset: every register used is written, then the two control
//! registers are read back.

use core_types::{BaroSample, SensorId, Timestamp};
use oxi_hal::spi::{Operation, SpiDevice};

use crate::DriverError;
use crate::baro::{Baro, BaroCaps, sign_extend};

/// `WHO_AM_I` register.
pub const WHO_AM_I: u8 = 0x0F;
/// Expected `WHO_AM_I`.
pub const WHO_AM_I_VALUE: u8 = 0xB4;

/// Read flag in the first SPI byte.
const READ: u8 = 0x80;
const IF_CTRL: u8 = 0x0E;
const CTRL_REG1: u8 = 0x10;
const CTRL_REG2: u8 = 0x11;
const CTRL_REG3: u8 = 0x12;
const STATUS: u8 = 0x27;
const TEMP_OUT_L: u8 = 0x2B;

/// `IF_CTRL`: `I2C_I3C_DIS` (bit 6), the rest at reset.
const IF_SPI_ONLY: u8 = 0x40;
/// `CTRL_REG1`: `ODR` 0101 (50 Hz) in bits 6..3, `AVG` 011 (32).
const RATE_50HZ_AVG32: u8 = 0b0101 << 3 | 0b011;
/// `CTRL_REG2`: `LFPF_CFG` (bit 5, ODR/9), `EN_LPFP` (bit 4), `BDU` (bit 3).
const FILTER_BDU: u8 = 0x20 | 0x10 | 0x08;
/// `CTRL_REG3`: `IF_ADD_INC` (bit 0), as at reset.
const ADD_INC: u8 = 0x01;
/// `STATUS`: new pressure (`P_DA`).
const P_DA: u8 = 0x01;

const LSB_PER_HPA: f32 = 4096.0;
const LSB_PER_DEG_C: f32 = 100.0;
const RATE_HZ: f32 = 50.0;

/// LPS22DF on SPI.
pub struct Driver<B> {
    bus: B,
    sensor: SensorId,
    ready: bool,
}

impl<B: SpiDevice> Driver<B> {
    /// Creates the driver; does not touch the bus.
    pub fn new(bus: B, sensor: SensorId) -> Self {
        Self {
            bus,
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
            .transaction(&mut [Operation::Write(&[reg | READ]), Operation::Read(buf)])
            .map_err(DriverError::spi)
    }

    fn write_reg(&mut self, reg: u8, value: u8) -> Result<(), DriverError> {
        self.bus
            .transaction(&mut [Operation::Write(&[reg, value])])
            .map_err(DriverError::spi)
    }
}

impl<B: SpiDevice> Baro for Driver<B> {
    fn init(&mut self) -> Result<(), DriverError> {
        self.ready = false;
        let mut id = [0u8];
        self.read_regs(WHO_AM_I, &mut id)?;
        if id[0] != WHO_AM_I_VALUE {
            return Err(DriverError::WhoAmI {
                expected: WHO_AM_I_VALUE,
                got: id[0],
            });
        }
        self.write_reg(IF_CTRL, IF_SPI_ONLY)?;
        self.write_reg(CTRL_REG3, ADD_INC)?;
        self.write_reg(CTRL_REG2, FILTER_BDU)?;
        self.write_reg(CTRL_REG1, RATE_50HZ_AVG32)?;
        let mut kept = [0u8; 2];
        self.read_regs(CTRL_REG1, &mut kept)?;
        for (reg, (want, got)) in [CTRL_REG1, CTRL_REG2]
            .into_iter()
            .zip([RATE_50HZ_AVG32, FILTER_BDU].into_iter().zip(kept))
        {
            if got != want {
                return Err(DriverError::ConfigNotKept { reg, got });
            }
        }
        self.ready = true;
        Ok(())
    }

    fn read(&mut self, t: Timestamp) -> Result<BaroSample, DriverError> {
        if !self.ready {
            return Err(DriverError::NotInitialized);
        }
        let mut temp = [0u8; 2];
        self.read_regs(TEMP_OUT_L, &mut temp)?;
        // Status, then the pressure, `PRESS_OUT_H` last.
        let mut p = [0u8; 4];
        self.read_regs(STATUS, &mut p)?;
        if p[0] & P_DA == 0 {
            return Err(DriverError::DataNotReady);
        }
        let raw = u32::from(p[1]) | u32::from(p[2]) << 8 | u32::from(p[3]) << 16;
        #[allow(clippy::cast_precision_loss, reason = "24-bit value fits f32")]
        let hpa = sign_extend(raw, 24) as f32 / LSB_PER_HPA;
        Ok(BaroSample {
            t,
            id: self.sensor,
            pressure_pa: hpa * 100.0,
            temp_c: f32::from(i16::from_le_bytes(temp)) / LSB_PER_DEG_C,
        })
    }

    fn caps(&self) -> BaroCaps {
        BaroCaps {
            sample_rate_hz: RATE_HZ,
        }
    }
}

#[cfg(test)]
mod tests {
    use oxi_hal::spi::ErrorKind;

    use super::*;
    use crate::trace::TraceSpi;

    const BOOT: &str = "\
> R 0x0F -> 0xB4         # WHO_AM_I
> W 0x0E 0x40            # IF_CTRL: I2C and I3C off
> W 0x12 0x01            # CTRL_REG3: address increment
> W 0x11 0x38            # CTRL_REG2: low-pass ODR/9, block data update
> W 0x10 0x2B            # CTRL_REG1: 50 Hz, 32 averaged
> R 0x10 -> 0x2B 0x38    # both kept
";

    fn driver(trace: &str) -> Driver<TraceSpi<'_>> {
        Driver::new(TraceSpi::new(trace, READ), SensorId(0))
    }

    #[test]
    fn the_start_identifies_the_chip_and_sets_50_hz() {
        let mut d = driver(BOOT);
        assert_eq!(d.init(), Ok(()));
        assert_eq!(d.caps().sample_rate_hz, 50.0);
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn an_lps22hb_is_not_taken_for_an_lps22df() {
        let mut d = driver("> R 0x0F -> 0xB1\n");
        assert_eq!(
            d.init(),
            Err(DriverError::WhoAmI {
                expected: 0xB4,
                got: 0xB1
            })
        );
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_rate_not_kept_is_reported() {
        let t = BOOT.replace("-> 0x2B 0x38", "-> 0x00 0x38");
        let mut d = driver(&t);
        assert_eq!(
            d.init(),
            Err(DriverError::ConfigNotKept {
                reg: 0x10,
                got: 0x00
            })
        );
    }

    #[test]
    fn a_sample_is_scaled_with_the_datasheet_sensitivities() {
        // 1013.25 hPa = 4_150_272 LSB = 0x3F_5400; 25.00 °C = 2500 = 0x09C4.
        let t = format!(
            "{BOOT}> R 0x2B -> 0xC4 0x09
> R 0x27 -> 0x01 0x00 0x54 0x3F
"
        );
        let mut d = driver(&t);
        d.init().unwrap();
        let s = d.read(Timestamp::from_micros(7)).unwrap();
        assert!((s.pressure_pa - 101_325.0).abs() < 0.01);
        assert!((s.temp_c - 25.0).abs() < 1e-4);
        assert_eq!(s.t, Timestamp::from_micros(7));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_negative_temperature_keeps_its_sign() {
        // -10.5 °C = -1050 = 0xFBE6.
        let t = format!(
            "{BOOT}> R 0x2B -> 0xE6 0xFB
> R 0x27 -> 0x01 0x00 0x54 0x3F
"
        );
        let mut d = driver(&t);
        d.init().unwrap();
        let s = d.read(Timestamp::from_micros(0)).unwrap();
        assert!((s.temp_c + 10.5).abs() < 1e-4);
    }

    #[test]
    fn no_new_pressure_is_not_a_sample() {
        let t = format!(
            "{BOOT}> R 0x2B -> 0xC4 0x09
> R 0x27 -> 0x02 0x00 0x54 0x3F
"
        );
        let mut d = driver(&t);
        d.init().unwrap();
        assert_eq!(
            d.read(Timestamp::from_micros(0)),
            Err(DriverError::DataNotReady)
        );
    }

    #[test]
    fn no_read_before_the_start() {
        let mut d = driver("");
        assert_eq!(
            d.read(Timestamp::from_micros(0)),
            Err(DriverError::NotInitialized)
        );
    }

    #[test]
    fn a_bus_error_is_reported_not_hidden() {
        let mut d = driver("> R 0x0E -> 0xB4\n");
        assert_eq!(d.init(), Err(DriverError::Spi(ErrorKind::Other)));
    }
}
