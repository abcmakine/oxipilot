// SPDX-License-Identifier: BSD-3-Clause
//! STMicroelectronics LPS22HB, LPS33HW and LPS25H barometers over I2C.
//!
//! Written from the ST datasheets (LPS22HB DocID027083, LPS33HW
//! DocID030162, LPS25H DocID023722) and PX4's drivers of the three chips
//! (BSD-3-Clause, read for facts only: registers, id values, scales). No
//! code was taken (clean room; reading log in `docs/temiz-oda-politikasi.md`).
//!
//! The three chips put their results at the same place: `STATUS` at 0x27,
//! then pressure (24 bit, two's complement, 4096 LSB per hPa) and
//! temperature (16 bit, two's complement) from 0x28. They differ in the
//! control registers, the meaning of the status bits and the temperature
//! scale, which is what a [`Model`] holds:
//!
//! | | LPS22HB, LPS33HW | LPS25H |
//! |---|---|---|
//! | `WHO_AM_I` (0x0F) | 0xB1 (both) | 0xBD |
//! | rate set in | `CTRL_REG1` 0x10 | `CTRL_REG1` 0x20, with power-on bit 7 |
//! | pressure ready | `STATUS` bit 0 | `STATUS` bit 1 |
//! | temperature | 100 LSB/°C | 42.5 °C + raw / 480 |
//! | burst read | address increments by itself (`IF_ADD_INC`) | address bit 7 set |
//!
//! The LPS22HB and the LPS33HW (its waterproof sibling) answer with the
//! same id, so neither can tell the other apart; the board file says which
//! one is fitted.
//!
//! Configuration: continuous mode, block data update (the result bytes of
//! one sample are not mixed with the next). LPS22HB/LPS33HW at 50 Hz with
//! the low-pass filter on (bandwidth ODR/9); LPS25H at 25 Hz, its highest
//! rate, with the averaging codes 01 in `RES_CONF` (pressure and
//! temperature), allowed at that rate. A read takes the status and the
//! five result bytes in one burst; no new pressure is not a sample. No
//! software reset: it needs a wait the I2C bus trait cannot give, and every
//! register used is written explicitly instead.
//!
//! Addresses: 0x5C with SA0 low, 0x5D with SA0 high (all three).

use core::marker::PhantomData;

use core_types::{BaroSample, SensorId, Timestamp};
use oxi_hal::i2c::I2c;

use crate::DriverError;
use crate::baro::{Baro, BaroCaps, sign_extend};

/// 7-bit addresses: SA0 low, SA0 high.
pub const ADDRESSES: [u8; 2] = [0x5C, 0x5D];
/// `WHO_AM_I` (all three chips).
pub const WHO_AM_I: u8 = 0x0F;
/// `STATUS`, followed by the pressure (3 bytes) and temperature (2 bytes).
pub const STATUS: u8 = 0x27;
/// Pressure scale: LSB per hPa.
const LSB_PER_HPA: f32 = 4096.0;

/// What differs between the chips of the family.
pub trait Model {
    /// Expected `WHO_AM_I`.
    const ID: u8;
    /// Register writes that start continuous measurement, in order.
    const SETUP: &'static [(u8, u8)];
    /// `STATUS` bit that says a new pressure is there.
    const PRESSURE_READY: u8;
    /// Register address byte that starts the burst read at `STATUS`.
    const BURST_FROM: u8;
    /// Output data rate, Hz.
    const RATE_HZ: f32;
    /// Temperature in °C from the raw two's complement value.
    fn temp_c(raw: i16) -> f32;
}

/// LPS22HB and LPS33HW: `CTRL_REG1`.
pub const CTRL_REG1_22: u8 = 0x10;
/// LPS22HB and LPS33HW: `CTRL_REG2` (`IF_ADD_INC` bit 4).
pub const CTRL_REG2_22: u8 = 0x11;
/// ODR 50 Hz (100 in bits 6..4), low-pass on (bit 3, ODR/9 with bit 2
/// clear), block data update (bit 1).
const CTRL1_22_50HZ: u8 = 0x4A;
/// `IF_ADD_INC` only (its reset value): burst reads walk the registers.
const CTRL2_22_INC: u8 = 0x10;

/// LPS25H: `RES_CONF` (averaging: temperature bits 1..0, pressure 3..2).
pub const RES_CONF_25: u8 = 0x10;
/// LPS25H: `CTRL_REG1`.
pub const CTRL_REG1_25: u8 = 0x20;
/// Averaging code 01 for both fields.
const RES_CONF_25_VALUE: u8 = 0x05;
/// Powered on (bit 7), ODR 25 Hz (100 in bits 6..4), block data update
/// (bit 2).
const CTRL1_25_25HZ: u8 = 0xC4;
/// LPS25H: register address bit that makes a burst read increment.
const AUTO_INCREMENT_25: u8 = 0x80;

/// LPS22HB.
pub struct Lps22hb;
/// LPS33HW (the LPS22HB's register map in a waterproof package).
pub struct Lps33hw;
/// LPS25H.
pub struct Lps25h;

impl Model for Lps22hb {
    const ID: u8 = 0xB1;
    const SETUP: &'static [(u8, u8)] =
        &[(CTRL_REG2_22, CTRL2_22_INC), (CTRL_REG1_22, CTRL1_22_50HZ)];
    const PRESSURE_READY: u8 = 0x01;
    const BURST_FROM: u8 = STATUS;
    const RATE_HZ: f32 = 50.0;
    fn temp_c(raw: i16) -> f32 {
        f32::from(raw) / 100.0
    }
}

impl Model for Lps33hw {
    const ID: u8 = Lps22hb::ID;
    const SETUP: &'static [(u8, u8)] = Lps22hb::SETUP;
    const PRESSURE_READY: u8 = Lps22hb::PRESSURE_READY;
    const BURST_FROM: u8 = Lps22hb::BURST_FROM;
    const RATE_HZ: f32 = Lps22hb::RATE_HZ;
    fn temp_c(raw: i16) -> f32 {
        Lps22hb::temp_c(raw)
    }
}

impl Model for Lps25h {
    const ID: u8 = 0xBD;
    const SETUP: &'static [(u8, u8)] = &[
        (RES_CONF_25, RES_CONF_25_VALUE),
        (CTRL_REG1_25, CTRL1_25_25HZ),
    ];
    const PRESSURE_READY: u8 = 0x02;
    const BURST_FROM: u8 = STATUS | AUTO_INCREMENT_25;
    const RATE_HZ: f32 = 25.0;
    fn temp_c(raw: i16) -> f32 {
        42.5 + f32::from(raw) / 480.0
    }
}

/// LPS22HB (`Driver::new(bus, addr, sensor)`).
pub mod lps22hb {
    /// The family driver for this chip.
    pub type Driver<B> = super::Lps<B, super::Lps22hb>;
}

/// LPS33HW (`Driver::new(bus, addr, sensor)`).
pub mod lps33hw {
    /// The family driver for this chip.
    pub type Driver<B> = super::Lps<B, super::Lps33hw>;
}

/// LPS25H (`Driver::new(bus, addr, sensor)`).
pub mod lps25h {
    /// The family driver for this chip.
    pub type Driver<B> = super::Lps<B, super::Lps25h>;
}

/// Pressure in Pa from the 24-bit result.
#[must_use]
pub fn pressure_pa(raw: u32) -> f32 {
    #[allow(clippy::cast_precision_loss, reason = "24-bit value, exact in f32")]
    let counts = sign_extend(raw, 24) as f32;
    counts / LSB_PER_HPA * 100.0
}

/// Driver for one chip of the family.
pub struct Lps<B, M> {
    bus: B,
    address: u8,
    sensor: SensorId,
    ready: bool,
    model: PhantomData<M>,
}

impl<B: I2c, M: Model> Lps<B, M> {
    /// Creates the driver for the chip at `address`; does not touch the
    /// bus.
    pub fn new(bus: B, address: u8, sensor: SensorId) -> Self {
        Self {
            bus,
            address,
            sensor,
            ready: false,
            model: PhantomData,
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
}

impl<B: I2c, M: Model> Baro for Lps<B, M> {
    fn init(&mut self) -> Result<(), DriverError> {
        self.ready = false;
        let mut id = [0u8];
        self.read_regs(WHO_AM_I, &mut id)?;
        if id[0] != M::ID {
            return Err(DriverError::WhoAmI {
                expected: M::ID,
                got: id[0],
            });
        }
        for &(reg, value) in M::SETUP {
            self.bus
                .write(self.address, &[reg, value])
                .map_err(DriverError::i2c)?;
        }
        self.ready = true;
        Ok(())
    }

    fn read(&mut self, t: Timestamp) -> Result<BaroSample, DriverError> {
        if !self.ready {
            return Err(DriverError::NotInitialized);
        }
        let mut b = [0u8; 6];
        self.read_regs(M::BURST_FROM, &mut b)?;
        if b[0] & M::PRESSURE_READY == 0 {
            return Err(DriverError::DataNotReady);
        }
        let raw_p = u32::from(b[1]) | (u32::from(b[2]) << 8) | (u32::from(b[3]) << 16);
        let raw_t = i16::from_le_bytes([b[4], b[5]]);
        Ok(BaroSample {
            t,
            id: self.sensor,
            pressure_pa: pressure_pa(raw_p),
            temp_c: M::temp_c(raw_t),
        })
    }

    fn caps(&self) -> BaroCaps {
        BaroCaps {
            sample_rate_hz: M::RATE_HZ,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::trace::TraceI2c;

    const BOOT_22: &str = "> R 0x0F -> 0xB1\n> W 0x11 0x10\n> W 0x10 0x4A\n";
    const BOOT_25: &str = "> R 0x0F -> 0xBD\n> W 0x10 0x05\n> W 0x20 0xC4\n";

    #[test]
    fn pressure_is_4096_counts_per_hectopascal() {
        // 0x3FF58D = 4191629 counts = 1023.347 hPa.
        assert!((pressure_pa(0x3F_F58D) - 102_334.7).abs() < 0.05);
        // A negative result (two's complement) stays negative, not huge.
        assert!(pressure_pa(0xFF_F000) < 0.0);
    }

    #[test]
    fn temperature_scales_follow_each_datasheet() {
        assert!((Lps22hb::temp_c(2512) - 25.12).abs() < 1e-4);
        assert!((Lps22hb::temp_c(-1000) + 10.0).abs() < 1e-4);
        // LPS25H: 42.5 °C at raw 0, 480 LSB per °C.
        assert!((Lps25h::temp_c(0) - 42.5).abs() < 1e-4);
        assert!((Lps25h::temp_c(-8400) - 25.0).abs() < 1e-4);
    }

    #[test]
    fn lps22hb_boots_and_reads_a_sample() {
        // STATUS P_DA | T_DA, pressure 0x3FF58D, temperature 2512 (0x09D0).
        let trace = format!("{BOOT_22}> R 0x27 -> 0x03 0x8D 0xF5 0x3F 0xD0 0x09\n");
        let mut d = lps22hb::Driver::new(TraceI2c::new(&trace, 0x5C), 0x5C, SensorId(2));
        d.init().unwrap();
        let s = d.read(Timestamp::from_micros(9)).unwrap();
        assert!(
            (s.pressure_pa - 102_334.7).abs() < 0.05,
            "{}",
            s.pressure_pa
        );
        assert!((s.temp_c - 25.12).abs() < 1e-4);
        assert_eq!((s.id, s.t), (SensorId(2), Timestamp::from_micros(9)));
        assert_eq!(d.caps().sample_rate_hz, 50.0);
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn lps33hw_uses_the_same_registers() {
        let trace = format!("{BOOT_22}> R 0x27 -> 0x01 0x8D 0xF5 0x3F 0xD0 0x09\n");
        let mut d = lps33hw::Driver::new(TraceI2c::new(&trace, 0x5D), 0x5D, SensorId(0));
        d.init().unwrap();
        assert!(d.read(Timestamp::ZERO).is_ok());
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn lps25h_powers_on_and_reads_with_the_increment_bit() {
        // STATUS P_DA (bit 1), temperature -8400 (0xDF30) = 25 °C.
        let trace = format!("{BOOT_25}> R 0xA7 -> 0x02 0x8D 0xF5 0x3F 0x30 0xDF\n");
        let mut d = lps25h::Driver::new(TraceI2c::new(&trace, 0x5C), 0x5C, SensorId(0));
        d.init().unwrap();
        let s = d.read(Timestamp::ZERO).unwrap();
        assert!((s.pressure_pa - 102_334.7).abs() < 0.05);
        assert!((s.temp_c - 25.0).abs() < 1e-4);
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_wrong_id_is_refused_and_nothing_is_configured() {
        // An LPS25H where an LPS22HB is expected, and the reverse.
        let mut d =
            lps22hb::Driver::new(TraceI2c::new("> R 0x0F -> 0xBD\n", 0x5C), 0x5C, SensorId(0));
        assert_eq!(
            d.init(),
            Err(DriverError::WhoAmI {
                expected: 0xB1,
                got: 0xBD
            })
        );
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::NotInitialized));
        assert_eq!(d.release().finish(), Ok(()));
        let mut d =
            lps25h::Driver::new(TraceI2c::new("> R 0x0F -> 0xB1\n", 0x5C), 0x5C, SensorId(0));
        assert!(matches!(
            d.init(),
            Err(DriverError::WhoAmI { got: 0xB1, .. })
        ));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn no_new_pressure_is_not_a_sample() {
        // LPS22HB: only T_DA. LPS25H: only its T_DA (bit 0).
        let trace = format!("{BOOT_22}> R 0x27 -> 0x02 0x8D 0xF5 0x3F 0xD0 0x09\n");
        let mut d = lps22hb::Driver::new(TraceI2c::new(&trace, 0x5C), 0x5C, SensorId(0));
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(d.release().finish(), Ok(()));
        let trace = format!("{BOOT_25}> R 0xA7 -> 0x01 0x8D 0xF5 0x3F 0x30 0xDF\n");
        let mut d = lps25h::Driver::new(TraceI2c::new(&trace, 0x5C), 0x5C, SensorId(0));
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(d.release().finish(), Ok(()));
    }
}
