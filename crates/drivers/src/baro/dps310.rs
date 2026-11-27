// SPDX-License-Identifier: BSD-3-Clause
//! Infineon DPS310 barometer over I2C.
//!
//! Written from the public datasheet; no vendor or third-party driver code
//! was used (clean room).
//!
//! Configuration: background mode, pressure 32 Hz with 8x oversampling,
//! temperature 32 Hz with 1x oversampling (32 x 14.8 ms + 32 x 3.6 ms stays
//! under the 1 s per-second budget, so no result shift is needed).
//! Temperature uses the sensor the calibration coefficients were made with
//! (`COEF_SRCE`).
//!
//! Not handled: the temperature-reading erratum some early parts have
//! (needs a vendor register sequence; to be checked on hardware).

use core_types::{BaroSample, SensorId, Timestamp};
use oxi_hal::i2c::I2c;

use crate::DriverError;
use crate::baro::{Baro, BaroCaps, sign_extend};

/// Pressure result, 3 bytes (`PSR_B2..B0`); temperature follows.
pub const PSR_B2: u8 = 0x00;
/// `PRS_CFG`: rate [6:4], oversampling [3:0].
pub const PRS_CFG: u8 = 0x06;
/// `TMP_CFG`: source [7], rate [6:4], oversampling [2:0].
pub const TMP_CFG: u8 = 0x07;
/// `MEAS_CFG`: ready flags [7:4], measurement control [2:0].
pub const MEAS_CFG: u8 = 0x08;
/// `CFG_REG`: result shifts, FIFO, interrupts.
pub const CFG_REG: u8 = 0x09;
/// `PRODUCT_ID`.
pub const PRODUCT_ID: u8 = 0x0D;
/// Expected product and revision id.
pub const PRODUCT_ID_VALUE: u8 = 0x10;
/// First of 18 calibration coefficient bytes.
pub const COEF: u8 = 0x10;
/// `COEF_SRCE`; bit 7 = temperature sensor used for calibration.
pub const COEF_SRCE: u8 = 0x28;

/// 32 Hz (101) | 8x (0011).
const PRS_32HZ_8X: u8 = 0x53;
/// 32 Hz (101) | 1x (000); source bit OR-ed in.
const TMP_32HZ_1X: u8 = 0x50;
/// Continuous pressure and temperature.
const MEAS_CONTINUOUS: u8 = 0x07;
/// Infineon's workaround for chips with a faulty fuse bit, whose
/// temperature reads wrong (e.g. 3 C in a 25 C room on a GEPRC F405):
/// writes to undocumented registers, applied by Infineon's own library and
/// harmless on correct chips. Public vendor knowledge (see the reading log
/// in `docs/temiz-oda-politikasi.md`).
const TEMP_FIX: [(u8, u8); 5] = [
    (0x0E, 0xA5),
    (0x0F, 0x96),
    (0x62, 0x02),
    (0x0E, 0x00),
    (0x0F, 0x00),
];
/// Idle (no measurement); the workaround is written in this state.
const MEAS_IDLE: u8 = 0x00;
const COEF_READY: u8 = 0x80;
const SENSOR_READY: u8 = 0x40;
const TMP_READY: u8 = 0x20;
const PRS_READY: u8 = 0x10;
/// Compensation scale factors for 8x (pressure) and 1x (temperature).
const KP_8X: f32 = 7_864_320.0;
const KT_1X: f32 = 524_288.0;

/// Calibration coefficients (datasheet names).
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct Coefficients {
    /// Temperature offset.
    pub c0: f32,
    /// Temperature gain.
    pub c1: f32,
    /// Pressure terms.
    pub c00: f32,
    /// See datasheet.
    pub c10: f32,
    /// See datasheet.
    pub c01: f32,
    /// See datasheet.
    pub c11: f32,
    /// See datasheet.
    pub c20: f32,
    /// See datasheet.
    pub c21: f32,
    /// See datasheet.
    pub c30: f32,
}

impl Coefficients {
    /// Unpacks the 18 coefficient bytes (12/20/16-bit two's complement).
    #[must_use]
    pub fn from_bytes(b: &[u8; 18]) -> Self {
        let u = |i: usize| u32::from(b[i]);
        let s16 = |i: usize| f32::from(i16::from_be_bytes([b[i], b[i + 1]]));
        #[allow(clippy::cast_precision_loss, reason = "values fit 20 bits")]
        let f = |v: i32| v as f32;
        Self {
            c0: f(sign_extend((u(0) << 4) | (u(1) >> 4), 12)),
            c1: f(sign_extend(((u(1) & 0x0F) << 8) | u(2), 12)),
            c00: f(sign_extend((u(3) << 12) | (u(4) << 4) | (u(5) >> 4), 20)),
            c10: f(sign_extend(((u(5) & 0x0F) << 16) | (u(6) << 8) | u(7), 20)),
            c01: s16(8),
            c11: s16(10),
            c20: s16(12),
            c21: s16(14),
            c30: s16(16),
        }
    }

    /// Compensated `(pressure_pa, temp_c)` from raw 24-bit results.
    #[must_use]
    pub fn compensate(&self, raw_p: i32, raw_t: i32) -> (f32, f32) {
        #[allow(clippy::cast_precision_loss, reason = "24-bit raw values")]
        let (p, t) = (raw_p as f32 / KP_8X, raw_t as f32 / KT_1X);
        let pressure = self.c00
            + p * (self.c10 + p * (self.c20 + p * self.c30))
            + t * self.c01
            + t * p * (self.c11 + p * self.c21);
        let temp = self.c0 * 0.5 + self.c1 * t;
        (pressure, temp)
    }
}

/// DPS310 driver.
pub struct Driver<B> {
    bus: B,
    address: u8,
    sensor: SensorId,
    coef: Option<Coefficients>,
    temp_seen: bool,
}

impl<B: I2c> Driver<B> {
    /// Creates the driver for the chip at `address` (0x77 or 0x76); does
    /// not touch the bus.
    pub fn new(bus: B, address: u8, sensor: SensorId) -> Self {
        Self {
            bus,
            address,
            sensor,
            coef: None,
            temp_seen: false,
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

impl<B: I2c> Baro for Driver<B> {
    fn init(&mut self) -> Result<(), DriverError> {
        self.coef = None;
        self.temp_seen = false;
        let mut id = [0u8];
        self.read_regs(PRODUCT_ID, &mut id)?;
        if id[0] != PRODUCT_ID_VALUE {
            return Err(DriverError::WhoAmI {
                expected: PRODUCT_ID_VALUE,
                got: id[0],
            });
        }
        let mut meas = [0u8];
        self.read_regs(MEAS_CFG, &mut meas)?;
        if meas[0] & (COEF_READY | SENSOR_READY) != COEF_READY | SENSOR_READY {
            return Err(DriverError::DataNotReady);
        }
        let mut raw = [0u8; 18];
        self.read_regs(COEF, &mut raw)?;
        self.write_reg(MEAS_CFG, MEAS_IDLE)?;
        for (reg, value) in TEMP_FIX {
            self.write_reg(reg, value)?;
        }
        // The sensor choice is read after the workaround, as Infineon does.
        let mut src = [0u8];
        self.read_regs(COEF_SRCE, &mut src)?;
        self.write_reg(PRS_CFG, PRS_32HZ_8X)?;
        self.write_reg(TMP_CFG, TMP_32HZ_1X | (src[0] & 0x80))?;
        self.write_reg(CFG_REG, 0)?;
        self.write_reg(MEAS_CFG, MEAS_CONTINUOUS)?;
        self.coef = Some(Coefficients::from_bytes(&raw));
        Ok(())
    }

    fn read(&mut self, t: Timestamp) -> Result<BaroSample, DriverError> {
        let Some(coef) = self.coef else {
            return Err(DriverError::NotInitialized);
        };
        let mut meas = [0u8];
        self.read_regs(MEAS_CFG, &mut meas)?;
        self.temp_seen |= meas[0] & TMP_READY != 0;
        if meas[0] & PRS_READY == 0 || !self.temp_seen {
            return Err(DriverError::DataNotReady);
        }
        let mut b = [0u8; 6];
        self.read_regs(PSR_B2, &mut b)?;
        let raw24 = |i: usize| {
            sign_extend(
                (u32::from(b[i]) << 16) | (u32::from(b[i + 1]) << 8) | u32::from(b[i + 2]),
                24,
            )
        };
        let (pressure_pa, temp_c) = coef.compensate(raw24(0), raw24(3));
        Ok(BaroSample {
            t,
            id: self.sensor,
            pressure_pa,
            temp_c,
        })
    }

    fn caps(&self) -> BaroCaps {
        BaroCaps {
            sample_rate_hz: 32.0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::trace::TraceI2c;

    #[test]
    fn coefficients_are_unpacked_with_sign() {
        // c0 = -2 (0xFFE), c1 = 0x123, c00 = -1 (0xFFFFF), c10 = 0x54321,
        // c01..c30 = 1, -1, 2, -2, 3.
        let b = [
            0xFF, 0xE1, 0x23, 0xFF, 0xFF, 0xF5, 0x43, 0x21, 0x00, 0x01, 0xFF, 0xFF, 0x00, 0x02,
            0xFF, 0xFE, 0x00, 0x03,
        ];
        let c = Coefficients::from_bytes(&b);
        assert_eq!((c.c0, c.c1), (-2.0, 291.0));
        assert_eq!((c.c00, c.c10), (-1.0, 344_865.0));
        assert_eq!(
            (c.c01, c.c11, c.c20, c.c21, c.c30),
            (1.0, -1.0, 2.0, -2.0, 3.0)
        );
    }

    #[test]
    fn compensation_is_the_datasheet_polynomial() {
        let c = Coefficients {
            c0: 400.0,
            c1: -260.0,
            c00: 100_000.0,
            c10: -50_000.0,
            ..Coefficients::default()
        };
        // raw_p / kP = 0.1, raw_t / kT = 0.5
        let (p, t) = c.compensate(786_432, 262_144);
        assert!((p - 95_000.0).abs() < 0.1, "{p}");
        assert!((t - 70.0).abs() < 1e-3, "{t}");
    }

    // c0 = 0x190 = 400, c1 = 0xFEF = -17, c00 = 0x186A0 = 100000.
    const BOOT: &str = "> R 0x0D -> 0x10
> R 0x08 -> 0xC0
> R 0x10 -> 0x19 0x0F 0xEF 0x18 0x6A 0x00 0 0 0 0 0 0 0 0 0 0 0 0
> W 0x08 0x00
> W 0x0E 0xA5
> W 0x0F 0x96
> W 0x62 0x02
> W 0x0E 0x00
> W 0x0F 0x00
> R 0x28 -> 0x80
> W 0x06 0x53
> W 0x07 0xD0
> W 0x09 0x00
> W 0x08 0x07
";

    #[test]
    fn boot_applies_the_temperature_fix_and_uses_the_calibrated_sensor() {
        let mut d = Driver::new(TraceI2c::new(BOOT, 0x77), 0x77, SensorId(0));
        assert_eq!(d.init(), Ok(()));
        assert_eq!(d.release().finish(), Ok(()));
    }

    /// The GEPRC F405's chip (bench GP15): `COEF_SRCE` reads 0x2E, so the
    /// internal sensor is selected (`TMP_CFG` 0x50, reserved bits not
    /// copied). Coefficients and raw values are the ones `baro::spl`'s
    /// tests evaluated in double precision: raw P -2100000 (0xDFF4E0),
    /// raw T 154700 give 93556.41 Pa and 24.987556 C; raw T -154700
    /// (0xFDA3B4, sign extended) gives 179.012444 C.
    #[test]
    fn coefficient_source_0x2e_selects_the_internal_sensor_and_compensates() {
        let boot = "> R 0x0D -> 0x10
> R 0x08 -> 0xC0
> R 0x10 -> 0x0C 0xCE 0xFB 0x13 0xA8 0x0F 0x28 0xAD 0xF4 0x3C 0x04 0xD2 0xD8 0x81 0x00 0x99 0xFA 0x1D
> W 0x08 0x00
> W 0x0E 0xA5
> W 0x0F 0x96
> W 0x62 0x02
> W 0x0E 0x00
> W 0x0F 0x00
> R 0x28 -> 0x2E
> W 0x06 0x53
> W 0x07 0x50
> W 0x09 0x00
> W 0x08 0x07
";
        let trace = format!(
            "{boot}> R 0x08 -> 0xF7\n> R 0x00 -> 0xDF 0xF4 0xE0 0x02 0x5C 0x4C\n\
             > R 0x08 -> 0xF7\n> R 0x00 -> 0xDF 0xF4 0xE0 0xFD 0xA3 0xB4\n"
        );
        let mut d = Driver::new(TraceI2c::new(&trace, 0x76), 0x76, SensorId(0));
        d.init().unwrap();
        let s = d.read(Timestamp::ZERO).unwrap();
        assert!((s.temp_c - 24.987_556).abs() < 1e-3, "{}", s.temp_c);
        assert!((s.pressure_pa - 93_556.41).abs() < 0.5, "{}", s.pressure_pa);
        let s = d.read(Timestamp::ZERO).unwrap();
        assert!((s.temp_c - 179.012_44).abs() < 1e-3, "{}", s.temp_c);
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn booting_chip_is_retried_not_misconfigured() {
        let trace = "> R 0x0D -> 0x10\n> R 0x08 -> 0x40\n";
        let mut d = Driver::new(TraceI2c::new(trace, 0x77), 0x77, SensorId(0));
        assert_eq!(d.init(), Err(DriverError::DataNotReady));
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::NotInitialized));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn pressure_waits_for_a_first_temperature() {
        let trace = format!("{BOOT}> R 0x08 -> 0x17\n> R 0x08 -> 0x37\n> R 0x00 -> 0 0 0 0 0 0\n");
        let mut d = Driver::new(TraceI2c::new(&trace, 0x77), 0x77, SensorId(2));
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        let s = d.read(Timestamp::from_micros(9)).unwrap();
        assert!((s.pressure_pa - 100_000.0).abs() < 0.1);
        assert!((s.temp_c - 200.0).abs() < 1e-3);
        assert_eq!(s.id, SensorId(2));
        assert_eq!(d.release().finish(), Ok(()));
    }
}
