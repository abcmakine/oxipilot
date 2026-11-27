// SPDX-License-Identifier: BSD-3-Clause
//! Goertek SPL06-001 and SPA06-003, MaierTek MPC2520 and TCBP001TA
//! barometers over I2C: one register map, four chips.
//!
//! Written from the Goertek datasheets (SPL06-001, SPA06-003) and PX4's
//! `goertek/spl06`, `goertek/spa06`, `maiertek/mpc2520` and `tcbp001ta`
//! drivers (BSD-3-Clause, read for facts only: ids, registers, the
//! coefficient layout, the scale factors). No code was taken (clean room;
//! reading log in `docs/temiz-oda-politikasi.md`).
//!
//! All four keep the register map the DPS310 has (pressure at 0x00,
//! temperature at 0x03, `PRS_CFG` 0x06, `TMP_CFG` 0x07, `MEAS_CFG` 0x08,
//! `CFG_REG` 0x09, id at 0x0D, coefficients from 0x10) and the same
//! compensation: raw values divided by the oversampling's scale factor,
//! then a polynomial in the coefficients `c0`, `c1` (12 bit), `c00`,
//! `c10` (20 bit), `c01`, `c11`, `c20`, `c21`, `c30` (16 bit). What a
//! [`Model`] holds:
//!
//! | | id (0x0D) | coefficients | `TMP_CFG` bit 7 (sensor) |
//! |---|---|---|---|
//! | SPL06-001 | 0x10 | 18 bytes | set (the datasheet's external sensor) |
//! | SPA06-003 | 0x11 | 21 bytes: adds `c31`, `c40` (12 bit) | clear |
//! | MPC2520 | product nibble (bits 3..0) 0 | 18 bytes | set |
//! | TCBP001TA | 0x10 | 18 bytes | from `COEF_SRCE` (0x28) bit 7 |
//!
//! The SPL06 and the TCBP001TA (and the DPS310) answer 0x10 alike; the
//! board file says which is fitted. The SPA06's two extra coefficients
//! extend the polynomial by one power of the scaled pressure in each
//! sum, as its datasheet writes it.
//!
//! Configuration: continuous mode, pressure at 32 Hz with 8x
//! oversampling, temperature at 32 Hz with 1x; no result shift (only
//! needed above 8x). A read checks `MEAS_CFG` first: no new pressure, or
//! no temperature seen yet since `init`, is not a sample. No software
//! reset: it needs a wait the I2C bus trait cannot give; every register
//! used is written explicitly instead.
//!
//! Addresses: 0x76 with SDO low, 0x77 with SDO high.

use core::marker::PhantomData;

use core_types::{BaroSample, SensorId, Timestamp};
use oxi_hal::i2c::I2c;

use crate::DriverError;
use crate::baro::{Baro, BaroCaps, sign_extend};

/// 7-bit addresses: SDO low, SDO high.
pub const ADDRESSES: [u8; 2] = [0x76, 0x77];
/// Pressure result, 3 bytes big endian; temperature follows.
pub const PSR_B2: u8 = 0x00;
/// `PRS_CFG`: rate [6:4], oversampling [3:0].
pub const PRS_CFG: u8 = 0x06;
/// `TMP_CFG`: sensor [7], rate [6:4], oversampling [2:0].
pub const TMP_CFG: u8 = 0x07;
/// `MEAS_CFG`: ready flags [7:4], measurement control [2:0].
pub const MEAS_CFG: u8 = 0x08;
/// `CFG_REG`: result shifts [3:2], FIFO, interrupts.
pub const CFG_REG: u8 = 0x09;
/// Product and revision id.
pub const ID: u8 = 0x0D;
/// First coefficient byte.
pub const COEF: u8 = 0x10;
/// `COEF_SRCE` (TCBP001TA): bit 7 = the sensor the coefficients were made with.
pub const COEF_SRCE: u8 = 0x28;
/// Longest coefficient block (SPA06).
pub const COEF_MAX: usize = 21;

const COEF_READY: u8 = 0x80;
const SENSOR_READY: u8 = 0x40;
const TMP_READY: u8 = 0x20;
const PRS_READY: u8 = 0x10;
/// 32 Hz (101), 8x (0011).
const PRS_32HZ_8X: u8 = 0x53;
/// 32 Hz (101), 1x (000).
const TMP_32HZ_1X: u8 = 0x50;
/// Sensor bit of `TMP_CFG`.
const TMP_EXT: u8 = 0x80;
/// Continuous pressure and temperature.
const MEAS_CONTINUOUS: u8 = 0x07;
/// Scale factor at 8x oversampling.
const K_8X: f32 = 7_864_320.0;
/// Scale factor at 1x oversampling.
const K_1X: f32 = 524_288.0;

/// Which temperature sensor `TMP_CFG` bit 7 selects.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum TempSensor {
    /// Bit 7 set.
    External,
    /// Bit 7 clear.
    Internal,
    /// Bit 7 copied from `COEF_SRCE` bit 7.
    FromCoefSource,
}

/// What differs between the chips of the family.
pub trait Model {
    /// Value to report as expected when the id does not match.
    const ID: u8;
    /// Whether `id` is this chip.
    fn is_id(id: u8) -> bool {
        id == Self::ID
    }
    /// Coefficient bytes: 18, or 21 with `c31` and `c40`.
    const COEF_LEN: usize;
    /// `TMP_CFG` bit 7.
    const TEMP_SENSOR: TempSensor;
}

/// SPL06-001.
pub struct Spl06;
/// SPA06-003.
pub struct Spa06;
/// MPC2520.
pub struct Mpc2520;
/// TCBP001TA.
pub struct Tcbp001ta;

impl Model for Spl06 {
    const ID: u8 = 0x10;
    const COEF_LEN: usize = 18;
    const TEMP_SENSOR: TempSensor = TempSensor::External;
}

impl Model for Spa06 {
    const ID: u8 = 0x11;
    const COEF_LEN: usize = 21;
    const TEMP_SENSOR: TempSensor = TempSensor::Internal;
}

impl Model for Mpc2520 {
    const ID: u8 = 0x10;
    /// Product id (low nibble) 0, any revision; an all-zero read is a
    /// dead bus, not a chip.
    fn is_id(id: u8) -> bool {
        id & 0x0F == 0 && id != 0
    }
    const COEF_LEN: usize = 18;
    const TEMP_SENSOR: TempSensor = TempSensor::External;
}

impl Model for Tcbp001ta {
    const ID: u8 = 0x10;
    const COEF_LEN: usize = 18;
    const TEMP_SENSOR: TempSensor = TempSensor::FromCoefSource;
}

/// SPL06-001 (`Driver::new(bus, addr, sensor)`).
pub mod spl06 {
    /// The family driver for this chip.
    pub type Driver<B> = super::Spl<B, super::Spl06>;
}

/// SPA06-003 (`Driver::new(bus, addr, sensor)`).
pub mod spa06 {
    /// The family driver for this chip.
    pub type Driver<B> = super::Spl<B, super::Spa06>;
}

/// MPC2520 (`Driver::new(bus, addr, sensor)`).
pub mod mpc2520 {
    /// The family driver for this chip.
    pub type Driver<B> = super::Spl<B, super::Mpc2520>;
}

/// TCBP001TA (`Driver::new(bus, addr, sensor)`).
pub mod tcbp001ta {
    /// The family driver for this chip.
    pub type Driver<B> = super::Spl<B, super::Tcbp001ta>;
}

/// Calibration coefficients, sign-extended.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
#[allow(missing_docs, reason = "datasheet names")]
pub struct Coefficients {
    pub c0: i32,
    pub c1: i32,
    pub c00: i32,
    pub c10: i32,
    pub c01: i32,
    pub c11: i32,
    pub c20: i32,
    pub c21: i32,
    pub c30: i32,
    /// SPA06 only; 0 for the others.
    pub c31: i32,
    /// SPA06 only; 0 for the others.
    pub c40: i32,
}

impl Coefficients {
    /// Unpacks the coefficient block; bytes past `len` (18 or 21) are not
    /// read and `c31`, `c40` stay 0 for an 18-byte block.
    #[must_use]
    pub fn from_bytes(b: &[u8; COEF_MAX], len: usize) -> Self {
        let u = |i: usize| u32::from(b[i]);
        let s16 = |i: usize| i32::from(i16::from_be_bytes([b[i], b[i + 1]]));
        let mut c = Self {
            c0: sign_extend((u(0) << 4) | (u(1) >> 4), 12),
            c1: sign_extend(((u(1) & 0x0F) << 8) | u(2), 12),
            c00: sign_extend((u(3) << 12) | (u(4) << 4) | (u(5) >> 4), 20),
            c10: sign_extend(((u(5) & 0x0F) << 16) | (u(6) << 8) | u(7), 20),
            c01: s16(8),
            c11: s16(10),
            c20: s16(12),
            c21: s16(14),
            c30: s16(16),
            c31: 0,
            c40: 0,
        };
        if len >= COEF_MAX {
            c.c31 = sign_extend((u(18) << 4) | (u(19) >> 4), 12);
            c.c40 = sign_extend(((u(19) & 0x0F) << 8) | u(20), 12);
        }
        c
    }

    /// `(pressure_pa, temp_c)` from the raw results (pressure at 8x,
    /// temperature at 1x oversampling).
    #[must_use]
    pub fn compensate(&self, raw_p: i32, raw_t: i32) -> (f32, f32) {
        #[allow(
            clippy::cast_precision_loss,
            reason = "24-bit raw values and 20-bit coefficients"
        )]
        let f = |v: i32| v as f32;
        let ps = f(raw_p) / K_8X;
        let ts = f(raw_t) / K_1X;
        let temp = f(self.c0) * 0.5 + f(self.c1) * ts;
        let p_sum = f(self.c10) + ps * (f(self.c20) + ps * (f(self.c30) + ps * f(self.c40)));
        let pt_sum = f(self.c11) + ps * (f(self.c21) + ps * f(self.c31));
        let pressure = f(self.c00) + ps * p_sum + ts * f(self.c01) + ts * ps * pt_sum;
        (pressure, temp)
    }
}

/// Driver for one chip of the family.
pub struct Spl<B, M> {
    bus: B,
    address: u8,
    sensor: SensorId,
    coef: Option<Coefficients>,
    temp_seen: bool,
    model: PhantomData<M>,
}

impl<B: I2c, M: Model> Spl<B, M> {
    /// Creates the driver for the chip at `address`; does not touch the
    /// bus.
    pub fn new(bus: B, address: u8, sensor: SensorId) -> Self {
        Self {
            bus,
            address,
            sensor,
            coef: None,
            temp_seen: false,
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

impl<B: I2c, M: Model> Baro for Spl<B, M> {
    fn init(&mut self) -> Result<(), DriverError> {
        self.coef = None;
        self.temp_seen = false;
        let id = self.read_reg(ID)?;
        if !M::is_id(id) {
            return Err(DriverError::WhoAmI {
                expected: M::ID,
                got: id,
            });
        }
        if self.read_reg(MEAS_CFG)? & (COEF_READY | SENSOR_READY) != COEF_READY | SENSOR_READY {
            return Err(DriverError::DataNotReady);
        }
        let len = M::COEF_LEN.min(COEF_MAX);
        let mut raw = [0u8; COEF_MAX];
        self.read_regs(COEF, &mut raw[..len])?;
        let sensor_bit = match M::TEMP_SENSOR {
            TempSensor::External => TMP_EXT,
            TempSensor::Internal => 0,
            TempSensor::FromCoefSource => self.read_reg(COEF_SRCE)? & TMP_EXT,
        };
        self.write_reg(PRS_CFG, PRS_32HZ_8X)?;
        self.write_reg(TMP_CFG, TMP_32HZ_1X | sensor_bit)?;
        self.write_reg(CFG_REG, 0)?;
        self.write_reg(MEAS_CFG, MEAS_CONTINUOUS)?;
        self.coef = Some(Coefficients::from_bytes(&raw, len));
        Ok(())
    }

    fn read(&mut self, t: Timestamp) -> Result<BaroSample, DriverError> {
        let Some(coef) = self.coef else {
            return Err(DriverError::NotInitialized);
        };
        let meas = self.read_reg(MEAS_CFG)?;
        self.temp_seen |= meas & TMP_READY != 0;
        if meas & PRS_READY == 0 || !self.temp_seen {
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

    /// Test trimming values, within each field's width. The datasheets
    /// give the formulas but no worked example; the expected results are
    /// the formulas evaluated in double precision outside the crate
    /// (Python, 2026-11-27): raw P -2100000, raw T 154700 give 24.987556 °C
    /// and 93556.4134 Pa (SPL06 polynomial) or 93555.6070 Pa (SPA06,
    /// with c31 101 and c40 -47); raw P -1500000, raw T 120000 give
    /// 42.261841 °C and 89926.5094 Pa (SPL06) or 89926.2868 Pa (SPA06).
    const TRIM: Coefficients = Coefficients {
        c0: 204,
        c1: -261,
        c00: 80512,
        c10: -55123,
        c01: -3012,
        c11: 1234,
        c20: -10111,
        c21: 153,
        c30: -1507,
        c31: 101,
        c40: -47,
    };

    fn pack(c: &Coefficients) -> [u8; COEF_MAX] {
        #[allow(clippy::cast_sign_loss)]
        let u = |v: i32, bits: u32| (v as u32) & ((1 << bits) - 1);
        let (c0, c1) = (u(c.c0, 12), u(c.c1, 12));
        let (c00, c10) = (u(c.c00, 20), u(c.c10, 20));
        let (c31, c40) = (u(c.c31, 12), u(c.c40, 12));
        let b = |v: u32| u8::try_from(v & 0xFF).unwrap();
        let mut out = [
            b(c0 >> 4),
            b(((c0 & 0xF) << 4) | (c1 >> 8)),
            b(c1),
            b(c00 >> 12),
            b(c00 >> 4),
            b(((c00 & 0xF) << 4) | (c10 >> 16)),
            b(c10 >> 8),
            b(c10),
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            b(c31 >> 4),
            b(((c31 & 0xF) << 4) | (c40 >> 8)),
            b(c40),
        ];
        for (i, v) in [c.c01, c.c11, c.c20, c.c21, c.c30].iter().enumerate() {
            let w = i16::try_from(*v).unwrap().to_be_bytes();
            out[8 + 2 * i] = w[0];
            out[9 + 2 * i] = w[1];
        }
        out
    }

    fn spl_trim() -> Coefficients {
        Coefficients {
            c31: 0,
            c40: 0,
            ..TRIM
        }
    }

    fn hex(bytes: &[u8]) -> String {
        bytes.iter().map(|b| format!(" 0x{b:02X}")).collect()
    }

    /// Boot of an 18-byte chip with `tmp_cfg` written.
    fn boot18(id: u8, tmp_cfg: u8, coef_srce: Option<u8>) -> String {
        let mut s = format!("> R 0x0D -> 0x{id:02X}\n> R 0x08 -> 0xC0\n> R 0x10 ->");
        s.push_str(&hex(&pack(&TRIM)[..18]));
        s.push('\n');
        if let Some(v) = coef_srce {
            s.push_str(&format!("> R 0x28 -> 0x{v:02X}\n"));
        }
        s.push_str(&format!(
            "> W 0x06 0x53\n> W 0x07 0x{tmp_cfg:02X}\n> W 0x09 0x00\n> W 0x08 0x07\n"
        ));
        s
    }

    /// MEAS_CFG with both ready flags, raw P -2100000, raw T 154700.
    const DATA: &str = "> R 0x08 -> 0xF7\n> R 0x00 -> 0xDF 0xF4 0xE0 0x02 0x5C 0x4C\n";

    #[test]
    fn coefficients_are_unpacked_with_sign() {
        let bytes = pack(&TRIM);
        assert_eq!(Coefficients::from_bytes(&bytes, 21), TRIM);
        assert_eq!(Coefficients::from_bytes(&bytes, 18), spl_trim());
    }

    #[test]
    fn compensation_matches_the_double_precision_reference() {
        let (p, t) = spl_trim().compensate(-2_100_000, 154_700);
        assert!((t - 24.987_556).abs() < 1e-3, "{t}");
        assert!((p - 93_556.41).abs() < 0.5, "{p}");
        let (p, t) = spl_trim().compensate(-1_500_000, 120_000);
        assert!((t - 42.261_84).abs() < 1e-3, "{t}");
        assert!((p - 89_926.51).abs() < 0.5, "{p}");
    }

    #[test]
    fn the_spa06_terms_are_in_the_polynomial() {
        let (p, _) = TRIM.compensate(-2_100_000, 154_700);
        assert!((p - 93_555.6).abs() < 0.5, "{p}");
        let (p, _) = TRIM.compensate(-1_500_000, 120_000);
        assert!((p - 89_926.29).abs() < 0.5, "{p}");
    }

    #[test]
    fn spl06_boots_and_reads_the_reference_sample() {
        let trace = format!("{}{DATA}", boot18(0x10, 0xD0, None));
        let mut d = spl06::Driver::new(TraceI2c::new(&trace, 0x76), 0x76, SensorId(1));
        d.init().unwrap();
        let s = d.read(Timestamp::from_micros(3)).unwrap();
        assert!(
            (s.pressure_pa - 93_556.41).abs() < 0.5,
            "{}",
            s.pressure_pa
        );
        assert!((s.temp_c - 24.987_556).abs() < 1e-3);
        assert_eq!((s.id, s.t), (SensorId(1), Timestamp::from_micros(3)));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn spa06_reads_21_bytes_and_uses_its_internal_sensor() {
        let mut trace = format!(
            "> R 0x0D -> 0x11\n> R 0x08 -> 0xC0\n> R 0x10 ->{}\n",
            hex(&pack(&TRIM))
        );
        trace.push_str("> W 0x06 0x53\n> W 0x07 0x50\n> W 0x09 0x00\n> W 0x08 0x07\n");
        trace.push_str(DATA);
        let mut d = spa06::Driver::new(TraceI2c::new(&trace, 0x77), 0x77, SensorId(0));
        d.init().unwrap();
        let s = d.read(Timestamp::ZERO).unwrap();
        assert!(
            (s.pressure_pa - 93_555.6).abs() < 0.5,
            "{}",
            s.pressure_pa
        );
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn mpc2520_accepts_any_revision_of_product_zero() {
        for id in [0x10u8, 0x20] {
            let trace = boot18(id, 0xD0, None);
            let mut d = mpc2520::Driver::new(TraceI2c::new(&trace, 0x76), 0x76, SensorId(0));
            assert_eq!(d.init(), Ok(()));
            assert_eq!(d.release().finish(), Ok(()));
        }
        let mut d =
            mpc2520::Driver::new(TraceI2c::new("> R 0x0D -> 0x00\n", 0x76), 0x76, SensorId(0));
        assert!(matches!(
            d.init(),
            Err(DriverError::WhoAmI { got: 0x00, .. })
        ));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn tcbp001ta_takes_its_temperature_sensor_from_the_coefficient_source() {
        for (srce, tmp_cfg) in [(0x80u8, 0xD0u8), (0x00, 0x50)] {
            let trace = boot18(0x10, tmp_cfg, Some(srce));
            let mut d = tcbp001ta::Driver::new(TraceI2c::new(&trace, 0x77), 0x77, SensorId(0));
            assert_eq!(d.init(), Ok(()));
            assert_eq!(d.release().finish(), Ok(()));
        }
    }

    #[test]
    fn a_wrong_id_is_refused_and_nothing_is_configured() {
        // An SPA06 where an SPL06 is expected.
        let mut d =
            spl06::Driver::new(TraceI2c::new("> R 0x0D -> 0x11\n", 0x76), 0x76, SensorId(0));
        assert_eq!(
            d.init(),
            Err(DriverError::WhoAmI {
                expected: 0x10,
                got: 0x11
            })
        );
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::NotInitialized));
        assert_eq!(d.release().finish(), Ok(()));
        let mut d =
            spa06::Driver::new(TraceI2c::new("> R 0x0D -> 0x10\n", 0x76), 0x76, SensorId(0));
        assert!(matches!(
            d.init(),
            Err(DriverError::WhoAmI { got: 0x10, .. })
        ));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn coefficients_not_ready_wait_for_the_next_init() {
        let trace = "> R 0x0D -> 0x10\n> R 0x08 -> 0x40\n";
        let mut d = spl06::Driver::new(TraceI2c::new(trace, 0x76), 0x76, SensorId(0));
        assert_eq!(d.init(), Err(DriverError::DataNotReady));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn no_new_pressure_or_no_temperature_yet_is_not_a_sample() {
        // Pressure ready but no temperature seen yet, then no new pressure.
        let trace = format!(
            "{}> R 0x08 -> 0xD7\n> R 0x08 -> 0xE7\n",
            boot18(0x10, 0xD0, None)
        );
        let mut d = spl06::Driver::new(TraceI2c::new(&trace, 0x76), 0x76, SensorId(0));
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(d.release().finish(), Ok(()));
    }
}
