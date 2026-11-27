// SPDX-License-Identifier: BSD-3-Clause
//! TDK InvenSense ICP-20100 barometer over I2C.
//!
//! Written from the TDK datasheet (ICP-20100 DS-000416) and PX4's
//! `invensense/icp201xx` driver (BSD-3-Clause, read for facts only:
//! registers, the boot sequence of the first silicon, the mode register,
//! the output scales). No code was taken (clean room; reading log in
//! `docs/temiz-oda-politikasi.md`).
//!
//! The chip compensates itself and writes pressure-temperature pairs into
//! a FIFO. What makes it awkward is its start, which needs waits: each
//! write to `MODE_SELECT` must wait until `DEVICE_STATUS.mode_sync` is
//! set, and the first silicon (version 0x00; the B2 version needs none of
//! this) must be trimmed from its OTP after power-on, in active power mode
//! entered 4 ms before. `init` therefore runs as steps, one per call: a
//! step that has to wait returns [`DriverError::DataNotReady`] and the
//! task calls `init` again 100 ms later; the microsecond waits inside the
//! OTP sequence are shorter than the I2C transfer between its writes.
//!
//! 1. **Identity**: `DEVICE_ID` (0x0C) is 0x63, `VERSION` (0xD3) 0x00 or
//!    0xB2.
//! 2. **Standby**: mode 0, FIFO flushed, FIFO thresholds off, interrupts
//!    masked.
//! 3. **OTP boot** (version 0x00 whose boot flag, `OTP_STATUS2` bit 0, is
//!    clear): active power mode; next call: unlock, OTP on, OTP reset
//!    pulse, read settings, three OTP reads (offset, gain, oscillator
//!    trim) written into the trim registers, boot flag set, OTP off, lock.
//! 4. **Run**: `MODE_SELECT` 0x48: operating mode 2 (40 Hz, 10 Hz
//!    bandwidth), continuous, normal power, pressure first in the FIFO.
//!
//! The first 14 samples after the start are dropped (the output filter's
//! settling). A read takes up to four FIFO pairs and averages them; an
//! empty FIFO is no sample.
//!
//! Outputs, 20 bit two's complement: pressure 70 kPa + raw x 40 kPa /
//! 2^17, temperature 25 °C + raw x 65 °C / 2^18.
//!
//! Address 0x63 (AD0 low) or 0x64 (AD0 high).

use core_types::{BaroSample, SensorId, Timestamp};
use oxi_hal::i2c::I2c;

use crate::DriverError;
use crate::baro::{Baro, BaroCaps, sign_extend};

/// 7-bit addresses: AD0 low, AD0 high.
pub const ADDRESSES: [u8; 2] = [0x63, 0x64];
/// `DEVICE_ID`.
pub const DEVICE_ID: u8 = 0x0C;
/// Expected `DEVICE_ID`.
pub const DEVICE_ID_VALUE: u8 = 0x63;
/// `VERSION`.
pub const VERSION: u8 = 0xD3;
/// Version that boots by itself.
pub const VERSION_B2: u8 = 0xB2;
/// First silicon: trimmed from the OTP at start.
pub const VERSION_A: u8 = 0x00;

const TRIM1_MSB: u8 = 0x05;
const TRIM2_LSB: u8 = 0x06;
const TRIM2_MSB: u8 = 0x07;
const OTP_CFG1: u8 = 0xAC;
const OTP_MR_LSB: u8 = 0xAD;
const OTP_MR_MSB: u8 = 0xAE;
const OTP_MRA_LSB: u8 = 0xAF;
const OTP_MRA_MSB: u8 = 0xB0;
const OTP_MRB_LSB: u8 = 0xB1;
const OTP_MRB_MSB: u8 = 0xB2;
const OTP_ADDR: u8 = 0xB5;
const OTP_CMD: u8 = 0xB6;
const OTP_RD_DATA: u8 = 0xB8;
const OTP_STATUS: u8 = 0xB9;
const OTP_DEBUG2: u8 = 0xBC;
const MASTER_LOCK: u8 = 0xBE;
const OTP_STATUS2: u8 = 0xBF;
const MODE_SELECT: u8 = 0xC0;
const INTERRUPT_MASK: u8 = 0xC2;
const FIFO_CONFIG: u8 = 0xC3;
const FIFO_FILL: u8 = 0xC4;
const DEVICE_STATUS: u8 = 0xCD;
const FIFO_BASE: u8 = 0xFA;

/// `MODE_SELECT` during the OTP boot: active power mode.
const MODE_ACTIVE: u8 = 0x04;
/// Operating mode 2 (bits 7..5), continuous (bit 3), normal power,
/// pressure first.
const MODE_RUN: u8 = 0x48;
const MODE_SYNC: u8 = 0x01;
const FIFO_FLUSH: u8 = 0x80;
const FIFO_LEVEL: u8 = 0x1F;
const UNLOCK: u8 = 0x1F;
const OTP_READ: u8 = 0x10;
/// OTP addresses of the offset, gain and oscillator trims.
const OTP_TRIMS: [u8; 3] = [0xF8, 0xF9, 0xFA];
/// Read settings for the OTP (`MRA`, `MRB`, `MR`, low then high byte).
const OTP_READ_SETTINGS: [(u8, u8); 6] = [
    (OTP_MRA_LSB, 0x04),
    (OTP_MRA_MSB, 0x04),
    (OTP_MRB_LSB, 0x21),
    (OTP_MRB_MSB, 0x20),
    (OTP_MR_LSB, 0x10),
    (OTP_MR_MSB, 0x80),
];
/// Samples dropped after the start.
const SETTLING_SAMPLES: u8 = 14;
/// FIFO pairs taken per read (6 bytes each).
const PAIRS_PER_READ: usize = 4;

/// `(pressure_pa, temp_c)` from one FIFO pair (pressure first, each 3
/// bytes little endian, 20 bits used).
#[must_use]
pub fn convert(pair: &[u8]) -> (f32, f32) {
    let raw = |i: usize| {
        let b = |k: usize| u32::from(pair.get(i + k).copied().unwrap_or(0));
        sign_extend(b(0) | (b(1) << 8) | ((b(2) & 0x0F) << 16), 20)
    };
    #[allow(clippy::cast_precision_loss, reason = "20-bit values, exact in f32")]
    let (p, t) = (raw(0) as f32, raw(3) as f32);
    (
        70_000.0 + p * 40_000.0 / 131_072.0,
        25.0 + t * 65.0 / 262_144.0,
    )
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Step {
    Standby,
    Powered,
    Run,
    Running,
}

/// ICP-20100 driver.
pub struct Driver<B> {
    bus: B,
    address: u8,
    sensor: SensorId,
    step: Step,
    settling: u8,
}

impl<B: I2c> Driver<B> {
    /// Creates the driver for the chip at `address`; does not touch the
    /// bus.
    pub fn new(bus: B, address: u8, sensor: SensorId) -> Self {
        Self {
            bus,
            address,
            sensor,
            step: Step::Standby,
            settling: SETTLING_SAMPLES,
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

    /// Replaces the bits of `mask` in `reg` with those of `value`.
    fn update_reg(&mut self, reg: u8, mask: u8, value: u8) -> Result<(), DriverError> {
        let old = self.read_reg(reg)?;
        self.write_reg(reg, (old & !mask) | (value & mask))
    }

    /// Writes `MODE_SELECT` if the chip takes a mode now.
    fn select_mode(&mut self, mode: u8) -> Result<(), DriverError> {
        if self.read_reg(DEVICE_STATUS)? & MODE_SYNC == 0 {
            return Err(DriverError::DataNotReady);
        }
        self.write_reg(MODE_SELECT, mode)
    }

    fn otp_read(&mut self, addr: u8) -> Result<u8, DriverError> {
        self.write_reg(OTP_ADDR, addr)?;
        self.write_reg(OTP_CMD, OTP_READ)?;
        if self.read_reg(OTP_STATUS)? != 0 {
            return Err(DriverError::DataNotReady);
        }
        self.read_reg(OTP_RD_DATA)
    }

    /// The OTP trim, in active power mode.
    fn otp_boot(&mut self) -> Result<(), DriverError> {
        self.write_reg(MASTER_LOCK, UNLOCK)?;
        self.update_reg(OTP_CFG1, 0x03, 0x03)?;
        self.update_reg(OTP_DEBUG2, 0x80, 0x80)?;
        self.update_reg(OTP_DEBUG2, 0x80, 0x00)?;
        for (reg, value) in OTP_READ_SETTINGS {
            self.write_reg(reg, value)?;
        }
        let offset = self.otp_read(OTP_TRIMS[0])?;
        let gain = self.otp_read(OTP_TRIMS[1])?;
        let oscillator = self.otp_read(OTP_TRIMS[2])?;
        self.update_reg(TRIM1_MSB, 0x3F, offset)?;
        self.update_reg(TRIM2_MSB, 0x70, gain << 4)?;
        self.update_reg(TRIM2_LSB, 0x7F, oscillator)?;
        self.update_reg(OTP_STATUS2, 0x01, 0x01)?;
        self.update_reg(OTP_CFG1, 0x03, 0x00)?;
        self.write_reg(MASTER_LOCK, 0x00)
    }
}

impl<B: I2c> Baro for Driver<B> {
    fn init(&mut self) -> Result<(), DriverError> {
        if self.step == Step::Running {
            self.step = Step::Standby;
        }
        let id = self.read_reg(DEVICE_ID)?;
        if id != DEVICE_ID_VALUE {
            self.step = Step::Standby;
            return Err(DriverError::WhoAmI {
                expected: DEVICE_ID_VALUE,
                got: id,
            });
        }
        let version = self.read_reg(VERSION)?;
        if version != VERSION_A && version != VERSION_B2 {
            self.step = Step::Standby;
            return Err(DriverError::WhoAmI {
                expected: VERSION_B2,
                got: version,
            });
        }
        if self.step == Step::Standby {
            self.select_mode(0x00)?;
            self.update_reg(FIFO_FILL, FIFO_FLUSH, FIFO_FLUSH)?;
            self.write_reg(FIFO_CONFIG, 0x00)?;
            self.write_reg(INTERRUPT_MASK, 0xFF)?;
            let booted = version == VERSION_B2 || self.read_reg(OTP_STATUS2)? & 0x01 != 0;
            if booted {
                self.step = Step::Run;
            } else {
                self.select_mode(MODE_ACTIVE)?;
                // Active mode must be on 4 ms before the OTP is used.
                self.step = Step::Powered;
                return Err(DriverError::DataNotReady);
            }
        }
        if self.step == Step::Powered {
            self.otp_boot()?;
            self.step = Step::Run;
            // Back to standby; the run mode is selected once it syncs.
            self.select_mode(0x00)?;
        }
        self.select_mode(MODE_RUN)?;
        self.settling = SETTLING_SAMPLES;
        self.step = Step::Running;
        Ok(())
    }

    fn read(&mut self, t: Timestamp) -> Result<BaroSample, DriverError> {
        if self.step != Step::Running {
            return Err(DriverError::NotInitialized);
        }
        let fill = usize::from(self.read_reg(FIFO_FILL)? & FIFO_LEVEL);
        let pairs = fill.min(PAIRS_PER_READ);
        if pairs == 0 {
            return Err(DriverError::DataNotReady);
        }
        let mut b = [0u8; 6 * PAIRS_PER_READ];
        self.read_regs(FIFO_BASE, &mut b[..6 * pairs])?;
        let (mut p_sum, mut t_sum, mut n) = (0.0f32, 0.0f32, 0.0f32);
        for pair in b.chunks_exact(6).take(pairs) {
            if self.settling > 0 {
                self.settling -= 1;
                continue;
            }
            let (p, temp) = convert(pair);
            p_sum += p;
            t_sum += temp;
            n += 1.0;
        }
        if n == 0.0 {
            return Err(DriverError::DataNotReady);
        }
        Ok(BaroSample {
            t,
            id: self.sensor,
            pressure_pa: p_sum / n,
            temp_c: t_sum / n,
        })
    }

    fn caps(&self) -> BaroCaps {
        BaroCaps {
            sample_rate_hz: 40.0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::trace::TraceI2c;

    const A: u8 = 0x63;

    fn standby(version: u8) -> String {
        format!(
            "> R 0x0C -> 0x63\n> R 0xD3 -> 0x{version:02X}\n\
             > R 0xCD -> 0x01\n> W 0xC0 0x00\n> R 0xC4 -> 0x00\n> W 0xC4 0x80\n\
             > W 0xC3 0x00\n> W 0xC2 0xFF\n"
        )
    }

    const RUN: &str = "> R 0xCD -> 0x01\n> W 0xC0 0x48\n";

    /// Pair: raw P 40960 (82500 Pa), raw T 65536 (41.25 °C).
    const PAIR: &str = "0x00 0xA0 0x00 0x00 0x00 0x01";

    #[test]
    fn outputs_scale_to_pascal_and_celsius() {
        let (p, t) = convert(&[0x00, 0xA0, 0x00, 0x00, 0x00, 0x01]);
        assert!((p - 82_500.0).abs() < 1e-2, "{p}");
        assert!((t - 41.25).abs() < 1e-4);
        // Negative raw values (two's complement in 20 bits).
        let (p, t) = convert(&[0x00, 0x60, 0x0F, 0x00, 0x00, 0x0F]);
        assert!((p - 57_500.0).abs() < 1e-2, "{p}");
        assert!((t - 8.75).abs() < 1e-4, "{t}");
    }

    #[test]
    fn a_b2_chip_starts_in_one_call_and_drops_the_settling_samples() {
        let mut trace = format!("{}{RUN}", standby(0xB2));
        // 14 settling samples over four reads, then one good pair.
        trace.push_str(
            &format!("> R 0xC4 -> 0x04\n> R 0xFA -> {PAIR} {PAIR} {PAIR} {PAIR}\n").repeat(3),
        );
        trace.push_str(&format!(
            "> R 0xC4 -> 0x03\n> R 0xFA -> {PAIR} {PAIR} {PAIR}\n"
        ));
        let mut d = Driver::new(TraceI2c::new(&trace, A), A, SensorId(4));
        assert_eq!(d.init(), Ok(()));
        for _ in 0..3 {
            assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        }
        let s = d.read(Timestamp::from_micros(5)).unwrap();
        assert!((s.pressure_pa - 82_500.0).abs() < 1e-2);
        assert!((s.temp_c - 41.25).abs() < 1e-4);
        assert_eq!((s.id, s.t), (SensorId(4), Timestamp::from_micros(5)));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn first_silicon_is_trimmed_from_its_otp_over_two_calls() {
        let mut trace = standby(0x00);
        // Not booted: active mode, then wait for the next call.
        trace.push_str("> R 0xBF -> 0x00\n> R 0xCD -> 0x01\n> W 0xC0 0x04\n");
        trace.push_str("> R 0x0C -> 0x63\n> R 0xD3 -> 0x00\n> W 0xBE 0x1F\n");
        trace.push_str("> R 0xAC -> 0x00\n> W 0xAC 0x03\n> R 0xBC -> 0x01\n> W 0xBC 0x81\n> R 0xBC -> 0x81\n> W 0xBC 0x01\n");
        trace.push_str("> W 0xAF 0x04\n> W 0xB0 0x04\n> W 0xB1 0x21\n> W 0xB2 0x20\n> W 0xAD 0x10\n> W 0xAE 0x80\n");
        for (addr, value) in [(0xF8, 0x2A), (0xF9, 0x05), (0xFA, 0x55)] {
            trace.push_str(&format!(
                "> W 0xB5 0x{addr:02X}\n> W 0xB6 0x10\n> R 0xB9 -> 0x00\n> R 0xB8 -> 0x{value:02X}\n"
            ));
        }
        trace.push_str("> R 0x05 -> 0xC0\n> W 0x05 0xEA\n> R 0x07 -> 0x8F\n> W 0x07 0xDF\n> R 0x06 -> 0x80\n> W 0x06 0xD5\n");
        trace.push_str(
            "> R 0xBF -> 0x00\n> W 0xBF 0x01\n> R 0xAC -> 0x03\n> W 0xAC 0x00\n> W 0xBE 0x00\n",
        );
        trace.push_str("> R 0xCD -> 0x01\n> W 0xC0 0x00\n");
        trace.push_str(RUN);
        let mut d = Driver::new(TraceI2c::new(&trace, A), A, SensorId(0));
        assert_eq!(d.init(), Err(DriverError::DataNotReady));
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::NotInitialized));
        assert_eq!(d.init(), Ok(()));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_mode_change_waits_for_the_chip() {
        let trace = "> R 0x0C -> 0x63\n> R 0xD3 -> 0xB2\n> R 0xCD -> 0x00\n";
        let mut d = Driver::new(TraceI2c::new(trace, A), A, SensorId(0));
        assert_eq!(d.init(), Err(DriverError::DataNotReady));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_wrong_id_or_version_is_refused() {
        let mut d = Driver::new(TraceI2c::new("> R 0x0C -> 0x00\n", A), A, SensorId(0));
        assert_eq!(
            d.init(),
            Err(DriverError::WhoAmI {
                expected: DEVICE_ID_VALUE,
                got: 0x00
            })
        );
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::NotInitialized));
        assert_eq!(d.release().finish(), Ok(()));
        let trace = "> R 0x0C -> 0x63\n> R 0xD3 -> 0x01\n";
        let mut d = Driver::new(TraceI2c::new(trace, A), A, SensorId(0));
        assert!(matches!(
            d.init(),
            Err(DriverError::WhoAmI { got: 0x01, .. })
        ));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn an_empty_fifo_is_not_a_sample() {
        let trace = format!("{}{RUN}> R 0xC4 -> 0x00\n", standby(0xB2));
        let mut d = Driver::new(TraceI2c::new(&trace, A), A, SensorId(0));
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(d.release().finish(), Ok(()));
    }
}
