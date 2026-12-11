// SPDX-License-Identifier: BSD-3-Clause
//! The TDK InvenSense ICM-426xx user-bank-0 register map, over SPI: one
//! driver for the chips that share it, one submodule (and manifest id)
//! per chip.
//!
//! Not verified on hardware as of 2026-11-27; written from facts.
//!
//! Facts taken from PX4's register headers and drivers for these chips
//! (BSD-3-Clause; reading log of 2026-11-27), no code copied (clean room).
//! Every chip here has `DEVICE_CONFIG` 0x11 (soft reset bit 0, 1 ms to take
//! effect), `INT_STATUS` 0x2D (data ready bit 3), the 14 big-endian data
//! bytes from `TEMP_DATA1` 0x1D (temperature, accel, gyro),
//! `PWR_MGMT0` 0x4E, `GYRO_CONFIG0` 0x4F and `ACCEL_CONFIG0` 0x50 (full
//! scale [7:5], rate [3:0], 0110 = 1 kHz), `WHO_AM_I` 0x75 and
//! `REG_BANK_SEL` 0x76; temperature = raw / 132.48 + 25 °C. Full-scale
//! code 000 is each chip's widest range, which is what this driver uses;
//! the [`Chip`] says what that range is.
//!
//! The ICM-42688-P has the same map but keeps its own module
//! (`imu::icm42688p`, tier 0, verified on a board), so the F405 image
//! does not change. The ICM-42670-P and ICM-45686 are not here: their
//! maps differ.
//!
//! Configuration: widest ranges, 1 kHz on both sensors, low-noise mode.
//! Polling: data-ready flag, then one 14-byte burst; the reset value
//! 0x8000 in a data word is not a sample (the gyro starts about 30 ms
//! after power-on).

use core_types::{ImuSample, SensorId, Timestamp, Vec3};
use oxi_hal::spi::{Operation, SpiDevice};

use crate::DriverError;
use crate::imu::ImuCaps;

/// SPI read flag.
pub const READ: u8 = 0x80;
/// `DEVICE_CONFIG`; bit 0 = soft reset.
pub const DEVICE_CONFIG: u8 = 0x11;
/// `TEMP_DATA1`, first of the 14 data bytes.
pub const TEMP_DATA1: u8 = 0x1D;
/// `INT_STATUS`; bit 3 = data ready (cleared on read).
pub const INT_STATUS: u8 = 0x2D;
/// `PWR_MGMT0`.
pub const PWR_MGMT0: u8 = 0x4E;
/// `GYRO_CONFIG0`.
pub const GYRO_CONFIG0: u8 = 0x4F;
/// `ACCEL_CONFIG0`.
pub const ACCEL_CONFIG0: u8 = 0x50;
/// `WHO_AM_I`.
pub const WHO_AM_I: u8 = 0x75;
/// `REG_BANK_SEL`.
pub const REG_BANK_SEL: u8 = 0x76;

/// Wait after the soft reset, ns.
pub const RESET_DELAY_NS: u32 = 1_000_000;
/// No register access for 200 µs after a `PWR_MGMT0` change.
pub const POWER_ON_DELAY_NS: u32 = 200_000;
/// Full scale 000 (widest) | 1 kHz (0110).
pub const WIDEST_1KHZ: u8 = 0x06;
/// Gyro and accel low-noise, temperature sensor on.
pub const LOW_NOISE: u8 = 0x0F;
const SOFT_RESET: u8 = 0x01;
const DATA_READY: u8 = 0x08;
const INVALID: i16 = i16::MIN;
const TEMP_LSB_PER_C: f32 = 132.48;
const TEMP_OFFSET_C: f32 = 25.0;
const G: f32 = 9.806_65;

/// What differs between the chips of this map.
pub struct Chip {
    /// Expected `WHO_AM_I`.
    pub who_am_i: u8,
    /// Gyro range of full-scale code 000, °/s.
    pub gyro_dps: f32,
    /// Accel range of full-scale code 000, g.
    pub accel_g: f32,
}

/// The shared driver; each chip's submodule wraps it with its [`Chip`].
pub struct Core<B> {
    bus: B,
    sensor: SensorId,
    chip: &'static Chip,
    ready: bool,
}

impl<B: SpiDevice> Core<B> {
    /// Creates the driver; does not touch the bus.
    pub fn new(bus: B, sensor: SensorId, chip: &'static Chip) -> Self {
        Self {
            bus,
            sensor,
            chip,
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

    fn delay(&mut self, ns: u32) -> Result<(), DriverError> {
        self.bus
            .transaction(&mut [Operation::DelayNs(ns)])
            .map_err(DriverError::spi)
    }

    /// Reset, identity, configuration.
    ///
    /// # Errors
    /// Bus error or identity mismatch.
    pub fn init(&mut self) -> Result<(), DriverError> {
        self.ready = false;
        self.write_reg(REG_BANK_SEL, 0)?;
        self.write_reg(DEVICE_CONFIG, SOFT_RESET)?;
        self.delay(RESET_DELAY_NS)?;
        let mut id = [0u8];
        self.read_regs(WHO_AM_I, &mut id)?;
        if id[0] != self.chip.who_am_i {
            return Err(DriverError::WhoAmI {
                expected: self.chip.who_am_i,
                got: id[0],
            });
        }
        self.write_reg(GYRO_CONFIG0, WIDEST_1KHZ)?;
        self.write_reg(ACCEL_CONFIG0, WIDEST_1KHZ)?;
        self.write_reg(PWR_MGMT0, LOW_NOISE)?;
        self.delay(POWER_ON_DELAY_NS)?;
        self.ready = true;
        Ok(())
    }

    /// One sample, if the chip has a new one.
    ///
    /// # Errors
    /// Bus error, `init` not done, or no new sample.
    #[inline(never)]
    pub fn read(&mut self, t: Timestamp) -> Result<ImuSample, DriverError> {
        if !self.ready {
            return Err(DriverError::NotInitialized);
        }
        let mut status = [0u8];
        self.read_regs(INT_STATUS, &mut status)?;
        if status[0] & DATA_READY == 0 {
            return Err(DriverError::DataNotReady);
        }
        let mut b = [0u8; 14];
        self.read_regs(TEMP_DATA1, &mut b)?;
        if status[0] == 0xFF && super::stuck_high(&b) {
            return Err(DriverError::BusStuckHigh);
        }
        let raw = |i: usize| i16::from_be_bytes([b[2 * i], b[2 * i + 1]]);
        if raw(1) == INVALID || raw(4) == INVALID {
            return Err(DriverError::DataNotReady);
        }
        let f = |i: usize| f32::from(raw(i));
        // 16-bit words: the full scale is 32768 counts.
        let gyro = self.chip.gyro_dps.to_radians() / 32768.0;
        let accel = self.chip.accel_g * G / 32768.0;
        Ok(ImuSample {
            t,
            id: self.sensor,
            accel_mps2: Vec3::new(f(1), f(2), f(3)) * accel,
            gyro_rps: Vec3::new(f(4), f(5), f(6)) * gyro,
            temp_c: f(0) / TEMP_LSB_PER_C + TEMP_OFFSET_C,
            gyro_clipped: super::clipped([raw(4), raw(5), raw(6)]),
            accel_clipped: super::clipped([raw(1), raw(2), raw(3)]),
        })
    }

    /// The configured capabilities.
    pub fn caps(&self) -> ImuCaps {
        ImuCaps {
            sample_rate_hz: 1000.0,
            gyro_range_rps: self.chip.gyro_dps.to_radians(),
            accel_range_mps2: self.chip.accel_g * G,
            internal_lpf_hz: 0.0,
        }
    }
}

/// One chip's module: its [`Chip`] and a `Driver` over [`Core`].
macro_rules! chip {
    ($(#[$doc:meta])* $name:ident, $who:literal, $dps:literal, $g:literal) => {
        $(#[$doc])*
        pub mod $name {
            use core_types::{ImuSample, SensorId, Timestamp};
            use oxi_hal::spi::SpiDevice;

            use super::{Chip, Core};
            use crate::DriverError;
            use crate::imu::{Imu, ImuCaps};

            /// Expected `WHO_AM_I`.
            pub const WHO_AM_I_VALUE: u8 = $who;

            /// This chip's identity and widest ranges.
            pub const CHIP: Chip = Chip {
                who_am_i: WHO_AM_I_VALUE,
                gyro_dps: $dps,
                accel_g: $g,
            };

            /// The driver.
            pub struct Driver<B>(Core<B>);

            impl<B: SpiDevice> Driver<B> {
                /// Creates the driver; does not touch the bus.
                pub fn new(bus: B, sensor: SensorId) -> Self {
                    Self(Core::new(bus, sensor, &CHIP))
                }

                /// Returns the bus.
                pub fn release(self) -> B {
                    self.0.release()
                }
            }

            impl<B: SpiDevice> Imu for Driver<B> {
                fn init(&mut self) -> Result<(), DriverError> {
                    self.0.init()
                }

                fn read(&mut self, t: Timestamp) -> Result<ImuSample, DriverError> {
                    self.0.read(t)
                }

                fn caps(&self) -> ImuCaps {
                    self.0.caps()
                }
            }
        }
    };
}

chip!(
    /// ICM-42605: identity 0x42, ±2000 °/s, ±16 g.
    icm42605, 0x42, 2000.0, 16.0
);
chip!(
    /// ICM-40609-D: identity 0x3B, ±2000 °/s, ±32 g.
    icm40609d, 0x3B, 2000.0, 32.0
);
chip!(
    /// IIM-42652 (industrial): identity 0x6F, ±2000 °/s, ±16 g.
    iim42652, 0x6F, 2000.0, 16.0
);
chip!(
    /// IIM-42653 (industrial): identity 0x56, ±4000 °/s, ±32 g.
    iim42653, 0x56, 4000.0, 32.0
);

#[cfg(test)]
mod tests {
    use super::*;
    use crate::imu::Imu;
    use crate::trace::TraceSpi;

    fn boot(who: u8) -> String {
        format!(
            "> W 0x76 0x00\n> W 0x11 0x01\n> D 1000000\n> R 0x75 -> 0x{who:02X}\n\
             > W 0x4F 0x06\n> W 0x50 0x06\n> W 0x4E 0x0F\n> D 200000\n"
        )
    }

    /// temp +1325 (35 C), accel z +4096 counts, gyro x +1640 counts.
    const SAMPLE: &str =
        "> R 0x2D -> 0x08\n> R 0x1D -> 0x05 0x2D 0 0 0 0 0x10 0x00 0x06 0x68 0 0 0 0\n";

    #[test]
    fn every_chip_boots_with_the_same_sequence_and_its_own_identity() {
        for who in [0x42, 0x3B, 0x6F, 0x56] {
            let t = boot(who);
            let chip = match who {
                0x42 => &icm42605::CHIP,
                0x3B => &icm40609d::CHIP,
                0x6F => &iim42652::CHIP,
                _ => &iim42653::CHIP,
            };
            let mut d = Core::new(TraceSpi::new(&t, READ), SensorId(0), chip);
            assert_eq!(d.init(), Ok(()), "{who:#x}");
            assert_eq!(d.release().finish(), Ok(()));
        }
    }

    #[test]
    fn the_same_counts_scale_with_each_chips_range() {
        let t = format!("{}{SAMPLE}", boot(0x42));
        let mut d = icm42605::Driver::new(TraceSpi::new(&t, READ), SensorId(1));
        d.init().unwrap();
        let s = d.read(Timestamp::ZERO).unwrap();
        // ±16 g: 2048 counts per g; ±2000 °/s: 16.384 counts per °/s.
        assert!((s.accel_mps2.z - 2.0 * G).abs() < 1e-3);
        assert!((s.gyro_rps.x - (1640.0_f32 / 16.384).to_radians()).abs() < 1e-4);
        assert!((s.temp_c - 35.0).abs() < 0.01, "{}", s.temp_c);

        let t = format!("{}{SAMPLE}", boot(0x56));
        let mut d = iim42653::Driver::new(TraceSpi::new(&t, READ), SensorId(1));
        d.init().unwrap();
        let s = d.read(Timestamp::ZERO).unwrap();
        // ±32 g: 1024 counts per g; ±4000 °/s: 8.192 counts per °/s.
        assert!((s.accel_mps2.z - 4.0 * G).abs() < 1e-3);
        assert!((s.gyro_rps.x - (1640.0_f32 / 8.192).to_radians()).abs() < 1e-4);
        assert!((d.caps().accel_range_mps2 - 32.0 * G).abs() < 1e-3);
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn an_icm42688p_is_not_taken_for_any_chip_of_this_module() {
        let t = "> W 0x76 0x00\n> W 0x11 0x01\n> D 1000000\n> R 0x75 -> 0x47\n";
        let mut d = icm40609d::Driver::new(TraceSpi::new(t, READ), SensorId(0));
        assert_eq!(
            d.init(),
            Err(DriverError::WhoAmI {
                expected: 0x3B,
                got: 0x47
            })
        );
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::NotInitialized));
    }

    #[test]
    fn no_sample_without_the_flag_or_while_the_gyro_starts() {
        let t = format!(
            "{}> R 0x2D -> 0x00\n> R 0x2D -> 0x08\n> R 0x1D -> 0 0 0 0 0 0 0 0 0x80 0 0 0 0 0\n",
            boot(0x6F)
        );
        let mut d = iim42652::Driver::new(TraceSpi::new(&t, READ), SensorId(0));
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(d.release().finish(), Ok(()));
    }
}
