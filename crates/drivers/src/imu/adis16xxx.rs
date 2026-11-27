// SPDX-License-Identifier: BSD-3-Clause
//! Analog Devices ADIS16470, ADIS16477 and ADIS16507 tactical-grade IMUs
//! over SPI: one driver for the chips that share the 16-bit word protocol
//! and the 176-bit burst, one submodule (and manifest id) per chip.
//!
//! Not verified on hardware as of 2026-11-27; written from facts.
//!
//! Facts from PX4's register headers and drivers for these chips
//! (BSD-3-Clause; reading log of 2026-11-27), no code copied (clean room):
//!
//! - The interface works in 16-bit words, MSB first (SPI mode 3, at most
//!   2 MHz, 1 MHz for the burst: the board file's bus settings). A read
//!   sends `[address, 0]` and the register's value comes back in the
//!   **next** word; a write sends two words, `[0x80 | address, low byte]`
//!   and `[0x80 | (address + 1), high byte]`. Words are 16 µs apart
//!   (stall time), except inside the burst.
//! - `PROD_ID` 0x72: 0x4056 (ADIS16470), 0x405D (ADIS16477), 0x407B
//!   (ADIS16507). `GLOB_CMD` 0x68: bit 7 = software reset, recovered after
//!   193 ms (16470, 16477) or 255 ms (16507; 350 ms is waited).
//! - Burst: command word 0x6800, then ten words: `DIAG_STAT`, gyro X..Z,
//!   accel X..Z, `TEMP_OUT`, `DATA_CNTR`, checksum = the sum of the 18
//!   bytes before it.
//! - Accelerometer ±40 g at 800 counts per g (1.25 mg) on all three; the
//!   gyro is 10 counts per °/s on the ADIS16470 (±2000 °/s), and on the
//!   16477 and 16507 the model in `RANG_MDL` 0x5E bits [3:2] (bits [1:0]
//!   read 11): 00 = ±125 °/s at 160, 01 = ±500 °/s at 40, 11 = ±2000 °/s
//!   at 10 counts per °/s. Temperature 0.1 °C per count.
//!
//! The chips run their own 2 kHz internal rate and filters; nothing else
//! is configured. A burst whose `DATA_CNTR` did not move, whose checksum
//! does not add up or whose `DIAG_STAT` is not zero is not a sample.
//!
//! Not here: ADIS16448 (other burst layout with a CRC-16 and a compass),
//! ADIS16497 (320-bit burst with its own id word, paged map), ADIS1650x
//! other than the 16507 and ADIS1657x (32-bit bursts, other scales).

use core_types::{ImuSample, SensorId, Timestamp, Vec3};
use oxi_hal::spi::{Operation, SpiDevice};

use crate::DriverError;
use crate::imu::ImuCaps;

/// Write flag on the address byte.
pub const WRITE: u8 = 0x80;
/// `DIAG_STAT`.
pub const DIAG_STAT: u8 = 0x02;
/// `RANG_MDL`: gyro model [3:2].
pub const RANG_MDL: u8 = 0x5E;
/// `GLOB_CMD`; bit 7 = software reset. Also the burst command's address.
pub const GLOB_CMD: u8 = 0x68;
/// `PROD_ID`.
pub const PROD_ID: u8 = 0x72;
/// Stall time between words, ns.
pub const STALL_NS: u32 = 16_000;
/// Burst length after the command word, bytes.
pub const BURST_LEN: usize = 20;

const SOFTWARE_RESET: u16 = 0x0080;
const G: f32 = 9.806_65;
const ACCEL_COUNTS_PER_G: f32 = 800.0;
const TEMP_C_PER_LSB: f32 = 0.1;

/// How a chip's gyro scale is known.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum GyroModel {
    /// One model only: ±2000 °/s at 10 counts per °/s.
    Fixed2000,
    /// Read from `RANG_MDL` at init.
    FromRangMdl,
}

/// What differs between the chips of this family.
pub struct Chip {
    /// Expected `PROD_ID`.
    pub prod_id: u16,
    /// Wait after the software reset, ns.
    pub reset_delay_ns: u32,
    /// Gyro model source.
    pub gyro: GyroModel,
}

/// The shared driver; each chip's submodule wraps it with its [`Chip`].
pub struct Core<B> {
    bus: B,
    sensor: SensorId,
    chip: &'static Chip,
    /// Gyro range (°/s) and counts per °/s, once initialised.
    gyro: Option<(f32, f32)>,
    last_count: Option<u16>,
}

impl<B: SpiDevice> Core<B> {
    /// Creates the driver; does not touch the bus.
    pub fn new(bus: B, sensor: SensorId, chip: &'static Chip) -> Self {
        Self {
            bus,
            sensor,
            chip,
            gyro: None,
            last_count: None,
        }
    }

    /// Returns the bus.
    pub fn release(self) -> B {
        self.bus
    }

    fn op(&mut self, ops: &mut [Operation<'_, u8>]) -> Result<(), DriverError> {
        self.bus.transaction(ops).map_err(DriverError::spi)
    }

    fn stall(&mut self, ns: u32) -> Result<(), DriverError> {
        self.op(&mut [Operation::DelayNs(ns)])
    }

    /// Reads one 16-bit register: the address word, then the next word.
    fn read16(&mut self, reg: u8) -> Result<u16, DriverError> {
        self.op(&mut [Operation::Write(&[reg, 0])])?;
        self.stall(STALL_NS)?;
        let mut b = [0u8; 2];
        self.op(&mut [Operation::Read(&mut b)])?;
        self.stall(STALL_NS)?;
        Ok(u16::from_be_bytes(b))
    }

    /// Writes one 16-bit register, low byte first.
    fn write16(&mut self, reg: u8, value: u16) -> Result<(), DriverError> {
        let [hi, lo] = value.to_be_bytes();
        self.op(&mut [Operation::Write(&[WRITE | reg, lo])])?;
        self.stall(STALL_NS)?;
        self.op(&mut [Operation::Write(&[WRITE | (reg + 1), hi])])?;
        self.stall(STALL_NS)
    }

    /// Reset, identity, gyro model.
    ///
    /// # Errors
    /// Bus error, a `PROD_ID` other than the chip's (reported as its low
    /// byte), or a `RANG_MDL` that is not a known model.
    pub fn init(&mut self) -> Result<(), DriverError> {
        self.gyro = None;
        self.last_count = None;
        self.write16(GLOB_CMD, SOFTWARE_RESET)?;
        self.stall(self.chip.reset_delay_ns)?;
        let id = self.read16(PROD_ID)?;
        if id != self.chip.prod_id {
            return Err(DriverError::WhoAmI {
                expected: self.chip.prod_id.to_be_bytes()[1],
                got: id.to_be_bytes()[1],
            });
        }
        let gyro = match self.chip.gyro {
            GyroModel::Fixed2000 => (2000.0, 10.0),
            GyroModel::FromRangMdl => {
                let m = self.read16(RANG_MDL)?;
                let got = m.to_be_bytes()[1];
                if m & 0x3 != 0x3 {
                    return Err(DriverError::ConfigNotKept { reg: RANG_MDL, got });
                }
                match (m >> 2) & 0x3 {
                    0b00 => (125.0, 160.0),
                    0b01 => (500.0, 40.0),
                    0b11 => (2000.0, 10.0),
                    _ => return Err(DriverError::ConfigNotKept { reg: RANG_MDL, got }),
                }
            }
        };
        self.gyro = Some(gyro);
        Ok(())
    }

    /// One burst, if the chip has a new sample.
    ///
    /// # Errors
    /// Bus error, `init` not done, or no new valid sample.
    #[inline(never)]
    pub fn read(&mut self, t: Timestamp) -> Result<ImuSample, DriverError> {
        let Some((_, gyro_counts)) = self.gyro else {
            return Err(DriverError::NotInitialized);
        };
        let mut b = [0u8; BURST_LEN];
        self.op(&mut [Operation::Write(&[GLOB_CMD, 0]), Operation::Read(&mut b)])?;
        let word = |i: usize| u16::from_be_bytes([b[2 * i], b[2 * i + 1]]);
        let sum = b[..18]
            .iter()
            .fold(0u16, |s, &x| s.wrapping_add(u16::from(x)));
        if sum != word(9) || word(0) != 0 || self.last_count == Some(word(8)) {
            return Err(DriverError::DataNotReady);
        }
        self.last_count = Some(word(8));
        #[allow(clippy::cast_possible_wrap, reason = "two's complement words")]
        let raw = |i: usize| word(i) as i16;
        let f = |i: usize| f32::from(raw(i));
        let gyro = (1.0 / gyro_counts).to_radians();
        let accel = G / ACCEL_COUNTS_PER_G;
        Ok(ImuSample {
            t,
            id: self.sensor,
            gyro_rps: Vec3::new(f(1), f(2), f(3)) * gyro,
            accel_mps2: Vec3::new(f(4), f(5), f(6)) * accel,
            temp_c: f(7) * TEMP_C_PER_LSB,
            gyro_clipped: super::clipped([raw(1), raw(2), raw(3)]),
            accel_clipped: super::clipped([raw(4), raw(5), raw(6)]),
        })
    }

    /// The configured capabilities.
    pub fn caps(&self) -> ImuCaps {
        let (dps, _) = self.gyro.unwrap_or((2000.0, 10.0));
        ImuCaps {
            sample_rate_hz: 2000.0,
            gyro_range_rps: dps.to_radians(),
            accel_range_mps2: 40.0 * G,
            internal_lpf_hz: 0.0,
        }
    }
}

/// One chip's module: its [`Chip`] and a `Driver` over [`Core`].
macro_rules! chip {
    ($(#[$doc:meta])* $name:ident, $id:literal, $reset:literal, $gyro:ident) => {
        $(#[$doc])*
        pub mod $name {
            use core_types::{ImuSample, SensorId, Timestamp};
            use oxi_hal::spi::SpiDevice;

            use super::{Chip, Core, GyroModel};
            use crate::DriverError;
            use crate::imu::{Imu, ImuCaps};

            /// This chip's identity, reset time and gyro model source.
            pub const CHIP: Chip = Chip {
                prod_id: $id,
                reset_delay_ns: $reset,
                gyro: GyroModel::$gyro,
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
    /// ADIS16470: `PROD_ID` 0x4056, ±2000 °/s, 193 ms reset.
    adis16470, 0x4056, 193_000_000, Fixed2000
);
chip!(
    /// ADIS16477 (-1, -2, -3): `PROD_ID` 0x405D, gyro from `RANG_MDL`.
    adis16477, 0x405D, 193_000_000, FromRangMdl
);
chip!(
    /// ADIS16507 (-1, -2, -3): `PROD_ID` 0x407B, gyro from `RANG_MDL`.
    adis16507, 0x407B, 350_000_000, FromRangMdl
);

#[cfg(test)]
mod tests {
    use oxi_hal::spi::{ErrorKind, ErrorType};

    use super::*;
    use crate::imu::Imu;

    /// A fake ADIS: answers a read in the next word, takes writes byte by
    /// byte, serves a burst, and logs what it was asked.
    struct Adis {
        regs: [u16; 64],
        pending: u8,
        burst: [u8; BURST_LEN],
        resets: u8,
        delays: Vec<u32>,
    }

    impl Adis {
        fn new(prod_id: u16, rang_mdl: u16) -> Self {
            let mut regs = [0u16; 64];
            regs[usize::from(PROD_ID / 2)] = prod_id;
            regs[usize::from(RANG_MDL / 2)] = rang_mdl;
            Self {
                regs,
                pending: 0,
                burst: [0; BURST_LEN],
                resets: 0,
                delays: Vec::new(),
            }
        }

        /// A burst with these words (diag, gyro, accel, temp, count) and
        /// its checksum.
        fn with_burst(mut self, w: [u16; 9]) -> Self {
            for (i, v) in w.iter().enumerate() {
                self.burst[2 * i..2 * i + 2].copy_from_slice(&v.to_be_bytes());
            }
            let sum = self.burst[..18].iter().map(|&x| u16::from(x)).sum::<u16>();
            self.burst[18..].copy_from_slice(&sum.to_be_bytes());
            self
        }
    }

    impl ErrorType for Adis {
        type Error = ErrorKind;
    }

    impl SpiDevice for Adis {
        fn transaction(&mut self, ops: &mut [Operation<'_, u8>]) -> Result<(), ErrorKind> {
            match ops {
                [Operation::DelayNs(ns)] => self.delays.push(*ns),
                [Operation::Write(w)] if w.len() == 2 && w[0] & WRITE != 0 => {
                    let a = w[0] & !WRITE;
                    let r = &mut self.regs[usize::from(a / 2)];
                    if a.is_multiple_of(2) {
                        *r = (*r & 0xFF00) | u16::from(w[1]);
                    } else {
                        *r = (*r & 0x00FF) | (u16::from(w[1]) << 8);
                    }
                    if a == GLOB_CMD && w[1] & 0x80 != 0 {
                        self.resets += 1;
                    }
                }
                [Operation::Write(w)] if w.len() == 2 => self.pending = w[0],
                [Operation::Read(r)] if r.len() == 2 => {
                    r.copy_from_slice(&self.regs[usize::from(self.pending / 2)].to_be_bytes());
                }
                [Operation::Write(w), Operation::Read(r)]
                    if **w == [GLOB_CMD, 0] && r.len() == BURST_LEN =>
                {
                    r.copy_from_slice(&self.burst);
                }
                _ => return Err(ErrorKind::Other),
            }
            Ok(())
        }
    }

    #[test]
    fn boot_resets_waits_the_recovery_time_and_checks_the_product_id() {
        let mut d = adis16470::Driver::new(Adis::new(0x4056, 0), SensorId(0));
        assert_eq!(d.init(), Ok(()));
        let bus = d.release();
        assert_eq!(bus.resets, 1);
        assert!(bus.delays.contains(&193_000_000));
        assert!(bus.delays.iter().filter(|&&n| n == STALL_NS).count() >= 4);
    }

    #[test]
    fn another_adis_is_not_taken_for_this_one() {
        let mut d = adis16470::Driver::new(Adis::new(0x405D, 0x0F), SensorId(0));
        assert_eq!(
            d.init(),
            Err(DriverError::WhoAmI {
                expected: 0x56,
                got: 0x5D
            })
        );
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::NotInitialized));
    }

    #[test]
    fn a_burst_is_scaled_with_the_model_read_from_rang_mdl() {
        // gyro x 400 counts, accel z 800 counts (1 g), temp 250 (25 C).
        let burst = [0, 400, 0, 0, 0, 0, 800, 250, 7];
        // -2 model (±500 °/s, 40 counts per °/s): 10 °/s.
        let bus = Adis::new(0x407B, 0b0111).with_burst(burst);
        let mut d = adis16507::Driver::new(bus, SensorId(2));
        d.init().unwrap();
        let s = d.read(Timestamp::from_micros(4)).unwrap();
        assert!((s.gyro_rps - Vec3::new(10.0_f32.to_radians(), 0.0, 0.0)).max_abs() < 1e-5);
        assert!((s.accel_mps2.z - G).abs() < 1e-4);
        assert!((s.temp_c - 25.0).abs() < 1e-4);
        assert!((d.caps().gyro_range_rps - 500.0_f32.to_radians()).abs() < 1e-5);
        // -3 model on the 16477: the same counts are 40 °/s.
        let bus = Adis::new(0x405D, 0b1111).with_burst(burst);
        let mut d = adis16477::Driver::new(bus, SensorId(2));
        d.init().unwrap();
        let s = d.read(Timestamp::ZERO).unwrap();
        assert!((s.gyro_rps.x - 40.0_f32.to_radians()).abs() < 1e-5);
    }

    #[test]
    fn an_unknown_range_model_is_refused() {
        let mut d = adis16507::Driver::new(Adis::new(0x407B, 0b1000), SensorId(0));
        assert_eq!(
            d.init(),
            Err(DriverError::ConfigNotKept {
                reg: RANG_MDL,
                got: 0x08
            })
        );
    }

    #[test]
    fn an_old_count_a_bad_checksum_or_a_diagnostic_flag_is_not_a_sample() {
        let mut bus = Adis::new(0x4056, 0).with_burst([0, 1, 2, 3, 4, 5, 6, 7, 1]);
        bus.burst[19] ^= 1; // checksum off by one
        let mut d = adis16470::Driver::new(bus, SensorId(0));
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));

        let bus = Adis::new(0x4056, 0).with_burst([0, 1, 2, 3, 4, 5, 6, 7, 1]);
        let mut d = adis16470::Driver::new(bus, SensorId(0));
        d.init().unwrap();
        assert!(d.read(Timestamp::ZERO).is_ok());
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));

        let bus = Adis::new(0x4056, 0).with_burst([0x0008, 1, 2, 3, 4, 5, 6, 7, 1]);
        let mut d = adis16470::Driver::new(bus, SensorId(0));
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
    }
}
