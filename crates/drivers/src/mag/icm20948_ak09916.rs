// SPDX-License-Identifier: BSD-3-Clause
//! The AK09916 compass inside a TDK InvenSense ICM-20948, read over SPI
//! through the ICM-20948's own I2C master (its "auxiliary" bus).
//!
//! Not verified on hardware as of 2026-11-27; written from the datasheet.
//!
//! Written from the ICM-20948 datasheet DS-000189 rev 1.3 (register map of
//! banks 0 and 3, the I2C master and slave 4, section 13 for the AK09916);
//! the AK09916 registers are those of [`ak09916`](crate::mag::ak09916).
//! PX4's driver for the same part was read for behaviour, register names
//! and numbers only (reading log in `docs/temiz-oda-politikasi.md`); no
//! vendor or third-party driver code was used (clean room).
//!
//! The AK09916 is not on the SPI bus: it sits on the ICM-20948's internal
//! I2C bus at 0x0C. The ICM-20948 is configured over SPI (its own chip
//! select) to talk to it:
//!
//! - **one-shot transfers** (the AK09916's soft reset, identity, mode) go
//!   through I2C slave 4: address, register, data, then `I2C_SLV4_CTRL`
//!   enable; the master runs the transfer at its next slot and sets
//!   `I2C_SLV4_DONE` or `I2C_SLV4_NACK` in `I2C_MST_STATUS`, and a read's
//!   byte lands in `I2C_SLV4_DI`;
//! - **the samples** go through I2C slave 0, which reads the 9 bytes
//!   `ST1`..`ST2` of the AK09916 at every slot into
//!   `EXT_SLV_SENS_DATA_00`..`_08`, where [`Driver::read`] fetches them
//!   with one SPI burst. Reading through `ST2` releases the AK09916's data
//!   lock at each slot.
//!
//! The master's slots follow the gyro's output rate (1125 Hz, the reset
//! configuration; `LP_CONFIG` 0 takes the master out of its duty-cycled
//! mode), and the slave delay (`I2C_MST_DLY` 10, enabled for slaves 0
//! and 4) runs both slaves at every 11th slot, about 102 Hz: just above
//! the AK09916's 100 Hz (continuous mode 4), so a copy is rarely read
//! twice and a slot with no new data (`DRDY` clear) is dropped. The gyro
//! and accelerometer are woken (the master needs the chip awake) but not
//! configured or read: this driver is the compass only.
//!
//! The start is a sequence of steps with waits between them
//! ([`Driver::init_step`]): the firmware waits asynchronously between the
//! steps, so no step blocks for longer than a few SPI transactions, and
//! [`Mag::init`] runs the same steps with SPI delay operations (host tests,
//! generic code).
//!
//! **Axes.** The AK09916's axes are not the ICM-20948's accelerometer
//! axes: x is the same, y and z are opposite (datasheet, orientation of
//! the axes of sensitivity; PX4 publishes the AK09916's raw axes as
//! forward-right-down and the accelerometer's with y and z negated). This
//! driver reports the field **in the accelerometer's axes**, `(x, -y, -z)`,
//! so the board file gives the compass the same rotation as the IMU of
//! the same chip.

use core_types::{MagSample, SensorId, Timestamp, Vec3};
use oxi_hal::i2c::{ErrorKind as I2cErrorKind, NoAcknowledgeSource};
use oxi_hal::spi::{Operation, SpiDevice};

use crate::DriverError;
use crate::imu::icm_bank_map::{
    BANK0, PWR_MGMT_1, READ, REG_BANK_SEL, RESET_DELAY_NS, USER_CTRL, WHO_AM_I,
};
use crate::imu::icm20948::WHO_AM_I_VALUE;
use crate::mag::ak09916::{CNTL2, GAUSS_PER_LSB, MODE_CONTINUOUS_4, ST1, WIA2, WIA2_VALUE};
use crate::mag::{Mag, MagCaps, le_i16};

/// The AK09916's address on the ICM-20948's internal bus.
pub const AK_ADDRESS: u8 = 0x0C;
/// AK09916 `CNTL3`: `SRST` bit 0 (soft reset).
pub const CNTL3: u8 = 0x32;
const SRST: u8 = 0x01;

/// Bank 0 `LP_CONFIG`: `I2C_MST_CYCLE` bit 6.
pub const LP_CONFIG: u8 = 0x05;
/// Bank 0 `I2C_MST_STATUS`: `I2C_SLV4_DONE` bit 6, `I2C_SLV4_NACK` bit 4,
/// `I2C_SLV0_NACK` bit 0 (cleared when read).
pub const I2C_MST_STATUS: u8 = 0x17;
/// Bank 0 `EXT_SLV_SENS_DATA_00`: the first byte slave 0 read.
pub const EXT_SLV_SENS_DATA_00: u8 = 0x3B;

/// `REG_BANK_SEL` value of bank 3.
pub const BANK3: u8 = 0x30;
/// Bank 3 `I2C_MST_CTRL`: `I2C_MST_P_NSR` bit 4, `I2C_MST_CLK` [3:0].
pub const I2C_MST_CTRL: u8 = 0x01;
/// Bank 3 `I2C_MST_DELAY_CTRL`: `I2C_SLVn_DLY_EN` bit n.
pub const I2C_MST_DELAY_CTRL: u8 = 0x02;
/// Bank 3 `I2C_SLV0_ADDR`: `I2C_SLV0_RNW` bit 7, address [6:0].
pub const I2C_SLV0_ADDR: u8 = 0x03;
/// Bank 3 `I2C_SLV0_REG`.
pub const I2C_SLV0_REG: u8 = 0x04;
/// Bank 3 `I2C_SLV0_CTRL`: `I2C_SLV0_EN` bit 7, `I2C_SLV0_LENG` [3:0].
pub const I2C_SLV0_CTRL: u8 = 0x05;
/// Bank 3 `I2C_SLV4_ADDR`: `I2C_SLV4_RNW` bit 7, address [6:0].
pub const I2C_SLV4_ADDR: u8 = 0x13;
/// Bank 3 `I2C_SLV4_REG`.
pub const I2C_SLV4_REG: u8 = 0x14;
/// Bank 3 `I2C_SLV4_CTRL`: `I2C_SLV4_EN` bit 7, `I2C_MST_DLY` [4:0].
pub const I2C_SLV4_CTRL: u8 = 0x15;
/// Bank 3 `I2C_SLV4_DO`: the byte slave 4 writes.
pub const I2C_SLV4_DO: u8 = 0x16;
/// Bank 3 `I2C_SLV4_DI`: the byte slave 4 read.
pub const I2C_SLV4_DI: u8 = 0x17;

/// Awake, `CLKSEL` 1 (best available clock).
const WAKE_AUTO_CLOCK: u8 = 0x01;
const DEVICE_RESET: u8 = 0x80;
const I2C_IF_DIS: u8 = 0x10;
const I2C_MST_EN: u8 = 0x20;
const I2C_MST_RST: u8 = 0x02;
/// Stop between slave reads, 345.6 kHz (the datasheet's setting for at
/// most 400 kHz).
const MST_CTRL: u8 = 0x10 | 0x07;
/// The delay applies to slaves 0 and 4.
const DELAY_SLV0_SLV4: u8 = 0x11;
/// `I2C_MST_DLY`: slaves run every (1 + 10)th master slot.
const MST_DLY: u8 = 10;
const SLV_EN: u8 = 0x80;
const RNW: u8 = 0x80;
/// The 9 bytes `ST1`..`ST2`.
const SAMPLE_LEN: u8 = 9;

const SLV4_DONE: u8 = 0x40;
const SLV4_NACK: u8 = 0x10;
const SLV0_NACK: u8 = 0x01;
const DRDY: u8 = 0x01;
const HOFL: u8 = 0x08;

/// After the ICM-20948's reset: the datasheet's start-up time.
const RESET_WAIT_MS: u32 = RESET_DELAY_NS / 1_000_000;
/// After the I2C master's reset.
const MASTER_WAIT_MS: u32 = 10;
/// After the AK09916's soft reset (its reset time is well under this).
const AK_RESET_WAIT_MS: u32 = 100;
/// After a slave 4 transfer is started: several master slots (~10 ms each).
const SLV4_WAIT_MS: u32 = 50;

/// Where the start is.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Phase {
    Reset,
    Master,
    AkReset,
    AkId,
    AkMode,
    AkModeKept,
    Stream,
    Ready,
}

/// The AK09916 inside an ICM-20948, over the ICM-20948's SPI interface.
pub struct Driver<B> {
    bus: B,
    sensor: SensorId,
    phase: Phase,
    in_bank3: bool,
}

impl<B: SpiDevice> Driver<B> {
    /// Creates the driver; does not touch the bus.
    pub fn new(bus: B, sensor: SensorId) -> Self {
        Self {
            bus,
            sensor,
            phase: Phase::Reset,
            in_bank3: false,
        }
    }

    /// Returns the bus.
    pub fn release(self) -> B {
        self.bus
    }

    /// The next [`init_step`](Self::init_step) starts from the reset.
    pub fn restart(&mut self) {
        self.phase = Phase::Reset;
    }

    /// Whether the start has finished and [`Driver::read`] gives samples.
    #[must_use]
    pub fn is_ready(&self) -> bool {
        self.phase == Phase::Ready
    }

    fn read_regs(&mut self, reg: u8, buf: &mut [u8]) -> Result<(), DriverError> {
        self.bus
            .transaction(&mut [Operation::Write(&[reg | READ]), Operation::Read(buf)])
            .map_err(DriverError::spi)
    }

    fn read_reg(&mut self, reg: u8) -> Result<u8, DriverError> {
        let mut b = [0u8];
        self.read_regs(reg, &mut b)?;
        Ok(b[0])
    }

    fn write_reg(&mut self, reg: u8, value: u8) -> Result<(), DriverError> {
        self.bus
            .transaction(&mut [Operation::Write(&[reg, value])])
            .map_err(DriverError::spi)
    }

    fn bank(&mut self, bank3: bool) -> Result<(), DriverError> {
        self.write_reg(REG_BANK_SEL, if bank3 { BANK3 } else { BANK0 })?;
        self.in_bank3 = bank3;
        Ok(())
    }

    /// Starts a slave 4 transfer (bank 3 selected): a write of `value` to
    /// the AK09916's `reg`, or a read of it with `value` `None`.
    fn slv4(&mut self, reg: u8, value: Option<u8>) -> Result<(), DriverError> {
        match value {
            Some(v) => {
                self.write_reg(I2C_SLV4_ADDR, AK_ADDRESS)?;
                self.write_reg(I2C_SLV4_REG, reg)?;
                self.write_reg(I2C_SLV4_DO, v)?;
            }
            None => {
                self.write_reg(I2C_SLV4_ADDR, AK_ADDRESS | RNW)?;
                self.write_reg(I2C_SLV4_REG, reg)?;
            }
        }
        self.write_reg(I2C_SLV4_CTRL, SLV_EN | MST_DLY)
    }

    /// The last slave 4 transfer finished and was acknowledged (bank 0).
    fn slv4_done(&mut self) -> Result<(), DriverError> {
        let s = self.read_reg(I2C_MST_STATUS)?;
        if s & SLV4_NACK != 0 {
            Err(DriverError::I2c(I2cErrorKind::NoAcknowledge(
                NoAcknowledgeSource::Address,
            )))
        } else if s & SLV4_DONE == 0 {
            // The master never ran the transfer.
            Err(DriverError::I2c(I2cErrorKind::Other))
        } else {
            Ok(())
        }
    }

    /// One step of the start. `Ok(Some(ms))`: call again after `ms`
    /// milliseconds; `Ok(None)`: ready, [`Driver::read`] gives samples.
    /// After an error the next call starts again from the reset.
    ///
    /// # Errors
    /// Bus error, the ICM-20948's or the AK09916's identity, the AK09916
    /// not answering on the internal bus (`I2c(NoAcknowledge)`) or the
    /// master not running (`I2c(Other)`), or the mode not kept.
    pub fn init_step(&mut self) -> Result<Option<u32>, DriverError> {
        let r = self.phase_step();
        match r {
            Ok(Some(_)) => {}
            Ok(None) => self.phase = Phase::Ready,
            Err(_) => {
                self.phase = Phase::Reset;
                if self.in_bank3 {
                    // Back to bank 0 whatever happened.
                    let _ = self.bank(false);
                }
            }
        }
        r
    }

    fn phase_step(&mut self) -> Result<Option<u32>, DriverError> {
        match self.phase {
            Phase::Reset | Phase::Ready => {
                self.bank(false)?;
                self.write_reg(PWR_MGMT_1, DEVICE_RESET)?;
                self.phase = Phase::Master;
                Ok(Some(RESET_WAIT_MS))
            }
            Phase::Master => {
                let id = self.read_reg(WHO_AM_I)?;
                if id != WHO_AM_I_VALUE {
                    return Err(DriverError::WhoAmI {
                        expected: WHO_AM_I_VALUE,
                        got: id,
                    });
                }
                self.write_reg(PWR_MGMT_1, WAKE_AUTO_CLOCK)?;
                self.write_reg(LP_CONFIG, 0)?;
                self.write_reg(USER_CTRL, I2C_IF_DIS | I2C_MST_RST)?;
                self.phase = Phase::AkReset;
                Ok(Some(MASTER_WAIT_MS))
            }
            Phase::AkReset => {
                self.write_reg(USER_CTRL, I2C_IF_DIS | I2C_MST_EN)?;
                self.bank(true)?;
                self.write_reg(I2C_MST_CTRL, MST_CTRL)?;
                self.write_reg(I2C_MST_DELAY_CTRL, DELAY_SLV0_SLV4)?;
                self.slv4(CNTL3, Some(SRST))?;
                self.bank(false)?;
                self.phase = Phase::AkId;
                Ok(Some(AK_RESET_WAIT_MS))
            }
            Phase::AkId => {
                self.slv4_done()?;
                self.bank(true)?;
                self.slv4(WIA2, None)?;
                self.bank(false)?;
                self.phase = Phase::AkMode;
                Ok(Some(SLV4_WAIT_MS))
            }
            Phase::AkMode => {
                self.slv4_done()?;
                self.bank(true)?;
                let id = self.read_reg(I2C_SLV4_DI)?;
                if id != WIA2_VALUE {
                    return Err(DriverError::WhoAmI {
                        expected: WIA2_VALUE,
                        got: id,
                    });
                }
                self.slv4(CNTL2, Some(MODE_CONTINUOUS_4))?;
                self.bank(false)?;
                self.phase = Phase::AkModeKept;
                Ok(Some(SLV4_WAIT_MS))
            }
            Phase::AkModeKept => {
                self.slv4_done()?;
                self.bank(true)?;
                self.slv4(CNTL2, None)?;
                self.bank(false)?;
                self.phase = Phase::Stream;
                Ok(Some(SLV4_WAIT_MS))
            }
            Phase::Stream => {
                self.slv4_done()?;
                self.bank(true)?;
                let mode = self.read_reg(I2C_SLV4_DI)?;
                if mode != MODE_CONTINUOUS_4 {
                    return Err(DriverError::ConfigNotKept {
                        reg: CNTL2,
                        got: mode,
                    });
                }
                self.write_reg(I2C_SLV0_ADDR, AK_ADDRESS | RNW)?;
                self.write_reg(I2C_SLV0_REG, ST1)?;
                self.write_reg(I2C_SLV0_CTRL, SLV_EN | SAMPLE_LEN)?;
                self.bank(false)?;
                Ok(None)
            }
        }
    }

    /// The latest copy slave 0 made, in the ICM-20948's accelerometer axes.
    ///
    /// # Errors
    /// Bus error; the AK09916 did not acknowledge slave 0 since the last
    /// read (`I2c(NoAcknowledge)`); not started; no new measurement in
    /// the copy or a saturated one (`DataNotReady`, the sample is dropped).
    pub fn read_sample(&mut self, t: Timestamp) -> Result<MagSample, DriverError> {
        if self.phase != Phase::Ready {
            return Err(DriverError::NotInitialized);
        }
        if self.read_reg(I2C_MST_STATUS)? & SLV0_NACK != 0 {
            return Err(DriverError::I2c(I2cErrorKind::NoAcknowledge(
                NoAcknowledgeSource::Address,
            )));
        }
        let mut b = [0u8; SAMPLE_LEN as usize];
        self.read_regs(EXT_SLV_SENS_DATA_00, &mut b)?;
        if b[0] & DRDY == 0 || b[8] & HOFL != 0 {
            return Err(DriverError::DataNotReady);
        }
        Ok(MagSample {
            t,
            id: self.sensor,
            field_gauss: ak_to_accel_axes(Vec3::new(le_i16(&b, 1), le_i16(&b, 3), le_i16(&b, 5)))
                * GAUSS_PER_LSB,
        })
    }
}

/// The AK09916's axes into the ICM-20948 accelerometer's: x kept, y and z
/// negated.
#[must_use]
pub fn ak_to_accel_axes(v: Vec3) -> Vec3 {
    Vec3::new(v.x, -v.y, -v.z)
}

impl<B: SpiDevice> Mag for Driver<B> {
    fn init(&mut self) -> Result<(), DriverError> {
        self.restart();
        while let Some(ms) = self.init_step()? {
            self.bus
                .transaction(&mut [Operation::DelayNs(ms.saturating_mul(1_000_000))])
                .map_err(DriverError::spi)?;
        }
        Ok(())
    }

    fn read(&mut self, t: Timestamp) -> Result<MagSample, DriverError> {
        self.read_sample(t)
    }

    fn caps(&self) -> MagCaps {
        MagCaps {
            sample_rate_hz: 100.0,
            range_gauss: 49.12,
        }
    }
}

#[cfg(test)]
mod tests {
    use oxi_hal::spi::ErrorKind;

    use super::*;
    use crate::trace::TraceSpi;

    /// The whole start, as the chip and the AK09916 answer it.
    const BOOT: &str = "\
> W 0x7F 0x00            # bank 0
> W 0x06 0x80            # PWR_MGMT_1: device reset
> D 100000000
> R 0x00 -> 0xEA         # WHO_AM_I
> W 0x06 0x01            # PWR_MGMT_1: awake, auto clock
> W 0x05 0x00            # LP_CONFIG: master not duty-cycled
> W 0x03 0x12            # USER_CTRL: SPI only, master reset
> D 10000000
> W 0x03 0x30            # USER_CTRL: SPI only, master on
> W 0x7F 0x30            # bank 3
> W 0x01 0x17            # I2C_MST_CTRL: stop between reads, 345.6 kHz
> W 0x02 0x11            # I2C_MST_DELAY_CTRL: slaves 0 and 4 delayed
> W 0x13 0x0C            # SLV4 write to 0x0C
> W 0x14 0x32            #   CNTL3
> W 0x16 0x01            #   SRST
> W 0x15 0x8A            #   go, I2C_MST_DLY 10
> W 0x7F 0x00
> D 100000000
> R 0x17 -> 0x40         # I2C_MST_STATUS: SLV4 done
> W 0x7F 0x30
> W 0x13 0x8C            # SLV4 read from 0x0C
> W 0x14 0x01            #   WIA2
> W 0x15 0x8A
> W 0x7F 0x00
> D 50000000
> R 0x17 -> 0x40
> W 0x7F 0x30
> R 0x17 -> 0x09         # I2C_SLV4_DI: WIA2
> W 0x13 0x0C            # SLV4 write
> W 0x14 0x31            #   CNTL2
> W 0x16 0x08            #   continuous mode 4
> W 0x15 0x8A
> W 0x7F 0x00
> D 50000000
> R 0x17 -> 0x40
> W 0x7F 0x30
> W 0x13 0x8C            # SLV4 read CNTL2
> W 0x14 0x31
> W 0x15 0x8A
> W 0x7F 0x00
> D 50000000
> R 0x17 -> 0x40
> W 0x7F 0x30
> R 0x17 -> 0x08         # I2C_SLV4_DI: the mode kept
> W 0x03 0x8C            # SLV0 reads 0x0C
> W 0x04 0x10            #   from ST1
> W 0x05 0x89            #   9 bytes, enabled
> W 0x7F 0x00
";

    fn driver(trace: &str) -> Driver<TraceSpi<'_>> {
        Driver::new(TraceSpi::new(trace, READ), SensorId(1))
    }

    #[test]
    fn the_start_resets_identifies_both_chips_and_streams_st1_to_st2() {
        let mut d = driver(BOOT);
        assert_eq!(d.init(), Ok(()));
        assert!(d.is_ready());
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn the_start_in_steps_asks_for_the_waits_the_firmware_awaits() {
        // The same start without the delay lines: the waits are returned.
        let steps: std::string::String = BOOT
            .lines()
            .filter(|l| !l.starts_with("> D"))
            .map(|l| format!("{l}\n"))
            .collect();
        let mut d = driver(&steps);
        let mut waits = std::vec::Vec::new();
        while let Some(ms) = d.init_step().unwrap() {
            waits.push(ms);
        }
        assert_eq!(waits, [100, 10, 100, 50, 50, 50]);
        assert!(d.is_ready());
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_sample_is_scaled_and_turned_into_the_accelerometer_axes() {
        // AK x 200 counts = 0.3 G, y -100 = -0.15 G, z 300 = 0.45 G; in the
        // accelerometer's axes: (0.3, 0.15, -0.45). 0.58 G in all: a field
        // of the size the bench should see (0.2 .. 0.6 G).
        let t = format!(
            "{BOOT}> R 0x17 -> 0x00\n> R 0x3B -> 0x01 0xC8 0x00 0x9C 0xFF 0x2C 0x01 0x00 0x00\n"
        );
        let mut d = driver(&t);
        d.init().unwrap();
        let s = d.read(Timestamp::from_micros(7)).unwrap();
        assert!((s.field_gauss - Vec3::new(0.3, 0.15, -0.45)).max_abs() < 1e-6);
        assert_eq!(s.id, SensorId(1));
        assert_eq!(s.t, Timestamp::from_micros(7));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_copy_without_new_data_or_with_an_overflow_is_not_a_sample() {
        let t = format!(
            "{BOOT}> R 0x17 -> 0x00\n> R 0x3B -> 0x00 0x10 0 0 0 0 0 0 0\n\
             > R 0x17 -> 0x00\n> R 0x3B -> 0x01 0 0 0 0 0 0 0 0x08\n"
        );
        let mut d = driver(&t);
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_compass_that_stopped_answering_is_an_error_not_a_frozen_copy() {
        let t = format!("{BOOT}> R 0x17 -> 0x01\n");
        let mut d = driver(&t);
        d.init().unwrap();
        assert_eq!(
            d.read(Timestamp::ZERO),
            Err(DriverError::I2c(I2cErrorKind::NoAcknowledge(
                NoAcknowledgeSource::Address
            )))
        );
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn no_sample_before_the_start_has_finished() {
        let mut d = driver("");
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::NotInitialized));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn an_icm20649_is_not_taken_for_an_icm20948() {
        let mut d = driver("> W 0x7F 0x00\n> W 0x06 0x80\n> D 100000000\n> R 0x00 -> 0xE1\n");
        assert_eq!(
            d.init(),
            Err(DriverError::WhoAmI {
                expected: 0xEA,
                got: 0xE1
            })
        );
        assert_eq!(d.release().finish(), Ok(()));
    }

    /// `BOOT` up to and including the first status read, with `status`.
    fn boot_to_ak_reset_status(status: &str) -> String {
        let end = BOOT.find("> R 0x17 -> 0x40").unwrap();
        format!("{}> R 0x17 -> {status}\n", &BOOT[..end])
    }

    #[test]
    fn an_absent_compass_on_the_internal_bus_is_a_missing_acknowledge() {
        let t = boot_to_ak_reset_status("0x50");
        let mut d = driver(&t);
        assert_eq!(
            d.init(),
            Err(DriverError::I2c(I2cErrorKind::NoAcknowledge(
                NoAcknowledgeSource::Address
            )))
        );
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_master_that_never_ran_the_transfer_is_an_error() {
        let t = boot_to_ak_reset_status("0x00");
        let mut d = driver(&t);
        assert_eq!(d.init(), Err(DriverError::I2c(I2cErrorKind::Other)));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_wrong_compass_id_is_refused_and_the_chip_left_in_bank_0() {
        let t = BOOT.replace("> R 0x17 -> 0x09", "> R 0x17 -> 0x48");
        let end = t.find("> W 0x13 0x0C            # SLV4 write\n").unwrap();
        let t = format!("{}> W 0x7F 0x00\n", &t[..end]);
        let mut d = driver(&t);
        assert_eq!(
            d.init(),
            Err(DriverError::WhoAmI {
                expected: 0x09,
                got: 0x48
            })
        );
        assert!(!d.is_ready());
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_mode_not_kept_is_refused() {
        let t = BOOT.replace("> R 0x17 -> 0x08", "> R 0x17 -> 0x00");
        let end = t.find("> W 0x03 0x8C").unwrap();
        let t = format!("{}> W 0x7F 0x00\n", &t[..end]);
        let mut d = driver(&t);
        assert_eq!(
            d.init(),
            Err(DriverError::ConfigNotKept {
                reg: 0x31,
                got: 0x00
            })
        );
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn after_an_error_the_next_step_starts_from_the_reset() {
        let t = "> W 0x7F 0x00\n> W 0x06 0x80\n> R 0x00 -> 0x00\n> W 0x7F 0x00\n> W 0x06 0x80\n";
        let mut d = driver(t);
        assert_eq!(d.init_step(), Ok(Some(100)));
        assert!(d.init_step().is_err());
        assert_eq!(d.init_step(), Ok(Some(100)));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_bus_error_is_reported_not_hidden() {
        let mut d = driver("> W 0x7F 0x00\n");
        assert_eq!(d.init(), Err(DriverError::Spi(ErrorKind::Other)));
    }
}
