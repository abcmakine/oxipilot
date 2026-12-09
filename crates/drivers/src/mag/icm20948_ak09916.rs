// SPDX-License-Identifier: BSD-3-Clause
//! The AK09916 compass inside a TDK InvenSense ICM-20948, read over SPI
//! through the ICM-20948's own I2C master (its "auxiliary" bus).
//!
//! Read on the Cube Orange on 2026-11-27 (about 640 mG indoors, steady;
//! the heading against a compass and its sign when turning not checked
//! yet); written from the datasheet. On 2026-12-01 (CO16) the strength
//! read 353 to 1147 mG depending on how the board lay, steady at each
//! attitude: the driver keeps the magnitude of whatever field reaches the
//! chip (its axis change is a signed permutation, the scale and the byte
//! order are tested on raw words below), so the change is a field fixed to
//! the board at the chip, about 0.67 G against the Earth's 0.45..0.48 G (a
//! hard iron offset, removed only by calibration, `MAG_OFF_*`).
//! A first start on the Cube Orange (2026-11-27, using slave 4 and
//! `LP_CONFIG` 0) never saw slave 4 finish ("idle"); this sequence
//! follows the one PX4 runs on the same chip instead (see below).
//!
//! Written from the ICM-20948 datasheet DS-000189 rev 1.3 (register map of
//! banks 0 and 3, section 4.12 on the auxiliary bus over SPI, section 13
//! for the AK09916); the AK09916 registers are those of
//! [`ak09916`](crate::mag::ak09916). PX4's driver for the same part was
//! read for behaviour, register names and numbers only (reading log in
//! `docs/clean-room-policy.md`); no vendor or third-party driver code
//! was used (clean room).
//!
//! The AK09916 is not on the SPI bus: it sits on the ICM-20948's internal
//! I2C bus at 0x0C. Over SPI the datasheet's way to reach it is the I2C
//! master's slaves: here slave 0 alone, as PX4 does. Each slot the master
//! runs slave 0: a read copies `LENG` bytes of the AK09916 into
//! `EXT_SLV_SENS_DATA_00..`, a write sends `I2C_SLV0_DO`. Every check of
//! the start reads that copy, so a master that does not run shows as a
//! copy that stays 0 ("idle"), a compass that does not answer as
//! `I2C_SLV0_NACK`. A write repeats at every slot until slave 0 is set up
//! for the next transfer, so a write step is short (one wait).
//!
//! Start: reset and 100 ms; `WHO_AM_I` 0xEA; wake (`CLKSEL` 1), gyro and
//! accelerometer on (`PWR_MGMT_2` 0: with the gyro on, the master runs at
//! the gyro's output rate, datasheet `I2C_MST_ODR_CONFIG`), 20 ms, master
//! on with the interface in SPI only and the master reset in the same
//! write, read back with `REG_BANK_SEL` and written again (up to three
//! times, then "not kept") until the master bits hold, 100 ms (as PX4);
//! `LP_CONFIG` is left at its reset value. Master at 345.6
//! kHz with a stop between reads; slave 0 every 11th slot of the gyro's
//! 1125 Hz, about 102 Hz (`I2C_MST_DLY` 10). Then slave 0 reads `WIA2`
//! (0x09), writes `CNTL2` power-down then mode 4 (100 Hz), reads `CNTL2`
//! back, and finally copies the 9 bytes `ST1`..`ST2` at every slot, which
//! [`Driver::read`] fetches in one SPI burst (reading through `ST2`
//! releases the AK09916's data lock). The gyro and accelerometer are not
//! configured or read: this driver is the compass only.
//!
//! When the same chip is the vehicle's IMU, its IMU driver has reset and
//! configured it first: [`Driver::beside_imu`] starts at the wake (bank 0
//! selected, `WHO_AM_I`, the same wake values), never resets, and leaves
//! banks 0 and 2 as the IMU driver set them; its reads after the start
//! stay in bank 0.
//!
//! [`Driver::init_step`] returns each wait for the firmware to await;
//! [`Mag::init`] runs the same steps with SPI delay operations. At a failed
//! check, [`Driver::regs`] keeps `USER_CTRL`, `PWR_MGMT_1` and
//! `I2C_MST_STATUS` as read there, for the status line.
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
    BANK0, PWR_MGMT_1, PWR_MGMT_2, READ, REG_BANK_SEL, RESET_DELAY_NS, USER_CTRL, WHO_AM_I,
};
use crate::imu::icm20948::WHO_AM_I_VALUE;
use crate::mag::ak09916::{CNTL2, GAUSS_PER_LSB, MODE_CONTINUOUS_4, ST1, WIA2, WIA2_VALUE};
use crate::mag::{Mag, MagCaps, le_i16};

/// The AK09916's address on the ICM-20948's internal bus.
pub const AK_ADDRESS: u8 = 0x0C;

/// Bank 0 `I2C_MST_STATUS`: `I2C_SLV0_NACK` bit 0 (cleared when read).
pub const I2C_MST_STATUS: u8 = 0x17;
/// Bank 0 `EXT_SLV_SENS_DATA_00`: the first byte slave 0 read.
pub const EXT_SLV_SENS_DATA_00: u8 = 0x3B;

/// `REG_BANK_SEL` value of bank 3.
pub const BANK3: u8 = 0x30;
/// Bank 3 `I2C_MST_CTRL`: `I2C_MST_P_NSR` bit 4, `I2C_MST_CLK` [3:0].
pub const I2C_MST_CTRL: u8 = 0x01;
/// Bank 3 `I2C_MST_DELAY_CTRL`: `I2C_SLVn_DELAY_EN` bit n.
pub const I2C_MST_DELAY_CTRL: u8 = 0x02;
/// Bank 3 `I2C_SLV0_ADDR`: `I2C_SLV0_RNW` bit 7, address [6:0].
pub const I2C_SLV0_ADDR: u8 = 0x03;
/// Bank 3 `I2C_SLV0_REG`.
pub const I2C_SLV0_REG: u8 = 0x04;
/// Bank 3 `I2C_SLV0_CTRL`: `I2C_SLV0_EN` bit 7, `I2C_SLV0_LENG` [3:0].
pub const I2C_SLV0_CTRL: u8 = 0x05;
/// Bank 3 `I2C_SLV0_DO`: the byte slave 0 writes.
pub const I2C_SLV0_DO: u8 = 0x06;
/// Bank 3 `I2C_SLV4_CTRL`: `I2C_SLV4_DLY` [4:0], the delay of every slave.
pub const I2C_SLV4_CTRL: u8 = 0x15;

/// Awake, `CLKSEL` 1 (best available clock).
const WAKE_AUTO_CLOCK: u8 = 0x01;
const DEVICE_RESET: u8 = 0x80;
/// Gyro and accelerometer on.
const ALL_ON: u8 = 0x00;
/// Master on, interface in SPI only, master reset.
const MASTER_ON_RESET: u8 = 0x20 | 0x10 | 0x02;
/// Stop between slave reads, 345.6 kHz (the datasheet's setting for at
/// most 400 kHz).
const MST_CTRL: u8 = 0x10 | 0x07;
/// The delay applies to slave 0.
const DELAY_SLV0: u8 = 0x01;
/// `I2C_SLV4_DLY`: delayed slaves run every (1 + 10)th master slot.
const MST_DLY: u8 = 10;
const SLV_EN: u8 = 0x80;
const RNW: u8 = 0x80;
/// The 9 bytes `ST1`..`ST2`.
const SAMPLE_LEN: u8 = 9;
/// `CNTL2` power-down.
const MODE_POWER_DOWN: u8 = 0x00;

const SLV0_NACK: u8 = 0x01;
const DRDY: u8 = 0x01;
const HOFL: u8 = 0x08;

/// After the ICM-20948's reset: the datasheet's start-up time.
const RESET_WAIT_MS: u32 = RESET_DELAY_NS / 1_000_000;
/// After the master is switched on and reset (PX4's wait).
const MASTER_WAIT_MS: u32 = 100;
/// After the wake, before `USER_CTRL` is written.
const WAKE_WAIT_MS: u32 = 20;
/// `USER_CTRL` writes before it counts as not kept.
const USER_CTRL_TRIES: u8 = 3;
/// The master and SPI-only bits `USER_CTRL` must keep.
const MASTER_BITS: u8 = 0x20 | 0x10;
/// After slave 0 is set up: several of its slots (~10 ms each).
const SLOT_WAIT_MS: u32 = 40;

/// Where the start is.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Phase {
    Reset,
    Wake,
    MasterOn,
    Master,
    AkId,
    AkMode,
    AkModeRead,
    Stream,
    Ready,
}

/// The AK09916 inside an ICM-20948, over the ICM-20948's SPI interface.
pub struct Driver<B> {
    bus: B,
    sensor: SensorId,
    phase: Phase,
    in_bank3: bool,
    /// The IMU part was started by its own driver: no reset.
    beside_imu: bool,
    regs: [u8; 3],
    after_write: [u8; 2],
    overflows: u32,
}

impl<B: SpiDevice> Driver<B> {
    /// Creates the driver; does not touch the bus.
    pub fn new(bus: B, sensor: SensorId) -> Self {
        Self {
            bus,
            sensor,
            phase: Phase::Reset,
            in_bank3: false,
            beside_imu: false,
            regs: [0; 3],
            after_write: [0; 2],
            overflows: 0,
        }
    }

    /// Creates the driver for a chip whose IMU part its own driver has
    /// already started (reset, woken, ranges set): the start skips the
    /// reset, so the IMU's configuration stays, and wakes the chip with
    /// the values the IMU driver wrote. Does not touch the bus.
    pub fn beside_imu(bus: B, sensor: SensorId) -> Self {
        let mut d = Self::new(bus, sensor);
        d.beside_imu = true;
        d.phase = Phase::Wake;
        d
    }

    /// Returns the bus.
    pub fn release(self) -> B {
        self.bus
    }

    /// Where a start begins: the reset, or the wake beside an IMU driver.
    fn first(&self) -> Phase {
        if self.beside_imu {
            Phase::Wake
        } else {
            Phase::Reset
        }
    }

    /// The next [`init_step`](Self::init_step) starts from the reset (from
    /// the wake beside an IMU driver).
    pub fn restart(&mut self) {
        self.phase = self.first();
    }

    /// Whether the start has finished and [`Driver::read`] gives samples.
    #[must_use]
    pub fn is_ready(&self) -> bool {
        self.phase == Phase::Ready
    }

    /// `USER_CTRL`, `PWR_MGMT_1` and `I2C_MST_STATUS` as read at the last
    /// check of the start (zeros before the first).
    #[must_use]
    pub fn regs(&self) -> [u8; 3] {
        self.regs
    }

    /// Copies dropped because the AK09916 flagged a magnetic overflow
    /// (`ST2` `HOFL`: the field beyond its ±4912 µT range), since power-up.
    /// They are not read errors, so they were invisible; a compass that
    /// overflows is next to a magnet or a large current.
    #[must_use]
    pub fn overflows(&self) -> u32 {
        self.overflows
    }

    /// `REG_BANK_SEL` and `USER_CTRL` read right after the last write of
    /// `USER_CTRL` (zeros before it).
    #[must_use]
    pub fn after_write(&self) -> [u8; 2] {
        self.after_write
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

    /// Sets slave 0 up (bank 3 selected): a read of `len` bytes from the
    /// AK09916's `reg`, or with `write` a write of that byte to it.
    fn slv0(&mut self, reg: u8, len: u8, write: Option<u8>) -> Result<(), DriverError> {
        match write {
            Some(v) => {
                self.write_reg(I2C_SLV0_ADDR, AK_ADDRESS)?;
                self.write_reg(I2C_SLV0_REG, reg)?;
                self.write_reg(I2C_SLV0_DO, v)?;
            }
            None => {
                self.write_reg(I2C_SLV0_ADDR, AK_ADDRESS | RNW)?;
                self.write_reg(I2C_SLV0_REG, reg)?;
            }
        }
        self.write_reg(I2C_SLV0_CTRL, SLV_EN | len)
    }

    /// The byte slave 0 copied (bank 0), after the master's status: the
    /// compass not acknowledging, or a copy that stayed 0 while `want` is
    /// not 0 (the master did not run), is an error.
    fn copied(&mut self, want: u8) -> Result<u8, DriverError> {
        let status = self.read_reg(I2C_MST_STATUS)?;
        let user = self.read_reg(USER_CTRL)?;
        let power = self.read_reg(PWR_MGMT_1)?;
        self.regs = [user, power, status];
        if status & SLV0_NACK != 0 {
            return Err(DriverError::I2c(I2cErrorKind::NoAcknowledge(
                NoAcknowledgeSource::Address,
            )));
        }
        let got = self.read_reg(EXT_SLV_SENS_DATA_00)?;
        if got == 0 && want != 0 {
            // Nothing was ever copied: the master did not run slave 0.
            return Err(DriverError::I2c(I2cErrorKind::Other));
        }
        Ok(got)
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
        if self.phase == Phase::Ready {
            self.phase = self.first();
        }
        let r = self.phase_step();
        match r {
            Ok(Some(_)) => {}
            Ok(None) => self.phase = Phase::Ready,
            Err(_) => {
                self.phase = self.first();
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
                self.phase = Phase::Wake;
                Ok(Some(RESET_WAIT_MS))
            }
            Phase::Wake => {
                if self.beside_imu {
                    self.bank(false)?;
                }
                let id = self.read_reg(WHO_AM_I)?;
                if id != WHO_AM_I_VALUE {
                    return Err(DriverError::WhoAmI {
                        expected: WHO_AM_I_VALUE,
                        got: id,
                    });
                }
                self.write_reg(PWR_MGMT_1, WAKE_AUTO_CLOCK)?;
                self.write_reg(PWR_MGMT_2, ALL_ON)?;
                self.phase = Phase::MasterOn;
                Ok(Some(WAKE_WAIT_MS))
            }
            Phase::MasterOn => {
                // Written and read back, again without the master reset
                // when it did not hold (PX4 also writes its configuration
                // until it reads back).
                let mut value = MASTER_ON_RESET;
                for _ in 0..USER_CTRL_TRIES {
                    self.write_reg(USER_CTRL, value)?;
                    let bank = self.read_reg(REG_BANK_SEL)?;
                    let user = self.read_reg(USER_CTRL)?;
                    self.after_write = [bank, user];
                    if user & MASTER_BITS == MASTER_BITS {
                        self.phase = Phase::Master;
                        return Ok(Some(MASTER_WAIT_MS));
                    }
                    value = MASTER_BITS;
                }
                Err(DriverError::ConfigNotKept {
                    reg: USER_CTRL,
                    got: self.after_write[1],
                })
            }
            Phase::Master => {
                self.bank(true)?;
                self.write_reg(I2C_MST_CTRL, MST_CTRL)?;
                self.write_reg(I2C_MST_DELAY_CTRL, DELAY_SLV0)?;
                self.write_reg(I2C_SLV4_CTRL, MST_DLY)?;
                self.slv0(WIA2, 1, None)?;
                self.bank(false)?;
                self.phase = Phase::AkId;
                Ok(Some(SLOT_WAIT_MS))
            }
            Phase::AkId => {
                let id = self.copied(WIA2_VALUE)?;
                if id != WIA2_VALUE {
                    return Err(DriverError::WhoAmI {
                        expected: WIA2_VALUE,
                        got: id,
                    });
                }
                self.bank(true)?;
                self.slv0(CNTL2, 1, Some(MODE_POWER_DOWN))?;
                self.bank(false)?;
                self.phase = Phase::AkMode;
                Ok(Some(SLOT_WAIT_MS))
            }
            Phase::AkMode => {
                self.bank(true)?;
                self.write_reg(I2C_SLV0_DO, MODE_CONTINUOUS_4)?;
                self.bank(false)?;
                self.phase = Phase::AkModeRead;
                Ok(Some(SLOT_WAIT_MS))
            }
            Phase::AkModeRead => {
                self.bank(true)?;
                self.slv0(CNTL2, 1, None)?;
                self.bank(false)?;
                self.phase = Phase::Stream;
                Ok(Some(SLOT_WAIT_MS))
            }
            Phase::Stream => {
                let mode = self.copied(MODE_CONTINUOUS_4)?;
                if mode != MODE_CONTINUOUS_4 {
                    return Err(DriverError::ConfigNotKept {
                        reg: CNTL2,
                        got: mode,
                    });
                }
                self.bank(true)?;
                self.slv0(ST1, SAMPLE_LEN, None)?;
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
        if b[8] & HOFL != 0 {
            self.overflows = self.overflows.saturating_add(1);
            return Err(DriverError::DataNotReady);
        }
        if b[0] & DRDY == 0 {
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

    /// The start up to the identity check's reads.
    const TO_ID: &str = "\
> W 0x7F 0x00            # bank 0
> W 0x06 0x80            # PWR_MGMT_1: device reset
> D 100000000
> R 0x00 -> 0xEA         # WHO_AM_I
> W 0x06 0x01            # PWR_MGMT_1: awake, auto clock
> W 0x07 0x00            # PWR_MGMT_2: gyro and accel on
> D 20000000
> W 0x03 0x32            # USER_CTRL: master on, SPI only, master reset
> R 0x7F -> 0x00         # REG_BANK_SEL: bank 0
> R 0x03 -> 0x30         # USER_CTRL kept (the reset bit clears itself)
> D 100000000
> W 0x7F 0x30            # bank 3
> W 0x01 0x17            # I2C_MST_CTRL: stop between reads, 345.6 kHz
> W 0x02 0x01            # I2C_MST_DELAY_CTRL: slave 0 delayed
> W 0x15 0x0A            # I2C_SLV4_CTRL: I2C_SLV4_DLY 10
> W 0x03 0x8C            # SLV0 reads 0x0C
> W 0x04 0x01            #   WIA2
> W 0x05 0x81            #   1 byte, enabled
> W 0x7F 0x00
> D 40000000
> R 0x17 -> 0x00         # I2C_MST_STATUS
> R 0x03 -> 0x30         # USER_CTRL
> R 0x06 -> 0x01         # PWR_MGMT_1
";

    /// The rest of the start after the identity's copied byte.
    const AFTER_ID: &str = "\
> W 0x7F 0x30
> W 0x03 0x0C            # SLV0 writes 0x0C
> W 0x04 0x31            #   CNTL2
> W 0x06 0x00            #   power-down
> W 0x05 0x81
> W 0x7F 0x00
> D 40000000
> W 0x7F 0x30
> W 0x06 0x08            # SLV0_DO: continuous mode 4
> W 0x7F 0x00
> D 40000000
> W 0x7F 0x30
> W 0x03 0x8C            # SLV0 reads CNTL2
> W 0x04 0x31
> W 0x05 0x81
> W 0x7F 0x00
> D 40000000
> R 0x17 -> 0x00
> R 0x03 -> 0x30
> R 0x06 -> 0x01
> R 0x3B -> 0x08         # the mode kept
> W 0x7F 0x30
> W 0x03 0x8C            # SLV0 reads 0x0C
> W 0x04 0x10            #   from ST1
> W 0x05 0x89            #   9 bytes, enabled
> W 0x7F 0x00
";

    fn boot() -> std::string::String {
        format!("{TO_ID}> R 0x3B -> 0x09\n{AFTER_ID}")
    }

    fn driver(trace: &str) -> Driver<TraceSpi<'_>> {
        Driver::new(TraceSpi::new(trace, READ), SensorId(1))
    }

    #[test]
    fn the_start_wakes_the_master_identifies_the_compass_and_streams_st1_to_st2() {
        let t = boot();
        let mut d = driver(&t);
        assert_eq!(d.init(), Ok(()));
        assert!(d.is_ready());
        assert_eq!(d.regs(), [0x30, 0x01, 0x00]);
        assert_eq!(d.after_write(), [0x00, 0x30]);
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn beside_an_imu_driver_the_start_does_not_reset_the_chip() {
        let t = boot().replace(
            "> W 0x06 0x80            # PWR_MGMT_1: device reset
> D 100000000
",
            "",
        );
        let mut d = Driver::beside_imu(TraceSpi::new(&t, READ), SensorId(1));
        assert_eq!(d.init(), Ok(()));
        assert!(d.is_ready());
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_user_ctrl_write_that_did_not_hold_is_written_again() {
        let t = boot().replace(
            "> R 0x03 -> 0x30         # USER_CTRL kept (the reset bit clears itself)
",
            "> R 0x03 -> 0x00
> W 0x03 0x30
> R 0x7F -> 0x00
> R 0x03 -> 0x30
",
        );
        let mut d = driver(&t);
        assert_eq!(d.init(), Ok(()));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_user_ctrl_that_never_holds_is_a_register_not_kept() {
        let end = TO_ID.find("> W 0x03 0x32").unwrap();
        let t = format!(
            "{}> W 0x03 0x32
> R 0x7F -> 0x00
> R 0x03 -> 0x00
             > W 0x03 0x30
> R 0x7F -> 0x00
> R 0x03 -> 0x00
             > W 0x03 0x30
> R 0x7F -> 0x00
> R 0x03 -> 0x00
",
            &TO_ID[..end]
        );
        let mut d = driver(&t);
        assert_eq!(
            d.init(),
            Err(DriverError::ConfigNotKept {
                reg: 0x03,
                got: 0x00
            })
        );
        assert_eq!(d.after_write(), [0x00, 0x00]);
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn the_start_in_steps_asks_for_the_waits_the_firmware_awaits() {
        let steps: std::string::String = boot()
            .lines()
            .filter(|l| !l.starts_with("> D"))
            .map(|l| format!("{l}\n"))
            .collect();
        let mut d = driver(&steps);
        let mut waits = std::vec::Vec::new();
        while let Some(ms) = d.init_step().unwrap() {
            waits.push(ms);
        }
        assert_eq!(waits, [100, 20, 100, 40, 40, 40, 40]);
        assert!(d.is_ready());
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_sample_is_scaled_and_turned_into_the_accelerometer_axes() {
        // AK x 200 counts = 0.3 G, y -100 = -0.15 G, z 300 = 0.45 G; in the
        // accelerometer's axes: (0.3, 0.15, -0.45). 0.58 G in all: a field
        // of the size the bench should see (0.2 .. 0.6 G).
        let t = format!(
            "{}> R 0x17 -> 0x00\n> R 0x3B -> 0x01 0xC8 0x00 0x9C 0xFF 0x2C 0x01 0x00 0x00\n",
            boot()
        );
        let mut d = driver(&t);
        d.init().unwrap();
        let s = d.read(Timestamp::from_micros(7)).unwrap();
        assert!((s.field_gauss - Vec3::new(0.3, 0.15, -0.45)).max_abs() < 1e-6);
        assert_eq!(s.id, SensorId(1));
        assert_eq!(s.t, Timestamp::from_micros(7));
        assert_eq!(d.release().finish(), Ok(()));
    }

    /// The copy of a field `v` (gauss, in the AK09916's own axes) as the
    /// chip gives it: `ST1` with `DRDY`, x, y and z in little-endian
    /// counts, `TMPS`, `ST2`.
    fn raw_words(v: Vec3) -> std::string::String {
        #[allow(clippy::cast_possible_truncation, reason = "test counts")]
        let c = |g: f32| (libm_round(g / GAUSS_PER_LSB) as i16).to_le_bytes();
        let (x, y, z) = (c(v.x), c(v.y), c(v.z));
        format!(
            "> R 0x17 -> 0x00
> R 0x3B -> 0x01 {:#04X} {:#04X} {:#04X} {:#04X} {:#04X} {:#04X} 0x00 0x00
",
            x[0], x[1], y[0], y[1], z[0], z[1]
        )
    }

    fn libm_round(x: f32) -> f32 {
        if x >= 0.0 {
            (x + 0.5).trunc()
        } else {
            (x - 0.5).trunc()
        }
    }

    /// A vector turned by yaw `y` then pitch `p` (rad): the Earth's field
    /// as a board laid in another attitude sees it.
    fn turned(v: Vec3, y: f32, p: f32) -> Vec3 {
        let (sy, cy) = (y.sin(), y.cos());
        let (sp, cp) = (p.sin(), p.cos());
        let a = Vec3::new(cy * v.x - sy * v.y, sy * v.x + cy * v.y, v.z);
        Vec3::new(cp * a.x + sp * a.z, a.y, -sp * a.x + cp * a.z)
    }

    /// Strengths, G, the driver reports for a field seen in 48 attitudes,
    /// with a field `offset` fixed to the chip added.
    fn strengths(offset: Vec3) -> std::vec::Vec<f32> {
        let earth = Vec3::new(0.20, 0.03, 0.43); // 0.476 G, inclined 65 deg
        let mut words = boot();
        let mut fields = std::vec::Vec::new();
        for i in 0..8u8 {
            for j in 0..6u8 {
                let v = turned(earth, f32::from(i) * 0.785, f32::from(j) * 1.05 - 2.6) + offset;
                words.push_str(&raw_words(v));
                fields.push(v);
            }
        }
        let mut d = driver(&words);
        d.init().unwrap();
        let out = fields
            .iter()
            .map(|_| {
                let f = d.read(Timestamp::ZERO).unwrap().field_gauss;
                (f.x * f.x + f.y * f.y + f.z * f.z).sqrt()
            })
            .collect();
        assert_eq!(d.release().finish(), Ok(()));
        out
    }

    #[test]
    fn raw_words_of_one_field_in_every_attitude_give_one_strength() {
        // Negative counts (sign extension), the byte order and the scale:
        // the strength stays within the counts' rounding whatever the
        // attitude, so the driver cannot make it change.
        let s = strengths(Vec3::ZERO);
        let (lo, hi) = s
            .iter()
            .fold((f32::MAX, 0.0f32), |(l, h), &x| (l.min(x), h.max(x)));
        assert!(hi - lo < 0.003, "{lo}..{hi} G");
        assert!((lo - 0.476).abs() < 0.003, "{lo} G");
    }

    #[test]
    fn a_field_fixed_to_the_chip_makes_the_strength_follow_the_attitude() {
        // The bench (CO16): 353 to 1147 mG as the board lay, steady at each
        // attitude. A 0.67 G field fixed to the chip plus the Earth's 0.48
        // spans that range; nothing in the driver does.
        let s = strengths(Vec3::new(0.45, -0.40, 0.28));
        let (lo, hi) = s
            .iter()
            .fold((f32::MAX, 0.0f32), |(l, h), &x| (l.min(x), h.max(x)));
        assert!(lo < 0.40 && hi > 1.05, "{lo}..{hi} G");
    }

    #[test]
    fn an_overflow_is_dropped_and_counted() {
        let t = format!(
            "{}> R 0x17 -> 0x00
> R 0x3B -> 0x01 0 0 0 0 0 0 0 0x08
             > R 0x17 -> 0x00
> R 0x3B -> 0x00 0 0 0 0 0 0 0 0
",
            boot()
        );
        let mut d = driver(&t);
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(d.overflows(), 1);
        // No new data is not an overflow.
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(d.overflows(), 1);
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_copy_without_new_data_or_with_an_overflow_is_not_a_sample() {
        let t = format!(
            "{}> R 0x17 -> 0x00\n> R 0x3B -> 0x00 0x10 0 0 0 0 0 0 0\n\
             > R 0x17 -> 0x00\n> R 0x3B -> 0x01 0 0 0 0 0 0 0 0x08\n",
            boot()
        );
        let mut d = driver(&t);
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_compass_that_stopped_answering_is_an_error_not_a_frozen_copy() {
        let t = format!("{}> R 0x17 -> 0x01\n", boot());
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

    #[test]
    fn a_master_that_never_copied_anything_is_idle_and_keeps_its_registers() {
        // USER_CTRL read back 0x10: the master is off.
        let t = format!(
            "{}> R 0x3B -> 0x00\n",
            TO_ID.replace(
                "> R 0x03 -> 0x30         # USER_CTRL\n",
                "> R 0x03 -> 0x10\n"
            )
        );
        let mut d = driver(&t);
        assert_eq!(d.init(), Err(DriverError::I2c(I2cErrorKind::Other)));
        assert_eq!(d.regs(), [0x10, 0x01, 0x00]);
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn an_absent_compass_on_the_internal_bus_is_a_missing_acknowledge() {
        let t = TO_ID.replace("> R 0x17 -> 0x00", "> R 0x17 -> 0x01");
        let mut d = driver(&t);
        assert_eq!(
            d.init(),
            Err(DriverError::I2c(I2cErrorKind::NoAcknowledge(
                NoAcknowledgeSource::Address
            )))
        );
        assert_eq!(d.regs(), [0x30, 0x01, 0x01]);
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_wrong_compass_id_is_refused() {
        let t = format!("{TO_ID}> R 0x3B -> 0x48\n");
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
    fn a_mode_not_kept_is_refused_and_the_chip_left_in_bank_0() {
        let t = boot();
        let end = t.find("> R 0x3B -> 0x08").unwrap();
        let t = format!("{}> R 0x3B -> 0x01\n", &t[..end]);
        let mut d = driver(&t);
        assert_eq!(
            d.init(),
            Err(DriverError::ConfigNotKept {
                reg: 0x31,
                got: 0x01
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
