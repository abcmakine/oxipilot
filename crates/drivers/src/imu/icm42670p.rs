// SPDX-License-Identifier: BSD-3-Clause
//! TDK InvenSense ICM-42670-P 6-axis IMU over SPI.
//!
//! Not verified on hardware as of 2026-11-27; written from facts.
//!
//! The register map is not the ICM-426xx one (`imu::icm426xx`): the
//! configuration and data registers sit at other addresses. Facts from
//! PX4's register header and driver for this chip (BSD-3-Clause; reading
//! log of 2026-11-27), no code copied (clean room): `WHO_AM_I` 0x75 =
//! 0x67; soft reset by `SIGNAL_PATH_RESET` 0x02 bit 4, 1 ms to take
//! effect; `PWR_MGMT0` 0x1F (gyro and accel low-noise, 11/11);
//! `GYRO_CONFIG0` 0x20 and `ACCEL_CONFIG0` 0x21 (full scale [6:5], 000 =
//! ±2000 °/s and ±16 g; rate [3:0], 0101 = 1600 Hz); temperature at
//! `TEMP_DATA1` 0x09, raw / 128 + 25 °C; 30 ms gyro start-up. PX4 reads
//! the FIFO only; the data-ready status (`INT_STATUS_DRDY` 0x39, bit 0,
//! cleared on read) and the data register order after the temperature
//! (accel X..Z from 0x0B, gyro X..Z from 0x11, big endian) are the TDK
//! register map's (DS-000451, from the author's knowledge of it; to be
//! confirmed on a board).

use core_types::{ImuSample, SensorId, Timestamp, Vec3};
use oxi_hal::spi::{Operation, SpiDevice};

use crate::DriverError;
use crate::imu::{Imu, ImuCaps};

/// SPI read flag.
pub const READ: u8 = 0x80;
/// `SIGNAL_PATH_RESET`; bit 4 = soft reset.
pub const SIGNAL_PATH_RESET: u8 = 0x02;
/// `TEMP_DATA1`, first of the 14 data bytes.
pub const TEMP_DATA1: u8 = 0x09;
/// `PWR_MGMT0`.
pub const PWR_MGMT0: u8 = 0x1F;
/// `GYRO_CONFIG0`.
pub const GYRO_CONFIG0: u8 = 0x20;
/// `ACCEL_CONFIG0`.
pub const ACCEL_CONFIG0: u8 = 0x21;
/// `INT_STATUS_DRDY`; bit 0 = data ready.
pub const INT_STATUS_DRDY: u8 = 0x39;
/// `WHO_AM_I`.
pub const WHO_AM_I: u8 = 0x75;
/// Expected `WHO_AM_I`.
pub const WHO_AM_I_VALUE: u8 = 0x67;

const SOFT_RESET: u8 = 0x10;
/// Wait after the soft reset, ns.
pub const RESET_DELAY_NS: u32 = 1_000_000;
/// Widest range (000) | 1600 Hz (0101).
const WIDEST_1600HZ: u8 = 0x05;
const LOW_NOISE: u8 = 0x0F;
/// No register access for 200 µs after a `PWR_MGMT0` change.
pub const POWER_ON_DELAY_NS: u32 = 200_000;
const DATA_RDY: u8 = 0x01;
const INVALID: i16 = i16::MIN;

const GYRO_RPS_PER_LSB: f32 = core::f32::consts::PI / 180.0 / 16.4;
const ACCEL_MPS2_PER_LSB: f32 = 9.806_65 / 2048.0;
const TEMP_LSB_PER_C: f32 = 128.0;
const TEMP_OFFSET_C: f32 = 25.0;

/// ICM-42670-P driver.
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

    fn delay(&mut self, ns: u32) -> Result<(), DriverError> {
        self.bus
            .transaction(&mut [Operation::DelayNs(ns)])
            .map_err(DriverError::spi)
    }
}

impl<B: SpiDevice> Imu for Driver<B> {
    fn init(&mut self) -> Result<(), DriverError> {
        self.ready = false;
        self.write_reg(SIGNAL_PATH_RESET, SOFT_RESET)?;
        self.delay(RESET_DELAY_NS)?;
        let mut id = [0u8];
        self.read_regs(WHO_AM_I, &mut id)?;
        if id[0] != WHO_AM_I_VALUE {
            return Err(DriverError::WhoAmI {
                expected: WHO_AM_I_VALUE,
                got: id[0],
            });
        }
        self.write_reg(GYRO_CONFIG0, WIDEST_1600HZ)?;
        self.write_reg(ACCEL_CONFIG0, WIDEST_1600HZ)?;
        self.write_reg(PWR_MGMT0, LOW_NOISE)?;
        self.delay(POWER_ON_DELAY_NS)?;
        self.ready = true;
        Ok(())
    }

    #[inline(never)]
    fn read(&mut self, t: Timestamp) -> Result<ImuSample, DriverError> {
        if !self.ready {
            return Err(DriverError::NotInitialized);
        }
        let mut status = [0u8];
        self.read_regs(INT_STATUS_DRDY, &mut status)?;
        if status[0] & DATA_RDY == 0 {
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
        Ok(ImuSample {
            t,
            id: self.sensor,
            accel_mps2: Vec3::new(f(1), f(2), f(3)) * ACCEL_MPS2_PER_LSB,
            gyro_rps: Vec3::new(f(4), f(5), f(6)) * GYRO_RPS_PER_LSB,
            temp_c: f(0) / TEMP_LSB_PER_C + TEMP_OFFSET_C,
            gyro_clipped: super::clipped([raw(4), raw(5), raw(6)]),
            accel_clipped: super::clipped([raw(1), raw(2), raw(3)]),
        })
    }

    fn caps(&self) -> ImuCaps {
        ImuCaps {
            sample_rate_hz: 1600.0,
            gyro_range_rps: 2000.0 * core::f32::consts::PI / 180.0,
            accel_range_mps2: 16.0 * 9.806_65,
            internal_lpf_hz: 0.0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::trace::TraceSpi;

    const BOOT: &str = "> W 0x02 0x10\n> D 1000000\n> R 0x75 -> 0x67\n\
        > W 0x20 0x05\n> W 0x21 0x05\n> W 0x1F 0x0F\n> D 200000\n";

    fn driver(trace: &str) -> Driver<TraceSpi<'_>> {
        Driver::new(TraceSpi::new(trace, READ), SensorId(0))
    }

    #[test]
    fn boot_resets_through_the_signal_path_register() {
        let mut d = driver(BOOT);
        assert_eq!(d.init(), Ok(()));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_sample_is_scaled_to_si_units() {
        // temp 1280 (35 C), accel y -2048 (-1 g), gyro z 164 (10 dps).
        let t = format!(
            "{BOOT}> R 0x39 -> 0x01\n> R 0x09 -> 0x05 0x00 0 0 0xF8 0x00 0 0 0 0 0 0 0x00 0xA4\n"
        );
        let mut d = driver(&t);
        d.init().unwrap();
        let s = d.read(Timestamp::from_micros(9)).unwrap();
        assert!((s.accel_mps2 - Vec3::new(0.0, -9.806_65, 0.0)).max_abs() < 1e-4);
        assert!((s.gyro_rps - Vec3::new(0.0, 0.0, 10.0_f32.to_radians())).max_abs() < 1e-4);
        assert!((s.temp_c - 35.0).abs() < 1e-4);
        assert_eq!(s.t, Timestamp::from_micros(9));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn an_icm42688p_is_not_taken_for_an_icm42670p() {
        let mut d = driver("> W 0x02 0x10\n> D 1000000\n> R 0x75 -> 0x47\n");
        assert_eq!(
            d.init(),
            Err(DriverError::WhoAmI {
                expected: 0x67,
                got: 0x47
            })
        );
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::NotInitialized));
    }

    #[test]
    fn no_sample_without_the_data_ready_flag() {
        let t = format!("{BOOT}> R 0x39 -> 0x00\n");
        let mut d = driver(&t);
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(d.release().finish(), Ok(()));
    }
}
