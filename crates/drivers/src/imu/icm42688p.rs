// SPDX-License-Identifier: BSD-3-Clause
//! TDK InvenSense ICM-42688-P 6-axis IMU over SPI.
//!
//! Written from the public datasheet (DS-000347); no vendor or third-party
//! driver code was used (clean room). Only user bank 0 is touched.
//!
//! Configuration: gyro ±2000 °/s, accel ±16 g, both 1 kHz output data rate,
//! low-noise mode, default (on-chip) UI filters. Data registers are big
//! endian (reset default). Polling: `INT_STATUS.DATA_RDY_INT` is checked
//! first, then the 14 data bytes (temperature, accel, gyro) are read in one
//! burst.
//!
//! Axes are the sensor's own (right-handed, z out of the package top); the
//! board's `rotation` and the change to the body frame (FRD) are applied
//! by the platform (`platform_embassy::board::rotate`).

use core_types::{ImuSample, SensorId, Timestamp, Vec3};
use oxi_hal::spi::{Operation, SpiDevice};

use crate::DriverError;
use crate::imu::{Imu, ImuCaps};

/// SPI read flag.
pub const READ: u8 = 0x80;
/// `REG_BANK_SEL`.
pub const REG_BANK_SEL: u8 = 0x76;
/// `DEVICE_CONFIG`; bit 0 = soft reset.
pub const DEVICE_CONFIG: u8 = 0x11;
/// `WHO_AM_I`.
pub const WHO_AM_I: u8 = 0x75;
/// Expected `WHO_AM_I`.
pub const WHO_AM_I_VALUE: u8 = 0x47;
/// `PWR_MGMT0`.
pub const PWR_MGMT0: u8 = 0x4E;
/// `GYRO_CONFIG0`: full scale [7:5], ODR [3:0].
pub const GYRO_CONFIG0: u8 = 0x4F;
/// `ACCEL_CONFIG0`: full scale [7:5], ODR [3:0].
pub const ACCEL_CONFIG0: u8 = 0x50;
/// `INT_STATUS`; bit 3 = data ready (cleared on read).
pub const INT_STATUS: u8 = 0x2D;
/// `TEMP_DATA1`, first of 14 data bytes.
pub const TEMP_DATA1: u8 = 0x1D;

/// Soft reset.
const SOFT_RESET: u8 = 0x01;
/// Datasheet: wait 1 ms after soft reset before any access.
pub const RESET_DELAY_NS: u32 = 1_000_000;
/// ±2000 °/s (000) | 1 kHz (0110).
const GYRO_2000DPS_1KHZ: u8 = 0x06;
/// ±16 g (000) | 1 kHz (0110).
const ACCEL_16G_1KHZ: u8 = 0x06;
/// Gyro and accel in low-noise mode, temperature sensor on.
const GYRO_ACCEL_LOW_NOISE: u8 = 0x0F;
/// Datasheet: no register access for 200 µs after a `PWR_MGMT0` change.
pub const POWER_ON_DELAY_NS: u32 = 200_000;
/// `INT_STATUS.DATA_RDY_INT`.
const DATA_READY: u8 = 0x08;
/// Data register value before the first sample (reset default 0x8000).
const INVALID: i16 = i16::MIN;

/// 16.4 LSB per °/s at ±2000 °/s.
const GYRO_RPS_PER_LSB: f32 = core::f32::consts::PI / 180.0 / 16.4;
/// 2048 LSB per g at ±16 g.
const ACCEL_MPS2_PER_LSB: f32 = 9.806_65 / 2048.0;
/// Temperature: raw / 132.48 + 25 °C.
const TEMP_LSB_PER_C: f32 = 132.48;
const TEMP_OFFSET_C: f32 = 25.0;

/// ICM-42688-P driver.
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

    /// Returns the bus (tests and reconfiguration).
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
        self.write_reg(REG_BANK_SEL, 0)?;
        self.write_reg(DEVICE_CONFIG, SOFT_RESET)?;
        self.delay(RESET_DELAY_NS)?;
        let mut id = [0u8];
        self.read_regs(WHO_AM_I, &mut id)?;
        if id[0] != WHO_AM_I_VALUE {
            return Err(DriverError::WhoAmI {
                expected: WHO_AM_I_VALUE,
                got: id[0],
            });
        }
        self.write_reg(GYRO_CONFIG0, GYRO_2000DPS_1KHZ)?;
        self.write_reg(ACCEL_CONFIG0, ACCEL_16G_1KHZ)?;
        self.write_reg(PWR_MGMT0, GYRO_ACCEL_LOW_NOISE)?;
        self.delay(POWER_ON_DELAY_NS)?;
        self.ready = true;
        Ok(())
    }

    fn read(&mut self, t: Timestamp) -> Result<ImuSample, DriverError> {
        if !self.ready {
            return Err(DriverError::NotInitialized);
        }
        let mut status = [0u8];
        self.read_regs(INT_STATUS, &mut status)?;
        if status[0] & DATA_READY == 0 {
            return Err(DriverError::DataNotReady);
        }
        let mut buf = [0u8; 14];
        self.read_regs(TEMP_DATA1, &mut buf)?;
        if status[0] == 0xFF && super::stuck_high(&buf) {
            return Err(DriverError::BusStuckHigh);
        }
        let word = |i: usize| i16::from_be_bytes([buf[2 * i], buf[2 * i + 1]]);
        // The gyro starts ~30 ms after power-on; until then the registers
        // hold the reset value.
        if word(1) == INVALID || word(4) == INVALID {
            return Err(DriverError::DataNotReady);
        }
        let f = |i: usize| f32::from(word(i));
        Ok(ImuSample {
            t,
            id: self.sensor,
            accel_mps2: Vec3::new(f(1), f(2), f(3)) * ACCEL_MPS2_PER_LSB,
            gyro_rps: Vec3::new(f(4), f(5), f(6)) * GYRO_RPS_PER_LSB,
            temp_c: f(0) / TEMP_LSB_PER_C + TEMP_OFFSET_C,
            gyro_clipped: super::clipped([word(4), word(5), word(6)]),
            accel_clipped: super::clipped([word(1), word(2), word(3)]),
        })
    }

    fn caps(&self) -> ImuCaps {
        ImuCaps {
            sample_rate_hz: 1000.0,
            gyro_range_rps: 2000.0 * core::f32::consts::PI / 180.0,
            accel_range_mps2: 16.0 * 9.806_65,
            // On-chip UI filter left at its default; bandwidth not asserted.
            internal_lpf_hz: 0.0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::trace::TraceSpi;

    const INIT: &str = include_str!("../../tests/traces/icm42688p_init.trace");
    const SAMPLE: &str = include_str!("../../tests/traces/icm42688p_read.trace");

    fn booted(extra: &str) -> String {
        let mut s = INIT.to_string();
        s.push_str(extra);
        s
    }

    #[test]
    fn boot_follows_the_datasheet_sequence() {
        let mut d = Driver::new(TraceSpi::new(INIT, READ), SensorId(0));
        assert_eq!(d.init(), Ok(()));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn sample_is_scaled_to_si_units() {
        let mut d = Driver::new(TraceSpi::new(SAMPLE, READ), SensorId(3));
        d.init().unwrap();
        let s = d.read(Timestamp::from_micros(7)).unwrap();
        let ten_dps = 10.0_f32.to_radians();
        assert!((s.gyro_rps - Vec3::new(ten_dps, -ten_dps, 0.0)).max_abs() < 1e-3);
        assert!((s.accel_mps2 - Vec3::new(0.0, 0.0, 9.806_65)).max_abs() < 1e-4);
        assert!((s.temp_c - 25.0).abs() < 1e-4);
        assert_eq!((s.id, s.t), (SensorId(3), Timestamp::from_micros(7)));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn wrong_chip_is_not_configured() {
        let trace = "> W 0x76 0x00\n> W 0x11 0x01\n> D 1000000\n> R 0x75 -> 0x12\n";
        let mut d = Driver::new(TraceSpi::new(trace, READ), SensorId(0));
        assert_eq!(
            d.init(),
            Err(DriverError::WhoAmI {
                expected: WHO_AM_I_VALUE,
                got: 0x12
            })
        );
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::NotInitialized));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn no_sample_without_the_data_ready_flag() {
        let t = booted("> R 0x2D -> 0x00\n");
        let mut d = Driver::new(TraceSpi::new(&t, READ), SensorId(0));
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn reset_value_in_data_registers_is_not_a_sample() {
        let t =
            booted("> R 0x2D -> 0x08\n> R 0x1D -> 0 0 0x80 0 0x80 0 0x80 0 0x80 0 0x80 0 0x80 0\n");
        let mut d = Driver::new(TraceSpi::new(&t, READ), SensorId(0));
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
    }

    #[test]
    fn a_line_stuck_high_is_a_bus_fault_not_a_sample() {
        // MISO stuck high: the status shows data ready, every word is -1.
        let t = booted(
            "> R 0x2D -> 0xFF\n> R 0x1D -> 0xFF 0xFF 0xFF 0xFF 0xFF 0xFF 0xFF 0xFF 0xFF 0xFF 0xFF 0xFF 0xFF 0xFF\n",
        );
        let mut d = Driver::new(TraceSpi::new(&t, READ), SensorId(0));
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::BusStuckHigh));
        assert_eq!(d.release().finish(), Ok(()));
    }
}
