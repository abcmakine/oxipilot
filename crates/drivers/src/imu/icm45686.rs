// SPDX-License-Identifier: BSD-3-Clause
//! TDK InvenSense ICM-45686 6-axis IMU over SPI.
//!
//! Not verified on hardware as of 2026-12-09; written from facts.
//!
//! The register map is neither the ICM-426xx one (`imu::icm426xx`) nor the
//! ICM-42670-P one: identity, configuration and data registers all sit at
//! other addresses, and the data registers are little endian. Facts from
//! PX4's register header and driver for this chip (BSD-3-Clause; reading
//! log of 2026-12-09), no code copied (clean room): `WHO_AM_I` 0x72 =
//! 0xE9; soft reset by `REG_MISC2` 0x7F bit 1, 1 ms to take effect;
//! `PWR_MGMT0` 0x10 (gyro [3:2] and accel [1:0] low-noise, 11/11);
//! `ACCEL_CONFIG0` 0x1B (full scale [6:4], 001 = ±16 g) and `GYRO_CONFIG0`
//! 0x1C (full scale [7:4], 0001 = ±2000 °/s), rate [3:0] in both (0101 =
//! 1600 Hz; the chip has no 1 kHz rate); `INT1_CONFIG0` 0x16 and
//! `INT1_STATUS0` 0x19 with the UI data-ready bit at bit 2; temperature at
//! `TEMP_DATA1_UI` 0x0C, raw / 128 + 25 °C, low byte first (the reset
//! default byte order is little endian); 30 ms gyro start-up. PX4 reads the
//! FIFO only; the data register block (accel X..Z from 0x00, gyro X..Z
//! from 0x06, then the temperature at 0x0C, 14 bytes in all) is TDK's
//! register map (DS-000577, from the author's knowledge of it; to be
//! confirmed on a board), as is the data-ready status being reported only
//! when its `INT1_CONFIG0` enable bit is set.
//!
//! The on-chip anti-alias filter and interpolator (indirect registers,
//! reset off) are left at their reset state: the UI rate is then a plain
//! decimation of the converter. PX4 turns both on; doing so here needs the
//! indirect-register access and is left for a later step.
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
/// `ACCEL_DATA_X1_UI`, first of the 14 data bytes (accel, gyro, temperature).
pub const DATA_START: u8 = 0x00;
/// `PWR_MGMT0`.
pub const PWR_MGMT0: u8 = 0x10;
/// `INT1_CONFIG0`: which statuses are reported (same bits as `INT1_STATUS0`).
pub const INT1_CONFIG0: u8 = 0x16;
/// `INT1_STATUS0`; bit 2 = UI data ready (cleared on read).
pub const INT1_STATUS0: u8 = 0x19;
/// `ACCEL_CONFIG0`: full scale [6:4], rate [3:0].
pub const ACCEL_CONFIG0: u8 = 0x1B;
/// `GYRO_CONFIG0`: full scale [7:4], rate [3:0].
pub const GYRO_CONFIG0: u8 = 0x1C;
/// `WHO_AM_I`.
pub const WHO_AM_I: u8 = 0x72;
/// Expected `WHO_AM_I`.
pub const WHO_AM_I_VALUE: u8 = 0xE9;
/// `REG_MISC2`; bit 1 = soft reset.
pub const REG_MISC2: u8 = 0x7F;

const SOFT_RESET: u8 = 0x02;
/// Wait after the soft reset, ns.
pub const RESET_DELAY_NS: u32 = 1_000_000;
/// ±16 g (001) | 1600 Hz (0101).
const ACCEL_16G_1600HZ: u8 = 0x15;
/// ±2000 °/s (0001) | 1600 Hz (0101).
const GYRO_2000DPS_1600HZ: u8 = 0x15;
/// Report the UI data-ready status.
const DRDY_ENABLE: u8 = 0x04;
/// Gyro and accel in low-noise mode.
const LOW_NOISE: u8 = 0x0F;
/// No register access for 200 µs after a `PWR_MGMT0` change.
pub const POWER_ON_DELAY_NS: u32 = 200_000;
const DATA_RDY: u8 = 0x04;
/// Data register value before the first sample.
const INVALID: i16 = i16::MIN;

/// 32768 / 2000 LSB per °/s at ±2000 °/s.
const GYRO_RPS_PER_LSB: f32 = core::f32::consts::PI / 180.0 * 2000.0 / 32768.0;
/// 2048 LSB per g at ±16 g.
const ACCEL_MPS2_PER_LSB: f32 = 9.806_65 / 2048.0;
const TEMP_LSB_PER_C: f32 = 128.0;
const TEMP_OFFSET_C: f32 = 25.0;

/// The registers written at boot and read back, in order.
const CONFIG: [(u8, u8); 3] = [
    (ACCEL_CONFIG0, ACCEL_16G_1600HZ),
    (GYRO_CONFIG0, GYRO_2000DPS_1600HZ),
    (INT1_CONFIG0, DRDY_ENABLE),
];

/// ICM-45686 driver.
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
        self.write_reg(REG_MISC2, SOFT_RESET)?;
        self.delay(RESET_DELAY_NS)?;
        let mut id = [0u8];
        self.read_regs(WHO_AM_I, &mut id)?;
        if id[0] != WHO_AM_I_VALUE {
            return Err(DriverError::WhoAmI {
                expected: WHO_AM_I_VALUE,
                got: id[0],
            });
        }
        for (reg, value) in CONFIG {
            self.write_reg(reg, value)?;
        }
        for (reg, value) in CONFIG {
            let mut got = [0u8];
            self.read_regs(reg, &mut got)?;
            if got[0] != value {
                return Err(DriverError::ConfigNotKept { reg, got: got[0] });
            }
        }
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
        self.read_regs(INT1_STATUS0, &mut status)?;
        if status[0] & DATA_RDY == 0 {
            return Err(DriverError::DataNotReady);
        }
        let mut b = [0u8; 14];
        self.read_regs(DATA_START, &mut b)?;
        if status[0] == 0xFF && super::stuck_high(&b) {
            return Err(DriverError::BusStuckHigh);
        }
        // Words: accel x, y, z, gyro x, y, z, temperature; low byte first.
        let raw = |i: usize| i16::from_le_bytes([b[2 * i], b[2 * i + 1]]);
        // The gyro starts ~30 ms after power-on; until then the registers
        // hold the reset value.
        if raw(0) == INVALID || raw(3) == INVALID {
            return Err(DriverError::DataNotReady);
        }
        let f = |i: usize| f32::from(raw(i));
        Ok(ImuSample {
            t,
            id: self.sensor,
            accel_mps2: Vec3::new(f(0), f(1), f(2)) * ACCEL_MPS2_PER_LSB,
            gyro_rps: Vec3::new(f(3), f(4), f(5)) * GYRO_RPS_PER_LSB,
            temp_c: f(6) / TEMP_LSB_PER_C + TEMP_OFFSET_C,
            gyro_clipped: super::clipped([raw(3), raw(4), raw(5)]),
            accel_clipped: super::clipped([raw(0), raw(1), raw(2)]),
        })
    }

    fn caps(&self) -> ImuCaps {
        ImuCaps {
            sample_rate_hz: 1600.0,
            gyro_range_rps: 2000.0 * core::f32::consts::PI / 180.0,
            accel_range_mps2: 16.0 * 9.806_65,
            // Anti-alias filter left off (reset state); bandwidth not asserted.
            internal_lpf_hz: 0.0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::trace::TraceSpi;

    const RESET: &str = "> W 0x7F 0x02\n> D 1000000\n";
    const BOOT: &str = "> W 0x7F 0x02\n> D 1000000\n> R 0x72 -> 0xE9\n\
        > W 0x1B 0x15\n> W 0x1C 0x15\n> W 0x16 0x04\n\
        > R 0x1B -> 0x15\n> R 0x1C -> 0x15\n> R 0x16 -> 0x04\n\
        > W 0x10 0x0F\n> D 200000\n";

    fn driver(trace: &str) -> Driver<TraceSpi<'_>> {
        Driver::new(TraceSpi::new(trace, READ), SensorId(0))
    }

    #[test]
    fn boot_sets_16_g_2000_dps_1600_hz_and_low_noise() {
        let mut d = driver(BOOT);
        assert_eq!(d.init(), Ok(()));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_sample_is_read_low_byte_first_and_scaled_to_si_units() {
        // accel y -2048 (-1 g), gyro z 164 (~10 dps), temp 1280 (35 C).
        let t = format!(
            "{BOOT}> R 0x19 -> 0x04\n\
             > R 0x00 -> 0 0 0x00 0xF8 0 0 0 0 0 0 0xA4 0x00 0x00 0x05\n"
        );
        let mut d = driver(&t);
        d.init().unwrap();
        let s = d.read(Timestamp::from_micros(9)).unwrap();
        assert!((s.accel_mps2 - Vec3::new(0.0, -9.806_65, 0.0)).max_abs() < 1e-4);
        let gyro_z = 164.0 * 2000.0 / 32768.0_f32;
        assert!((s.gyro_rps - Vec3::new(0.0, 0.0, gyro_z.to_radians())).max_abs() < 1e-5);
        assert!((s.temp_c - 35.0).abs() < 1e-4);
        assert!(!s.gyro_clipped && !s.accel_clipped);
        assert_eq!((s.id, s.t), (SensorId(0), Timestamp::from_micros(9)));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn an_icm42688p_is_not_taken_for_an_icm45686() {
        // An ICM-42688-P answers 0x47 at 0x75; at 0x72 it is not 0xE9.
        let t = format!("{RESET}> R 0x72 -> 0x00\n");
        let mut d = driver(&t);
        assert_eq!(
            d.init(),
            Err(DriverError::WhoAmI {
                expected: 0xE9,
                got: 0x00
            })
        );
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::NotInitialized));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_range_the_chip_did_not_keep_is_refused() {
        let t = format!(
            "{RESET}> R 0x72 -> 0xE9\n> W 0x1B 0x15\n> W 0x1C 0x15\n> W 0x16 0x04\n\
             > R 0x1B -> 0x15\n> R 0x1C -> 0x00\n"
        );
        let mut d = driver(&t);
        assert_eq!(
            d.init(),
            Err(DriverError::ConfigNotKept {
                reg: GYRO_CONFIG0,
                got: 0x00
            })
        );
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::NotInitialized));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn no_sample_without_the_data_ready_flag() {
        let t = format!("{BOOT}> R 0x19 -> 0x00\n");
        let mut d = driver(&t);
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn reset_value_in_data_registers_is_not_a_sample() {
        let t = format!(
            "{BOOT}> R 0x19 -> 0x04\n\
             > R 0x00 -> 0 0x80 0 0x80 0 0x80 0 0x80 0 0x80 0 0x80 0 0\n"
        );
        let mut d = driver(&t);
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
    }

    #[test]
    fn a_full_scale_gyro_axis_is_flagged_as_clipped() {
        let t = format!(
            "{BOOT}> R 0x19 -> 0x04\n\
             > R 0x00 -> 0 0 0 0 0 0x08 0xFF 0x7F 0 0 0 0 0 0\n"
        );
        let mut d = driver(&t);
        d.init().unwrap();
        let s = d.read(Timestamp::ZERO).unwrap();
        assert!(s.gyro_clipped && !s.accel_clipped);
    }
}
