// SPDX-License-Identifier: BSD-3-Clause
//! InvenSense MPU-9250 9-axis IMU (accelerometer and gyroscope only) over SPI.
//!
//! Not verified on hardware as of 2026-11-27; written from facts.
//!
//! The accelerometer and gyroscope die is an MPU-6500 and keeps the
//! MPU-6000 register map at every address this driver uses
//! ([`mpu_map`](crate::imu::mpu_map)). The AK8963 compass inside the
//! package is not read (it sits behind the chip's I2C master). Facts
//! taken from PX4's register header and driver for this chip
//! (BSD-3-Clause; reading log of 2026-11-27), no code copied (clean
//! room): `WHO_AM_I` 0x71; `CLKSEL` 1; 100 ms after the device reset;
//! temperature = raw / 333.87 + 21 °C. `SIGNAL_PATH_RESET` gyro, accel
//! and temperature (bits 2..0). `DLPF_CFG` 1: 1 kHz, 184 Hz gyro
//! bandwidth.

use core_types::{ImuSample, SensorId, Timestamp};
use oxi_hal::spi::SpiDevice;

use crate::DriverError;
use crate::imu::mpu_map::{Chip, Core};
use crate::imu::{Imu, ImuCaps};

/// Expected `WHO_AM_I`.
pub const WHO_AM_I_VALUE: u8 = 0x71;

const CHIP: Chip = Chip {
    who_am_i: WHO_AM_I_VALUE,
    pwr_mgmt_1: 0x01,
    reset_delay_ns: 100_000_000,
    path_reset: 0x07,
    path_reset_delay_ns: 100_000_000,
    temp_lsb_per_c: 333.87,
    temp_offset_c: 21.0,
    gyro_lpf_hz: 184.0,
};

/// MPU-9250 driver.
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

#[cfg(test)]
mod tests {
    use core_types::Vec3;

    use super::*;
    use crate::imu::mpu_map::READ;
    use crate::trace::TraceSpi;

    const BOOT: &str = "\
> W 0x6B 0x80
> D 100000000
> W 0x68 0x07
> D 100000000
> R 0x75 -> 0x71
> W 0x6B 0x01
> W 0x6A 0x10
> W 0x6C 0x00
> W 0x1A 0x01
> W 0x19 0x00
> W 0x1B 0x18
> W 0x1C 0x18
> W 0x38 0x01
> R 0x1B -> 0x18
> R 0x1C -> 0x18
";

    fn driver(trace: &str) -> Driver<TraceSpi<'_>> {
        Driver::new(TraceSpi::new(trace, READ), SensorId(0))
    }

    #[test]
    fn boot_follows_the_shared_sequence_with_this_chips_identity() {
        let mut d = driver(BOOT);
        assert_eq!(d.init(), Ok(()));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_sample_is_scaled_with_this_chips_sensitivities() {
        // accel z +1 g (2048), temp +3339 (21.0 + 10 C), gyro x -164 (-10 dps).
        let t = format!(
            "{BOOT}> R 0x3A -> 0x01\n> R 0x3B -> 0 0 0 0 0x08 0x00 0x0D 0x0B 0xFF 0x5C 0 0 0 0\n"
        );
        let mut d = driver(&t);
        d.init().unwrap();
        let s = d.read(Timestamp::ZERO).unwrap();
        assert!((s.accel_mps2 - Vec3::new(0.0, 0.0, 9.806_65)).max_abs() < 1e-4);
        assert!((s.gyro_rps - Vec3::new(-10.0_f32.to_radians(), 0.0, 0.0)).max_abs() < 1e-4);
        assert!((s.temp_c - (21.0 + 10.0)).abs() < 1e-2, "{}", s.temp_c);
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn an_mpu6500_is_not_taken_for_an_mpu9250() {
        let t = "> W 0x6B 0x80\n> D 100000000\n> W 0x68 0x07\n> D 100000000\n> R 0x75 -> 0x70\n";
        let mut d = driver(t);
        assert_eq!(
            d.init(),
            Err(DriverError::WhoAmI {
                expected: 0x71,
                got: 0x70
            })
        );
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::NotInitialized));
    }

    #[test]
    fn no_sample_without_the_data_ready_flag() {
        let t = format!("{BOOT}> R 0x3A -> 0x00\n");
        let mut d = driver(&t);
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(d.release().finish(), Ok(()));
    }
}
