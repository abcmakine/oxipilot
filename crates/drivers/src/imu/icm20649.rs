// SPDX-License-Identifier: BSD-3-Clause
//! TDK InvenSense ICM-20649 wide-range 6-axis IMU over SPI.
//!
//! Not verified on hardware as of 2026-11-21; written from the datasheet.
//!
//! Written from the datasheet DS-000192 rev 1.0; no vendor or third-party
//! driver code was used (clean room). Register map and sequence:
//! [`icm_bank_map`](crate::imu::icm_bank_map). The ICM-20649's own values:
//! `WHO_AM_I` 0xE1; its ranges start one step higher than the ICM-20948's,
//! so `GYRO_FS_SEL` 2 = ±2000 °/s and `ACCEL_FS_SEL` 2 = ±16 g (the chip
//! goes to ±4000 °/s and ±30 g; this driver keeps the ranges every other
//! IMU here uses).

use core_types::{ImuSample, SensorId, Timestamp};
use oxi_hal::spi::SpiDevice;

use crate::DriverError;
use crate::imu::icm_bank_map::{Chip, Core};
use crate::imu::{Imu, ImuCaps};

/// Expected `WHO_AM_I`.
pub const WHO_AM_I_VALUE: u8 = 0xE1;

const CHIP: Chip = Chip {
    who_am_i: WHO_AM_I_VALUE,
    gyro_fs_2000dps: 2,
    accel_fs_16g: 2,
};

/// ICM-20649 driver.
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
    use oxi_hal::spi::ErrorKind;

    use super::*;
    use crate::imu::icm_bank_map::READ;
    use crate::trace::TraceSpi;

    const BOOT: &str = "\
> W 0x7F 0x00
> W 0x06 0x80
> D 100000000
> R 0x00 -> 0xE1         # WHO_AM_I
> W 0x06 0x01
> D 20000000             # wake: 20 ms before any other write
> W 0x03 0x10
> W 0x07 0x00
> W 0x11 0x01
> W 0x7F 0x20
> W 0x00 0x00
> W 0x01 0x05            # GYRO_CONFIG_1: +-2000 dps is code 2 on this chip
> W 0x10 0x00
> W 0x11 0x00
> W 0x14 0x05            # ACCEL_CONFIG: +-16 g is code 2 on this chip
> R 0x01 -> 0x05
> R 0x14 -> 0x05
> W 0x7F 0x00
";

    fn driver(trace: &str) -> Driver<TraceSpi<'_>> {
        Driver::new(TraceSpi::new(trace, READ), SensorId(0))
    }

    #[test]
    fn boot_uses_this_chips_range_codes() {
        let mut d = driver(BOOT);
        assert_eq!(d.init(), Ok(()));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_sample_is_scaled_with_the_datasheet_sensitivities() {
        // accel y +4096 (2 g), gyro x +328 (20 dps), temp 0 (21 C).
        let t = format!(
            "{BOOT}> R 0x1A -> 0x01\n> R 0x2D -> 0 0 0x10 0x00 0 0 0x01 0x48 0 0 0 0 0 0\n"
        );
        let mut d = driver(&t);
        d.init().unwrap();
        let s = d.read(Timestamp::ZERO).unwrap();
        assert!((s.accel_mps2 - Vec3::new(0.0, 2.0 * 9.806_65, 0.0)).max_abs() < 1e-4);
        assert!((s.gyro_rps - Vec3::new(20.0_f32.to_radians(), 0.0, 0.0)).max_abs() < 1e-4);
        assert!((s.temp_c - 21.0).abs() < 1e-4);
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn an_icm20948_is_not_taken_for_an_icm20649() {
        let t = "> W 0x7F 0x00\n> W 0x06 0x80\n> D 100000000\n> R 0x00 -> 0xEA\n";
        let mut d = driver(t);
        assert_eq!(
            d.init(),
            Err(DriverError::WhoAmI {
                expected: 0xE1,
                got: 0xEA
            })
        );
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_bus_error_is_reported_not_hidden() {
        let mut d = driver("");
        assert_eq!(d.init(), Err(DriverError::Spi(ErrorKind::Other)));
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::NotInitialized));
    }
}
