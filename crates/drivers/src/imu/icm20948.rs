// SPDX-License-Identifier: BSD-3-Clause
//! TDK InvenSense ICM-20948 9-axis IMU (accel and gyro part) over SPI.
//!
//! Not verified on hardware as of 2026-11-21; written from the datasheet.
//!
//! Written from the datasheet DS-000189 rev 1.3; no vendor or third-party
//! driver code was used (clean room). Register map and sequence:
//! [`icm_bank_map`](crate::imu::icm_bank_map). The ICM-20948's own values:
//! `WHO_AM_I` 0xEA; `GYRO_FS_SEL` 3 = ±2000 °/s; `ACCEL_FS_SEL` 3 = ±16 g.
//! The built-in AK09916 magnetometer is not read by this driver.

use core_types::{ImuSample, SensorId, Timestamp};
use oxi_hal::spi::SpiDevice;

use crate::DriverError;
use crate::imu::icm_bank_map::{Chip, Core};
use crate::imu::{Imu, ImuCaps};

/// Expected `WHO_AM_I`.
pub const WHO_AM_I_VALUE: u8 = 0xEA;

const CHIP: Chip = Chip {
    who_am_i: WHO_AM_I_VALUE,
    gyro_fs_2000dps: 3,
    accel_fs_16g: 3,
};

/// ICM-20948 driver.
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
> W 0x7F 0x00            # bank 0
> W 0x06 0x80            # PWR_MGMT_1: device reset
> D 100000000            # 100 ms
> R 0x00 -> 0xEA         # WHO_AM_I
> W 0x06 0x01            # PWR_MGMT_1: awake, auto clock
> D 20000000             # wake: 20 ms before any other write
> W 0x03 0x10            # USER_CTRL: I2C interface off
> W 0x07 0x00            # PWR_MGMT_2: every axis on
> W 0x11 0x01            # INT_ENABLE_1: raw data ready
> W 0x7F 0x20            # bank 2
> W 0x00 0x00            # GYRO_SMPLRT_DIV
> W 0x01 0x07            # GYRO_CONFIG_1: DLPF 0, +-2000 dps (3), FCHOICE
> W 0x10 0x00            # ACCEL_SMPLRT_DIV_1
> W 0x11 0x00            # ACCEL_SMPLRT_DIV_2
> W 0x14 0x07            # ACCEL_CONFIG: DLPF 0, +-16 g (3), FCHOICE
> R 0x01 -> 0x07
> R 0x14 -> 0x07
> W 0x7F 0x00            # bank 0
";

    fn driver(trace: &str) -> Driver<TraceSpi<'_>> {
        Driver::new(TraceSpi::new(trace, READ), SensorId(0))
    }

    #[test]
    fn boot_configures_bank_2_and_returns_to_bank_0() {
        let mut d = driver(BOOT);
        assert_eq!(d.init(), Ok(()));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn nothing_is_written_between_the_wake_and_its_wait() {
        // The Gemstone O1 lost the range writes made right after the wake
        // (2026-12-09): the wait comes before the next register.
        let without = BOOT.replace(
            "> D 20000000             # wake: 20 ms before any other write
",
            "",
        );
        let mut d = driver(&without);
        let _ = d.init();
        assert!(d.release().finish().is_err());
    }

    #[test]
    fn a_sample_is_scaled_with_the_datasheet_sensitivities() {
        // accel z +2048 (1 g), gyro y -164 (-10 dps), temp +3339 (~31 C).
        let t = format!(
            "{BOOT}> R 0x1A -> 0x01\n> R 0x2D -> 0 0 0 0 0x08 0x00 0 0 0xFF 0x5C 0 0 0x0D 0x0B\n"
        );
        let mut d = driver(&t);
        d.init().unwrap();
        let s = d.read(Timestamp::from_micros(3)).unwrap();
        assert!((s.accel_mps2 - Vec3::new(0.0, 0.0, 9.806_65)).max_abs() < 1e-4);
        assert!((s.gyro_rps - Vec3::new(0.0, -10.0_f32.to_radians(), 0.0)).max_abs() < 1e-4);
        assert!((s.temp_c - (3339.0 / 333.87 + 21.0)).abs() < 1e-4);
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn an_icm20649_is_not_taken_for_an_icm20948() {
        let t = "> W 0x7F 0x00\n> W 0x06 0x80\n> D 100000000\n> R 0x00 -> 0xE1\n";
        let mut d = driver(t);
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
    fn a_range_not_kept_still_leaves_the_chip_in_bank_0() {
        let t = BOOT.replace("> R 0x14 -> 0x07", "> R 0x14 -> 0x01");
        let mut d = driver(&t);
        assert_eq!(
            d.init(),
            Err(DriverError::ConfigNotKept {
                reg: 0x14,
                got: 0x01
            })
        );
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::NotInitialized));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn no_sample_without_the_data_ready_flag() {
        let t = format!("{BOOT}> R 0x1A -> 0x00\n");
        let mut d = driver(&t);
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_bus_error_is_reported_not_hidden() {
        let mut d = driver("> W 0x7F 0x00\n");
        assert_eq!(d.init(), Err(DriverError::Spi(ErrorKind::Other)));
    }
}
