// SPDX-License-Identifier: GPL-3.0-or-later
//! TDK InvenSense ICM-20602 6-axis IMU over SPI.
//!
//! Not verified on hardware as of 2026-11-21; written from the datasheet.
//!
//! Written from the datasheet DS-000176 rev 1.0; no vendor or third-party
//! driver code was used (clean room). Only pages 1..25 of the datasheet
//! could be fetched (specifications and interface), not its register
//! descriptions; the registers used are those of the MPU-6000 map
//! ([`mpu_map`](crate::imu::mpu_map)), which this chip keeps. What is the
//! ICM-20602's own, and how sure it is:
//!
//! - `WHO_AM_I` 0x12: not in the fetched pages; checked against
//!   Betaflight's constant (reading log);
//! - clock: `CLKSEL` 1, "auto-select the best available source"
//!   (datasheet section 4);
//! - signal path reset of accel and temperature only (bits 1..0; the gyro
//!   bit of the MPU-6000 is not documented for this chip), 100 ms after
//!   each reset (conservative; the datasheet's figure is not in the
//!   fetched pages);
//! - temperature = raw / 326.8 + 25 °C: section 9.30 was not in the
//!   fetched pages; checked against ArduPilot's table (reading log);
//! - `DLPF_CFG` 1 gives 1 kHz; its bandwidth is not asserted.
//!
//! Not handled: undocumented quirks other projects work around (an
//! accelerometer offset register that can change by itself, an
//! undocumented register write); to be looked at on hardware.

use core_types::{ImuSample, SensorId, Timestamp};
use oxi_hal::spi::SpiDevice;

use crate::DriverError;
use crate::imu::mpu_map::{Chip, Core};
use crate::imu::{Imu, ImuCaps};

/// Expected `WHO_AM_I`.
pub const WHO_AM_I_VALUE: u8 = 0x12;

const CHIP: Chip = Chip {
    who_am_i: WHO_AM_I_VALUE,
    pwr_mgmt_1: 0x01,
    reset_delay_ns: 100_000_000,
    path_reset: 0x03,
    path_reset_delay_ns: 100_000_000,
    temp_lsb_per_c: 326.8,
    temp_offset_c: 25.0,
    gyro_lpf_hz: 0.0,
};

/// ICM-20602 driver.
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
    use crate::imu::mpu_map::READ;
    use crate::trace::TraceSpi;

    const BOOT: &str = "\
> W 0x6B 0x80            # PWR_MGMT_1: device reset
> D 100000000
> W 0x68 0x03            # SIGNAL_PATH_RESET: accel, temp
> D 100000000
> R 0x75 -> 0x12         # WHO_AM_I
> W 0x6B 0x01            # PWR_MGMT_1: auto clock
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
    fn boot_uses_the_chips_own_clock_and_reset_bits() {
        let mut d = driver(BOOT);
        assert_eq!(d.init(), Ok(()));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_sample_is_scaled_with_the_datasheet_sensitivities() {
        // accel x -1 g (-2048), temp +3268 (25 + 10 C), gyro z +164 (10 dps).
        let t = format!(
            "{BOOT}> R 0x3A -> 0x01\n> R 0x3B -> 0xF8 0x00 0 0 0 0 0x0C 0xC4 0 0 0 0 0x00 0xA4\n"
        );
        let mut d = driver(&t);
        d.init().unwrap();
        let s = d.read(Timestamp::ZERO).unwrap();
        assert!((s.accel_mps2 - Vec3::new(-9.806_65, 0.0, 0.0)).max_abs() < 1e-4);
        assert!((s.gyro_rps - Vec3::new(0.0, 0.0, 10.0_f32.to_radians())).max_abs() < 1e-4);
        assert!((s.temp_c - 35.0).abs() < 1e-3);
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn an_mpu6000_is_not_taken_for_an_icm20602() {
        let t = "> W 0x6B 0x80\n> D 100000000\n> W 0x68 0x03\n> D 100000000\n> R 0x75 -> 0x68\n";
        let mut d = driver(t);
        assert_eq!(
            d.init(),
            Err(DriverError::WhoAmI {
                expected: 0x12,
                got: 0x68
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
