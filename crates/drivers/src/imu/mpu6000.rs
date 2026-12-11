// SPDX-License-Identifier: BSD-3-Clause
//! InvenSense MPU-6000 6-axis IMU over SPI.
//!
//! Not verified on hardware as of 2026-11-21; written from the datasheet.
//!
//! Written from the register map RM-MPU-6000A-00 rev 4.0; no vendor or
//! third-party driver code was used (clean room). The register map and the
//! sequence are in [`mpu_map`](crate::imu::mpu_map); this file holds what
//! is the MPU-6000's own:
//!
//! - `WHO_AM_I` 0x68;
//! - clock: PLL with the Z gyro (`CLKSEL` 3; the register map recommends a
//!   gyro reference over the internal oscillator);
//! - signal path reset of gyro, accel and temperature (bits 2..0), with
//!   100 ms after the device reset and 100 ms after the path reset (the
//!   SPI reset procedure of the product specification, which could not be
//!   fetched; the 100 ms figure was checked against Betaflight, see the
//!   reading log);
//! - temperature = raw / 340 + 36.53 °C;
//! - `DLPF_CFG` 1: gyro 188 Hz, accel 184 Hz, 1 kHz.
//!
//! The chip accepts register writes at no more than 1 MHz SPI clock
//! (sensor reads up to 20 MHz); the platform's bus speed must respect it.

use core_types::{ImuSample, SensorId, Timestamp};
use oxi_hal::spi::SpiDevice;

use crate::DriverError;
use crate::imu::mpu_map::{Chip, Core};
use crate::imu::{Imu, ImuCaps};

/// Expected `WHO_AM_I`.
pub const WHO_AM_I_VALUE: u8 = 0x68;

const CHIP: Chip = Chip {
    who_am_i: WHO_AM_I_VALUE,
    pwr_mgmt_1: 0x03,
    reset_delay_ns: 100_000_000,
    path_reset: 0x07,
    path_reset_delay_ns: 100_000_000,
    temp_lsb_per_c: 340.0,
    temp_offset_c: 36.53,
    gyro_lpf_hz: 188.0,
};

/// MPU-6000 driver.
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
> D 100000000            # 100 ms
> W 0x68 0x07            # SIGNAL_PATH_RESET: gyro, accel, temp
> D 100000000            # 100 ms
> R 0x75 -> 0x68         # WHO_AM_I
> W 0x6B 0x03            # PWR_MGMT_1: PLL with Z gyro
> W 0x6A 0x10            # USER_CTRL: I2C interface off
> W 0x6C 0x00            # PWR_MGMT_2: every axis on
> W 0x1A 0x01            # CONFIG: DLPF_CFG 1 (1 kHz)
> W 0x19 0x00            # SMPLRT_DIV: none
> W 0x1B 0x18            # GYRO_CONFIG: +-2000 dps
> W 0x1C 0x18            # ACCEL_CONFIG: +-16 g
> W 0x38 0x01            # INT_ENABLE: data ready
> R 0x1B -> 0x18
> R 0x1C -> 0x18
";

    fn driver(trace: &str) -> Driver<TraceSpi<'_>> {
        Driver::new(TraceSpi::new(trace, READ), SensorId(1))
    }

    #[test]
    fn boot_follows_the_register_map() {
        let mut d = driver(BOOT);
        assert_eq!(d.init(), Ok(()));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_sample_is_scaled_with_the_datasheet_sensitivities() {
        // accel z 2048 (1 g at 16384/8 = 2048 LSB/g), temp 0 (36.53 C),
        // gyro x +164 / y -164 (10 dps at 16.4 LSB/dps).
        let t = format!(
            "{BOOT}> R 0x3A -> 0x01\n> R 0x3B -> 0 0 0 0 0x08 0x00 0 0 0x00 0xA4 0xFF 0x5C 0 0\n"
        );
        let mut d = driver(&t);
        d.init().unwrap();
        let s = d.read(Timestamp::from_micros(5)).unwrap();
        let ten = 10.0_f32.to_radians();
        assert!((s.accel_mps2 - Vec3::new(0.0, 0.0, 9.806_65)).max_abs() < 1e-4);
        assert!((s.gyro_rps - Vec3::new(ten, -ten, 0.0)).max_abs() < 1e-4);
        assert!((s.temp_c - 36.53).abs() < 1e-4);
        assert_eq!((s.id, s.t), (SensorId(1), Timestamp::from_micros(5)));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_wrong_chip_is_refused_before_any_configuration() {
        let t = "> W 0x6B 0x80\n> D 100000000\n> W 0x68 0x07\n> D 100000000\n> R 0x75 -> 0x12\n";
        let mut d = driver(t);
        assert_eq!(
            d.init(),
            Err(DriverError::WhoAmI {
                expected: 0x68,
                got: 0x12
            })
        );
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::NotInitialized));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn no_sample_without_the_data_ready_flag() {
        let t = format!("{BOOT}> R 0x3A -> 0x00\n");
        let mut d = driver(&t);
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_range_the_chip_did_not_keep_fails_the_boot() {
        let t = BOOT.replace("> R 0x1B -> 0x18", "> R 0x1B -> 0x00");
        let mut d = driver(&t);
        assert_eq!(
            d.init(),
            Err(DriverError::ConfigNotKept {
                reg: 0x1B,
                got: 0x00
            })
        );
    }

    #[test]
    fn a_bus_error_is_reported_not_hidden() {
        // The bus fails at the identity read.
        let mut d = driver("> W 0x6B 0x80\n> D 100000000\n> W 0x68 0x07\n> D 100000000\n");
        assert_eq!(d.init(), Err(DriverError::Spi(ErrorKind::Other)));
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::NotInitialized));
    }

    #[test]
    fn a_line_stuck_high_is_a_bus_fault_not_a_sample() {
        let t = format!(
            "{BOOT}> R 0x3A -> 0xFF\n> R 0x3B -> 0xFF 0xFF 0xFF 0xFF 0xFF 0xFF 0xFF 0xFF 0xFF 0xFF 0xFF 0xFF 0xFF 0xFF\n"
        );
        let mut d = driver(&t);
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::BusStuckHigh));
        assert_eq!(d.release().finish(), Ok(()));
    }
}
