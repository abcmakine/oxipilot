// SPDX-License-Identifier: BSD-3-Clause
//! TDK InvenSense 6-axis IMUs over SPI on the MPU-6000 register map, with
//! the same set-up: one driver, one submodule (and manifest id) per chip
//! that differs from the others only in its identity.
//!
//! Not verified on hardware as of 2026-11-27; written from facts.
//!
//! The chips keep the MPU-6000 register map at every address this driver
//! uses ([`mpu_map`](crate::imu::mpu_map)). Facts taken from PX4's
//! register headers and drivers for these chips (BSD-3-Clause; reading log
//! of 2026-11-27), no code copied (clean room): `CLKSEL` 1; 100 ms after
//! the device reset; temperature = raw / 326.8 + 25 °C;
//! `SIGNAL_PATH_RESET` accel and temperature only (bits 1..0, as on the
//! ICM-20602); `DLPF_CFG` 1 gives 1 kHz, its bandwidth not asserted. The
//! identities: ICM-20608-G 0xAF, ICM-20689 0x98 (the chip needs at most
//! 35 ms to start from sleep), IAM-20680HP 0xF8.
//!
//! The ICM-20602 has the same set-up but keeps its own module
//! (`imu::icm20602`), with the notes on what was checked on it.

use crate::imu::mpu_map::Chip;

/// The set-up every chip here shares; only `who_am_i` differs.
const fn chip(who_am_i: u8) -> Chip {
    Chip {
        who_am_i,
        pwr_mgmt_1: 0x01,
        reset_delay_ns: 100_000_000,
        path_reset: 0x03,
        path_reset_delay_ns: 100_000_000,
        temp_lsb_per_c: 326.8,
        temp_offset_c: 25.0,
        gyro_lpf_hz: 0.0,
    }
}

macro_rules! chip {
    ($(#[$doc:meta])* $name:ident, $who:literal) => {
        $(#[$doc])*
        pub mod $name {
            use core_types::{ImuSample, SensorId, Timestamp};
            use oxi_hal::spi::SpiDevice;

            use crate::DriverError;
            use crate::imu::mpu_map::{Chip, Core};
            use crate::imu::{Imu, ImuCaps};

            /// Expected `WHO_AM_I`.
            pub const WHO_AM_I_VALUE: u8 = $who;

            /// This chip's identity with the shared set-up.
            pub const CHIP: Chip = super::chip(WHO_AM_I_VALUE);

            /// The driver.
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
        }
    };
}

chip!(
    /// ICM-20608-G: identity 0xAF.
    icm20608g, 0xAF
);
chip!(
    /// ICM-20689: identity 0x98.
    icm20689, 0x98
);
chip!(
    /// IAM-20680HP (automotive): identity 0xF8.
    iam20680hp, 0xF8
);

#[cfg(test)]
mod tests {
    use core_types::{SensorId, Timestamp, Vec3};

    use super::*;
    use crate::DriverError;
    use crate::imu::Imu;
    use crate::imu::mpu_map::{Core, READ};
    use crate::trace::TraceSpi;

    /// Every chip of this module with its identity.
    const CHIPS: [(&Chip, u8); 3] = [
        (&icm20608g::CHIP, 0xAF),
        (&icm20689::CHIP, 0x98),
        (&iam20680hp::CHIP, 0xF8),
    ];

    fn boot(who: u8) -> String {
        format!(
            "> W 0x6B 0x80\n> D 100000000\n> W 0x68 0x03\n> D 100000000\n> R 0x75 -> 0x{who:02X}\n\
             > W 0x6B 0x01\n> W 0x6A 0x10\n> W 0x6C 0x00\n> W 0x1A 0x01\n> W 0x19 0x00\n\
             > W 0x1B 0x18\n> W 0x1C 0x18\n> W 0x38 0x01\n> R 0x1B -> 0x18\n> R 0x1C -> 0x18\n"
        )
    }

    #[test]
    fn every_chip_boots_with_the_shared_sequence_and_its_own_identity() {
        for (chip, who) in CHIPS {
            let t = boot(who);
            let mut d = Core::new(TraceSpi::new(&t, READ), SensorId(0), chip);
            assert_eq!(d.init(), Ok(()), "{who:#x}");
            assert_eq!(d.release().finish(), Ok(()));
        }
    }

    #[test]
    fn a_sample_is_scaled_with_the_shared_sensitivities() {
        // accel z +1 g (2048), temp +3268 (25.0 + 10 C), gyro x -164 (-10 dps).
        for (chip, who) in CHIPS {
            let t = format!(
                "{}> R 0x3A -> 0x01\n> R 0x3B -> 0 0 0 0 0x08 0x00 0x0C 0xC4 0xFF 0x5C 0 0 0 0\n",
                boot(who)
            );
            let mut d = Core::new(TraceSpi::new(&t, READ), SensorId(0), chip);
            d.init().unwrap();
            let s = d.read(Timestamp::ZERO).unwrap();
            assert!((s.accel_mps2 - Vec3::new(0.0, 0.0, 9.806_65)).max_abs() < 1e-4);
            assert!((s.gyro_rps - Vec3::new(-10.0_f32.to_radians(), 0.0, 0.0)).max_abs() < 1e-4);
            assert!((s.temp_c - (25.0 + 10.0)).abs() < 1e-2, "{}", s.temp_c);
            assert_eq!(d.release().finish(), Ok(()));
        }
    }

    /// The boot up to the identity read, answering `got`.
    fn wrong(got: u8) -> String {
        format!(
            "> W 0x6B 0x80\n> D 100000000\n> W 0x68 0x03\n> D 100000000\n> R 0x75 -> 0x{got:02X}\n"
        )
    }

    #[test]
    fn no_chip_is_taken_for_another() {
        // An ICM-20602 (0x12) for an ICM-20608-G, an ICM-20608-G for an
        // ICM-20689, an ICM-20689 for an IAM-20680HP.
        let t = wrong(0x12);
        let mut d = icm20608g::Driver::new(TraceSpi::new(&t, READ), SensorId(0));
        assert_eq!(
            d.init(),
            Err(DriverError::WhoAmI {
                expected: 0xAF,
                got: 0x12
            })
        );
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::NotInitialized));

        let t = wrong(0xAF);
        let mut d = icm20689::Driver::new(TraceSpi::new(&t, READ), SensorId(0));
        assert_eq!(
            d.init(),
            Err(DriverError::WhoAmI {
                expected: 0x98,
                got: 0xAF
            })
        );
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::NotInitialized));

        let t = wrong(0x98);
        let mut d = iam20680hp::Driver::new(TraceSpi::new(&t, READ), SensorId(0));
        assert_eq!(
            d.init(),
            Err(DriverError::WhoAmI {
                expected: 0xF8,
                got: 0x98
            })
        );
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::NotInitialized));
    }

    #[test]
    fn no_sample_without_the_data_ready_flag() {
        for (chip, who) in CHIPS {
            let t = format!("{}> R 0x3A -> 0x00\n", boot(who));
            let mut d = Core::new(TraceSpi::new(&t, READ), SensorId(0), chip);
            d.init().unwrap();
            assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
            assert_eq!(d.release().finish(), Ok(()));
        }
    }
}
