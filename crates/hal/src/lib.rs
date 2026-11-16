// SPDX-License-Identifier: Apache-2.0
//! Hardware abstraction surface (HAL).
//!
//! The cost of porting to a new MCU is directly proportional to the width of
//! this surface (plan §5.2). So the surface is **deliberately narrow**: eight
//! trait groups, ~25 required functions, ~36 with the defaults.
//!
//! | Group | Source | Required functions |
//! |---|---|---|
//! | [`Clock`] | this crate | `now_us`, `resolution_ns` |
//! | GPIO ([`gpio`]) | `embedded-hal` 1.0 | `set_high`, `set_low`, `is_high`, `is_low` |
//! | [`SerialPort`] | `embedded-io` 0.6 + [`SerialConfig`] | `read`, `write`, `flush`, `set_baud`, `baud` |
//! | SPI ([`spi::SpiDevice`]) | `embedded-hal` 1.0 | `transaction` |
//! | I2C ([`i2c::I2c`]) | `embedded-hal` 1.0 | `transaction` |
//! | [`PwmOut`] | this crate | `configure`, `protocol`, `channel_count`, `write_raw`, `stop` |
//! | [`Storage`] | this crate | `capacity`, `erase_size`, `read`, `write`, `erase` |
//! | [`Rng`] + [`UniqueId`] | this crate | `fill_bytes`, `unique_id` |
//!
//! Where there is a standard equivalent, the `embedded-hal`/`embedded-io`
//! traits are re-exported **as they are**; so the existing STM32 HALs provide
//! most of this surface for free (ADR-0010).
//!
//! Pin configuration (alternate function, pull, speed) is **not** a run-time
//! trait: it is applied once at initialization from the board definition
//! (`boards/*.toml`) and is the job of the platform layer.
//!
//! # Optional traits
//!
//! ADC and CAN are behind cargo features (`adc`, `can`). An MCU port that does
//! not support them does not enable these features, and that capability is not
//! compiled into that binary. USB is not defined yet; it will come together
//! with the configurator (Phase 2).
//!
//! # License and dependency direction
//!
//! This crate is Apache-2.0 and cannot depend on any GPL-licensed crate. So
//! time is given as plain `u64` microseconds instead of
//! `core-types::Timestamp`; the conversion is done in the platform layer. The
//! core (`core-*`) never sees this crate (ADR-0003).
#![no_std]
#![deny(missing_docs)]

#[cfg(feature = "adc")]
pub mod adc;
#[cfg(feature = "can")]
pub mod can;
pub mod clock;
pub mod error;
pub mod id;
#[cfg(any(test, feature = "mock"))]
pub mod mock;
pub mod pwm;
pub mod serial;
pub mod storage;
pub mod watchdog;

pub use clock::Clock;
pub use error::{Error, ErrorKind};
pub use id::{Rng, UniqueId};
pub use pwm::{OutputProtocol, PwmOut};
pub use serial::{SerialConfig, SerialPort};
pub use storage::{Region, Storage};
pub use watchdog::{ResetCause, Watchdog};

/// GPIO: the `embedded-hal` 1.0 digital pin traits.
pub mod gpio {
    pub use embedded_hal::digital::{ErrorType, InputPin, OutputPin, PinState, StatefulOutputPin};
}

/// SPI: `embedded-hal` 1.0.
///
/// What the plan calls "SpiBus" is [`SpiDevice`](spi::SpiDevice) here: it
/// includes chip-select management and it is the only thing a driver needs.
/// `embedded-hal`'s own `SpiBus` trait (a raw bus without CS) is used in the
/// platform layer that manages the shared bus; it is not given to drivers.
pub mod spi {
    pub use embedded_hal::spi::{
        Error, ErrorKind, ErrorType, MODE_0, MODE_3, Mode, Operation, SpiDevice,
    };
}

/// I2C: `embedded-hal` 1.0.
pub mod i2c {
    pub use embedded_hal::i2c::{
        Error, ErrorKind, ErrorType, I2c, NoAcknowledgeSource, Operation, SevenBitAddress,
    };
}
