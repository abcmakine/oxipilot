// SPDX-License-Identifier: BSD-3-Clause
//! Motor and servo outputs of the K3 family (ADR-0059): EPWM modules.
//!
//! An EPWM module drives two outputs (A, B) on one period, as an STM32
//! timer drives its channels: the board file gives each output's module
//! and channel (`epwmN_a`, `epwmN_b` in the MCU table), the image carries
//! them as a timer number and channel 1 (A) or 2 (B).
//!
//! Each module has a lock-free [`Trip`] that forces both its outputs low
//! from any context; the watchdog's expiry calls it on every module
//! (ADR-0059 Decision 10).
//!
//! Stage K1 has the outputs. PWM and OneShot come in stage K2 (outputs
//! wired, motors not powered), DShot300 in stage K5.

use embassy_k3::Peri;
use embassy_k3::pwm::{Channel, Error, Instance, Pwm};

pub use embassy_k3::pwm::Trip;

/// The most EPWM outputs the family drives (three modules, two each).
pub const MAX_OUTPUTS: usize = 6;

/// The image's channel byte (1: A, 2: B) as an EPWM channel.
#[must_use]
pub const fn channel(image_channel: u8) -> Option<Channel> {
    match image_channel {
        1 => Some(Channel::A),
        2 => Some(Channel::B),
        _ => None,
    }
}

/// One EPWM module running at a fixed frame rate, both outputs low.
pub struct EpwmModule {
    pwm: Pwm<'static>,
}

impl EpwmModule {
    /// Powers module `peri` and starts it at `frame_hz` with both outputs
    /// low.
    ///
    /// # Errors
    /// The module could not be powered, or the rate is out of range.
    pub fn new<T: Instance>(peri: Peri<'static, T>, frame_hz: u32) -> Result<Self, Error> {
        Ok(Self {
            pwm: Pwm::new(peri, frame_hz)?,
        })
    }

    /// Sets output `ch`'s pulse, µs.
    pub fn set_pulse_us(&mut self, ch: Channel, us: u32) {
        self.pwm.set_pulse_us(ch, us);
    }

    /// The module's trip handle (for the watchdog's motor cut).
    #[must_use]
    pub fn trip_handle(&self) -> Trip {
        self.pwm.trip_handle()
    }

    /// Releases a trip; only the arming path calls it (ADR-0059 Decision
    /// 10).
    pub fn clear_trip(&mut self) {
        self.pwm.clear_trip();
    }
}
