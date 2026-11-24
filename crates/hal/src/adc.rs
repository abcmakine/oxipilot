// SPDX-License-Identifier: BSD-3-Clause
//! Analog-to-digital converter (optional, `adc` feature).
//!
//! Typical use: battery voltage and current, an analog airspeed sensor, RSSI.

use crate::error::Error;

/// ADC channels.
pub trait Adc {
    /// Error type.
    type Error: Error;

    /// Number of channels.
    fn channel_count(&self) -> u8;

    /// The voltage at the ADC pin of a channel, in millivolts.
    ///
    /// The scale (e.g. a voltage divider ratio) comes from the board definition
    /// and is applied in the driver layer; the HAL only reports the voltage at
    /// the pin.
    fn read_mv(&mut self, channel: u8) -> Result<u16, Self::Error>;
}
