// SPDX-License-Identifier: BSD-3-Clause
//! STM32H7 ADC (v4 IP). **BC7d stub** (ADR-0033; the battery monitor on
//! the H7 is a later package): the F4 module's public surface, so the
//! firmware type-checks for the H7; no register is touched and every
//! conversion fails ([`ErrorKind::Other`]).

use oxi_hal::adc::Adc;
use oxi_hal::error::ErrorKind;

use crate::gpio::Pin;

/// Assumed reference voltage, mV.
pub const VREF_MV: u32 = 3300;

/// ADC1.
pub struct Adc1 {
    _private: (),
}

/// Why a conversion did not give a value.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct AdcError(pub ErrorKind);

impl oxi_hal::error::Error for AdcError {
    fn kind(&self) -> ErrorKind {
        self.0
    }
}

impl Adc1 {
    /// BC7d stub: configures nothing.
    #[must_use]
    pub fn new(_pins: &[Pin]) -> Self {
        Self { _private: () }
    }

    /// BC7d stub: always an error.
    ///
    /// # Errors
    /// Always, until the H7 ADC driver exists.
    pub fn read_raw(&mut self, _channel: u8) -> Result<u16, AdcError> {
        Err(AdcError(ErrorKind::Other))
    }
}

impl Adc for Adc1 {
    type Error = AdcError;

    fn channel_count(&self) -> u8 {
        0
    }

    fn read_mv(&mut self, channel: u8) -> Result<u16, Self::Error> {
        self.read_raw(channel)
    }
}
