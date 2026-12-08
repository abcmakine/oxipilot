// SPDX-License-Identifier: BSD-3-Clause
//! ADC of the K3 family (ADR-0059): absent. The AM67A's MCU table lists no
//! ADC (the AM67A has none the R5F can sample a battery divider with), so
//! a board file of the family names no `battery_adc` and the battery
//! monitor takes its "no ADC" path. This is the STM32 surface with no
//! channel; every conversion is refused as unsupported.

use oxi_hal::adc::Adc;
use oxi_hal::error::ErrorKind;

use crate::gpio::Pin;

/// No ADC.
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
    /// No ADC to configure: no channel.
    #[must_use]
    pub fn new(_pins: &[Pin]) -> Self {
        Self { _private: () }
    }
}

impl Adc for Adc1 {
    type Error = AdcError;

    fn channel_count(&self) -> u8 {
        0
    }

    fn read_mv(&mut self, _channel: u8) -> Result<u16, Self::Error> {
        Err(AdcError(ErrorKind::Unsupported))
    }
}
