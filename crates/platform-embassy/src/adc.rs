// SPDX-License-Identifier: GPL-3.0-or-later
//! ADC1 at register level: single software-started conversions for the
//! battery monitor (roadmap B1), never from the control interrupt.
//!
//! Setup: ADC clock PCLK2 / 4 (84 MHz / 4 = 21 MHz, under the 36 MHz
//! limit), 12-bit, right-aligned, 480-cycle sample time (a divider of tens
//! of kilohms needs a long sample; 23 us a conversion). The reference is
//! taken as 3.3 V (VDDA on the usual flight controller); it is not
//! measured against VREFINT, so a board whose 3.3 V rail is off reads off
//! by the same ratio (checked against a multimeter on the bench).

use embassy_stm32::pac;
use embassy_stm32::pac::adc::vals::SampleTime;
use embassy_stm32::pac::adccommon::vals::Adcpre;
use oxi_hal::adc::Adc;
use oxi_hal::error::ErrorKind;

use crate::gpio::Pin;

/// Assumed reference voltage, mV.
pub const VREF_MV: u32 = 3300;
/// Full scale of a 12-bit conversion.
const FULL: u32 = 4095;
/// Highest ADC1 channel (16 temperature, 17 VREFINT, 18 VBAT).
const MAX_CHANNEL: u8 = 18;
/// Bound on the end-of-conversion wait, loop turns (a conversion takes
/// about 4000 CPU cycles; this is several times that).
const WAIT_TURNS: u32 = 20_000;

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
    /// Clocks and powers ADC1, and sets `pins` to analog mode.
    #[must_use]
    pub fn new(pins: &[Pin]) -> Self {
        for p in pins {
            p.analog();
        }
        pac::RCC.apb2enr().modify(|w| w.set_adc1en(true));
        pac::ADC123_COMMON
            .ccr()
            .modify(|w| w.set_adcpre(Adcpre::DIV4));
        pac::ADC1.cr1().write(|_| {});
        pac::ADC1.cr2().write(|w| w.set_adon(true));
        // ADC power-up time (tSTAB, a few microseconds).
        crate::delay_ns(10_000);
        Self { _private: () }
    }

    /// One conversion of `channel`, raw 12-bit.
    ///
    /// # Errors
    /// `OutOfBounds` for a channel past 18, `Timeout` when the conversion
    /// does not end.
    pub fn read_raw(&mut self, channel: u8) -> Result<u16, AdcError> {
        if channel > MAX_CHANNEL {
            return Err(AdcError(ErrorKind::OutOfBounds));
        }
        let a = pac::ADC1;
        let ch = usize::from(channel);
        if ch >= 10 {
            a.smpr1()
                .modify(|w| w.set_smp(ch - 10, SampleTime::CYCLES480));
        } else {
            a.smpr2().modify(|w| w.set_smp(ch, SampleTime::CYCLES480));
        }
        a.sqr1().modify(|w| w.set_l(0));
        a.sqr3().modify(|w| w.set_sq(0, channel));
        a.sr().modify(|w| w.set_eoc(false));
        a.cr2().modify(|w| w.set_swstart(true));
        for _ in 0..WAIT_TURNS {
            if a.sr().read().eoc() {
                return Ok(a.dr().read().data());
            }
        }
        Err(AdcError(ErrorKind::Timeout))
    }
}

impl Adc for Adc1 {
    type Error = AdcError;

    fn channel_count(&self) -> u8 {
        MAX_CHANNEL + 1
    }

    fn read_mv(&mut self, channel: u8) -> Result<u16, Self::Error> {
        let raw = u32::from(self.read_raw(channel)?);
        u16::try_from(raw * VREF_MV / FULL).map_err(|_| AdcError(ErrorKind::Other))
    }
}
