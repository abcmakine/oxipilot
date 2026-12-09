// SPDX-License-Identifier: BSD-3-Clause
//! STM32H7 clock and power setup (ADR-0033 BC7d), from the MCU table's
//! `[clock]` and the board image's crystal.
//!
//! The PLL runs from a 2 MHz reference: the board's crystal divided by
//! half its MHz, or the 64 MHz internal oscillator divided by 32 when the
//! image names no crystal (or an odd one). Its VCO is twice the core
//! clock, P /2 gives the core clock and Q the table's `pll_q_hz`. The
//! supply is the LDO: embassy-stm32 sets `PWR_CR3.LDOEN` on RM0433 parts
//! (the H743), which is the board's `supply = "ldo"`. The H757's direct
//! SMPS is not handled here (no board on the bench; P8).
//!
//! USB (ADR-0033 BC7e): the OTG FS kernel clock is the 48 MHz internal
//! oscillator, trimmed by the clock recovery system from the host's
//! start-of-frame packets; at reset the H7's USB kernel clock is off, so
//! without this the device never enumerates. The crystal-independent
//! source keeps USB up on a board whose image names no crystal.

use embassy_stm32::rcc::mux::Usbsel;
use embassy_stm32::rcc::{
    AHBPrescaler, APBPrescaler, Hse, HseMode, Hsi48Config, Pll, PllDiv, PllMul, PllPreDiv,
    PllSource, Sysclk, VoltageScale,
};
use embassy_stm32::time::Hertz;

use crate::family;

/// The PLL's reference clock, Hz.
const REF_HZ: u32 = 2_000_000;
/// The PLL's VCO, Hz: twice the core clock (P divides by 2).
const VCO_HZ: u32 = 2 * family::SYS_HZ;
/// The internal oscillator, MHz.
const HSI_MHZ: u8 = 64;

/// Keeps every peripheral clock running while the core sleeps: the
/// sleep-mode enables (`RCC_xxLPENR`) all set, as a reset leaves the
/// implemented ones (the write is all ones, reserved bits included).
///
/// A bootloader need not leave them so. Measured on the Cube Orange on
/// 2026-11-26 (ADR-0033 "BC7g notes", DL229): its shipped bootloader enters
/// the firmware with `APB1LLPENR` at 0, and with that TIM5 (the time
/// driver) and TIM6 (the control loop) only count while the core is awake.
/// The executor sleeps whenever it is idle, so the loop stopped after its
/// second step and the watchdog reset the board. Call before
/// `embassy_stm32::init`; the HAL then clears the few bits it means to.
pub fn run_in_sleep() {
    use embassy_stm32::pac::RCC;
    RCC.ahb3lpenr().write(|w| w.0 = u32::MAX);
    RCC.ahb1lpenr().write(|w| w.0 = u32::MAX);
    RCC.ahb2lpenr().write(|w| w.0 = u32::MAX);
    RCC.ahb4lpenr().write(|w| w.0 = u32::MAX);
    RCC.apb3lpenr().write(|w| w.0 = u32::MAX);
    RCC.apb1llpenr().write(|w| w.0 = u32::MAX);
    RCC.apb1hlpenr().write(|w| w.0 = u32::MAX);
    RCC.apb2lpenr().write(|w| w.0 = u32::MAX);
    RCC.apb4lpenr().write(|w| w.0 = u32::MAX);
}

const _: () = assert!(
    VCO_HZ.is_multiple_of(REF_HZ)
        && VCO_HZ / REF_HZ <= 512
        && VCO_HZ.is_multiple_of(family::PLL_Q_HZ)
        && VCO_HZ / family::PLL_Q_HZ <= 128,
    "[clock]: the PLL cannot make sys_hz and pll_q_hz from a 2 MHz reference"
);

/// The `embassy_stm32::init` configuration: PLL1 to `[clock] sys_hz`,
/// the bus dividers and the voltage scale of the table. `hse_mhz` is the
/// board image's crystal (`None`: the internal oscillator).
#[must_use]
pub fn config(hse_mhz: Option<u8>) -> embassy_stm32::Config {
    let mut c = embassy_stm32::Config::default();
    let (source, prediv) = match hse_mhz {
        Some(m @ 4..=48) if m.is_multiple_of(2) => {
            c.rcc.hse = Some(Hse {
                freq: Hertz(u32::from(m) * 1_000_000),
                mode: HseMode::Oscillator,
            });
            (PllSource::HSE, m / 2)
        }
        _ => (PllSource::HSI, HSI_MHZ / 2),
    };
    #[allow(
        clippy::cast_possible_truncation,
        reason = "checked by the const assert"
    )]
    let (mul, q) = (
        (VCO_HZ / REF_HZ - 1) as u16,
        (VCO_HZ / family::PLL_Q_HZ - 1) as u8,
    );
    c.rcc.pll1 = Some(Pll {
        source,
        prediv: PllPreDiv::from_bits(prediv),
        mul: PllMul::from_bits(mul),
        #[cfg(feature = "pll-fracn")]
        fracn: None,
        divp: Some(PllDiv::from_bits(1)), // /2
        divq: Some(PllDiv::from_bits(q)),
        divr: None,
    });
    c.rcc.sys = Sysclk::PLL1_P;
    c.rcc.hsi48 = Some(Hsi48Config {
        sync_from_usb: true,
    });
    c.rcc.mux.usbsel = Usbsel::HSI48;
    c.rcc.d1c_pre = AHBPrescaler::DIV1;
    c.rcc.ahb_pre = ahb(family::AHB_DIV);
    let apb = apb(family::APB_DIV);
    c.rcc.apb1_pre = apb;
    c.rcc.apb2_pre = apb;
    c.rcc.apb3_pre = apb;
    c.rcc.apb4_pre = apb;
    c.rcc.voltage_scale = match family::VOLTAGE_SCALE {
        0 => VoltageScale::Scale0,
        1 => VoltageScale::Scale1,
        2 => VoltageScale::Scale2,
        _ => VoltageScale::Scale3,
    };
    c
}

const _: () = assert!(
    matches!(family::AHB_DIV, 1 | 2 | 4 | 8 | 16) && matches!(family::APB_DIV, 1 | 2 | 4 | 8 | 16),
    "[clock]: ahb_div and apb_div are 1, 2, 4, 8 or 16"
);

const fn ahb(div: u8) -> AHBPrescaler {
    match div {
        2 => AHBPrescaler::DIV2,
        4 => AHBPrescaler::DIV4,
        8 => AHBPrescaler::DIV8,
        16 => AHBPrescaler::DIV16,
        _ => AHBPrescaler::DIV1,
    }
}

const fn apb(div: u8) -> APBPrescaler {
    match div {
        2 => APBPrescaler::DIV2,
        4 => APBPrescaler::DIV4,
        8 => APBPrescaler::DIV8,
        16 => APBPrescaler::DIV16,
        _ => APBPrescaler::DIV1,
    }
}

/// Turns timer `n`'s clock on (`[periph.timN] enable`) and gives the
/// prescaler that makes its counter tick at 1 MHz; `None`: the table has
/// no such timer, or its clock is not a whole number of MHz.
#[must_use]
pub fn timer_1mhz(n: u8) -> Option<u16> {
    let t = crate::periph::instance(&family::TIM, n)?;
    if !t.clock_hz.is_multiple_of(1_000_000) {
        return None;
    }
    let psc = u16::try_from(t.clock_hz / 1_000_000 - 1).ok()?;
    crate::periph::enable(&t);
    Some(psc)
}
