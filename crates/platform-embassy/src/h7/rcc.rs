// SPDX-License-Identifier: BSD-3-Clause
//! The H7's peripheral clock enables, timer bases and timer clocks: the
//! family part of the shared GPIO, timer PWM, one-wire and boot-request
//! modules at the crate root (the F4's is `f4/rcc.rs`). Every base, enable
//! bit and kernel clock is the MCU table's (`crate::family`, ADR-0033
//! BC7d), never the source's.

use embassy_stm32::pac;

/// The port's clock: bit `bit + port` of the enable register
/// (`[periph.gpio] enable` of the MCU table).
pub(crate) fn gpio_enable(port: u8) {
    let (reg, bit) = crate::family::GPIO_ENABLE;
    // SAFETY: the RCC enable register of the GPIO ports (MCU table);
    // read-modify-write of this port's bit only, at boot, before the
    // port is used.
    unsafe { crate::periph::set_bit(reg, u32::from(bit) + u32::from(port)) };
}

/// Base address of a timer with output channels (`[periph.timN]` of the
/// MCU table); `None` for the timers this platform keeps for itself
/// (TIM5 the time driver, TIM6 the control loop, TIM7 the 1-wire tick)
/// or that the table does not list.
pub(crate) const fn timer_base(timer: u8) -> Option<usize> {
    match timer_instance(timer) {
        Some(t) => Some(t.base),
        None => None,
    }
}

const fn timer_instance(timer: u8) -> Option<crate::family::Instance> {
    let k = timer as usize;
    if matches!(timer, 5..=7) || k >= crate::family::TIM.len() {
        None
    } else {
        crate::family::TIM[k]
    }
}

/// Counter clock of a timer (its kernel clock from the MCU table).
#[must_use]
pub const fn timer_clock_hz(timer: u8) -> Option<u32> {
    match timer_instance(timer) {
        Some(t) => Some(t.clock_hz),
        None => None,
    }
}

/// The timer's clock enable bit (`[periph.timN] enable`).
pub(crate) fn timer_enable(timer: u8) {
    if let Some(t) = timer_instance(timer) {
        // SAFETY: the RCC enable register and bit of this timer (MCU
        // table); read-modify-write of that bit only, at boot.
        unsafe { crate::periph::set_bit(t.enable, u32::from(t.bit)) };
    }
}

/// TIM7, the one-wire tick (`[periph.tim7]`).
const TIM7: crate::family::Instance = match crate::family::TIM[7] {
    Some(t) => t,
    None => panic!("the MCU table has no [periph.tim7]"),
};

/// TIM7's kernel clock (`[periph.tim7] clock`), Hz.
pub(crate) const TICK_TIMER_HZ: u32 = TIM7.clock_hz;

/// Turns on TIM7's clock.
pub(crate) fn tick_timer_enable() {
    // SAFETY: TIM7's RCC enable register and bit (MCU table), set once
    // before the timer is programmed.
    unsafe {
        crate::periph::set_bit(TIM7.enable, u32::from(TIM7.bit));
    }
}

/// Opens the backup domain for writing: PWR's DBP bit, then the RTC's
/// APB clock.
pub(crate) fn backup_write_enable() {
    pac::PWR.cr1().modify(|w| w.set_dbp(true));
    pac::RCC.apb4enr().modify(|w| w.set_rtcapben(true));
}

/// The RTC's APB clock, needed to read its backup registers.
pub(crate) fn rtc_read_enable() {
    pac::RCC.apb4enr().modify(|w| w.set_rtcapben(true));
}
