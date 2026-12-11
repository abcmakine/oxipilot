// SPDX-License-Identifier: BSD-3-Clause
//! The F4's peripheral clock enables, timer bases and timer clocks: the
//! family part of the shared GPIO, timer PWM, one-wire and boot-request
//! modules at the crate root (the H7's is `h7/rcc.rs`, read from the MCU
//! table). The F4 tables carry no `[periph.*]` instances, so the bases and
//! enable bits are the PAC's and the reference manual's.

use embassy_stm32::pac;

/// Turns on the clock of GPIO port `port` (A = 0).
pub(crate) fn gpio_enable(port: u8) {
    pac::RCC.ahb1enr().modify(|w| match port {
        0 => w.set_gpioaen(true),
        1 => w.set_gpioben(true),
        2 => w.set_gpiocen(true),
        3 => w.set_gpioden(true),
        4 => w.set_gpioeen(true),
        5 => w.set_gpiofen(true),
        6 => w.set_gpiogen(true),
        7 => w.set_gpiohen(true),
        8 => w.set_gpioien(true),
        9 => w.set_gpiojen(true),
        _ => w.set_gpioken(true),
    });
}

/// Base address of a timer with output channels; `None` for the timers
/// this platform keeps for itself or that have no channels.
pub(crate) const fn timer_base(timer: u8) -> Option<usize> {
    Some(match timer {
        1 => 0x4001_0000,
        2 => 0x4000_0000,
        3 => 0x4000_0400,
        4 => 0x4000_0800,
        8 => 0x4001_0400,
        9 => 0x4001_4000,
        10 => 0x4001_4400,
        11 => 0x4001_4800,
        12 => 0x4000_1800,
        13 => 0x4000_1C00,
        14 => 0x4000_2000,
        _ => return None,
    })
}

/// Counter clock of a timer as `embassy_stm32::init` sets the clocks up
/// (168 MHz core): timers on APB2 (TIM1, TIM8..TIM11) run at 168 MHz,
/// timers on APB1 at 84 MHz. `None` for a timer `TimerPwm` does not
/// drive.
#[must_use]
pub const fn timer_clock_hz(timer: u8) -> Option<u32> {
    match timer {
        1 | 8..=11 => Some(crate::SYSCLK_HZ),
        2..=4 | 12..=14 => Some(crate::SYSCLK_HZ / 2),
        _ => None,
    }
}

/// Turns on the clock of a timer with output channels.
pub(crate) fn timer_enable(timer: u8) {
    match timer {
        1 => pac::RCC.apb2enr().modify(|w| w.set_tim1en(true)),
        8 => pac::RCC.apb2enr().modify(|w| w.set_tim8en(true)),
        9 => pac::RCC.apb2enr().modify(|w| w.set_tim9en(true)),
        10 => pac::RCC.apb2enr().modify(|w| w.set_tim10en(true)),
        11 => pac::RCC.apb2enr().modify(|w| w.set_tim11en(true)),
        2 => pac::RCC.apb1enr().modify(|w| w.set_tim2en(true)),
        3 => pac::RCC.apb1enr().modify(|w| w.set_tim3en(true)),
        4 => pac::RCC.apb1enr().modify(|w| w.set_tim4en(true)),
        12 => pac::RCC.apb1enr().modify(|w| w.set_tim12en(true)),
        13 => pac::RCC.apb1enr().modify(|w| w.set_tim13en(true)),
        14 => pac::RCC.apb1enr().modify(|w| w.set_tim14en(true)),
        _ => {}
    }
}

/// Counter clock of TIM7, the one-wire tick: APB1 timers, 84 MHz.
pub(crate) const TICK_TIMER_HZ: u32 = 84_000_000;

/// Turns on TIM7's clock.
pub(crate) fn tick_timer_enable() {
    pac::RCC.apb1enr().modify(|w| w.set_tim7en(true));
}

/// Opens the backup domain for writing: the PWR clock, then PWR's DBP bit.
pub(crate) fn backup_write_enable() {
    pac::RCC.apb1enr().modify(|w| w.set_pwren(true));
    pac::PWR.cr1().modify(|w| w.set_dbp(true));
}

/// The RTC registers need no clock of their own to be read on the F4.
#[inline(always)]
pub(crate) fn rtc_read_enable() {}
