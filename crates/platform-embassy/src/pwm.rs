// SPDX-License-Identifier: BSD-3-Clause
//! Timer PWM outputs (brushed motors), from the board image's output
//! entries: pin, alternate function, timer instance and channel, all
//! solved by boardlint. Nothing here knows a board; the frequency and the
//! duty come from the caller (`oxi_drivers::esc::brushed`).
//!
//! Registers are written directly: the timer is picked at run time from
//! the image, and Embassy's typed timer drivers are chosen at compile
//! time. The channel layout (CR1, EGR, CCMR1/2, CCER, PSC, ARR, CCR1..4,
//! BDTR) is the same on every STM32F4 timer that has output channels.
//!
//! **Safe states** (a brushed motor has no ESC: whatever duty the pin
//! carries, the motor gets):
//! - At reset the pins are inputs; a board that drives a transistor gate
//!   pulls it down, so the motor is off until this module runs.
//! - [`TimerPwm::new`] writes every compare register to 0 and starts the
//!   timer **before** a pin becomes a timer output: the first edge on the
//!   pin is a 0 % duty period.
//! - [`stop_all`] (the panic handler) writes 0 to every compare register in
//!   use and turns the pins back into inputs with the pull-down. A
//!   watchdog reset returns the pins to inputs by itself.
//! - Timers the platform uses itself (TIM5: Embassy's time driver; TIM6
//!   and TIM7: no output channels, TIM6 is the control loop) are refused.

use core::ptr::{read_volatile, write_volatile};
use core::sync::atomic::{AtomicU8, AtomicU32, Ordering};

#[cfg(feature = "stm32f4")]
use embassy_stm32::pac;

use crate::gpio::Pin;

/// Most PWM outputs on one board.
pub const MAX_OUTPUTS: usize = 16;

/// One output from the board image.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PwmPin {
    /// Board-image pin byte.
    pub pin: u8,
    /// Its timer alternate function.
    pub af: u8,
    /// Timer instance (`tim2` -> 2).
    pub timer: u8,
    /// Channel 1..=4.
    pub channel: u8,
}

/// Why the outputs could not be set up.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PwmError {
    /// Not a timer with output channels on this MCU, or one the platform
    /// uses itself.
    BadTimer,
    /// Channel outside 1..=4.
    BadChannel,
    /// Invalid pin byte.
    BadPin,
    /// Two outputs on one timer with different periods.
    PeriodMismatch,
}

/// Timer register offsets.
const CR1: usize = 0x00;
const EGR: usize = 0x14;
const CCMR1: usize = 0x18;
const CCER: usize = 0x20;
const PSC: usize = 0x28;
const ARR: usize = 0x2C;
const CCR1: usize = 0x34;
const BDTR: usize = 0x44;
/// GPIO port register offsets.
const MODER: usize = 0x00;
const PUPDR: usize = 0x0C;

/// Compare register address of each output in use (0: none), for
/// [`stop_all`], which may run when nothing else can be trusted.
static CCR_ADDR: [AtomicU32; MAX_OUTPUTS] = [const { AtomicU32::new(0) }; MAX_OUTPUTS];
/// Pin byte of each output in use (`NONE`: none).
static PIN_CODE: [AtomicU8; MAX_OUTPUTS] =
    [const { AtomicU8::new(oxi_board::image::NONE) }; MAX_OUTPUTS];

/// Base address of a timer with output channels; `None` for the timers
/// this platform keeps for itself or that have no channels.
#[cfg(feature = "stm32f4")]
pub(crate) const fn base(timer: u8) -> Option<usize> {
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

/// Base address of a timer with output channels (`[periph.timN]` of the
/// MCU table); `None` for the timers this platform keeps for itself
/// (TIM5 the time driver, TIM6 the control loop, TIM7 the 1-wire tick)
/// or that the table does not list.
#[cfg(feature = "stm32h7")]
pub(crate) const fn base(timer: u8) -> Option<usize> {
    match timer_instance(timer) {
        Some(t) => Some(t.base),
        None => None,
    }
}

#[cfg(feature = "stm32h7")]
const fn timer_instance(timer: u8) -> Option<crate::family::Instance> {
    let k = timer as usize;
    if matches!(timer, 5..=7) || k >= crate::family::TIM.len() {
        None
    } else {
        crate::family::TIM[k]
    }
}

/// Counter clock of a timer (its kernel clock from the MCU table).
#[cfg(feature = "stm32h7")]
#[must_use]
pub const fn timer_clock_hz(timer: u8) -> Option<u32> {
    match timer_instance(timer) {
        Some(t) => Some(t.clock_hz),
        None => None,
    }
}

/// Counter clock of a timer as `embassy_stm32::init` sets the clocks up
/// (168 MHz core): timers on APB2 (TIM1, TIM8..TIM11) run at 168 MHz,
/// timers on APB1 at 84 MHz. `None` for a timer [`TimerPwm`] does not
/// drive.
#[cfg(feature = "stm32f4")]
#[must_use]
pub const fn timer_clock_hz(timer: u8) -> Option<u32> {
    match timer {
        1 | 8..=11 => Some(crate::SYSCLK_HZ),
        2..=4 | 12..=14 => Some(crate::SYSCLK_HZ / 2),
        _ => None,
    }
}

#[cfg(feature = "stm32f4")]
pub(crate) fn enable_clock(timer: u8) {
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

/// The timer's clock enable bit (`[periph.timN] enable`).
#[cfg(feature = "stm32h7")]
pub(crate) fn enable_clock(timer: u8) {
    if let Some(t) = timer_instance(timer) {
        // SAFETY: the RCC enable register and bit of this timer (MCU
        // table); read-modify-write of that bit only, at boot.
        unsafe { crate::periph::set_bit(t.enable, u32::from(t.bit)) };
    }
}

/// # Safety
/// `addr` must be a peripheral register of this MCU.
unsafe fn write(addr: usize, v: u32) {
    // SAFETY: the caller's contract.
    unsafe { write_volatile(addr as *mut u32, v) }
}

/// # Safety
/// `addr` must be a peripheral register of this MCU.
unsafe fn read(addr: usize) -> u32 {
    // SAFETY: the caller's contract.
    unsafe { read_volatile(addr as *const u32) }
}

/// Timer PWM outputs, running.
pub struct TimerPwm {
    n: usize,
    /// Per output: compare register address and ticks per period.
    out: [(usize, u32); MAX_OUTPUTS],
}

impl TimerPwm {
    /// Sets up `pins` (at most [`MAX_OUTPUTS`]; the rest are ignored) at
    /// 0 % duty. `setup(timer)` gives the prescaler and the ticks per
    /// period for that timer's clock (see [`timer_clock_hz`]), or `None`
    /// when the frequency cannot be made; every output on one timer must
    /// get the same answer.
    ///
    /// # Errors
    /// See [`PwmError`]; on an error no pin has been switched to the timer.
    pub fn new(
        pins: &[PwmPin],
        setup: impl Fn(u8) -> Option<(u16, u32)>,
    ) -> Result<Self, PwmError> {
        let pins = pins.get(..pins.len().min(MAX_OUTPUTS)).unwrap_or(&[]);
        let mut d = Self {
            n: 0,
            out: [(0, 0); MAX_OUTPUTS],
        };
        // Check everything before touching a register.
        let mut timing = [(0u8, 0u16, 0u32); MAX_OUTPUTS];
        for (k, p) in pins.iter().enumerate() {
            base(p.timer).ok_or(PwmError::BadTimer)?;
            if !(1..=4).contains(&p.channel) {
                return Err(PwmError::BadChannel);
            }
            Pin::from_code(p.pin).ok_or(PwmError::BadPin)?;
            let (psc, period) = setup(p.timer).ok_or(PwmError::PeriodMismatch)?;
            if period == 0 || period > 65_536 {
                return Err(PwmError::PeriodMismatch);
            }
            if timing[..k]
                .iter()
                .any(|&(t, s, q)| t == p.timer && (s, q) != (psc, period))
            {
                return Err(PwmError::PeriodMismatch);
            }
            if let Some(t) = timing.get_mut(k) {
                *t = (p.timer, psc, period);
            }
        }
        // Timers: stopped, compare 0, PWM mode 1 with preload, channel
        // enabled, registers loaded, counting.
        for (k, p) in pins.iter().enumerate() {
            let Some(b) = base(p.timer) else { continue };
            let (_, psc, period) = timing.get(k).copied().unwrap_or_default();
            let first = !pins[..k].iter().any(|q| q.timer == p.timer);
            let ch = usize::from(p.channel - 1);
            let ccr = b + CCR1 + 4 * ch;
            // SAFETY: `b` is the base of a timer with output channels
            // (`base`); the offsets are its registers.
            unsafe {
                if first {
                    enable_clock(p.timer);
                    write(b + CR1, 0);
                    write(b + PSC, u32::from(psc));
                    write(b + ARR, period - 1);
                }
                write(ccr, 0);
                let ccmr = b + CCMR1 + 4 * (ch / 2);
                let shift = 8 * (ch % 2);
                let mode = (0b110 << 4 | 1 << 3) << shift; // OCxM = PWM 1, OCxPE
                write(ccmr, (read(ccmr) & !(0xFF << shift)) | mode);
                let ccer = b + CCER;
                write(ccer, (read(ccer) & !(0b11 << (4 * ch))) | 1 << (4 * ch));
                if matches!(p.timer, 1 | 8) {
                    write(b + BDTR, read(b + BDTR) | 1 << 15); // MOE
                }
                write(b + EGR, 1); // UG: load PSC, ARR and the compares
                write(b + CR1, 1 << 7 | 1); // ARPE, CEN
            }
            if let (Some(a), Some(c)) = (d.out.get_mut(d.n), CCR_ADDR.get(d.n)) {
                *a = (ccr, period);
                #[allow(clippy::cast_possible_truncation, reason = "32-bit MCU addresses")]
                c.store(ccr as u32, Ordering::Relaxed);
            }
            d.n += 1;
        }
        // Only now the pins: driven low first, then handed to the timer.
        for (k, p) in pins.iter().enumerate() {
            if let Some(pin) = Pin::from_code(p.pin) {
                pin.output(false);
                pin.alternate(p.af);
            }
            if let Some(c) = PIN_CODE.get(k) {
                c.store(p.pin, Ordering::Relaxed);
            }
        }
        Ok(d)
    }

    /// Number of outputs.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.n
    }

    /// Whether there are no outputs.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.n == 0
    }

    /// Ticks per period of output `k` (a compare value of this is 100 %).
    #[must_use]
    pub fn period(&self, k: usize) -> u32 {
        self.out.get(k).map_or(0, |o| o.1)
    }

    /// Writes one compare value per output (missing ones: 0). Takes
    /// effect at the next period (preload).
    ///
    /// Runs in every control step (ADR-0026): out of line and a plain
    /// index loop, so its code does not depend on `new`'s use of the same
    /// iterator adapters (at `opt-level = "z"` it called `Enumerate::next`
    /// once per output).
    #[inline(never)]
    pub fn set(&mut self, compare: &[u32]) {
        let mut k = 0;
        while k < self.n {
            if let Some(&(ccr, period)) = self.out.get(k) {
                let c = compare.get(k).copied().unwrap_or(0).min(period);
                // SAFETY: `ccr` is a compare register set up in `new`.
                unsafe { write(ccr, c) };
            }
            k += 1;
        }
    }
}

/// Every PWM output to 0 % and its pin to an input with the pull-down.
/// For the panic handler: no allocation, no lock, only atomics and
/// register writes, so it works from any state.
pub fn stop_all() {
    for a in &CCR_ADDR {
        let addr = a.load(Ordering::Relaxed);
        if addr != 0 {
            // SAFETY: only compare registers are stored (`TimerPwm::new`).
            unsafe { write(addr as usize, 0) };
        }
    }
    for c in &PIN_CODE {
        let Some(pin) = Pin::from_code(c.load(Ordering::Relaxed)) else {
            continue;
        };
        let n = 2 * u32::from(pin.num());
        let moder = pin.port_register(MODER);
        let pupdr = pin.port_register(PUPDR);
        // SAFETY: GPIO port registers of a pin that was set up in `new`.
        unsafe {
            write(pupdr, (read(pupdr) & !(0b11 << n)) | 0b10 << n);
            write(moder, read(moder) & !(0b11 << n));
        }
    }
}
