// SPDX-License-Identifier: BSD-3-Clause
//! The control loop's timer on the K3 family (ADR-0059 Decision 6): a
//! DMTimer interrupt at VIM priority 0, the highest an IRQ has, so only
//! the FIQs (the remoteproc mailbox, the watchdog) preempt a step. The
//! STM32 families start their loop timer (TIM6) in the firmware's
//! `setup.rs`; on this family it is a platform fact.
//!
//! DMTimer 3: embassy-k3's time driver keeps DMTimer 2 (its default), and
//! the other timers are free on the MAIN R5F. A step still running when
//! the next period starts is an overrun, counted by embassy-k3 and read
//! with [`overruns`].

use embassy_k3::peripherals::TIMER3;
use embassy_k3::timer::{Config, Error, PeriodicTimer};
use embassy_sync::once_lock::OnceLock;

/// The running timer, kept for its overrun count (and so it is never
/// dropped, which would stop it).
static TIMER: OnceLock<PeriodicTimer<'static>> = OnceLock::new();

/// Starts `step` at `hz` at VIM priority 0. Once, at boot, after the
/// control state is installed.
///
/// # Errors
/// The timer could not be powered, the rate is out of range, or the
/// timer was started already.
pub fn start(hz: u16, step: fn()) -> Result<(), Error> {
    let mut config = Config::default();
    config.frequency = u32::from(hz);
    config.priority = 0;
    if TIMER.try_get().is_some() {
        return Err(Error::InvalidFrequency);
    }
    // SAFETY: the firmware does not use embassy-k3's TIMER3 singleton: the
    // loop is its only owner, started once (checked above).
    let t = PeriodicTimer::new(unsafe { TIMER3::steal() }, config, step)?;
    let _ = TIMER.init(t);
    Ok(())
}

/// Periods that started before the previous step had returned.
#[must_use]
pub fn overruns() -> u32 {
    TIMER.try_get().map_or(0, PeriodicTimer::overruns)
}
