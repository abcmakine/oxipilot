// SPDX-License-Identifier: BSD-3-Clause
//! Motor and servo outputs of the K3 family (ADR-0059): EPWM modules.
//!
//! The same surface as the STM32's `pwm` module: [`TimerPwm::new`] from
//! the image's outputs and a prescaler and period per timer, then one
//! compare value per output and step ([`TimerPwm::set`]). An EPWM module
//! drives two outputs (A, B) on one period, as an STM32 timer drives its
//! channels: the board file gives each output's module and channel
//! (`epwmN_a`, `epwmN_b` in the MCU table), the image carries them as
//! timer `N` and channel 1 (A) or 2 (B).
//!
//! The firmware computes its compare values for a timer clock of
//! [`timer_clock_hz`] and a prescaler, as on the STM32; embassy-k3 picks
//! the module's own prescaler for the same frame rate, and [`TimerPwm::set`]
//! scales each compare value to the module's counts.
//!
//! **Safe states** (ADR-0059 Decision 10): a module starts with both
//! outputs low and its pads are muxed to it after that. Each module's
//! lock-free trip handle is published in [`TRIPS`]; [`stop_all`] (the
//! watchdog's expiry and the panic path) forces every module low, and the
//! trip holds until [`release_trips`] is called on the arming path.

use core::sync::atomic::{AtomicBool, Ordering};

use embassy_k3::peripherals::{EPWM0, EPWM1, EPWM2};
use embassy_k3::pwm::{Channel, Pwm, Trip};
use embassy_sync::once_lock::OnceLock;

use crate::gpio::{Dir, Pin};

/// Most PWM outputs on one board (the STM32's bound; the AM67A has six).
pub const MAX_OUTPUTS: usize = 16;

/// The EPWM modules of the MCU table (`epwm0`..`epwm2`).
const MODULES: usize = 3;

/// The EPWM functional clock the firmware's compare values are computed
/// for (embassy-k3 `pwm.rs`: the module clock TISCI reports, 250 MHz by
/// default). The module's real prescaler is chosen from the frame rate,
/// so this only sets the resolution of the firmware's arithmetic.
const EPWM_CLOCK_HZ: u32 = 250_000_000;

/// The trip handle of every started module, set once by [`TimerPwm::new`].
/// `try_get` is a plain atomic load, so [`stop_all`] may run in an FIQ.
static TRIPS: OnceLock<[Option<Trip>; MODULES]> = OnceLock::new();

/// Set by [`release_trips`], taken by the next [`TimerPwm::set`].
static RELEASE: AtomicBool = AtomicBool::new(false);

/// One output from the board image.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PwmPin {
    /// Board-image pin code.
    pub pin: u8,
    /// The pad's EPWM mux mode.
    pub af: u8,
    /// EPWM module (`epwm1` -> 1).
    pub timer: u8,
    /// Channel 1 (A) or 2 (B).
    pub channel: u8,
}

/// Why the outputs could not be set up.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PwmError {
    /// Not an EPWM module of this MCU, or one that could not be powered or
    /// cannot make the frame rate.
    BadTimer,
    /// Channel other than 1 (A) or 2 (B).
    BadChannel,
    /// Invalid pin code.
    BadPin,
    /// Two outputs on one module with different periods.
    PeriodMismatch,
}

/// Counter clock of a module's compare values (see the module notes);
/// `None` for a module this MCU does not have.
#[must_use]
pub const fn timer_clock_hz(timer: u8) -> Option<u32> {
    if (timer as usize) < MODULES {
        Some(EPWM_CLOCK_HZ)
    } else {
        None
    }
}

/// The image's channel byte (1: A, 2: B) as an EPWM channel.
const fn channel(image_channel: u8) -> Option<Channel> {
    match image_channel {
        1 => Some(Channel::A),
        2 => Some(Channel::B),
        _ => None,
    }
}

/// One output: its module, channel, the firmware's ticks per period and
/// the module's counts per period.
#[derive(Clone, Copy)]
struct Out {
    module: usize,
    channel: Channel,
    period: u32,
    counts: u32,
}

/// EPWM outputs, running.
pub struct TimerPwm {
    n: usize,
    out: [Option<Out>; MAX_OUTPUTS],
    modules: [Option<Pwm<'static>>; MODULES],
}

impl TimerPwm {
    /// Sets up `pins` (at most [`MAX_OUTPUTS`]; the rest are ignored) at
    /// 0 % duty. `setup(timer)` gives the prescaler and the ticks per
    /// period for [`timer_clock_hz`], or `None` when the frequency cannot
    /// be made; every output on one module must get the same answer.
    ///
    /// # Errors
    /// See [`PwmError`]; on an error no pad has been switched to a module.
    pub fn new(
        pins: &[PwmPin],
        setup: impl Fn(u8) -> Option<(u16, u32)>,
    ) -> Result<Self, PwmError> {
        let pins = pins.get(..pins.len().min(MAX_OUTPUTS)).unwrap_or(&[]);
        // Check everything before powering a module.
        let mut timing: [Option<(u16, u32)>; MODULES] = [None; MODULES];
        for p in pins {
            let t = timing
                .get_mut(usize::from(p.timer))
                .ok_or(PwmError::BadTimer)?;
            channel(p.channel).ok_or(PwmError::BadChannel)?;
            Pin::from_code(p.pin).ok_or(PwmError::BadPin)?;
            let s = setup(p.timer).ok_or(PwmError::PeriodMismatch)?;
            if s.1 == 0 || s.1 > 65_536 || t.is_some_and(|q| q != s) {
                return Err(PwmError::PeriodMismatch);
            }
            *t = Some(s);
        }
        let mut modules: [Option<Pwm<'static>>; MODULES] = [None, None, None];
        for (m, (slot, t)) in modules.iter_mut().zip(timing).enumerate() {
            let Some((psc, period)) = t else { continue };
            let ticks = u64::from(psc) + 1;
            let frame_hz = u64::from(EPWM_CLOCK_HZ) / (ticks * u64::from(period));
            let frame_hz = u32::try_from(frame_hz).map_err(|_| PwmError::BadTimer)?;
            // SAFETY: the board image gives each module to one output group
            // (the board lint refuses a module on two), and the firmware
            // does not use embassy-k3's peripheral singletons for EPWM:
            // this is the module's only owner.
            let pwm = unsafe {
                match m {
                    0 => Pwm::new(EPWM0::steal(), frame_hz),
                    1 => Pwm::new(EPWM1::steal(), frame_hz),
                    _ => Pwm::new(EPWM2::steal(), frame_hz),
                }
            }
            .map_err(|_| PwmError::BadTimer)?;
            *slot = Some(pwm);
        }
        let mut trips = [None; MODULES];
        for (t, m) in trips.iter_mut().zip(&modules) {
            *t = m.as_ref().map(Pwm::trip_handle);
        }
        // A second set of outputs keeps the first one's handles: the
        // firmware sets its outputs up once.
        let _ = TRIPS.init(trips);
        let mut d = Self {
            n: pins.len(),
            out: [None; MAX_OUTPUTS],
            modules,
        };
        for (o, p) in d.out.iter_mut().zip(pins) {
            let module = usize::from(p.timer);
            let (Some(ch), Some(Some((_, period))), Some(Some(pwm))) = (
                channel(p.channel),
                timing.get(module),
                d.modules.get(module),
            ) else {
                continue;
            };
            *o = Some(Out {
                module,
                channel: ch,
                period: *period,
                counts: pwm.period_counts(),
            });
            if let Some(pin) = Pin::from_code(p.pin) {
                pin.alternate(p.af, Dir::Output);
            }
        }
        Ok(d)
    }

    /// Number of outputs.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.n
    }

    /// No outputs.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.n == 0
    }

    /// Ticks per period of output `k` (a compare value of this is 100 %).
    #[must_use]
    pub fn period(&self, k: usize) -> u32 {
        self.out.get(k).copied().flatten().map_or(0, |o| o.period)
    }

    /// Writes one compare value per output (missing ones: 0), scaled to the
    /// module's counts. Takes effect at the next period (shadowed). A trip
    /// released by [`release_trips`] is cleared here first.
    ///
    /// Runs in every control step (ADR-0026): out of line and a plain index
    /// loop.
    #[inline(never)]
    pub fn set(&mut self, compare: &[u32]) {
        if RELEASE.swap(false, Ordering::Relaxed) {
            for pwm in self.modules.iter_mut().flatten() {
                pwm.clear_trip();
            }
        }
        let mut k = 0;
        while k < self.n {
            if let Some(Some(o)) = self.out.get(k).copied()
                && let Some(Some(pwm)) = self.modules.get_mut(o.module)
            {
                let c = compare.get(k).copied().unwrap_or(0).min(o.period);
                let counts = u64::from(c) * u64::from(o.counts) / u64::from(o.period);
                pwm.set_duty_counts(o.channel, u32::try_from(counts).unwrap_or(u32::MAX));
            }
            k += 1;
        }
    }
}

/// Forces every started module's outputs low. Lock-free (one register
/// write per module), so it runs from the watchdog's FIQ and the panic
/// path; the outputs stay low until [`release_trips`].
pub fn stop_all() {
    if let Some(trips) = TRIPS.try_get() {
        for t in trips.iter().flatten() {
            t.trip();
        }
    }
}

/// Releases a trip at the next [`TimerPwm::set`]. Only the arming path
/// calls it (ADR-0059 Decision 10).
pub fn release_trips() {
    RELEASE.store(true, Ordering::Relaxed);
}
