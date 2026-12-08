// SPDX-License-Identifier: BSD-3-Clause
//! The cycle counter the control step times its sections with: the
//! Cortex-M DWT's `CYCCNT`, at the core clock ([`crate::SYSCLK_HZ`]).

/// Counts per microsecond.
pub const PER_US: u32 = crate::SYSCLK_HZ / 1_000_000;

/// The counter now (wraps; differences with `wrapping_sub`).
#[inline(always)]
#[must_use]
pub fn count() -> u32 {
    cortex_m::peripheral::DWT::cycle_count()
}

/// Starts the counter (trace on, `CYCCNT` enabled). Once at boot, before
/// anything reads it.
pub fn start() {
    // SAFETY: enabling the cycle counter; nothing else uses DCB/DWT yet.
    unsafe {
        let mut cp = cortex_m::Peripherals::steal();
        cp.DCB.enable_trace();
        cp.DWT.enable_cycle_counter();
    }
}
