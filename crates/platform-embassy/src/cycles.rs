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
