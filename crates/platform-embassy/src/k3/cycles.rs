// SPDX-License-Identifier: BSD-3-Clause
//! The counter the control step times its sections with on the K3: the
//! global time counter (GTC, 200 MHz, always on), its low 32 bits.

/// Counts per microsecond.
#[allow(clippy::cast_possible_truncation, reason = "200 fits a u32")]
pub const PER_US: u32 = (embassy_k3::chip::GTC_HZ / 1_000_000) as u32;

/// The counter now (wraps after 21 s; differences with `wrapping_sub`).
#[inline(always)]
#[must_use]
pub fn count() -> u32 {
    #[allow(clippy::cast_possible_truncation, reason = "the low word, as CYCCNT")]
    let low = embassy_k3::gtc::now() as u32;
    low
}

/// Nothing to start: the GTC runs from reset.
pub fn start() {}
