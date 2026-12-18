// SPDX-License-Identifier: BSD-3-Clause
//! Time in seconds and the gaps of a time series.

use core_types::Timestamp;

/// Seconds since `t0` (negative before it).
#[allow(
    clippy::cast_precision_loss,
    reason = "µs fit an f64 mantissa for any flight"
)]
pub(crate) fn secs(t: Timestamp, t0: Timestamp) -> f64 {
    (t.as_micros() as f64 - t0.as_micros() as f64) * 1e-6
}

/// A gap in a time series.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Gap {
    /// Time of the sample before the gap.
    pub at: Timestamp,
    /// Length, µs.
    pub len_us: u64,
}

/// The median sample interval of `times` (µs) and the gaps longer than
/// three intervals, longest first.
#[must_use]
pub fn gaps(times: &[Timestamp]) -> (Option<u64>, Vec<Gap>) {
    let mut dts: Vec<u64> = times
        .windows(2)
        .map(|w| w[1].as_micros().saturating_sub(w[0].as_micros()))
        .collect();
    if dts.is_empty() {
        return (None, Vec::new());
    }
    dts.sort_unstable();
    let median = dts[dts.len() / 2].max(1);
    let mut out: Vec<Gap> = times
        .windows(2)
        .filter_map(|w| {
            let dt = w[1].as_micros().saturating_sub(w[0].as_micros());
            (dt > 3 * median).then_some(Gap {
                at: w[0],
                len_us: dt,
            })
        })
        .collect();
    out.sort_by(|a, b| b.len_us.cmp(&a.len_us));
    (Some(median), out)
}
