// SPDX-License-Identifier: BSD-3-Clause
//! The height's resets when the barometer or the GNSS height is refused
//! for long (the PX4 comparison's finding 005, DL-new-baro).
//!
//! The barometer, fused at its rate, leads the height. An offset drifting to 10 m took the estimate with
//! it, the GNSS height was refused from then on, and when the offset went
//! away the barometer was refused too: nothing gave the height and the
//! vehicle fell from 4 m. Two resets keep one source fused:
//!
//! - **Height reset to GNSS.** A 3D fix whose horizontal position fuses
//!   but whose height has been refused for `gnss_reset_after_us` (7 s,
//!   counted from the last fused height, as the horizontal reset) resets
//!   the height and the vertical velocity to the fix, and the barometer's
//!   offset is set so that it agrees with it.
//! - **Barometer re-anchored.** A barometer refused for
//!   `sensor_timeout_us` while the GNSS height fuses gets its offset set to
//!   its reading less the GNSS height (the filter's plus the GNSS heights'
//!   mean innovation, not one noisy fix): an offset that jumps (or ends)
//!   is taken, not left to refuse the barometer for good.
//!
//! The barometer is fused less its offset (`baro_bias_m`), which only
//! these resets change. EKF2 takes the GNSS height as its reference by
//! default (`EKF2_HGT_REF`) and tracks the barometer's bias against it
//! continuously; the EKF2 port has that ([`crate::ekf::hgt_bias`],
//! ADR-0041 E3b). Tried in this filter, a continuous bias measured against
//! the filter's height had the barometer as its own reference (it walked
//! 1.5 m in a minute at rest); measured against each fix it moved the
//! height into the GNSS frame, whose origin is one fix (1.6 m off the
//! truth in the tests). Both are left to the port.

use core_types::Timestamp;

/// The GNSS height innovations' averaging weight (about five fixes).
const INNOV_ALPHA: f32 = 0.2;

/// The barometer's offset and the height sources' times.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct HeightAid {
    /// The barometer's offset, m (its height less the filter's, up).
    pub(crate) offset_m: f32,
    /// The last GNSS height fused.
    pub(crate) t_gnss_hgt: Option<Timestamp>,
    /// The GNSS heights' innovations (fix less filter, up), m, averaged
    /// over about five fixes.
    pub(crate) gnss_innov_m: f32,
    /// The first of the GNSS heights refused since.
    pub(crate) gnss_hgt_reject_since: Option<Timestamp>,
    /// The first of the barometer samples refused since the last fused.
    pub(crate) baro_reject_since: Option<Timestamp>,
    /// The last barometer height, m above its reference.
    pub(crate) baro_h_m: Option<f32>,
}

impl HeightAid {
    /// Zero offset, nothing seen.
    pub const EMPTY: Self = Self {
        offset_m: 0.0,
        t_gnss_hgt: None,
        gnss_innov_m: 0.0,
        gnss_hgt_reject_since: None,
        baro_reject_since: None,
        baro_h_m: None,
    };

    /// The barometer's offset, m.
    #[must_use]
    pub const fn baro_bias_m(&self) -> f32 {
        self.offset_m
    }

    /// Sets the offset so that the last barometer height agrees with the
    /// filter's height `up_m`.
    pub(crate) fn anchor(&mut self, up_m: f32) {
        if let Some(h) = self.baro_h_m
            && (h - up_m).is_finite()
        {
            self.offset_m = h - up_m;
        }
        self.baro_reject_since = None;
    }

    /// A fused GNSS height whose innovation (filter less fix, down) was
    /// `r_down_m`.
    pub(crate) fn on_gnss_height(&mut self, r_down_m: f32) {
        if r_down_m.is_finite() {
            self.gnss_innov_m += INNOV_ALPHA * (r_down_m - self.gnss_innov_m);
        }
    }

    /// The kept times pulled back to `t` (`Estimator::reanchor`).
    pub(crate) fn reanchor(&mut self, t: Timestamp) {
        for s in [
            &mut self.t_gnss_hgt,
            &mut self.gnss_hgt_reject_since,
            &mut self.baro_reject_since,
        ] {
            if let Some(v) = s.as_mut() {
                *v = (*v).min(t);
            }
        }
    }
}
