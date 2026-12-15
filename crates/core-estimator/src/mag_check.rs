// SPDX-License-Identifier: BSD-3-Clause
//! Whether a compass the innovation gate keeps refusing may take the
//! heading over (the yaw reset of [`crate::Estimator`]'s `fuse_mag`).
//!
//! A refused compass has two explanations: the estimate's heading drifted
//! (the compass is right), or the compass is wrong (an uncalibrated hard
//! iron offset, a disturbance). At rest one sample cannot tell them apart:
//! both give a steady innovation. Turning can: a good compass's innovation
//! stays the same whatever the heading and the attitude, because the
//! estimate and the compass turn together; an offset adds a body-fixed
//! vector to the field, so the measured heading and the field strength
//! change with the attitude and the innovation wanders.
//!
//! The window gathers the refused samples since the first refusal: the
//! spread of the innovation, of the field strength, and how far the
//! estimate's yaw has swept. Its verdict:
//!
//! - **Inconsistent**: the innovation or the strength spread beyond what
//!   noise gives, or the strength is outside any Earth field. The compass
//!   is neither fused nor allowed to reset until it proves itself again.
//! - **Consistent, tested**: steady over a sweep of at least
//!   [`TEST_SWEEP_RAD`]: the compass followed the turn, the estimate is the
//!   one off. This also clears an earlier distrust.
//! - **Consistent, untested**: steady but the vehicle hardly turned: it
//!   may reset only a compass with no evidence against it.
//!
//! The idea of judging the compass by its innovation history before
//! letting it reset the heading is PX4 EKF2's (`mag_heading_consistent`,
//! the field strength check `EKF2_MAG_CHK`); the sweep test is this
//! project's, since the filter has no magnetometer bias states to learn
//! an offset with.

use crate::magmodel::MagField;
use core_math::ext::wrap_pi;
use core_types::Timestamp;

/// The innovation may spread by this much over the window, rad (15 deg).
/// Noise of a few milligauss on a 0.2 G horizontal field spreads it by
/// under 0.15 rad over thousands of samples; a hard iron offset of a sixth
/// of the horizontal field spreads it by this much over a full turn.
pub const INNOVATION_SPREAD_MAX_RAD: f32 = 0.26;
/// The field strength may spread by this fraction of its mean.
pub const STRENGTH_SPREAD_MAX: f32 = 0.15;
/// No Earth field is weaker or stronger than this, Gauss (PX4's band
/// without a world model: 0.45 +/- 0.40 G).
pub const STRENGTH_MIN_GAUSS: f32 = 0.05;
/// See [`STRENGTH_MIN_GAUSS`].
pub const STRENGTH_MAX_GAUSS: f32 = 0.85;
/// A sweep of the yaw this wide, rad (45 deg), tests the compass.
pub const TEST_SWEEP_RAD: f32 = 0.79;
/// A verdict needs at least this many samples.
const MIN_SAMPLES: u32 = 10;
/// The window's mean strength may differ from the world model's by this
/// fraction of it ([`MagWindow::matches_model`]).
pub const MODEL_STRENGTH_TOL: f32 = 0.15;
/// The window's mean inclination may differ from the world model's by
/// this much, rad (10 deg).
pub const MODEL_INCLINATION_TOL_RAD: f32 = 0.175;

/// What the window says about the compass.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Verdict {
    /// Too few samples.
    Unknown,
    /// Spread beyond noise, or no Earth field.
    Inconsistent,
    /// Steady; `tested`: over a yaw sweep of [`TEST_SWEEP_RAD`].
    Consistent {
        /// The vehicle turned enough for the steadiness to mean something.
        tested: bool,
    },
}

/// Refused compass samples since the first refusal.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct MagWindow {
    since: Option<Timestamp>,
    n: u32,
    /// The first innovation; the others are kept as their difference from
    /// it, so a window across ±π does not split.
    r0: f32,
    d_sum: f32,
    d_min: f32,
    d_max: f32,
    s_sum: f32,
    s_min: f32,
    s_max: f32,
    /// The inclinations' sum, rad.
    i_sum: f32,
    yaw_prev: f32,
    /// The yaw's change since the first sample, unwrapped, and its range.
    swept: f32,
    swept_min: f32,
    swept_max: f32,
}

impl MagWindow {
    /// No sample.
    pub const EMPTY: Self = Self {
        since: None,
        n: 0,
        r0: 0.0,
        d_sum: 0.0,
        d_min: 0.0,
        d_max: 0.0,
        s_sum: 0.0,
        s_min: 0.0,
        s_max: 0.0,
        i_sum: 0.0,
        yaw_prev: 0.0,
        swept: 0.0,
        swept_min: 0.0,
        swept_max: 0.0,
    };

    /// Forgets every sample.
    pub fn clear(&mut self) {
        *self = Self::EMPTY;
    }

    /// One refused sample: its innovation `r`, rad, the field strength,
    /// Gauss, its inclination (below the horizontal), rad, and the
    /// estimate's yaw, rad.
    pub fn push(&mut self, t: Timestamp, r: f32, strength_gauss: f32, incl_rad: f32, yaw_rad: f32) {
        if self.since.is_none() || self.n == 0 {
            *self = Self {
                since: Some(t),
                n: 1,
                r0: r,
                s_sum: strength_gauss,
                s_min: strength_gauss,
                s_max: strength_gauss,
                i_sum: incl_rad,
                yaw_prev: yaw_rad,
                ..Self::EMPTY
            };
            return;
        }
        // `wrap_pi` maps a non-finite angle to a finite one: a non-finite
        // innovation poisons the sum here instead.
        let d = if r.is_finite() && self.r0.is_finite() {
            wrap_pi(r - self.r0)
        } else {
            f32::NAN
        };
        self.n = self.n.saturating_add(1);
        self.d_sum += d;
        self.d_min = self.d_min.min(d);
        self.d_max = self.d_max.max(d);
        self.s_sum += strength_gauss;
        self.s_min = self.s_min.min(strength_gauss);
        self.s_max = self.s_max.max(strength_gauss);
        self.i_sum += incl_rad;
        self.swept += wrap_pi(yaw_rad - self.yaw_prev);
        self.yaw_prev = yaw_rad;
        self.swept_min = self.swept_min.min(self.swept);
        self.swept_max = self.swept_max.max(self.swept);
    }

    /// How long since the first sample, µs; 0 when empty or `t` is
    /// earlier.
    #[must_use]
    pub fn age_us(&self, t: Timestamp) -> i64 {
        match self.since {
            Some(s) if t >= s => t.duration_since(s).as_micros(),
            _ => 0,
        }
    }

    /// The mean innovation, rad, wrapped.
    #[must_use]
    pub fn mean_innovation(&self) -> f32 {
        #[allow(clippy::cast_precision_loss, reason = "a sample count")]
        let n = self.n.max(1) as f32;
        wrap_pi(self.r0 + self.d_sum / n)
    }

    /// Whether the window's mean field strength and inclination agree with
    /// the world model's `f` ([`MODEL_STRENGTH_TOL`],
    /// [`MODEL_INCLINATION_TOL_RAD`]); false without a model value or
    /// samples. PX4's EKF2 checks its compass against the model the same
    /// way (`EKF2_MAG_CHECK`); the tolerances are this project's.
    #[must_use]
    pub fn matches_model(&self, f: &MagField) -> bool {
        if self.n == 0 || !f.is_known() {
            return false;
        }
        #[allow(clippy::cast_precision_loss, reason = "a sample count")]
        let n = self.n as f32;
        let (s, i) = (self.s_sum / n, self.i_sum / n);
        (s - f.strength_gauss).abs() <= MODEL_STRENGTH_TOL * f.strength_gauss
            && (i - f.inclination_rad).abs() <= MODEL_INCLINATION_TOL_RAD
    }

    /// When the first sample was pushed.
    #[must_use]
    pub const fn since(&self) -> Option<Timestamp> {
        self.since
    }

    /// The verdict on the samples so far.
    #[must_use]
    pub fn verdict(&self) -> Verdict {
        if self.n < MIN_SAMPLES {
            return Verdict::Unknown;
        }
        #[allow(clippy::cast_precision_loss, reason = "a sample count")]
        let mean_s = self.s_sum / self.n as f32;
        let strength_ok = mean_s.is_finite()
            && (STRENGTH_MIN_GAUSS..=STRENGTH_MAX_GAUSS).contains(&mean_s)
            && self.s_max - self.s_min <= STRENGTH_SPREAD_MAX * mean_s;
        let spread = self.d_max - self.d_min;
        // A non-finite sample poisons the sum (`min`/`max` skip NaN).
        let spread_ok = spread.is_finite() && spread <= INNOVATION_SPREAD_MAX_RAD;
        if !strength_ok || !self.d_sum.is_finite() || !spread_ok {
            return Verdict::Inconsistent;
        }
        Verdict::Consistent {
            tested: self.swept_max - self.swept_min >= TEST_SWEEP_RAD,
        }
    }
}

#[cfg(test)]
mod tests;
