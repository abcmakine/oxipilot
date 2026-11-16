// SPDX-License-Identifier: GPL-3.0-or-later
//! Discrete-time filters.
//!
//! The INDI controller takes angular acceleration from the derivative of the filtered gyro and
//! the produced moment from the filtered actuator estimate. The two signals must pass through the **same**
//! filter; otherwise the phase difference between them turns into a permanent error in the
//! incremental control law. So the filter is a single type
//! and is fully determined by its configuration.

use core_types::Vec3;

/// Second-order Butterworth low-pass filter (bilinear transform,
/// pre-warped), Direct Form II transposed.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct LowPass2 {
    b0: f32,
    b1: f32,
    b2: f32,
    a1: f32,
    a2: f32,
    z1: f32,
    z2: f32,
}

impl LowPass2 {
    /// Filter with cutoff frequency `cutoff_hz` and sampling frequency `sample_hz`.
    ///
    /// An invalid configuration (zero/negative/`NaN` frequency or a cutoff
    /// equal to or above Nyquist) does not panic: the filter becomes transparent (output = input).
    #[must_use]
    pub fn new(cutoff_hz: f32, sample_hz: f32) -> Self {
        let valid = cutoff_hz > 0.0 && sample_hz > 0.0 && cutoff_hz < 0.5 * sample_hz;
        if !valid {
            return Self::passthrough();
        }
        let k = libm::tanf(core::f32::consts::PI * cutoff_hz / sample_hz);
        let q = core::f32::consts::FRAC_1_SQRT_2;
        let norm = 1.0 / (1.0 + k / q + k * k);
        let b0 = k * k * norm;
        Self {
            b0,
            b1: 2.0 * b0,
            b2: b0,
            a1: 2.0 * (k * k - 1.0) * norm,
            a2: (1.0 - k / q + k * k) * norm,
            z1: 0.0,
            z2: 0.0,
        }
    }

    /// Filter that passes the input through unchanged.
    #[must_use]
    pub const fn passthrough() -> Self {
        Self {
            b0: 1.0,
            b1: 0.0,
            b2: 0.0,
            a1: 0.0,
            a2: 0.0,
            z1: 0.0,
            z2: 0.0,
        }
    }

    /// Settles the filter to the steady state at the value `x` (to start
    /// without a step transient).
    pub fn reset(&mut self, x: f32) {
        // In steady state y = x; the DF2T states are solved accordingly.
        self.z1 = x - self.b0 * x;
        self.z2 = self.b2 * x - self.a2 * x;
    }

    /// Applies one sample. A `NaN` input does not corrupt the filter state: instead of keeping the last
    /// output the filter is reset and `0.0` is returned (safe side).
    pub fn apply(&mut self, x: f32) -> f32 {
        if !x.is_finite() {
            self.reset(0.0);
            return 0.0;
        }
        let y = self.b0 * x + self.z1;
        self.z1 = self.b1 * x - self.a1 * y + self.z2;
        self.z2 = self.b2 * x - self.a2 * y;
        y
    }
}

/// Three-axis [`LowPass2`].
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct LowPass2V3 {
    f: [LowPass2; 3],
}

impl LowPass2V3 {
    /// The same filter on three axes.
    #[must_use]
    pub fn new(cutoff_hz: f32, sample_hz: f32) -> Self {
        Self {
            f: [LowPass2::new(cutoff_hz, sample_hz); 3],
        }
    }

    /// Settles to the steady state at the value `v`.
    pub fn reset(&mut self, v: Vec3) {
        self.f[0].reset(v.x);
        self.f[1].reset(v.y);
        self.f[2].reset(v.z);
    }

    /// Applies one sample.
    pub fn apply(&mut self, v: Vec3) -> Vec3 {
        Vec3::new(
            self.f[0].apply(v.x),
            self.f[1].apply(v.y),
            self.f[2].apply(v.z),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dc_gain_is_one_and_reset_produces_no_transient() {
        let mut f = LowPass2::new(30.0, 1000.0);
        f.reset(2.5);
        for _ in 0..10 {
            // With f32 coefficients the DC gain deviates from 1 by ~1e-5.
            assert!((f.apply(2.5) - 2.5).abs() < 2e-4);
        }
        let mut g = LowPass2::new(30.0, 1000.0);
        let mut y = 0.0;
        for _ in 0..2000 {
            y = g.apply(1.0);
        }
        assert!((y - 1.0).abs() < 1e-4, "{y}");
    }

    #[test]
    fn gain_is_about_3db_at_the_cutoff_frequency() {
        let (fc, fs) = (30.0, 1000.0);
        let mut f = LowPass2::new(fc, fs);
        let mut peak: f32 = 0.0;
        for k in 0..4000 {
            let t = k as f32 / fs;
            let y = f.apply(libm::sinf(2.0 * core::f32::consts::PI * fc * t));
            if k > 2000 {
                peak = peak.max(y.abs());
            }
        }
        assert!(
            (peak - core::f32::consts::FRAC_1_SQRT_2).abs() < 0.02,
            "{peak}"
        );
    }

    #[test]
    fn invalid_configuration_is_transparent() {
        for (fc, fs) in [
            (0.0, 1000.0),
            (600.0, 1000.0),
            (f32::NAN, 1000.0),
            (30.0, 0.0),
        ] {
            let mut f = LowPass2::new(fc, fs);
            assert_eq!(f.apply(3.0), 3.0);
        }
    }

    #[test]
    fn nan_does_not_corrupt_the_filter() {
        let mut f = LowPass2::new(30.0, 1000.0);
        f.reset(1.0);
        assert_eq!(f.apply(f32::NAN), 0.0);
        assert!(f.apply(1.0).is_finite());
    }
}
