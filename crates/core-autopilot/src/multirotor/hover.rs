// SPDX-License-Identifier: BSD-3-Clause
//! Hover thrust estimate (ADR-0030): PX4's zero-order hover thrust
//! estimator (`mc_hover_thrust_estimator`, behaviour and default numbers;
//! clean-room log 2026-11-19), in our own code.
//!
//! One state, the normalised collective that holds a hover `h`. The
//! measurement is the vertical acceleration the thrust makes: with a
//! collective `T` (its vertical share) the model predicts `a = g T / h − g`
//! (up positive), so the measurement Jacobian is `−g T / h²`. A Kalman
//! update with a 3-sigma innovation gate; when the gated innovations stay
//! on one side the state variance is bumped (a real change of the hover
//! thrust: a heavier battery); the acceleration noise is learned from the
//! residuals. The estimate stays within `default ± 0.2` (PX4
//! `HTE_THR_RANGE`). The caller runs it only in flight (PX4: armed and in
//! the air); time is an argument.

pub mod params;

/// Process noise, normalised thrust per second (PX4 `HTE_HT_NOISE`).
pub const PROCESS_NOISE: f32 = 0.0036;
/// Innovation gate, standard deviations (PX4 `HTE_ACC_GATE`).
pub const GATE: f32 = 3.0;
/// Initial standard deviation of the estimate (PX4 `HTE_HT_ERR_INIT`).
pub const INIT_STD: f32 = 0.1;
/// How far the estimate may move from the default (PX4 `HTE_THR_RANGE`).
pub const RANGE: f32 = 0.2;
/// Time constant of the residual and test-ratio low-passes, s.
const LPF_TC_S: f32 = 1.0;
/// Time constant of the acceleration noise learning, s.
const NOISE_TC_S: f32 = 2.0;
/// The estimate counts as converged below this variance.
pub const VALID_VAR: f32 = 0.001;

const G: f32 = 9.806_65;

/// The estimator.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HoverThrust {
    h: f32,
    var: f32,
    acc_var: f32,
    lo: f32,
    hi: f32,
    residual_lpf: f32,
    ratio_lpf: f32,
}

impl HoverThrust {
    /// Starts at `default` (`THR_HOVER`) with the default uncertainty; the
    /// estimate is kept within `default ± RANGE` and 0.1..0.9.
    #[must_use]
    pub fn new(default: f32) -> Self {
        let d = if default.is_finite() { default } else { 0.5 };
        let lo = (d - RANGE).clamp(0.1, 0.8);
        let hi = (d + RANGE).clamp(0.2, 0.9);
        Self {
            h: d.clamp(lo, hi),
            var: INIT_STD * INIT_STD,
            acc_var: 5.0,
            lo,
            hi,
            residual_lpf: 0.0,
            ratio_lpf: 0.0,
        }
    }

    /// The estimate.
    #[must_use]
    pub const fn get(&self) -> f32 {
        self.h
    }

    /// Its variance.
    #[must_use]
    pub const fn variance(&self) -> f32 {
        self.var
    }

    /// One step of `dt_s` with the vertical acceleration `acc_up_mps2`
    /// (world frame, up positive) and the vertical share of the collective
    /// the mixer delivered, `thrust_up`. Non-finite inputs or a step outside
    /// 0..1 s change nothing.
    pub fn update(&mut self, acc_up_mps2: f32, thrust_up: f32, dt_s: f32) {
        if !(acc_up_mps2.is_finite() && thrust_up.is_finite() && dt_s > 0.0 && dt_s < 1.0) {
            return;
        }
        let q = PROCESS_NOISE * PROCESS_NOISE;
        self.var += q * dt_s * dt_s;
        let h = self.h;
        let jac = -G * thrust_up / (h * h);
        let s = (jac * self.var * jac + self.acc_var).max(self.acc_var);
        let innov = acc_up_mps2 - (G * thrust_up / h - G);
        let k = self.var * jac / s;
        let ratio = innov * innov / (GATE * GATE * s);
        let mut residual = innov;
        if ratio < 1.0 {
            self.h = (h + k * innov).clamp(self.lo, self.hi);
            self.var = ((1.0 - k * jac) * self.var).clamp(1e-10, 1.0);
            residual = acc_up_mps2 - (G * thrust_up / self.h - G);
        } else if self.ratio_lpf.abs() > 0.2 {
            // The innovations keep falling on one side: the hover thrust has
            // really changed; let the estimate move.
            self.var += 1e3 * q * dt_s * dt_s;
        }
        let a = dt_s / (LPF_TC_S + dt_s);
        self.residual_lpf += a * (residual - self.residual_lpf);
        let signed = if innov < 0.0 { -ratio } else { ratio };
        self.ratio_lpf += a * (signed.clamp(-1.0, 1.0) - self.ratio_lpf);
        let b = dt_s / (NOISE_TC_S + dt_s);
        let r = residual - self.residual_lpf;
        let jac = -G * thrust_up / (self.h * self.h);
        self.acc_var =
            ((1.0 - b) * self.acc_var + b * (r * r + jac * self.var * jac)).clamp(1.0, 400.0);
    }
}

/// `THR_HOVER` as the hover thrust a flight starts from; a value outside
/// the in-flight bounds or not finite is the default. The parameter table
/// already refuses such values; this keeps the core safe whatever table it
/// is given.
pub(crate) fn stored_hover(p: &crate::Params) -> f32 {
    let h = p.hover.thr_hover;
    if h.is_finite() && (crate::HOVER_MIN..=crate::HOVER_MAX).contains(&h) {
        h
    } else {
        crate::params::THR_HOVER_DEFAULT
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_hover_at_another_thrust_is_learned_within_the_range() {
        // Default 0.5, the vehicle hovers at 0.62: holding 0.62 gives no
        // acceleration, so the estimate moves to it.
        let mut e = HoverThrust::new(0.5);
        for _ in 0..5000 {
            e.update(0.0, 0.62, 0.002);
        }
        assert!((e.get() - 0.62).abs() < 0.01, "{}", e.get());
        assert!(e.variance() < VALID_VAR);
        // Beyond the range it stops at default + 0.2.
        let mut e = HoverThrust::new(0.5);
        for _ in 0..20000 {
            e.update(0.0, 0.95, 0.002);
        }
        assert!((e.get() - 0.7).abs() < 1e-6, "{}", e.get());
    }

    #[test]
    fn a_climb_at_the_hover_thrust_estimate_moves_it_down() {
        // Accelerating up at the thrust believed to hover: the hover
        // thrust is lower.
        let mut e = HoverThrust::new(0.5);
        for _ in 0..1000 {
            e.update(1.0, 0.5, 0.002);
        }
        assert!(e.get() < 0.5);
    }

    #[test]
    fn nonsense_changes_nothing() {
        let mut e = HoverThrust::new(f32::NAN);
        let before = e;
        e.update(f32::NAN, 0.5, 0.002);
        e.update(0.0, f32::INFINITY, 0.002);
        e.update(0.0, 0.5, 0.0);
        assert_eq!(e, before);
        assert!((e.get() - 0.5).abs() < 1e-6);
    }
}
