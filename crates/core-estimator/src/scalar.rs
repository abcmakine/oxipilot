// SPDX-License-Identifier: BSD-3-Clause
//! The correction: the sequential scalar update every aiding measurement
//! goes through (`fusion.rs` builds the rows), and the error-state
//! correction applied to the state.

use crate::*;

impl Estimator {
    // ---------------------------------------------------------- correction

    /// Sequential scalar update. `r` is the innovation of this row (at prediction time),
    /// `dx` is the correction accumulated in this batch. Returns `true` if it passes the gate.
    ///
    /// While the yaw is held (not aligned, not observable) the row's yaw
    /// entry is dropped and the yaw gets no gain (PX4's EKF2 zeroes the
    /// heading gain while the heading is not observable): a height, a
    /// zero-velocity or a fixed-position measurement says nothing about
    /// the heading, and its tiny correlations with the yaw's large variance
    /// turned the yaw at random (2026-11-27: 0.15 rad in 100 s at rest).
    pub(crate) fn fuse_scalar(
        &mut self,
        h: &[f32; N],
        r: f32,
        var: f32,
        dx: &mut [f32; N],
    ) -> bool {
        self.fuse_scalar_gated(h, r, var, dx, true)
    }

    /// [`Self::fuse_scalar`] without the innovation gate: for what is
    /// known, not measured (the vehicle at rest does not move or turn).
    pub(crate) fn fuse_scalar_ungated(
        &mut self,
        h: &[f32; N],
        r: f32,
        var: f32,
        dx: &mut [f32; N],
    ) -> bool {
        self.fuse_scalar_gated(h, r, var, dx, false)
    }

    fn fuse_scalar_gated(
        &mut self,
        h: &[f32; N],
        r: f32,
        var: f32,
        dx: &mut [f32; N],
        gated: bool,
    ) -> bool {
        let mut h_held = *h;
        if self.yaw_held {
            h_held[IR + 2] = 0.0;
        }
        let h = &h_held;
        // Effect of the previous scalars in the batch: r_i - h·dx (linear model).
        let resid = r - dot(h, dx);
        let ph = self.cov.mul_vec(h);
        let s = dot(h, &ph) + var;
        if !s.is_finite() || s <= 0.0 || !resid.is_finite() {
            return false;
        }
        let gate = self.cfg.gate_sigma;
        if gated && resid * resid > gate * gate * s {
            return false;
        }
        let mut k = [0.0; N];
        for (ki, &p) in k.iter_mut().zip(ph.iter()) {
            *ki = p / s;
        }
        if self.yaw_held {
            k[IR + 2] = 0.0;
        }
        self.mask_bias_gain(&mut k);
        for (d, &ki) in dx.iter_mut().zip(k.iter()) {
            *d += ki * resid;
        }
        // Joseph: A = P - k·(hP); P = A - (A·hᵀ)·kᵀ + σ²·k·kᵀ.
        let p = &mut self.cov.m;
        for (row, &ki) in p.iter_mut().zip(k.iter()) {
            for (x, &phj) in row.iter_mut().zip(ph.iter()) {
                *x -= ki * phj;
            }
        }
        let ah = self.cov.mul_vec(h);
        for ((row, &ai), &ki) in self.cov.m.iter_mut().zip(ah.iter()).zip(k.iter()) {
            for (x, &kj) in row.iter_mut().zip(k.iter()) {
                *x += (var * ki - ai) * kj;
            }
        }
        true
    }

    pub(crate) fn apply(&mut self, dx: &[f32; N]) {
        self.nav.correct(dx);
        self.nav.bg = self.nav.bg.clamp_symmetric(rest::GYRO_BIAS_LIMIT_RPS);
        self.nav.ba = self.nav.ba.clamp_symmetric(rest::ACCEL_BIAS_LIMIT_MPS2);
        self.cov.symmetrize();
    }
}

pub(crate) fn dot(a: &[f32; N], b: &[f32; N]) -> f32 {
    a.iter().zip(b.iter()).map(|(x, y)| x * y).sum()
}
