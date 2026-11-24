// SPDX-License-Identifier: BSD-3-Clause
//! One scalar fusion: EKF2's innovation gate, its variance checks and the
//! Joseph-form update in O(N^2) (ADR-0041 part 5, "Update").
//!
//! For a Jacobian row `h` (sparse), observation variance `r`:
//!
//! ```text
//! u = P h^T,  s = h u + r,  K = u / s  (entries of held states zeroed)
//! P+ = (I - K h) P (I - K h)^T + K r K^T = P - K u^T - u K^T + s K K^T
//! ```
//!
//! The expansion holds for any gain, so the zeroed entries keep `P+` a
//! valid covariance. It is computed on the upper triangle and mirrored.
//!
//! Conventions are EKF2's: the innovation is the predicted value less the
//! measurement, the correction is `dx = -K innovation`, and the test
//! ratio is `innovation^2 / (gate^2 s)`, rejected above one.

// Plain index loops over the matrix, as ADR-0026 asks of per-step code.
#![allow(clippy::needless_range_loop)]

use super::covariance::Cov;

/// Most non-zero entries of one Jacobian row (the 3-axis magnetometer's
/// row has 7, drag 8; ADR-0041 part 5, "Measurement models").
pub const MAX_NNZ: usize = 8;

/// A sparse Jacobian row.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SparseRow {
    /// Number of entries used.
    pub len: usize,
    /// Error-state index of each entry.
    pub idx: [usize; MAX_NNZ],
    /// Value of each entry.
    pub val: [f32; MAX_NNZ],
}

impl SparseRow {
    /// A row from `(index, value)` pairs; entries past [`MAX_NNZ`] are
    /// dropped.
    #[must_use]
    pub fn new(entries: &[(usize, f32)]) -> Self {
        let mut r = Self {
            len: 0,
            idx: [0; MAX_NNZ],
            val: [0.0; MAX_NNZ],
        };
        for (k, &(i, v)) in entries.iter().take(MAX_NNZ).enumerate() {
            r.idx[k] = i;
            r.val[k] = v;
            r.len = k + 1;
        }
        r
    }
}

/// Why an update was not applied because of the numbers (EKF2's
/// `filter_fault_flags` reasons; the reset of the affected rows is E2's).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// The innovation variance is below the observation variance, or not
    /// finite: the covariance is badly conditioned.
    InnovationVariance,
    /// The update would make the variance of this state negative.
    NegativeVariance(usize),
    /// A Jacobian index is outside the state.
    BadIndex,
}

/// Outcome of [`fuse_scalar`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Fusion<const N: usize> {
    /// Applied to `P`; the caller injects `dx` into the state.
    Applied {
        /// Error-state correction, `-K innovation`.
        dx: [f32; N],
        /// Innovation test ratio.
        test_ratio: f32,
        /// Innovation variance `s`.
        innov_var: f32,
    },
    /// Failed the innovation gate; `P` unchanged.
    Rejected {
        /// Innovation test ratio (above one).
        test_ratio: f32,
    },
    /// Failed a variance check; `P` unchanged.
    Fault(Fault),
}

/// Fuses one scalar into `p`. `gain_mask` bit `i` allows state `i` to be
/// corrected (EKF2's conditional update of held states).
#[must_use]
pub fn fuse_scalar<const N: usize>(
    p: &mut Cov<N>,
    h: &SparseRow,
    innovation: f32,
    obs_var: f32,
    gate_sd: f32,
    gain_mask: u32,
) -> Fusion<N> {
    let nnz = h.len.min(MAX_NNZ);
    if h.idx[..nnz].iter().any(|&i| i >= N) {
        return Fusion::Fault(Fault::BadIndex);
    }
    // u = P h^T
    let mut u = [0.0f32; N];
    for (ui, row) in u.iter_mut().zip(p.iter()) {
        let mut s = 0.0;
        for k in 0..nnz {
            s += row[h.idx[k]] * h.val[k];
        }
        *ui = s;
    }
    let mut s = obs_var;
    for k in 0..nnz {
        s += h.val[k] * u[h.idx[k]];
    }
    // EKF2: an innovation variance below the observation variance means a
    // badly conditioned covariance.
    if !(s.is_finite() && s >= obs_var && s > 0.0) {
        return Fusion::Fault(Fault::InnovationVariance);
    }
    let test_ratio = innovation * innovation / (gate_sd * gate_sd * s);
    if test_ratio.is_nan() || test_ratio > 1.0 {
        return Fusion::Rejected { test_ratio };
    }
    let inv_s = 1.0 / s;
    let mut k = [0.0f32; N];
    for (i, (ki, ui)) in k.iter_mut().zip(u.iter()).enumerate() {
        if gain_mask & (1 << i) != 0 {
            *ki = ui * inv_s;
        }
    }
    // sK, and the check that no variance turns negative:
    // P+_ii = P_ii - 2 K_i u_i + s K_i^2.
    let mut sk = [0.0f32; N];
    for i in 0..N {
        sk[i] = s * k[i];
        let d = p[i][i] - 2.0 * k[i] * u[i] + sk[i] * k[i];
        if d.is_nan() || d < 0.0 {
            return Fusion::Fault(Fault::NegativeVariance(i));
        }
    }
    for i in 0..N {
        let (ki, ui, ski) = (k[i], u[i], sk[i]);
        for j in i..N {
            let v = p[i][j] - ki * u[j] - ui * k[j] + ski * k[j];
            p[i][j] = v;
            p[j][i] = v;
        }
    }
    let mut dx = [0.0f32; N];
    for (d, ki) in dx.iter_mut().zip(k.iter()) {
        *d = -ki * innovation;
    }
    Fusion::Applied {
        dx,
        test_ratio,
        innov_var: s,
    }
}

/// Floating-point operations of an applied [`fuse_scalar`] with `nnz`
/// Jacobian entries, counted by hand from its loops: `u` (`2 n nnz`),
/// `s` (`2 nnz`), the gate (4), the gain (`n + 1`), the variance check
/// (`6 n`), the triangle (`6` per entry of `n (n + 1) / 2`), `dx` (`n`).
#[must_use]
pub const fn fuse_flops(n: usize, nnz: usize) -> usize {
    2 * n * nnz + 2 * nnz + 4 + (n + 1) + 6 * n + 3 * n * (n + 1) + n
}
