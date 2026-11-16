// SPDX-License-Identifier: GPL-3.0-or-later
//! Fixed-size matrix that lives on the stack.
//!
//! A small const-generic type is used instead of an external linear algebra
//! library (`nalgebra`): the estimator needs only product, transpose, block
//! read/write, symmetrization and Cholesky. Not adding a dependency both
//! keeps the licence/size surface small and keeps visible what
//! is compiled into the F405.
//!
//! Row-major `[[f32; C]; R]`. Public indexing goes through [`Mat::get`]
//! and returns `None` out of bounds; block operations reject an out-of-bounds block
//! (`None`/`false`) and do not panic.

use core::ops::{Add, Mul, Neg, Sub};
use core_types::Vec3;

/// Matrix with `R` rows and `C` columns.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Mat<const R: usize, const C: usize> {
    /// Row-major elements.
    pub m: [[f32; C]; R],
}

/// 3×3 matrix (rotation matrices, skew-symmetric matrices).
pub type Mat3 = Mat<3, 3>;

impl<const R: usize, const C: usize> Default for Mat<R, C> {
    fn default() -> Self {
        Self::ZERO
    }
}

impl<const R: usize, const C: usize> Mat<R, C> {
    /// Zero matrix.
    pub const ZERO: Self = Self { m: [[0.0; C]; R] };

    /// Builds from rows.
    #[must_use]
    pub const fn from_rows(m: [[f32; C]; R]) -> Self {
        Self { m }
    }

    /// Element `(i, j)`; `None` out of bounds.
    #[must_use]
    pub fn get(&self, i: usize, j: usize) -> Option<f32> {
        self.m.get(i)?.get(j).copied()
    }

    /// Writes element `(i, j)`; out of bounds it returns `false` and writes
    /// nothing.
    pub fn set(&mut self, i: usize, j: usize, v: f32) -> bool {
        match self.m.get_mut(i).and_then(|r| r.get_mut(j)) {
            Some(x) => {
                *x = v;
                true
            }
            None => false,
        }
    }

    /// Transpose.
    #[must_use]
    pub fn transpose(&self) -> Mat<C, R> {
        let mut t = Mat::<C, R>::ZERO;
        for (i, row) in self.m.iter().enumerate() {
            for (j, &v) in row.iter().enumerate() {
                t.m[j][i] = v;
            }
        }
        t
    }

    /// Matrix product `self · o`.
    #[must_use]
    pub fn mul_mat<const K: usize>(&self, o: &Mat<C, K>) -> Mat<R, K> {
        let mut out = Mat::<R, K>::ZERO;
        for (orow, srow) in out.m.iter_mut().zip(self.m.iter()) {
            for (&a, brow) in srow.iter().zip(o.m.iter()) {
                if a == 0.0 {
                    // The estimator's Jacobians are sparse; zero rows
                    // are skipped. The result does not change (except NaN propagation, which is
                    // also caught separately in the health check).
                    continue;
                }
                for (x, &b) in orow.iter_mut().zip(brow.iter()) {
                    *x += a * b;
                }
            }
        }
        out
    }

    /// `self · oᵀ` (without building the transpose separately).
    #[must_use]
    pub fn mul_transpose<const K: usize>(&self, o: &Mat<K, C>) -> Mat<R, K> {
        let mut out = Mat::<R, K>::ZERO;
        for (orow, srow) in out.m.iter_mut().zip(self.m.iter()) {
            for (x, brow) in orow.iter_mut().zip(o.m.iter()) {
                *x = dot(srow, brow);
            }
        }
        out
    }

    /// Matrix-vector product.
    #[must_use]
    pub fn mul_vec(&self, v: &[f32; C]) -> [f32; R] {
        let mut out = [0.0; R];
        for (o, row) in out.iter_mut().zip(self.m.iter()) {
            *o = dot(row, v);
        }
        out
    }

    /// Scaling by a scalar.
    #[must_use]
    pub fn scale(&self, s: f32) -> Self {
        let mut out = *self;
        for x in out.m.iter_mut().flatten() {
            *x *= s;
        }
        out
    }

    /// Whether all elements are finite.
    #[must_use]
    pub fn is_finite(&self) -> bool {
        self.m.iter().flatten().all(|x| x.is_finite())
    }

    /// Largest absolute element.
    #[must_use]
    pub fn max_abs(&self) -> f32 {
        self.m.iter().flatten().fold(0.0, |a, &b| a.max(b.abs()))
    }

    /// `BR×BC` block starting at `(r0, c0)`; `None` if out of bounds.
    #[must_use]
    pub fn block<const BR: usize, const BC: usize>(
        &self,
        r0: usize,
        c0: usize,
    ) -> Option<Mat<BR, BC>> {
        let rows = self.m.get(r0..r0.checked_add(BR)?)?;
        let mut b = Mat::<BR, BC>::ZERO;
        for (brow, row) in b.m.iter_mut().zip(rows) {
            brow.copy_from_slice(row.get(c0..c0.checked_add(BC)?)?);
        }
        Some(b)
    }

    /// Writes a block at `(r0, c0)`; returns `false` if out of bounds and writes
    /// nothing.
    pub fn set_block<const BR: usize, const BC: usize>(
        &mut self,
        r0: usize,
        c0: usize,
        b: &Mat<BR, BC>,
    ) -> bool {
        if r0.checked_add(BR).is_none_or(|e| e > R) || c0.checked_add(BC).is_none_or(|e| e > C) {
            return false;
        }
        for (row, brow) in self.m.iter_mut().skip(r0).zip(b.m.iter()) {
            for (x, &v) in row.iter_mut().skip(c0).zip(brow.iter()) {
                *x = v;
            }
        }
        true
    }
}

impl<const N: usize> Mat<N, N> {
    /// Identity matrix.
    pub const IDENTITY: Self = {
        let mut m = [[0.0; N]; N];
        let mut i = 0;
        while i < N {
            m[i][i] = 1.0;
            i += 1;
        }
        Self { m }
    };

    /// Diagonal matrix.
    #[must_use]
    pub fn from_diagonal(d: &[f32; N]) -> Self {
        let mut out = Self::ZERO;
        for (i, (row, &v)) in out.m.iter_mut().zip(d.iter()).enumerate() {
            row[i] = v;
        }
        out
    }

    /// Diagonal.
    #[must_use]
    pub fn diagonal(&self) -> [f32; N] {
        let mut d = [0.0; N];
        for (i, (x, row)) in d.iter_mut().zip(self.m.iter()).enumerate() {
            *x = row[i];
        }
        d
    }

    /// Trace.
    #[must_use]
    pub fn trace(&self) -> f32 {
        self.diagonal().iter().sum()
    }

    /// Symmetrizes with `(A + Aᵀ)/2`. Prevents rounding asymmetry from
    /// accumulating after covariance updates.
    pub fn symmetrize(&mut self) {
        for i in 0..N {
            for j in (i + 1)..N {
                let a = 0.5 * (self.m[i][j] + self.m[j][i]);
                self.m[i][j] = a;
                self.m[j][i] = a;
            }
        }
    }

    /// Largest symmetry error `max |Aᵢⱼ - Aⱼᵢ|`.
    #[must_use]
    pub fn asymmetry(&self) -> f32 {
        let mut e: f32 = 0.0;
        for i in 0..N {
            for j in (i + 1)..N {
                e = e.max((self.m[i][j] - self.m[j][i]).abs());
            }
        }
        e
    }

    /// `h · A · hᵀ` (quadratic form with a row vector). The predicted
    /// variance of a measurement row.
    #[must_use]
    pub fn quadratic_form(&self, h: &[f32; N]) -> f32 {
        dot(h, &self.mul_vec(h))
    }

    /// Cholesky decomposition `A = L·Lᵀ`. If the matrix is not symmetric positive definite
    /// (or not finite) it returns `None`; this is the covariance health test.
    #[must_use]
    pub fn cholesky(&self) -> Option<Self> {
        let mut l = Self::ZERO;
        for i in 0..N {
            for j in 0..=i {
                let mut s = self.m[i][j];
                for k in 0..j {
                    s -= l.m[i][k] * l.m[j][k];
                }
                if i == j {
                    if !s.is_finite() || s <= 0.0 {
                        return None;
                    }
                    l.m[i][j] = libm::sqrtf(s);
                } else {
                    l.m[i][j] = s / l.m[j][j];
                }
            }
        }
        Some(l)
    }
}

impl Mat3 {
    /// Skew-symmetric matrix: `skew(a) · b = a × b`.
    #[must_use]
    pub const fn skew(v: Vec3) -> Self {
        Self::from_rows([[0.0, -v.z, v.y], [v.z, 0.0, -v.x], [-v.y, v.x, 0.0]])
    }

    /// Builds from columns.
    #[must_use]
    pub const fn from_cols(a: Vec3, b: Vec3, c: Vec3) -> Self {
        Self::from_rows([[a.x, b.x, c.x], [a.y, b.y, c.y], [a.z, b.z, c.z]])
    }

    /// Product with `Vec3`.
    #[must_use]
    pub fn mul_v3(&self, v: Vec3) -> Vec3 {
        Vec3::from_array(self.mul_vec(&v.to_array()))
    }

    /// Product with the transpose and `Vec3` (`Aᵀ·v`).
    #[must_use]
    pub fn tmul_v3(&self, v: Vec3) -> Vec3 {
        self.transpose().mul_v3(v)
    }

    /// Determinant.
    #[must_use]
    pub fn det(&self) -> f32 {
        let m = &self.m;
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    }
}

fn dot<const N: usize>(a: &[f32; N], b: &[f32; N]) -> f32 {
    a.iter().zip(b.iter()).map(|(x, y)| x * y).sum()
}

impl<const R: usize, const C: usize> Add for Mat<R, C> {
    type Output = Self;
    fn add(mut self, o: Self) -> Self {
        for (x, &y) in self.m.iter_mut().flatten().zip(o.m.iter().flatten()) {
            *x += y;
        }
        self
    }
}

impl<const R: usize, const C: usize> Sub for Mat<R, C> {
    type Output = Self;
    fn sub(mut self, o: Self) -> Self {
        for (x, &y) in self.m.iter_mut().flatten().zip(o.m.iter().flatten()) {
            *x -= y;
        }
        self
    }
}

impl<const R: usize, const C: usize> Neg for Mat<R, C> {
    type Output = Self;
    fn neg(self) -> Self {
        self.scale(-1.0)
    }
}

impl<const R: usize, const C: usize, const K: usize> Mul<Mat<C, K>> for Mat<R, C> {
    type Output = Mat<R, K>;
    fn mul(self, o: Mat<C, K>) -> Mat<R, K> {
        self.mul_mat(&o)
    }
}
