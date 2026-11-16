// SPDX-License-Identifier: GPL-3.0-or-later
//! SE₂(3): carries attitude, velocity and position in a single matrix Lie group.
//!
//! The group element is a 5×5 matrix:
//!
//! ```text
//!     ⎡ R  v  p ⎤
//! X = ⎢ 0  1  0 ⎥        R ∈ SO(3), v, p ∈ ℝ³
//!     ⎣ 0  0  1 ⎦
//! ```
//!
//! The matrix is never built explicitly; operations are written on blocks:
//!
//! ```text
//! X₁·X₂  = (R₁R₂,  R₁v₂ + v₁,  R₁p₂ + p₁)
//! X⁻¹    = (Rᵀ,    -Rᵀv,       -Rᵀp)
//! Exp(ξ) = (Exp(φ), J_l(φ)ν,   J_l(φ)ρ)          ξ = (φ, ν, ρ) ∈ ℝ⁹
//! Log(X) = (Log(R), J_l⁻¹(φ)v, J_l⁻¹(φ)p)
//!
//!          ⎡ R    0  0 ⎤
//! Ad_X   = ⎢ v^R  R  0 ⎥     X·Exp(ξ)·X⁻¹ = Exp(Ad_X·ξ)
//!          ⎣ p^R  0  R ⎦
//! ```
//!
//! The tangent vector order `(φ, ν, ρ)` = (rotation, velocity, position) is the same as the
//! order of the estimator's error state.

use crate::mat::{Mat, Mat3};
use crate::so3;
use core_types::Vec3;

/// SE₂(3) tangent space vector `(φ, ν, ρ)`.
pub type Tangent = [f32; 9];

/// SE₂(3) group element.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Se23 {
    /// Rotation (body to world).
    pub rot: Mat3,
    /// Velocity, world frame.
    pub vel: Vec3,
    /// Position, world frame.
    pub pos: Vec3,
}

impl Default for Se23 {
    fn default() -> Self {
        Self::IDENTITY
    }
}

/// Splits the tangent vector into three `Vec3`s.
#[must_use]
pub fn split(xi: &Tangent) -> (Vec3, Vec3, Vec3) {
    (
        Vec3::new(xi[0], xi[1], xi[2]),
        Vec3::new(xi[3], xi[4], xi[5]),
        Vec3::new(xi[6], xi[7], xi[8]),
    )
}

/// Builds the tangent vector from three `Vec3`s.
#[must_use]
pub fn join(phi: Vec3, nu: Vec3, rho: Vec3) -> Tangent {
    [phi.x, phi.y, phi.z, nu.x, nu.y, nu.z, rho.x, rho.y, rho.z]
}

impl Se23 {
    /// Identity element.
    pub const IDENTITY: Self = Self {
        rot: Mat3::IDENTITY,
        vel: Vec3::ZERO,
        pos: Vec3::ZERO,
    };

    /// Group product `self · o`.
    #[must_use]
    pub fn compose(&self, o: &Self) -> Self {
        Self {
            rot: self.rot * o.rot,
            vel: self.rot.mul_v3(o.vel) + self.vel,
            pos: self.rot.mul_v3(o.pos) + self.pos,
        }
    }

    /// Inverse element.
    #[must_use]
    pub fn inverse(&self) -> Self {
        let rt = self.rot.transpose();
        Self {
            rot: rt,
            vel: -rt.mul_v3(self.vel),
            pos: -rt.mul_v3(self.pos),
        }
    }

    /// Exponential map.
    #[must_use]
    pub fn exp(xi: &Tangent) -> Self {
        let (phi, nu, rho) = split(xi);
        let j = so3::left_jacobian(phi);
        Self {
            rot: so3::exp(phi),
            vel: j.mul_v3(nu),
            pos: j.mul_v3(rho),
        }
    }

    /// Logarithm map.
    #[must_use]
    pub fn log(&self) -> Tangent {
        let phi = so3::log(&self.rot);
        let ji = so3::left_jacobian_inv(phi);
        join(phi, ji.mul_v3(self.vel), ji.mul_v3(self.pos))
    }

    /// Adjoint representation, 9×9.
    #[must_use]
    pub fn adjoint(&self) -> Mat<9, 9> {
        let r = self.rot;
        let mut a = Mat::<9, 9>::ZERO;
        a.set_block(0, 0, &r);
        a.set_block(3, 0, &(Mat3::skew(self.vel) * r));
        a.set_block(3, 3, &r);
        a.set_block(6, 0, &(Mat3::skew(self.pos) * r));
        a.set_block(6, 6, &r);
        a
    }

    /// Whether all elements are finite.
    #[must_use]
    pub fn is_finite(&self) -> bool {
        self.rot.is_finite() && self.vel.is_finite() && self.pos.is_finite()
    }
}
