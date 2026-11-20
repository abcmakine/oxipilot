// SPDX-License-Identifier: GPL-3.0-or-later
//! Three-dimensional vector and quaternion **data** types.
//!
//! This module deliberately contains only operations that can be expressed with `core`:
//! addition, subtraction, scaling, dot and cross product, squared norm.
//!
//! Transcendental functions such as `sqrt`, `sin`, `atan2` need `libm` in a `no_std`
//! environment; therefore `norm()`, `normalize()` and all Lie group operations
//! live in the `core-math` crate as extension traits. This way `core-types`
//! stays zero-dependency and its unit tests run with no
//! math library.

use core::ops::{Add, AddAssign, Div, Mul, Neg, Sub, SubAssign};

/// Three-component vector. The unit is given in the name of the field it is used in
/// (`gyro_rps`, `accel_mps2`, `pos_ned_m`).
///
/// The coordinate frame is also carried in the field name: `_ned` (North-East-Down, world)
/// or `_body` (vehicle body: x forward, y right, z down). Frame conversion
/// is done only inside `core-math`.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[repr(C)]
#[cfg_attr(feature = "plain", derive(oxi_plain::Plain))]
pub struct Vec3 {
    /// First component.
    pub x: f32,
    /// Second component.
    pub y: f32,
    /// Third component.
    pub z: f32,
}

impl Vec3 {
    /// Zero vector.
    pub const ZERO: Self = Self {
        x: 0.0,
        y: 0.0,
        z: 0.0,
    };

    /// New vector.
    #[must_use]
    pub const fn new(x: f32, y: f32, z: f32) -> Self {
        Self { x, y, z }
    }

    /// All components the same value.
    #[must_use]
    pub const fn splat(v: f32) -> Self {
        Self { x: v, y: v, z: v }
    }

    /// Dot product.
    #[must_use]
    pub fn dot(self, o: Self) -> f32 {
        self.x * o.x + self.y * o.y + self.z * o.z
    }

    /// Cross product.
    #[must_use]
    pub fn cross(self, o: Self) -> Self {
        Self {
            x: self.y * o.z - self.z * o.y,
            y: self.z * o.x - self.x * o.z,
            z: self.x * o.y - self.y * o.x,
        }
    }

    /// Squared length. It is here because it does not need `sqrt`; `norm()`
    /// is in `core-math`.
    #[must_use]
    pub fn norm_squared(self) -> f32 {
        self.dot(self)
    }

    /// Component-wise absolute value.
    #[must_use]
    pub fn abs(self) -> Self {
        Self {
            x: self.x.abs(),
            y: self.y.abs(),
            z: self.z.abs(),
        }
    }

    /// Absolute value of the largest component (infinity norm). Used in saturation detection
    /// as a magnitude measure without `sqrt`.
    #[must_use]
    pub fn max_abs(self) -> f32 {
        let a = self.abs();
        let m = if a.x > a.y { a.x } else { a.y };
        if m > a.z { m } else { a.z }
    }

    /// Clips the components to the `[-limit, limit]` range.
    #[must_use]
    pub fn clamp_symmetric(self, limit: f32) -> Self {
        let c = |v: f32| {
            if v > limit {
                limit
            } else if v < -limit {
                -limit
            } else {
                v
            }
        };
        Self {
            x: c(self.x),
            y: c(self.y),
            z: c(self.z),
        }
    }

    /// Whether all components are finite (not NaN or infinite).
    ///
    /// Part of the contract between sensor drivers and the estimator:
    /// an invalid sample does **not** enter the estimator, it is reported as an event.
    ///
    /// `is_finite` is defined in `core`; it does not need `libm`.
    #[must_use]
    pub fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite() && self.z.is_finite()
    }

    /// Array representation (for matrix interfaces and log serialization).
    #[must_use]
    pub const fn to_array(self) -> [f32; 3] {
        [self.x, self.y, self.z]
    }

    /// Builds from an array.
    #[must_use]
    pub const fn from_array(a: [f32; 3]) -> Self {
        Self {
            x: a[0],
            y: a[1],
            z: a[2],
        }
    }
}

impl Add for Vec3 {
    type Output = Self;
    fn add(self, o: Self) -> Self {
        Self::new(self.x + o.x, self.y + o.y, self.z + o.z)
    }
}

impl Sub for Vec3 {
    type Output = Self;
    fn sub(self, o: Self) -> Self {
        Self::new(self.x - o.x, self.y - o.y, self.z - o.z)
    }
}

impl Neg for Vec3 {
    type Output = Self;
    fn neg(self) -> Self {
        Self::new(-self.x, -self.y, -self.z)
    }
}

impl Mul<f32> for Vec3 {
    type Output = Self;
    fn mul(self, s: f32) -> Self {
        Self::new(self.x * s, self.y * s, self.z * s)
    }
}

impl Mul<Vec3> for f32 {
    type Output = Vec3;
    fn mul(self, v: Vec3) -> Vec3 {
        v * self
    }
}

impl Div<f32> for Vec3 {
    type Output = Self;
    /// Division by zero is guarded so that the core produces neither a panic nor `NaN`:
    /// if `s == 0.0` the zero vector is returned and the caller
    /// sees this as saturation.
    fn div(self, s: f32) -> Self {
        if s == 0.0 {
            return Self::ZERO;
        }
        Self::new(self.x / s, self.y / s, self.z / s)
    }
}

impl AddAssign for Vec3 {
    fn add_assign(&mut self, o: Self) {
        *self = *self + o;
    }
}

impl SubAssign for Vec3 {
    fn sub_assign(&mut self, o: Self) {
        *self = *self - o;
    }
}

/// Attitude represented by a unit quaternion (body-to-world transform).
///
/// Order is `w, x, y, z`. It holds data only; the product, normalization, log/exp
/// maps and conversion to a rotation matrix are in `core-math`.
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[repr(C)]
#[cfg_attr(feature = "plain", derive(oxi_plain::Plain))]
pub struct Quat {
    /// Scalar component.
    pub w: f32,
    /// First vector component.
    pub x: f32,
    /// Second vector component.
    pub y: f32,
    /// Third vector component.
    pub z: f32,
}

impl Quat {
    /// Unit (no-rotation) quaternion.
    pub const IDENTITY: Self = Self {
        w: 1.0,
        x: 0.0,
        y: 0.0,
        z: 0.0,
    };

    /// Builds from components. It is **not assumed** to be normalized; normalization
    /// is `core-math`'s responsibility.
    #[must_use]
    pub const fn new(w: f32, x: f32, y: f32, z: f32) -> Self {
        Self { w, x, y, z }
    }

    /// Conjugate (inverse rotation for a unit quaternion).
    #[must_use]
    pub const fn conjugate(self) -> Self {
        Self {
            w: self.w,
            x: -self.x,
            y: -self.y,
            z: -self.z,
        }
    }

    /// Vector part.
    #[must_use]
    pub const fn vector(self) -> Vec3 {
        Vec3::new(self.x, self.y, self.z)
    }

    /// Squared norm (for a health check without `sqrt`).
    #[must_use]
    pub fn norm_squared(self) -> f32 {
        self.w * self.w + self.x * self.x + self.y * self.y + self.z * self.z
    }

    /// Whether all components are finite.
    #[must_use]
    pub fn is_finite(self) -> bool {
        self.w.is_finite() && self.x.is_finite() && self.y.is_finite() && self.z.is_finite()
    }

    /// Array representation `[w, x, y, z]`.
    #[must_use]
    pub const fn to_array(self) -> [f32; 4] {
        [self.w, self.x, self.y, self.z]
    }
}

impl Default for Quat {
    fn default() -> Self {
        Self::IDENTITY
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cross_product_right_hand_rule() {
        let x = Vec3::new(1.0, 0.0, 0.0);
        let y = Vec3::new(0.0, 1.0, 0.0);
        assert_eq!(x.cross(y), Vec3::new(0.0, 0.0, 1.0));
        assert_eq!(y.cross(x), Vec3::new(0.0, 0.0, -1.0));
    }

    #[test]
    fn division_by_zero_does_not_produce_nan() {
        let v = Vec3::new(1.0, 2.0, 3.0);
        assert_eq!(v / 0.0, Vec3::ZERO);
        assert!((v / 0.0).is_finite());
    }

    #[test]
    fn invalid_value_is_caught() {
        assert!(Vec3::new(1.0, 2.0, 3.0).is_finite());
        assert!(!Vec3::new(f32::NAN, 0.0, 0.0).is_finite());
        assert!(!Vec3::new(0.0, f32::INFINITY, 0.0).is_finite());
        assert!(!Vec3::new(0.0, 0.0, f32::NEG_INFINITY).is_finite());
    }

    #[test]
    fn infinity_norm_and_clipping() {
        assert_eq!(Vec3::new(-4.0, 2.0, 3.0).max_abs(), 4.0);
        assert_eq!(
            Vec3::new(-4.0, 2.0, 3.0).clamp_symmetric(2.5),
            Vec3::new(-2.5, 2.0, 2.5)
        );
    }

    #[test]
    fn quaternion_conjugate() {
        let q = Quat::new(0.5, 0.5, 0.5, 0.5);
        assert_eq!(q.conjugate(), Quat::new(0.5, -0.5, -0.5, -0.5));
        assert!((q.norm_squared() - 1.0).abs() < 1e-6);
        assert_eq!(Quat::default(), Quat::IDENTITY);
    }
}
