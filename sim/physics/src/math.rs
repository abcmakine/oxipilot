// SPDX-License-Identifier: BSD-3-Clause
//! The simulation's small vector and quaternion math.
//!
//! It is deliberately independent of its counterparts in the core (`core-types`/`core-math`);
//! see the independence note in the crate documentation.

use core::ops::{Add, AddAssign, Div, Mul, Neg, Sub};

/// Three-dimensional vector.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct V3 {
    /// x
    pub x: f32,
    /// y
    pub y: f32,
    /// z
    pub z: f32,
}

impl V3 {
    /// Zero.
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

    /// Dot product.
    #[must_use]
    pub fn dot(self, o: Self) -> f32 {
        self.x * o.x + self.y * o.y + self.z * o.z
    }

    /// Cross product.
    #[must_use]
    pub fn cross(self, o: Self) -> Self {
        Self::new(
            self.y * o.z - self.z * o.y,
            self.z * o.x - self.x * o.z,
            self.x * o.y - self.y * o.x,
        )
    }

    /// Uzunluk.
    #[must_use]
    pub fn norm(self) -> f32 {
        libm::sqrtf(self.dot(self))
    }

    /// Component-wise product (multiplication by a diagonal matrix).
    #[must_use]
    pub fn hadamard(self, o: Self) -> Self {
        Self::new(self.x * o.x, self.y * o.y, self.z * o.z)
    }
}

impl Add for V3 {
    type Output = Self;
    fn add(self, o: Self) -> Self {
        Self::new(self.x + o.x, self.y + o.y, self.z + o.z)
    }
}

impl AddAssign for V3 {
    fn add_assign(&mut self, o: Self) {
        *self = *self + o;
    }
}

impl Sub for V3 {
    type Output = Self;
    fn sub(self, o: Self) -> Self {
        Self::new(self.x - o.x, self.y - o.y, self.z - o.z)
    }
}

impl Neg for V3 {
    type Output = Self;
    fn neg(self) -> Self {
        Self::new(-self.x, -self.y, -self.z)
    }
}

impl Mul<f32> for V3 {
    type Output = Self;
    fn mul(self, s: f32) -> Self {
        Self::new(self.x * s, self.y * s, self.z * s)
    }
}

impl Div<f32> for V3 {
    type Output = Self;
    fn div(self, s: f32) -> Self {
        Self::new(self.x / s, self.y / s, self.z / s)
    }
}

/// Birim kuaterniyon (Hamilton, `w, x, y, z`).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Quat {
    /// Skaler.
    pub w: f32,
    /// x
    pub x: f32,
    /// y
    pub y: f32,
    /// z
    pub z: f32,
}

impl Default for Quat {
    fn default() -> Self {
        Self::IDENTITY
    }
}

impl Quat {
    /// No rotation.
    pub const IDENTITY: Self = Self {
        w: 1.0,
        x: 0.0,
        y: 0.0,
        z: 0.0,
    };

    /// From Euler angles (ZYX order: yaw first, then pitch, then roll),
    /// radians. For giving an initial condition.
    #[must_use]
    pub fn from_euler(roll: f32, pitch: f32, yaw: f32) -> Self {
        let (sr, cr) = libm::sincosf(roll * 0.5);
        let (sp, cp) = libm::sincosf(pitch * 0.5);
        let (sy, cy) = libm::sincosf(yaw * 0.5);
        Self {
            w: cr * cp * cy + sr * sp * sy,
            x: sr * cp * cy - cr * sp * sy,
            y: cr * sp * cy + sr * cp * sy,
            z: cr * cp * sy - sr * sp * cy,
        }
    }

    /// Conjugate.
    #[must_use]
    pub const fn conj(self) -> Self {
        Self {
            w: self.w,
            x: -self.x,
            y: -self.y,
            z: -self.z,
        }
    }

    /// Normalises. A zero quaternion becomes the identity.
    #[must_use]
    pub fn normalized(self) -> Self {
        let n = libm::sqrtf(self.w * self.w + self.x * self.x + self.y * self.y + self.z * self.z);
        if n <= f32::EPSILON {
            return Self::IDENTITY;
        }
        Self {
            w: self.w / n,
            x: self.x / n,
            y: self.y / n,
            z: self.z / n,
        }
    }

    /// Rotates a vector in the body frame into the world frame.
    #[must_use]
    pub fn rotate(self, v: V3) -> V3 {
        // v' = v + 2w(q×v) + 2 q×(q×v)
        let q = V3::new(self.x, self.y, self.z);
        let t = q.cross(v) * 2.0;
        v + t * self.w + q.cross(t)
    }

    /// Rotates a vector in the world frame into the body frame.
    #[must_use]
    pub fn rotate_inv(self, v: V3) -> V3 {
        self.conj().rotate(v)
    }

    /// Advances by `dt` with the body angular rate: `q ← q ⊗ exp(ω·dt/2)`.
    ///
    /// The exponential map is computed in closed form; the small-angle approximation
    /// (`q + ½ q ⊗ ω dt`) quickly degrades the norm at high rotation rates.
    #[must_use]
    pub fn integrate(self, omega_body: V3, dt: f32) -> Self {
        let angle = omega_body.norm() * dt;
        if angle < 1e-9 {
            return self;
        }
        let axis = omega_body / omega_body.norm();
        let (s, c) = libm::sincosf(angle * 0.5);
        let dq = Self {
            w: c,
            x: axis.x * s,
            y: axis.y * s,
            z: axis.z * s,
        };
        (self * dq).normalized()
    }
}

impl Mul for Quat {
    type Output = Self;
    /// Hamilton product.
    fn mul(self, o: Self) -> Self {
        Self {
            w: self.w * o.w - self.x * o.x - self.y * o.y - self.z * o.z,
            x: self.w * o.x + self.x * o.w + self.y * o.z - self.z * o.y,
            y: self.w * o.y - self.x * o.z + self.y * o.w + self.z * o.x,
            z: self.w * o.z + self.x * o.y - self.y * o.x + self.z * o.w,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn near(a: V3, b: V3, tol: f32) -> bool {
        (a - b).norm() < tol
    }

    #[test]
    fn yaw_90_degrees_turns_north_to_east() {
        let q = Quat::from_euler(0.0, 0.0, core::f32::consts::FRAC_PI_2);
        // Body x (forward) must point east in the world.
        assert!(near(
            q.rotate(V3::new(1.0, 0.0, 0.0)),
            V3::new(0.0, 1.0, 0.0),
            1e-6
        ));
        assert!(near(
            q.rotate_inv(V3::new(0.0, 1.0, 0.0)),
            V3::new(1.0, 0.0, 0.0),
            1e-6
        ));
    }

    #[test]
    fn integration_at_a_constant_rate_reaches_the_right_angle() {
        // A 1 rad/s yaw, 1000 steps x 1 ms = 1 rad.
        let mut q = Quat::IDENTITY;
        for _ in 0..1000 {
            q = q.integrate(V3::new(0.0, 0.0, 1.0), 1e-3);
        }
        let target = Quat::from_euler(0.0, 0.0, 1.0);
        assert!(
            (q.w - target.w).abs() < 1e-4 && (q.z - target.z).abs() < 1e-4,
            "{q:?}"
        );
    }

    #[test]
    fn the_norm_is_preserved_in_a_long_rotation() {
        let mut q = Quat::from_euler(0.3, -0.2, 1.0);
        for _ in 0..200_000 {
            q = q.integrate(V3::new(7.0, -3.0, 11.0), 1e-3);
        }
        let n = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
        assert!((n - 1.0).abs() < 1e-5, "norm={n}");
    }
}
