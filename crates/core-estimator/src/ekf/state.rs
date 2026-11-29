// SPDX-License-Identifier: BSD-3-Clause
//! State and error-state layout of the four supported state sets
//! (ADR-0041 part 2 and part 8, decision 3).
//!
//! The error state has `N` elements (24, 22, 18 or 16), ordered as the
//! state table of ADR-0041 part 2:
//!
//! | Error states | 24 | 22 (no wind) | 18 (no magnetic) | 16 (neither) |
//! |---|---|---|---|---|
//! | attitude (nav-frame rotation vector) | 0..3 | 0..3 | 0..3 | 0..3 |
//! | velocity NED | 3..6 | 3..6 | 3..6 | 3..6 |
//! | position NED | 6..9 | 6..9 | 6..9 | 6..9 |
//! | gyro bias, body | 9..12 | 9..12 | 9..12 | 9..12 |
//! | accelerometer bias, body | 12..15 | 12..15 | 12..15 | 12..15 |
//! | Earth field NED | 15..18 | 15..18 | - | - |
//! | body field bias | 18..21 | 18..21 | - | - |
//! | wind north, east | 21..23 | - | 15..17 | - |
//! | terrain height | 23 | 21 | 17 | 15 |
//!
//! The nominal state stores the attitude as a quaternion and every other
//! state at the index of its error state, so that an error-state index
//! addresses the nominal value directly (elements 0..3 of the additive
//! array are unused: 12 bytes, DL91).

use core_math::QuatExt;
use core_types::{Quat, Vec3};

/// Index of the first attitude error state.
pub const ATT: usize = 0;
/// Index of the first velocity state.
pub const VEL: usize = 3;
/// Index of the first position state.
pub const POS: usize = 6;
/// Index of the first gyro bias state.
pub const GYRO_BIAS: usize = 9;
/// Index of the first accelerometer bias state.
pub const ACCEL_BIAS: usize = 12;
/// Number of kinematic error states (attitude, velocity, position): the
/// only rows the transition changes (ADR-0041 part 5).
pub const KIN: usize = 9;

/// Where the optional states sit in a set of `n` error states.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layout {
    /// Number of error states.
    pub n: usize,
    /// First index of the Earth field (three states) followed by the body
    /// field bias (three states); `None` in the 18 and 16 sets.
    pub mag: Option<usize>,
    /// First index of the wind (north, east); `None` in the 22 and 16 sets.
    pub wind: Option<usize>,
    /// Index of the terrain height (present in every set).
    pub terrain: usize,
}

impl Layout {
    /// The layout of a supported set, `None` for any other count.
    #[must_use]
    pub const fn of(n: usize) -> Option<Self> {
        match n {
            24 => Some(Self {
                n,
                mag: Some(15),
                wind: Some(21),
                terrain: 23,
            }),
            22 => Some(Self {
                n,
                mag: Some(15),
                wind: None,
                terrain: 21,
            }),
            18 => Some(Self {
                n,
                mag: None,
                wind: Some(15),
                terrain: 17,
            }),
            16 => Some(Self {
                n,
                mag: None,
                wind: None,
                terrain: 15,
            }),
            _ => None,
        }
    }

    /// The layout of `N`; a build error for an unsupported `N` (evaluated
    /// at compile time, never at run time: private, its only caller is the
    /// associated const `Nominal::LAYOUT`).
    #[must_use]
    const fn of_const<const N: usize>() -> Self {
        match Self::of(N) {
            Some(l) => l,
            None => panic!("only the 24, 22, 18 and 16 state sets exist (ADR-0041 decision 3)"),
        }
    }
}

/// The nominal (full) state of a set of `N` error states.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Nominal<const N: usize> {
    /// Attitude, body to NED.
    pub q: Quat,
    /// Every other state at its error-state index; `x[0..3]` unused.
    pub x: [f32; N],
}

impl<const N: usize> Nominal<N> {
    /// The layout of this set.
    pub const LAYOUT: Layout = Layout::of_const::<N>();

    /// Level, at rest at the origin, every bias and field zero.
    #[must_use]
    pub const fn zero() -> Self {
        let _ = Self::LAYOUT;
        Self {
            q: Quat::IDENTITY,
            x: [0.0; N],
        }
    }

    /// Three consecutive states from `i` as a vector (zero out of range).
    #[must_use]
    pub fn v3(&self, i: usize) -> Vec3 {
        let g = |k: usize| self.x.get(i + k).copied().unwrap_or(0.0);
        Vec3::new(g(0), g(1), g(2))
    }

    /// Writes three consecutive states from `i` (ignored out of range).
    pub fn set_v3(&mut self, i: usize, v: Vec3) {
        for (k, c) in v.to_array().into_iter().enumerate() {
            if let Some(s) = self.x.get_mut(i + k) {
                *s = c;
            }
        }
    }

    /// Velocity, NED, m/s.
    #[must_use]
    pub fn vel_ned_mps(&self) -> Vec3 {
        self.v3(VEL)
    }

    /// Position, local NED, m.
    #[must_use]
    pub fn pos_ned_m(&self) -> Vec3 {
        self.v3(POS)
    }

    /// Gyro bias, body, rad/s.
    #[must_use]
    pub fn gyro_bias_rps(&self) -> Vec3 {
        self.v3(GYRO_BIAS)
    }

    /// Accelerometer bias, body, m/s^2.
    #[must_use]
    pub fn accel_bias_mps2(&self) -> Vec3 {
        self.v3(ACCEL_BIAS)
    }

    /// Applies an error-state correction: the attitude by left
    /// multiplication with `dq(dth)` (the error is a rotation in the
    /// navigation frame), every other state by addition (ADR-0041 part 5,
    /// "Error state").
    pub fn inject(&mut self, dx: &[f32; N]) {
        let dth = Vec3::new(dx[0], dx[1], dx[2]);
        self.q = Quat::from_rotvec(dth).compose(self.q).normalize();
        for (s, d) in self.x.iter_mut().zip(dx.iter()).skip(3) {
            *s += *d;
        }
    }

    /// The error state that takes `est` to `self`: `self = est (+) dx`.
    #[must_use]
    pub fn error_from(&self, est: &Self) -> [f32; N] {
        let mut dx = [0.0; N];
        let dth = self.q.compose(est.q.conjugate()).to_rotvec();
        dx[0] = dth.x;
        dx[1] = dth.y;
        dx[2] = dth.z;
        for ((d, a), b) in dx.iter_mut().zip(self.x.iter()).zip(est.x.iter()).skip(3) {
            *d = a - b;
        }
        dx
    }
}
