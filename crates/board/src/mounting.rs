// SPDX-License-Identifier: BSD-3-Clause
//! The two rotations between a sensor chip and the vehicle (ADR-0045).
//!
//! 1. **The chip on its board**: the board file's `rotation`
//!    ([`crate::Rotation`], [`crate::image::mount_rotation`]). It is a fact
//!    of the printed board: with it, the board lying flat the way its maker
//!    intends it mounted reads level, nose forward. It never holds a user's
//!    mounting.
//! 2. **The board in the vehicle**: the user's parameters, a coarse code
//!    (`BRD_ROT`, the same eight names) and three fine angles in degrees
//!    (`BRD_ROLL_OFF`, `BRD_PITCH_OFF`, `BRD_YAW_OFF`), all zero for a
//!    board mounted as its maker intends.
//!
//! Order, as PX4 composes its level adjustment with `SENS_BOARD_ROT`:
//!
//! ```text
//! v_vehicle = R(roll, pitch, yaw) * C(BRD_ROT) * FRD * chip(rotation) * v_chip
//! ```
//!
//! - `chip(rotation)` is the board file's code in the chip's z-up frame;
//!   `FRD` turns forward-left-up into forward-right-down (`(x, -y, -z)`).
//! - `C(code)` is the same named turn, of the board in the vehicle, in
//!   the forward-right-down frame: `cw90` is a board whose arrow points to
//!   the vehicle's right, `cw180_flip` a board upside down with its arrow
//!   still forward (rolled 180 degrees), `cw0_flip` upside down with its
//!   arrow backward (pitched 180 degrees).
//! - `R` is the attitude of the (coarsely corrected) board in the vehicle,
//!   the aerospace sequence yaw, pitch, roll (`Rz(yaw) * Ry(pitch) *
//!   Rx(roll)`): what the estimator shows as roll and pitch when the
//!   vehicle stands level is the roll and pitch offset.
//!
//! Everything is folded into one matrix once ([`Mounting::new`]); a sample
//! costs one matrix product ([`Mounting::apply`]). No value panics: a
//! number that is not finite counts as zero, an angle is held within 180
//! degrees, an unknown code is `cw0`.

use crate::image::mount_rotation;

/// A row-major 3x3 matrix.
pub type Mat3 = [[f32; 3]; 3];

/// The identity.
pub const IDENTITY: Mat3 = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

/// Largest fine angle, degrees.
pub const FINE_MAX_DEG: f32 = 180.0;

/// A chip vector in the board's body frame (forward, right, down): the
/// board file's rotation code in the chip's z-up frame, then
/// forward-left-up to forward-right-down. Without the last step a level
/// board read +1 g on z and the estimator held the vehicle upside down
/// (measured on the GEPRC F405, 2026-11-16).
#[must_use]
pub fn chip_to_board(code: u8, v: [f32; 3]) -> [f32; 3] {
    let [x, y, z] = mount_rotation(code, v);
    [x, -y, -z]
}

/// A vector of the board's body frame in the vehicle's, for the board
/// turned in the vehicle as the code names (both forward-right-down). An
/// unknown code leaves the vector unchanged.
#[must_use]
pub fn coarse(code: u8, v: [f32; 3]) -> [f32; 3] {
    let [x, y, z] = mount_rotation(code, [v[0], -v[1], -v[2]]);
    [x, -y, -z]
}

/// How the user mounted the board in the vehicle.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BoardMounting {
    /// Coarse code, 0..=7 in [`crate::image::rotation_code`] order
    /// (`BRD_ROT`); anything else is `cw0`.
    pub rot: i32,
    /// Roll of the board in the vehicle, degrees (`BRD_ROLL_OFF`).
    pub roll_deg: f32,
    /// Pitch of the board in the vehicle, degrees (`BRD_PITCH_OFF`).
    pub pitch_deg: f32,
    /// Yaw of the board in the vehicle, degrees (`BRD_YAW_OFF`).
    pub yaw_deg: f32,
}

impl BoardMounting {
    /// The board as its maker intends it mounted.
    pub const FLAT: Self = Self {
        rot: 0,
        roll_deg: 0.0,
        pitch_deg: 0.0,
        yaw_deg: 0.0,
    };

    /// The coarse code in use: `rot` when it is one of the eight, else 0.
    #[must_use]
    pub fn code(&self) -> u8 {
        match u8::try_from(self.rot) {
            Ok(c) if c <= 7 => c,
            _ => 0,
        }
    }

    /// The fine rotation, `Rz(yaw) * Ry(pitch) * Rx(roll)`.
    #[must_use]
    pub fn fine(&self) -> Mat3 {
        let (sr, cr) = sin_cos_deg(self.roll_deg);
        let (sp, cp) = sin_cos_deg(self.pitch_deg);
        let (sy, cy) = sin_cos_deg(self.yaw_deg);
        [
            [cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy],
            [cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy],
            [-sp, sr * cp, cr * cp],
        ]
    }

    /// Board frame to vehicle frame: the fine rotation after the coarse.
    #[must_use]
    pub fn matrix(&self) -> Mat3 {
        let code = self.code();
        from_columns(|e| mul_vec(&self.fine(), coarse(code, e)))
    }
}

/// Sine and cosine of an angle in degrees; not finite counts as zero and
/// the angle is held within [`FINE_MAX_DEG`]. Zero gives exactly `(0, 1)`,
/// so a board without offsets keeps its exact axis signs.
fn sin_cos_deg(deg: f32) -> (f32, f32) {
    let d = if deg.is_finite() {
        deg.clamp(-FINE_MAX_DEG, FINE_MAX_DEG)
    } else {
        0.0
    };
    let r = d.to_radians();
    (libm::sinf(r), libm::cosf(r))
}

/// The matrix whose columns are `f` of the three unit vectors.
fn from_columns(f: impl Fn([f32; 3]) -> [f32; 3]) -> Mat3 {
    let c = [f([1.0, 0.0, 0.0]), f([0.0, 1.0, 0.0]), f([0.0, 0.0, 1.0])];
    [
        [c[0][0], c[1][0], c[2][0]],
        [c[0][1], c[1][1], c[2][1]],
        [c[0][2], c[1][2], c[2][2]],
    ]
}

/// `m * v`.
#[must_use]
pub fn mul_vec(m: &Mat3, v: [f32; 3]) -> [f32; 3] {
    [
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    ]
}

/// A sensor's whole rotation, chip frame to vehicle body frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mounting {
    m: Mat3,
}

impl Mounting {
    /// The chip's rotation on the board (the board file's code), then the
    /// board's mounting in the vehicle.
    #[must_use]
    pub fn new(chip_code: u8, board: &BoardMounting) -> Self {
        let b = board.matrix();
        Self {
            m: from_columns(|e| mul_vec(&b, chip_to_board(chip_code, e))),
        }
    }

    /// The board's mounting alone, for a vector already in the board's
    /// body frame.
    #[must_use]
    pub fn board_only(board: &BoardMounting) -> Self {
        Self { m: board.matrix() }
    }

    /// The matrix, row-major.
    #[must_use]
    pub const fn matrix(&self) -> &Mat3 {
        &self.m
    }

    /// A chip vector in the vehicle body frame.
    #[inline]
    #[must_use]
    pub fn apply(&self, v: [f32; 3]) -> [f32; 3] {
        mul_vec(&self.m, v)
    }
}

#[cfg(test)]
mod tests;
