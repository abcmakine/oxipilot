// SPDX-License-Identifier: BSD-3-Clause
//! Multirotor frames (ADR-0016): the motor geometry of each layout.

/// Multirotor frame geometry (ADR-0016). One firmware flies every frame;
/// `FRAME_TYPE` picks it at boot. The numbers are stable (parameter values,
/// log wire).
///
/// Positions are unit vectors in the body frame, `(forward, right)`, scaled
/// by the arm length; the yaw sign is the reaction torque of the motor's
/// spin (+1: the propeller turns counter-clockwise seen from above and
/// pushes the body clockwise). Quad X keeps the core's original order;
/// every other frame lists its motors in Betaflight's order, so a board
/// wired for Betaflight works with the default output assignment.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u8)]
pub enum Frame {
    /// Quad X: front right, rear left, front left, rear right.
    QuadX = 0,
    /// Quad +: rear, right, left, front.
    QuadPlus = 1,
    /// Hexa X: rear right, front right, rear left, front left, right, left.
    HexX = 2,
    /// Hexa +: rear right, front right, rear left, front left, front, rear.
    HexPlus = 3,
    /// Octo X (flat): mid-front left, front right, mid-rear right, rear left,
    /// front left, mid-front right, rear right, mid-rear left.
    OctoX = 4,
    /// Octo + (flat): front left, front right, rear right, rear left, front,
    /// right, rear, left.
    OctoPlus = 5,
}

const H: f32 = core::f32::consts::FRAC_1_SQRT_2;
const C30: f32 = 0.866_025_4;
const C22: f32 = 0.923_879_5;
const S22: f32 = 0.382_683_43;

const QUAD_X: [(f32, f32, f32); 4] = [(H, H, 1.0), (-H, -H, 1.0), (H, -H, -1.0), (-H, H, -1.0)];
const QUAD_PLUS: [(f32, f32, f32); 4] = [
    (-1.0, 0.0, -1.0),
    (0.0, 1.0, 1.0),
    (0.0, -1.0, 1.0),
    (1.0, 0.0, -1.0),
];
const HEX_X: [(f32, f32, f32); 6] = [
    (-C30, 0.5, 1.0),
    (C30, 0.5, 1.0),
    (-C30, -0.5, -1.0),
    (C30, -0.5, -1.0),
    (0.0, 1.0, -1.0),
    (0.0, -1.0, 1.0),
];
const HEX_PLUS: [(f32, f32, f32); 6] = [
    (-0.5, C30, 1.0),
    (0.5, C30, -1.0),
    (-0.5, -C30, 1.0),
    (0.5, -C30, -1.0),
    (1.0, 0.0, 1.0),
    (-1.0, 0.0, -1.0),
];
const OCTO_X: [(f32, f32, f32); 8] = [
    (S22, -C22, 1.0),
    (C22, S22, 1.0),
    (-S22, C22, 1.0),
    (-C22, -S22, 1.0),
    (C22, -S22, -1.0),
    (S22, C22, -1.0),
    (-C22, S22, -1.0),
    (-S22, -C22, -1.0),
];
const OCTO_PLUS: [(f32, f32, f32); 8] = [
    (H, -H, 1.0),
    (H, H, 1.0),
    (-H, H, 1.0),
    (-H, -H, 1.0),
    (1.0, 0.0, -1.0),
    (0.0, 1.0, -1.0),
    (-1.0, 0.0, -1.0),
    (0.0, -1.0, -1.0),
];

impl Frame {
    /// Every frame, in code order.
    pub const ALL: [Self; 6] = [
        Self::QuadX,
        Self::QuadPlus,
        Self::HexX,
        Self::HexPlus,
        Self::OctoX,
        Self::OctoPlus,
    ];

    /// From a `FRAME_TYPE` value.
    #[must_use]
    pub fn from_code(c: i32) -> Option<Self> {
        Self::ALL.into_iter().find(|f| *f as i32 == c)
    }

    /// `(forward, right, yaw sign)` of each motor, unit arm.
    #[must_use]
    pub const fn geometry(self) -> &'static [(f32, f32, f32)] {
        match self {
            Self::QuadX => &QUAD_X,
            Self::QuadPlus => &QUAD_PLUS,
            Self::HexX => &HEX_X,
            Self::HexPlus => &HEX_PLUS,
            Self::OctoX => &OCTO_X,
            Self::OctoPlus => &OCTO_PLUS,
        }
    }

    /// Number of motors.
    #[must_use]
    pub const fn motors(self) -> usize {
        self.geometry().len()
    }
}
