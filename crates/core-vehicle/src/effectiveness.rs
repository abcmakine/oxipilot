// SPDX-License-Identifier: BSD-3-Clause
//! The control axes and the actuator effectiveness matrix.

use crate::*;

/// One row of the effectiveness matrix (a control axis), body FRD.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u8)]
pub enum Axis {
    /// Torque about body x (roll), N·m.
    Roll = 0,
    /// Torque about body y (pitch), N·m.
    Pitch = 1,
    /// Torque about body z (yaw), N·m.
    Yaw = 2,
    /// Force along body x (forward), N.
    ForceX = 3,
    /// Force along body y (right), N.
    ForceY = 4,
    /// Force along body z (down), N. A multirotor's thrust is negative here.
    ForceZ = 5,
}

impl Axis {
    /// Every axis in row order.
    pub const ALL: [Self; CTRL_AXES] = [
        Self::Roll,
        Self::Pitch,
        Self::Yaw,
        Self::ForceX,
        Self::ForceY,
        Self::ForceZ,
    ];

    /// The axis as a bit of an axis mask.
    #[must_use]
    pub const fn bit(self) -> u8 {
        1 << self as u8
    }

    /// The row index.
    #[must_use]
    pub const fn row(self) -> usize {
        self as usize
    }
}

/// Effectiveness matrix B: column `j` is what one unit of actuator `j`
/// does to each axis. For a motor the unit is one newton of thrust, so B
/// is in metres (torque per newton) and in N/N (force per newton). The
/// allocation inverts it once at boot (`core_allocation::Mixer`).
///
/// It holds geometry only. The motors' real thrust (the learned thrust
/// gain) changes the actuator limits, not B, so B never has to be
/// inverted in flight.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Effectiveness {
    /// `b[axis][actuator]`; columns from `actuators` on are zero.
    pub b: [[f32; MAX_ALLOC_ACTUATORS]; CTRL_AXES],
    /// Actuators in use (columns filled).
    pub actuators: usize,
    /// Axes the vehicle must control ([`Axis::bit`] mask): a matrix that
    /// cannot produce one of them gives no mixer, and the vehicle does
    /// not arm.
    pub required: u8,
}

impl Effectiveness {
    /// The axis vector `B t` that actuator values `t` produce (missing
    /// entries count as zero).
    #[must_use]
    pub fn apply(&self, t: &[f32]) -> [f32; CTRL_AXES] {
        let mut out = [0.0; CTRL_AXES];
        for (row, o) in self.b.iter().zip(&mut out) {
            *o = row
                .iter()
                .zip(t)
                .take(self.actuators)
                .map(|(b, t)| b * t)
                .sum();
        }
        out
    }
}
