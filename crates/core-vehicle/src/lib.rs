// SPDX-License-Identifier: BSD-3-Clause
//! Vehicle plugins: the **only** place where vehicle-type-specific knowledge lives (plan
//! §5.6).
//!
//! Estimation and control are unaware of the vehicle; only this crate knows the vehicle
//! type: geometry, actuator effectiveness, motor curve and safe state.
//! Dispatch is by enum (in the spirit of ADR-0007): [`Vehicle`] is a variant of every
//! vehicle type compiled in; there is no vtable and no allocation.
//!
//! # Frame and signs
//!
//! The body is FRD (x forward, y right, z down). Positive roll is right wing down, positive
//! pitch is nose up, positive yaw is clockwise seen from above.
#![no_std]
#![forbid(unsafe_code)]
#![forbid(clippy::mem_forget)]
#![deny(missing_docs)]

use core_types::{ActuatorSet, DofSpec, Vec3};

pub mod airframe;
mod effectiveness;
mod frame;
mod multirotor;

pub use airframe::{Airframe, PlaneParams};
pub use effectiveness::{Axis, Effectiveness};
pub use frame::Frame;
pub use multirotor::MultirotorParams;

/// Motors a frame can have.
pub const MAX_FRAME_MOTORS: usize = 8;

/// Rows of the effectiveness matrix: torque about body x, y, z (N·m),
/// then force along body x, y, z (N). The order is [`Axis`].
pub const CTRL_AXES: usize = 6;

/// Columns of the effectiveness matrix: the actuators allocation can
/// drive. Today the motors of the largest frame. Servos and larger frames
/// raise it towards `core_types::limits::MAX_ACTUATORS` (12 motors and 8
/// servos); each column costs 24 bytes in the matrix and 24 in its
/// inverse, both held in the autopilot.
pub const MAX_ALLOC_ACTUATORS: usize = MAX_FRAME_MOTORS;

/// Vehicle types compiled in. The plane is a variant only with the
/// `plane` feature (DL71, ADR-0052): a build without it carries no plane
/// arm in any match. Outside this crate, read a class through
/// [`Vehicle::multirotor`] and [`Vehicle::plane`], which exist in every
/// build.
#[derive(Clone, Copy, PartialEq, Debug)]
#[non_exhaustive]
pub enum Vehicle {
    /// Multirotor of any [`Frame`].
    Multirotor(MultirotorParams),
    /// Plane (fixed wing) on an [`Airframe`] of the table.
    #[cfg(feature = "plane")]
    Plane(PlaneParams),
}

impl Vehicle {
    /// Degrees-of-freedom definition.
    #[must_use]
    pub const fn dof(&self) -> DofSpec {
        match self {
            Self::Multirotor(_) => DofSpec::multirotor(),
            #[cfg(feature = "plane")]
            Self::Plane(_) => DofSpec::fixed_wing(),
        }
    }

    /// Mass, kg.
    #[must_use]
    pub const fn mass_kg(&self) -> f32 {
        match self {
            Self::Multirotor(p) => p.mass_kg,
            #[cfg(feature = "plane")]
            Self::Plane(p) => p.mass_kg,
        }
    }

    /// Principal moments of inertia, kg·m².
    #[must_use]
    pub const fn inertia_kgm2(&self) -> Vec3 {
        match self {
            Self::Multirotor(p) => p.inertia_kgm2,
            #[cfg(feature = "plane")]
            Self::Plane(p) => p.inertia_kgm2,
        }
    }

    /// Drag coefficient / mass, 1/s: horizontal specific force
    /// `f_xy ≈ -k · v_air,body,xy`.
    #[must_use]
    pub fn drag_coeff_per_s(&self) -> f32 {
        match self {
            Self::Multirotor(p) if p.mass_kg > 0.0 => p.drag_ns_per_m / p.mass_kg,
            Self::Multirotor(_) => 0.0,
            #[cfg(feature = "plane")]
            Self::Plane(_) => 0.0,
        }
    }

    /// The multirotor frame (a plane has none: quad X, which nothing of
    /// the plane reads).
    #[must_use]
    pub const fn frame(&self) -> Frame {
        match self {
            Self::Multirotor(p) => p.frame,
            #[cfg(feature = "plane")]
            Self::Plane(_) => Frame::QuadX,
        }
    }

    /// Effectiveness matrix (allocation inverts it once at boot).
    #[must_use]
    pub fn effectiveness(&self) -> Effectiveness {
        match self {
            Self::Multirotor(p) => p.effectiveness(),
            #[cfg(feature = "plane")]
            Self::Plane(p) => p.airframe.effectiveness(),
        }
    }

    /// Number of motors.
    #[must_use]
    pub const fn motor_count(&self) -> usize {
        match self {
            Self::Multirotor(p) => p.motors(),
            #[cfg(feature = "plane")]
            Self::Plane(p) => p.airframe.motors(),
        }
    }

    /// The multirotor's parameters; `None` for another class.
    #[must_use]
    #[allow(
        clippy::unnecessary_wraps,
        reason = "Some always without the plane feature"
    )]
    pub const fn multirotor(&self) -> Option<MultirotorParams> {
        match self {
            Self::Multirotor(p) => Some(*p),
            #[cfg(feature = "plane")]
            Self::Plane(_) => None,
        }
    }

    /// The plane's parameters; `None` for another class and in a build
    /// without the `plane` feature.
    #[must_use]
    #[allow(
        clippy::unused_self,
        reason = "no plane variant without the plane feature"
    )]
    pub const fn plane(&self) -> Option<PlaneParams> {
        #[cfg(feature = "plane")]
        if let Self::Plane(p) = self {
            return Some(*p);
        }
        None
    }

    /// A plane vehicle; `None` in a build without the `plane` feature.
    #[must_use]
    #[allow(
        clippy::missing_const_for_fn,
        reason = "const in one of the two builds only"
    )]
    pub fn from_plane(p: PlaneParams) -> Option<Self> {
        #[cfg(feature = "plane")]
        {
            Some(Self::Plane(p))
        }
        #[cfg(not(feature = "plane"))]
        {
            let _ = p;
            None
        }
    }

    /// Safe (disarm/failsafe) output.
    ///
    /// It differs from [`ActuatorSet::disarmed`] in that the channel count is **filled**:
    /// "4 motors, all at the stop value". An output with a channel count of 0 could, on a
    /// platform layer that writes only the active channels, leave no channel updated,
    /// i.e. leave the motor at its last value.
    #[must_use]
    pub fn safe_state(&self) -> ActuatorSet {
        let mut a = ActuatorSet::disarmed();
        for i in 0..self.motor_count() {
            a.set_motor(i, 0.0);
        }
        // A plane's surfaces: centred, every one of them written (ADR-0052
        // section 3 item 6; the trims are the autopilot's).
        #[cfg(feature = "plane")]
        if let Self::Plane(p) = self {
            for k in 0..p.airframe.servos() {
                a.set_servo(k, 0.0);
            }
        }
        a
    }
}

#[cfg(test)]
mod tests;
