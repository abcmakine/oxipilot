// SPDX-License-Identifier: GPL-3.0-or-later
//! What the vehicle type tells the core: degrees of freedom, domain and
//! generalized force.
//!
//! The `Vehicle` trait itself is in `core-vehicle`; only the **data** types the
//! trait returns live here, because the control and allocation
//! layers use them without depending on `core-vehicle`.

use crate::vec::Vec3;

/// The environment the vehicle operates in.
///
/// The estimation core stays the same; the environment only determines which measurement models
/// are added and which constraints apply. This is exactly the reason InEKF was chosen
/// in this project: when the vehicle type changes the
/// estimator does not change, the measurement models do.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum Domain {
    /// Air: three-dimensional motion, gravity is the dominant force.
    #[default]
    Air,
    /// Ground: two-dimensional motion, ground-contact constraint.
    Ground,
    /// Surface water: two-dimensional motion, attitude
    /// measurement is partial because of wave motion.
    Surface,
    /// Underwater: three-dimensional motion, depth and DVL measurements.
    Underwater,
}

impl Domain {
    /// Whether vertical motion is a controlled quantity in this environment.
    #[must_use]
    pub fn controls_vertical(self) -> bool {
        matches!(self, Self::Air | Self::Underwater)
    }

    /// Whether the GNSS height measurement is meaningful in this environment.
    ///
    /// On surface vessels the height is almost constant and GNSS vertical noise
    /// is needless information; underwater there is no GNSS at all.
    #[must_use]
    pub fn uses_gnss_altitude(self) -> bool {
        matches!(self, Self::Air)
    }
}

/// Degrees-of-freedom definition.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct DofSpec {
    /// Number of controllable translational degrees of freedom (rover: 1, quad: 3).
    pub translational: u8,
    /// Number of controllable rotational degrees of freedom (rover: 1, quad: 3).
    pub rotational: u8,
    /// Whether the vehicle is holonomic: whether it can move independently in every direction.
    ///
    /// An Ackermann rover is not holonomic (it cannot move sideways); a differential
    /// rover is not either (it cannot move sideways instantly). This flag determines the
    /// class of trajectories the mission layer can produce.
    pub holonomic: bool,
    /// Environment.
    pub domain: Domain,
}

impl DofSpec {
    /// A standard multicopter.
    #[must_use]
    pub const fn multirotor() -> Self {
        Self {
            translational: 3,
            rotational: 3,
            holonomic: true,
            domain: Domain::Air,
        }
    }

    /// Fixed-wing: thrust on a single axis, turning requires a coordinated manoeuvre.
    #[must_use]
    pub const fn fixed_wing() -> Self {
        Self {
            translational: 1,
            rotational: 3,
            holonomic: false,
            domain: Domain::Air,
        }
    }

    /// Differential or Ackermann ground vehicle.
    #[must_use]
    pub const fn ground_rover() -> Self {
        Self {
            translational: 1,
            rotational: 1,
            holonomic: false,
            domain: Domain::Ground,
        }
    }

    /// Single-propeller/rudder surface vessel.
    #[must_use]
    pub const fn surface_vessel() -> Self {
        Self {
            translational: 1,
            rotational: 1,
            holonomic: false,
            domain: Domain::Surface,
        }
    }

    /// Whether this vehicle controls vertical motion.
    #[must_use]
    pub fn has_vertical_control(&self) -> bool {
        self.domain.controls_vertical() && self.translational >= 3
    }
}

impl Default for DofSpec {
    fn default() -> Self {
        Self::multirotor()
    }
}

/// Generalized force: what the control layer requests and the allocation layer
/// distributes to the actuators.
///
/// It is in the body frame. The control layer produces it and **does not know the
/// actuators**; which motor spins how much is known only to the vehicle plugin's
/// `allocate()` function. This separation lets the same controller work unchanged
/// for quadrotor, hexarotor and rover.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "plain", derive(oxi_plain::Plain))]
pub struct Wrench {
    /// Requested force, body frame, Newtons.
    pub force_n: Vec3,
    /// Requested moment, body frame, Newton-metres.
    pub torque_nm: Vec3,
}

impl Wrench {
    /// Zero force and moment.
    pub const ZERO: Self = Self {
        force_n: Vec3::ZERO,
        torque_nm: Vec3::ZERO,
    };

    /// Whether all components are finite.
    #[must_use]
    pub fn is_finite(&self) -> bool {
        self.force_n.is_finite() && self.torque_nm.is_finite()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn quad_controls_vertical_rover_does_not() {
        assert!(DofSpec::multirotor().has_vertical_control());
        assert!(!DofSpec::ground_rover().has_vertical_control());
        assert!(!DofSpec::surface_vessel().has_vertical_control());
    }

    #[test]
    fn fixed_wing_vertical_control_is_not_three_axis() {
        // Fixed-wing changes altitude but does not do it with an independent translational
        // degree of freedom; it does it through speed and attitude.
        let fw = DofSpec::fixed_wing();
        assert!(fw.domain.controls_vertical());
        assert!(!fw.has_vertical_control());
        assert!(!fw.holonomic);
    }

    #[test]
    fn sea_vehicle_does_not_use_gnss_height() {
        assert!(!Domain::Surface.uses_gnss_altitude());
        assert!(!Domain::Underwater.uses_gnss_altitude());
        assert!(Domain::Air.uses_gnss_altitude());
    }

    #[test]
    fn wrench_health() {
        assert!(Wrench::ZERO.is_finite());
        let bad = Wrench {
            force_n: Vec3::new(f32::NAN, 0.0, 0.0),
            torque_nm: Vec3::ZERO,
        };
        assert!(!bad.is_finite());
    }
}
