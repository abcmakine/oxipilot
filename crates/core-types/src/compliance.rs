// SPDX-License-Identifier: GPL-3.0-or-later
//! Types carrying the compliance module's configuration and decisions.
//!
//! These types live in `core-types` so that `core-compliance` depends on no
//! other core crate: SHGM software certification requires the compliance
//! module to be **analysable on its own**, and that requirement fixes the
//! dependency direction (plan §6.4).
//!
//! The control layer receives the compliance decision as an *input* and must
//! obey it; it does not know how the decision was made.

use crate::time::Timestamp;

/// Geofence evaluation.
///
/// SHT-İHA requires the geofence to **actually prevent** a breach, not only
/// warn, so the verdict has three levels: inside, in the buffer zone
/// (approaching) and outside. The buffer turns enforcement into a smooth
/// slow-down instead of hitting a hard wall.
// No `Eq`: `Approaching` carries an `f32` margin. Converting it to integer
// centimetres would gain `Eq`, but readability of the compliance decision in
// a certification review is worth more.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "plain", derive(oxi_plain::Plain))]
pub enum GeofenceVerdict {
    /// Could not be evaluated: no home or no position.
    ///
    /// **This is not a permission.** Without a known position autonomous
    /// modes are not entered; the failsafe policy applies.
    #[default]
    Unknown,
    /// Inside the allowed volume.
    Inside,
    /// Close to a boundary; speed towards it is limited.
    Approaching {
        /// Shortest distance to the boundary, m.
        margin_m: f32,
        /// Which zone is being approached.
        zone: u8,
    },
    /// Outside; only motion back towards the allowed volume is permitted.
    Outside {
        /// Which zone is breached.
        zone: u8,
    },
}

impl GeofenceVerdict {
    /// Is free motion towards the boundary allowed.
    #[must_use]
    pub fn allows_free_motion(self) -> bool {
        matches!(self, Self::Inside)
    }

    /// Is this enough to enter an autonomous mode.
    ///
    /// `Unknown` is not: a geofence that cannot be applied counts as absent
    /// for the regulation.
    #[must_use]
    pub fn allows_autonomous(self) -> bool {
        matches!(self, Self::Inside | Self::Approaching { .. })
    }

    /// Is the vehicle outside a zone.
    #[must_use]
    pub fn is_outside(self) -> bool {
        matches!(self, Self::Outside { .. })
    }
}

/// Remote ID broadcast state.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "plain", derive(oxi_plain::Plain))]
pub enum RemoteIdStatus {
    /// Not required in this configuration (e.g. a ground vehicle, SITL).
    NotRequired,
    /// Required, broadcast not confirmed yet.
    #[default]
    Pending,
    /// Broadcasting.
    Broadcasting,
    /// Required and failing: the transmitter reported an error or went
    /// silent.
    ///
    /// On a UAS subject to registration this blocks take-off.
    Failed,
}

impl RemoteIdStatus {
    /// Does it allow arming / take-off.
    #[must_use]
    pub fn allows_arm(self) -> bool {
        matches!(self, Self::NotRequired | Self::Broadcasting)
    }
}

/// Traffic management system (İHATTYS) link state.
///
/// The protocol is not published yet, so only the link state is modelled
/// here; protocol-specific fields live in the adapter inside
/// `core-compliance`. When the protocol is published only that adapter
/// changes.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "plain", derive(oxi_plain::Plain))]
pub enum TrafficServiceStatus {
    /// Not required for this operation.
    NotRequired,
    /// No link.
    #[default]
    Disconnected,
    /// Linked and reporting.
    Connected,
    /// Link lost; local policy applies.
    Degraded,
}

/// The compliance module's combined decision for one `step`.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "plain", derive(oxi_plain::Plain))]
pub struct ComplianceVerdict {
    /// When the decision was made.
    pub t: Timestamp,
    /// Geofence evaluation.
    pub geofence: GeofenceVerdict,
    /// Remote ID state.
    pub remote_id: RemoteIdStatus,
    /// Traffic management state.
    pub traffic_service: TrafficServiceStatus,
    /// Horizontal speed limit imposed by compliance, m/s; `None` = none.
    pub max_speed_mps: Option<f32>,
    /// Height limit above home imposed by compliance, m.
    pub max_alt_m: Option<f32>,
}

impl ComplianceVerdict {
    /// Is arming / take-off allowed by compliance.
    ///
    /// An `Unknown` geofence does not block arming: a vehicle without a GNSS
    /// fix yet may be armed on the ground in a manual mode. What `Unknown`
    /// blocks is **entering an autonomous mode** (see
    /// [`GeofenceVerdict::allows_autonomous`]). Arming outside the fence is
    /// always refused.
    #[must_use]
    pub fn allows_arm(&self) -> bool {
        self.remote_id.allows_arm() && !self.geofence.is_outside()
    }
}

/// What the autopilot does when the vehicle leaves the fence.
///
/// Mirrors PX4 `GF_ACTION` / ArduPilot `FENCE_ACTION` in cause and effect.
/// The action is forced: while the vehicle is outside, the operator cannot
/// switch back to a manual mode (SHT-İHA "actually prevents").
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum FenceAction {
    /// Breach event only (testing; not acceptable for regulated flight).
    Warn,
    /// Return to home; if that is impossible, land in place.
    #[default]
    Return,
    /// Land in place.
    Land,
}

/// Geofence configuration: a cylinder around home.
///
/// Zone 0 is the horizontal radius, zone 1 the height ceiling above home.
/// Polygons and exclusion zones come later
/// ([`MAX_GEOFENCE_ZONES`](crate::limits::MAX_GEOFENCE_ZONES)).
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct GeofenceConfig {
    /// Fence active.
    pub enabled: bool,
    /// Maximum horizontal distance from home, m.
    pub max_radius_m: f32,
    /// Maximum height above home, m.
    pub max_alt_m: f32,
    /// Width of the buffer zone inside the boundary, m.
    pub margin_m: f32,
    /// Action on breach.
    pub action: FenceAction,
}

impl GeofenceConfig {
    /// Zone index of the horizontal radius.
    pub const ZONE_RADIUS: u8 = 0;
    /// Zone index of the height ceiling.
    pub const ZONE_CEILING: u8 = 1;

    /// 300 m radius, 120 m ceiling, 5 m buffer, return on breach.
    #[must_use]
    pub const fn default_cylinder() -> Self {
        Self {
            enabled: true,
            max_radius_m: 300.0,
            max_alt_m: 120.0,
            margin_m: 5.0,
            action: FenceAction::Return,
        }
    }
}

impl Default for GeofenceConfig {
    fn default() -> Self {
        Self::default_cylinder()
    }
}

/// Start-up configuration of the compliance module (part of the autopilot
/// `Config`, written to the log header).
#[derive(Clone, Copy, PartialEq, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ComplianceConfig {
    /// Geofence.
    pub geofence: GeofenceConfig,
    /// A Remote ID broadcast must be confirmed before arming.
    pub remote_id_required: bool,
    /// A traffic management link is required.
    pub traffic_required: bool,
    /// Bench profile (props off, on the desk): Remote ID is not required,
    /// and the autopilot scales the motors into idle ..
    /// `core_autopilot::BENCH_MOTOR_MAX` (50 %) and disarms after
    /// `core_autopilot::BENCH_ARM_LIMIT`, so the profile cannot stand in for
    /// a regulated flight. Chosen at boot (parameter `BENCH_PROFILE`) and
    /// recorded in the log header.
    pub bench_profile: bool,
}

impl ComplianceConfig {
    /// Regulated flight: geofence on, Remote ID and traffic link required.
    #[must_use]
    pub const fn regulated() -> Self {
        Self {
            geofence: GeofenceConfig::default_cylinder(),
            remote_id_required: true,
            traffic_required: false,
            bench_profile: false,
        }
    }

    /// Bench profile: regulated geofence, no Remote ID, limited outputs.
    #[must_use]
    pub const fn bench() -> Self {
        Self {
            geofence: GeofenceConfig::default_cylinder(),
            remote_id_required: false,
            traffic_required: false,
            bench_profile: true,
        }
    }

    /// Flight where the operator declared that no Remote ID is needed
    /// (parameter `RID_REQUIRED` false, ADR-0039): the regulated profile
    /// without that one requirement. No motor cap, no time limit.
    #[must_use]
    pub const fn without_remote_id() -> Self {
        Self {
            remote_id_required: false,
            ..Self::regulated()
        }
    }

    /// Simulation: geofence on, no Remote ID transmitter required.
    #[must_use]
    pub const fn sitl() -> Self {
        Self {
            geofence: GeofenceConfig::default_cylinder(),
            remote_id_required: false,
            traffic_required: false,
            bench_profile: false,
        }
    }
}

/// Health report of the Remote ID transmitter, delivered by the platform
/// (MAVLink `OPEN_DRONE_ID_ARM_STATUS`, a Bluetooth/Wi-Fi module, ...).
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct RemoteIdReport {
    /// The transmitter is broadcasting and ready.
    pub healthy: bool,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unknown_position_is_not_a_permission() {
        let v = GeofenceVerdict::Unknown;
        assert!(!v.allows_free_motion());
        assert!(!v.allows_autonomous());
    }

    #[test]
    fn approaching_allows_autonomy_but_not_free_motion() {
        let v = GeofenceVerdict::Approaching {
            margin_m: 12.0,
            zone: 1,
        };
        assert!(v.allows_autonomous());
        assert!(!v.allows_free_motion());
    }

    #[test]
    fn outside_blocks_autonomy() {
        let v = GeofenceVerdict::Outside { zone: 2 };
        assert!(!v.allows_autonomous());
        assert!(v.is_outside());
    }

    #[test]
    fn failing_remote_id_blocks_arming() {
        assert!(!RemoteIdStatus::Failed.allows_arm());
        assert!(!RemoteIdStatus::Pending.allows_arm());
        assert!(RemoteIdStatus::Broadcasting.allows_arm());
        assert!(RemoteIdStatus::NotRequired.allows_arm());
    }

    #[test]
    fn defaults_are_on_the_safe_side() {
        let v = ComplianceVerdict::default();
        // The default must be "unknown / pending" so a missing configuration
        // never grants permission by accident.
        assert_eq!(v.geofence, GeofenceVerdict::Unknown);
        assert_eq!(v.remote_id, RemoteIdStatus::Pending);
        assert!(!v.allows_arm());
        let c = ComplianceConfig::default();
        assert!(c.geofence.enabled);
        assert_eq!(c.geofence.action, FenceAction::Return);
    }
}
