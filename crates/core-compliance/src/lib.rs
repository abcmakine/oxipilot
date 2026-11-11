// SPDX-License-Identifier: GPL-3.0-or-later
//! Compliance module: geofence and Remote ID (traffic management adapter
//! later). Depends on `core-types` only, so it can be analysed on its own
//! (plan §6.4).
//!
//! # Geofence (v1: cylinder around home)
//!
//! Zone 0 is the horizontal radius, zone 1 the height ceiling. Each step the
//! module classifies the vehicle as inside, approaching (within the buffer
//! `margin_m`) or outside, and offers the two limits the controller must
//! apply so that a breach is **prevented**, not only reported (SHT-İHA):
//!
//! - [`Compliance::limit_velocity_ne`]: the outward horizontal speed is
//!   capped so the vehicle comes to rest half a margin inside the boundary;
//! - [`Compliance::limit_climb`]: the same for the climb rate under the
//!   ceiling.
//!
//! Modes without a position/velocity loop (Stabilize) cannot be limited;
//! there a breach is reported by [`StepResult::breached`] and the autopilot
//! forces the configured [`FenceAction`].
//!
//! Cause and effect follow PX4 (`GF_ACTION`, pre-arm "outside geofence")
//! and ArduPilot (`FENCE_ACTION` with avoidance in position modes), taken
//! from their public documentation; no code was read.
//!
//! # Remote ID
//!
//! When required, the transmitter must report healthy before arming
//! (`Pending` -> `Broadcasting`). A report of failure, or silence for
//! [`REMOTE_ID_TIMEOUT`] after broadcasting, makes it `Failed` and raises
//! [`StepResult::remote_id_failed`] once. In flight that is an alarm only;
//! it blocks the next arming.
#![no_std]
#![forbid(clippy::mem_forget)]

use core_types::{
    ComplianceConfig, ComplianceVerdict, Duration, GeofenceConfig, GeofenceVerdict, RemoteIdReport,
    RemoteIdStatus, Timestamp, TrafficServiceStatus,
};

/// Silence after which a broadcasting transmitter counts as failed.
pub const REMOTE_ID_TIMEOUT: Duration = Duration::from_millis(3000);
/// Gain from remaining distance to allowed approach speed, 1/s.
pub const APPROACH_GAIN_PER_S: f32 = 1.0;

/// Where the vehicle is, relative to home.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct FenceInput {
    /// Home is known (both offsets below are meaningful).
    pub home_set: bool,
    /// Horizontal position estimate usable.
    pub horizontal_valid: bool,
    /// Vertical position estimate usable.
    pub vertical_valid: bool,
    /// Position minus home, `[north, east]`, m.
    pub offset_ne_m: [f32; 2],
    /// Height above home, m.
    pub height_m: f32,
}

/// One step's decision plus the transitions the autopilot acts on.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct StepResult {
    /// The decision for this step.
    pub verdict: ComplianceVerdict,
    /// The vehicle just left the fence through this zone.
    pub breached: Option<u8>,
    /// The vehicle is back inside after a breach.
    pub restored: bool,
    /// The Remote ID transmitter just failed.
    pub remote_id_failed: bool,
}

/// Compliance module state. Plain data; two instances never interact.
#[derive(Clone, Copy, Debug)]
pub struct Compliance {
    config: ComplianceConfig,
    fence: GeofenceVerdict,
    remote_id: RemoteIdStatus,
    remote_id_ok_at: Option<Timestamp>,
}

impl Compliance {
    /// Creates the module; Remote ID starts `Pending` when required.
    #[must_use]
    pub const fn new(config: ComplianceConfig) -> Self {
        Self {
            config,
            fence: GeofenceVerdict::Unknown,
            remote_id: if config.remote_id_required {
                RemoteIdStatus::Pending
            } else {
                RemoteIdStatus::NotRequired
            },
            remote_id_ok_at: None,
        }
    }

    /// Start-up configuration.
    #[must_use]
    pub const fn config(&self) -> &ComplianceConfig {
        &self.config
    }

    /// Latest geofence verdict.
    #[must_use]
    pub const fn geofence(&self) -> GeofenceVerdict {
        self.fence
    }

    /// Evaluates one step.
    pub fn evaluate(
        &mut self,
        t: Timestamp,
        fence: &FenceInput,
        report: Option<RemoteIdReport>,
    ) -> StepResult {
        let was_outside = self.fence.is_outside();
        self.fence = classify(&self.config.geofence, fence);
        let breached = match self.fence {
            GeofenceVerdict::Outside { zone } if !was_outside => Some(zone),
            _ => None,
        };
        let restored = was_outside && self.fence.allows_autonomous();
        let remote_id_failed = self.update_remote_id(t, report);

        let g = &self.config.geofence;
        StepResult {
            verdict: ComplianceVerdict {
                t,
                geofence: self.fence,
                remote_id: self.remote_id,
                traffic_service: if self.config.traffic_required {
                    TrafficServiceStatus::Disconnected
                } else {
                    TrafficServiceStatus::NotRequired
                },
                max_speed_mps: None,
                max_alt_m: g.enabled.then_some(g.max_alt_m),
            },
            breached,
            restored,
            remote_id_failed,
        }
    }

    fn update_remote_id(&mut self, t: Timestamp, report: Option<RemoteIdReport>) -> bool {
        if !self.config.remote_id_required {
            self.remote_id = RemoteIdStatus::NotRequired;
            return false;
        }
        let before = self.remote_id;
        match report {
            Some(RemoteIdReport { healthy: true }) => {
                self.remote_id = RemoteIdStatus::Broadcasting;
                self.remote_id_ok_at = Some(t);
            }
            Some(RemoteIdReport { healthy: false }) => self.remote_id = RemoteIdStatus::Failed,
            None => {
                let silent = self
                    .remote_id_ok_at
                    .is_none_or(|ok| t.duration_since(ok) >= REMOTE_ID_TIMEOUT);
                if before == RemoteIdStatus::Broadcasting && silent {
                    self.remote_id = RemoteIdStatus::Failed;
                }
            }
        }
        before != RemoteIdStatus::Failed && self.remote_id == RemoteIdStatus::Failed
    }

    /// Height the fence allows above home, if a ceiling is active: the
    /// boundary minus the buffer (where an autonomous climb should stop).
    #[must_use]
    pub fn ceiling_m(&self) -> Option<f32> {
        let g = &self.config.geofence;
        g.enabled.then_some(g.max_alt_m - g.margin_m)
    }

    /// Caps a climb rate (up positive) so the vehicle stops half a margin
    /// under the ceiling; above that it is driven back down.
    #[must_use]
    pub fn limit_climb(&self, fence: &FenceInput, climb_mps: f32) -> f32 {
        let g = &self.config.geofence;
        if !g.enabled || !fence.home_set || !fence.vertical_valid {
            return climb_mps;
        }
        let stop = g.max_alt_m - 0.5 * g.margin_m;
        let allowed = APPROACH_GAIN_PER_S * (stop - fence.height_m);
        if allowed.is_finite() {
            climb_mps.min(allowed)
        } else {
            climb_mps
        }
    }

    /// Caps the outward (away from home) component of a horizontal velocity
    /// setpoint so the vehicle stops half a margin inside the radius; beyond
    /// that it is driven back in. The tangential component is kept.
    #[must_use]
    pub fn limit_velocity_ne(&self, fence: &FenceInput, v_ne: [f32; 2]) -> [f32; 2] {
        let g = &self.config.geofence;
        if !g.enabled || !fence.home_set || !fence.horizontal_valid {
            return v_ne;
        }
        let [n, e] = fence.offset_ne_m;
        let d = libm::sqrtf(n * n + e * e);
        if !(d > 1e-3 && d.is_finite()) {
            return v_ne;
        }
        let u = [n / d, e / d];
        let radial = v_ne[0] * u[0] + v_ne[1] * u[1];
        let allowed = APPROACH_GAIN_PER_S * (g.max_radius_m - 0.5 * g.margin_m - d);
        if radial > allowed {
            let cut = radial - allowed;
            [v_ne[0] - cut * u[0], v_ne[1] - cut * u[1]]
        } else {
            v_ne
        }
    }
}

/// Classifies the vehicle against the cylinder; the most severe zone wins,
/// and `Unknown` beats `Inside` (a fence that cannot be checked is not
/// "inside").
#[must_use]
pub fn classify(g: &GeofenceConfig, f: &FenceInput) -> GeofenceVerdict {
    if !g.enabled {
        return GeofenceVerdict::Inside;
    }
    if !f.home_set {
        return GeofenceVerdict::Unknown;
    }
    let radius = f.horizontal_valid.then(|| {
        let [n, e] = f.offset_ne_m;
        g.max_radius_m - libm::sqrtf(n * n + e * e)
    });
    let ceiling = f.vertical_valid.then_some(g.max_alt_m - f.height_m);
    let zones = [
        (GeofenceConfig::ZONE_RADIUS, radius),
        (GeofenceConfig::ZONE_CEILING, ceiling),
    ];

    let mut unknown = false;
    let mut closest: Option<(u8, f32)> = None;
    for (zone, remaining) in zones {
        match remaining {
            // NaN position: cannot be checked.
            Some(r) if r.is_nan() => unknown = true,
            Some(r) if r < 0.0 => return GeofenceVerdict::Outside { zone },
            Some(r) => {
                if closest.is_none_or(|(_, c)| r < c) {
                    closest = Some((zone, r));
                }
            }
            None => unknown = true,
        }
    }
    match closest {
        _ if unknown => GeofenceVerdict::Unknown,
        Some((zone, r)) if r < g.margin_m => GeofenceVerdict::Approaching { margin_m: r, zone },
        _ => GeofenceVerdict::Inside,
    }
}

#[cfg(test)]
mod tests;
