// SPDX-License-Identifier: BSD-3-Clause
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
//!   capped so the vehicle comes to rest half a margin inside the boundary,
//!   at the speed from which it can still stop in the distance left with
//!   the given acceleration and jerk (PX4's collision prevention law,
//!   [`max_speed_from_distance`]);
//! - [`Compliance::limit_climb`]: the same for the climb rate under the
//!   ceiling.
//!
//! Modes without a position/velocity loop (Stabilize) cannot be limited;
//! there a breach is reported by [`StepResult::breached`] and the autopilot
//! forces the configured [`FenceAction`].
//!
//! The two zones need different inputs (ADR-0035 amendment): the radius
//! needs home and a horizontal position; the ceiling only the height above
//! the arming point from the vertical estimate, so it works on a vehicle
//! armed without a position. A zone that was breached stays breached while
//! it cannot be evaluated (PX4 and ArduPilot keep their last result): a
//! position dropout outside neither ends the action nor starts it again.
//!
//! Cause and effect follow PX4 (`GF_ACTION`, pre-arm "outside geofence")
//! and ArduPilot (`FENCE_ACTION` with avoidance in position modes), taken
//! from their public documentation; no code was read.
//!
//! # Fence plan (ADR-0057 NP6)
//!
//! Beside the cylinder, the zones of the fence plan ([`zones`]): polygons
//! and circles, inclusion and exclusion. The autopilot measures them each
//! step ([`zones::FencePlan::distance`]) and hands the result in
//! [`FenceInput::plan`]; here it is a third zone slot, judged like the
//! radius: a breach, its hold while it cannot be measured, its restore
//! and its backup fence. Its zone number is [`zones::ZONE_PLAN_FIRST`]
//! plus the index of the shape's first item. The measure is the smaller
//! of where the vehicle is and where it would stop (PX4's `GF_PREDICT`),
//! so a breach is declared before the boundary is crossed; the backup
//! fence counts from where the vehicle is.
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

pub mod zones;

pub use zones::{FencePlan, FencePoint, PlanDistance, PlanError, ZONE_PLAN_FIRST};

use core_types::{
    ComplianceConfig, ComplianceVerdict, Duration, GeofenceConfig, GeofenceVerdict, RemoteIdReport,
    RemoteIdStatus, Timestamp, TrafficServiceStatus,
};

/// Silence after which a broadcasting transmitter counts as failed.
pub const REMOTE_ID_TIMEOUT: Duration = Duration::from_millis(3000);
/// Gain from remaining distance to allowed approach speed, 1/s: the
/// ceiling's approach, and the push back in beyond the radius's stop line.
pub const APPROACH_GAIN_PER_S: f32 = 1.0;

/// The highest speed from which a vehicle stops within `distance_m` and
/// arrives at `final_mps`, braking at `accel_mps2` reached after a ramp at
/// `jerk_mps3` (PX4's trajectory rule, as its collision prevention and
/// its waypoint approach use it: the braking acceleration is assumed to
/// start `2 accel / jerk` late). Never below `final_mps`; without a usable
/// acceleration or jerk (not positive, not a number) `final_mps`, and a
/// distance that is not positive gives `final_mps` too.
#[must_use]
pub fn max_speed_from_distance(
    jerk_mps3: f32,
    accel_mps2: f32,
    distance_m: f32,
    final_mps: f32,
) -> f32 {
    if !(jerk_mps3 > 0.0 && accel_mps2 > 0.0 && distance_m > 0.0) {
        return final_mps;
    }
    let b = 4.0 * accel_mps2 * accel_mps2 / jerk_mps3;
    let c = -2.0 * accel_mps2 * distance_m - final_mps * final_mps;
    let v = 0.5 * (-b + libm::sqrtf(b * b - 4.0 * c));
    if v.is_finite() {
        v.max(final_mps)
    } else {
        final_mps
    }
}

/// The distance in which a vehicle at `speed_mps` stops, braking at
/// `accel_mps2` reached after a ramp at `jerk_mps3`: the inverse of
/// [`max_speed_from_distance`] with a final speed of 0. Without a usable
/// acceleration or jerk, or a speed that is not positive, 0.
#[must_use]
pub fn stop_distance_m(jerk_mps3: f32, accel_mps2: f32, speed_mps: f32) -> f32 {
    if !(jerk_mps3 > 0.0 && accel_mps2 > 0.0 && speed_mps > 0.0) {
        return 0.0;
    }
    let b = 4.0 * accel_mps2 * accel_mps2 / jerk_mps3;
    let d = (speed_mps * speed_mps + b * speed_mps) / (2.0 * accel_mps2);
    if d.is_finite() { d } else { 0.0 }
}

/// How much further out than at the breach the vehicle may get before the
/// action escalates, m (ADR-0035 amendment D7c): ArduPilot's multicopter
/// backup fence, set 20 m beyond where the breach was found, through its
/// radius and its ceiling alike, and set again 20 m beyond each crossing.
pub const FENCE_BACKUP_M: f32 = 20.0;

/// Where the vehicle is, relative to home.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct FenceInput {
    /// The horizontal home is known (`offset_ne_m` is meaningful). The
    /// ceiling does not need it.
    pub home_set: bool,
    /// Horizontal position estimate usable.
    pub horizontal_valid: bool,
    /// Vertical position estimate usable.
    pub vertical_valid: bool,
    /// Position minus home, `[north, east]`, m.
    pub offset_ne_m: [f32; 2],
    /// Height above the vertical reference (the arming point), m;
    /// meaningful whenever `vertical_valid`, with or without home.
    pub height_m: f32,
    /// Where the vehicle stands against the fence plan's zones.
    pub plan: PlanDistance,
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
    /// The vehicle got [`FENCE_BACKUP_M`] further out through this zone
    /// than where its breach was found (or than where it last escalated),
    /// while the breach stands: the action did not bring it back.
    pub escalated: Option<u8>,
    /// The Remote ID transmitter just failed.
    pub remote_id_failed: bool,
}

/// Compliance module state. Plain data; two instances never interact.
#[derive(Clone, Copy, Debug)]
pub struct Compliance {
    config: ComplianceConfig,
    fence: GeofenceVerdict,
    /// Per slot (radius, ceiling, plan), the zone last found outside
    /// there, kept until that zone is evaluated inside again: one breach
    /// ending does not end another that cannot be evaluated now.
    held: [Option<u8>; SLOTS],
    /// The backup fence of the breach in force: its zone and the remaining
    /// distance (negative, outside) beyond which the action escalates;
    /// `None` without a breach.
    backup: Option<(u8, f32)>,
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
            held: [None; SLOTS],
            backup: None,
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
        let zones = zone_remaining(&self.config.geofence, fence);
        let remaining = zones.judged;
        // A held breach ends only when its zone is evaluated inside again;
        // a plan zone's, a buffer inside: its breach may be found where
        // the vehicle would stop, which comes back in as it brakes, and
        // the action would flicker off (ADR-0057 NP6).
        let back_in = |z: u8| {
            if slot(z) == SLOTS - 1 {
                self.config.geofence.margin_m.max(0.0)
            } else {
                0.0
            }
        };
        for (held, r) in self.held.iter_mut().zip(remaining.iter()) {
            if held.is_some_and(|z| r.is_some_and(|r| r >= back_in(z))) {
                *held = None;
            }
        }
        self.fence = match classify_remaining(&self.config.geofence, &zones) {
            GeofenceVerdict::Outside { zone } => {
                if let Some(h) = self.held.get_mut(slot(zone)) {
                    *h = Some(zone);
                }
                GeofenceVerdict::Outside { zone }
            }
            // Unknown, or inside the evaluated zone while another held one
            // cannot be evaluated: the breach stands.
            v @ (GeofenceVerdict::Unknown
            | GeofenceVerdict::Inside
            | GeofenceVerdict::Approaching { .. }) => self
                .held
                .iter()
                .flatten()
                .next()
                .map_or(v, |&zone| GeofenceVerdict::Outside { zone }),
        };
        let breached = match self.fence {
            GeofenceVerdict::Outside { zone } if !was_outside => Some(zone),
            GeofenceVerdict::Outside { .. }
            | GeofenceVerdict::Unknown
            | GeofenceVerdict::Inside
            | GeofenceVerdict::Approaching { .. } => None,
        };
        let restored = was_outside && !self.fence.is_outside();
        let escalated = self.update_backup(breached, restored, &zones.now);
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
            escalated,
            remote_id_failed,
        }
    }

    /// The backup fence (ArduPilot's): set at a breach [`FENCE_BACKUP_M`]
    /// beyond where the breach zone was found, cleared at the restore;
    /// crossing it escalates and sets it again that much further out. A
    /// zone that cannot be evaluated does not cross it (the breach itself
    /// is held, ADR-0035 decision 4).
    fn update_backup(
        &mut self,
        breached: Option<u8>,
        restored: bool,
        remaining: &[Option<f32>; SLOTS],
    ) -> Option<u8> {
        let at = |z: u8| remaining.get(slot(z)).copied().flatten();
        if restored {
            self.backup = None;
        }
        if let Some(z) = breached {
            self.backup = Some((z, at(z).unwrap_or(0.0).min(0.0) - FENCE_BACKUP_M));
        }
        let (zone, limit) = self.backup?;
        let r = at(zone).filter(|r| *r < limit)?;
        self.backup = Some((zone, r - FENCE_BACKUP_M));
        Some(zone)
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

    /// Pulls the last Remote ID report's time back to `t` (the autopilot's
    /// step clock was re-anchored after a jump): a loss right after the
    /// jump is timed from now, not hidden until the clock catches up.
    pub fn reanchor(&mut self, t: Timestamp) {
        if let Some(ok) = self.remote_id_ok_at.as_mut() {
            *ok = (*ok).min(t);
        }
    }

    /// Forgets a held breach (the autopilot calls it at the disarm): on the
    /// ground the next evaluation starts from what it can see.
    pub fn clear_breach(&mut self) {
        self.held = [None; SLOTS];
        self.backup = None;
        if self.fence.is_outside() {
            self.fence = GeofenceVerdict::Unknown;
        }
    }

    /// Height the fence allows above home, if a ceiling is active: the
    /// boundary minus the buffer (where an autonomous climb should stop).
    #[must_use]
    pub fn ceiling_m(&self) -> Option<f32> {
        let g = &self.config.geofence;
        g.enabled.then_some(g.max_alt_m - g.margin_m)
    }

    /// Caps a climb rate (up positive) so the vehicle stops half a margin
    /// under the ceiling; above that it is driven back down. Needs only the
    /// vertical estimate (the height is above the arming point).
    #[must_use]
    pub fn limit_climb(&self, fence: &FenceInput, climb_mps: f32) -> f32 {
        let g = &self.config.geofence;
        if !g.enabled || !fence.vertical_valid {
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
    /// setpoint so the vehicle stops half a margin inside the radius: at
    /// most the speed from which it stops in the distance left braking at
    /// `accel_mps2` with `jerk_mps3` ([`max_speed_from_distance`]); beyond
    /// that line it is driven back in. The tangential component is kept.
    #[must_use]
    pub fn limit_velocity_ne(
        &self,
        fence: &FenceInput,
        v_ne: [f32; 2],
        accel_mps2: f32,
        jerk_mps3: f32,
    ) -> [f32; 2] {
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
        let left = g.max_radius_m - 0.5 * g.margin_m - d;
        let allowed = if left > 0.0 {
            max_speed_from_distance(jerk_mps3, accel_mps2, left, 0.0)
        } else {
            APPROACH_GAIN_PER_S * left
        };
        if radial > allowed {
            let cut = radial - allowed;
            [v_ne[0] - cut * u[0], v_ne[1] - cut * u[1]]
        } else {
            v_ne
        }
    }

    /// Removes the outward (away from home) component of a horizontal
    /// velocity, whatever the distance: the stick nudge during a forced
    /// fence action may move the vehicle sideways and inward, never further
    /// out (ADR-0035 amendment). Unchanged without home or a horizontal
    /// position (no outward direction is known) or with the fence off.
    #[must_use]
    pub fn limit_outward_ne(&self, fence: &FenceInput, v_ne: [f32; 2]) -> [f32; 2] {
        let Some(u) = self.outward_unit(fence) else {
            return v_ne;
        };
        let radial = v_ne[0] * u[0] + v_ne[1] * u[1];
        if radial > 0.0 {
            [v_ne[0] - radial * u[0], v_ne[1] - radial * u[1]]
        } else {
            v_ne
        }
    }

    /// Keeps only the component of a horizontal velocity across the way
    /// home (perpendicular to the home direction): the nudge in a forced
    /// Return's cruise. Unchanged where [`Self::limit_outward_ne`] is.
    #[must_use]
    pub fn sideways_only_ne(&self, fence: &FenceInput, v_ne: [f32; 2]) -> [f32; 2] {
        let Some(u) = self.outward_unit(fence) else {
            return v_ne;
        };
        let radial = v_ne[0] * u[0] + v_ne[1] * u[1];
        [v_ne[0] - radial * u[0], v_ne[1] - radial * u[1]]
    }

    /// The unit vector from home to the vehicle, if it is known.
    fn outward_unit(&self, fence: &FenceInput) -> Option<[f32; 2]> {
        let g = &self.config.geofence;
        if !g.enabled || !fence.home_set || !fence.horizontal_valid {
            return None;
        }
        let [n, e] = fence.offset_ne_m;
        let d = libm::sqrtf(n * n + e * e);
        (d > 1e-3 && d.is_finite()).then(|| [n / d, e / d])
    }
}

/// Zone slots: the radius, the ceiling, the fence plan.
const SLOTS: usize = 3;

/// The slot of zone `z`: the plan's zones share the last one.
fn slot(z: u8) -> usize {
    usize::from(z).min(SLOTS - 1)
}

/// Remaining distance to each slot's boundary (negative: outside), `None`
/// where it cannot be evaluated: the radius needs home and a horizontal
/// position, the ceiling the vertical estimate only, the plan its own
/// measure (a plan without zones is never near).
struct Remaining {
    /// What the verdict is judged on (the plan's: with the prediction).
    judged: [Option<f32>; SLOTS],
    /// Where the vehicle is (the backup fence's measure).
    now: [Option<f32>; SLOTS],
    /// The zone number of each slot.
    zone: [u8; SLOTS],
}

fn zone_remaining(g: &GeofenceConfig, f: &FenceInput) -> Remaining {
    let radius = (f.home_set && f.horizontal_valid).then(|| {
        let [n, e] = f.offset_ne_m;
        g.max_radius_m - libm::sqrtf(n * n + e * e)
    });
    let ceiling = f.vertical_valid.then_some(g.max_alt_m - f.height_m);
    let (plan_zone, judged, now) = match f.plan {
        PlanDistance::NoZones => (ZONE_PLAN_FIRST, Some(f32::INFINITY), Some(f32::INFINITY)),
        PlanDistance::Unknown => (ZONE_PLAN_FIRST, None, None),
        PlanDistance::Known {
            zone,
            judged_m,
            now_m,
        } => (zone, Some(judged_m), Some(now_m)),
    };
    // NaN position: cannot be checked.
    let clean = |r: Option<f32>| r.filter(|v| !v.is_nan());
    Remaining {
        judged: [radius, ceiling, judged].map(clean),
        now: [radius, ceiling, now].map(clean),
        zone: [
            GeofenceConfig::ZONE_RADIUS,
            GeofenceConfig::ZONE_CEILING,
            plan_zone,
        ],
    }
}

/// Classifies the vehicle against the cylinder and the plan's zones (as
/// [`FenceInput::plan`] gives them); the most severe zone wins,
/// and `Unknown` beats `Inside` (a fence that cannot be checked is not
/// "inside"). Without memory: [`Compliance::evaluate`] also holds a breach
/// while its zone cannot be evaluated.
#[must_use]
pub fn classify(g: &GeofenceConfig, f: &FenceInput) -> GeofenceVerdict {
    classify_remaining(g, &zone_remaining(g, f))
}

fn classify_remaining(g: &GeofenceConfig, z: &Remaining) -> GeofenceVerdict {
    if !g.enabled {
        return GeofenceVerdict::Inside;
    }
    let mut unknown = false;
    let mut closest: Option<(u8, f32)> = None;
    for (zone, r) in z.zone.into_iter().zip(z.judged.iter().copied()) {
        match r {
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
