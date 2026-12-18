// SPDX-License-Identifier: BSD-3-Clause
//! Hold, Takeoff and the guided commands (ADR-0057 NP4): entering Hold
//! (PX4's AUTO_LOITER) and Takeoff (AUTO_TAKEOFF), `DO_REPOSITION` ("go
//! here") and `DO_CHANGE_ALTITUDE`. Each needs what Return needs (a
//! valid position and home); the navigator sets the point, the class
//! flies it (`control.rs`, the automatic modes' branch).

use super::*;
use navigator::GuidedTarget;

impl Autopilot {
    /// Why a guided mode or command cannot start now, in the order the
    /// operator can act on: estimate, armed, the fence's forced action,
    /// position and home. `None`: it can.
    fn guided_refusal(&self, t: Timestamp) -> Option<RejectReason> {
        if !self.attitude_ok(t) {
            Some(RejectReason::EstimatorNotReady)
        } else if !self.mode.allows_armed() {
            Some(RejectReason::NotArmed)
        } else if self.fence_forced {
            // The fence's action stands while the vehicle is outside
            // (ADR-0035), as for Return and Mission.
            Some(RejectReason::ComplianceDenied)
        } else if !self.can_return(t) {
            Some(RejectReason::MissingSensorForMode)
        } else {
            None
        }
    }

    /// Resets what an automatic mode starts from and enters `mode`.
    fn enter_guided(&mut self, t: Timestamp, mode: FlightMode, events: &mut EventQueue) {
        self.vel_ctrl.reset();
        self.stick_acc = StickAccelerationXy::new();
        self.brake_to_stop = false;
        self.landing_since = None;
        self.idle_since = None;
        if self.mode != mode {
            self.set_mode(t, mode, events);
        }
    }

    /// `SetMode(Hold)`: loiter where the vehicle is, at its height.
    pub(crate) fn enter_hold(&mut self, t: Timestamp, events: &mut EventQueue) {
        let refusal = if self.mode == FlightMode::Hold {
            Some(RejectReason::AlreadyInState)
        } else {
            self.guided_refusal(t)
        };
        if let Some(reason) = refusal {
            events.push(t, Event::CommandRejected { reason });
            return;
        }
        let st = self.estimator.state(t);
        self.nav.hold_at(&st, st.pos_ned_m, f32::NAN, f32::NAN);
        self.nav.under_ceiling(self.compliance.ceiling_m());
        self.follow_current();
        self.yaw_sp = st.att.to_euler().z;
        self.enter_guided(t, FlightMode::Hold, events);
    }

    /// `SetMode(Takeoff)`: climb in place to `TKO_ALT_MAX` (a plane's
    /// `MIS_TAKEOFF_ALT`, [`Self::takeoff_alt_m`]) above home
    /// (under the fence ceiling; already higher: the present height),
    /// then Hold there. From the ground or in the air.
    pub(crate) fn enter_takeoff(&mut self, t: Timestamp, events: &mut EventQueue) {
        let refusal = if self.mode == FlightMode::Takeoff {
            Some(RejectReason::AlreadyInState)
        } else {
            self.position_takeoff_refusal(t)
        };
        if let Some(reason) = refusal {
            events.push(t, Event::CommandRejected { reason });
            return;
        }
        let st = self.estimator.state(t);
        let above_home = (st.altitude_m() - self.nav.home_alt_m).max(self.takeoff_alt_m());
        self.climb_in_place(t, above_home, events);
    }

    /// The take-off height above home when none is given: `TKO_ALT_MAX`,
    /// a plane's `MIS_TAKEOFF_ALT` (ADR-0060 PN2; PX4's fixed-wing
    /// default, far above a multirotor's).
    pub(crate) fn takeoff_alt_m(&self) -> f32 {
        #[cfg(feature = "plane")]
        if self.is_plane() {
            return self.params.fw_lnd.tko_alt_m;
        }
        self.params.landing.takeoff_alt_max_m
    }

    /// Why a take-off that holds the horizontal position (the Takeoff
    /// mode) cannot start now: a hop running, a guided refusal, or a
    /// geofence that allows no automatic flight. `None`: it can.
    pub(crate) fn position_takeoff_refusal(&self, t: Timestamp) -> Option<RejectReason> {
        if self.hop.is_some() {
            // A hop owns the thrust until it ends.
            Some(RejectReason::AlreadyInState)
        } else {
            self.guided_refusal(t).or_else(|| {
                (!self.fence_step.verdict.geofence.allows_autonomous())
                    .then_some(RejectReason::ComplianceDenied)
            })
        }
    }

    /// The Takeoff mode's climb: in place (the horizontal position where
    /// the vehicle is now) to `above_home_m` above home, under the fence
    /// ceiling, then Hold there (`advance_takeoff`). The caller has
    /// checked [`Self::position_takeoff_refusal`].
    pub(crate) fn climb_in_place(
        &mut self,
        t: Timestamp,
        above_home_m: f32,
        events: &mut EventQueue,
    ) {
        let st = self.estimator.state(t);
        let sp = self.nav.takeoff_point(&st, st.pos_ned_m, above_home_m);
        self.nav.set_current(sp);
        self.nav.under_ceiling(self.compliance.ceiling_m());
        self.follow_current();
        self.yaw_sp = st.att.to_euler().z;
        if self.landed {
            self.climb_ctrl.reset();
        }
        self.enter_guided(t, FlightMode::Takeoff, events);
    }

    /// In Takeoff: at the height, the take-off point becomes Hold's.
    pub(crate) fn advance_takeoff(
        &mut self,
        t: Timestamp,
        st: &core_types::State,
        events: &mut EventQueue,
    ) {
        if self.nav.takeoff_done(st, self.alt_sp) {
            self.nav.takeoff_to_hold();
            self.set_mode(t, FlightMode::Hold, events);
        }
    }

    /// `Reposition` and `ChangeAltitude`: Hold at the point `g` asks for
    /// (its missing parts kept from the point held in Hold, else from
    /// where the vehicle is), at `speed_mps`, facing `yaw_rad`. In the
    /// air only; a point the fence does not allow is refused (PX4 refuses
    /// a reposition outside its geofence).
    pub(crate) fn reposition(
        &mut self,
        t: Timestamp,
        g: GuidedTarget,
        speed_mps: f32,
        yaw_rad: f32,
        events: &mut EventQueue,
    ) {
        let reject = |events: &mut EventQueue, reason| {
            events.push(t, Event::CommandRejected { reason });
        };
        if let Some(reason) = self.guided_refusal(t) {
            return reject(events, reason);
        }
        if self.landed {
            return reject(events, RejectReason::OnGround);
        }
        if !self.fence_step.verdict.geofence.allows_autonomous() {
            return reject(events, RejectReason::ComplianceDenied);
        }
        let st = self.estimator.state(t);
        let (keep_ne, keep_alt) = if self.mode == FlightMode::Hold {
            (self.pos_sp_ne, self.alt_sp)
        } else {
            ([st.pos_ned_m.x, st.pos_ned_m.y], st.altitude_m())
        };
        let Some(p) = self.nav.guided_point(&st, g, keep_ne, keep_alt) else {
            // A global point or a sea-level height without the origin.
            return reject(events, RejectReason::MissingSensorForMode);
        };
        if -p.z < self.nav.home_alt_m {
            // Below home: into the ground there.
            return reject(events, RejectReason::OutOfRange);
        }
        if !self.fence_allows(p) {
            return reject(events, RejectReason::ComplianceDenied);
        }
        let speed = if speed_mps > 0.0 { speed_mps } else { f32::NAN };
        self.nav.hold_at(&st, p, speed, yaw_rad);
        self.follow_current();
        if yaw_rad.is_finite() {
            self.yaw_sp = wrap_pi(yaw_rad);
        } else if self.mode != FlightMode::Hold {
            self.yaw_sp = st.att.to_euler().z;
        }
        self.enter_guided(t, FlightMode::Hold, events);
    }

    /// Whether the fence lets the vehicle hold at `p` (local NED): inside
    /// its radius from home and under its ceiling, each less its margin.
    /// No fence: any point.
    fn fence_allows(&self, p: Vec3) -> bool {
        let g = &self.compliance.config().geofence;
        if !g.enabled {
            return true;
        }
        let Some(home) = self.nav.home_ne else {
            return false;
        };
        let (dn, de) = (p.x - home[0], p.y - home[1]);
        let r = libm::sqrtf(dn * dn + de * de);
        r <= g.max_radius_m - g.margin_m && -p.z - self.nav.home_alt_m <= g.max_alt_m - g.margin_m
    }
}
