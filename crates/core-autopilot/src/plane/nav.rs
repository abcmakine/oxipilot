// SPDX-License-Identifier: BSD-3-Clause
//! The plane and the navigator (ADR-0060, ADR-0056 sections 4 and 5): its
//! navigation profile, and how it flies the triplet's `current`.
//!
//! - **Position**: the leg from `previous` to `current` ([`guidance::leg`]);
//!   no `previous`, straight at `current`.
//! - **Loiter**: a circle around `current` at its `loiter_radius_m`
//!   (`NAV_LOITER_RAD`, its sign the direction) ([`guidance::circle`]).
//!   Over home in Return, at `RTL_DESCEND_ALT` when the return height is
//!   higher (PX4's loiter down; ADR-0060 Q3).
//! - **Takeoff**: the launch and the climb-out ([`super::takeoff`], PN2);
//!   at the height Takeoff circles the point reached (Hold).
//! - **Land**: the approach, the glide and the flare ([`super::land`],
//!   PN3): straight ahead for a mission's Land item, a descending circle
//!   for Land mode.
//! - **Idle**, no target: none here; the plane flies its failsafe circle
//!   (ADR-0052 section 6).
//!
//! The height is the target's, flown by AltHold's energy controller with
//! the throttle around `FW_THR_TRIM` ([`Vertical`]). Which modes navigate
//! is `mod.rs`'s (`Drive::Navigate`); a mode whose target the plane cannot
//! fly falls back to the failsafe circle there.

use core_types::nav::{NavProfile, ReturnEnd, SetpointKind};
use core_types::{EventQueue, FlightMode, Timestamp, Vec3};

use super::guidance;
use super::params::FwNavParams;
use crate::{Autopilot, RtlPhase};

/// How the plane flies the height in one step.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum Vertical {
    /// AltHold's energy loop to the height, the throttle around the trim.
    Height,
    /// In the hand before the throw: wings level, the nose at
    /// `FW_TKO_PITCH_MIN`, the motor stopped.
    Launch,
    /// The climb-out: AltHold's climb at `FW_THR_MAX`, the pitch at least
    /// `FW_TKO_PITCH_MIN`.
    Climbout,
    /// The flare: the motor off, the pitch from the sink rate.
    Flare,
}

/// What the navigator asks of the plane in one step.
#[derive(Clone, Copy, PartialEq, Debug)]
pub(crate) struct Demand {
    /// The bank, rad, right wing down positive.
    pub roll_rad: f32,
    /// The height to hold, m, up positive (the estimator's local frame).
    pub alt_m: f32,
    /// How the height is flown.
    pub vertical: Vertical,
}

/// The plane's navigation profile (ADR-0060 section 4): it cannot stop
/// or land in place; its acceptance radius is `NAV_ACC_RAD` or the
/// guidance's switch distance `switch_m` when larger (PX4); its height
/// acceptance `NAV_FW_ALT_RAD`; its circles `NAV_LOITER_RAD`; its Return
/// ends circling over home, arrived within the circle and the acceptance
/// radius at any speed.
#[must_use]
pub(crate) fn profile(n: &FwNavParams, switch_m: f32) -> NavProfile {
    let switch_m = if switch_m.is_finite() { switch_m } else { 0.0 };
    NavProfile {
        can_hold_point: false,
        lands_in_place: false,
        accept_radius_m: n.acc_rad_m.max(switch_m),
        alt_accept_m: n.fw_alt_rad_m,
        loiter_radius_min_m: n.loiter_rad_m,
        return_end: ReturnEnd::Loiter,
        return_arrive_radius_m: n.acc_rad_m + n.loiter_rad_m.abs(),
        return_arrive_speed_mps: f32::INFINITY,
    }
}

impl Autopilot {
    /// One step of the plane's navigation in a mode that navigates: the
    /// navigator's phase or item moves on, then the bank and the height
    /// of its `current`. `None`: no target the plane can fly (no position,
    /// a landing, an invalid point).
    pub(crate) fn plane_nav(&mut self, t: Timestamp, events: &mut EventQueue) -> Option<Demand> {
        let st = self.estimator.state(t);
        if !st.flags.supports_position_control() {
            return None;
        }
        if self.mode == FlightMode::PositionHold && !self.plane.position_held {
            // PositionHold is a loiter around where it was selected
            // (ADR-0056 question 1).
            self.nav.hold_at(&st, st.pos_ned_m, f32::NAN, f32::NAN);
            self.nav.under_ceiling(self.compliance.ceiling_m());
            self.follow_current();
        }
        self.plane.position_held = self.mode == FlightMode::PositionHold;
        match self.mode {
            FlightMode::Mission => self.advance_mission(t, &st, events),
            FlightMode::ReturnToLaunch => {
                self.advance_return(t, &st);
                self.return_descent();
            }
            FlightMode::Takeoff => {
                self.advance_takeoff(t, &st, events);
                if self.mode == FlightMode::Hold {
                    // PX4 loiters where the climb-out ended, at the
                    // height reached if above the take-off's.
                    let alt = self.nav.triplet.current.altitude_m().max(st.altitude_m());
                    let p = Vec3::new(st.pos_ned_m.x, st.pos_ned_m.y, -alt);
                    self.nav.hold_at(&st, p, f32::NAN, f32::NAN);
                    self.nav.under_ceiling(self.compliance.ceiling_m());
                    self.follow_current();
                }
            }
            FlightMode::Disarmed
            | FlightMode::Manual
            | FlightMode::Stabilize
            | FlightMode::AltHold
            | FlightMode::PositionHold
            | FlightMode::Land
            | FlightMode::SafetyOverride
            | FlightMode::Hold => {}
        }
        let cur = self.nav.triplet.current;
        if !cur.valid {
            return None;
        }
        if cur.kind != SetpointKind::Takeoff {
            self.plane.tko_course_rad = f32::NAN;
        }
        if cur.kind != SetpointKind::Land {
            self.plane.land = super::land::Phase::Off;
        }
        let n = self.params.fw_nav;
        let g = guidance::Gains {
            period_s: n.npfg_period_s,
            damping: n.npfg_damping,
            r_lim_rad: self.params.fw_att.r_lim_deg.to_radians(),
        };
        let pos = [st.pos_ned_m.x, st.pos_ned_m.y];
        let vel = [st.vel_ned_mps.x, st.vel_ned_mps.y];
        let to = [cur.pos_ned_m.x, cur.pos_ned_m.y];
        let c = match cur.kind {
            SetpointKind::Position => {
                self.plane.circle_trim.reset();
                let prev = self.nav.triplet.previous;
                if prev.valid {
                    guidance::leg(pos, vel, [prev.pos_ned_m.x, prev.pos_ned_m.y], to, &g)
                } else {
                    guidance::direct(pos, vel, to, &g)
                }
            }
            SetpointKind::Loiter => {
                let r = if cur.loiter_radius_m.abs() > 0.0 {
                    cur.loiter_radius_m
                } else {
                    n.loiter_rad_m
                };
                let step = self.circle_trim_step();
                guidance::circle(pos, vel, to, r, &g, step)
            }
            SetpointKind::Takeoff => {
                self.plane.circle_trim.reset();
                return Some(self.plane_takeoff(&st, &g));
            }
            SetpointKind::Land => return Some(self.plane_landing(&st, &g)),
            SetpointKind::Idle => return None,
        };
        self.plane.switch_m = c.switch_m;
        Some(Demand {
            roll_rad: c.roll_rad,
            alt_m: cur.altitude_m(),
            vertical: Vertical::Height,
        })
    }

    /// This step of the circle's trim ([`guidance::CircleTrim`]): its key
    /// is the mode, so that a mode change starts it from zero.
    pub(crate) fn circle_trim_step(&mut self) -> guidance::TrimStep<'_> {
        guidance::TrimStep {
            key: f32::from(self.mode as u8),
            dt_s: self.config.dt_s(),
            trim: &mut self.plane.circle_trim,
        }
    }

    /// Return's circle over home descends to `RTL_DESCEND_ALT` above home
    /// when it is higher (PX4's fixed-wing Return loiters down; ADR-0060
    /// Q3); it does not land (ADR-0056 Q4).
    fn return_descent(&mut self) {
        if self.nav.rtl_phase != RtlPhase::Loiter {
            return;
        }
        let floor = self.nav.home_alt_m + self.params.fw_lnd.rtl_descend_alt_m;
        let cur = &mut self.nav.triplet.current;
        if cur.valid && cur.altitude_m() > floor {
            cur.pos_ned_m.z = -floor;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::params::Group as _;

    #[test]
    fn the_profile_cannot_stop_and_ends_return_circling() {
        let p = profile(&FwNavParams::DEFAULT, 0.0);
        assert!(!p.can_hold_point && !p.lands_in_place);
        assert_eq!(p.return_end, ReturnEnd::Loiter);
        assert_eq!(p.accept_radius_m, 10.0);
        assert_eq!(p.loiter_radius_min_m, 80.0);
        assert_eq!(p.return_arrive_radius_m, 90.0);
        assert!(p.return_arrive_speed_mps.is_infinite());
    }

    #[test]
    fn the_switch_distance_widens_the_acceptance_radius() {
        let p = profile(&FwNavParams::DEFAULT, 33.6);
        assert_eq!(p.accept_radius_m, 33.6);
        let p = profile(&FwNavParams::DEFAULT, f32::NAN);
        assert_eq!(p.accept_radius_m, 10.0);
    }
}
