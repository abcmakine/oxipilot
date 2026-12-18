// SPDX-License-Identifier: BSD-3-Clause
//! Failsafes and the landings they start: battery, geofence, forced
//! landing, Return and its progress check, Land, the failsafe descent,
//! and following an estimator reset.

use super::*;

impl Autopilot {
    /// The critical battery level in the air (ADR-0023): `BAT_CRIT_ACT` 1
    /// lands where it is (a plane returns, ADR-0060 Q4), 2 returns home
    /// (lands when Return is not possible), 0 only warns. Once a flight. A landing already under way
    /// (Land, the failsafe descent) is kept: it is the more severe action,
    /// as in PX4's failsafe order. Return is replaced by Land when the
    /// action is Land. On the ground nothing happens (arming is refused
    /// under the warning level anyway).
    pub(crate) fn supervise_battery(&mut self, t: Timestamp, events: &mut EventQueue) {
        if self.hop.is_some() && !self.bat_handled && self.battery.is_critical() {
            // A hop ends on a critical pack whatever `BAT_CRIT_ACT` says,
            // on the ground too: it is a test, not a flight to finish.
            self.bat_handled = true;
            self.end_hop(t, HopEnd::BatteryCritical, events);
            return;
        }
        if !self.bat_emerg_handled && self.battery.is_emergency() && !self.landed {
            self.battery_emergency(t, events);
            return;
        }
        if self.bat_handled || !self.battery.is_critical() || self.landed {
            return;
        }
        self.bat_handled = true;
        let act = self.params.battery.crit_act;
        let landing = self.mode == FlightMode::Land
            || (self.mode == FlightMode::SafetyOverride && !self.fs_hold);
        if act == 0 || landing {
            self.bat_forced = landing && act != 0;
            return;
        }
        self.bat_forced = true;
        // A class that cannot land in place returns on the critical level
        // whatever the action, when it can (ADR-0060 Q4: PX4's fixed-wing
        // Return; the landing is the emergency level's).
        #[cfg(feature = "plane")]
        let returns = act == 2 || !self.nav.profile.lands_in_place;
        #[cfg(not(feature = "plane"))]
        let returns = act == 2;
        if returns && self.can_return(t) {
            if self.mode != FlightMode::ReturnToLaunch {
                self.enter_return(t, events);
            }
        } else if self.attitude_ok(t) && self.estimator.state(t).flags.vertical_valid {
            self.enter_land(t, events);
        } else {
            // No height estimate: the failsafe's level descent.
            self.enter_failsafe(t, false, events);
        }
    }

    /// The emergency battery level in the air (`BAT_EMERG_V`, PX4's
    /// emergency level): lands where it is, replacing Return or any other
    /// mode; `BAT_CRIT_ACT` 0 only warns, as at the critical level. Once a
    /// flight, and it handles the critical level with it (both may latch
    /// in the same step). A landing already under way is kept; the pilot
    /// can take over with a mode change, as from the critical landing.
    fn battery_emergency(&mut self, t: Timestamp, events: &mut EventQueue) {
        self.bat_emerg_handled = true;
        self.bat_handled = true;
        let act = self.params.battery.crit_act;
        let landing = self.landing_now();
        if act == 0 || landing {
            self.bat_forced = self.bat_forced || (landing && act != 0);
            return;
        }
        self.bat_forced = true;
        if self.attitude_ok(t) && self.estimator.state(t).flags.vertical_valid {
            self.enter_land(t, events);
        } else {
            // No height estimate: the failsafe's level descent.
            self.enter_failsafe(t, false, events);
        }
    }

    /// Geofence breach and restore (armed only).
    ///
    /// On a breach in the air the configured action is forced; on the
    /// ground only the event is raised and the landed vehicle disarms as
    /// usual. The breach is an edge, the verdict a state: a breach first
    /// seen on the ground has its action forced at take-off, while the
    /// verdict is still outside (as on a fresh breach in the air).
    pub(crate) fn supervise_fence(&mut self, t: Timestamp, events: &mut EventQueue) {
        if let Some(zone) = self.fence_step.breached {
            events.push(t, Event::GeofenceBreach { zone });
        }
        let action = self.compliance.config().geofence.action;
        // A fresh breach, or one held since it was seen on the ground.
        let unacted = self.fence_step.breached.is_some()
            || (!self.fence_forced && self.fence_step.verdict.geofence.is_outside());
        if unacted && !self.landed && action != FenceAction::Warn {
            self.fence_forced = true;
            // The battery's action is in force while its mode is flown:
            // a pilot who left it has the fence's action instead.
            let battery = self.bat_forced && self.mode == FlightMode::ReturnToLaunch;
            if battery || self.landing_now() {
                // A battery action in force is not replaced: it brings
                // the vehicle down (or home) on a pack that cannot
                // wait. A landing under way is not replaced by Return
                // either (PX4's failsafe: "if already landing, do not go
                // into Return"; D7c). Manual modes stay refused outside
                // the fence.
            } else if action == FenceAction::Return && self.can_return(t) {
                if self.mode != FlightMode::ReturnToLaunch {
                    self.enter_return(t, events);
                }
            } else if self.mode != FlightMode::SafetyOverride || self.fs_hold {
                // PX4: brake, then land where it stopped; flying back
                // to the breach point would take it inside before the
                // touchdown (ADR-0035).
                self.forced_landing(t, events);
            }
        }
        if let Some(zone) = self.fence_step.escalated
            && self.fence_forced
            && !self.landed
        {
            // The action did not bring it back: 20 m further out than the
            // breach (ArduPilot's backup fence), the forced landing; a
            // landing 20 m further on still, level (its position loop is
            // not working: PX4's Descend). Never a motor cut (D7c).
            let level = self.landing_now();
            events.push(t, Event::GeofenceEscalated { zone, level });
            if level {
                self.level_landing = true;
            } else {
                self.forced_landing(t, events);
            }
        }
        if self.fence_step.restored {
            events.push(t, Event::GeofenceRestored);
            self.fence_forced = false;
        }
    }

    /// Whether a landing is under way: Land, or the failsafe's descent.
    pub(crate) fn landing_now(&self) -> bool {
        self.mode == FlightMode::Land || (self.mode == FlightMode::SafetyOverride && !self.fs_hold)
    }

    /// The fence's forced landing (ADR-0035 decision 2): it brakes and
    /// lands where it stops, mode changes refused while outside.
    pub(crate) fn forced_landing(&mut self, t: Timestamp, events: &mut EventQueue) {
        self.enter_failsafe(t, false, events);
        self.brake_to_stop = true;
    }

    /// Return's progress check (D7c), once a second in its climb and its
    /// cruise: a climb that gains nothing for [`RTL_CLIMB_STALL_S`], or a
    /// cruise that gets no closer to home for [`RTL_PROGRESS_STALL_S`]
    /// (net of the good seconds), lands where it is: the fence's forced
    /// landing while the fence forces Return, Land otherwise (the pilot may
    /// take over from it). Both hold the position as they descend, which
    /// in a wind beyond the vehicle drifts least; a wrong heading has
    /// already made the position invalid (ADR-0037) and a forced landing
    /// still going out descends level (the fence's second escalation). The
    /// loiter has its own time and the descent is a landing already.
    pub(crate) fn supervise_return(&mut self, t: Timestamp, events: &mut EventQueue) {
        if self.mode != FlightMode::ReturnToLaunch || self.landed {
            return;
        }
        let Some(climbing) = self.nav.return_check_due(t) else {
            return;
        };
        let st = self.estimator.state(t);
        let now = self.nav.return_progress(&st, climbing);
        if !self.nav.return_stalled(t, now, climbing) {
            return;
        }
        events.push(t, Event::ReturnStalled { climbing });
        if self.fence_forced {
            self.forced_landing(t, events);
        } else {
            self.enter_land(t, events);
        }
    }

    /// Compliance input from the estimate and home.
    pub(crate) fn fence_input_from(&self, st: &core_types::State) -> FenceInput {
        let home = self.nav.home_ne;
        FenceInput {
            home_set: home.is_some(),
            horizontal_valid: st.flags.supports_position_control(),
            vertical_valid: st.flags.vertical_valid,
            offset_ne_m: home.map_or([0.0; 2], |h| [st.pos_ned_m.x - h[0], st.pos_ned_m.y - h[1]]),
            height_m: st.altitude_m() - self.nav.home_alt_m,
            // Measured by the step (`fence_plan_distance`).
            plan: core_compliance::PlanDistance::NoZones,
        }
    }

    /// Enters failsafe. `hold`: for `FS_HOLD_T` before the action,
    /// position/altitude is held (no waiting if there is no height estimate).
    pub(crate) fn enter_failsafe(&mut self, t: Timestamp, hold: bool, events: &mut EventQueue) {
        // If there is a position estimate, it holds in place and descends there.
        let st = self.estimator.state(t);
        self.nav.hold_here(&st);
        self.follow_current();
        self.fs_prior = self.mode;
        self.fs_since = Some(t);
        self.fs_hold = hold && st.flags.vertical_valid;
        self.brake_to_stop = false;
        self.level_landing = false;
        self.vel_ctrl.reset();
        self.stick_acc = StickAccelerationXy::new();
        self.climb_ctrl.reset();
        self.landing_since = None;
        self.idle_since = None;
        self.blind = None;
        self.set_mode(t, FlightMode::SafetyOverride, events);
    }

    /// Whether Return can be entered: needs a home position and a horizontal position estimate.
    pub(crate) fn can_return(&self, t: Timestamp) -> bool {
        self.nav.home_ne.is_some() && self.estimator.state(t).flags.supports_position_control()
    }

    /// Enters Land: descends where it is (`land_descent_mps`), holding the
    /// horizontal position when the estimate supports it, otherwise level;
    /// touchdown is detected as in the failsafe landing and the vehicle
    /// disarms on the ground. The climb integrator is kept from a height
    /// mode (no sag at entry) and reset from a manual-throttle one, whose
    /// controller has not been running.
    pub(crate) fn enter_land(&mut self, t: Timestamp, events: &mut EventQueue) {
        let st = self.estimator.state(t);
        self.nav.land_here(&st);
        self.follow_current();
        if self.manual_throttle() || self.mode == FlightMode::SafetyOverride {
            self.climb_ctrl.reset();
        }
        self.vel_ctrl.reset();
        self.stick_acc = StickAccelerationXy::new();
        self.fs_since = None;
        self.fs_hold = false;
        self.brake_to_stop = false;
        self.level_landing = false;
        self.landing_since = None;
        self.idle_since = None;
        self.blind = None;
        // The mode switch leaves Land on its next change, not on the next
        // frame (it acts "once" when its position is not known).
        if let Some(us) = self.rc_channel_us(self.params.rc.mode_ch) {
            self.mode_pos = Some(mode_switch_position(us));
        }
        self.set_mode(t, FlightMode::Land, events);
    }

    /// Enters Return: climbs in place to the return altitude, then goes
    /// home, waits above it, descends and disarms on the ground.
    ///
    /// The return altitude is `RTL_RETURN_ALT` above the home altitude; if the vehicle is already
    /// higher, it returns at the current altitude without descending. The vertical-speed
    /// integrator is kept from a height mode (hover thrust is kept, no sag
    /// at entry) and reset from a manual-throttle one, whose controller
    /// has not been running.
    pub(crate) fn enter_return(&mut self, t: Timestamp, events: &mut EventQueue) {
        if self.manual_throttle() {
            self.climb_ctrl.reset();
        }
        let st = self.estimator.state(t);
        self.nav.begin_return(
            t,
            &st,
            self.params.rtl.return_alt_m,
            self.compliance.ceiling_m(),
        );
        self.follow_current();
        self.brake_to_stop = false;
        self.vel_ctrl.reset();
        self.stick_acc = StickAccelerationXy::new();
        self.landing_since = None;
        self.idle_since = None;
        self.set_mode(t, FlightMode::ReturnToLaunch, events);
    }

    /// Return phase transitions (the navigator's).
    pub(crate) fn advance_return(&mut self, t: Timestamp, st: &core_types::State) {
        let loiter = params::seconds(self.params.rtl.loiter_s);
        if let Some(phase) = self.nav.advance_return(t, st, loiter) {
            if phase == RtlPhase::Return {
                // Home is a new point; over home the point stays (a nudge
                // in the wait or the descent keeps its own).
                self.follow_current_xy();
            }
            // A nudge's braking in the climb ends with it: the next phase
            // has a target of its own (home).
            self.brake_to_stop = false;
        }
    }

    /// The sticks may nudge a forced fence landing (ADR-0035 amendment):
    /// the fence's `SafetyOverride` descent, with fresh RC and no touchdown
    /// suspected (the nudge yields to the touchdown handling).
    pub(crate) fn forced_landing_nudge(&self, t: Timestamp) -> bool {
        self.fence_forced
            && self.mode == FlightMode::SafetyOverride
            && !self.fs_hold
            && self.landing_since.is_none()
            && self.rc_ok(t)
    }

    /// Whether the sticks nudge Return now (ADR-0035 amendment): in the
    /// descent of any Return until a touchdown is suspected (ArduPilot's
    /// reposition); in the other phases only when the fence forced it
    /// (sideways and inward; in the cruise sideways only). Fresh RC only.
    pub(crate) fn return_nudge(&self, t: Timestamp) -> bool {
        let phase = match self.nav.rtl_phase {
            RtlPhase::Descend => self.landing_since.is_none(),
            RtlPhase::Climb | RtlPhase::Return | RtlPhase::Loiter => self.fence_forced,
        };
        phase && self.rc_ok(t)
    }

    /// F3 (PX4's estimator reset handlers): a reset moves the estimate,
    /// not the vehicle, so what the vehicle holds "here" moves with it,
    /// by the reported delta: the PositionHold point, the Land and failsafe
    /// point (the brake point included), Return's climb point, and the
    /// hold height of the height modes. Places stay where they are: home
    /// (the fence and Return's target), a waypoint, a height above home
    /// (Return's and the mission's). The heading to hold turns with a
    /// heading reset in every mode.
    pub(crate) fn follow_estimator_reset(&mut self, rep: &core_estimator::Report) {
        if rep.heading_reset && rep.heading_delta_rad.is_finite() {
            self.yaw_sp = wrap_pi(self.yaw_sp + rep.heading_delta_rad);
        }
        let Some(d) = rep.pos_reset_ned_m.filter(|d| d.is_finite()) else {
            return;
        };
        let here = match self.mode {
            // Hold's point and Takeoff's climb were taken where the
            // vehicle was (a reposition's point moves with them, as
            // PositionHold's; its global point stays in the triplet).
            FlightMode::PositionHold
            | FlightMode::Land
            | FlightMode::SafetyOverride
            | FlightMode::Hold
            | FlightMode::Takeoff => true,
            FlightMode::ReturnToLaunch => self.nav.rtl_phase == RtlPhase::Climb,
            FlightMode::Disarmed
            | FlightMode::Manual
            | FlightMode::Stabilize
            | FlightMode::AltHold
            | FlightMode::Mission => false,
        };
        if here {
            self.pos_sp_ne[0] += d.x;
            self.pos_sp_ne[1] += d.y;
        }
        let height_here = matches!(
            self.mode,
            FlightMode::PositionHold
                | FlightMode::AltHold
                | FlightMode::Land
                | FlightMode::SafetyOverride
        );
        if height_here {
            // Altitude is up, the delta's z down.
            self.alt_sp -= d.z;
        }
        // The navigator's target in its modes: the same "here" points
        // move locally, their global point stays.
        if matches!(
            self.mode,
            FlightMode::Land
                | FlightMode::SafetyOverride
                | FlightMode::ReturnToLaunch
                | FlightMode::Hold
                | FlightMode::Takeoff
        ) {
            self.nav.follow_reset(d, here, height_here);
        }
    }
}
