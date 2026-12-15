// SPDX-License-Identifier: BSD-3-Clause
//! Hover thrust learning, landed detection, manual take-off and
//! landing, touchdown and ground contact. The idle disarm is in
//! `guards.rs`.

use crate::*;

impl Autopilot {
    /// Learns the hover thrust in flight (ADR-0030, PX4's estimator in
    /// `hover`): the vertical acceleration (the accelerometer rotated to
    /// the world, gravity added back) against the vertical share of the
    /// collective the mixer delivered. As PX4: armed and in the air only
    /// (here: not landed and no touchdown suspected); also not under the
    /// bench profile (propellers off) nor in a thrust hop (no land
    /// detector).
    pub(crate) fn learn_hover(&mut self, st: &core_types::State, dt: f32) {
        if self.landed || !self.mode.allows_armed() {
            self.in_air = false;
        } else if st.flags.vertical_valid && st.altitude_m() - self.landed_alt_m > HOVER_IN_AIR_M {
            self.in_air = true;
        }
        if self.config.compliance.bench_profile
            || !self.in_air
            || self.hop.is_some()
            || self.touchdown < 1.0
            || (self.landing_since.is_some() && !self.manual_throttle())
        {
            return;
        }
        let f = self.accel_mps2 - st.accel_bias_mps2;
        let f_ned = st.att.rotate(f);
        let a_up = -(f_ned.z + GRAVITY_MPS2);
        let up_body = st.att.rotate(Vec3::new(0.0, 0.0, -1.0));
        let thrust_up = self.last_collective * (-up_body.z);
        self.hover.update(a_up, thrust_up, dt);
        if self.hover.variance() < hover::VALID_VAR {
            self.hover_learned_s += dt;
        }
    }

    /// Landing and take-off detection.
    ///
    /// **Take-off:** a take-off request (`wants_up`) or a clear climb ends
    /// the landed state. With an automatic throttle a request alone is
    /// confirmed by a climb, the lift-off wobble or a rise of
    /// [`LIFTOFF_RISE_M`]; unconfirmed after [`LIFTOFF_TIMEOUT`] with no
    /// climb asked and the vehicle still, it is landed again (DL-new-liftoff).
    /// **Landing:** while a descent is wanted
    /// (`wants_down`: low thrust or a negative climb setpoint), a vertical
    /// speed of about zero for `LANDING_CONFIRM` *suggests* the ground is
    /// holding the vehicle. It is not proof: a vehicle whose climb is
    /// turning into a descent is just as still for a moment (measured:
    /// with a model 50 % off, AltHold cut the motors at the top of an
    /// overshoot). So with an automatic throttle the thrust is then ramped
    /// to zero over `TOUCHDOWN_RAMP_S`: in the air the vehicle starts to
    /// sink within a few centimetres, is no longer still, and gets its
    /// thrust back; on the ground it stays still and is landed when the
    /// ramp ends. PX4 (ground contact, maybe landed, landed) and ArduPilot
    /// (motors at the lower limit before land complete) stage it the same
    /// way. With a manual throttle (Stabilize, Manual) landed does not cut
    /// the motors, so the confirm time alone decides; what counts as a
    /// take-off or landing request there is in
    /// [`Self::manual_takeoff_landing`].
    /// The thrust itself is not looked at: on the ground the rate loop may
    /// build up torque and the allocation may raise the thrust to make room.
    pub(crate) fn update_landed(
        &mut self,
        t: Timestamp,
        climb: f32,
        wants_up: bool,
        wants_down: bool,
    ) {
        // Shortly after an accelerometer clip (HL2) the vertical speed is
        // not acted on: a hard touchdown above the sensor's range leaves a
        // false one in the estimate. A suspicion under way carries on, none
        // starts, and landed stays landed unless a take-off is asked for.
        let clipped = self
            .accel_clip_t
            .is_some_and(|c| t >= c && t.duration_since(c) < ACCEL_CLIP_HOLD);
        // A NaN vertical speed is not "still".
        let still = if clipped {
            self.landing_since.is_some()
        } else {
            !climb.is_nan() && climb.abs() < STILL_CLIMB_MPS
        };
        let dt = self.config.dt_s();
        if self.landed {
            self.touchdown = 1.0;
            self.imu_probe = false;
            let climbing = !clipped && !self.landed_by_imu && climb > 2.0 * STILL_CLIMB_MPS;
            if wants_up || climbing {
                self.landed = false;
                self.landed_by_imu = false;
                self.landing_since = None;
                // A request alone has not lifted anything yet.
                self.liftoff_since = (!climbing && !self.manual_throttle()).then_some(t);
            }
            return;
        }
        if let Some(since) = self.liftoff_since {
            // DL-new-liftoff: a commanded take-off the throttle stick called
            // off (AltHold's set point brought back to the ground) left the
            // vehicle "in the air" on the ground, where neither the idle
            // disarm nor the ground's link-loss rule applied and an RC
            // loss flew Return from there. A take-off is confirmed by a
            // climb, the lift-off wobble or a rise; unconfirmed after
            // `LIFTOFF_TIMEOUT` with no climb asked and the vehicle still,
            // it is landed again.
            let rise = self.estimator.state(t).altitude_m() - self.landed_alt_m;
            let lifted = self.manual_throttle()
                || climb > STILL_CLIMB_MPS
                || self.motion.lifting()
                || rise > LIFTOFF_RISE_M;
            if lifted {
                self.liftoff_since = None;
            } else if !wants_up
                && still
                && self.takeoff_ramp.is_none()
                && t >= since
                && t.duration_since(since) >= LIFTOFF_TIMEOUT
            {
                self.liftoff_since = None;
                self.landed = true;
                self.landing_since = None;
                self.touchdown = 1.0;
                self.att_ctrl.clear_integrator();
                return;
            }
        }
        // HL3: the IMU's way to the touchdown, independent of the height
        // estimate (ArduPilot's land detector reads no EKF height; PX4 has
        // a ground-contact path and a minimum-thrust time). With an
        // automatic throttle in a descent, a cue (an impact, or a steady
        // 1 g with the rotation quiet) with the estimate under the arming
        // height (where, on flat ground, nothing can be), or any cue after
        // `LOW_THRUST_CUE_S` of low thrust in a landing descent, starts the touchdown ramp as the probe; the floor keeps
        // the specific force where it was, the air does not, and only the
        // accelerometer calls this ramp off.
        let auto = !self.manual_throttle() && self.hop.is_none();
        if auto && wants_down && self.imu_probe {
            if self.imu_ground.air() {
                self.imu_ground.abort(t);
                self.imu_probe = false;
                self.landing_since = None;
            } else if self.touchdown > 0.0 {
                self.touchdown = (self.touchdown - dt / TOUCHDOWN_RAMP_S).max(0.0);
                return;
            } else {
                self.imu_ground.end_probe();
                self.imu_probe = false;
                self.landed = true;
                self.landed_by_imu = true;
                self.att_ctrl.clear_integrator();
                self.landing_since = None;
                self.touchdown = 1.0;
                return;
            }
        } else if self.imu_probe {
            // The descent is no longer wanted (a take-off asked for).
            self.imu_ground.end_probe();
            self.imu_probe = false;
            self.landing_since = None;
        }
        let low_long = self.low_thrust_s >= LOW_THRUST_CUE_S;
        if auto
            && wants_down
            && self.landing_since.is_none()
            && (self.below_arming || low_long)
            && self.imu_ground.cue(t)
        {
            self.imu_ground.start_probe();
            self.imu_probe = true;
            // The confirm is the cue's own settle time: the ramp starts now.
            self.landing_since = Some(Timestamp::from_micros(
                t.as_micros()
                    .saturating_sub(LANDING_CONFIRM.as_micros().unsigned_abs()),
            ));
            self.touchdown = (self.touchdown - dt / TOUCHDOWN_RAMP_S).max(0.0);
            return;
        }
        if !(wants_down && still) {
            self.landing_since = None;
            self.touchdown = (self.touchdown + dt / TOUCHDOWN_RECOVER_S).min(1.0);
            return;
        }
        let since = *self.landing_since.get_or_insert(t);
        if t.duration_since(since) < LANDING_CONFIRM {
            return;
        }
        if !self.manual_throttle() && self.touchdown > 0.0 {
            self.touchdown = (self.touchdown - dt / TOUCHDOWN_RAMP_S).max(0.0);
            return;
        }
        self.landed = true;
        self.landing_since = None;
        self.touchdown = 1.0;
        // Landed again: the integrator wound up in the air is not carried
        // on the ground (it is frozen, not reset, only in the air: DL343).
        self.att_ctrl.clear_integrator();
    }

    /// Take-off and landing requests with a manual throttle, as
    /// `(wants_up, wants_down)` for [`Self::update_landed`].
    ///
    /// The core does not know the vehicle's thrust-to-weight until it has
    /// learned the hover thrust in flight (`THR_HOVER`), so the command is
    /// no sure guide to "below hover": a thrust-to-weight 6.5 quad hovers at
    /// 15 % stick, which a default hover of 0.5 reads as a share of hover, and a
    /// level hover looked like "wants down and still" and latched landed in
    /// the air. So, as PX4 and ArduPilot effectively require:
    /// - **Landing** needs the stick at the bottom (`at_min`), a vertical
    ///   estimate (without it "still" means nothing, as in SafetyOverride),
    ///   and, as PX4's maybe-landed state, no roll-pitch rotation above
    ///   20 deg/s and no free fall (`liftoff.rs`): a vehicle tumbling or
    ///   dropping with the stick at the bottom is in the air.
    /// - **Take-off** needs the stick above the bottom and one of: the
    ///   IMU's lift-off cue (roll-pitch rotation a vehicle on its feet
    ///   cannot make, `liftoff.rs`), the thrust at 90 % of the (learned)
    ///   hover, a climb above `STILL_CLIMB_MPS`, or a rise of
    ///   `TAKEOFF_RISE_M` over the height the vehicle last idled at. The
    ///   lift-off cue is the one that does not depend on `THR_HOVER` or the
    ///   barometer: on the first flight (GEPRC F405, 2026-12-01) the quad
    ///   hovered at 0.20..0.22 under the 0.27 that 0.9 x `THR_HOVER` 0.3
    ///   asked, and rotor wash pulled the height estimate down 1..4 m at
    ///   spool-up, so neither the thrust nor the climb path fired and the
    ///   no-take-off guard disarmed it in the air. The climb path reads an
    ///   upward speed only, so the wash's drop never fakes a take-off.
    ///   Without a vertical estimate nothing can tell the ground from the
    ///   air; the stick above the bottom is then a take-off, because losing
    ///   the torque in the air is the worse mistake.
    pub(crate) fn manual_takeoff_landing(
        &self,
        st: &core_types::State,
        climb: f32,
        at_min: bool,
        c: f32,
        hover: f32,
    ) -> (bool, bool) {
        let vertical = st.flags.vertical_valid;
        let rise = st.altitude_m() - self.landed_alt_m;
        let up = !at_min
            && (self.motion.lifting()
                || c >= 0.9 * hover
                || !vertical
                || climb > STILL_CLIMB_MPS
                || rise > TAKEOFF_RISE_M);
        (up, at_min && vertical && !self.in_motion())
    }

    /// Rotating or falling (PX4's land detector): not landed whatever the
    /// stick and the height estimate say.
    pub(crate) fn in_motion(&self) -> bool {
        self.motion.rotating() || self.motion.free_fall()
    }

    /// Whether rotor wash on the barometer is to be expected (HL1; the
    /// estimator's ground-effect dead zone, `set_ground_effect`): armed and
    /// on the ground (ArduPilot expects take-off from the arm on), in a
    /// thrust hop (its ramp up starts on the floor), in a commanded take-off
    /// (PX4: its take-off ramp), or with a landing descent commanded (PX4: a
    /// descent near the ground; ArduPilot: touchdown expected): Land, the
    /// failsafe's descent, Return's descent, a mission's Land. Read from
    /// the previous step's state, as the ground hint is.
    ///
    /// Since ADR-0036 (H3) also, as ArduPilot: armed and landed in any mode
    /// (a stick take-off is expected from the ground; the estimator holds
    /// the dead zone 10 s after it leaves), and a stick landing in AltHold
    /// or PositionHold: a descent asked for, slow (at most
    /// [`SLOW_DESCENT_MPS`] asked, or at most [`SLOW_DESCENT_MEASURED_MPS`]
    /// measured), within [`NEAR_GROUND_M`] of the height it was armed at.
    /// Deviation: ArduPilot also asks for slow horizontal motion; not here
    /// (the dead zone only holds a barometer that reads below the estimate).
    pub(crate) fn ground_effect_expected(&self) -> bool {
        if !self.mode.allows_armed() {
            return false;
        }
        let stick_landing = self.stick_landing
            && matches!(self.mode, FlightMode::AltHold | FlightMode::PositionHold);
        self.landed
            || self.hop.is_some()
            || self.takeoff_pending
            || self.takeoff_ramp.is_some()
            || self.landing_descent()
            || stick_landing
    }

    /// A landing descent is commanded (HL1): Land, the failsafe's descent,
    /// Return's descent, a mission's Land.
    pub(crate) fn landing_descent(&self) -> bool {
        match self.mode {
            FlightMode::Land => true,
            FlightMode::SafetyOverride => !self.fs_hold,
            FlightMode::ReturnToLaunch => self.nav.rtl_phase == RtlPhase::Descend,
            FlightMode::Mission => matches!(self.current_item(), Some(MissionItem::Land)),
            FlightMode::Disarmed
            | FlightMode::Manual
            | FlightMode::Stabilize
            | FlightMode::AltHold
            | FlightMode::PositionHold
            | FlightMode::Hold
            | FlightMode::Takeoff => false,
        }
    }

    /// The tilt limit in force near the ground (ADR-0036): PX4's
    /// [`LAND_TILT_MAX_RAD`] in a landing descent within [`NEAR_GROUND_M`]
    /// of the height it was armed at and through a commanded take-off's
    /// ramp; no limit (infinity) otherwise.
    pub(crate) fn tilt_cap_rad(&self) -> f32 {
        if (self.landing_descent() && self.near_ground) || self.takeoff_ramp.is_some() {
            LAND_TILT_MAX_RAD
        } else {
            f32::INFINITY
        }
    }

    /// A touchdown is suspected (ADR-0036, H1): with an automatic throttle,
    /// not landed, and a descent wanted with the vehicle still for
    /// [`LANDING_CONFIRM`] (the moment [`Self::update_landed`] starts taking
    /// the thrust away; PX4's ground contact, which holds its conditions
    /// 0.35 s). Read from the previous step, as the ground hint is.
    pub(crate) fn touchdown_suspected(&self, t: Timestamp) -> bool {
        !self.landed
            && !self.manual_throttle()
            && self.hop.is_none()
            && self
                .landing_since
                .is_some_and(|s| t >= s && t.duration_since(s) >= LANDING_CONFIRM)
    }

    /// The attitude target while a touchdown is suspected (ADR-0036, H1):
    /// level at the held heading, whatever the position loop or the sticks
    /// ask for, with the horizontal velocity integrators cleared and the
    /// position target moved to where the vehicle is, every step. PX4 at
    /// ground contact: an empty set point and its integrators reset;
    /// ArduPilot: its position target decays to the vehicle and its I term
    /// is held while it may be landed. If the vehicle turns out to be
    /// flying, control resumes from here: no old target to jump back to,
    /// no integrator to unwind.
    pub(crate) fn ground_contact_setpoint(&mut self, st: &core_types::State) -> AttitudeSetpoint {
        self.vel_ctrl.reset();
        self.stick_acc = StickAccelerationXy::new();
        self.tilt_sat = false;
        self.pos_sp_ne = [st.pos_ned_m.x, st.pos_ned_m.y];
        AttitudeSetpoint {
            att: attitude_from_euler(0.0, 0.0, self.yaw_sp),
            yaw_rate_ff_rps: 0.0,
        }
    }
}
