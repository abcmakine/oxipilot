// SPDX-License-Identifier: BSD-3-Clause
//! The multirotor's flight paths inside the mode dispatch of `control`:
//! the stick and position attitude set points (thrust vector tilt),
//! the AltHold climb set point, the take-off ramp, the thrust hop's
//! flight, the Land descent rate and launch control on the ground.

use crate::*;

impl Autopilot {
    /// One step of a thrust hop (Stabilize with `self.hop`): the level
    /// motor command of the profile as a collective thrust (every motor at
    /// that command when level; no tilt compensation, so a tilted vehicle
    /// gets no more thrust), the attitude held level with the yaw rate at
    /// zero. The rate loop is the same PID as every mode's (ADR-0030), its
    /// integrator held at zero until the level says the vehicle left the
    /// ground, and frozen at idle as PX4 freezes it while maybe landed. The
    /// sticks are not read. The hold's end ends the hop ([`Self::end_hop`]:
    /// Land, or the ramp down); the end of a ramp down disarms.
    pub(crate) fn fly_hop(
        &mut self,
        t: Timestamp,
        st: &core_types::State,
        hover: f32,
        events: &mut EventQueue,
    ) -> (f32, Vec3, ControlMode) {
        let Some(h) = self.hop else {
            return (0.0, Vec3::ZERO, ControlMode::AttitudeControl);
        };
        let level = match h.level(t) {
            hop::Level::HoldOver => {
                self.end_hop(t, HopEnd::Completed, events);
                // Handed to Land (no hop left): it flies from the next
                // step, this one keeps the level.
                self.hop
                    .map_or(hop::Level::Fly(h.ceiling()), |h| h.level(t))
            }
            l @ (hop::Level::Fly(_) | hop::Level::Done) => l,
        };
        let hop::Level::Fly(level) = level else {
            // The ramp down reached idle.
            self.set_mode(t, FlightMode::Disarmed, events);
            return (0.0, Vec3::ZERO, ControlMode::AttitudeControl);
        };
        // Every motor at `level` when level: the collective is the motor
        // command (ADR-0030).
        let collective = level;
        if let Some(h) = self.hop.as_mut()
            && !h.airborne
            && collective >= HOP_AIRBORNE_HOVER_FRACTION * hover
        {
            h.airborne = true;
            self.landed = false;
            self.landed_by_imu = false;
        }
        let torque = if st.flags.supports_attitude_control() {
            self.yaw_sp = st.att.to_euler().z;
            let sp = AttitudeSetpoint {
                att: attitude_from_euler(0.0, 0.0, self.yaw_sp),
                yaw_rate_ff_rps: 0.0,
            };
            self.att_ctrl.update_yaw_rate(st.att, st.gyro_rps, &sp)
        } else {
            self.att_ctrl.update_rate(st.gyro_rps, Vec3::ZERO)
        };
        (
            if collective.is_finite() {
                collective
            } else {
                0.0
            },
            torque,
            ControlMode::AttitudeControl,
        )
    }

    /// PX4's take-off ramp (`TakeoffHandling`): after a take-off command the
    /// upward climb set point is limited to a value that ramps over
    /// [`TAKEOFF_RAMP_S`] from the one at which the climb controller asks
    /// for no thrust at all (`-g / k_p`) to the climb asked for, so the
    /// thrust rises smoothly from zero instead of stepping to hover; the
    /// climb integrator is held at zero meanwhile.
    pub(crate) fn takeoff_ramp_limit(&mut self, v_sp: f32, dt: f32) -> f32 {
        let Some(p) = self.takeoff_ramp else {
            return v_sp;
        };
        let init = -GRAVITY_MPS2 / self.climb_ctrl.kp();
        // Deviation from PX4, which resets the climb integrator only before
        // the ramp: here the ramp ends at the climb a short take-off asks
        // for (0.3 m: 0.4 m/s), not at PX4's 1.5 m/s take-off speed, and an
        // integrator wound down over the ramp's 3 s then kept the nano on
        // the ground for seconds more. It is held at zero through the ramp.
        self.climb_ctrl.reset();
        let p = (p + dt / TAKEOFF_RAMP_S).min(1.0);
        self.takeoff_ramp = (p < 1.0).then_some(p);
        v_sp.min(init + p * (v_sp - init))
    }

    pub(crate) fn hold_idle(&mut self, gyro: Vec3, att: core_types::Quat) {
        self.att_ctrl.reset(gyro);
        self.yaw_sp = att.to_euler().z;
    }

    /// Attitude target from the RC sticks (shared by Stabilize and AltHold).
    pub(crate) fn stick_attitude_setpoint(&mut self, dt: f32) -> AttitudeSetpoint {
        let tilt_max = self
            .params
            .stabilize
            .tilt_max_deg
            .to_radians()
            .min(self.tilt_cap_rad());
        let roll = self.stick(RC_ROLL).unwrap_or(0.0) * tilt_max;
        let pitch = -self.stick(RC_PITCH).unwrap_or(0.0) * tilt_max;
        let yaw_rate =
            self.stick(RC_YAW).unwrap_or(0.0) * self.params.stabilize.yaw_rate_dps.to_radians();
        self.yaw_sp = wrap_pi(self.yaw_sp + yaw_rate * dt);
        AttitudeSetpoint {
            att: attitude_from_euler(roll, pitch, self.yaw_sp),
            yaw_rate_ff_rps: yaw_rate,
        }
    }

    /// PositionHold attitude target: position → speed → acceleration → tilt.
    ///
    /// If `sticks` is set and the roll/pitch sticks are outside the dead zone, they
    /// command an acceleration in the yaw frame that settles at `POS_VEL_MAX`
    /// (PX4's acceleration-based stick, `StickAccelerationXy`); the position
    /// target follows the vehicle. Released, it brakes within `POS_ACC_HOR`,
    /// `POS_JERK_MAX` and the tilt limit and holds where it stops.
    /// `sticks == false` (failsafe) only holds the target.
    pub(crate) fn position_attitude_setpoint(
        &mut self,
        st: &core_types::State,
        dt: f32,
        sticks: bool,
    ) -> AttitudeSetpoint {
        let yaw_rate = if sticks {
            self.stick(RC_YAW).unwrap_or(0.0) * self.params.stabilize.yaw_rate_dps.to_radians()
        } else {
            0.0
        };
        self.yaw_sp = wrap_pi(self.yaw_sp + yaw_rate * dt);
        let pos = [st.pos_ned_m.x, st.pos_ned_m.y];
        let vel = [st.vel_ned_mps.x, st.vel_ned_mps.y];
        let (sr, sp) = if sticks {
            (
                self.stick(RC_ROLL).unwrap_or(0.0),
                self.stick(RC_PITCH).unwrap_or(0.0),
            )
        } else {
            (0.0, 0.0)
        };
        let yaw = st.att.to_euler().z;
        let stick = sr.abs() > ALT_DEADBAND || sp.abs() > ALT_DEADBAND;
        // A forced Return's cruise keeps its target (home); the stick only
        // adds a sideways speed (ADR-0035 amendment).
        let cruise =
            self.mode == FlightMode::ReturnToLaunch && self.nav.rtl_phase == RtlPhase::Return;
        // Stick: forward = pitch stick up, right = roll stick right.
        let stick_ne = {
            let (fwd, right) = if stick { (sp, sr) } else { (0.0, 0.0) };
            let (s, c) = (libm::sinf(yaw), libm::cosf(yaw));
            [c * fwd - s * right, s * fwd + c * right]
        };
        let v_max = self.params.position.vel_max_mps;
        let stick_v = [stick_ne[0] * v_max, stick_ne[1] * v_max];
        let tilt_max = self
            .params
            .position
            .tilt_max_deg
            .to_radians()
            .min(self.tilt_cap_rad());
        // The stick shapes a velocity set point (DL122) while it is out and
        // while the vehicle brakes after it; then the position is held
        // where the set point reached zero.
        let shaping = sticks && !cruise && (stick || self.stick_acc.moving());
        let mut accel_ff = [0.0f32; 2];
        let v_sp = if shaping {
            if !self.stick_acc.moving() {
                // From a hold: start from the velocity flown.
                self.stick_acc.reset(vel);
            }
            let lim = StickLimits {
                vel_max_mps: v_max,
                accel_mps2: self.params.position.acc_hor_mps2,
                jerk_mps3: self.params.position.jerk_max_mps3,
                accel_tilt_mps2: GRAVITY_MPS2 * libm::tanf(tilt_max),
            };
            self.stick_acc.update(stick_ne, &lim, dt);
            self.pos_sp_ne = pos;
            if self.fence_forced && stick {
                // Released, it brakes and holds where it stops: the
                // position loop never pulls it back out (ADR-0035).
                self.brake_to_stop = true;
            }
            accel_ff = self.stick_acc.acceleration();
            self.stick_acc.velocity()
        } else {
            self.stick_acc = StickAccelerationXy::new();
            if self.brake_to_stop {
                // Braking: the target rides with the vehicle (speed target
                // zero) until it is slow; that point is where it lands.
                if libm::sqrtf(vel[0] * vel[0] + vel[1] * vel[1]) > BRAKE_DONE_MPS {
                    self.pos_sp_ne = pos;
                } else {
                    self.brake_to_stop = false;
                }
            }
            let v = [
                POS_P * (self.pos_sp_ne[0] - pos[0]),
                POS_P * (self.pos_sp_ne[1] - pos[1]),
            ];
            let n = libm::sqrtf(v[0] * v[0] + v[1] * v[1]);
            // Hold flies a reposition at the speed it asked for, if
            // slower (ADR-0057 NP4); a mission at its cruise speed.
            let cruise = self.nav.triplet.current.cruise_mps;
            let v_lim = if self.mode == FlightMode::Mission {
                self.mission_speed_limit(n / POS_P, vel, dt)
            } else if self.mode == FlightMode::Hold && cruise > 0.0 {
                cruise.min(POS_HOLD_MAX_MPS)
            } else {
                POS_HOLD_MAX_MPS
            };
            if self.mode != FlightMode::Mission {
                self.mis_speed_lim_mps = libm::sqrtf(vel[0] * vel[0] + vel[1] * vel[1]);
            }
            if n > v_lim && n.is_finite() {
                [v[0] * v_lim / n, v[1] * v_lim / n]
            } else if n.is_finite() {
                v
            } else {
                [0.0; 2]
            }
        };
        let v_sp = if stick && cruise {
            let side = self.compliance.sideways_only_ne(&self.fence_input, stick_v);
            [v_sp[0] + side[0], v_sp[1] + side[1]]
        } else {
            v_sp
        };
        // Geofence: the outward speed is capped so the vehicle stops inside
        // (beyond the boundary it drives it back in). Not in the fence's
        // own forced landing: that lands where it stopped, outside
        // (ADR-0035). A stick during a forced action may not take the
        // vehicle further out, wherever it is.
        let v_sp = if self.fence_forced && stick {
            self.compliance.limit_outward_ne(&self.fence_input, v_sp)
        } else if self.fence_forced && self.mode == FlightMode::SafetyOverride {
            v_sp
        } else {
            self.compliance.limit_velocity_ne(
                &self.fence_input,
                v_sp,
                self.params.position.acc_hor_mps2,
                self.params.position.jerk_max_mps3,
            )
        };
        if shaping {
            // A limit applied to the set point is the shaping's state too,
            // its push into the limit removed (as PX4's collision
            // prevention acts inside its stick shaping).
            self.stick_acc.limit_velocity(v_sp);
            accel_ff = self.stick_acc.acceleration();
        }
        let a = self.vel_ctrl.update(v_sp, vel, dt, self.tilt_sat);
        let a = [a[0] + accel_ff[0], a[1] + accel_ff[1]];
        // The acceleration residual port, north and east (ADR-0054).
        #[cfg(feature = "nn")]
        let a = self.nn.accel_ne().map_or(a, |r| [a[0] + r[0], a[1] + r[1]]);
        let (roll, pitch, sat) = tilt_from_accel(a, yaw, GRAVITY_MPS2, tilt_max);
        self.tilt_sat = sat;
        AttitudeSetpoint {
            att: attitude_from_euler(roll, pitch, self.yaw_sp),
            yaw_rate_ff_rps: yaw_rate,
        }
    }

    /// Mission: the horizontal speed limit `dist_m` from the target
    /// (PX4's cruise with its acceleration limits): the leg's cruise speed
    /// (a `DO_CHANGE_SPEED`'s, else `MIS_VEL_CRUISE`) under `POS_VEL_MAX`,
    /// reached at `POS_ACC_HOR` and shed at it to stop on the target.
    fn mission_speed_limit(&mut self, dist_m: f32, vel: [f32; 2], dt: f32) -> f32 {
        let p = &self.params.position;
        let asked = self.nav.triplet.current.cruise_mps;
        let cruise = if asked > 0.0 { asked } else { p.cruise_mps };
        let acc = p.acc_hor_mps2;
        let brake = libm::sqrtf(2.0 * acc * dist_m.max(0.0));
        let target = cruise.min(p.vel_max_mps).min(brake);
        // Up at the acceleration, from at least the speed flown; down at
        // once (the braking curve already sheds it at the acceleration).
        let flown = libm::sqrtf(vel[0] * vel[0] + vel[1] * vel[1]);
        let up = self.mis_speed_lim_mps.max(flown.min(target)) + acc * dt.max(0.0);
        let lim = target.min(up).max(0.0);
        self.mis_speed_lim_mps = if lim.is_finite() { lim } else { 0.0 };
        // Never under the hold speed's reach of a close target: the
        // position loop settles it.
        self.mis_speed_lim_mps.max(POS_P * dist_m.min(0.5))
    }

    /// AltHold vertical-speed target (up positive), m/s.
    ///
    /// While the throttle stick is in the dead zone, altitude is held (P loop); outside it,
    /// the stick gives speed and the altitude target follows the current altitude, so the vehicle
    /// is held where the stick was released.
    pub(crate) fn althold_climb_setpoint(&mut self, alt_m: f32) -> f32 {
        let s = self.stick(RC_THROTTLE).unwrap_or(0.0);
        if s.abs() <= ALT_DEADBAND {
            let v = ALT_P * (self.alt_sp - alt_m);
            if v.is_finite() {
                v.clamp(-ALT_HOLD_MAX_MPS, ALT_HOLD_MAX_MPS)
            } else {
                0.0
            }
        } else {
            self.alt_sp = alt_m;
            let k = (s.abs() - ALT_DEADBAND) / (1.0 - ALT_DEADBAND);
            if s > 0.0 {
                k * self.params.altitude.vel_up_mps
            } else {
                -k * self.params.altitude.vel_down_mps
            }
        }
    }

    /// The descent rate of an automatic landing (Return, Land, the
    /// failsafe's descent, a mission's Land), m/s, positive down, as PX4's
    /// landing stage: `ALT_VEL_DOWN` above `LAND_SLOW_ALT`, `FS_DESCENT_VEL`
    /// below `LAND_FINAL_ALT`, linear in the height above home between them.
    /// `LAND_SLOW_ALT` is read as at least `LAND_FINAL_ALT`. A height that
    /// is not a number gives the landing rate (the slow side). PX4's third
    /// band: with a valid downward range sample (`range.rs`) at most
    /// `LAND_CRAWL_ALT` above the ground, `LAND_CRAWL_VEL` (never faster
    /// than the landing rate); without one the landing rate to the ground.
    pub(crate) fn land_descent_mps(&self, st: &core_types::State) -> f32 {
        let slow = self.params.failsafe.descent_vel_mps;
        let landing = &self.params.landing;
        if self
            .ground_range_m()
            .is_some_and(|h| h <= landing.crawl_alt_m)
        {
            return slow.min(landing.crawl_vel_mps);
        }
        let fast = self.params.altitude.vel_down_mps;
        let low = self.params.landing.final_alt_m;
        let high = self.params.landing.slow_alt_m.max(low);
        let h = st.altitude_m() - self.nav.home_alt_m;
        if !h.is_finite() || h <= low {
            slow
        } else if h >= high {
            fast
        } else {
            slow + (fast - slow) * (h - low) / (high - low)
        }
    }

    /// `LAUNCH_CTL` applies: landed with a manual throttle and no
    /// thrust hop. The rate integrator is held at zero, P and D act on the
    /// sticks and airmode stays on (DL351).
    pub(crate) fn launch_control(&self) -> bool {
        self.landed
            && self.manual_throttle()
            && self.hop.is_none()
            && self.params.allocation.launch_ctl
    }
}
