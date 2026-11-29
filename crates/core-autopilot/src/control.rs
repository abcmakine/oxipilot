// SPDX-License-Identifier: BSD-3-Clause
//! The control step: from the mode and the sticks to the attitude
//! setpoint and the motor outputs, the thrust hop's flight, the take-off
//! ramp and altitude hold.

use super::*;

impl Autopilot {
    pub(crate) fn control(&mut self, t: Timestamp, out: &mut Outputs) {
        let dt = self.config.dt_s();
        let st = out.state;
        // Everything below is normalised as in PX4 (ADR-0030): collective
        // 0..1 the motor command, torque 1 the normalised mixer's full
        // demand about an axis.
        let rp = (
            self.params.rate.rp_p,
            self.params.rate.rp_i,
            self.params.rate.rp_d,
        );
        let (yp, yi) = (self.params.rate.y_p, self.params.rate.y_i);
        self.att_ctrl.set_rate_gains(
            Vec3::new(rp.0, rp.0, yp),
            Vec3::new(rp.1, rp.1, yi),
            Vec3::new(rp.2, rp.2, 0.0),
        );
        self.att_ctrl.set_unallocated(self.last_unallocated);
        self.learn_hover(&st, dt);
        let hover = self.hover.get();
        let climb = st.climb_rate_mps();
        // PX4: the rate integrators are frozen while the vehicle is maybe
        // landed, which its land detector reads from a low thrust.
        let idle = motor_idle(&self.params);
        // PX4 reads the thrust set point, not what the mixer made of it.
        let c = self.last_collective_sp;
        let maybe_landed = if self.manual_throttle() || self.hop.is_some() {
            c <= idle + MAYBE_LANDED_MANUAL
        } else {
            c <= idle + MAYBE_LANDED_HOVER_SHARE * (hover - idle).max(0.0)
        };
        // A hop still on the ground holds it at zero (HL1).
        let hop_grounded = self.hop.is_some_and(|h| !h.airborne);
        // A suspected touchdown (ADR-0036) freezes it too, as PX4 freezes
        // it while maybe landed: on the floor a held attitude error winds it
        // up against the feet.
        let suspected = self.touchdown_suspected(t);
        // `LAUNCH_CTL` 1: landed with a manual throttle, the
        // integrator is held at zero (cleared every step), not frozen, while
        // P and D act on the sticks (DL351).
        let ground_hold = self.launch_control();
        if ground_hold {
            self.att_ctrl.clear_integrator();
        }
        self.att_ctrl
            .set_integrating(!maybe_landed && !hop_grounded && !suspected && !ground_hold);
        self.near_ground =
            st.flags.vertical_valid && st.altitude_m() - self.home_alt_m < NEAR_GROUND_M;
        self.below_arming =
            st.flags.vertical_valid && st.altitude_m() - self.home_alt_m < -BELOW_ARMING_M;
        // The IMU's ground cue (HL3) runs every armed step; the landing
        // descents read it in `update_landed`.
        if self.mode.allows_armed() {
            let clipped_now = self.accel_clip_t == Some(t);
            self.imu_ground.update(
                t,
                dt,
                libm::sqrtf(self.accel_mps2.norm_squared()),
                clipped_now,
                libm::sqrtf(st.gyro_rps.norm_squared()),
            );
        } else {
            self.imu_ground = ground::GroundCue::new();
            self.imu_probe = false;
        }
        let low_auto = c <= idle + MAYBE_LANDED_HOVER_SHARE * (hover - idle).max(0.0);
        self.low_thrust_s = if !self.landing_descent() || self.landed {
            0.0
        } else if low_auto {
            self.low_thrust_s + dt
        } else {
            (self.low_thrust_s - dt).max(0.0)
        };
        if !self.mode.allows_armed() {
            self.last_height_m = None;
        } else if st.flags.vertical_valid && st.altitude_m().is_finite() {
            self.last_height_m = Some(st.altitude_m() - self.home_alt_m);
        }
        self.stick_landing = false;
        let (collective, torque, control_mode) = match self.mode {
            FlightMode::Stabilize if self.hop.is_some() => {
                self.fly_hop(t, &st, hover, &mut out.events)
            }
            FlightMode::Manual
            | FlightMode::Stabilize
            | FlightMode::AltHold
            | FlightMode::PositionHold => {
                let yaw_rate_only = self.yaw_rate_only();
                if yaw_rate_only {
                    // No heading is held: the target follows the measured
                    // heading, so a mode that holds one starts from here.
                    self.yaw_sp = st.att.to_euler().z;
                }
                let sp = if self.mode == FlightMode::PositionHold {
                    self.position_attitude_setpoint(&st, dt, true)
                } else {
                    self.stick_attitude_setpoint(dt)
                };
                let sp = if suspected {
                    self.ground_contact_setpoint(&st)
                } else {
                    sp
                };
                let (collective, mode, wants_up, wants_down) = if self.manual_throttle() {
                    let thr = self.stick(RC_THROTTLE).map_or(0.0, |v| 0.5 * (v + 1.0));
                    let at_min = thr < THROTTLE_IDLE_MAX;
                    let c = if at_min {
                        0.0
                    } else if self.mode == FlightMode::Manual {
                        // Rate mode (as PX4 Acro): the stick is the thrust,
                        // whatever the attitude.
                        if thr.is_finite() { thr.max(0.0) } else { 0.0 }
                    } else {
                        tilt_compensate(thr, st.att)
                    };
                    let (up, down) = self.manual_takeoff_landing(&st, climb, at_min, c, hover);
                    self.manual_low_s = if at_min && !self.landed {
                        self.manual_low_s + dt
                    } else {
                        0.0
                    };
                    (
                        c,
                        if self.mode == FlightMode::Manual {
                            ControlMode::RateControl
                        } else {
                            ControlMode::AttitudeControl
                        },
                        up,
                        down,
                    )
                } else {
                    self.manual_low_s = 0.0;
                    let v_sp = self.althold_climb_setpoint(st.altitude_m());
                    let v_sp = self.compliance.limit_climb(&self.fence_input, v_sp);
                    let asked = v_sp;
                    self.stick_landing = self.near_ground
                        && asked < 0.0
                        && (asked >= -SLOW_DESCENT_MPS || climb.abs() <= SLOW_DESCENT_MEASURED_MPS);
                    let v_sp = self.takeoff_ramp_limit(v_sp, dt);
                    let a = self.climb_ctrl.update(v_sp, climb, dt, self.last_sat);
                    let c = tilt_compensate(hover * (1.0 + a / GRAVITY_MPS2), st.att);
                    let m = if self.mode == FlightMode::PositionHold {
                        ControlMode::PositionControl
                    } else {
                        ControlMode::VelocityControl
                    };
                    (
                        c,
                        m,
                        asked > 0.3 || self.takeoff_pending,
                        asked < -0.3 && self.takeoff_ramp.is_none(),
                    )
                };
                self.update_landed(t, climb, wants_up, wants_down);
                if self.manual_throttle() && !self.landed && self.manual_low_s >= MANUAL_LOW_LAND_S
                {
                    // PX4's minimum-thrust path: the stick at the bottom
                    // this long is on the ground, also without a height
                    // estimate (a bench or baro-less vehicle) or with a noisy
                    // one; a measured fall is not.
                    // A NaN vertical speed with an estimate counts as a fall.
                    let falling = st.flags.vertical_valid
                        && (climb.is_nan() || climb.abs() >= MANUAL_LOW_LAND_MAX_CLIMB_MPS);
                    if !falling {
                        self.landed = true;
                        self.landing_since = None;
                        self.touchdown = 1.0;
                        self.manual_low_s = 0.0;
                        self.att_ctrl.clear_integrator();
                    }
                }
                if !self.landed {
                    // Off the ground: the take-off command is done.
                    self.takeoff_pending = false;
                }
                if self.landed
                    && self.manual_throttle()
                    && self
                        .stick(RC_THROTTLE)
                        .is_none_or(|v| 0.5 * (v + 1.0) < THROTTLE_IDLE_MAX)
                {
                    // Idling on the ground: the take-off reference follows
                    // the height estimate (baro drift is not a climb).
                    self.landed_alt_m = st.altitude_m();
                }
                // On the ground with an automatic throttle the motors idle
                // whatever the climb controller asks for. With a manual
                // throttle only the stick at the bottom is idle: the
                // thrust in newtons says nothing before the gain is learned.
                let low = if self.manual_throttle() {
                    collective <= 0.0
                } else {
                    collective < 0.6 * hover || self.landed
                };
                self.update_idle_disarm(
                    t,
                    low,
                    params::seconds(self.params.arming.disarm_idle_s),
                    &mut out.events,
                );
                // Bench profile (props off): the sticks still move the
                // motors on the ground, so their response can be checked
                // at any throttle. Nothing flies, so nothing can tip over.
                let bench = self.config.compliance.bench_profile;
                let mut collective = collective;
                // On the ground with the thrust at idle: no moment, the
                // controller settled (the rate integrator would wind up
                // against the ground). In AltHold, if there is no takeoff
                // request, the motors idle. With a manual throttle above
                // the bottom the rate loop runs; its integrator is frozen
                // while maybe landed (ADR-0030).
                if self.landed && !self.manual_throttle() {
                    collective = 0.0;
                }
                // With `LAUNCH_CTL` 1 and a manual throttle the rate
                // loop runs at the bottom of the stick too (P and D, the
                // integrator held at zero): a stick leans the vehicle on its
                // feet, centred nothing is asked and the motors idle.
                let idle_on_ground =
                    self.landed && !bench && collective <= 0.0 && !self.launch_control();
                if self.landed {
                    if idle_on_ground {
                        self.hold_idle(st.gyro_rps, st.att);
                    } else if !bench {
                        // The heading to hold is where the vehicle points
                        // when it leaves the ground (ArduPilot resets its
                        // yaw target while landed for the same reason).
                        self.yaw_sp = st.att.to_euler().z;
                    }
                    self.climb_ctrl.reset();
                    self.vel_ctrl.reset();
                    self.stick_acc = StickAccelerationXy::new();
                    self.alt_sp = st.altitude_m();
                    self.pos_sp_ne = [st.pos_ned_m.x, st.pos_ned_m.y];
                }
                if idle_on_ground {
                    (collective, Vec3::ZERO, mode)
                } else if self.mode == FlightMode::Manual {
                    // Rate mode: the sticks command body rates; nothing
                    // levels the vehicle.
                    let rate = self.params.manual.rate_dps.to_radians();
                    let yaw_rate = self.params.manual.yaw_rate_dps.to_radians();
                    let e = self.params.manual.expo;
                    let ey = self.params.manual.expo_y;
                    let s = |axis| self.stick(axis).unwrap_or(0.0);
                    let w_sp = Vec3::new(
                        expo(s(RC_ROLL), e) * rate,
                        -expo(s(RC_PITCH), e) * rate,
                        expo(s(RC_YAW), ey) * yaw_rate,
                    );
                    let tq = self.att_ctrl.update_rate(st.gyro_rps, w_sp);
                    (collective, tq, mode)
                } else if yaw_rate_only {
                    // Betaflight angle mode: the yaw stick is a yaw rate;
                    // centred, the yaw rate is only damped.
                    let tq = self.att_ctrl.update_yaw_rate(st.att, st.gyro_rps, &sp);
                    (collective, tq, mode)
                } else {
                    let tq = self.att_ctrl.update(st.att, st.gyro_rps, &sp);
                    (collective, tq, mode)
                }
            }
            FlightMode::ReturnToLaunch => {
                // Landing is requested only in the landing phase. If Return is
                // selected while on the ground, the vehicle stays on the ground and disarms (home is here anyway).
                let descending = self.rtl_phase == RtlPhase::Descend;
                self.update_landed(t, climb, false, descending);
                if self.landed {
                    self.hold_idle(st.gyro_rps, st.att);
                    self.update_idle_disarm(t, true, FAILSAFE_DISARM_AFTER, &mut out.events);
                    (0.0, Vec3::ZERO, ControlMode::PositionControl)
                } else {
                    self.advance_return(t, &st);
                    let sticks = self.return_nudge(t);
                    let sp = self.position_attitude_setpoint(&st, dt, sticks);
                    let sp = if suspected {
                        self.ground_contact_setpoint(&st)
                    } else {
                        sp
                    };
                    let tq = self.att_ctrl.update(st.att, st.gyro_rps, &sp);
                    let v_sp = if descending {
                        -self.land_descent_mps(&st)
                    } else {
                        let v = ALT_P * (self.alt_sp - st.altitude_m());
                        let v = if v.is_finite() {
                            v.clamp(-ALT_HOLD_MAX_MPS, self.params.rtl.climb_vel_mps)
                        } else {
                            0.0
                        };
                        self.compliance.limit_climb(&self.fence_input, v)
                    };
                    let a = self.climb_ctrl.update(v_sp, climb, dt, self.last_sat);
                    let collective = tilt_compensate(hover * (1.0 + a / GRAVITY_MPS2), st.att);
                    (collective, tq, ControlMode::PositionControl)
                }
            }
            FlightMode::Mission => {
                let item = self.current_item();
                let landing = matches!(item, Some(MissionItem::Land));
                let taking_off = matches!(item, Some(MissionItem::Takeoff { .. }));
                self.update_landed(t, climb, taking_off, landing);
                if self.landed {
                    self.hold_idle(st.gyro_rps, st.att);
                    let after = params::seconds(self.params.arming.disarm_idle_s)
                        .min(Duration::from_millis(1000));
                    self.update_idle_disarm(t, true, after, &mut out.events);
                    (0.0, Vec3::ZERO, ControlMode::PositionControl)
                } else {
                    self.advance_mission(t, &st, &mut out.events);
                    let sp = self.position_attitude_setpoint(&st, dt, false);
                    let sp = if suspected {
                        self.ground_contact_setpoint(&st)
                    } else {
                        sp
                    };
                    let tq = self.att_ctrl.update(st.att, st.gyro_rps, &sp);
                    let v_sp = if landing {
                        -self.land_descent_mps(&st)
                    } else {
                        let v = ALT_P * (self.alt_sp - st.altitude_m());
                        let v = if v.is_finite() {
                            v.clamp(-ALT_HOLD_MAX_MPS, self.params.rtl.climb_vel_mps)
                        } else {
                            0.0
                        };
                        self.compliance.limit_climb(&self.fence_input, v)
                    };
                    let a = self.climb_ctrl.update(v_sp, climb, dt, self.last_sat);
                    let collective = tilt_compensate(hover * (1.0 + a / GRAVITY_MPS2), st.att);
                    (collective, tq, ControlMode::PositionControl)
                }
            }
            FlightMode::SafetyOverride | FlightMode::Land => {
                // One landing for the failsafe and for Land (the operator's
                // "land here"); Land has no hold phase and lets the sticks
                // nudge it while RC is there.
                // No landing is requested in the Hold phase; it is requested in the action (Land/Descend).
                // Without a vertical estimate the climb rate means nothing:
                // "still" would be read as "on the ground" in the air and
                // the motors cut. Landing is then not detected from it; the
                // blind descent below ends it (ADR-0036, H4). Nor with a
                // silent IMU: the climb rate is then the last one predicted.
                let down = !self.fs_hold && st.flags.vertical_valid && !self.imu_lost;
                self.update_landed(t, climb, false, down);
                let blind = !(st.flags.supports_attitude_control() && st.flags.vertical_valid);
                if !blind {
                    // A vertical estimate (back): the closed-loop descent
                    // and its touchdown detection; a blind descent stops.
                    self.blind = None;
                }
                if self.landed {
                    // Touched down: moment is cut, motors drop to idle.
                    self.hold_idle(st.gyro_rps, st.att);
                    self.update_idle_disarm(t, true, FAILSAFE_DISARM_AFTER, &mut out.events);
                    (0.0, Vec3::ZERO, ControlMode::VelocityControl)
                } else if blind {
                    // No height (or no attitude): neither a descent rate
                    // nor a touchdown can be known from a height. The blind
                    // descent (ADR-0036, H4, `blind.rs`): a gentle sink
                    // thrust until the IMU shows the ground (an impact or a
                    // settled 1 g, confirmed by a thrust probe the floor
                    // answers and the air does not) or a time bound from
                    // the last known height passes; then idle. Level with
                    // an attitude (it would otherwise keep the tilt it had
                    // and drift away); rate damping alone without one.
                    let target = self.params.failsafe.descent_vel_mps;
                    let bound = blind::bound_s(self.last_height_m, target);
                    let d = self
                        .blind
                        .get_or_insert_with(|| blind::BlindDescent::new(t, bound));
                    let a = self.accel_mps2;
                    let clipped_now = self.accel_clip_t == Some(t);
                    // A silent IMU measures nothing: its last readings are
                    // not ground cues, nor a sink speed.
                    let (force, rate, sink) = if self.imu_lost {
                        (f32::NAN, f32::NAN, f32::NAN)
                    } else {
                        (
                            libm::sqrtf(a.norm_squared()),
                            libm::sqrtf(st.gyro_rps.norm_squared()),
                            st.vel_ned_mps.z,
                        )
                    };
                    let level = match d.step(
                        t,
                        dt,
                        hover,
                        idle,
                        force,
                        clipped_now && !self.imu_lost,
                        rate,
                        sink,
                        target,
                    ) {
                        blind::Step::Fly(v) => Some(v),
                        blind::Step::Landed => {
                            // The floor carries it: landed, idle, and the
                            // failsafe's disarm 1 s later.
                            self.landed = true;
                            self.landed_by_imu = true;
                            self.att_ctrl.clear_integrator();
                            self.landing_since = None;
                            None
                        }
                        blind::Step::Done => {
                            self.blind = None;
                            self.set_mode(t, FlightMode::Disarmed, &mut out.events);
                            None
                        }
                    };
                    match level {
                        None => {
                            self.hold_idle(st.gyro_rps, st.att);
                            (0.0, Vec3::ZERO, ControlMode::AttitudeControl)
                        }
                        Some(level) if st.flags.supports_attitude_control() => {
                            let sp = AttitudeSetpoint {
                                att: attitude_from_euler(0.0, 0.0, self.yaw_sp),
                                yaw_rate_ff_rps: 0.0,
                            };
                            let tq = self.att_ctrl.update(st.att, st.gyro_rps, &sp);
                            (
                                tilt_compensate(level, st.att),
                                tq,
                                ControlMode::AttitudeControl,
                            )
                        }
                        Some(level) => {
                            let tq = self.att_ctrl.update_rate(st.gyro_rps, Vec3::ZERO);
                            (level, tq, ControlMode::RateControl)
                        }
                    }
                } else {
                    let nudge = (self.mode == FlightMode::Land && self.rc_ok(t))
                        || self.forced_landing_nudge(t);
                    let sp = if st.flags.supports_position_control() && !self.level_landing {
                        self.position_attitude_setpoint(&st, dt, nudge)
                    } else if nudge {
                        // Level with the sticks centred; the pilot may tilt
                        // it as in Stabilize.
                        self.stick_attitude_setpoint(dt)
                    } else {
                        AttitudeSetpoint {
                            att: attitude_from_euler(0.0, 0.0, self.yaw_sp),
                            yaw_rate_ff_rps: 0.0,
                        }
                    };
                    let sp = if suspected {
                        self.ground_contact_setpoint(&st)
                    } else {
                        sp
                    };
                    let tq = self.att_ctrl.update(st.att, st.gyro_rps, &sp);
                    let v_sp = if self.fs_hold {
                        let v = ALT_P * (self.alt_sp - st.altitude_m());
                        if v.is_finite() {
                            v.clamp(-ALT_HOLD_MAX_MPS, ALT_HOLD_MAX_MPS)
                        } else {
                            0.0
                        }
                    } else {
                        -self.land_descent_mps(&st)
                    };
                    let a = self.climb_ctrl.update(v_sp, climb, dt, self.last_sat);
                    let collective = tilt_compensate(hover * (1.0 + a / GRAVITY_MPS2), st.att);
                    (collective, tq, ControlMode::VelocityControl)
                }
            }
            _ => {
                // Disarmed (or a mode unreachable in this version): safe output.
                self.takeoff_ramp = None;
                self.att_ctrl.reset(st.gyro_rps);
                self.last_unallocated = Vec3::ZERO;
                self.last_collective = 0.0;
                self.last_collective_sp = 0.0;
                self.climb_ctrl.reset();
                self.yaw_sp = st.att.to_euler().z;
                self.last_sat = SaturationFlags::default();
                self.last_actuators = self.config.vehicle.safe_state();
                out.actuators = self.last_actuators;
                out.control_mode = ControlMode::Passthrough;
                return;
            }
        };

        // While armed, the control logic may have switched to disarm (landing detection).
        if !self.mode.allows_armed() {
            self.last_actuators = self.config.vehicle.safe_state();
            out.actuators = self.last_actuators;
            out.control_mode = ControlMode::Passthrough;
            return;
        }

        // A suspected touchdown lowers the thrust before it is believed.
        // Not with a manual throttle: the pilot's hand is the thrust.
        let collective = if self.manual_throttle() {
            collective
        } else {
            collective * self.touchdown
        };
        // A silent IMU: the gyro reading is the last one, not the vehicle's
        // rate, and a rate loop on it would hold one torque for ever. No
        // torque, and the loop starts from nothing on the first sample that
        // comes back (this runs on that step too: its filter and derivative
        // take the new reading as their start, not as a jump from the old).
        let torque = if self.imu_lost {
            self.att_ctrl.reset(st.gyro_rps);
            Vec3::ZERO
        } else {
            torque
        };
        let Ok(mixer) = &self.mixer else {
            // Not reachable: no mixer refuses arming. Stop, do not guess.
            self.last_actuators = self.config.vehicle.safe_state();
            out.actuators = self.last_actuators;
            out.control_mode = ControlMode::Passthrough;
            return;
        };
        // A suspected touchdown (ADR-0036): no airmode, so the torque comes
        // down with the thrust instead of raising the motors on one side
        // against the floor (ArduPilot's throttle mix at its minimum in a
        // landing descent; PX4's `MC_AIRMODE` default 0). Landed, airmode
        // is off too unless `LAUNCH_CTL` keeps it (DL351):
        // only in the air does the thrust rise for the torques.
        let airmode = if suspected || (self.landed && !self.params.allocation.launch_ctl) {
            Airmode::Off
        } else {
            Airmode::from_code(self.params.allocation.airmode).unwrap_or_default()
        };
        let bench = self.config.compliance.bench_profile;
        // A thrust hop is not under the bench profile's motor cap (owner,
        // 2026-11-19: 30 % and then 50 % did not lift the first vehicle;
        // the limit of a hop is the ceiling the operator commands). Its
        // outputs are what the allocation chose, with the full torque
        // authority; the cap's squeeze below is for every other mode.
        let hop_free = bench && self.hop.is_some();
        // Into the mixer's units: the collective over all motors, each
        // torque axis by PX4's normalisation; the actuator values are the
        // motor commands (PX4's default linear thrust model,
        // `THR_MDL_FAC` 0).
        #[allow(clippy::cast_precision_loss, reason = "at most 8 motors")]
        let n = self.unit.motors() as f32;
        let a = self.authority;
        let demand = Wrench {
            force_n: Vec3::new(0.0, 0.0, -collective * n),
            torque_nm: Vec3::new(torque.x * a.x, torque.y * a.y, torque.z * a.z),
        };
        let r = mixer.allocate(&demand, &Limits::uniform(idle, 1.0), airmode);
        let mut act = ActuatorSet::disarmed();
        for (i, v) in r.value.iter().enumerate().take(mixer.actuators()) {
            act.set_motor(i, *v);
        }
        act.saturation = r.saturation;
        act.sanitize();
        if act.saturation.any_torque() {
            out.events.push(t, Event::ActuatorSaturated);
        }
        self.last_sat = act.saturation;
        let u = r.unallocated.torque_nm;
        let per = |v: f32, k: f32| if k > 0.0 { v / k } else { 0.0 };
        self.last_unallocated = Vec3::new(per(u.x, a.x), per(u.y, a.y), per(u.z, a.z));
        self.last_collective = if n > 0.0 {
            -r.achieved.force_n.z / n
        } else {
            0.0
        };
        self.last_collective_sp = if collective.is_finite() {
            collective
        } else {
            0.0
        };
        if bench && !hop_free {
            for m in &mut act.motors {
                *m = bench_scale(*m);
            }
        }
        self.last_actuators = act;
        out.actuators = act;
        out.actuators.sanitize();
        out.control_mode = control_mode;
        out.demanded_wrench = Wrench {
            force_n: Vec3::new(0.0, 0.0, -collective),
            torque_nm: torque,
        };
        // What the rate loop ran on this step (zero when it did not run:
        // the idle paths reset the controller).
        out.rate_sp_rps = self.att_ctrl.rate_setpoint_rps();
    }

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
            l => l,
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

    /// Stabilize and AltHold: the yaw is a rate only and no heading is held
    /// (as PX4, DL70). Every other mode holds its heading.
    pub(crate) fn yaw_rate_only(&self) -> bool {
        matches!(self.mode, FlightMode::Stabilize | FlightMode::AltHold)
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
        let cruise = self.mode == FlightMode::ReturnToLaunch && self.rtl_phase == RtlPhase::Return;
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
            if n > POS_HOLD_MAX_MPS && n.is_finite() {
                [v[0] * POS_HOLD_MAX_MPS / n, v[1] * POS_HOLD_MAX_MPS / n]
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
        let (roll, pitch, sat) = tilt_from_accel(a, yaw, GRAVITY_MPS2, tilt_max);
        self.tilt_sat = sat;
        AttitudeSetpoint {
            att: attitude_from_euler(roll, pitch, self.yaw_sp),
            yaw_rate_ff_rps: yaw_rate,
        }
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
}
