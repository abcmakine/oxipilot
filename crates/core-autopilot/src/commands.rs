// SPDX-License-Identifier: BSD-3-Clause
//! Calibration progress, parameter updates and command handling.

use super::*;

impl Autopilot {
    /// Acts on what a sample did to the accelerometer calibration: a
    /// measured side is reported; the end writes `ACC_OFF_*` and
    /// `ACC_SCALE_*` (in effect at once, stored by the next save).
    pub(crate) fn accel_cal_progress(
        &mut self,
        t: Timestamp,
        p: accel_cal::Progress,
        events: &mut EventQueue,
    ) {
        use accel_cal::Progress;
        match p {
            Progress::None => {}
            Progress::Side { side, done } => events.push(t, Event::AccelCalSide { side, done }),
            Progress::Finished(r) => {
                self.accel_cal = None;
                let ok = r.is_some_and(|r| {
                    params::set_vec3(
                        &mut self.params,
                        params::AccelCalParams::DEFS.iter(),
                        r.offset,
                    ) && params::set_vec3(
                        &mut self.params,
                        params::AccelCalParams::DEFS.iter().skip(3),
                        r.scale,
                    )
                });
                events.push(t, Event::AccelCalibration { ok });
            }
            Progress::TimedOut => {
                self.accel_cal = None;
                events.push(t, Event::AccelCalibration { ok: false });
            }
        }
    }

    /// Acts on what a sample did to the compass calibration: an octant is
    /// reported; a good end writes `MAG_OFF_*` and `MAG_SCALE_*` (in
    /// effect at once, stored by the next save), a refused one changes
    /// nothing.
    pub(crate) fn mag_cal_progress(
        &mut self,
        t: Timestamp,
        p: mag_cal::Progress,
        events: &mut EventQueue,
    ) {
        use mag_cal::Progress;
        let end = |outcome, field_mg| Event::MagCalibration { outcome, field_mg };
        match p {
            Progress::None => {}
            Progress::Octant { done } => events.push(t, Event::MagCalProgress { done }),
            Progress::Finished(r) => {
                self.mag_cal = None;
                events.push(t, Event::MagCalProgress { done: 0xFF });
                let written = r.ok().filter(|f| {
                    params::set_vec3(
                        &mut self.params,
                        params::MagCalParams::DEFS.iter(),
                        f.offset,
                    ) && params::set_vec3(
                        &mut self.params,
                        params::MagCalParams::DEFS.iter().skip(3),
                        f.scale,
                    )
                });
                events.push(
                    t,
                    match (r, written) {
                        (Ok(_), Some(f)) => {
                            #[allow(
                                clippy::cast_possible_truncation,
                                clippy::cast_sign_loss,
                                reason = "0.15..0.85 G"
                            )]
                            let mg = (f.field_g * 1000.0) as u16;
                            end(MagCalOutcome::Done, mg)
                        }
                        (Ok(_), None) => end(MagCalOutcome::OutOfRange, 0),
                        (Err(o), _) => end(o, 0),
                    },
                );
            }
            Progress::TimedOut => {
                self.mag_cal = None;
                events.push(t, end(MagCalOutcome::TimedOut, 0));
            }
        }
    }

    /// Applies this step's parameter changes; a refused change raises
    /// `ParamRejected` and leaves the value as it was.
    pub(crate) fn apply_params(
        &mut self,
        t: Timestamp,
        input: &Inputs<'_>,
        events: &mut EventQueue,
    ) {
        let armed = self.mode.allows_armed();
        for p in input.params.iter().take(MAX_PARAM_UPDATES_PER_STEP) {
            if self.params.set(&p.id, p.value, armed).is_err() {
                events.push(t, Event::ParamRejected { id: p.id });
            }
        }
        for p in input.params.iter().skip(MAX_PARAM_UPDATES_PER_STEP) {
            events.push(t, Event::ParamRejected { id: p.id });
        }
    }

    /// Active parameter values (ground station readback, tests).
    #[must_use]
    pub const fn params(&self) -> &Params {
        &self.params
    }

    /// Refuses this step's parameter changes, one `ParamRejected` for each
    /// of the first `MAX_PARAM_UPDATES_PER_STEP`: called in a step where the
    /// clock went backwards, so a change is not silently swallowed there.
    pub(crate) fn reject_params(t: Timestamp, input: &Inputs<'_>, events: &mut EventQueue) {
        for p in input.params.iter().take(MAX_PARAM_UPDATES_PER_STEP) {
            events.push(t, Event::ParamRejected { id: p.id });
        }
    }

    /// Processes this step's commands. Commands over capacity are reported with a single rejection
    /// event.
    ///
    /// If `clock_fault` is set, only commands that stop the vehicle are processed; the others
    /// are rejected with [`RejectReason::ClockFault`].
    pub(crate) fn handle_commands(
        &mut self,
        t: Timestamp,
        input: &Inputs<'_>,
        clock_fault: bool,
        events: &mut EventQueue,
    ) {
        for c in input.commands.iter().take(MAX_COMMANDS_PER_STEP) {
            if clock_fault && !is_stop_command(c.command) {
                events.push(
                    t,
                    Event::CommandRejected {
                        reason: RejectReason::ClockFault,
                    },
                );
            } else {
                self.handle_command(t, c, events);
            }
        }
        if input.commands.len() > MAX_COMMANDS_PER_STEP {
            events.push(
                t,
                Event::CommandRejected {
                    reason: RejectReason::OutOfRange,
                },
            );
        }
    }

    pub(crate) fn handle_command(
        &mut self,
        t: Timestamp,
        c: &StampedCommand,
        events: &mut EventQueue,
    ) {
        let reject = |events: &mut EventQueue, reason| {
            events.push(t, Event::CommandRejected { reason });
        };
        match c.command {
            Command::CalibrateAccel => {
                if self.mode != FlightMode::Disarmed {
                    reject(events, RejectReason::NotDisarmed);
                } else if self.accel_cal.is_some() {
                    reject(events, RejectReason::AlreadyInState);
                } else {
                    self.accel_cal = Some(accel_cal::AccelCal::new(t));
                }
            }
            Command::CalibrateMag => {
                if self.mode != FlightMode::Disarmed {
                    reject(events, RejectReason::NotDisarmed);
                } else if self.mag_cal.is_some() {
                    reject(events, RejectReason::AlreadyInState);
                } else {
                    self.mag_cal = Some(mag_cal::MagCal::new(t));
                }
            }
            Command::CalibrateGyro => {
                if self.mode != FlightMode::Disarmed {
                    reject(events, RejectReason::NotDisarmed);
                } else if !self.estimator.is_initialized() {
                    // The start-up is measuring the bias itself.
                    reject(events, RejectReason::EstimatorNotReady);
                } else if self.gyro_cal.is_some() {
                    reject(events, RejectReason::AlreadyInState);
                } else {
                    self.gyro_cal = Some(GyroCal::new(t));
                }
            }
            Command::Disarm | Command::SetMode(FlightMode::Disarmed) => {
                if self.mode == FlightMode::Disarmed {
                    reject(events, RejectReason::AlreadyInState);
                } else if !self.landed
                    && matches!(
                        c.source,
                        CommandSource::GroundStation | CommandSource::Onboard
                    )
                {
                    // As PX4 and ArduPilot: a ground station disarm in the
                    // air drops the vehicle, so it must be forced
                    // (`EmergencyStop`, MAVLink param2 21196). The RC
                    // switches are the pilot's own cut and stay as they are.
                    reject(events, RejectReason::NotLanded);
                } else {
                    self.set_mode(t, FlightMode::Disarmed, events);
                }
            }
            Command::SetMode(
                FlightMode::Manual
                | FlightMode::Stabilize
                | FlightMode::AltHold
                | FlightMode::PositionHold
                | FlightMode::Land,
            )
            | Command::Land
                if self.fence_forced && self.mode.allows_armed() =>
            {
                // SHT-İHA: the geofence action cannot be overridden while
                // the vehicle is outside, by any operator mode (Land
                // included), whether the action is Return or the
                // SafetyOverride landing.
                reject(events, RejectReason::ComplianceDenied);
            }
            Command::EmergencyStop { confirm } => {
                if !confirm {
                    reject(events, RejectReason::ConfirmationRequired);
                } else if !matches!(c.source, CommandSource::Rc | CommandSource::GroundStation) {
                    reject(events, RejectReason::UnauthorizedSource);
                } else if self.mode != FlightMode::Disarmed {
                    self.set_mode(t, FlightMode::Disarmed, events);
                }
            }
            Command::Arm => match self.arm_reject_reason(t) {
                Some(reason) => events.push(t, Event::ArmRejected { reason }),
                None => {
                    let st = self.estimator.state(t);
                    self.yaw_sp = st.att.to_euler().z;
                    self.climb_ctrl.reset();
                    self.att_ctrl.reset(st.gyro_rps);
                    self.takeoff_ramp = None;
                    self.liftoff_since = None;
                    self.last_unallocated = Vec3::ZERO;
                    self.last_collective = 0.0;
                    self.last_collective_sp = 0.0;
                    self.rc_lost = false;
                    self.rc_used = self.rc_needed() || self.rc_ok(t);
                    self.gcs_lost = false;
                    self.landed = true;
                    self.landed_by_imu = false;
                    self.landing_since = None;
                    self.idle_since = None;
                    self.nav.home_at_arming(&st);
                    self.landed_alt_m = st.altitude_m();
                    self.armed_at = Some(t);
                    self.hop = None;
                    self.tilt_since = None;
                    self.crash.arm(t);
                    self.bat_handled = false;
                    self.bat_emerg_handled = false;
                    self.bat_forced = false;
                    // Every flight starts from the stored hover thrust (a
                    // ground station may have reset it since the last one).
                    self.hover = hover::HoverThrust::new(stored_hover(&self.params));
                    self.hover_learned_s = 0.0;
                    self.set_mode(t, FlightMode::Stabilize, events);
                    if self.nav.home_ne.is_none() && self.params.arming.pos_req != 2 {
                        // ADR-0035 amendment: allowed (ARM_POS_REQ 1), and
                        // the pilot is told (2: not told, PX4's
                        // "allow arming, no warning"); the ceiling still works.
                        events.push(t, Event::ArmedWithoutPosition);
                    }
                }
            },
            Command::SetMode(FlightMode::PositionHold) => {
                let flags = self.estimator.state(t).flags;
                if !self.attitude_ok(t) {
                    reject(events, RejectReason::EstimatorNotReady);
                } else if !self.mode.allows_armed() {
                    reject(events, RejectReason::NotArmed);
                } else if self.mode == FlightMode::PositionHold {
                    reject(events, RejectReason::AlreadyInState);
                } else if !self.rc_ok(t) {
                    reject(events, RejectReason::RcMissing);
                } else if !flags.supports_position_control() {
                    reject(events, RejectReason::MissingSensorForMode);
                } else {
                    let st = self.estimator.state(t);
                    self.yaw_sp = st.att.to_euler().z;
                    self.alt_sp = st.altitude_m();
                    self.pos_sp_ne = [st.pos_ned_m.x, st.pos_ned_m.y];
                    self.climb_ctrl.reset();
                    self.vel_ctrl.reset();
                    self.stick_acc = StickAccelerationXy::new();
                    self.set_mode(t, FlightMode::PositionHold, events);
                }
            }
            Command::SetMode(FlightMode::AltHold) => {
                if !self.attitude_ok(t) {
                    reject(events, RejectReason::EstimatorNotReady);
                } else if !self.mode.allows_armed() {
                    reject(events, RejectReason::NotArmed);
                } else if self.mode == FlightMode::AltHold {
                    reject(events, RejectReason::AlreadyInState);
                } else if !self.rc_ok(t) {
                    reject(events, RejectReason::RcMissing);
                } else if !self.estimator.state(t).flags.vertical_valid {
                    reject(events, RejectReason::MissingSensorForMode);
                } else {
                    let st = self.estimator.state(t);
                    self.yaw_sp = st.att.to_euler().z;
                    self.alt_sp = st.altitude_m();
                    self.climb_ctrl.reset();
                    self.set_mode(t, FlightMode::AltHold, events);
                }
            }
            Command::SetMode(FlightMode::Manual) => {
                if !self.mode.allows_armed() {
                    reject(events, RejectReason::NotArmed);
                } else if self.mode == FlightMode::Manual {
                    reject(events, RejectReason::AlreadyInState);
                } else if !self.rc_ok(t) {
                    reject(events, RejectReason::RcMissing);
                } else {
                    // The rate loop is not reset: its integrator holds the
                    // trim torque the vehicle needs now, and Manual runs
                    // the same rate loop. Reset to zero, the trim would be
                    // lost (a torque step at the switch).
                    self.set_mode(t, FlightMode::Manual, events);
                }
            }
            Command::SetMode(FlightMode::Stabilize) => {
                if !self.attitude_ok(t) {
                    reject(events, RejectReason::EstimatorNotReady);
                } else if !self.mode.allows_armed() {
                    reject(events, RejectReason::NotArmed);
                } else if self.mode == FlightMode::Stabilize {
                    reject(events, RejectReason::AlreadyInState);
                } else if !self.rc_ok(t) {
                    reject(events, RejectReason::RcMissing);
                } else {
                    let st = self.estimator.state(t);
                    self.yaw_sp = st.att.to_euler().z;
                    self.set_mode(t, FlightMode::Stabilize, events);
                }
            }
            Command::ReturnToLaunch | Command::SetMode(FlightMode::ReturnToLaunch) => {
                if !self.attitude_ok(t) {
                    reject(events, RejectReason::EstimatorNotReady);
                } else if !self.mode.allows_armed() {
                    reject(events, RejectReason::NotArmed);
                } else if self.mode == FlightMode::ReturnToLaunch {
                    reject(events, RejectReason::AlreadyInState);
                } else if self.fence_forced {
                    // The fence's forced landing (action Land, or Return
                    // that was impossible at the breach) is not swapped for
                    // a Return either: the configured action stands while
                    // the vehicle is outside (ADR-0035).
                    reject(events, RejectReason::ComplianceDenied);
                } else if !self.can_return(t) {
                    reject(events, RejectReason::MissingSensorForMode);
                } else {
                    self.enter_return(t, events);
                }
            }
            Command::MissionStart { from_item } => {
                self.start_mission(t, usize::from(from_item), events);
            }
            Command::SetMode(FlightMode::Mission) => {
                // PX4: switching to Mission resumes at the current item.
                let from = if self.nav.mis_index < self.mission.len() {
                    self.nav.mis_index
                } else {
                    0
                };
                self.start_mission(t, from, events);
            }
            Command::MissionPause => {
                if self.mode != FlightMode::Mission {
                    reject(events, RejectReason::AlreadyInState);
                } else if !self.rc_ok(t) {
                    reject(events, RejectReason::RcMissing);
                } else {
                    let st = self.estimator.state(t);
                    self.pos_sp_ne = [st.pos_ned_m.x, st.pos_ned_m.y];
                    self.alt_sp = st.altitude_m();
                    self.set_mode(t, FlightMode::PositionHold, events);
                }
            }
            Command::Land | Command::SetMode(FlightMode::Land) if self.hop.is_some() => {
                // During a hop Land is its end (`end_hop`: Land itself for
                // a vehicle in the air with a vertical estimate, otherwise
                // the hop's ramp down), then the disarm.
                if self.hop.is_some_and(|h| h.ended().is_some()) {
                    reject(events, RejectReason::AlreadyInState);
                } else {
                    self.end_hop(t, HopEnd::Land, events);
                }
            }
            Command::Land | Command::SetMode(FlightMode::Land) => {
                // "Land here, now" (PX4 Land, ArduPilot LAND) from any
                // armed mode. Armed first, so a disarmed request reads
                // "not armed" whatever the estimate.
                if !self.mode.allows_armed() {
                    reject(events, RejectReason::NotArmed);
                } else if self.mode == FlightMode::Land {
                    reject(events, RejectReason::AlreadyInState);
                } else if !self.attitude_ok(t) {
                    reject(events, RejectReason::EstimatorNotReady);
                } else if !self.estimator.state(t).flags.vertical_valid {
                    // Without a height estimate neither the descent rate
                    // nor the touchdown can be known.
                    reject(events, RejectReason::MissingSensorForMode);
                } else {
                    self.enter_land(t, events);
                }
            }
            Command::Takeoff { alt_m } => self.takeoff(t, alt_m, events),
            Command::ThrustHop {
                ceiling,
                ramp_s,
                hold_s,
            } => self.thrust_hop(t, ceiling, ramp_s, hold_s, events),
            Command::SetMode(FlightMode::Hold) => self.enter_hold(t, events),
            Command::SetMode(FlightMode::Takeoff) => self.enter_takeoff(t, events),
            Command::Reposition {
                lat_1e7,
                lon_1e7,
                alt_m,
                amsl,
                speed_mps,
                yaw_rad,
            } => {
                let g = navigator::GuidedTarget {
                    lat_1e7,
                    lon_1e7,
                    alt_m,
                    amsl,
                };
                self.reposition(t, g, speed_mps, yaw_rad, events);
            }
            Command::ChangeAltitude { alt_m, amsl } => {
                if alt_m.is_finite() {
                    let g = navigator::GuidedTarget {
                        lat_1e7: 0,
                        lon_1e7: 0,
                        alt_m,
                        amsl,
                    };
                    self.reposition(t, g, f32::NAN, f32::NAN, events);
                } else {
                    reject(events, RejectReason::OutOfRange);
                }
            }
            // The mission's speed (and the point being flown to's) in
            // Mission and Hold; the other modes fly no automatic speed. A
            // mission started later begins at the cruise speed.
            Command::ChangeSpeed { speed_mps } => {
                if matches!(self.mode, FlightMode::Mission | FlightMode::Hold) {
                    self.nav.change_speed(speed_mps);
                } else {
                    reject(events, RejectReason::ModeUnsupportedForVehicle);
                }
            }
            // SafetyOverride is forced by the core, never asked for.
            Command::SetMode(FlightMode::SafetyOverride) => {
                let reason = if self.attitude_ok(t) {
                    RejectReason::ModeUnsupportedForVehicle
                } else {
                    RejectReason::EstimatorNotReady
                };
                reject(events, reason);
            }
        }
    }
}

/// Whether the command stops the vehicle. The acceptance path of these commands is never
/// closed under any condition; authority and confirmation checks are still done inside `handle_command`.
fn is_stop_command(c: Command) -> bool {
    matches!(
        c,
        Command::Disarm | Command::SetMode(FlightMode::Disarmed) | Command::EmergencyStop { .. }
    )
}
