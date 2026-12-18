// SPDX-License-Identifier: BSD-3-Clause
//! The plane class (ADR-0052), only with the `plane` feature.
//!
//! What a plane flies, by mode:
//!
//! - **Manual** (FW2): the sticks are the roll, pitch and yaw demands and
//!   the throttle stick the motor, mixed through the airframe table
//!   ([`mix`]); no sensor takes part.
//! - **Stabilize** (FW5): the roll and pitch sticks set angles within
//!   `FW_R_LIM`, `FW_P_LIM_MAX`, `FW_P_LIM_MIN`; centred, wings level.
//!   The attitude loop ([`attitude`]) asks for body rates, coordinated in
//!   a turn; the rate loop ([`rate`]) gives the surface demands. The yaw
//!   stick is added to the yaw demand; the throttle is the stick's.
//! - **AltHold** (FW8): the roll stick banks as in Stabilize; pitch holds
//!   the barometric height and the throttle adds the energy a climb needs,
//!   without an airspeed sensor ([`althold`]); the pitch stick moves the
//!   height target.
//! - **Launch detection** (FW8, off by default): armed, the motor stays
//!   stopped until a throw is detected ([`launch`]); the surfaces fly the
//!   mode meanwhile.
//! - **Navigation** (ADR-0060): with a position, PositionHold and Hold
//!   circle the point where they were selected, Mission flies its legs and
//!   circles a waypoint with a hold time, Return climbs on a circle, flies
//!   home and circles over it down to `RTL_DESCEND_ALT`; the failsafe's
//!   wait for the link circles where it began ([`nav`], [`guidance`]).
//!   The bank comes from the guidance, the height is AltHold's energy
//!   controller with the target's height. Takeoff (and a mission's
//!   take-off item) waits for the throw and climbs out on the heading at
//!   the throw ([`takeoff`], PN2); Land (and a mission's Land item)
//!   approaches, glides and flares ([`land`], PN3).
//! - **The failsafe without a position**: the failsafe circle
//!   ([`failsafe`]): wings level while the link is waited for, then a
//!   powered circle, then a gliding one; Land, or a mode a critical
//!   battery forced, glides at once.
//! - **Without an attitude estimate** a mode that needs one stops the
//!   motor and holds the surfaces at their trim (Manual keeps flying on
//!   the sticks).
//! - **The kill switch** stops the motor only; the surfaces keep the
//!   mode's control, so the plane glides stabilized (ADR-0052 question 5).
//! - **Disarmed**: the motor is stopped and the surfaces rest at their
//!   trim.
//!
//! The multirotor's control, landing detection and crash guards do not
//! run for a plane; arming, RC, supervision and the failsafe triggers are
//! shared. The plane has its own landed detection ([`landed`], PN3): in
//! the hand before the throw it is landed, in the air it is not; in Land
//! or a mission's Land item it disarms once landed.

mod althold;
mod attitude;
mod failsafe;
mod guidance;
mod land;
mod landed;
mod launch;
mod mix;
mod nav;
pub mod outputs;
pub mod params;
mod rate;
mod takeoff;

use core_math::QuatExt as _;
use core_types::nav::SetpointKind;
use core_types::{ControlMode, FlightMode, MissionItem, Outputs, Timestamp};
use core_vehicle::PlaneParams;
use core_vehicle::airframe::Role;

use crate::{Autopilot, RC_PITCH, RC_ROLL, RC_THROTTLE, RC_YAW};
use mix::Demand;

/// How the plane's outputs follow the mode.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Drive {
    /// Disarmed: motor stopped, surfaces at their trim.
    Rest,
    /// The pilot's sticks straight to the surfaces (Manual).
    Sticks,
    /// The sticks as angles (Stabilize).
    Stabilize,
    /// The roll stick as an angle, the height held (AltHold).
    AltHold,
    /// The navigator's target: the guidance's bank, the target's height
    /// (ADR-0060); the failsafe circle when there is none to fly.
    Navigate,
    /// The failsafe circle.
    Failsafe,
}

/// The drive of `mode`; `holding`: the failsafe waits for the link (it
/// circles where it began when it can navigate).
const fn drive(mode: FlightMode, holding: bool) -> Drive {
    match mode {
        FlightMode::Disarmed => Drive::Rest,
        FlightMode::Manual => Drive::Sticks,
        FlightMode::Stabilize => Drive::Stabilize,
        FlightMode::AltHold => Drive::AltHold,
        FlightMode::PositionHold
        | FlightMode::Mission
        | FlightMode::ReturnToLaunch
        | FlightMode::Hold
        | FlightMode::Takeoff
        | FlightMode::Land => Drive::Navigate,
        FlightMode::SafetyOverride if holding => Drive::Navigate,
        FlightMode::SafetyOverride => Drive::Failsafe,
    }
}

/// The plane's controller state, kept between steps.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub(crate) struct PlaneState {
    /// The body-rate loop's integrators.
    rate: rate::RateLoop,
    /// The failsafe circle's timer.
    circle: failsafe::Circle,
    /// AltHold's pitch integrator.
    alt: althold::AltHold,
    /// The launch detector.
    launch: launch::Launch,
    /// PositionHold's circle is set (since the mode was entered).
    position_held: bool,
    /// The guidance's last switch distance, m (ADR-0060 section 3).
    switch_m: f32,
    /// The take-off's course, from the throw, rad; NaN before it.
    tko_course_rad: f32,
    /// Where a landing is.
    land: land::Phase,
    /// The guidance's circle trim (finding 007).
    circle_trim: guidance::CircleTrim,
    /// The flare, from its start.
    flare: land::Flare,
    /// The flare's pitch this step, rad.
    flare_pitch_rad: f32,
}

impl PlaneState {
    /// Nothing integrated, not circling.
    pub(crate) const fn new() -> Self {
        Self {
            rate: rate::RateLoop::new(),
            circle: failsafe::Circle::new(),
            alt: althold::AltHold::new(),
            launch: launch::Launch::new(),
            position_held: false,
            switch_m: 0.0,
            tko_course_rad: f32::NAN,
            land: land::Phase::Off,
            circle_trim: guidance::CircleTrim::new(),
            flare: land::Flare::new(),
            flare_pitch_rad: 0.0,
        }
    }

    /// Pulls its times back to `t` after the step clock was re-anchored.
    pub(crate) fn reanchor(&mut self, t: Timestamp) {
        self.circle.reanchor(t);
        self.launch.reanchor(t);
    }
}

/// Whether `airframe` has a surface that yaws (a rudder or a V-tail): a
/// flying wing has none, and no yaw loop.
fn has_yaw_surface(airframe: &core_vehicle::Airframe) -> bool {
    airframe
        .actuators
        .iter()
        .any(|a| matches!(a.role, Role::Surface(_)) && a.yaw != 0.0)
}

/// The pitch angle of the pitch stick `s` (forward positive, nose down),
/// rad: forward to `min_deg` (negative), back to `max_deg`.
fn stick_pitch_rad(s: f32, min_deg: f32, max_deg: f32) -> f32 {
    let s = if s.is_finite() {
        s.clamp(-1.0, 1.0)
    } else {
        0.0
    };
    if s >= 0.0 {
        s * min_deg.to_radians()
    } else {
        -s * max_deg.to_radians()
    }
}

impl Autopilot {
    /// The plane's control step (step 7 for a plane): the actuators of the
    /// mode from the airframe's mixer.
    pub(crate) fn plane_control(&mut self, t: Timestamp, p: &PlaneParams, out: &mut Outputs) {
        let trim = &self.params.plane;
        let mut d = Demand {
            roll: trim.trim_roll,
            pitch: trim.trim_pitch,
            yaw: trim.trim_yaw,
            throttle: 0.0,
        };
        self.nav.profile = nav::profile(&self.params.fw_nav, self.plane.switch_m);
        let drive = drive(self.mode, self.fs_hold);
        let motor_free = if drive == Drive::Rest {
            self.plane.launch.reset();
            self.landed = true;
            self.landing_since = None;
            false
        } else {
            if self.landed && self.taking_off() {
                // A take-off from the ground waits for the throw, launch
                // detection on or off (ADR-0060 PN2).
                self.plane.launch.wait();
            }
            let fw_laun = self.params.fw_laun;
            let free = self.plane.launch.update(t, self.accel_mps2.x, &fw_laun);
            let st = self.estimator.state(t);
            self.plane_landed(t, &st, self.plane.launch.waiting());
            free
        };
        let demand = if drive == Drive::Navigate && self.attitude_ok(t) {
            self.plane_nav(t, &mut out.events)
        } else {
            None
        };
        if self.mode != FlightMode::PositionHold {
            self.plane.position_held = false;
        }
        let drive = match (drive, demand) {
            (Drive::Navigate, None) => Drive::Failsafe,
            (d, _) => d,
        };
        if demand.is_none() {
            self.plane.tko_course_rad = f32::NAN;
            self.plane.land = land::Phase::Off;
            self.plane.circle_trim.reset();
        }
        if drive != Drive::Rest && self.landing() {
            // Landed in a landing: disarm (PX4's disarm after landing).
            let after = crate::params::seconds(self.params.arming.disarm_idle_s);
            self.update_idle_disarm(t, true, after, &mut out.events);
        }
        if drive != Drive::Failsafe {
            self.plane.circle.reset();
        }
        if !matches!(drive, Drive::AltHold | Drive::Navigate) {
            self.plane.alt.reset();
        }
        let [s_roll, s_pitch, s_yaw] =
            [RC_ROLL, RC_PITCH, RC_YAW].map(|axis| self.stick(axis).unwrap_or(0.0));
        let s_throttle = self.stick(RC_THROTTLE);
        let stick_throttle = s_throttle.map_or(0.0, |v| 0.5 * (v + 1.0));
        let mut control_mode = ControlMode::Passthrough;
        match drive {
            Drive::Rest => self.plane.rate.reset(),
            Drive::Sticks => {
                self.plane.rate.reset();
                d.roll += s_roll;
                // Stick forward (above centre) is nose down, as on the
                // multirotor and in PX4; the demand is positive nose up.
                d.pitch -= s_pitch;
                d.yaw += s_yaw;
                d.throttle = stick_throttle;
            }
            Drive::Stabilize | Drive::AltHold | Drive::Navigate | Drive::Failsafe
                if self.attitude_ok(t) =>
            {
                let att = self.params.fw_att;
                let fs = self.params.fw_fs;
                let r_lim = att.r_lim_deg.to_radians();
                let st = self.estimator.state(t);
                let e = st.att.to_euler();
                let (roll_sp, pitch_sp, throttle) = if drive == Drive::Stabilize {
                    (
                        s_roll * r_lim,
                        stick_pitch_rad(s_pitch, att.p_lim_min_deg, att.p_lim_max_deg),
                        stick_throttle,
                    )
                } else if drive == Drive::AltHold {
                    let alt = self.params.fw_alt;
                    let gains = althold::Gains {
                        alt: &alt,
                        att: &att,
                        fs: &fs,
                    };
                    let m = althold::Measured {
                        alt_m: st.altitude_m(),
                        climb_mps: st.climb_rate_mps(),
                        pitch_rad: e.y,
                        stick_pitch: s_pitch,
                        // No throttle channel: the trim, not the idle.
                        stick_throttle: s_throttle.unwrap_or(0.0),
                    };
                    if self.plane.launch.waiting() {
                        // In the hand: the height where it is thrown.
                        self.alt_sp = m.alt_m;
                        self.plane.alt.reset();
                    }
                    let dt = self.config.dt_s();
                    let s = self.plane.alt.update(&gains, &m, &mut self.alt_sp, dt);
                    (s_roll * r_lim, s.pitch_rad, s.throttle)
                } else if let Some(n) = demand {
                    let lnd = self.params.fw_lnd;
                    let tko_pitch = lnd.tko_pitch_min_deg.to_radians();
                    match n.vertical {
                        nav::Vertical::Launch => {
                            // In the hand: wings level, the nose up.
                            self.plane.alt.reset();
                            (0.0, tko_pitch, 0.0)
                        }
                        nav::Vertical::Flare => {
                            self.plane.alt.reset();
                            (n.roll_rad, self.plane.flare_pitch_rad, 0.0)
                        }
                        nav::Vertical::Height | nav::Vertical::Climbout => {
                            // The navigator's height, at the trim
                            // throttle (the climb-out's at full); the
                            // target is the navigator's (AltHold's reach
                            // limit applies to this step's copy only).
                            let climbout = n.vertical == nav::Vertical::Climbout;
                            let alt = self.params.fw_alt;
                            let gains = althold::Gains {
                                alt: &alt,
                                att: &att,
                                fs: &fs,
                            };
                            let m = althold::Measured {
                                alt_m: st.altitude_m(),
                                climb_mps: st.climb_rate_mps(),
                                pitch_rad: e.y,
                                stick_pitch: 0.0,
                                stick_throttle: if climbout { 1.0 } else { 0.0 },
                            };
                            if self.plane.launch.waiting() {
                                self.plane.alt.reset();
                            }
                            let mut alt_sp = n.alt_m;
                            let dt = self.config.dt_s();
                            let s = self.plane.alt.update(&gains, &m, &mut alt_sp, dt);
                            let pitch = if climbout {
                                s.pitch_rad.max(tko_pitch)
                            } else {
                                s.pitch_rad
                            };
                            (n.roll_rad, pitch, s.throttle)
                        }
                    }
                } else {
                    let holding = self.fs_hold;
                    let battery = self.bat_forced;
                    let phase = self.plane.circle.phase(t, self.mode, holding, battery, &fs);
                    let s = failsafe::setpoint(phase, &att, &fs);
                    (s.roll_rad, s.pitch_rad, s.throttle)
                };
                let roll_sp = roll_sp.clamp(-r_lim, r_lim);
                let pitch_sp = pitch_sp.clamp(
                    att.p_lim_min_deg.to_radians(),
                    att.p_lim_max_deg.to_radians(),
                );
                let w_sp = attitude::body_rates(
                    e.x,
                    e.y,
                    roll_sp,
                    pitch_sp,
                    att.r_tc_s,
                    att.p_tc_s,
                    att.airspd_trim_mps,
                );
                let gains = rate::Gains::axes(&self.params.fw_rate);
                let yaw = has_yaw_surface(p.airframe);
                let dt = self.config.dt_s();
                let u = self
                    .plane
                    .rate
                    .update(&gains, w_sp, st.gyro_rps, dt, [true, true, yaw]);
                d.roll += u[0];
                d.pitch += u[1];
                d.yaw += u[2];
                if matches!(drive, Drive::Stabilize | Drive::AltHold) {
                    d.yaw += s_yaw;
                }
                d.throttle = throttle;
                control_mode = ControlMode::AttitudeControl;
            }
            // No attitude: motor off, surfaces at their trim.
            Drive::Stabilize | Drive::AltHold | Drive::Navigate | Drive::Failsafe => {
                self.plane.rate.reset();
            }
        }
        if self.kill_switch_on() || !motor_free {
            d.throttle = 0.0;
        }
        let actuators = match &self.mixer {
            Ok(m) => mix::mix(m, p.airframe, d),
            // Not reachable: no mixer refuses arming. Stop, do not guess.
            Err(_) => self.config.vehicle.safe_state(),
        };
        self.last_actuators = actuators;
        out.actuators = actuators;
        out.actuators.sanitize();
        out.control_mode = control_mode;
    }

    /// Whether a take-off is being flown: Takeoff, or a mission's take-off
    /// item.
    fn taking_off(&self) -> bool {
        matches!(self.mode, FlightMode::Takeoff | FlightMode::Mission)
            && self.nav.triplet.current.kind == SetpointKind::Takeoff
    }

    /// Whether a landing is being flown: Land, or a mission's Land item.
    fn landing(&self) -> bool {
        self.mode == FlightMode::Land
            || (self.mode == FlightMode::Mission
                && matches!(self.current_item(), Some(MissionItem::Land)))
    }

    /// Whether the vehicle is a plane (always `false` without the feature).
    pub(crate) fn is_plane(&self) -> bool {
        self.config.vehicle.plane().is_some()
    }
}

#[cfg(test)]
mod tests;
