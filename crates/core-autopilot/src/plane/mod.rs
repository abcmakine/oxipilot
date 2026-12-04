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
//!   AltHold and PositionHold fly as Stabilize until the plane has them
//!   (FW8, navigation).
//! - **The failsafe, Return, Land, Mission**: the failsafe circle
//!   ([`failsafe`]): wings level while the link is waited for, then a
//!   powered circle, then a gliding one; a critical battery glides at
//!   once.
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
//! shared. A plane has no landing detection yet (ADR-0052 section 6 item
//! 2): armed, it counts as in the air, so the battery's failsafe acts.

mod attitude;
mod failsafe;
mod mix;
pub mod outputs;
pub mod params;
mod rate;

use core_math::QuatExt as _;
use core_types::{ControlMode, FlightMode, Outputs, Timestamp};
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
    /// The failsafe circle.
    Failsafe,
}

const fn drive(mode: FlightMode) -> Drive {
    match mode {
        FlightMode::Disarmed => Drive::Rest,
        FlightMode::Manual => Drive::Sticks,
        FlightMode::Stabilize | FlightMode::AltHold | FlightMode::PositionHold => Drive::Stabilize,
        FlightMode::Mission
        | FlightMode::ReturnToLaunch
        | FlightMode::Land
        | FlightMode::SafetyOverride
        | FlightMode::Hold
        | FlightMode::Takeoff => Drive::Failsafe,
    }
}

/// The plane's controller state, kept between steps.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub(crate) struct PlaneState {
    /// The body-rate loop's integrators.
    rate: rate::RateLoop,
    /// The failsafe circle's timer.
    circle: failsafe::Circle,
}

impl PlaneState {
    /// Nothing integrated, not circling.
    pub(crate) const fn new() -> Self {
        Self {
            rate: rate::RateLoop::new(),
            circle: failsafe::Circle::new(),
        }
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
        let drive = drive(self.mode);
        if drive != Drive::Rest {
            // No plane landing detection yet: armed is in the air.
            self.landed = false;
        }
        if drive != Drive::Failsafe {
            self.plane.circle.reset();
        }
        let [s_roll, s_pitch, s_yaw] =
            [RC_ROLL, RC_PITCH, RC_YAW].map(|axis| self.stick(axis).unwrap_or(0.0));
        let stick_throttle = self.stick(RC_THROTTLE).map_or(0.0, |v| 0.5 * (v + 1.0));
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
            Drive::Stabilize | Drive::Failsafe if self.attitude_ok(t) => {
                let att = self.params.fw_att;
                let fs = self.params.fw_fs;
                let r_lim = att.r_lim_deg.to_radians();
                let (roll_sp, pitch_sp, throttle) = if drive == Drive::Stabilize {
                    (
                        s_roll * r_lim,
                        stick_pitch_rad(s_pitch, att.p_lim_min_deg, att.p_lim_max_deg),
                        stick_throttle,
                    )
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
                let st = self.estimator.state(t);
                let e = st.att.to_euler();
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
                if drive == Drive::Stabilize {
                    d.yaw += s_yaw;
                }
                d.throttle = throttle;
                control_mode = ControlMode::AttitudeControl;
            }
            // No attitude: motor off, surfaces at their trim.
            Drive::Stabilize | Drive::Failsafe => self.plane.rate.reset(),
        }
        if self.kill_switch_on() {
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

    /// Whether the vehicle is a plane (always `false` without the feature).
    pub(crate) fn is_plane(&self) -> bool {
        self.config.vehicle.plane().is_some()
    }
}

#[cfg(test)]
mod tests;
