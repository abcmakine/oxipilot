// SPDX-License-Identifier: BSD-3-Clause
//! Guards: supervision rules that cut the motors or disarm on their own:
//! the tilt cut-off (`CRASH_AIR`), the idle disarm, and the crash guards
//! of [`crash`] (the runaway take-off guard, always on, and `CRASH_GND`'s
//! guards on the ground). A new guard goes here or in a module of its own
//! beside these.

pub(crate) mod crash;
pub mod params;
#[cfg(test)]
mod tests;

use crate::*;
use crash::{CrashAir, CrashGnd, Sample, Sticks, Verdict};

impl Autopilot {
    /// The tilt cut-off: armed with a valid attitude, in a mode and at a
    /// time `CRASH_AIR` names (see [`Self::tilt_cutoff_acts`]), a tilt
    /// beyond the limit for [`TILT_CUTOFF_T`] in a row disarms
    /// (`Event::TiltCutoff`). Arming needs the vehicle within 30 degrees and
    /// a valid estimate, and the timer starts again at every step under the
    /// limit or without an attitude, so neither the estimator's start nor a
    /// single wrong sample can reach it. A plane's bank is not a tilt to
    /// cut: the cut-off does not run for one (ADR-0052 FW5).
    pub(crate) fn supervise_tilt(&mut self, t: Timestamp, att_ok: bool, events: &mut EventQueue) {
        #[cfg(feature = "plane")]
        if self.is_plane() {
            self.tilt_since = None;
            return;
        }
        if !self.tilt_cutoff_acts(t) || !att_ok {
            self.tilt_since = None;
            return;
        }
        let tilt = self.tilt_rad(t);
        let limit = TILT_CUTOFF_RAD
            .max(self.params.stabilize.tilt_max_deg.to_radians() + TILT_CUTOFF_MARGIN_RAD);
        // A NaN tilt is not beyond the limit.
        if tilt.is_nan() || tilt <= limit {
            self.tilt_since = None;
            return;
        }
        let since = *self.tilt_since.get_or_insert(t);
        if t.duration_since(since) >= TILT_CUTOFF_T {
            self.tilt_since = None;
            #[allow(
                clippy::cast_possible_truncation,
                clippy::cast_sign_loss,
                reason = "0..180 degrees"
            )]
            let tilt_deg = (tilt * 180.0 / core::f32::consts::PI).clamp(0.0, 180.0) as u8;
            events.push(t, Event::TiltCutoff { tilt_deg });
            self.set_mode(t, FlightMode::Disarmed, events);
        }
    }

    /// Whether the tilt cut-off acts now (`CRASH_AIR`): never at 0; in the
    /// self-levelling modes (every armed mode but Manual, where the pilot
    /// may fly upside down) in the launch window at 1 and the whole flight
    /// at 2 and 3; in Manual in the launch window at 3. The launch window
    /// runs from arming until 4 s after the take-off.
    fn tilt_cutoff_acts(&self, t: Timestamp) -> bool {
        let level = CrashAir::from_code(self.params.crash.crash_air);
        let self_levelling = match self.mode {
            FlightMode::Disarmed => return false,
            FlightMode::Manual => false,
            FlightMode::Stabilize
            | FlightMode::AltHold
            | FlightMode::PositionHold
            | FlightMode::Mission
            | FlightMode::ReturnToLaunch
            | FlightMode::Land
            | FlightMode::SafetyOverride
            | FlightMode::Hold
            | FlightMode::Takeoff => true,
        };
        match level {
            CrashAir::Off => false,
            CrashAir::Launch => self_levelling && self.crash.in_launch_window(t),
            CrashAir::Flight => self_levelling,
            CrashAir::FlightAndManualLaunch => self_levelling || self.crash.in_launch_window(t),
        }
    }

    /// The crash guards, after the control step, every mode: the runaway
    /// take-off guard (always on) and `CRASH_GND`'s. A disarm stops the
    /// motors in this step's outputs; an impact at `CRASH_GND` 2 latches
    /// landed and clears the rate integrator (the next step idles as on
    /// the ground, so airmode does not bounce the vehicle back up).
    pub(crate) fn crash_guards(&mut self, t: Timestamp, out: &mut Outputs) {
        if !self.mode.allows_armed() {
            self.crash.disarm();
            return;
        }
        let gnd = CrashGnd::from_code(self.params.crash.crash_gnd);
        let sticks = match (
            self.stick(RC_ROLL),
            self.stick(RC_PITCH),
            self.stick(RC_YAW),
            self.stick(RC_THROTTLE),
        ) {
            (Some(roll), Some(pitch), Some(yaw), Some(thr)) => Some(Sticks {
                roll,
                pitch,
                yaw,
                throttle: 0.5 * (thr + 1.0),
            }),
            _ => None,
        };
        // The tilt is read only for the guard that needs it.
        let tilt_rad = if gnd.watches_landing() && self.attitude_ok(t) {
            self.tilt_rad(t)
        } else {
            f32::NAN
        };
        let s = Sample {
            t,
            dt_s: self.config.dt_s(),
            landed: self.landed,
            torque: out.demanded_wrench.torque_nm,
            thrust: self.last_collective_sp,
            gyro_rps: out.state.gyro_rps,
            accel_mps2: self.accel_mps2,
            tilt_rad,
            sticks,
        };
        match self.crash.step(&s, gnd) {
            Verdict::Continue => {}
            Verdict::LatchLanded(e) => {
                out.events.push(t, e);
                self.landed = true;
                self.landing_since = None;
                self.touchdown = 1.0;
                self.manual_low_s = 0.0;
                self.att_ctrl.clear_integrator();
            }
            Verdict::Disarm(e) => {
                out.events.push(t, e);
                self.set_mode(t, FlightMode::Disarmed, &mut out.events);
                self.crash.disarm();
                self.last_actuators = self.config.vehicle.safe_state();
                out.actuators = self.last_actuators;
                out.control_mode = ControlMode::Passthrough;
            }
        }
    }

    /// Disarms if it stays on the ground at low thrust for `after`.
    pub(crate) fn update_idle_disarm(
        &mut self,
        t: Timestamp,
        low_thrust: bool,
        after: Duration,
        events: &mut EventQueue,
    ) {
        if !(self.landed && low_thrust) {
            self.idle_since = None;
            return;
        }
        let since = *self.idle_since.get_or_insert(t);
        if t.duration_since(since) >= after {
            self.idle_since = None;
            self.set_mode(t, FlightMode::Disarmed, events);
        }
    }
}
