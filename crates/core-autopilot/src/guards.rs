// SPDX-License-Identifier: BSD-3-Clause
//! Guards: supervision rules that cut the motors or disarm on their own,
//! whatever the mode: the tilt cut-off and the idle disarm. A new guard
//! (for example crash protection) goes here or in a module of its own
//! beside this one.

use super::*;

impl Autopilot {
    /// The tilt cut-off: armed in a self-levelling mode (every mode but
    /// Manual, where the pilot may fly upside down) with a valid attitude,
    /// a tilt beyond the limit for [`TILT_CUTOFF_T`] in a row disarms
    /// (`Event::TiltCutoff`). Arming needs the vehicle within 30 degrees and
    /// a valid estimate, and the timer starts again at every step under the
    /// limit or without an attitude, so neither the estimator's start nor a
    /// single wrong sample can reach it.
    pub(crate) fn supervise_tilt(&mut self, t: Timestamp, att_ok: bool, events: &mut EventQueue) {
        if !self.mode.allows_armed() || self.mode == FlightMode::Manual || !att_ok {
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
