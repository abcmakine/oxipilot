// SPDX-License-Identifier: BSD-3-Clause
//! The step's time (ADR-0003: time is an argument). A step stamped before
//! the last accepted one is not accepted: the state does not advance and
//! the actuators stay at the last command. A run of them is not a glitch
//! but a clock that jumped forward once and came back: the clock is
//! re-anchored to the incoming time, so supervision and control resume.

use super::*;

/// Consecutive steps stamped before the last accepted one after which the
/// step's clock is re-anchored. At the 1 kHz loop it is 20 ms on the last
/// command (80 ms at a 250 Hz loop): a single late or early stamp is one
/// step and keeps the old meaning, while a forward jump of any size stops
/// freezing supervision after this many steps; it stays far below the
/// IMU's loss cut-off (1 s) and the RC loss time-out, so no failsafe is
/// held back by more than a few control periods. It counts steps, not the
/// stamps' time: the stamps are what is in doubt.
pub(crate) const TIME_REANCHOR_STEPS: u32 = 20;

impl Autopilot {
    /// Whether the step at `t` is accepted. A step before the last
    /// accepted one raises [`Event::TimeRegression`]; the
    /// [`TIME_REANCHOR_STEPS`]-th in a row raises it too and is accepted:
    /// the times kept as "since" or "last seen" that lie after `t` are
    /// pulled back to `t`, as if seen now, so the durations measured from
    /// them restart rather than wait for the clock to catch up.
    pub(crate) fn accept_time(&mut self, t: Timestamp, events: &mut EventQueue) -> bool {
        let Some(prev) = self.last_t.filter(|&p| t < p) else {
            self.regressed_steps = 0;
            return true;
        };
        let by = prev.duration_since(t).as_micros();
        events.push(
            t,
            Event::TimeRegression {
                by_us: u32::try_from(by).unwrap_or(u32::MAX),
            },
        );
        self.regressed_steps = self.regressed_steps.saturating_add(1);
        if self.regressed_steps < TIME_REANCHOR_STEPS {
            return false;
        }
        self.regressed_steps = 0;
        self.reanchor(t);
        true
    }

    /// Pulls every kept time after `t` back to `t` (the caller then
    /// accepts `t` as the last step's time).
    fn reanchor(&mut self, t: Timestamp) {
        for s in [
            &mut self.rc_t,
            &mut self.gcs_t,
            &mut self.fs_since,
            &mut self.landing_since,
            &mut self.accel_clip_t,
            &mut self.idle_since,
            &mut self.armed_at,
            &mut self.tilt_since,
            &mut self.esc_rpm_ok_t,
            &mut self.first_t,
            &mut self.nav.mis_reached,
        ] {
            not_after(s, t);
        }
        self.nav.rtl_phase_since = self.nav.rtl_phase_since.min(t);
        self.nav.rtl_check_t = self.nav.rtl_check_t.min(t);
        self.battery.reanchor(t);
        self.imu_ground.reanchor(t);
        self.crash.reanchor(t);
        if let Some(b) = self.blind.as_mut() {
            b.reanchor(t);
        }
        if let Some(h) = self.hop.as_mut() {
            h.reanchor(t);
        }
        if let Some(c) = self.accel_cal.as_mut() {
            c.reanchor(t);
        }
        if let Some(c) = self.mag_cal.as_mut() {
            c.reanchor(t);
        }
        if let Some(c) = self.gyro_cal.as_mut() {
            c.start = c.start.min(t);
        }
        self.estimator.reanchor(t);
        self.compliance.reanchor(t);
        #[cfg(feature = "plane")]
        self.plane.reanchor(t);
    }
}

/// Pulls a kept time after `t` back to `t`.
pub(crate) fn not_after(s: &mut Option<Timestamp>, t: Timestamp) {
    if let Some(v) = s.as_mut() {
        *v = (*v).min(t);
    }
}
