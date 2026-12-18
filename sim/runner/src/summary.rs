// SPDX-License-Identifier: BSD-3-Clause
//! The run summary.

use core_types::Severity;

use super::*;

/// Run summary.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Summary {
    /// Number of steps.
    pub steps: u64,
    /// Simulated time, s.
    pub sim_time_s: f32,
    /// First ground contact: `(time s, impact speed m/s)`.
    pub touchdown: Option<(f32, f32)>,
    /// Highest altitude reached, m.
    pub max_alt_m: f32,
    /// Event counts by severity: `[info, warning, critical]`.
    pub events: [u32; 3],
    /// Number of events dropped due to capacity overflow.
    pub dropped_events: u32,
    /// Sample counts given to the core: `[imu, baro, gnss, mag]`.
    pub samples: [u64; 4],
    /// Largest motor command seen.
    pub max_motor_cmd: f32,
}

impl Summary {
    /// At the start of a run, with `sim`'s current state.
    pub(crate) fn start(sim: &Sim) -> Self {
        Self {
            max_alt_m: sim.body.altitude_m(),
            ..Self::default()
        }
    }

    /// Folds a step into the summary.
    #[allow(clippy::cast_precision_loss, reason = "the durations are small")]
    pub(crate) fn record(&mut self, rec: &StepRecord) {
        let o = &rec.outputs;
        self.steps += 1;
        self.max_alt_m = self.max_alt_m.max(rec.truth.altitude_m());
        if let (None, Some(v)) = (self.touchdown, rec.impact_speed_mps) {
            self.touchdown = Some((rec.t_us as f32 * 1e-6, v));
        }
        for (_, e) in o.events.iter() {
            let i = match e.severity() {
                Severity::Info => 0,
                Severity::Warning => 1,
                Severity::Critical => 2,
            };
            self.events[i] += 1;
        }
        self.dropped_events += u32::from(o.events.dropped());
        self.max_motor_cmd = o
            .actuators
            .motors
            .iter()
            .fold(self.max_motor_cmd, |a, &b| a.max(b));
    }

    /// Writes the duration and sample counts at the end of a run.
    #[allow(clippy::cast_precision_loss, reason = "the step count is small")]
    pub(crate) fn finish(&mut self, sim: &Sim) {
        self.sim_time_s = self.steps as f32 / sim.cfg.rate_hz;
        self.samples = sim.sample_counts;
    }
}
