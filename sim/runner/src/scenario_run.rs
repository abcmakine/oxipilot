// SPDX-License-Identifier: BSD-3-Clause
//! Running a scenario and its report.

use std::fmt;
use std::io::{self, Write};

use sim_physics::V3;

use crate::{Sim, Summary};

use super::*;

/// What a check, or a run, came to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Verdict {
    /// Looked at, and held.
    Passed,
    /// Looked at, and did not hold.
    Failed,
    /// Nothing was looked at that could have failed it: the scenario is
    /// invalid, not passed (DL256).
    NoEvidence,
}

/// The result of a check.
#[derive(Clone, Debug)]
pub struct AssertResult {
    /// Readable description.
    pub description: String,
    /// Whether it passed.
    pub passed: bool,
    /// The verdict: `passed` apart, a check that did not pass either
    /// failed or had nothing to look at.
    pub verdict: Verdict,
    /// Measured value.
    pub measured: String,
}

/// Run report of a scenario.
#[derive(Clone, Debug)]
pub struct Report {
    /// Scenario name.
    pub name: String,
    /// Number of events applied.
    pub events_applied: usize,
    /// Number of events the scenario gives.
    pub events_given: usize,
    /// The always-on check: the first value that was not a finite number
    /// (a motor or servo command, the plant's state). The run stopped
    /// there and failed.
    pub fault: Option<String>,
    /// Run summary.
    pub summary: Summary,
    /// Check results, in file order.
    pub results: Vec<AssertResult>,
}

impl Report {
    /// Whether the run is a pass: every check passed on evidence, every
    /// event was applied and every number was finite.
    #[must_use]
    pub fn passed(&self) -> bool {
        self.verdict() == Verdict::Passed
    }

    /// The run's verdict. A failure outranks missing evidence; a run with
    /// no check, with a check that looked at nothing, or with an event
    /// that was never applied did not show what it says it shows.
    #[must_use]
    pub fn verdict(&self) -> Verdict {
        let any = |v| self.results.iter().any(|r| r.verdict == v);
        if self.fault.is_some() || any(Verdict::Failed) {
            Verdict::Failed
        } else if self.results.is_empty()
            || any(Verdict::NoEvidence)
            || self.events_applied != self.events_given
        {
            Verdict::NoEvidence
        } else {
            Verdict::Passed
        }
    }
}

impl fmt::Display for Report {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let s = &self.summary;
        writeln!(
            f,
            "{} — {:.3} s ({} steps), {} events applied",
            self.name, s.sim_time_s, s.steps, self.events_applied
        )?;
        writeln!(
            f,
            "  samples (imu/baro/gnss/mag): {:?}, events (info/warning/critical): {:?}",
            s.samples, s.events
        )?;
        if let Some(what) = &self.fault {
            writeln!(f, "  [FAILED] every number finite → {what}; run stopped")?;
        }
        for r in &self.results {
            let tag = match r.verdict {
                Verdict::Passed => "PASSED",
                Verdict::Failed => "FAILED",
                Verdict::NoEvidence => "NO EVIDENCE",
            };
            writeln!(f, "  [{tag}] {} → {}", r.description, r.measured)?;
        }
        if self.results.is_empty() {
            writeln!(f, "  [NO EVIDENCE] the scenario has no check")?;
        }
        if self.fault.is_none() && self.events_applied != self.events_given {
            writeln!(
                f,
                "  [NO EVIDENCE] {} of {} events were never applied",
                self.events_given - self.events_applied,
                self.events_given
            )?;
        }
        Ok(())
    }
}

/// Runs the scenario; writes an input-complete log if `log` is given.
///
/// # Errors
///
/// If the log cannot be written.
#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "durations and times passed validation: positive and bounded"
)]
pub fn run(sc: &Scenario, log: Option<Box<dyn Write>>) -> io::Result<Report> {
    let cfg = sc.scenario.sim_config();
    let mut sim = Sim::new(cfg);
    if let Some([x, y, z]) = sc.scenario.plant.and_then(|p| p.accel_offset_mps2) {
        sim.sensors_mut().imu.cfg.accel_offset_mps2 = V3::new(x, y, z);
    }
    if let Some(p) = sc.scenario.plant {
        let g = &mut sim.sensors_mut().gnss.cfg;
        if let Some(s) = p.gnss_drift_m {
            g.drift_sigma_m = s;
        }
        if let Some(t) = p.gnss_drift_tau_s {
            g.drift_tau_s = t;
        }
    }
    if let Some(w) = log {
        sim.set_log(w)?;
    }
    let steps = (cfg.duration_s * cfg.rate_hz) as u64;
    let event_us: Vec<u64> = sc
        .events
        .iter()
        .map(|e| (e.t_s * 1e6).round() as u64)
        .collect();
    let mut next = 0;
    let mut accs = vec![Acc::default(); sc.asserts.len()];
    let mut sum = Summary::start(&sim);
    let mut fault = None;
    for k in 0..steps {
        let t_us = k * sim.period_us;
        while next < sc.events.len() && event_us[next] <= t_us {
            sc.events[next].apply(&mut sim, &cfg.origin);
            next += 1;
        }
        let rec = sim.step();
        sum.record(&rec);
        for (acc, a) in accs.iter_mut().zip(&sc.asserts) {
            acc.update(a, &rec, &cfg.origin);
        }
        fault = non_finite(&rec);
        if fault.is_some() {
            break;
        }
    }
    sum.finish(&sim);
    sim.finish_log()?;
    let results = accs
        .iter()
        .zip(&sc.asserts)
        .map(|(acc, a)| {
            let (verdict, measured) = acc.verdict(a);
            AssertResult {
                description: a.describe(),
                passed: verdict == Verdict::Passed,
                verdict,
                measured,
            }
        })
        .collect();
    Ok(Report {
        name: sc.scenario.name.clone(),
        events_applied: next,
        events_given: sc.events.len(),
        fault,
        summary: sum,
        results,
    })
}
