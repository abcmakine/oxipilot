// SPDX-License-Identifier: GPL-3.0-or-later
//! Sustained narrow-band oscillation of the body rates: a limit cycle of
//! the rate loop such as the 35..45 Hz yaw cycle of the props-off bench
//! (E18, E19 notes).
//!
//! The raw gyro is cut into windows of about one second (256 samples at
//! 250 Hz), a quarter window apart, each with its mean removed and a Hann
//! window. A window is **flagged** on an axis when its strongest line at or
//! above `min_hz` has a peak amplitude of at least `min_amplitude` and
//! holds at least `min_narrowness` of the window's power from 1 Hz to
//! Nyquist within two bins of the line (a sinusoid: close to 1; a step,
//! flying or white noise: far below). A **finding** is a run of
//! consecutive flagged windows on the same axis whose frequencies stay
//! within 10 % (at least two bins) of the run's first and which lasts at
//! least `min_duration_s`, from the first window's centre less half a hop
//! to the last one's plus half a hop (about how long the line was there: a
//! 0.6 s burst gives about 1 s, a 4 s cycle about 4 s).
//!
//! The same limit as the spectrum: in `LOG_MODE` 1 (250 Hz) a cycle above
//! 125 Hz shows folded; the frequency reported is the one seen. Motor or
//! frame vibration is narrow-band too: a line that moves with the throttle
//! is vibration, one that stays put while the outputs follow it is the
//! loop.
//!
//! **Target against measured** (schema 19 logs the rate setpoint in the
//! outputs): for each finding, and for each axis over the whole window,
//! the RMS of the rate loop's target and of the measured rate (each about
//! its mean) and of their difference, over the output samples. A target
//! that stays calm while the rate swings (under a quarter of it) puts the
//! cycle in the rate loop itself; a target that swings with it comes from
//! the attitude loop or the sticks. The outputs are 25 Hz in `LOG_MODE` 1
//! and 20 Hz or every step in replay logs: at 25 Hz the RMS of a fast line
//! is still its RMS (the samples are not in step with it), not its shape.

use std::fmt::Write as _;

use super::{
    AXES, Window, gyro, hann, lobe_amplitude, median, power, refine, secs, segment_len, uniform,
};
use crate::Decoded;

/// Detection thresholds.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Settings {
    /// Lowest frequency searched, Hz (below it is flying).
    pub min_hz: f64,
    /// Smallest peak amplitude that counts, rad/s.
    pub min_amplitude_rps: f64,
    /// Smallest share of the window's power within two bins of the line.
    pub min_narrowness: f64,
    /// Shortest run that is sustained, s.
    pub min_duration_s: f64,
}

impl Default for Settings {
    /// 5 Hz, 2 deg/s peak, half the power, 1.5 s: the bench cycle was
    /// 12 deg/s rms for seconds, a calm hover is below 0.5 deg/s.
    fn default() -> Self {
        Self {
            min_hz: 5.0,
            min_amplitude_rps: 2.0f64.to_radians(),
            min_narrowness: 0.5,
            min_duration_s: 1.5,
        }
    }
}

/// One window on one axis.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Row {
    /// Window centre, s.
    pub t_s: f64,
    /// Body axis 0..3.
    pub axis: usize,
    /// The strongest line, Hz.
    pub freq_hz: f64,
    /// Its peak amplitude, rad/s.
    pub amplitude_rps: f64,
    /// RMS of the window from 1 Hz up, rad/s.
    pub rms_rps: f64,
    /// Share of that power within two bins of the line.
    pub narrowness: f64,
    /// Passed the thresholds.
    pub flagged: bool,
}

/// A sustained oscillation.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Finding {
    /// Body axis 0..3.
    pub axis: usize,
    /// Median frequency over the run, Hz.
    pub freq_hz: f64,
    /// Median peak amplitude, rad/s.
    pub amplitude_rps: f64,
    /// Largest peak amplitude, rad/s.
    pub max_amplitude_rps: f64,
    /// Start, s: the first window's centre less half a hop.
    pub from_s: f64,
    /// End, s: the last window's centre plus half a hop.
    pub to_s: f64,
    /// Windows in the run.
    pub windows: usize,
    /// The rate loop's target against the measured rate over the run.
    pub tracking: Option<Tracking>,
}

/// The rate loop's target against the measured body rate on one axis,
/// over the output samples of a span.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Tracking {
    /// Output samples used.
    pub samples: usize,
    /// RMS of the target about its mean, rad/s.
    pub target_rms_rps: f64,
    /// RMS of the measured rate (`state.gyro_rps`) about its mean, rad/s.
    pub measured_rms_rps: f64,
    /// RMS of measured minus target, rad/s.
    pub error_rms_rps: f64,
}

impl Tracking {
    /// The target stays calm (under a quarter of the measured swing):
    /// the rate loop itself makes the motion.
    #[must_use]
    pub fn target_calm(&self) -> bool {
        self.target_rms_rps < 0.25 * self.measured_rms_rps
    }
}

/// [`Tracking`] on `axis` over the armed outputs from `from_s` to `to_s`;
/// `None` with fewer than 4 samples.
#[must_use]
#[allow(clippy::cast_precision_loss, reason = "sample counts")]
pub fn tracking(d: &Decoded, axis: usize, from_s: f64, to_s: f64) -> Option<Tracking> {
    let t0 = d.t0();
    let pts: Vec<(f64, f64)> = d
        .outputs
        .iter()
        .filter(|o| o.is_armed())
        .filter(|o| (from_s..=to_s).contains(&secs(o.state.t, t0)))
        .map(|o| {
            let g = o.state.gyro_rps;
            let sp = o.rate_sp_rps;
            let pick = |v: core_types::Vec3| f64::from([v.x, v.y, v.z][axis]);
            (pick(sp), pick(g))
        })
        .filter(|(a, b)| a.is_finite() && b.is_finite())
        .collect();
    if pts.len() < 4 {
        return None;
    }
    let n = pts.len() as f64;
    let mean = |f: &dyn Fn(&(f64, f64)) -> f64| pts.iter().map(f).sum::<f64>() / n;
    let (ms, mg) = (mean(&|p| p.0), mean(&|p| p.1));
    let rms =
        |f: &dyn Fn(&(f64, f64)) -> f64| (pts.iter().map(|p| f(p).powi(2)).sum::<f64>() / n).sqrt();
    Some(Tracking {
        samples: pts.len(),
        target_rms_rps: rms(&|p| p.0 - ms),
        measured_rms_rps: rms(&|p| p.1 - mg),
        error_rms_rps: rms(&|p| p.1 - p.0),
    })
}

/// The result.
#[derive(Clone, PartialEq, Debug)]
pub struct Oscillation {
    /// The window searched.
    pub window: Window,
    /// `LOG_MODE` of the log.
    pub log_mode: Option<i32>,
    /// Gyro rate, Hz.
    pub rate_hz: f64,
    /// Length of one analysis window, s.
    pub window_s: f64,
    /// Thresholds used.
    pub settings: Settings,
    /// Every window on every axis, in time order.
    pub rows: Vec<Row>,
    /// Sustained oscillations, in time order.
    pub findings: Vec<Finding>,
    /// Per axis, the rate loop's target against the measured rate over
    /// the whole window.
    pub tracking: [Option<Tracking>; 3],
}

/// Searches `w`; `None` with too few gyro samples for one window.
#[must_use]
#[allow(
    clippy::cast_precision_loss,
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "bin and sample counts"
)]
pub fn detect(d: &Decoded, w: &Window, settings: Settings) -> Option<Oscillation> {
    let (rate_hz, chunks) = uniform(&gyro(d, w))?;
    let n = segment_len(rate_hz);
    let hop = n / 4;
    let win = hann(n);
    let wsum: f64 = win.iter().sum();
    let df = rate_hz / n as f64;
    let nyq_bin = n / 2;
    let lo_bin = ((settings.min_hz / df).ceil() as usize).clamp(1, nyq_bin - 1);
    let one_hz = ((1.0 / df).ceil() as usize).clamp(1, lo_bin);
    let mut rows = Vec::new();
    let mut findings = Vec::new();
    for c in &chunks {
        // Per axis: the run of flagged windows being collected.
        let mut runs: [Vec<Row>; 3] = [Vec::new(), Vec::new(), Vec::new()];
        let mut start = 0;
        while start + n <= c.v.len() {
            let t_s = c.t0 + (start as f64 + n as f64 / 2.0) / rate_hz;
            for axis in 0..3 {
                let seg: Vec<f64> = c.v[start..start + n].iter().map(|v| v[axis]).collect();
                let p = power(&seg, &win);
                let amp: Vec<f64> = p.iter().map(|x| 2.0 * x.sqrt() / wsum).collect();
                // The strongest local maximum from min_hz: a slope
                // falling from below min_hz (a step, flying) is no line.
                let k = (lo_bin.max(1)..nyq_bin)
                    .filter(|&k| amp[k] >= amp[k - 1] && amp[k] > amp[k + 1])
                    .max_by(|a, b| amp[*a].total_cmp(&amp[*b]))
                    .unwrap_or(lo_bin);
                // Its share of everything from 1 Hz, so that a slow
                // manoeuvre's power counts against it.
                let total: f64 = p[one_hz..=nyq_bin].iter().sum();
                let near: f64 = p[k.saturating_sub(2).max(lo_bin)..=(k + 2).min(nyq_bin)]
                    .iter()
                    .sum();
                let narrowness = if total > 0.0 { near / total } else { 0.0 };
                // Parseval for the windowed segment: Σw² normalises.
                let w2: f64 = win.iter().map(|x| x * x).sum();
                let rms_rps = (2.0 * total / (n as f64 * w2)).sqrt();
                let amplitude_rps = lobe_amplitude(&p, k, wsum);
                let row = Row {
                    t_s,
                    axis,
                    freq_hz: refine(&amp, k) * df,
                    amplitude_rps,
                    rms_rps,
                    narrowness,
                    flagged: amplitude_rps >= settings.min_amplitude_rps
                        && narrowness >= settings.min_narrowness,
                };
                rows.push(row);
                let run = &mut runs[axis];
                let same = run.first().is_some_and(|f: &Row| {
                    (row.freq_hz - f.freq_hz).abs() <= (0.1 * f.freq_hz).max(2.0 * df)
                });
                if row.flagged && (run.is_empty() || same) {
                    run.push(row);
                } else {
                    close(run, settings, n, rate_hz, &mut findings);
                    if row.flagged {
                        run.push(row);
                    }
                }
            }
            start += hop;
        }
        for run in &mut runs {
            close(run, settings, n, rate_hz, &mut findings);
        }
    }
    findings.sort_by(|a, b| a.from_s.total_cmp(&b.from_s));
    for f in &mut findings {
        f.tracking = tracking(d, f.axis, f.from_s, f.to_s);
    }
    Some(Oscillation {
        window: *w,
        log_mode: d.log_mode(),
        rate_hz,
        window_s: n as f64 / rate_hz,
        settings,
        rows,
        findings,
        tracking: [0, 1, 2].map(|a| tracking(d, a, w.from_s, w.to_s)),
    })
}

#[allow(clippy::cast_precision_loss, reason = "window length")]
fn close(run: &mut Vec<Row>, s: Settings, n: usize, rate_hz: f64, out: &mut Vec<Finding>) {
    let half_hop = (n / 4) as f64 / rate_hz / 2.0;
    let span = |r: &[Row]| r[r.len() - 1].t_s - r[0].t_s + 2.0 * half_hop;
    if !run.is_empty() && span(run) >= s.min_duration_s {
        let f: Vec<f64> = run.iter().map(|r| r.freq_hz).collect();
        let a: Vec<f64> = run.iter().map(|r| r.amplitude_rps).collect();
        out.push(Finding {
            axis: run[0].axis,
            freq_hz: median(&f).unwrap_or(0.0),
            amplitude_rps: median(&a).unwrap_or(0.0),
            max_amplitude_rps: a.iter().copied().fold(0.0, f64::max),
            from_s: run[0].t_s - half_hop,
            to_s: run[run.len() - 1].t_s + half_hop,
            windows: run.len(),
            tracking: None,
        });
    }
    run.clear();
}

/// The `--oscillation` text.
#[must_use]
pub fn report(o: &Oscillation) -> String {
    let mut out = String::new();
    let s = o.settings;
    let _ = writeln!(
        out,
        "oscillation   : window {}, gyro {:.1} Hz, {:.3} s windows every {:.3} s",
        o.window.describe(),
        o.rate_hz,
        o.window_s,
        o.window_s / 4.0
    );
    let _ = writeln!(
        out,
        "  flagged: a line from {:.0} Hz with at least {:.1} deg/s peak holding {:.0} % of the window's power, for at least {:.1} s",
        s.min_hz,
        s.min_amplitude_rps.to_degrees(),
        100.0 * s.min_narrowness,
        s.min_duration_s
    );
    if o.findings.is_empty() {
        let _ = writeln!(
            out,
            "  none: no sustained narrow-band oscillation of the body rates"
        );
    }
    for f in &o.findings {
        let _ = writeln!(
            out,
            "  {:<5} {:6.1} Hz  {:7.2} deg/s peak (max {:.2})  {:.3} .. {:.3} s ({:.1} s, {} windows)",
            AXES[f.axis],
            f.freq_hz,
            f.amplitude_rps.to_degrees(),
            f.max_amplitude_rps.to_degrees(),
            f.from_s,
            f.to_s,
            f.to_s - f.from_s,
            f.windows
        );
        if let Some(t) = f.tracking {
            let _ = writeln!(
                out,
                "        rate loop: {}; {}",
                tracking_text(&t),
                if t.target_calm() {
                    "the target is calm, the cycle is the rate loop's"
                } else {
                    "the target swings too: the attitude loop or the sticks drive it"
                }
            );
        }
    }
    // The strongest window per axis, flagged or not, so a calm log says
    // how calm.
    for (axis, name) in AXES.iter().enumerate() {
        if let Some(r) = o
            .rows
            .iter()
            .filter(|r| r.axis == axis)
            .max_by(|a, b| a.amplitude_rps.total_cmp(&b.amplitude_rps))
        {
            let _ = writeln!(
                out,
                "  strongest {name:<5}: {:.1} Hz {:.2} deg/s peak at {:.3} s, {:.0} % of the power",
                r.freq_hz,
                r.amplitude_rps.to_degrees(),
                r.t_s,
                100.0 * r.narrowness
            );
        }
    }
    for (axis, t) in o.tracking.iter().enumerate() {
        if let Some(t) = t {
            let _ = writeln!(out, "  tracking  {:<5}: {}", AXES[axis], tracking_text(t));
        }
    }
    let nyq = o.rate_hz / 2.0;
    let _ = writeln!(
        out,
        "  frequencies are as seen at {:.0} Hz: a cycle above {nyq:.0} Hz shows folded{}",
        o.rate_hz,
        if o.log_mode == Some(1) {
            " (LOG_MODE 1; LOG_MODE 2 sees up to 500 Hz)"
        } else {
            ""
        }
    );
    out
}

fn tracking_text(t: &Tracking) -> String {
    format!(
        "target {:.2} deg/s rms, measured {:.2}, error {:.2} ({} output samples)",
        t.target_rms_rps.to_degrees(),
        t.measured_rms_rps.to_degrees(),
        t.error_rms_rps.to_degrees(),
        t.samples
    )
}

/// `oscillation.csv`: one row per window and axis.
#[must_use]
pub fn csv(o: &Oscillation) -> String {
    let mut s = String::from("t_s,axis,freq_hz,amplitude_dps,rms_dps,narrowness,flagged\n");
    for r in &o.rows {
        let _ = writeln!(
            s,
            "{:.4},{},{:.3},{:.4},{:.4},{:.4},{}",
            r.t_s,
            AXES[r.axis],
            r.freq_hz,
            r.amplitude_rps.to_degrees(),
            r.rms_rps.to_degrees(),
            r.narrowness,
            u8::from(r.flagged)
        );
    }
    s
}
