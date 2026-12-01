// SPDX-License-Identifier: BSD-3-Clause
//! The motor outputs while armed: per motor the mean and spread, the time
//! at either limit, and how much of the differences between the motors is
//! roll, pitch and yaw.
//!
//! The differences `m_i - mean(m)` of each output sample are fitted (least
//! squares) to the frame's roll, pitch and yaw patterns from the header's
//! vehicle (`Frame::geometry`: `-right`, `forward`, the spin sign); the
//! share of an axis is its part of the summed squared differences, the
//! rest is what no axis explains (a motor that differs on its own; on a
//! quad the three patterns and the mean span every difference, so the rest
//! is always zero, only frames with more motors have one). The
//! patterns are scaled so that an axis' coefficient is how far the motors
//! that move most for it are off the mean; its mean over the window is
//! the steady split, in command units (1.0 = the whole range, 1000 us on a
//! PWM scale; the yaw split of a quad X shows as twice that between the
//! diagonals).
//!
//! In `LOG_MODE` 1 the outputs are logged at 25 Hz: means, spreads and the
//! time at a limit are fractions of samples (unbiased, but a cycle faster
//! than 12.5 Hz is not resolved); `LOG_MODE` 2 logs them at 20 Hz on the
//! board, SITL every step.

use std::fmt::Write as _;

use super::{AXES, Window, secs};
use crate::Decoded;

/// The armed idle command of the core (`IDLE_CMD` in `core-autopilot`):
/// the allocator never goes below it while armed.
pub const IDLE_CMD: f32 = 0.08;
/// How close to a limit counts as at it.
const MARGIN: f32 = 0.005;

/// One motor.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct Motor {
    /// Mean command.
    pub mean: f64,
    /// Standard deviation.
    pub std: f64,
    /// Smallest command.
    pub min: f64,
    /// Largest command.
    pub max: f64,
    /// Share of samples at the upper limit.
    pub at_upper: f64,
    /// Share of samples at the lower limit.
    pub at_lower: f64,
}

/// The motor report.
#[derive(Clone, PartialEq, Debug)]
pub struct Motors {
    /// The window.
    pub window: Window,
    /// Armed output samples used.
    pub samples: usize,
    /// Median interval between them, s.
    pub interval_s: f64,
    /// The lower and upper command limit used: the idle command, and full
    /// (the bench profile's cap on a bench log).
    pub limits: (f32, f32),
    /// Per motor.
    pub motors: Vec<Motor>,
    /// Share of the squared differences per axis (roll, pitch, yaw) and the
    /// unexplained rest.
    pub share: [f64; 4],
    /// Mean coefficient per axis (the steady split), command units per
    /// unit pattern.
    pub mean_split: [f64; 3],
    /// Share of samples with the allocator's saturation flags: roll,
    /// pitch, yaw, thrust upper, thrust lower.
    pub saturation: [f64; 5],
    /// Per sample: time, mean command, roll, pitch, yaw coefficient,
    /// residual RMS (for `motors.csv`).
    pub trace: Vec<[f64; 6]>,
}

/// Solves the 3x3 system `a x = b` (Cramer); `None` if singular.
fn solve3(a: [[f64; 3]; 3], b: [f64; 3]) -> Option<[f64; 3]> {
    let det = |m: [[f64; 3]; 3]| {
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    };
    let d = det(a);
    if d.abs() < 1e-12 {
        return None;
    }
    let mut x = [0.0; 3];
    for (i, xi) in x.iter_mut().enumerate() {
        let mut m = a;
        for r in 0..3 {
            m[r][i] = b[r];
        }
        *xi = det(m) / d;
    }
    Some(x)
}

/// The motor report over the armed samples in `w`; `None` without any or
/// without a header (the frame's geometry comes from it).
#[must_use]
#[allow(clippy::cast_precision_loss, reason = "sample counts")]
pub fn analyse(d: &Decoded, w: &Window) -> Option<Motors> {
    let h = d.headers.first()?;
    // A plane's log has no frame geometry to report on (ADR-0052).
    let mr = h.vehicle.multirotor()?;
    let geom = mr.frame.geometry();
    let upper = if h.compliance.bench_profile {
        core_autopilot::BENCH_MOTOR_MAX
    } else {
        1.0
    };
    let (lo_lim, hi_lim) = (IDLE_CMD + MARGIN, upper - MARGIN);
    let t0 = d.t0();
    let samples: Vec<_> = d
        .outputs
        .iter()
        .filter(|o| o.is_armed() && w.contains(secs(o.state.t, t0)))
        .collect();
    if samples.is_empty() {
        return None;
    }
    let m = usize::from(samples[0].actuators.motor_count)
        .min(core_types::MAX_MOTORS)
        .min(geom.len());
    if m == 0 {
        return None;
    }
    // Patterns, mean removed (a pattern's mean is a thrust change).
    let mut pat = [vec![0.0; m], vec![0.0; m], vec![0.0; m]];
    for (j, &(fx, fy, s)) in geom.iter().take(m).enumerate() {
        pat[0][j] = -f64::from(fy);
        pat[1][j] = f64::from(fx);
        pat[2][j] = f64::from(s);
    }
    // Scaled so the motors that move most move by the coefficient.
    for p in &mut pat {
        let mean = p.iter().sum::<f64>() / m as f64;
        let top = p.iter().map(|x| (x - mean).abs()).fold(0.0, f64::max);
        for x in p.iter_mut() {
            *x = if top > 0.0 { (*x - mean) / top } else { 0.0 };
        }
    }
    let dot = |a: &[f64], b: &[f64]| a.iter().zip(b).map(|(x, y)| x * y).sum::<f64>();
    let mut ata = [[0.0; 3]; 3];
    for r in 0..3 {
        for c in 0..3 {
            ata[r][c] = dot(&pat[r], &pat[c]);
        }
    }
    let n = samples.len() as f64;
    let mut sum = vec![0.0; m];
    let mut sq = vec![0.0; m];
    let mut mins = vec![f64::INFINITY; m];
    let mut maxs = vec![f64::NEG_INFINITY; m];
    let mut up = vec![0usize; m];
    let mut low = vec![0usize; m];
    let mut energy = [0.0; 4];
    let mut split = [0.0; 3];
    let mut sat = [0usize; 5];
    let mut trace = Vec::with_capacity(samples.len());
    for o in &samples {
        let cmd: Vec<f64> = o.actuators.motors[..m]
            .iter()
            .map(|x| f64::from(*x))
            .collect();
        for (j, c) in cmd.iter().enumerate() {
            sum[j] += c;
            sq[j] += c * c;
            mins[j] = mins[j].min(*c);
            maxs[j] = maxs[j].max(*c);
            up[j] += usize::from(o.actuators.motors[j] >= hi_lim);
            low[j] += usize::from(o.actuators.motors[j] <= lo_lim);
        }
        let mean = cmd.iter().sum::<f64>() / m as f64;
        let dev: Vec<f64> = cmd.iter().map(|c| c - mean).collect();
        let atb = [dot(&pat[0], &dev), dot(&pat[1], &dev), dot(&pat[2], &dev)];
        let x = solve3(ata, atb).unwrap_or([0.0; 3]);
        let mut fit = vec![0.0; m];
        for (axis, p) in pat.iter().enumerate() {
            let part: f64 = p.iter().map(|v| (x[axis] * v).powi(2)).sum();
            energy[axis] += part;
            split[axis] += x[axis] / n;
            for (f, v) in fit.iter_mut().zip(p) {
                *f += x[axis] * v;
            }
        }
        let res: f64 = dev.iter().zip(&fit).map(|(d, f)| (d - f).powi(2)).sum();
        energy[3] += res;
        let s = o.actuators.saturation;
        for (k, on) in [s.roll, s.pitch, s.yaw, s.thrust_upper, s.thrust_lower]
            .into_iter()
            .enumerate()
        {
            sat[k] += usize::from(on);
        }
        trace.push([
            secs(o.state.t, t0),
            mean,
            x[0],
            x[1],
            x[2],
            (res / m as f64).sqrt(),
        ]);
    }
    let total: f64 = energy.iter().sum();
    let share = if total > 0.0 {
        energy.map(|e| e / total)
    } else {
        [0.0; 4]
    };
    let motors = (0..m)
        .map(|j| {
            let mean = sum[j] / n;
            Motor {
                mean,
                std: (sq[j] / n - mean * mean).max(0.0).sqrt(),
                min: mins[j],
                max: maxs[j],
                at_upper: up[j] as f64 / n,
                at_lower: low[j] as f64 / n,
            }
        })
        .collect();
    let mut dts: Vec<f64> = trace.windows(2).map(|w| w[1][0] - w[0][0]).collect();
    dts.sort_by(f64::total_cmp);
    let interval_s = dts.get(dts.len() / 2).copied().unwrap_or(0.0);
    Some(Motors {
        window: *w,
        samples: samples.len(),
        interval_s,
        limits: (IDLE_CMD, upper),
        motors,
        share,
        mean_split: split,
        saturation: sat.map(|k| k as f64 / n),
        trace,
    })
}

/// The `--motors` text.
#[must_use]
#[allow(clippy::cast_precision_loss, reason = "sample counts")]
pub fn report(r: &Motors) -> String {
    let mut out = String::new();
    let armed_s = r.samples as f64 * r.interval_s;
    let _ = writeln!(
        out,
        "motors        : window {}, {} armed output samples every {:.1} ms (about {:.1} s)",
        r.window.describe(),
        r.samples,
        1000.0 * r.interval_s,
        armed_s
    );
    let _ = writeln!(
        out,
        "  motor   mean    std     min     max    at upper (s)   at lower (s)   (limits {:.3} idle, {:.3} full)",
        r.limits.0, r.limits.1
    );
    for (j, m) in r.motors.iter().enumerate() {
        let _ = writeln!(
            out,
            "  {:<5} {:6.3} {:6.3} {:7.3} {:7.3}  {:5.1} % ({:5.2})  {:5.1} % ({:5.2})",
            j + 1,
            m.mean,
            m.std,
            m.min,
            m.max,
            100.0 * m.at_upper,
            m.at_upper * armed_s,
            100.0 * m.at_lower,
            m.at_lower * armed_s
        );
    }
    let _ = writeln!(
        out,
        "  differences between the motors: roll {:.0} %, pitch {:.0} %, yaw {:.0} %, unexplained {:.0} %",
        100.0 * r.share[0],
        100.0 * r.share[1],
        100.0 * r.share[2],
        100.0 * r.share[3]
    );
    let _ = writeln!(
        out,
        "  steady split (mean offset of the motors most involved, us on a 1000 us range): {} {:+.1}, {} {:+.1}, {} {:+.1}",
        AXES[0],
        1000.0 * r.mean_split[0],
        AXES[1],
        1000.0 * r.mean_split[1],
        AXES[2],
        1000.0 * r.mean_split[2]
    );
    let s = r.saturation;
    let _ = writeln!(
        out,
        "  allocator saturation flags: roll {:.1} %, pitch {:.1} %, yaw {:.1} %, thrust upper {:.1} %, lower {:.1} %",
        100.0 * s[0],
        100.0 * s[1],
        100.0 * s[2],
        100.0 * s[3],
        100.0 * s[4]
    );
    if r.interval_s > 0.02 {
        let _ = writeln!(
            out,
            "  outputs at {:.0} Hz: shares of samples, not of time; a cycle faster than {:.1} Hz is not resolved here (see --oscillation)",
            1.0 / r.interval_s,
            0.5 / r.interval_s
        );
    }
    out
}

/// `motors.csv`: per armed output sample.
#[must_use]
pub fn csv(r: &Motors) -> String {
    let mut s = String::from("t_s,mean,roll_coef,pitch_coef,yaw_coef,residual_rms\n");
    for t in &r.trace {
        let _ = writeln!(
            s,
            "{:.4},{:.5},{:.5},{:.5},{:.5},{:.5}",
            t[0], t[1], t[2], t[3], t[4], t[5]
        );
    }
    s
}
