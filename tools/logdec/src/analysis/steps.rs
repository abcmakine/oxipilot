// SPDX-License-Identifier: GPL-3.0-or-later
//! Step responses per axis from the stick steps in a log (roadmap C4).
//!
//! **What the setpoint is.** The log holds the RC frames, the parameters
//! and the flight mode, not the controller's setpoint; the setpoint is
//! rebuilt from them the way the core builds it
//! (`Autopilot::stick_attitude_setpoint` and the Manual branch of `step`):
//!
//! | Mode | Roll, pitch | Yaw |
//! |---|---|---|
//! | Stabilize, AltHold | angle: stick x `STAB_TILT_MAX` (pitch negated) | rate: stick x `STAB_YAW_RATE` |
//! | Manual (rate) | rate: expo(stick, `ACRO_EXPO`) x `ACRO_RATE` (pitch negated) | rate: expo(stick, `ACRO_EXPO_Y`) x `ACRO_YAW_RATE` |
//!
//! Other modes (position hold, mission, return, land) are skipped: their
//! sticks do not command an attitude or a rate.
//!
//! **A step** is a stick that sat still (within 0.03 of full deflection)
//! for 0.2 s, moved by at least 0.1 within 60 ms (or 1.5 logged RC
//! intervals, whichever is longer) and then sat still for at least 0.3 s;
//! armed and in one mode throughout. The response is followed for up to
//! 1.5 s or until the stick moves again. A step during which another
//! axis' stick moved is reported but marked not clean.
//!
//! **The response.** Rates: the raw gyro as logged, smoothed by a centred
//! moving average of about 8 ms (zero phase). Angles: the estimator's
//! attitude from the outputs, filled in between the output samples by the
//! integrated raw gyro (the gyro's bias cancels between two samples), so
//! the 25 Hz outputs of `LOG_MODE` 1 still give a 250 Hz angle.
//!
//! **What is computed**, with `y0` the response before the step and `Δ`
//! the setpoint change: the time to 63 % (`y0 + 0.63 Δ`) from the command,
//! the 10..90 % rise time, the overshoot (largest excursion past the
//! setpoint, % of `Δ`), the settling time (from the command until the
//! response stays within 5 % of `Δ`, or three times the noise before the
//! step if that is more, of its final value) and the steady error (the
//! mean of the last 30 % of the window minus the setpoint).
//!
//! **`LOG_MODE` 1:** the RC frame is logged every 100 ms and, armed,
//! as soon as a channel moved by more than 10 us, but not within 20 ms of
//! the last logged frame (schema 19, `oxi_log::pace::rc_moved`). A frame
//! that moved is therefore late only when a logged frame came less than
//! 20 ms before it, so by less than 20 ms plus one receiver interval: a
//! step whose frame before it is at least [`EXACT_AFTER_S`] older has an
//! exact command time (a receiver of 50 Hz or faster). Otherwise the
//! times from the command (63 %, settling) are ranges: from the later
//! bound (the logged frame, or the 10 % crossing if that came first) to
//! the earlier (the frame before), under 40 ms wide. The 10..90 % rise,
//! overshoot and steady error do not depend on when the stick moved.
//! `LOG_MODE` 2 logs every frame.

use std::fmt::Write as _;

use core_math::QuatExt;
use core_types::{FlightMode, Outputs};

use super::{AXES, Series, Window, gyro, median, param, secs};
use crate::Decoded;

/// What an axis' setpoint is.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Kind {
    /// A body rate, rad/s.
    Rate,
    /// An attitude angle, rad.
    Angle,
}

impl Kind {
    /// The unit shown.
    #[must_use]
    pub const fn unit(self) -> &'static str {
        match self {
            Self::Rate => "deg/s",
            Self::Angle => "deg",
        }
    }
}

/// Detection settings.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Settings {
    /// Smallest stick change that is a step (1.0 = full deflection).
    pub min_step: f64,
    /// How still a stick has to be.
    pub tolerance: f64,
    /// Still before the step, s.
    pub before_s: f64,
    /// Still after the step, s.
    pub after_s: f64,
    /// Longest response followed, s.
    pub max_window_s: f64,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            min_step: 0.1,
            tolerance: 0.03,
            before_s: 0.2,
            after_s: 0.3,
            max_window_s: 1.5,
        }
    }
}

/// One step and its response.
#[derive(Clone, PartialEq, Debug)]
pub struct Step {
    /// Body axis 0..3.
    pub axis: usize,
    /// Angle or rate.
    pub kind: Kind,
    /// The flight mode.
    pub mode: FlightMode,
    /// Time of the first logged RC frame with the new stick, s.
    pub t_s: f64,
    /// Time of the last logged frame with the old stick, s.
    pub earliest_s: f64,
    /// Whether every RC frame the core saw is in the log (the command time
    /// is `t_s` exactly).
    pub exact: bool,
    /// Time from the command to the first frame of the new level, s (0
    /// for a clean step; a hand-made step is a short ramp).
    pub ramp_s: f64,
    /// Setpoint before, rad or rad/s.
    pub from: f64,
    /// Setpoint after.
    pub to: f64,
    /// Length of the response followed, s.
    pub window_s: f64,
    /// Time to 63 %, s: `(least, most)`; equal when exact.
    pub t63_s: Option<(f64, f64)>,
    /// 10..90 % rise time, s.
    pub rise_s: Option<f64>,
    /// Overshoot, fraction of the change.
    pub overshoot: Option<f64>,
    /// Settling time, s: `(least, most)`.
    pub settle_s: Option<(f64, f64)>,
    /// Steady error (response minus setpoint), rad or rad/s.
    pub steady_error: Option<f64>,
    /// No other stick moved.
    pub clean: bool,
    /// Time since `t_s`, setpoint, response (rad or rad/s).
    pub trace: Vec<[f64; 3]>,
}

/// The step-response report.
#[derive(Clone, PartialEq, Debug)]
pub struct Steps {
    /// The window.
    pub window: Window,
    /// `LOG_MODE` of the log.
    pub log_mode: Option<i32>,
    /// Logged RC rate (median), Hz.
    pub rc_hz: Option<f64>,
    /// Whether command times are exact (every RC frame logged).
    pub exact: bool,
    /// The steps, in time order.
    pub steps: Vec<Step>,
}

const RC_AXIS: [usize; 3] = [0, 1, 3];

/// `LOG_MODE` 1: a step's logged frame is its command time when the frame
/// before it is this much older, s: the change rule's 20 ms gap plus one
/// interval of a 50 Hz receiver.
pub const EXACT_AFTER_S: f64 = 2.0 * oxi_log::pace::RC_CHANGE_GAP_MS as f64 / 1000.0;
const MAP: [&str; 4] = ["RC_MAP_ROLL", "RC_MAP_PITCH", "RC_MAP_THR", "RC_MAP_YAW"];

fn expo(x: f64, e: f64) -> f64 {
    let e = if e.is_finite() {
        e.clamp(0.0, 1.0)
    } else {
        0.0
    };
    let x = x.clamp(-1.0, 1.0);
    (1.0 - e) * x + e * x * x * x
}

/// The setpoint the core makes of `stick` on `axis` in `mode`.
fn setpoint(d: &Decoded, mode: FlightMode, axis: usize, stick: f64, t: f64) -> Option<(Kind, f64)> {
    let p = |n: &str| param(d, n, t).unwrap_or(0.0);
    match mode {
        FlightMode::Stabilize | FlightMode::AltHold => Some(match axis {
            0 => (Kind::Angle, stick * p("STAB_TILT_MAX").to_radians()),
            1 => (Kind::Angle, -stick * p("STAB_TILT_MAX").to_radians()),
            _ => (Kind::Rate, stick * p("STAB_YAW_RATE").to_radians()),
        }),
        FlightMode::Manual => Some(match axis {
            0 => (
                Kind::Rate,
                expo(stick, p("ACRO_EXPO")) * p("ACRO_RATE").to_radians(),
            ),
            1 => (
                Kind::Rate,
                -expo(stick, p("ACRO_EXPO")) * p("ACRO_RATE").to_radians(),
            ),
            _ => (
                Kind::Rate,
                expo(stick, p("ACRO_EXPO_Y")) * p("ACRO_YAW_RATE").to_radians(),
            ),
        }),
        _ => None,
    }
}

/// RC frames as `(t, sticks [roll, pitch, thr, yaw])`, link-lost frames
/// left out.
fn sticks(d: &Decoded) -> Vec<(f64, [f64; 4])> {
    let t0 = d.t0();
    let mut v: Vec<(f64, [f64; 4])> =
        d.rc.iter()
            .filter(|r| !r.link.failsafe)
            .filter_map(|r| {
                let t = secs(r.t, t0);
                let mut s = [0.0; 4];
                for (k, name) in MAP.iter().enumerate() {
                    #[allow(
                        clippy::cast_possible_truncation,
                        clippy::cast_sign_loss,
                        reason = "channel numbers are small"
                    )]
                    let ch = (param(d, name, t).unwrap_or(0.0) as i64 - 1).max(0) as usize;
                    s[k] = f64::from(r.normalized(ch)?);
                }
                Some((t, s))
            })
            .collect();
    v.sort_by(|a, b| a.0.total_cmp(&b.0));
    v
}

/// The outputs between `a` and `b` s.
fn outputs_in(d: &Decoded, a: f64, b: f64) -> Vec<&Outputs> {
    let t0 = d.t0();
    d.outputs
        .iter()
        .filter(|o| {
            let t = secs(o.state.t, t0);
            t >= a && t <= b
        })
        .collect()
}

/// A centred moving average of `k` samples (odd).
fn smooth(y: &[f64], k: usize) -> Vec<f64> {
    let h = k / 2;
    (0..y.len())
        .map(|i| {
            let lo = i.saturating_sub(h);
            let hi = (i + h).min(y.len() - 1);
            #[allow(clippy::cast_precision_loss, reason = "short windows")]
            let n = (hi - lo + 1) as f64;
            y[lo..=hi].iter().sum::<f64>() / n
        })
        .collect()
}

/// Body rate on `axis` between `a` and `b`, smoothed over about 8 ms.
#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "small sample counts"
)]
fn rate_response(g: &Series, axis: usize, a: f64, b: f64) -> (Vec<f64>, Vec<f64>) {
    let dt = g.median_dt().unwrap_or(0.001);
    let mut k = (0.008 / dt).round().max(1.0) as usize;
    if k.is_multiple_of(2) {
        k += 1;
    }
    let idx: Vec<usize> = (0..g.t.len())
        .filter(|&i| g.t[i] >= a && g.t[i] <= b)
        .collect();
    let t: Vec<f64> = idx.iter().map(|&i| g.t[i]).collect();
    let y: Vec<f64> = idx.iter().map(|&i| g.v[i][axis]).collect();
    (t, smooth(&y, k))
}

/// Linear interpolation of `(x, y)` (sorted by `x`) at `t`.
fn lerp_at(x: &[f64], y: &[f64], t: f64) -> Option<f64> {
    let j = x.partition_point(|v| *v <= t);
    if j == 0 || j > x.len() {
        return None;
    }
    if j == x.len() {
        return (x[j - 1] == t).then(|| y[j - 1]);
    }
    let (x0, x1) = (x[j - 1], x[j]);
    let a = if x1 > x0 { (t - x0) / (x1 - x0) } else { 0.0 };
    Some(y[j - 1] + a * (y[j] - y[j - 1]))
}

/// Roll (`axis` 0) or pitch (1) angle between `a` and `b`: the outputs'
/// attitude, filled in between its samples by the integrated gyro.
fn angle_response(d: &Decoded, g: &Series, axis: usize, a: f64, b: f64) -> (Vec<f64>, Vec<f64>) {
    let t0 = d.t0();
    let margin = 0.2;
    let outs = outputs_in(d, a - margin, b + margin);
    let to: Vec<f64> = outs.iter().map(|o| secs(o.state.t, t0)).collect();
    let ao: Vec<f64> = outs
        .iter()
        .map(|o| {
            let e = o.state.att.to_euler();
            f64::from(if axis == 0 { e.x } else { e.y })
        })
        .collect();
    let idx: Vec<usize> = (0..g.t.len())
        .filter(|&i| g.t[i] >= a - margin && g.t[i] <= b + margin)
        .collect();
    let tg: Vec<f64> = idx.iter().map(|&i| g.t[i]).collect();
    let mut integral = vec![0.0; tg.len()];
    for k in 1..tg.len() {
        let (i0, i1) = (idx[k - 1], idx[k]);
        integral[k] = integral[k - 1] + 0.5 * (g.v[i0][axis] + g.v[i1][axis]) * (tg[k] - tg[k - 1]);
    }
    let go: Vec<Option<f64>> = to.iter().map(|t| lerp_at(&tg, &integral, *t)).collect();
    let mut t = Vec::new();
    let mut y = Vec::new();
    for (k, &tk) in tg.iter().enumerate() {
        if tk < a || tk > b {
            continue;
        }
        let j = to.partition_point(|v| *v <= tk);
        if j == 0 || j >= to.len() {
            continue;
        }
        let (Some(g0), Some(g1)) = (go[j - 1], go[j]) else {
            continue;
        };
        let span = to[j] - to[j - 1];
        let f = if span > 0.0 {
            (tk - to[j - 1]) / span
        } else {
            0.0
        };
        let att = ao[j - 1] + f * (ao[j] - ao[j - 1]);
        let lin = g0 + f * (g1 - g0);
        t.push(tk);
        y.push(att + integral[k] - lin);
    }
    (t, y)
}

/// The first time after `from` that `r` reaches `level`, interpolated.
fn crossing(t: &[f64], r: &[f64], from: f64, level: f64) -> Option<f64> {
    let sign = if level >= 0.0 { 1.0 } else { -1.0 };
    for i in 1..t.len() {
        if t[i] < from {
            continue;
        }
        if sign * r[i] >= sign * level {
            let (a, b) = (r[i - 1], r[i]);
            if t[i - 1] >= from && (b - a).abs() > f64::EPSILON {
                let f = ((level - a) / (b - a)).clamp(0.0, 1.0);
                return Some(t[i - 1] + f * (t[i] - t[i - 1]));
            }
            return Some(t[i]);
        }
    }
    None
}

struct Metrics {
    t63: Option<f64>,
    t10: Option<f64>,
    rise: Option<f64>,
    overshoot: Option<f64>,
    settle: Option<f64>,
    steady: Option<f64>,
}

#[allow(clippy::cast_precision_loss, reason = "sample counts")]
fn metrics(t: &[f64], y: &[f64], pre_end: f64, end: f64, s0: f64, s1: f64) -> Option<Metrics> {
    let pre: Vec<f64> = (0..t.len())
        .filter(|&i| t[i] >= pre_end - 0.1 && t[i] < pre_end)
        .map(|i| y[i])
        .collect();
    if pre.len() < 3 {
        return None;
    }
    let n = pre.len() as f64;
    let y0 = pre.iter().sum::<f64>() / n;
    let sd = (pre.iter().map(|v| (v - y0).powi(2)).sum::<f64>() / n).sqrt();
    let delta = s1 - s0;
    if delta.abs() < f64::EPSILON {
        return None;
    }
    let r: Vec<f64> = y.iter().map(|v| (v - y0) / delta).collect();
    let t63 = crossing(t, &r, pre_end, 0.63);
    let t10 = crossing(t, &r, pre_end, 0.1);
    let t90 = crossing(t, &r, pre_end, 0.9);
    let post: Vec<usize> = (0..t.len())
        .filter(|&i| t[i] >= pre_end && t[i] <= end)
        .collect();
    let overshoot = post
        .iter()
        .map(|&i| r[i])
        .fold(None, |m: Option<f64>, v| Some(m.map_or(v, |m| m.max(v))))
        .map(|m| (m - 1.0).max(0.0));
    let tail_from = end - 0.3 * (end - pre_end);
    let tail: Vec<f64> = post
        .iter()
        .filter(|&&i| t[i] >= tail_from)
        .map(|&i| y[i])
        .collect();
    let y_ss = (!tail.is_empty()).then(|| tail.iter().sum::<f64>() / tail.len() as f64);
    let settle = y_ss.and_then(|ss| {
        let band = (0.05 * delta.abs()).max(3.0 * sd);
        let last_out = post.iter().rposition(|&i| (y[i] - ss).abs() > band);
        match last_out {
            None => post.first().map(|&i| t[i]),
            Some(k) if k + 1 < post.len() => Some(t[post[k + 1]]),
            Some(_) => None,
        }
    });
    Some(Metrics {
        t63,
        t10,
        rise: t10.zip(t90).map(|(a, b)| b - a),
        overshoot,
        settle,
        steady: y_ss.map(|ss| ss - s1),
    })
}

/// Finds the steps in `w` and measures each.
#[must_use]
#[allow(clippy::too_many_lines, reason = "one pass over the runs")]
pub fn analyse(d: &Decoded, w: &Window, s: Settings) -> Steps {
    let rc = sticks(d);
    let mut dts: Vec<f64> = rc
        .windows(2)
        .map(|p| p[1].0 - p[0].0)
        .filter(|x| *x > 0.0)
        .collect();
    dts.sort_by(f64::total_cmp);
    let rc_dt = dts.get(dts.len() / 2).copied();
    let exact = d.log_mode() != Some(1);
    let g = gyro(
        d,
        &Window {
            from_s: w.from_s - 1.0,
            to_s: w.to_s + 1.0,
            ..*w
        },
    );
    let transition = (1.5 * rc_dt.unwrap_or(0.02)).max(0.06);
    let mut steps = Vec::new();
    for (axis, &ch) in RC_AXIS.iter().enumerate() {
        // Runs of a still stick: (first index, last index).
        let mut runs: Vec<(usize, usize)> = Vec::new();
        for i in 0..rc.len() {
            match runs.last_mut() {
                Some(r) if (rc[i].1[ch] - rc[r.0].1[ch]).abs() <= s.tolerance => r.1 = i,
                _ => runs.push((i, i)),
            }
        }
        let dur = |r: (usize, usize)| rc[r.1].0 - rc[r.0].0;
        let level = |r: (usize, usize)| {
            #[allow(clippy::cast_precision_loss, reason = "run lengths")]
            let n = (r.1 - r.0 + 1) as f64;
            (r.0..=r.1).map(|i| rc[i].1[ch]).sum::<f64>() / n
        };
        for a in 0..runs.len() {
            let ra = runs[a];
            if dur(ra) < s.before_s || ra.1 + 1 >= rc.len() {
                continue;
            }
            let Some(rb) = runs[a + 1..].iter().copied().find(|r| dur(*r) >= s.after_s) else {
                continue;
            };
            let t_prev = rc[ra.1].0;
            let t_cmd = rc[ra.1 + 1].0;
            let t_level = rc[rb.0].0;
            if t_level - t_prev > transition || (level(rb) - level(ra)).abs() < s.min_step {
                continue;
            }
            if !w.contains(t_cmd) {
                continue;
            }
            // Normal mode: a frame that moved is logged at once unless a
            // logged frame came less than the gap before it.
            let exact = exact || t_cmd - t_prev >= EXACT_AFTER_S;
            // The other sticks: the response is followed until one moves.
            let others: Vec<usize> = [0usize, 1, 3].into_iter().filter(|&c| c != ch).collect();
            let base = rc[ra.1].1;
            let moved = |f: &(f64, [f64; 4])| {
                others
                    .iter()
                    .any(|&c| (f.1[c] - base[c]).abs() > s.tolerance)
            };
            let other_move = rc[ra.1 + 1..]
                .iter()
                .find(|f| moved(f))
                .map_or(f64::INFINITY, |f| f.0);
            let end = rc[rb.1]
                .0
                .min(t_cmd + s.max_window_s)
                .min(w.to_s)
                .min(other_move);
            let clean = other_move >= t_cmd + s.after_s
                && !rc[ra.0..=ra.1]
                    .iter()
                    .any(|f| f.0 >= t_prev - s.before_s && moved(f));
            if end - t_cmd < s.after_s {
                continue;
            }
            let outs = outputs_in(d, t_prev - s.before_s, end);
            let Some(first) = outs.first() else { continue };
            let mode = first.mode;
            if !outs.iter().all(|o| o.is_armed() && o.mode == mode) {
                continue;
            }
            let (Some((kind, from)), Some((_, to))) = (
                setpoint(d, mode, axis, level(ra), t_cmd),
                setpoint(d, mode, axis, level(rb), t_cmd),
            ) else {
                continue;
            };
            let pre_end = if exact { t_cmd } else { t_prev };
            let (t, y) = match kind {
                Kind::Rate => rate_response(&g, axis, pre_end - 0.15, end),
                Kind::Angle => angle_response(d, &g, axis, pre_end - 0.15, end),
            };
            let Some(m) = metrics(&t, &y, pre_end, end, from, to) else {
                continue;
            };
            // Command time bounds: exactly t_cmd, or between the frame
            // before and the earlier of the frame and the 10 % crossing.
            let latest = if exact {
                t_cmd
            } else {
                m.t10.map_or(t_cmd, |x| x.min(t_cmd))
            };
            let earliest = if exact { t_cmd } else { t_prev };
            let range = |x: Option<f64>| x.map(|x| (x - latest, x - earliest));
            let trace = t
                .iter()
                .zip(&y)
                .filter(|(tk, _)| **tk >= pre_end - 0.1)
                .map(|(tk, yk)| [tk - t_cmd, if *tk < t_cmd { from } else { to }, *yk])
                .collect();
            steps.push(Step {
                axis,
                kind,
                mode,
                t_s: t_cmd,
                earliest_s: t_prev,
                exact,
                ramp_s: t_level - t_cmd,
                from,
                to,
                window_s: end - t_cmd,
                t63_s: range(m.t63),
                rise_s: m.rise,
                overshoot: m.overshoot,
                settle_s: range(m.settle),
                steady_error: m.steady,
                clean,
                trace,
            });
        }
    }
    steps.sort_by(|a, b| a.t_s.total_cmp(&b.t_s));
    Steps {
        window: *w,
        log_mode: d.log_mode(),
        rc_hz: rc_dt.map(|x| 1.0 / x),
        exact,
        steps,
    }
}

fn ms_range(r: Option<(f64, f64)>) -> String {
    match r {
        None => "-".into(),
        Some((a, b)) if (b - a).abs() < 0.0005 => format!("{:.0}", 1000.0 * a),
        Some((a, b)) => format!("{:.0}..{:.0}", 1000.0 * a, 1000.0 * b),
    }
}

fn opt(x: Option<f64>, scale: f64, prec: usize) -> String {
    x.map_or_else(|| "-".into(), |v| format!("{:.prec$}", v * scale))
}

/// Per-axis summary: steps, median t63 (middle of each range), median
/// 10..90 rise, overshoot, settling, steady error.
#[must_use]
pub fn summary(r: &Steps) -> Vec<String> {
    let mut out = Vec::new();
    for (axis, name) in AXES.iter().enumerate() {
        let all: Vec<&Step> = r.steps.iter().filter(|s| s.axis == axis).collect();
        let clean: Vec<&Step> = all.iter().copied().filter(|s| s.clean).collect();
        let use_: &[&Step] = if clean.is_empty() { &all } else { &clean };
        if use_.is_empty() {
            out.push(format!("{name:<5}: no step"));
            continue;
        }
        let k = use_[0].kind;
        let mid = |x: Option<(f64, f64)>| x.map_or(f64::NAN, |(a, b)| 0.5 * (a + b));
        let lo = |x: Option<(f64, f64)>| x.map_or(f64::NAN, |(a, _)| a);
        let hi = |x: Option<(f64, f64)>| x.map_or(f64::NAN, |(_, b)| b);
        let col = |f: &dyn Fn(&Step) -> f64| median(&use_.iter().map(|s| f(s)).collect::<Vec<_>>());
        let t63 = if r.exact {
            opt(col(&|s| mid(s.t63_s)), 1000.0, 0)
        } else {
            format!(
                "{}..{}",
                opt(col(&|s| lo(s.t63_s)), 1000.0, 0),
                opt(col(&|s| hi(s.t63_s)), 1000.0, 0)
            )
        };
        out.push(format!(
            "{name:<5}: {} steps ({} clean), {} mode{}; median t63 {} ms, 10..90 {} ms, overshoot {} %, settle {} ms, steady error {} {}",
            all.len(),
            clean.len(),
            match k {
                Kind::Rate => "rate",
                Kind::Angle => "angle",
            },
            if clean.is_empty() { ", none clean: all used" } else { "" },
            t63,
            opt(col(&|s| s.rise_s.unwrap_or(f64::NAN)), 1000.0, 0),
            opt(col(&|s| s.overshoot.unwrap_or(f64::NAN)), 100.0, 1),
            opt(col(&|s| mid(s.settle_s)), 1000.0, 0),
            opt(col(&|s| s.steady_error.unwrap_or(f64::NAN)), 180.0 / core::f64::consts::PI, 2),
            k.unit()
        ));
    }
    out
}

/// The `--steps` text.
#[must_use]
pub fn report(r: &Steps) -> String {
    let mut out = String::new();
    let rc = r.rc_hz.map_or_else(
        || "no RC frames".to_owned(),
        |h| format!("RC {h:.1} Hz in the log"),
    );
    let _ = writeln!(
        out,
        "step response : window {}, {rc}, {}",
        r.window.describe(),
        if r.exact {
            "every frame the core saw: command times exact"
        } else {
            "LOG_MODE 1 logs a frame on a stick move (20 ms apart) and every 100 ms: a command time is exact when the frame before it is 40 ms older, else a range"
        }
    );
    let _ = writeln!(
        out,
        "  #   axis   t s       mode        setpoint                 t63 ms    10-90 ms  overshoot  settle ms   steady error  clean"
    );
    for (i, s) in r.steps.iter().enumerate() {
        let k = 180.0 / core::f64::consts::PI;
        let _ = writeln!(
            out,
            "  {:<3} {:<6} {:<9.3} {:<11} {:>6.1} -> {:>6.1} {:<6} {:>9} {:>9}  {:>7} %  {:>9}   {:>8} {:<5}  {}",
            i + 1,
            AXES[s.axis],
            s.t_s,
            format!("{:?}", s.mode),
            s.from * k + 0.0, // no "-0.0"
            s.to * k + 0.0,
            s.kind.unit(),
            ms_range(s.t63_s),
            opt(s.rise_s, 1000.0, 0),
            opt(s.overshoot, 100.0, 1),
            ms_range(s.settle_s),
            opt(s.steady_error, k, 2),
            s.kind.unit(),
            if s.clean { "yes" } else { "no" }
        );
    }
    if r.steps.is_empty() {
        let _ = writeln!(
            out,
            "  no stick step found (a stick still for 0.2 s, a move of at least 10 % of full deflection, still again for 0.3 s; armed, Stabilize, AltHold or Manual)"
        );
    }
    let _ = writeln!(out, "  summary:");
    for l in summary(r) {
        let _ = writeln!(out, "    {l}");
    }
    let _ = writeln!(
        out,
        "  setpoints rebuilt from the sticks, the mode and the parameters; roll/pitch in Stabilize and AltHold are angle steps (attitude loop and rate loop together); the rate loop's own target is in the outputs (rate_sp in outputs.csv, --oscillation)"
    );
    if !r.exact {
        let _ = writeln!(
            out,
            "  LOG_MODE 1: a range means the stick moved within 40 ms before its logged frame; 10-90 %, overshoot and steady error are exact either way; LOG_MODE 2 makes every command time exact"
        );
    }
    out
}

/// `steps.csv`: one row per step.
#[must_use]
pub fn csv(r: &Steps) -> String {
    let mut s = String::from(
        "step,axis,kind,mode,t_s,earliest_s,exact,ramp_s,from,to,unit,window_s,t63_min_s,t63_max_s,rise_10_90_s,overshoot_pct,settle_min_s,settle_max_s,steady_error,clean\n",
    );
    let k = 180.0 / core::f64::consts::PI;
    let f = |x: Option<f64>| x.map_or(String::new(), |v| format!("{v:.5}"));
    for (i, st) in r.steps.iter().enumerate() {
        let _ = writeln!(
            s,
            "{},{},{:?},{:?},{:.4},{:.4},{},{:.4},{:.4},{:.4},{},{:.4},{},{},{},{},{},{},{},{}",
            i + 1,
            AXES[st.axis],
            st.kind,
            st.mode,
            st.t_s,
            st.earliest_s,
            u8::from(st.exact),
            st.ramp_s,
            st.from * k,
            st.to * k,
            st.kind.unit(),
            st.window_s,
            f(st.t63_s.map(|x| x.0)),
            f(st.t63_s.map(|x| x.1)),
            f(st.rise_s),
            f(st.overshoot.map(|x| 100.0 * x)),
            f(st.settle_s.map(|x| x.0)),
            f(st.settle_s.map(|x| x.1)),
            f(st.steady_error.map(|x| x * k)),
            u8::from(st.clean)
        );
    }
    s
}

/// `step_traces.csv`: per step the setpoint and the response against the
/// time since the command (deg or deg/s), for plotting.
#[must_use]
pub fn traces_csv(r: &Steps) -> String {
    let mut s = String::from("step,axis,t_rel_s,setpoint,response\n");
    let k = 180.0 / core::f64::consts::PI;
    for (i, st) in r.steps.iter().enumerate() {
        for p in &st.trace {
            let _ = writeln!(
                s,
                "{},{},{:.4},{:.4},{:.4}",
                i + 1,
                AXES[st.axis],
                p[0],
                p[1] * k,
                p[2] * k
            );
        }
    }
    s
}
