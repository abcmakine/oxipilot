// SPDX-License-Identifier: BSD-3-Clause
//! Judging a flight from its log (roadmap C4 and C8): step responses per
//! axis ([`steps`]), gyro and accelerometer spectra with a `GYRO_LPF_HZ`
//! recommendation ([`vibration`]), sustained narrow-band oscillation of the
//! body rates ([`oscillation`]) and the motor outputs ([`motors`]).
//!
//! Every analysis works on the armed part of the log unless a window is
//! given, and on both kinds of board log: `LOG_MODE` 1 (IMU 250 Hz, RC
//! 10 Hz, outputs 25 Hz) and `LOG_MODE` 2 / SITL (every input of every
//! step). What the normal mode cannot show is said in each report.
//! Times are seconds since the log's first step, as in the CSV files.

pub mod motors;
pub mod oscillation;
pub mod steps;
pub mod vibration;

use core_autopilot::params::Table as _;
use core_types::{ParamValue, Timestamp};

use crate::Decoded;

/// Seconds since `t0`.
#[allow(
    clippy::cast_precision_loss,
    reason = "µs fit an f64 mantissa for any flight"
)]
pub(crate) fn secs(t: Timestamp, t0: Timestamp) -> f64 {
    (t.as_micros() as f64 - t0.as_micros() as f64) * 1e-6
}

/// How the analysed window was chosen.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum WindowSource {
    /// `--from` / `--to`.
    Given,
    /// From the first armed output to the last.
    Armed,
    /// The whole log (it never shows the vehicle armed).
    Whole,
}

/// The analysed time window, s since the first step.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Window {
    /// Start, s.
    pub from_s: f64,
    /// End, s.
    pub to_s: f64,
    /// How it was chosen.
    pub source: WindowSource,
}

impl Window {
    /// Whether `t` (s) is inside.
    #[must_use]
    pub fn contains(&self, t: f64) -> bool {
        t >= self.from_s && t <= self.to_s
    }

    /// One line for a report.
    #[must_use]
    pub fn describe(&self) -> String {
        let how = match self.source {
            WindowSource::Given => "as given",
            WindowSource::Armed => "the armed part",
            WindowSource::Whole => "the whole log: never armed",
        };
        format!("{:.3} .. {:.3} s ({how})", self.from_s, self.to_s)
    }
}

/// The spans in which the outputs show the vehicle armed, s.
#[must_use]
pub fn armed_spans(d: &Decoded) -> Vec<(f64, f64)> {
    let t0 = d.t0();
    let mut out: Vec<(f64, f64)> = Vec::new();
    let mut open: Option<(f64, f64)> = None;
    for o in &d.outputs {
        let t = secs(o.state.t, t0);
        match (&mut open, o.is_armed()) {
            (Some(span), true) => span.1 = t,
            (None, true) => open = Some((t, t)),
            (Some(span), false) => {
                out.push(*span);
                open = None;
            }
            (None, false) => {}
        }
    }
    out.extend(open);
    out
}

/// The window: `from`/`to` where given; otherwise the armed part (first
/// armed output to the last); a log never armed: the whole log.
#[must_use]
pub fn window(d: &Decoded, from: Option<f64>, to: Option<f64>) -> Window {
    let t0 = d.t0();
    let end = d
        .last_step
        .max(d.outputs.last().map(|o| o.state.t))
        .map_or(0.0, |t| secs(t, t0));
    let armed = armed_spans(d);
    let (a, b, source) = match (armed.first(), armed.last()) {
        (Some(f), Some(l)) => (f.0, l.1, WindowSource::Armed),
        _ => (0.0, end, WindowSource::Whole),
    };
    if from.is_some() || to.is_some() {
        Window {
            from_s: from.unwrap_or(0.0),
            to_s: to.unwrap_or(end),
            source: WindowSource::Given,
        }
    } else {
        Window {
            from_s: a,
            to_s: b,
            source,
        }
    }
}

/// The value of parameter `name` at `t_s`: the header's start-up value,
/// then the changes logged up to `t_s`. Without a header, the default.
#[must_use]
pub fn param(d: &Decoded, name: &str, t_s: f64) -> Option<f64> {
    let defaults = core_autopilot::params::Params::DEFAULT;
    let table = d.headers.first().map_or(&defaults, |h| &h.params);
    let i = table.index_of(&core_types::ParamId::from_name(name))?;
    let mut v = table.get(i);
    let t0 = d.t0();
    for (t, n, val) in &d.param_changes {
        if n == name && secs(*t, t0) <= t_s {
            v = Some(*val);
        }
    }
    match v? {
        ParamValue::F32(f) => Some(f64::from(f)),
        ParamValue::I32(i) => Some(f64::from(i)),
        ParamValue::Bool(b) => Some(if b { 1.0 } else { 0.0 }),
    }
}

/// A three-axis time series, sorted by time, no repeated times.
#[derive(Clone, Debug, Default)]
pub struct Series {
    /// Times, s.
    pub t: Vec<f64>,
    /// Values per sample, `[x, y, z]`.
    pub v: Vec<[f64; 3]>,
}

impl Series {
    /// The median interval between samples, s.
    #[must_use]
    pub fn median_dt(&self) -> Option<f64> {
        let mut dts: Vec<f64> = self
            .t
            .windows(2)
            .map(|w| w[1] - w[0])
            .filter(|d| *d > 0.0)
            .collect();
        if dts.is_empty() {
            return None;
        }
        dts.sort_by(f64::total_cmp);
        Some(dts[dts.len() / 2])
    }
}

/// Which IMU the analyses use: the one with the most samples.
fn main_imu(d: &Decoded) -> Option<u8> {
    let mut counts = [0usize; 256];
    for (_, s) in &d.imu {
        counts[usize::from(s.id.0)] += 1;
    }
    let (id, n) = counts.iter().enumerate().max_by_key(|(_, n)| **n)?;
    (*n > 0).then(|| u8::try_from(id).unwrap_or(0))
}

fn imu_series(d: &Decoded, w: &Window, gyro: bool) -> Series {
    let t0 = d.t0();
    let id = main_imu(d);
    let mut pts: Vec<(f64, [f64; 3])> = d
        .imu
        .iter()
        .filter(|(_, s)| Some(s.id.0) == id)
        .map(|(_, s)| {
            let v = if gyro { s.gyro_rps } else { s.accel_mps2 };
            (
                secs(s.t, t0),
                [f64::from(v.x), f64::from(v.y), f64::from(v.z)],
            )
        })
        .filter(|(t, v)| w.contains(*t) && v.iter().all(|x| x.is_finite()))
        .collect();
    pts.sort_by(|a, b| a.0.total_cmp(&b.0));
    pts.dedup_by(|a, b| a.0 == b.0);
    Series {
        t: pts.iter().map(|p| p.0).collect(),
        v: pts.iter().map(|p| p.1).collect(),
    }
}

/// Body rates (raw gyro as logged, before the core's filters), rad/s.
#[must_use]
pub fn gyro(d: &Decoded, w: &Window) -> Series {
    imu_series(d, w, true)
}

/// Specific force (raw accelerometer), m/s².
#[must_use]
pub fn accel(d: &Decoded, w: &Window) -> Series {
    imu_series(d, w, false)
}

/// A stretch of a series resampled to a uniform grid.
#[derive(Clone, Debug)]
pub struct Chunk {
    /// Time of the first grid point, s.
    pub t0: f64,
    /// Values on the grid.
    pub v: Vec<[f64; 3]>,
}

/// `s` on a uniform grid at its median rate, by linear interpolation; a
/// hole longer than three intervals starts a new chunk. `None` without
/// two samples.
#[must_use]
#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "grid counts are small and positive"
)]
pub fn uniform(s: &Series) -> Option<(f64, Vec<Chunk>)> {
    let dt = s.median_dt()?;
    let mut chunks = Vec::new();
    let mut start = 0;
    for i in 1..=s.t.len() {
        let split = i == s.t.len() || s.t[i] - s.t[i - 1] > 3.0 * dt;
        if !split {
            continue;
        }
        let (t, v) = (&s.t[start..i], &s.v[start..i]);
        start = i;
        if t.len() < 2 {
            continue;
        }
        let n = ((t[t.len() - 1] - t[0]) / dt).floor() as usize + 1;
        let mut out = Vec::with_capacity(n);
        let mut j = 0;
        for k in 0..n {
            #[allow(clippy::cast_precision_loss, reason = "grid index")]
            let tk = t[0] + k as f64 * dt;
            while j + 2 < t.len() && t[j + 1] < tk {
                j += 1;
            }
            let span = t[j + 1] - t[j];
            let a = if span > 0.0 {
                ((tk - t[j]) / span).clamp(0.0, 1.0)
            } else {
                0.0
            };
            out.push([0, 1, 2].map(|c| v[j][c] + a * (v[j + 1][c] - v[j][c])));
        }
        chunks.push(Chunk { t0: t[0], v: out });
    }
    Some((1.0 / dt, chunks))
}

/// In-place radix-2 FFT; `re.len()` must be a power of two (other lengths
/// are left untouched).
pub(crate) fn fft(re: &mut [f64], im: &mut [f64]) {
    let n = re.len();
    if n < 2 || !n.is_power_of_two() || im.len() != n {
        return;
    }
    let mut j = 0;
    for i in 1..n {
        let mut bit = n >> 1;
        while j & bit != 0 {
            j ^= bit;
            bit >>= 1;
        }
        j |= bit;
        if i < j {
            re.swap(i, j);
            im.swap(i, j);
        }
    }
    let mut len = 2;
    while len <= n {
        #[allow(clippy::cast_precision_loss, reason = "FFT lengths are small")]
        let ang = -core::f64::consts::TAU / len as f64;
        let (wr, wi) = (ang.cos(), ang.sin());
        for start in (0..n).step_by(len) {
            let (mut cr, mut ci) = (1.0f64, 0.0f64);
            for k in 0..len / 2 {
                let (a, b) = (start + k, start + k + len / 2);
                let tr = re[b] * cr - im[b] * ci;
                let ti = re[b] * ci + im[b] * cr;
                re[b] = re[a] - tr;
                im[b] = im[a] - ti;
                re[a] += tr;
                im[a] += ti;
                let r = cr * wr - ci * wi;
                ci = cr * wi + ci * wr;
                cr = r;
            }
        }
        len <<= 1;
    }
}

/// A periodic Hann window of `n` points.
pub(crate) fn hann(n: usize) -> Vec<f64> {
    (0..n)
        .map(|k| {
            #[allow(clippy::cast_precision_loss, reason = "window lengths are small")]
            let x = k as f64 / n as f64;
            0.5 - 0.5 * (core::f64::consts::TAU * x).cos()
        })
        .collect()
}

/// `|X_k|²` for `k` in `0..=n/2` of one segment, mean removed, window `w`.
pub(crate) fn power(seg: &[f64], w: &[f64]) -> Vec<f64> {
    let n = seg.len();
    #[allow(clippy::cast_precision_loss, reason = "segment lengths are small")]
    let mean = seg.iter().sum::<f64>() / n as f64;
    let mut re: Vec<f64> = seg.iter().zip(w).map(|(x, w)| (x - mean) * w).collect();
    let mut im = vec![0.0; n];
    fft(&mut re, &mut im);
    (0..=n / 2).map(|k| re[k] * re[k] + im[k] * im[k]).collect()
}

/// Segment length for spectra: the power of two nearest one second at
/// `rate_hz` (256 at 250 Hz, 1024 at 1 kHz): about 1 Hz bins.
#[must_use]
#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "rates are small and positive"
)]
pub fn segment_len(rate_hz: f64) -> usize {
    let n = rate_hz.max(64.0).round() as usize;
    let up = n.next_power_of_two();
    let down = up / 2;
    if n - down < up - n { down } else { up }.clamp(64, 4096)
}

/// The amplitude of a sinusoid at bin `k` of a Hann-windowed power
/// spectrum `p` (`wsum`: sum of the window): the main lobe's power over the
/// window's noise bandwidth (1.5 bins), so it holds between bins too.
pub(crate) fn lobe_amplitude(p: &[f64], k: usize, wsum: f64) -> f64 {
    let lo = k.saturating_sub(1);
    let hi = (k + 1).min(p.len() - 1);
    let pw: f64 = p[lo..=hi].iter().sum();
    2.0 * (pw / 1.5).sqrt() / wsum
}

/// The frequency of a peak at bin `k`, refined by a parabola through the
/// bin and its neighbours (amplitudes `a`), in bins.
pub(crate) fn refine(a: &[f64], k: usize) -> f64 {
    #[allow(clippy::cast_precision_loss, reason = "bin index")]
    let kf = k as f64;
    if k == 0 || k + 1 >= a.len() {
        return kf;
    }
    let (l, c, r) = (a[k - 1], a[k], a[k + 1]);
    let den = l - 2.0 * c + r;
    if den.abs() < f64::EPSILON {
        return kf;
    }
    kf + (0.5 * (l - r) / den).clamp(-0.5, 0.5)
}

/// Magnitude of the core's second-order Butterworth low-pass at `f_hz`
/// for cutoff `c_hz` (`core_math::filter::LowPass2`).
#[must_use]
pub fn lowpass_gain(f_hz: f64, c_hz: f64) -> f64 {
    if c_hz <= 0.0 {
        return 1.0;
    }
    1.0 / (1.0 + (f_hz / c_hz).powi(4)).sqrt()
}

/// The median of `v` (`None` if empty).
#[must_use]
pub fn median(v: &[f64]) -> Option<f64> {
    let mut s: Vec<f64> = v.iter().copied().filter(|x| x.is_finite()).collect();
    if s.is_empty() {
        return None;
    }
    s.sort_by(f64::total_cmp);
    let n = s.len();
    Some(if n % 2 == 1 {
        s[n / 2]
    } else {
        0.5 * (s[n / 2 - 1] + s[n / 2])
    })
}

/// The names of the body axes.
pub const AXES: [&str; 3] = ["roll", "pitch", "yaw"];
