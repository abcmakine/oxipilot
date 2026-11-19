// SPDX-License-Identifier: GPL-3.0-or-later
//! Vibration: gyro and accelerometer spectra over a window, the strongest
//! lines per axis, the noise in frequency bands, and a `GYRO_LPF_HZ`
//! recommendation with its reasoning (roadmap C8).
//!
//! Welch's method: the series is put on a uniform grid at its logged rate,
//! cut into segments of about one second (256 samples at 250 Hz, 1024 at
//! 1 kHz) overlapping by half, each with its mean removed and a Hann
//! window; the power is averaged over the segments. A line's amplitude is
//! the peak amplitude of the sinusoid that gives the main lobe's power; a
//! band's level is the RMS of the signal in that band.
//!
//! **The limit of the log:** nothing above half the logged rate is seen.
//! In `LOG_MODE` 1 the IMU is logged at 250 Hz, every 4th sample of the
//! 1 kHz loop with no filter in between, so the spectrum ends at 125 Hz
//! and anything above folds back: a line at `f` may be at `f`, `250 - f`,
//! `250 + f`, `500 - f`, ... Hz. Motor noise of a small quad (100..300 Hz
//! and up) is in that range. `LOG_MODE` 2 logs every sample (500 Hz at
//! 1 kHz).

use std::fmt::Write as _;

use super::oscillation::Settings;
use super::{
    AXES, Series, Window, accel, gyro, hann, lobe_amplitude, lowpass_gain, param, power, refine,
    segment_len, uniform,
};
use crate::Decoded;

/// One spectral line.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Line {
    /// Frequency, Hz.
    pub freq_hz: f64,
    /// Peak amplitude of the sinusoid (rad/s for the gyro, m/s² for the
    /// accelerometer).
    pub amplitude: f64,
}

/// The spectrum of one axis.
#[derive(Clone, PartialEq, Debug)]
pub struct AxisSpectrum {
    /// Amplitude per bin (as [`Line::amplitude`]).
    pub amplitude: Vec<f64>,
    /// Up to three lines at or above the minimum frequency, strongest
    /// first, at least three bins apart.
    pub lines: Vec<Line>,
    /// RMS per band (same units), in the order of [`Spectra::bands`].
    pub band_rms: Vec<f64>,
    /// RMS over everything from the first bin to Nyquist.
    pub rms: f64,
}

/// Spectra of one sensor.
#[derive(Clone, PartialEq, Debug)]
pub struct Spectra {
    /// Sample rate, Hz.
    pub rate_hz: f64,
    /// Half of it, Hz.
    pub nyquist_hz: f64,
    /// Bin width, Hz.
    pub resolution_hz: f64,
    /// Segments averaged.
    pub segments: usize,
    /// Samples used.
    pub samples: usize,
    /// Bin frequencies, Hz.
    pub freq_hz: Vec<f64>,
    /// Bands `[lo, hi)`, Hz.
    pub bands: Vec<(f64, f64)>,
    /// Per body axis.
    pub axes: [AxisSpectrum; 3],
}

/// The band edges, Hz, cut at Nyquist.
const EDGES: [f64; 6] = [1.0, 30.0, 80.0, 125.0, 250.0, 500.0];

/// Welch spectra of `s` (lines from `min_hz`); `None` with fewer than 64
/// samples on a uniform stretch.
#[must_use]
#[allow(clippy::cast_precision_loss, reason = "bin and segment counts")]
pub fn spectra(s: &Series, min_hz: f64) -> Option<Spectra> {
    let (rate_hz, chunks) = uniform(s)?;
    let longest = chunks.iter().map(|c| c.v.len()).max()?;
    let mut n = segment_len(rate_hz);
    if longest < n {
        n = 1 << (usize::BITS - 1 - longest.max(1).leading_zeros());
    }
    if n < 64 {
        return None;
    }
    let w = hann(n);
    let wsum: f64 = w.iter().sum();
    let w2: f64 = w.iter().map(|x| x * x).sum();
    let bins = n / 2 + 1;
    let mut acc = [vec![0.0; bins], vec![0.0; bins], vec![0.0; bins]];
    let mut segments = 0usize;
    let mut samples = 0usize;
    for c in &chunks {
        samples += c.v.len();
        let mut start = 0;
        while start + n <= c.v.len() {
            for (axis, a) in acc.iter_mut().enumerate() {
                let seg: Vec<f64> = c.v[start..start + n].iter().map(|v| v[axis]).collect();
                for (x, p) in a.iter_mut().zip(power(&seg, &w)) {
                    *x += p;
                }
            }
            segments += 1;
            start += n / 2;
        }
    }
    if segments == 0 {
        return None;
    }
    let df = rate_hz / n as f64;
    let nyquist_hz = rate_hz / 2.0;
    let freq_hz: Vec<f64> = (0..bins).map(|k| k as f64 * df).collect();
    let bands: Vec<(f64, f64)> = EDGES
        .windows(2)
        .filter(|e| e[0] < nyquist_hz - df)
        .map(|e| (e[0], e[1].min(nyquist_hz)))
        .collect();
    let axes = acc.map(|mut p| {
        for x in &mut p {
            *x /= segments as f64;
        }
        let amplitude: Vec<f64> = p.iter().map(|x| 2.0 * x.sqrt() / wsum).collect();
        // One-sided density: 2|X|²/(fs Σw²), times df per bin.
        let ms = |k: usize| 2.0 * p[k] / (rate_hz * w2) * df;
        let band_rms = bands
            .iter()
            .map(|(lo, hi)| {
                (1..bins)
                    .filter(|&k| freq_hz[k] >= *lo && (freq_hz[k] < *hi || *hi >= nyquist_hz))
                    .map(ms)
                    .sum::<f64>()
                    .sqrt()
            })
            .collect();
        let rms = (1..bins).map(ms).sum::<f64>().sqrt();
        let mut cands: Vec<usize> = (1..bins.saturating_sub(1))
            .filter(|&k| {
                freq_hz[k] >= min_hz
                    && amplitude[k] >= amplitude[k - 1]
                    && amplitude[k] > amplitude[k + 1]
            })
            .collect();
        cands.sort_by(|a, b| amplitude[*b].total_cmp(&amplitude[*a]));
        let mut lines: Vec<(usize, Line)> = Vec::new();
        for k in cands {
            if lines.iter().all(|(j, _)| k.abs_diff(*j) >= 3) {
                lines.push((
                    k,
                    Line {
                        freq_hz: refine(&amplitude, k) * df,
                        amplitude: lobe_amplitude(&p, k, wsum),
                    },
                ));
            }
            if lines.len() == 3 {
                break;
            }
        }
        AxisSpectrum {
            amplitude,
            lines: lines.into_iter().map(|(_, l)| l).collect(),
            band_rms,
            rms,
        }
    });
    Some(Spectra {
        rate_hz,
        nyquist_hz,
        resolution_hz: df,
        segments,
        samples,
        freq_hz,
        bands,
        axes,
    })
}

/// Gyro lines weaker than this are not noise worth filtering, rad/s
/// (0.5 deg/s peak).
pub const LINE_MIN_RPS: f64 = 0.5 * core::f64::consts::PI / 180.0;
/// Lines below this are flying, not vibration, Hz.
pub const LINE_MIN_HZ: f64 = 30.0;

/// The `GYRO_LPF_HZ` recommendation.
#[derive(Clone, PartialEq, Debug)]
pub struct LpfAdvice {
    /// The cutoff in effect, Hz.
    pub current_hz: f64,
    /// The strongest gyro line at or above [`LINE_MIN_HZ`] and
    /// [`LINE_MIN_RPS`]: axis and line.
    pub line: Option<(usize, Line)>,
    /// The recommended cutoff, Hz.
    pub recommended_hz: f64,
    /// The reasoning, one sentence per line, the recommendation first.
    pub reasons: Vec<String>,
}

/// The vibration report.
#[derive(Clone, PartialEq, Debug)]
pub struct Vibration {
    /// The window.
    pub window: Window,
    /// `LOG_MODE` of the log.
    pub log_mode: Option<i32>,
    /// Gyro spectra (rad/s).
    pub gyro: Spectra,
    /// Accelerometer spectra (m/s²), if it could be computed.
    pub accel: Option<Spectra>,
    /// The filter recommendation.
    pub advice: LpfAdvice,
}

/// The vibration report over `w`; `None` with too few IMU samples.
#[must_use]
pub fn analyse(d: &Decoded, w: &Window, min_hz: f64) -> Option<Vibration> {
    let g = spectra(&gyro(d, w), min_hz)?;
    let a = spectra(&accel(d, w), min_hz);
    let current_hz = param(d, "GYRO_LPF_HZ", w.from_s).unwrap_or(60.0);
    let cycles: Vec<(usize, f64)> = super::oscillation::detect(d, w, Settings::default())
        .map(|o| o.findings.iter().map(|f| (f.axis, f.freq_hz)).collect())
        .unwrap_or_default();
    let advice = advise(&g, current_hz, d.log_mode(), &cycles);
    Some(Vibration {
        window: *w,
        log_mode: d.log_mode(),
        gyro: g,
        accel: a,
        advice,
    })
}

/// Rounds to 5 Hz.
fn round5(x: f64) -> f64 {
    (x / 5.0).round() * 5.0
}

fn db(g: f64) -> f64 {
    20.0 * g.max(1e-12).log10()
}

/// The gyro RMS of every band from 30 Hz up, per axis, rad/s.
fn above_30(g: &Spectra) -> [f64; 3] {
    [0, 1, 2].map(|k| {
        g.bands
            .iter()
            .zip(&g.axes[k].band_rms)
            .filter(|((lo, _), _)| *lo >= LINE_MIN_HZ)
            .map(|(_, r)| r * r)
            .sum::<f64>()
            .sqrt()
    })
}

/// The `GYRO_LPF_HZ` rule: the cutoff an octave below the strongest gyro
/// vibration line (a second-order filter takes about 12 dB off there),
/// never raised when a line is present; with no line, keep it. A line
/// that is a sustained oscillation of the body rates (`cycles`: axis and
/// frequency of the [`oscillation`](super::oscillation) findings) is the
/// loop's, and the filter is not its cure: keep.
#[must_use]
pub fn advise(
    g: &Spectra,
    current_hz: f64,
    log_mode: Option<i32>,
    cycles: &[(usize, f64)],
) -> LpfAdvice {
    let mut line: Option<(usize, Line)> = None;
    for (axis, a) in g.axes.iter().enumerate() {
        for l in &a.lines {
            if l.freq_hz >= LINE_MIN_HZ
                && l.amplitude >= LINE_MIN_RPS
                && line.is_none_or(|(_, b)| l.amplitude > b.amplitude)
            {
                line = Some((axis, *l));
            }
        }
    }
    let mut reasons = Vec::new();
    let Some((axis, l)) = line else {
        let n = above_30(g);
        reasons.push(format!("GYRO_LPF_HZ: keep {current_hz:.0} Hz"));
        reasons.push(format!(
            "no gyro line at or above {LINE_MIN_HZ:.0} Hz reaches {:.1} deg/s peak; the noise from {LINE_MIN_HZ:.0} Hz to Nyquist is {:.2} / {:.2} / {:.2} deg/s rms (roll / pitch / yaw)",
            LINE_MIN_RPS.to_degrees(),
            n[0].to_degrees(),
            n[1].to_degrees(),
            n[2].to_degrees(),
        ));
        reasons.push(
            "a higher cutoff (80..110 Hz on a small quad) would cost less phase; raise it in steps and feel the motor temperature after each flight".into(),
        );
        if log_mode == Some(1) {
            reasons.push(
                "LOG_MODE 1 sees only up to 125 Hz: fly once in LOG_MODE 2 before raising the cutoff past 100 Hz".into(),
            );
        }
        return LpfAdvice {
            current_hz,
            line: None,
            recommended_hz: current_hz,
            reasons,
        };
    };
    let what = format!(
        "{:.1} Hz on {}, {:.2} deg/s peak",
        l.freq_hz,
        AXES[axis],
        l.amplitude.to_degrees()
    );
    let passes = |c: f64| {
        let k = lowpass_gain(l.freq_hz, c);
        format!(
            "{c:.0} Hz passes {:.0} % of it ({:.1} dB, {:.2} deg/s left)",
            100.0 * k,
            db(k),
            (l.amplitude * k).to_degrees()
        )
    };
    let is_cycle = cycles
        .iter()
        .any(|(a, f)| *a == axis && (f - l.freq_hz).abs() <= (0.1 * f).max(2.0));
    let recommended_hz = if is_cycle {
        current_hz
    } else {
        round5(l.freq_hz / 2.0).max(10.0).min(current_hz)
    };
    if is_cycle {
        reasons.push(format!(
            "GYRO_LPF_HZ: keep {current_hz:.0} Hz; the strongest line ({what}) is a sustained oscillation of the body rate (see --oscillation): a limit cycle of the loop, which a filter does not cure (E19, E20 notes); look at the rate gains (RATE_RP_P, RATE_RP_D, RATE_Y_P; ADR-0030 and the tuning page)"
        ));
        reasons.push(format!("for the record: {}", passes(current_hz)));
    } else {
        if recommended_hz < current_hz {
            reasons.push(format!(
                "GYRO_LPF_HZ: lower to {recommended_hz:.0} Hz (now {current_hz:.0})"
            ));
        } else {
            reasons.push(format!("GYRO_LPF_HZ: keep {current_hz:.0} Hz"));
        }
        reasons.push(format!("strongest vibration line: {what}"));
        if recommended_hz < current_hz {
            reasons.push(format!(
                "now {}; at {}",
                passes(current_hz),
                passes(recommended_hz)
            ));
        } else {
            reasons.push(passes(current_hz));
        }
        reasons.push(
            "rule: an octave below the line takes about 12 dB off it; a higher cutoff leaves the motors working the noise (heat), a lower one costs phase".into(),
        );
        if recommended_hz < 40.0 {
            reasons.push(
                "below 40 Hz the filter costs the rate loop much phase: find the source first (propeller balance, motor mount, a loose frame part), or wait for the notch stage (ADR-0021 stage 2)".into(),
            );
        }
    }
    if log_mode == Some(1) {
        reasons.push(format!(
            "LOG_MODE 1 logs the IMU at 250 Hz without a filter: this line may be a fold of {:.0}, {:.0} or {:.0} Hz; the rule takes the lowest reading, the cautious one (LOG_MODE 2 tells)",
            250.0 - l.freq_hz,
            250.0 + l.freq_hz,
            500.0 - l.freq_hz
        ));
    }
    LpfAdvice {
        current_hz,
        line,
        recommended_hz,
        reasons,
    }
}

fn sensor_text(out: &mut String, name: &str, s: &Spectra, axes: [&str; 3], unit: &str, scale: f64) {
    let _ = writeln!(
        out,
        "{name}: {} samples, rate {:.1} Hz, Nyquist {:.1} Hz, bins {:.2} Hz, {} segments",
        s.samples, s.rate_hz, s.nyquist_hz, s.resolution_hz, s.segments
    );
    let mut head = String::from("  axis   rms      ");
    for (lo, hi) in &s.bands {
        let _ = write!(head, " {:>11}", format!("{lo:.0}..{hi:.0} Hz"));
    }
    head.push_str("   lines (Hz: peak)");
    let _ = writeln!(out, "{head}");
    for (k, a) in s.axes.iter().enumerate() {
        let mut line = format!("  {:<6} {:8.3} ", axes[k], a.rms * scale);
        for b in &a.band_rms {
            let _ = write!(line, " {:11.3}", b * scale);
        }
        line.push_str("   ");
        for (i, l) in a.lines.iter().enumerate() {
            let _ = write!(
                line,
                "{}{:.1}: {:.3}",
                if i == 0 { "" } else { ", " },
                l.freq_hz,
                l.amplitude * scale
            );
        }
        let _ = writeln!(out, "{line}");
    }
    let _ = writeln!(
        out,
        "  ({unit}; band levels are RMS, lines peak amplitudes)"
    );
}

/// The `--vibration` text.
#[must_use]
pub fn report(v: &Vibration) -> String {
    let mut out = String::new();
    let _ = writeln!(out, "vibration     : window {}", v.window.describe());
    sensor_text(
        &mut out,
        "  gyro ",
        &v.gyro,
        AXES,
        "deg/s",
        180.0 / core::f64::consts::PI,
    );
    if let Some(a) = &v.accel {
        sensor_text(&mut out, "  accel", a, ["x", "y", "z"], "m/s^2", 1.0);
    }
    let _ = writeln!(
        out,
        "  nothing above {:.1} Hz (Nyquist) is visible; anything above it folds back below",
        v.gyro.nyquist_hz
    );
    if v.log_mode == Some(1) {
        let _ = writeln!(
            out,
            "  LOG_MODE 1: IMU at 250 Hz, every 4th sample unfiltered; motor noise above 125 Hz shows folded (f -> |f - k*250|); LOG_MODE 2 sees up to 500 Hz"
        );
    }
    for r in &v.advice.reasons {
        let _ = writeln!(out, "  {r}");
    }
    out
}

/// `spectrum.csv`: per bin the gyro (deg/s) and accelerometer (m/s²)
/// amplitude per axis.
#[must_use]
pub fn csv(v: &Vibration) -> String {
    let mut s = String::from(
        "freq_hz,gyro_x_dps,gyro_y_dps,gyro_z_dps,accel_x_mps2,accel_y_mps2,accel_z_mps2\n",
    );
    for (k, f) in v.gyro.freq_hz.iter().enumerate() {
        let _ = write!(s, "{f:.4}");
        for a in &v.gyro.axes {
            let _ = write!(s, ",{:.6}", a.amplitude[k].to_degrees());
        }
        for axis in 0..3 {
            let x = v
                .accel
                .as_ref()
                .and_then(|a| a.axes[axis].amplitude.get(k))
                .copied();
            match x {
                Some(x) => {
                    let _ = write!(s, ",{x:.6}");
                }
                None => s.push(','),
            }
        }
        s.push('\n');
    }
    s
}
