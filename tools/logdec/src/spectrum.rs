// SPDX-License-Identifier: GPL-3.0-or-later
//! Gyro spectrum over a time window: the dominant frequencies per axis.
//!
//! A direct Fourier sum over the logged sample times (not an FFT), so
//! jitter and short gaps in the log do not shift the frequencies. The mean
//! is removed and a Hann window applied; the amplitude is the sinusoid's
//! peak amplitude (rad/s) that would give the bin's magnitude.
//!
//! The highest frequency that can be seen is half the logged rate
//! (Nyquist): 125 Hz in `LOG_MODE` 1, where the firmware keeps every 4th
//! IMU sample of the 1 kHz loop **without** a filter in between, so
//! content above 125 Hz folds back (a 200 Hz vibration shows at 50 Hz).
//! `LOG_MODE` 2 logs every sample (Nyquist 500 Hz at 1 kHz).

use core_types::{ImuSample, Timestamp};

/// One spectral peak.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Peak {
    /// Frequency, Hz.
    pub freq_hz: f64,
    /// Peak amplitude of the sinusoid, rad/s.
    pub amplitude_rps: f64,
}

/// The spectrum of one window.
#[derive(Clone, PartialEq, Debug)]
pub struct Spectrum {
    /// Samples in the window.
    pub samples: usize,
    /// Window start, s since `t0`.
    pub from_s: f64,
    /// Window length, s.
    pub length_s: f64,
    /// Sample rate from the median interval, Hz.
    pub rate_hz: f64,
    /// Half the sample rate, Hz.
    pub nyquist_hz: f64,
    /// Frequency step of the search, Hz.
    pub step_hz: f64,
    /// Up to three peaks per axis (x, y, z body), strongest first.
    pub peaks: [Vec<Peak>; 3],
    /// RMS of each axis after removing the mean, rad/s.
    pub rms_rps: [f64; 3],
}

/// Most frequency bins searched.
const MAX_BINS: usize = 4000;

/// The gyro spectrum of the samples with `from_s <= t - t0 <= to_s`;
/// frequencies below `min_hz` are ignored (drift, stick inputs). `None`
/// when the window holds fewer than 16 samples.
#[must_use]
#[allow(
    clippy::cast_precision_loss,
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "sample counts and µs times fit f64; bin counts are small"
)]
pub fn gyro_spectrum(
    imu: &[(Timestamp, ImuSample)],
    t0: Timestamp,
    from_s: Option<f64>,
    to_s: Option<f64>,
    min_hz: f64,
) -> Option<Spectrum> {
    let mut pts: Vec<(f64, [f64; 3])> = imu
        .iter()
        .map(|(_, s)| {
            (
                (s.t.as_micros() as f64 - t0.as_micros() as f64) * 1e-6,
                [
                    f64::from(s.gyro_rps.x),
                    f64::from(s.gyro_rps.y),
                    f64::from(s.gyro_rps.z),
                ],
            )
        })
        .filter(|(t, g)| {
            from_s.is_none_or(|a| *t >= a)
                && to_s.is_none_or(|b| *t <= b)
                && g.iter().all(|v| v.is_finite())
        })
        .collect();
    pts.sort_by(|a, b| a.0.total_cmp(&b.0));
    pts.dedup_by(|a, b| a.0 == b.0);
    if pts.len() < 16 {
        return None;
    }
    let mut dts: Vec<f64> = pts.windows(2).map(|w| w[1].0 - w[0].0).collect();
    dts.sort_by(f64::total_cmp);
    let dt = dts[dts.len() / 2];
    let rate_hz = 1.0 / dt;
    let nyquist_hz = rate_hz / 2.0;
    let first = pts[0].0;
    let length_s = pts[pts.len() - 1].0 - first;
    let n = pts.len() as f64;
    let mut mean = [0.0; 3];
    for (_, g) in &pts {
        for k in 0..3 {
            mean[k] += g[k] / n;
        }
    }
    let mut rms_rps = [0.0; 3];
    for (_, g) in &pts {
        for k in 0..3 {
            rms_rps[k] += (g[k] - mean[k]).powi(2) / n;
        }
    }
    let rms_rps = rms_rps.map(f64::sqrt);

    let span = length_s + dt;
    let f0 = min_hz.max(0.0);
    let step_hz = (0.5 / span).max((nyquist_hz - f0) / MAX_BINS as f64);
    if nyquist_hz <= f0 {
        return None;
    }
    let bins = ((nyquist_hz - f0) / step_hz) as usize + 1;
    // acc[bin][axis] = (re, im); phasors by recurrence over the bins.
    let mut acc = vec![[(0.0f64, 0.0f64); 3]; bins];
    let mut wsum = 0.0;
    let tau = core::f64::consts::TAU;
    for (t, g) in &pts {
        let w = 0.5 - 0.5 * (tau * (t - first) / span).cos();
        wsum += w;
        let x = [
            w * (g[0] - mean[0]),
            w * (g[1] - mean[1]),
            w * (g[2] - mean[2]),
        ];
        let (mut cr, mut ci) = ((-tau * f0 * t).cos(), (-tau * f0 * t).sin());
        let (sr, si) = ((-tau * step_hz * t).cos(), (-tau * step_hz * t).sin());
        for a in &mut acc {
            for k in 0..3 {
                a[k].0 += x[k] * cr;
                a[k].1 += x[k] * ci;
            }
            let r = cr * sr - ci * si;
            ci = cr * si + ci * sr;
            cr = r;
        }
    }
    let mag = |b: usize, k: usize| {
        let (re, im) = acc[b][k];
        2.0 * re.hypot(im) / wsum
    };
    let peaks = [0, 1, 2].map(|k| {
        // Local maxima, strongest first, at least a main lobe apart.
        let mut cands: Vec<(usize, f64)> = (0..bins)
            .filter(|&b| {
                let m = mag(b, k);
                (b == 0 || mag(b - 1, k) <= m) && (b + 1 == bins || mag(b + 1, k) < m)
            })
            .map(|b| (b, mag(b, k)))
            .collect();
        cands.sort_by(|a, b| b.1.total_cmp(&a.1));
        let lobe = 2.0 / span;
        let mut out: Vec<Peak> = Vec::new();
        for (b, m) in cands {
            let f = f0 + b as f64 * step_hz;
            if out.iter().all(|p| (p.freq_hz - f).abs() > lobe) {
                out.push(Peak {
                    freq_hz: f,
                    amplitude_rps: m,
                });
            }
            if out.len() == 3 {
                break;
            }
        }
        out
    });
    Some(Spectrum {
        samples: pts.len(),
        from_s: first,
        length_s,
        rate_hz,
        nyquist_hz,
        step_hz,
        peaks,
        rms_rps,
    })
}

/// The `--gyro-spectrum` text.
#[must_use]
pub fn report(s: &Spectrum, log_mode: Option<i32>) -> String {
    use std::fmt::Write as _;
    let mut out = String::new();
    let _ = writeln!(
        out,
        "gyro spectrum : {} samples, {:.3} s from {:.3} s, rate {:.1} Hz, Nyquist {:.1} Hz, step {:.3} Hz",
        s.samples, s.length_s, s.from_s, s.rate_hz, s.nyquist_hz, s.step_hz
    );
    for (k, name) in ["x (roll) ", "y (pitch)", "z (yaw)  "].iter().enumerate() {
        let _ = write!(out, "  {name}: rms {:.4} rad/s", s.rms_rps[k]);
        for (i, p) in s.peaks[k].iter().enumerate() {
            let _ = write!(
                out,
                "{} {:.2} Hz {:.4} rad/s ({:.2} deg/s)",
                if i == 0 { "; dominant" } else { ";" },
                p.freq_hz,
                p.amplitude_rps,
                p.amplitude_rps.to_degrees()
            );
        }
        out.push('\n');
    }
    let _ = writeln!(
        out,
        "  frequencies above {:.1} Hz (Nyquist) fold back below it",
        s.nyquist_hz
    );
    if log_mode == Some(1) {
        let _ = writeln!(
            out,
            "  LOG_MODE 1 keeps every 4th IMU sample unfiltered: Nyquist 125 Hz; a peak may be an alias of f + k*250 Hz"
        );
    }
    out
}
