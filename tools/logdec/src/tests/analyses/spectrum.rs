// SPDX-License-Identifier: BSD-3-Clause
//! The gyro spectrum and the vibration verdict on synthetic signals.

use super::*;

#[test]
fn a_sine_shows_at_its_frequency_with_its_amplitude() {
    let s = series(250.0, 20.0, |t| {
        [
            0.2 * (TAU * 37.3 * t).sin(),
            0.05 * (TAU * 80.0 * t).sin(),
            0.0,
        ]
    });
    let sp = vibration::spectra(&s, 3.0).unwrap();
    assert!((sp.nyquist_hz - 125.0).abs() < 1e-9);
    let x = sp.axes[0].lines[0];
    assert!((x.freq_hz - 37.3).abs() < 0.15, "{x:?}");
    assert!((x.amplitude - 0.2).abs() < 0.2 * 0.03, "{x:?}");
    let y = sp.axes[1].lines[0];
    assert!((y.freq_hz - 80.0).abs() < 0.15, "{y:?}");
    assert!((y.amplitude - 0.05).abs() < 0.05 * 0.03, "{y:?}");
    // The sine's RMS is in its band only: 0.2 / sqrt(2) in 30..80 Hz.
    let b = &sp.axes[0].band_rms;
    assert!((b[1] - 0.2 / 2f64.sqrt()).abs() < 0.2 * 0.02, "{b:?}");
    assert!(b[0] < 0.005 && b[2] < 0.005, "{b:?}");
}

#[test]
fn white_noise_spreads_over_the_bands_in_proportion_to_their_width() {
    let mut n = Noise(7);
    let sigma = 0.1;
    let s = series(1000.0, 60.0, |_| [sigma * n.gauss(), 0.0, 0.0]);
    let sp = vibration::spectra(&s, 3.0).unwrap();
    let a = &sp.axes[0];
    assert!((a.rms - sigma).abs() < 0.03 * sigma, "rms {}", a.rms);
    for (k, (lo, hi)) in sp.bands.iter().enumerate() {
        let want = sigma * ((hi - lo) / sp.nyquist_hz).sqrt();
        assert!(
            (a.band_rms[k] - want).abs() < 0.08 * want,
            "{lo}..{hi}: {} against {want}",
            a.band_rms[k]
        );
    }
}

#[test]
fn a_vibration_above_the_logged_nyquist_shows_folded_back() {
    // 200 Hz at 250 Hz: 50 Hz, the normal mode's trap.
    let s = series(250.0, 10.0, |t| [0.1 * (TAU * 200.0 * t).sin(), 0.0, 0.0]);
    let sp = vibration::spectra(&s, 3.0).unwrap();
    assert!((sp.axes[0].lines[0].freq_hz - 50.0).abs() < 0.15);
    // The same at 1 kHz is seen where it is.
    let s = series(1000.0, 10.0, |t| [0.1 * (TAU * 200.0 * t).sin(), 0.0, 0.0]);
    let sp = vibration::spectra(&s, 3.0).unwrap();
    assert!((sp.axes[0].lines[0].freq_hz - 200.0).abs() < 0.15);
}

// ------------------------------------------------------------- filter rule

#[test]
fn a_strong_vibration_line_puts_the_cutoff_an_octave_below_it() {
    let amp = 3f64.to_radians();
    let mut n = Noise(3);
    let s = series(1000.0, 20.0, |t| {
        [amp * (TAU * 92.0 * t).sin() + 0.002 * n.gauss(), 0.0, 0.0]
    });
    let sp = vibration::spectra(&s, 3.0).unwrap();
    let a = vibration::advise(&sp, 60.0, Some(2), &[]);
    assert_eq!(a.recommended_hz, 45.0, "{:?}", a.reasons);
    assert!(a.reasons[0].contains("lower to 45 Hz"), "{:?}", a.reasons);
    // Already below: keep, never raise with a line present.
    let a = vibration::advise(&sp, 30.0, Some(2), &[]);
    assert_eq!(a.recommended_hz, 30.0);
    assert!(a.reasons[0].contains("keep 30 Hz"));
    // The same line called a limit cycle: the filter is not the cure.
    let a = vibration::advise(&sp, 60.0, Some(2), &[(0, 92.3)]);
    assert_eq!(a.recommended_hz, 60.0);
    assert!(a.reasons[0].contains("limit cycle"), "{:?}", a.reasons);
}

#[test]
fn a_quiet_gyro_keeps_the_cutoff() {
    let mut n = Noise(5);
    let s = series(250.0, 20.0, |_| {
        [0.002 * n.gauss(), 0.002 * n.gauss(), 0.002 * n.gauss()]
    });
    let sp = vibration::spectra(&s, 3.0).unwrap();
    let a = vibration::advise(&sp, 60.0, Some(1), &[]);
    assert!(a.line.is_none());
    assert_eq!(a.recommended_hz, 60.0);
    assert!(a.reasons[0].contains("keep 60 Hz"));
    assert!(a.reasons.iter().any(|r| r.contains("LOG_MODE 2")));
}

// ------------------------------------------------------------- oscillation
