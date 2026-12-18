// SPDX-License-Identifier: BSD-3-Clause
//! Oscillation: sustained sines, short bursts, manoeuvres and the bench yaw cycle.

use super::*;

/// A decoded log of gyro samples only.
#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "test times"
)]
fn gyro_only(rate_hz: f64, seconds: f64, f: impl Fn(f64) -> [f64; 3]) -> Decoded {
    let s = series(rate_hz, seconds, f);
    let imu =
        s.t.iter()
            .zip(&s.v)
            .map(|(t, v)| {
                let ts = Timestamp::from_micros((t * 1e6).round() as u64);
                (
                    ts,
                    ImuSample {
                        t: ts,
                        id: SensorId(0),
                        gyro_rps: Vec3::new(v[0] as f32, v[1] as f32, v[2] as f32),
                        accel_mps2: Vec3::new(0.0, 0.0, -9.81),
                        temp_c: 30.0,
                        gyro_clipped: false,
                        accel_clipped: false,
                    },
                )
            })
            .collect();
    Decoded {
        imu,
        first_step: Some(Timestamp::ZERO),
        ..Decoded::default()
    }
}

#[test]
fn a_sustained_sine_is_an_oscillation_and_a_short_burst_is_not() {
    let amp = 6f64.to_radians();
    // 40 Hz on yaw from 2 to 6 s, a 0.6 s burst on roll at 8 s.
    let d = gyro_only(250.0, 10.0, |t| {
        let yaw = if (2.0..6.0).contains(&t) {
            amp * (TAU * 40.0 * t).sin()
        } else {
            0.0
        };
        let roll = if (8.0..8.6).contains(&t) {
            amp * (TAU * 25.0 * t).sin()
        } else {
            0.0
        };
        [roll, 0.0, yaw]
    });
    let w = analysis::window(&d, Some(0.0), Some(10.0));
    let o = oscillation::detect(&d, &w, oscillation::Settings::default()).unwrap();
    assert_eq!(o.findings.len(), 1, "{:?}", o.findings);
    let f = o.findings[0];
    assert_eq!(f.axis, 2);
    assert!((f.freq_hz - 40.0).abs() < 0.2, "{f:?}");
    assert!((f.amplitude_rps - amp).abs() < 0.05 * amp, "{f:?}");
    assert!(
        (f.from_s - 2.0).abs() < 0.2 && (f.to_s - 6.0).abs() < 0.2,
        "{f:?}"
    );
}

#[test]
fn a_slow_manoeuvre_is_not_an_oscillation() {
    // A 20 deg/s pulse train at 0.67 Hz (stick steps every 1.5 s).
    let d = gyro_only(250.0, 12.0, |t| {
        let p = t % 1.5;
        let r = if p < 0.3 {
            20f64.to_radians() * (TAU * p / 0.6).sin()
        } else {
            0.0
        };
        [r, 0.0, 0.0]
    });
    let w = analysis::window(&d, Some(0.0), Some(12.0));
    let o = oscillation::detect(&d, &w, oscillation::Settings::default()).unwrap();
    assert!(o.findings.is_empty(), "{:?}", o.findings);
}

#[test]
fn the_props_off_bench_yaw_cycle_is_found_at_its_true_frequency() {
    let log = bench_yaw_cycle();
    let (hz, amp) = (CYCLE_HZ, CYCLE_RPS);
    for (name, d) in both_logs(&log) {
        let w = analysis::window(&d, None, None);
        assert_eq!(w.source, WindowSource::Armed);
        let o = oscillation::detect(&d, &w, oscillation::Settings::default()).unwrap();
        let yaw: Vec<_> = o.findings.iter().filter(|x| x.axis == 2).collect();
        assert_eq!(yaw.len(), 1, "{name}: {:?}", o.findings);
        let y = yaw[0];
        assert!(
            (y.freq_hz - hz).abs() < 0.5,
            "{name}: {y:?} against {hz} Hz"
        );
        assert!(
            (y.amplitude_rps - amp).abs() < 0.15 * amp,
            "{name}: {y:?} against {amp} rad/s"
        );
        assert!(y.to_s - y.from_s > 5.0, "{name}: {y:?}");
        // Schema 19: the yaw target (the centred stick) stays calm while
        // the measured rate swings, so the cycle is the rate loop's.
        let tr = y.tracking.unwrap_or_else(|| panic!("{name}: no tracking"));
        assert!(tr.target_calm(), "{name}: {tr:?}");
        assert!(
            tr.measured_rms_rps > 2.0 * tr.target_rms_rps,
            "{name}: {tr:?}"
        );
        assert!(oscillation::report(&o).contains("the cycle is the rate loop's"));
        assert!(
            o.findings.iter().all(|x| x.axis == 2),
            "{name}: {:?}",
            o.findings
        );
        // The vibration report calls it a cycle and keeps the filter.
        let v = vibration::analyse(&d, &w, 3.0).unwrap();
        assert!(
            v.advice.reasons[0].contains("limit cycle"),
            "{name}: {:?}",
            v.advice.reasons
        );
        assert!((v.advice.recommended_hz - 30.0).abs() < 1e-9);
    }
}

#[test]
fn a_calm_bench_and_a_calm_hover_are_not_flagged() {
    for (label, f) in [
        ("bench", flights::bench(false)),
        ("hover", flights::hover()),
    ] {
        for (name, d) in both(&f) {
            let w = analysis::window(&d, None, None);
            let o = oscillation::detect(&d, &w, oscillation::Settings::default()).unwrap();
            assert!(o.findings.is_empty(), "{label} {name}: {:?}", o.findings);
            let v = vibration::analyse(&d, &w, 3.0).unwrap();
            assert!(v.advice.line.is_none(), "{label} {name}: {:?}", v.advice);
            assert!(v.advice.reasons[0].contains("keep 40 Hz"));
        }
    }
}

// ---------------------------------------------------------- step responses
