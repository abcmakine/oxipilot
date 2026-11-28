// SPDX-License-Identifier: BSD-3-Clause
//! The analyses on known signals: synthetic ones for the spectrum math and
//! the step metrics, simulated flights (replay logs and their normal-mode
//! copies, `thin::thin_to_normal`) for the whole path.

use super::*;
use crate::analysis::{self, Series, Window, WindowSource, oscillation, steps, vibration};
use crate::tests::flights::{self, Flight, Truth};
use core_math::QuatExt;
use core_types::{FlightMode, Inputs, LinkQuality, Quat, SensorId, Vec3};
use oxi_log::{BlockWriter, write_header, write_outputs};

const TAU: f64 = core::f64::consts::TAU;

/// A deterministic Gaussian sequence (LCG and Box-Muller).
struct Noise(u64);

impl Noise {
    fn uniform(&mut self) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        #[allow(clippy::cast_precision_loss, reason = "53-bit mantissa")]
        let u = (self.0 >> 11) as f64 / (1u64 << 53) as f64;
        u.max(1e-300)
    }
    fn gauss(&mut self) -> f64 {
        let (a, b) = (self.uniform(), self.uniform());
        (-2.0 * a.ln()).sqrt() * (TAU * b).cos()
    }
}

#[allow(clippy::cast_precision_loss, reason = "test sample counts")]
fn series(rate_hz: f64, seconds: f64, mut f: impl FnMut(f64) -> [f64; 3]) -> Series {
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "test sample counts"
    )]
    let n = (rate_hz * seconds) as usize;
    let t: Vec<f64> = (0..n).map(|k| k as f64 / rate_hz).collect();
    let v = t.iter().map(|t| f(*t)).collect();
    Series { t, v }
}

// ------------------------------------------------------------ spectrum math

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

fn both(f: &Flight) -> [(&'static str, Decoded); 2] {
    [
        ("replay", decode(&f.log)),
        ("normal", decode(&thin::thin_to_normal(&f.log))),
    ]
}

fn both_logs(log: &[u8]) -> [(&'static str, Decoded); 2] {
    [
        ("replay", decode(log)),
        ("normal", decode(&thin::thin_to_normal(log))),
    ]
}

/// Frequency of the bench yaw cycle in [`bench_yaw_cycle`], Hz: a fast
/// cycle, above the vibration rule's 30 Hz floor, as the props-off bench's
/// were (a stiff yaw loop against the rotors' spin-up reaction).
const CYCLE_HZ: f64 = 40.0;
/// Its amplitude on the yaw rate, rad/s (about 8.6 deg/s).
const CYCLE_RPS: f64 = 0.15;
/// Its yaw split on the motors (spin signs +, +, -, -), at its peak.
const CYCLE_SPLIT: f64 = 0.2;
/// The motors' mean command on the props-off bench.
const BENCH_MOTOR: f64 = 0.3;

/// A props-off bench log with a yaw limit cycle of known frequency and
/// amplitude, written from those numbers rather than flown: 1 kHz replay
/// log, `GYRO_LPF_HZ` 30, sticks centred. The vehicle is disarmed until
/// 5 s, then armed in Stabilize until 11.5 s, then disarmed until 12 s.
/// While it is armed the yaw rate is `CYCLE_RPS` at `CYCLE_HZ`, with a
/// little noise on every axis. The rate loop's target stays at zero, and
/// the motors carry the loop's answer as a yaw split, a quarter period
/// behind the rate (a loop at its stability limit). This is the bench
/// cycle of the GEPRC props-off runs, in the form the analyser sees. The
/// flown fixture no longer cycles since the yaw torque low-pass
/// (DL-new-yawlpf).
#[allow(
    clippy::cast_precision_loss,
    clippy::cast_possible_truncation,
    reason = "test signals"
)]
fn bench_yaw_cycle() -> Vec<u8> {
    let mut h = replay_header();
    h.params
        .set(
            &core_types::ParamId::from_name("GYRO_LPF_HZ"),
            ParamValue::F32(30.0),
            false,
        )
        .unwrap();
    let mut log = Vec::new();
    let mut b = vec![0u8; oxi_log::RECOMMENDED_BUF];
    let n = write_header(&h, &mut b).unwrap();
    log.extend_from_slice(&b[..n]);
    let mut block: BlockWriter<512> = BlockWriter::new();
    let mut noise = Noise(11);
    for k in 0..12_000u64 {
        let t = Timestamp::from_micros(k * 1000);
        let ts = k as f64 / 1000.0;
        let armed = (5.0..11.5).contains(&ts);
        let phase = TAU * CYCLE_HZ * ts;
        let mut g = [
            0.002 * noise.gauss(),
            0.002 * noise.gauss(),
            0.002 * noise.gauss(),
        ];
        if armed {
            g[2] += CYCLE_RPS * phase.sin();
        }
        let gyro = Vec3::new(g[0] as f32, g[1] as f32, g[2] as f32);
        let imu = [ImuSample {
            t,
            id: SensorId(0),
            gyro_rps: gyro,
            accel_mps2: Vec3::new(0.0, 0.0, -9.81),
            temp_c: 30.0,
            gyro_clipped: false,
            accel_clipped: false,
        }];
        let rc = k.is_multiple_of(20).then(|| {
            let mut ch = [1500u16; core_types::MAX_RC_CHANNELS];
            ch[2] = 1000;
            RcInput {
                t,
                channels: ch,
                channel_count: 8,
                link: LinkQuality::default(),
            }
        });
        let inputs = Inputs {
            imu: &imu,
            rc,
            ..Inputs::empty()
        };
        block.push(t, &inputs).unwrap();
        log.extend_from_slice(block.finish());
        let mut o = Outputs::default();
        o.state.t = t;
        o.state.gyro_rps = gyro;
        o.mode = if armed {
            FlightMode::Stabilize
        } else {
            FlightMode::Disarmed
        };
        if armed {
            let y = (CYCLE_SPLIT * (-phase).cos()) as f32;
            let m = BENCH_MOTOR as f32;
            o.actuators.motor_count = 4;
            o.actuators.motors[..4].copy_from_slice(&[m + y, m + y, m - y, m - y]);
        }
        let n = write_outputs(&o, &mut b).unwrap();
        log.extend_from_slice(&b[..n]);
    }
    log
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

fn replay_header() -> LogHeader {
    let mut h = normal_header();
    h.params
        .set(
            &core_types::ParamId::from_name("LOG_MODE"),
            ParamValue::I32(2),
            false,
        )
        .unwrap();
    h
}

/// A 1 kHz replay log: RC at 50 Hz with the yaw stick at `stick(t)`,
/// Stabilize, the IMU every step with `gyro(t)`, attitude `att(t)` (roll,
/// pitch), outputs every step.
fn synthetic(
    seconds: u32,
    roll_stick: impl Fn(f64) -> u16,
    yaw_stick: impl Fn(f64) -> u16,
    gyro: impl Fn(f64) -> [f64; 3],
    att: impl Fn(f64) -> [f64; 2],
) -> Vec<u8> {
    synthetic_in(
        FlightMode::Stabilize,
        seconds,
        roll_stick,
        yaw_stick,
        gyro,
        att,
    )
}

/// [`synthetic`] with the vehicle disarmed throughout, the roll stick
/// at `roll_stick(t)`.
fn synthetic_disarmed(seconds: u32, roll_stick: impl Fn(f64) -> u16) -> Vec<u8> {
    synthetic_in(
        FlightMode::Disarmed,
        seconds,
        roll_stick,
        |_| 1500,
        |_| [0.0; 3],
        |_| [0.0; 2],
    )
}

#[allow(
    clippy::cast_precision_loss,
    clippy::cast_possible_truncation,
    reason = "test signals"
)]
fn synthetic_in(
    mode: FlightMode,
    seconds: u32,
    roll_stick: impl Fn(f64) -> u16,
    yaw_stick: impl Fn(f64) -> u16,
    gyro: impl Fn(f64) -> [f64; 3],
    att: impl Fn(f64) -> [f64; 2],
) -> Vec<u8> {
    let mut log = Vec::new();
    let mut b = vec![0u8; oxi_log::RECOMMENDED_BUF];
    let n = write_header(&replay_header(), &mut b).unwrap();
    log.extend_from_slice(&b[..n]);
    let mut block: BlockWriter<512> = BlockWriter::new();
    for k in 0..u64::from(seconds) * 1000 {
        let t = Timestamp::from_micros(k * 1000);
        let ts = k as f64 / 1000.0;
        let g = gyro(ts);
        let imu = [ImuSample {
            t,
            id: SensorId(0),
            gyro_rps: Vec3::new(g[0] as f32, g[1] as f32, g[2] as f32),
            accel_mps2: Vec3::new(0.0, 0.0, -9.81),
            temp_c: 30.0,
            gyro_clipped: false,
            accel_clipped: false,
        }];
        let rc = k.is_multiple_of(20).then(|| {
            let mut ch = [1500u16; core_types::MAX_RC_CHANNELS];
            ch[0] = roll_stick(ts);
            ch[2] = 1500;
            ch[3] = yaw_stick(ts);
            RcInput {
                t,
                channels: ch,
                channel_count: 8,
                link: LinkQuality::default(),
            }
        });
        let inputs = Inputs {
            imu: &imu,
            rc,
            ..Inputs::empty()
        };
        // One step per block, its outputs after it, as SITL writes.
        block.push(t, &inputs).unwrap();
        log.extend_from_slice(block.finish());
        let mut o = Outputs::default();
        o.state.t = t;
        o.mode = mode;
        let a = att(ts);
        o.state.att = Quat::from_euler(a[0] as f32, a[1] as f32, 0.0);
        let n = write_outputs(&o, &mut b).unwrap();
        log.extend_from_slice(&b[..n]);
    }
    log
}

const STEP_AT: f64 = 2.0;
const TAU_S: f64 = 0.05;

/// The yaw stick: 1500, 1700 (0.4: 46 deg/s at the default
/// `STAB_YAW_RATE`) from 2 s, back to 1500 at 4 s.
fn yaw_stick(t: f64) -> u16 {
    if (STEP_AT..4.0).contains(&t) {
        1700
    } else {
        1500
    }
}

/// First order to the setpoint, then back to 5 % of it.
fn yaw_rate(t: f64) -> f64 {
    let target = (0.4 * 150.0f64).to_radians();
    if t < STEP_AT {
        0.0
    } else if t < 4.0 {
        target * (1.0 - (-(t - STEP_AT) / TAU_S).exp())
    } else {
        let at4 = target * (1.0 - (-(4.0 - STEP_AT) / TAU_S).exp());
        0.05 * target + (at4 - 0.05 * target) * (-(t - 4.0) / TAU_S).exp()
    }
}

#[test]
fn a_first_order_rate_step_gives_its_time_constant() {
    let log = synthetic(
        6,
        |_| 1500,
        yaw_stick,
        |t| [0.0, 0.0, yaw_rate(t)],
        |_| [0.0; 2],
    );
    let d = decode(&log);
    let w = analysis::window(&d, None, None);
    let r = steps::analyse(&d, &w, steps::Settings::default());
    assert!(r.exact);
    assert_eq!(r.steps.len(), 2, "{}", steps::report(&r));
    let up = &r.steps[0];
    assert_eq!((up.axis, up.kind, up.clean), (2, steps::Kind::Rate, true));
    assert!((up.t_s - STEP_AT).abs() < 1e-9);
    assert!((up.to - 0.4 * 150f64.to_radians()).abs() < 1e-6);
    // 63 % of a first order: τ·ln(1/0.37); 10..90 %: τ·ln 9; within 5 %
    // of the final value: τ·ln 20. One sample is 1 ms.
    let (lo, hi) = up.t63_s.unwrap();
    assert!((lo - hi).abs() < 1e-12);
    assert!((lo - TAU_S * (1.0f64 / 0.37).ln()).abs() < 0.001, "{lo}");
    assert!((up.rise_s.unwrap() - TAU_S * 9f64.ln()).abs() < 0.002);
    assert!(up.overshoot.unwrap() < 0.001);
    assert!((up.settle_s.unwrap().0 - TAU_S * 20f64.ln()).abs() < 0.002);
    assert!(up.steady_error.unwrap().abs() < 0.001);
    // Back down to 5 % of the setpoint: a steady error of +3 deg/s, and
    // 63 % of the setpoint change is reached later (0.95 of the swing).
    let down = &r.steps[1];
    assert!((down.steady_error.unwrap().to_degrees() - 3.0).abs() < 0.05);
    let (lo, _) = down.t63_s.unwrap();
    assert!(
        (lo - TAU_S * (1.0 / (1.0 - 0.63 / 0.95f64)).ln()).abs() < 0.001,
        "{lo}"
    );
    let text = steps::report(&r);
    assert!(text.contains("command times exact"), "{text}");
    assert!(steps::csv(&r).lines().count() == 3);
}

#[test]
fn in_a_normal_mode_log_a_step_soon_after_a_logged_frame_is_a_range_around_the_truth() {
    // Schema 19: a frame that moved is logged at once, but not within
    // 20 ms of the last logged one. The step comes 10 ms after the paced
    // frame at 2.0 s, so its frame waits until 2.02 s: a range.
    let late = |t: f64| {
        if (2.01..4.01).contains(&t) {
            1700
        } else {
            1500
        }
    };
    let rate = |t: f64| yaw_rate(t - 0.01);
    let log = synthetic(6, |_| 1500, late, |t| [0.0, 0.0, rate(t)], |_| [0.0; 2]);
    let d = decode(&thin::thin_to_normal(&log));
    assert_eq!(d.log_mode(), Some(1));
    let r = steps::analyse(
        &d,
        &analysis::window(&d, None, None),
        steps::Settings::default(),
    );
    assert!(!r.exact);
    assert_eq!(r.steps.len(), 2, "{}", steps::report(&r));
    let s = &r.steps[0];
    assert!(!s.exact, "{s:?}");
    assert!(
        (s.t_s - 2.02).abs() < 0.0015 && (s.earliest_s - 2.0).abs() < 0.0015,
        "{s:?}"
    );
    let truth = TAU_S * (1.0f64 / 0.37).ln();
    let (lo, hi) = s.t63_s.unwrap();
    assert!(
        lo <= truth + 0.004 && truth <= hi + 0.004,
        "{lo}..{hi} against {truth}"
    );
    assert!(hi - lo <= steps::EXACT_AFTER_S + 0.001);
    // The 10..90 % rise does not need the command time: 250 Hz, 4 ms.
    assert!((s.rise_s.unwrap() - TAU_S * 9f64.ln()).abs() < 0.006);
    assert!(s.overshoot.unwrap() < 0.01);
    assert!(steps::report(&r).contains("range"));
}

#[test]
fn in_a_normal_mode_log_a_step_away_from_the_last_logged_frame_has_its_exact_time() {
    // 60 ms after the paced frame: logged at once, the time is exact.
    let step = |t: f64| {
        if (2.06..4.06).contains(&t) {
            1700
        } else {
            1500
        }
    };
    let rate = |t: f64| yaw_rate(t - 0.06);
    let log = synthetic(6, |_| 1500, step, |t| [0.0, 0.0, rate(t)], |_| [0.0; 2]);
    let d = decode(&thin::thin_to_normal(&log));
    let r = steps::analyse(
        &d,
        &analysis::window(&d, None, None),
        steps::Settings::default(),
    );
    let s = &r.steps[0];
    assert!(s.exact && (s.t_s - 2.06).abs() < 0.0015, "{s:?}");
    let truth = TAU_S * (1.0f64 / 0.37).ln();
    let (lo, hi) = s.t63_s.unwrap();
    assert!(
        (lo - hi).abs() < 1e-9 && (lo - truth).abs() < 0.004,
        "{lo} against {truth}"
    );
    // The rule before schema 19 logged that frame at 2.1 s, 40 ms late.
    let old = decode(&thin::thin_to_normal_with(&log, None));
    assert!(
        old.rc
            .iter()
            .all(|r| !(2.0005..2.0995).contains(&analysis::secs(r.t, old.t0())))
    );
}

#[test]
fn an_angle_step_is_read_from_25_hz_attitude_and_250_hz_gyro() {
    // Roll to 0.4 stick (14 deg at the default tilt limit), first order;
    // a 0.5 deg/s gyro bias the attitude does not have.
    let target = 14f64.to_radians();
    let roll = move |t: f64| {
        if t < STEP_AT {
            0.0
        } else {
            target * (1.0 - (-(t - STEP_AT) / 0.08).exp())
        }
    };
    let p = move |t: f64| {
        if t < STEP_AT {
            0.0
        } else {
            target / 0.08 * (-(t - STEP_AT) / 0.08).exp()
        }
    };
    let bias = 0.5f64.to_radians();
    let stick = |t: f64| if t >= STEP_AT { 1700 } else { 1500 };
    let log = synthetic(
        4,
        stick,
        |_| 1500,
        |t| [p(t) + bias, 0.0, 0.0],
        |t| [roll(t), 0.0],
    );
    let want = 0.08 * (1.0f64 / 0.37).ln();
    for (name, bytes) in [
        ("replay", log.clone()),
        ("normal", thin::thin_to_normal(&log)),
    ] {
        let d = decode(&bytes);
        let r = steps::analyse(
            &d,
            &analysis::window(&d, None, None),
            steps::Settings::default(),
        );
        assert_eq!(r.steps.len(), 1, "{name}: {}", steps::report(&r));
        let s = &r.steps[0];
        assert_eq!((s.axis, s.kind), (0, steps::Kind::Angle));
        let (lo, hi) = s.t63_s.unwrap();
        assert!(
            lo <= want + 0.003 && want <= hi + 0.003,
            "{name}: {lo}..{hi} against {want}"
        );
        assert!(
            (s.rise_s.unwrap() - 0.08 * 9f64.ln()).abs() < 0.005,
            "{name}: {s:?}"
        );
        assert!(
            s.steady_error.unwrap().abs() < 0.1f64.to_radians(),
            "{name}: {s:?}"
        );
    }
}

/// The truth's time to 63 % for a step at `t_cmd` from `s0` to `s1`
/// (rate axis or angle `axis`), as the analysis defines it.
fn true_t63(t: &Truth, axis: usize, kind: steps::Kind, t_cmd: f64, s0: f64, s1: f64) -> f64 {
    let y = |k: usize| match kind {
        steps::Kind::Rate => t.rate[k][axis],
        steps::Kind::Angle => t.angle[k][axis],
    };
    let pre: Vec<f64> = (0..t.t_s.len())
        .filter(|&k| t.t_s[k] >= t_cmd - 0.1 && t.t_s[k] < t_cmd)
        .map(y)
        .collect();
    #[allow(clippy::cast_precision_loss, reason = "test series")]
    let y0 = pre.iter().sum::<f64>() / pre.len() as f64;
    let k = (0..t.t_s.len())
        .find(|&k| t.t_s[k] >= t_cmd && (y(k) - y0) / (s1 - s0) >= 0.63)
        .unwrap();
    t.t_s[k] - t_cmd
}

#[test]
fn simulated_stick_steps_give_the_true_response_times() {
    let f = flights::steps(0.06);
    let replay = decode(&f.log);
    let r = steps::analyse(
        &replay,
        &analysis::window(&replay, None, None),
        steps::Settings::default(),
    );
    assert_eq!(r.steps.len(), 12, "{}", steps::report(&r));
    let normal = decode(&thin::thin_to_normal(&f.log));
    let n = steps::analyse(
        &normal,
        &analysis::window(&normal, None, None),
        steps::Settings::default(),
    );
    assert_eq!(n.steps.len(), 12, "{}", steps::report(&n));
    for (s, m) in r.steps.iter().zip(&n.steps) {
        assert!(s.clean, "{s:?}");
        assert_eq!((s.axis, s.kind), (m.axis, m.kind));
        let truth = true_t63(&f.truth, s.axis, s.kind, s.t_s, s.from, s.to);
        let (t63, _) = s.t63_s.unwrap();
        // Replay: the raw gyro (noise, 8 ms smoothing) against the truth.
        assert!((t63 - truth).abs() < 0.003, "{s:?}: {t63} against {truth}");
        // Normal: the truth inside the range; the rest close to replay.
        let (lo, hi) = m.t63_s.unwrap();
        assert!(
            lo - 0.004 <= truth && truth <= hi + 0.004,
            "{m:?}: {lo}..{hi} against {truth}"
        );
        assert!(
            (m.rise_s.unwrap() - s.rise_s.unwrap()).abs() < 0.008,
            "{s:?}\n{m:?}"
        );
        assert!(
            (m.overshoot.unwrap() - s.overshoot.unwrap()).abs() < 0.01,
            "{s:?}
{m:?}"
        );
        assert!((m.steady_error.unwrap() - s.steady_error.unwrap()).abs() < 0.2f64.to_radians());
    }
    let sum = steps::summary(&r);
    assert!(
        sum[2].starts_with("yaw  : 4 steps (4 clean), rate"),
        "{sum:?}"
    );
    assert!(
        sum[0].starts_with("roll : 4 steps (4 clean), angle"),
        "{sum:?}"
    );
    // The stick steps are not an oscillation.
    let o = oscillation::detect(
        &replay,
        &analysis::window(&replay, None, None),
        oscillation::Settings::default(),
    )
    .unwrap();
    assert!(o.findings.is_empty(), "{:?}", o.findings);
}

#[test]
fn a_hover_without_stick_moves_has_no_step() {
    let d = decode(&thin::thin_to_normal(&flights::hover().log));
    let r = steps::analyse(
        &d,
        &analysis::window(&d, None, None),
        steps::Settings::default(),
    );
    assert!(r.steps.is_empty());
    assert!(steps::report(&r).contains("no stick step found"));
}

#[test]
fn logging_rc_on_a_stick_change_puts_the_frame_at_the_command() {
    // The normal mode's RC change rule (schema 19, `oxi_log::pace`) against
    // the rule before it, measured on the mirror of the firmware's rules.
    let f = flights::steps(0.06);
    let replay = decode(&f.log);
    let w = analysis::window(&replay, None, None);
    let r = steps::analyse(&replay, &w, steps::Settings::default());
    let before = thin::thin_to_normal_with(&f.log, None);
    let now = thin::thin_to_normal(&f.log);
    let p = decode(&now);
    let n = steps::analyse(
        &p,
        &analysis::window(&p, None, None),
        steps::Settings::default(),
    );
    assert_eq!(n.steps.len(), r.steps.len());
    for (a, b) in r.steps.iter().zip(&n.steps) {
        assert!((a.t_s - b.t_s).abs() < 1e-9, "{} against {}", a.t_s, b.t_s);
        assert!(b.exact, "{b:?}");
    }
    // The rule before logged every step's frame late in this flight.
    let old = decode(&before);
    let t = steps::analyse(
        &old,
        &analysis::window(&old, None, None),
        steps::Settings::default(),
    );
    for (a, b) in r.steps.iter().zip(&t.steps) {
        assert!(b.t_s - a.t_s > 0.03, "{} against {}", a.t_s, b.t_s);
    }
    let secs = w.to_s - w.from_s;
    #[allow(clippy::cast_precision_loss, reason = "byte counts")]
    let (kb_before, kb_now) = (before.len() as f64 / 1024.0, now.len() as f64 / 1024.0);
    println!(
        "normal mode {kb_before:.1} KB, with RC on change {kb_now:.1} KB over {secs:.1} s armed: +{:.2} KB/s; RC frames {} -> {}",
        (kb_now - kb_before) / secs,
        old.rc.len(),
        p.rc.len()
    );
    assert!(now.len() < before.len() + before.len() / 20);
    // The worst case: a stick that never stops (a 0.5 Hz sweep of +-200 us).
    let sweep = |t: f64| {
        #[allow(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            reason = "us"
        )]
        let us = (1500.0 + 200.0 * (TAU * 0.5 * t).sin()) as u16;
        us
    };
    let moving = synthetic(20, sweep, |_| 1500, |_| [0.0; 3], |_| [0.0; 2]);
    let before = thin::thin_to_normal_with(&moving, None);
    let now = thin::thin_to_normal(&moving);
    #[allow(clippy::cast_precision_loss, reason = "byte counts")]
    let extra = (now.len() as f64 - before.len() as f64) / 1024.0 / 20.0;
    println!(
        "stick always moving: RC frames {} -> {}, +{extra:.2} KB/s",
        decode(&before).rc.len(),
        decode(&now).rc.len()
    );
    assert!(extra < 3.0);
}

#[test]
fn rc_frames_are_not_logged_on_a_change_while_disarmed_at_the_thin_pace() {
    // The sweep without arming: the thin pace keeps its 1 Hz RC.
    let sweep = |t: f64| {
        #[allow(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            reason = "us"
        )]
        let us = (1500.0 + 200.0 * (TAU * 0.5 * t).sin()) as u16;
        us
    };
    let moving = synthetic_disarmed(20, sweep);
    let d = decode(&thin::thin_to_normal(&moving));
    let old = decode(&thin::thin_to_normal_with(&moving, None));
    assert_eq!(d.rc.len(), old.rc.len());
    assert!(d.rc.len() <= 21, "{}", d.rc.len());
}

// ------------------------------------------------------------------ motors

#[test]
fn a_yaw_split_is_read_as_yaw_and_a_motor_at_full_as_saturated() {
    let mut log = Vec::new();
    let mut b = vec![0u8; oxi_log::RECOMMENDED_BUF];
    let n = write_header(&replay_header(), &mut b).unwrap();
    log.extend_from_slice(&b[..n]);
    // Quad X spin signs +, +, -, -: a yaw split of 0.05 per motor; every
    // motor at full for a quarter of the samples (a punch-out).
    for k in 0..400u64 {
        let mut o = Outputs::default();
        o.state.t = Timestamp::from_micros(k * 1000);
        o.mode = FlightMode::Stabilize;
        o.actuators.motor_count = 4;
        o.actuators.motors[..4].copy_from_slice(&[0.55, 0.55, 0.45, 0.45]);
        if k % 4 == 0 {
            o.actuators.motors[..4].copy_from_slice(&[1.0; 4]);
        }
        let n = write_outputs(&o, &mut b).unwrap();
        log.extend_from_slice(&b[..n]);
    }
    let d = decode(&log);
    let w = analysis::window(&d, None, None);
    let m = analysis::motors::analyse(&d, &w).unwrap();
    assert_eq!(m.samples, 400);
    for motor in &m.motors {
        assert!((motor.at_upper - 0.25).abs() < 1e-9, "{motor:?}");
        assert!(motor.at_lower.abs() < 1e-12);
    }
    assert!((m.motors[1].mean - (0.75 * 0.55 + 0.25)).abs() < 1e-6);
    // All of the difference is yaw: 0.05 per motor in three samples of four.
    assert!(
        (m.mean_split[2] - 0.75 * 0.05).abs() < 1e-6,
        "{:?}",
        m.mean_split
    );
    assert!(m.share[2] > 0.999, "{:?}", m.share);
    assert!(m.mean_split[0].abs() < 1e-9 && m.mean_split[1].abs() < 1e-9);
    let text = analysis::motors::report(&m);
    assert!(text.contains("yaw"), "{text}");
}

#[test]
fn the_bench_yaw_cycle_is_all_yaw_on_the_motors() {
    let log = bench_yaw_cycle();
    for (name, d) in both_logs(&log) {
        let m = analysis::motors::analyse(&d, &analysis::window(&d, None, None)).unwrap();
        assert!(m.share[2] > 0.95, "{name}: {:?}", m.share);
        assert_eq!(m.motors.len(), 4);
    }
}

// ------------------------------------------------- normal-mode copy, schema

#[test]
fn the_normal_mode_copy_keeps_the_firmware_rates() {
    let f = flights::hover();
    let d = decode(&thin::thin_to_normal(&f.log));
    assert_eq!(d.log_mode(), Some(1));
    let w = analysis::window(&d, None, None);
    let g = analysis::gyro(&d, &w);
    assert!((g.median_dt().unwrap() - 0.004).abs() < 1e-9);
    let (_, gaps) = gaps(
        &d.outputs
            .iter()
            .filter(|o| o.is_armed())
            .map(|o| o.state.t)
            .collect::<Vec<_>>(),
    );
    assert!(gaps.is_empty());
    let rc_dt: Vec<u64> =
        d.rc.windows(2)
            .map(|p| p[1].t.as_micros() - p[0].t.as_micros())
            .collect();
    // The 100-step pace, or a stick that moved, at least RC_CHANGE_GAP_MS
    // after the last frame (the take-off's stick change falls wherever the
    // climb to 3 m ends: HL2's ground-effect expectation moved it).
    let gap_us = u64::from(oxi_log::pace::RC_CHANGE_GAP_MS) * 1000;
    assert!(rc_dt.iter().all(|dt| *dt >= gap_us), "{rc_dt:?}");
    assert!(
        rc_dt.iter().filter(|dt| **dt < 100_000).count() <= 2,
        "{rc_dt:?}"
    );
    assert!(d.gnss.is_empty() && d.mag.is_empty());
    assert_eq!(d.counts.unknown, 0);
}

#[test]
fn a_record_kind_of_a_newer_schema_does_not_stop_the_analysis() {
    let mut log = bench_yaw_cycle();
    // A frame of an unknown kind (a battery sample, say) in the middle.
    let payload = [1u8, 2, 3, 4, 5, 6];
    let mut frame = vec![0xA5, 0x4C, 99, 6, 0];
    frame.extend_from_slice(&payload);
    let crc = oxi_log::crc32(&frame[2..]);
    frame.extend_from_slice(&crc.to_le_bytes());
    let at = log.len() / 2;
    // Insert between frames: after the frame that ends nearest `at`.
    let cut = oxi_log::Frames::new(&log)
        .map(|fr| fr.payload.as_ptr() as usize - log.as_ptr() as usize + fr.payload.len() + 4)
        .find(|end| *end >= at)
        .unwrap();
    log.splice(cut..cut, frame);
    let d = decode(&log);
    assert_eq!(d.counts.unknown, 1);
    assert_eq!(d.counts.corrupt_bytes, 0);
    let w = analysis::window(&d, None, None);
    let o = oscillation::detect(&d, &w, oscillation::Settings::default()).unwrap();
    assert_eq!(o.findings.len(), 1);
    // The normal-mode copy carries it along.
    assert_eq!(decode(&thin::thin_to_normal(&log)).counts.unknown, 1);
}

#[test]
fn a_given_window_overrides_the_armed_part() {
    let d = decode(&bench_yaw_cycle());
    let w = analysis::window(&d, None, None);
    assert!(
        (w.from_s - 5.0).abs() < 0.01 && (w.to_s - 11.5).abs() < 0.01,
        "{w:?}"
    );
    let g = analysis::window(&d, Some(7.0), Some(9.0));
    assert_eq!(
        g,
        Window {
            from_s: 7.0,
            to_s: 9.0,
            source: WindowSource::Given
        }
    );
}
