// SPDX-License-Identifier: GPL-3.0-or-later
//! The rate loop's defaults across vehicle classes (ADR-0030): the
//! autopilot is told nothing about the plant (rotor reaction torque and
//! output delay included) but, where a test says so, the effectiveness the
//! gains are designed from. Simulation only; the 5-inch plant is assumed
//! from typical parts (`QuadParams::quad_5inch`).

use super::*;
use core_types::FlightMode;
use sim_physics::V3;

const MID: u16 = 1500;

#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "test durations are small and positive"
)]
fn run_for(s: &mut Sim, seconds: f32, mut each_step: impl FnMut(&StepRecord)) {
    for _ in 0..(seconds * 1000.0) as usize {
        let r = s.step();
        each_step(&r);
    }
}

/// The strongest sine in `x` (sampled at 1 kHz) between 2 and 300 Hz:
/// `(frequency Hz, amplitude)`, by a direct DFT at 1 Hz steps.
#[allow(clippy::cast_precision_loss, reason = "short series")]
fn peak(x: &[f32]) -> (f32, f32) {
    let n = x.len() as f32;
    let mean = x.iter().sum::<f32>() / n;
    let mut best = (0.0, 0.0);
    for f in 2..=300 {
        let w = 2.0 * core::f32::consts::PI * f as f32 / 1000.0;
        let (mut re, mut im) = (0.0f32, 0.0f32);
        for (k, v) in x.iter().enumerate() {
            let a = w * k as f32;
            re += (v - mean) * a.cos();
            im += (v - mean) * a.sin();
        }
        let amp = 2.0 * (re * re + im * im).sqrt() / n;
        if amp > best.1 {
            best = (f as f32, amp);
        }
    }
    best
}

/// Body rate, deg/s, per axis: `(peak frequency, peak amplitude, rms)`.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Axis {
    pub(crate) hz: f32,
    pub(crate) amp_dps: f32,
    pub(crate) rms_dps: f32,
}

#[allow(clippy::cast_precision_loss, reason = "short series")]
fn axis(x: &[f32]) -> Axis {
    let (hz, amp) = peak(x);
    let n = x.len() as f32;
    let mean = x.iter().sum::<f32>() / n;
    let rms = (x.iter().map(|v| (v - mean) * (v - mean)).sum::<f32>() / n).sqrt();
    Axis {
        hz,
        amp_dps: amp.to_degrees(),
        rms_dps: rms.to_degrees(),
    }
}

/// Measures the true body rates for `seconds`.
fn rates(s: &mut Sim, seconds: f32) -> [Axis; 3] {
    let mut w: [Vec<f32>; 3] = [Vec::new(), Vec::new(), Vec::new()];
    run_for(s, seconds, |r| {
        let o = r.truth.omega_body_rps;
        w[0].push(o.x);
        w[1].push(o.y);
        w[2].push(o.z);
    });
    [axis(&w[0]), axis(&w[1]), axis(&w[2])]
}

/// The rate gains told to the core as one scale on PX4's defaults
/// (roll/pitch scale, yaw scale); `None`: the defaults (ADR-0030).
pub(crate) type Eff = Option<(f32, f32)>;

fn set_eff(s: &mut Sim, eff: Eff) {
    if let Some((rp, y)) = eff {
        for (name, v) in [
            ("RATE_RP_P", 0.15 * rp),
            ("RATE_RP_I", 0.2 * rp),
            ("RATE_RP_D", 0.003 * rp),
            ("RATE_Y_P", 0.2 * y),
            ("RATE_Y_I", 0.1 * y),
        ] {
            s.set_param(ParamId::from_name(name), ParamValue::F32(v));
        }
    }
}

/// The plant `quad`, nothing about it told to the core but `eff`, taken
/// off in AltHold to 3 m and left to hover with the sticks centred; the
/// body rates over 2 s.
#[allow(dead_code, reason = "kept for investigation runs")]
pub(crate) fn hover(quad: QuadParams, eff: Eff) -> [Axis; 3] {
    hover_sim(quad, eff, None).1
}

/// [`hover`] with the autopilot's `GYRO_LPF_HZ` chosen; also returns the
/// sim, hovering.
pub(crate) fn hover_sim(quad: QuadParams, eff: Eff, lpf_hz: Option<f32>) -> (Sim, [Axis; 3]) {
    let mut s = Sim::new(SimConfig {
        gyro_lpf_hz: lpf_hz,
        duration_s: 0.0,
        seed: 41,
        quad,
        ..SimConfig::default()
    });
    set_eff(&mut s, eff);
    s.set_rc(Some([MID, MID, 1000, MID]));
    run_for(&mut s, 5.0, |_| {});
    s.send_command(Command::Arm);
    run_for(&mut s, 0.5, |_| {});
    s.send_command(Command::SetMode(FlightMode::AltHold));
    s.set_rc(Some([MID, MID, 1650, MID]));
    let mut n = 0;
    while s.truth().altitude_m() < 3.0 && n < 20_000 {
        let _ = s.step();
        n += 1;
    }
    s.set_rc(Some([MID, MID, MID, MID]));
    run_for(&mut s, 3.0, |_| {});
    let r = rates(&mut s, 2.0);
    (s, r)
}

/// Yaw stick step from a hover (to 0.4 of `STAB_YAW_RATE`, 46 deg/s):
/// `(time to 63 % in ms, overshoot in %, yaw-rate rms about the target
/// over the last second in deg/s)`.
#[allow(clippy::cast_precision_loss, reason = "short series")]
pub(crate) fn yaw_step(s: &mut Sim) -> (f32, f32, f32) {
    let target = 0.4 * 115.0f32.to_radians();
    s.set_rc(Some([MID, MID, MID, 1700]));
    let mut w = Vec::new();
    run_for(s, 2.0, |r| w.push(r.truth.omega_body_rps.z));
    let t63 = w
        .iter()
        .position(|v| *v >= 0.63 * target)
        .map_or(f32::INFINITY, |k| k as f32);
    let top = w.iter().fold(0.0f32, |m, v| m.max(*v));
    let tail = &w[1000..];
    let rms = (tail
        .iter()
        .map(|v| (v - target) * (v - target))
        .sum::<f32>()
        / tail.len() as f32)
        .sqrt();
    (t63, 100.0 * (top / target - 1.0), rms.to_degrees())
}

/// The props-off bench: plant `quad` standing on a table it can turn on
/// (viscous friction 0.03 N·m·s, assumed), bench profile, Stabilize, the
/// throttle at `thr_us`, sticks centred; the body rates over 3 s after 1 s.
pub(crate) fn bench(quad: QuadParams, eff: Eff, thr_us: u16) -> [Axis; 3] {
    let mut s = Sim::new(SimConfig {
        duration_s: 0.0,
        seed: 42,
        quad,
        compliance: ComplianceConfig::bench(),
        env: Environment {
            ground_yaw_friction_nms: Some(0.03),
            ..Environment::default()
        },
        ..SimConfig::default()
    });
    set_eff(&mut s, eff);
    s.set_rc(Some([MID, MID, 1000, MID]));
    run_for(&mut s, 5.0, |_| {});
    s.send_command(Command::Arm);
    run_for(&mut s, 0.5, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::Stabilize, "did not arm");
    s.set_rc(Some([MID, MID, thr_us, MID]));
    run_for(&mut s, 1.0, |_| {});
    rates(&mut s, 3.0)
}

fn show(label: &str, a: &[Axis; 3]) {
    println!(
        "{label:<52} roll {:5.0} Hz {:7.2} dps (rms {:7.2})  pitch {:5.0} Hz {:7.2} (rms {:7.2})  yaw {:5.0} Hz {:7.2} (rms {:7.2})",
        a[0].hz,
        a[0].amp_dps,
        a[0].rms_dps,
        a[1].hz,
        a[1].amp_dps,
        a[1].rms_dps,
        a[2].hz,
        a[2].amp_dps,
        a[2].rms_dps
    );
}

/// Roll stick step from a hover (to 0.4 of `STAB_TILT_MAX`, 12 deg):
/// `(time to 63 % in ms, overshoot in %, roll-rate rms over the last
/// second in deg/s)`.
#[allow(clippy::cast_precision_loss, reason = "short series")]
pub(crate) fn roll_step(s: &mut Sim) -> (f32, f32, f32) {
    let target = 12.0f32;
    s.set_rc(Some([1700, MID, MID, MID]));
    let (mut roll, mut p) = (Vec::new(), Vec::new());
    run_for(s, 2.0, |r| {
        let y = r
            .truth
            .att
            .rotate(V3::new(0.0, 1.0, 0.0))
            .z
            .clamp(-1.0, 1.0);
        roll.push(y.asin().to_degrees());
        p.push(r.truth.omega_body_rps.x);
    });
    let t63 = roll
        .iter()
        .position(|v| *v >= 0.63 * target)
        .map_or(f32::INFINITY, |k| k as f32);
    let top = roll.iter().fold(0.0f32, |m, v| m.max(*v));
    let tail = &p[1000..];
    let rms = (tail.iter().map(|v| v * v).sum::<f32>() / tail.len() as f32).sqrt();
    (t63, 100.0 * (top / target - 1.0), rms.to_degrees())
}

// ------------------------------------------------------------ regression

/// PX4's base rate gains (ADR-0030) fly the 2 kg reference (with and
/// without its 2 ms output delay) calmly, and the 5-inch at half of them
/// (at the base values it is in a roll limit cycle: known behaviour, the
/// tuning page's first symptom); each hovers and follows a yaw and a roll
/// step. The nano is in `tests_nano` and `tests_takeoff`.
#[test]
fn every_class_hovers_and_steps_on_the_base_gains_or_half_of_them() {
    for (name, q, eff) in [
        (
            "5-inch, half gains",
            QuadParams::quad_5inch(),
            Some((0.5, 0.5)),
        ),
        ("2 kg", QuadParams::quad_x_2kg(), None),
        ("2 kg + 2 ms", QuadParams::quad_x_2kg_realistic(), None),
    ] {
        let (mut s, a) = hover_sim(q, eff, None);
        for x in a {
            assert!(x.rms_dps < 2.0, "{name}: {a:?}");
        }
        let (t63, overshoot, rms) = yaw_step(&mut s);
        assert!(
            t63 < 400.0 && overshoot < 35.0 && rms < 5.0,
            "{name}: yaw step {t63} ms {overshoot} % {rms}"
        );
        s.set_rc(Some([MID, MID, MID, MID]));
        run_for(&mut s, 2.0, |_| {});
        let (t63, overshoot, rms) = roll_step(&mut s);
        assert!(
            t63 < 400.0 && overshoot < 35.0 && rms < 5.0,
            "{name}: roll step {t63} ms {overshoot} % {rms}"
        );
    }
}

/// The board's bench finding of 2026-11-17 (props off, the frame on a
/// table, a yaw limit cycle under INDI's reference model) is not there
/// with the PID's defaults: the frame stays still in yaw.
#[test]
fn the_props_off_bench_holds_its_yaw_on_the_defaults() {
    for thr in [1100u16, 1200, 1300] {
        let a = bench(QuadParams::quad_5inch_props_off(), None, thr);
        assert!(a[2].rms_dps < 1.0, "{thr} us: {a:?}");
    }
}

/// The 5-inch at half the base gains hovers calmly from PX4's 40 Hz gyro
/// cutoff to 110 Hz.
#[test]
fn the_five_inch_hovers_calmly_across_the_gyro_filter_range() {
    for hz in [40.0, 110.0] {
        let (mut s, a) = hover_sim(QuadParams::quad_5inch(), Some((0.5, 0.5)), Some(hz));
        for x in a {
            assert!(x.rms_dps < 2.0, "{hz} Hz: {a:?}");
        }
        let (t63, overshoot, rms) = yaw_step(&mut s);
        assert!(
            t63 < 400.0 && overshoot < 35.0 && rms < 5.0,
            "{hz} Hz: yaw step {t63} ms {overshoot} % {rms}"
        );
    }
}

/// The gain sweep behind the defaults (ADR-0030): each class's hover and
/// steps with PX4's default rate gains scaled from a quarter to four times.
#[test]
#[ignore = "investigation table, run with --release -- --ignored --nocapture"]
fn airframe_table() {
    for (name, q) in [
        ("5-inch", QuadParams::quad_5inch()),
        ("2 kg", QuadParams::quad_x_2kg_realistic()),
    ] {
        for eff in [(0.25, 0.25), (0.5, 0.5), (1.0, 1.0), (2.0, 2.0), (4.0, 4.0)] {
            let (mut s, a) = hover_sim(q, Some(eff), None);
            show(&format!("{name}, gains x {eff:?}"), &a);
            let (t, o, r) = yaw_step(&mut s);
            s.set_rc(Some([MID, MID, MID, MID]));
            run_for(&mut s, 2.0, |_| {});
            let (rt, ro, rr) = roll_step(&mut s);
            println!(
                "{:<52} yaw step t63 {t:5.0} ms overshoot {o:6.1} % rms {r:6.2} | roll step t63 {rt:5.0} ms overshoot {ro:6.1} % rate rms {rr:6.2}",
                ""
            );
        }
    }
    println!("-- props-off bench, Stabilize, frame free in yaw on the table");
    for thr in [1100u16, 1200, 1300] {
        show(
            &format!("bench {thr} us, defaults"),
            &bench(QuadParams::quad_5inch_props_off(), None, thr),
        );
    }
}

#[test]
#[ignore = "investigation"]
fn five_inch_lpf_probe() {
    for hz in [30.0f32, 40.0, 60.0, 80.0] {
        let (mut s, a) = hover_sim(QuadParams::quad_5inch(), None, Some(hz));
        show(&format!("5-inch defaults, GYRO_LPF_HZ {hz}"), &a);
        let (t, o, r) = yaw_step(&mut s);
        println!("   yaw step {t} ms {o:.1} % rms {r:.2}");
    }
}
