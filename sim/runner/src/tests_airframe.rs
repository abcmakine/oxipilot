// SPDX-License-Identifier: GPL-3.0-or-later
//! The INDI effectiveness has to match the airframe (ADR-0020): the
//! autopilot built for one vehicle against the plant of another, with
//! rotor reaction torque and output delay in the plant. Simulation only;
//! the 5-inch plant is assumed from typical parts (`QuadParams::quad_5inch`).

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

/// The plant `quad` with the autopilot built for `prop_in` (`None`: the
/// reference model), taken off in AltHold to 3 m and left to hover with the
/// sticks centred; the body rates over 2 s.
pub(crate) fn hover(quad: QuadParams, prop_in: Option<f32>) -> [Axis; 3] {
    hover_sim(quad, prop_in, 0.5).1
}

/// [`hover`] with `INDI_YAW_G2` at `g2`; also returns the sim, hovering.
pub(crate) fn hover_sim(quad: QuadParams, prop_in: Option<f32>, g2: f32) -> (Sim, [Axis; 3]) {
    hover_sim_lpf(quad, prop_in, g2, None)
}

/// [`hover_sim`] with the autopilot's `GYRO_LPF_HZ` chosen.
pub(crate) fn hover_sim_lpf(
    quad: QuadParams,
    prop_in: Option<f32>,
    g2: f32,
    lpf_hz: Option<f32>,
) -> (Sim, [Axis; 3]) {
    let mut s = Sim::new(SimConfig {
        gyro_lpf_hz: lpf_hz,
        duration_s: 0.0,
        seed: 41,
        quad,
        controller_prop_in: prop_in,
        ..SimConfig::default()
    });
    s.set_param(ParamId::from_name("INDI_YAW_G2"), ParamValue::F32(g2));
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
pub(crate) fn bench(quad: QuadParams, prop_in: Option<f32>, thr_us: u16) -> [Axis; 3] {
    bench_g2(quad, prop_in, thr_us, 0.5)
}

/// [`bench`] with `INDI_YAW_G2` at `g2`.
pub(crate) fn bench_g2(quad: QuadParams, prop_in: Option<f32>, thr_us: u16, g2: f32) -> [Axis; 3] {
    bench_lpf(quad, prop_in, thr_us, g2, None)
}

/// [`bench_g2`] with the autopilot's `GYRO_LPF_HZ` chosen.
pub(crate) fn bench_lpf(
    quad: QuadParams,
    prop_in: Option<f32>,
    thr_us: u16,
    g2: f32,
    lpf_hz: Option<f32>,
) -> [Axis; 3] {
    let mut s = Sim::new(SimConfig {
        gyro_lpf_hz: lpf_hz,
        duration_s: 0.0,
        seed: 42,
        quad,
        controller_prop_in: prop_in,
        compliance: ComplianceConfig::bench(),
        env: Environment {
            ground_yaw_friction_nms: Some(0.03),
            ..Environment::default()
        },
        ..SimConfig::default()
    });
    s.set_param(ParamId::from_name("INDI_YAW_G2"), ParamValue::F32(g2));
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

/// The board's bench finding, in simulation: props off, the frame on a
/// table, the autopilot of before ADR-0020 (reference model, no
/// rotor-acceleration term) holds the yaw in a limit cycle (on the board
/// about 35..45 Hz and 12 deg/s; here about 56 Hz and 5..10 deg/s rms, the
/// plant's delay and motor lag being assumptions). With the 5-inch model
/// and the default term nothing is left.
#[test]
fn the_props_off_bench_yaw_cycle_is_reproduced_and_gone_with_the_matched_model() {
    let off = QuadParams::quad_5inch_props_off();
    // The firmware of that day: the reference model, no rotor term and
    // the fixed 30 Hz gyro filter.
    let before = bench_lpf(off, None, 1200, 0.0, Some(30.0))[2];
    assert!(before.rms_dps > 3.0, "{before:?}");
    assert!((40.0..70.0).contains(&before.hz), "{before:?}");
    // The cycle is the model's, not the filter's: at today's 60 Hz it is
    // still there, only faster.
    let at_60 = bench_g2(off, None, 1200, 0.0)[2];
    assert!(at_60.rms_dps > 3.0 && at_60.hz > before.hz, "{at_60:?}");
    let after = bench(off, Some(5.0), 1200)[2];
    assert!(
        after.rms_dps < 0.1 * before.rms_dps && after.rms_dps < 0.5,
        "{after:?}"
    );
}

/// In flight the reference model on the 5-inch plant cycles in yaw (the
/// model believes in 13 times the yaw inertia); roll and pitch stay calm
/// in a hover but respond less well. The 5-inch model (the default
/// `VEH_PROP_IN` 5) flies it on every axis.
#[test]
fn the_reference_model_on_a_five_inch_cycles_in_yaw_and_the_five_inch_model_does_not() {
    let five = QuadParams::quad_5inch();
    let before = hover(five, None);
    assert!(before[2].rms_dps > 20.0, "yaw {:?}", before[2]);
    let (mut s, after) = hover_sim(five, Some(5.0), 0.5);
    for a in after {
        assert!(a.rms_dps < 0.5, "{after:?}");
    }
    let (t63, overshoot, rms) = yaw_step(&mut s);
    assert!(
        t63 < 150.0 && overshoot < 10.0 && rms < 0.5,
        "yaw step {t63} ms {overshoot} % {rms}"
    );
    s.set_rc(Some([MID, MID, MID, MID]));
    run_for(&mut s, 2.0, |_| {});
    let (t63, overshoot, rms) = roll_step(&mut s);
    assert!(
        t63 < 300.0 && overshoot < 15.0 && rms < 1.0,
        "roll step {t63} ms {overshoot} % {rms}"
    );
}

/// The rotor-acceleration term is what holds the 5-inch yaw in flight:
/// its rotors' spin-up reaction is many times its drag torque, and plain
/// INDI with the right inertia still cycles (about 50 Hz). The default
/// keeps it calm for rotor inertias from a sixth to twice the assumed
/// one (1e-6..1.2e-5 kg·m², assumed 6e-6).
#[test]
fn the_five_inch_hovers_calmly_across_the_gyro_filter_range() {
    for hz in [20.0, 110.0] {
        let (mut s, a) = hover_sim_lpf(QuadParams::quad_5inch(), Some(5.0), 0.5, Some(hz));
        for x in a {
            assert!(x.rms_dps < 0.5, "{hz} Hz: {a:?}");
        }
        let (t63, overshoot, rms) = yaw_step(&mut s);
        assert!(
            t63 < 150.0 && overshoot < 10.0 && rms < 0.5,
            "{hz} Hz: yaw step {t63} ms {overshoot} % {rms}"
        );
    }
}

#[test]
fn the_rotor_term_holds_the_five_inch_yaw_over_a_range_of_rotor_inertia() {
    let five = QuadParams::quad_5inch();
    let plain = hover_sim(five, Some(5.0), 0.0).1[2];
    assert!(plain.rms_dps > 20.0 && plain.hz > 30.0, "{plain:?}");
    for jr in [1e-6f32, 1.2e-5] {
        let a = hover(
            QuadParams {
                rotor_inertia_kgm2: jr,
                ..five
            },
            Some(5.0),
        );
        assert!(a[2].rms_dps < 0.5, "J_r {jr}: {a:?}");
    }
}

/// The reference vehicle (the SITL default) is not disturbed: hover and
/// yaw step as before the rotor term, with and without the output delay.
#[test]
fn the_reference_vehicle_flies_as_before() {
    for q in [QuadParams::quad_x_2kg(), QuadParams::quad_x_2kg_realistic()] {
        let (mut s, a) = hover_sim(q, None, 0.5);
        for x in a {
            assert!(x.rms_dps < 0.5, "{a:?}");
        }
        let (t63, overshoot, rms) = yaw_step(&mut s);
        assert!(
            t63 < 150.0 && overshoot < 10.0 && rms < 0.5,
            "yaw step {t63} ms {overshoot} % {rms}"
        );
    }
}

#[test]
#[ignore = "investigation table, run with --release -- --ignored --nocapture"]
fn airframe_table() {
    let five = QuadParams::quad_5inch();
    let off = QuadParams::quad_5inch_props_off();
    let ref_ = QuadParams::quad_x_2kg();
    let real = QuadParams::quad_x_2kg_realistic();
    println!("-- hover, sticks centred: peak and rms of the true body rates");
    for (label, q, m, g2) in [
        ("reference plant, reference model, no G2", ref_, None, 0.0),
        ("reference plant, reference model", ref_, None, 0.5),
        ("reference + 2 ms delay, reference model", real, None, 0.5),
        (
            "reference + 2 ms delay, VEH_PROP_IN 5",
            real,
            Some(5.0),
            0.5,
        ),
        ("5-inch plant, reference model, no G2", five, None, 0.0),
        ("5-inch plant, reference model", five, None, 0.5),
        ("5-inch plant, VEH_PROP_IN 5, no G2", five, Some(5.0), 0.0),
        ("5-inch plant, VEH_PROP_IN 5", five, Some(5.0), 0.5),
        ("5-inch plant, VEH_PROP_IN 7", five, Some(7.0), 0.5),
    ] {
        let (mut s, a) = hover_sim(q, m, g2);
        show(label, &a);
        let (t, o, r) = yaw_step(&mut s);
        s.set_rc(Some([MID, MID, MID, MID]));
        run_for(&mut s, 2.0, |_| {});
        let (rt, ro, rr) = roll_step(&mut s);
        println!(
            "{:<52} yaw step t63 {t:5.0} ms overshoot {o:6.1} % rms {r:6.2} | roll step t63 {rt:5.0} ms overshoot {ro:6.1} % rate rms {rr:6.2}",
            ""
        );
    }
    println!("-- GYRO_LPF_HZ sweep: hover rates, then steps");
    for (name, q, m) in [("5-inch", five, Some(5.0)), ("reference", real, None)] {
        for hz in [20.0f32, 30.0, 45.0, 60.0, 80.0, 110.0] {
            let (mut s, a) = hover_sim_lpf(q, m, 0.5, Some(hz));
            show(&format!("{name}, GYRO_LPF_HZ {hz}"), &a);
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
            &format!("bench {thr} us, reference model, no G2"),
            &bench_g2(off, None, thr, 0.0),
        );
        show(
            &format!("bench {thr} us, reference model"),
            &bench(off, None, thr),
        );
        show(
            &format!("bench {thr} us, VEH_PROP_IN 5, no G2"),
            &bench_g2(off, Some(5.0), thr, 0.0),
        );
        show(
            &format!("bench {thr} us, VEH_PROP_IN 5"),
            &bench(off, Some(5.0), thr),
        );
    }
    println!("-- 5-inch plant (VEH_PROP_IN 5): rotor inertia and INDI_YAW_G2");
    for jr in [0.0f32, 1e-6, 2e-6, 6e-6, 1.2e-5, 2.4e-5] {
        for g2 in [0.2f32, 0.5, 1.0] {
            let (mut s, a) = hover_sim(
                QuadParams {
                    rotor_inertia_kgm2: jr,
                    ..five
                },
                Some(5.0),
                g2,
            );
            let (t63, os, rms) = yaw_step(&mut s);
            println!(
                "J_r {jr:8.1e} INDI_YAW_G2 {g2:3.1}: hover yaw {:4.0} Hz rms {:7.2} | step t63 {t63:5.0} ms overshoot {os:6.1} % rms {rms:7.2}",
                a[2].hz, a[2].rms_dps
            );
        }
    }
}
