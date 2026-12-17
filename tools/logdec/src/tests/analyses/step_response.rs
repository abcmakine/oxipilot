// SPDX-License-Identifier: BSD-3-Clause
//! Step responses: rate and angle steps, simulated stick steps, RC logging.

use super::*;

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
