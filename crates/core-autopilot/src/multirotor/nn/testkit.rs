// SPDX-License-Identifier: BSD-3-Clause
//! The tests every port carries (ADR-0054 section 12): `port_tests!(SPEC)`
//! in the port's file runs each of these against its envelope. A new port
//! gets them by that one line.

use core_types::nn::{NN_OUT_MAX, NN_TERM_MAX, NnPortState, NnResult, port_events};

use super::port::{Bound, DECAY_S, Port, PortConfig, PortSpec, Tally, Tick};

const HZ: f32 = 1000.0;
const DT: f32 = 1.0 / HZ;
const HASH: u32 = 0xC0FF_EE00;

fn cfg(ramp_s: f32) -> PortConfig {
    PortConfig {
        mode: 2,
        gain: 1.0,
        hash: HASH,
        ramp_s,
    }
}

fn result(spec: &PortSpec, seq: u32, v: f32) -> NnResult {
    let mut y = [0.0; NN_OUT_MAX];
    for x in y.iter_mut().take(usize::from(spec.len)) {
        *x = v;
    }
    NnResult {
        port: spec.port,
        len: spec.len,
        seq,
        model_hash: HASH,
        ood: 0,
        y,
    }
}

/// Steps `n` times from `seq0`, a result of `make(seq)` each step; the
/// last status and the last step's counter.
fn run(
    p: &mut Port,
    c: &PortConfig,
    seq0: u32,
    n: u32,
    flying: bool,
    make: &dyn Fn(u32) -> Option<NnResult>,
) -> (core_types::NnPortStatus, u32) {
    let mut st = core_types::NnPortStatus::OFF;
    let mut seq = seq0;
    for _ in 0..n {
        seq = seq.wrapping_add(1);
        let r = make(seq);
        st = p.step(
            c,
            &Tick {
                seq,
                dt_s: DT,
                loop_hz: HZ,
                armed: true,
                flying,
                result: r.as_ref(),
            },
            &mut Tally::default(),
        );
    }
    (st, seq)
}

fn bound_of(spec: &PortSpec) -> [f32; NN_TERM_MAX] {
    match spec.bound {
        Bound::None => [f32::INFINITY; NN_TERM_MAX],
        Bound::PerAxis(b) => b,
        Bound::Horizontal {
            horizontal,
            vertical,
        } => [horizontal, horizontal, vertical],
    }
}

fn len(spec: &PortSpec) -> usize {
    usize::from(spec.len)
}

/// Whether `v` is within the port's bound scaled by `gain`.
fn within(spec: &PortSpec, v: [f32; NN_TERM_MAX], gain: f32) -> bool {
    let e = 1.0001;
    match spec.bound {
        Bound::None => true,
        Bound::PerAxis(b) => (0..NN_TERM_MAX).all(|i| v[i].abs() <= b[i] * gain * e),
        Bound::Horizontal {
            horizontal,
            vertical,
        } => {
            libm::sqrtf(v[0] * v[0] + v[1] * v[1]) <= horizontal * gain * e
                && v[2].abs() <= vertical * gain * e
        }
    }
}

/// A result far above the bound is clamped: what is added never passes
/// the bound (scaled by `gain`), and the port latches once it has sat at
/// the bound for 0.5 s.
fn clamped_at(spec: &PortSpec, gain: f32) {
    let mut p = Port::new(*spec);
    let c = PortConfig { gain, ..cfg(0.0) };
    let mut peak = 0.0f32;
    let mut latched = false;
    for k in 1..=2_000u32 {
        let r = result(spec, k - 1, 1.0e3);
        let st = p.step(
            &c,
            &Tick {
                seq: k,
                dt_s: DT,
                loop_hz: HZ,
                armed: true,
                flying: true,
                result: Some(&r),
            },
            &mut Tally::default(),
        );
        if !spec.actuates() {
            assert_eq!(st.term[0], 1.0e3, "the monitor's score is the raw value");
            assert!(p.applied().is_none(), "the monitor never acts");
            continue;
        }
        if let Some(a) = p.applied() {
            assert!(within(spec, a, gain), "{a:?} over the bound");
            peak = peak.max(a[0].abs());
        }
        latched |= st.state == NnPortState::Latched;
    }
    if spec.actuates() {
        // Within the 0.5 s before the latch the slew limit may not let it
        // reach the bound (the hover port); it latched all the same.
        assert!(latched, "at the bound for longer than 0.5 s latches");
        assert!(peak > 0.0 && peak <= bound_of(spec)[0] * gain * 1.0001);
    }
}

/// A result far above the bound is clamped to it.
pub fn above_the_bound_is_clamped(spec: &PortSpec) {
    clamped_at(spec, 1.0);
}

/// A gain lowers the bound.
pub fn the_gain_lowers_the_bound(spec: &PortSpec) {
    clamped_at(spec, 0.25);
}

/// One step after the first result, the term moved by at most the slew.
pub fn the_term_is_slew_limited(spec: &PortSpec) {
    if !spec.actuates() {
        return;
    }
    let mut p = Port::new(*spec);
    run(&mut p, &cfg(0.0), 0, 1, true, &|s| {
        Some(result(spec, s - 1, 1.0e3))
    });
    let applied = p.applied().unwrap_or([f32::NAN; NN_TERM_MAX]);
    for v in applied.iter().take(len(spec)) {
        assert!(v.abs() <= spec.slew_per_s * DT * 1.0001, "{applied:?}");
    }
}

/// The blend ramps from 0 to 1 over `NN_RAMP_S`.
pub fn the_blend_ramps_in(spec: &PortSpec) {
    if !spec.actuates() {
        return;
    }
    let mut p = Port::new(*spec);
    let (st, _) = run(&mut p, &cfg(1.0), 0, 500, true, &|s| {
        Some(result(spec, s - 1, 0.0))
    });
    assert!((st.blend - 0.5).abs() < 0.01, "half way: {}", st.blend);
    assert_eq!(
        st.events & port_events::ENGAGED,
        0,
        "engaged is raised once"
    );
    let (st, _) = run(&mut p, &cfg(1.0), 500, 600, true, &|s| {
        Some(result(spec, s - 1, 0.0))
    });
    assert_eq!(st.blend, 1.0);
    assert_eq!(st.state, NnPortState::Engaged);
}

/// When results stop, the term decays linearly to zero within
/// `DECAY_S` after the last one went stale, and then adds nothing.
pub fn a_lost_source_decays_to_zero(spec: &PortSpec) {
    if !spec.actuates() {
        return;
    }
    let mut p = Port::new(*spec);
    let small = bound_of(spec)[0] * 0.5;
    let (_, seq) = run(&mut p, &cfg(0.0), 0, 3_000, true, &|s| {
        Some(result(spec, s - 1, small))
    });
    let before = p.applied().map_or(0.0, |a| a[0]);
    assert!(before > 0.0);
    let max_age = spec.max_age(HZ);
    // Within the maximum age the last result still acts unchanged.
    run(&mut p, &cfg(0.0), seq, max_age - 1, true, &|_| None);
    assert_eq!(p.applied().map(|a| a[0]), Some(before));
    // Then the decay: linear, no step larger than its share.
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let steps = (DECAY_S / DT) as u32;
    let mut prev = before;
    for k in 0..steps + 2 {
        run(&mut p, &cfg(0.0), seq + max_age - 1 + k, 1, true, &|_| None);
        let now = p.applied().map_or(0.0, |a| a[0]);
        assert!(
            now <= prev && prev - now <= before * DT / DECAY_S * 1.01,
            "{prev} -> {now}"
        );
        prev = now;
    }
    assert!(p.applied().is_none(), "after the decay nothing is added");
}

/// At the bound for longer than 0.5 s latches the port until disarm.
pub fn a_saturated_port_latches_until_disarm(spec: &PortSpec) {
    if !spec.actuates() {
        return;
    }
    let mut p = Port::new(*spec);
    let (st, seq) = run(&mut p, &cfg(0.0), 0, 2_000, true, &|s| {
        Some(result(spec, s - 1, 1.0e3))
    });
    assert_eq!(st.state, NnPortState::Latched);
    assert!(p.applied().is_none());
    // Good results do not unlatch it.
    let (st, seq) = run(&mut p, &cfg(0.0), seq, 100, true, &|s| {
        Some(result(spec, s - 1, 0.0))
    });
    assert_eq!(st.state, NnPortState::Latched);
    // A disarm does.
    p.step(
        &cfg(0.0),
        &Tick {
            seq: seq + 1,
            dt_s: DT,
            loop_hz: HZ,
            armed: false,
            flying: false,
            result: None,
        },
        &mut Tally::default(),
    );
    let (st, _) = run(&mut p, &cfg(0.0), seq + 1, 10, true, &|s| {
        Some(result(spec, s - 1, 0.0))
    });
    assert_ne!(st.state, NnPortState::Latched);
}

/// A non-finite output is refused: nothing acts.
pub fn a_nan_result_has_no_effect(spec: &PortSpec) {
    let mut p = Port::new(*spec);
    let (st, _) = run(&mut p, &cfg(0.0), 0, 100, true, &|s| {
        Some(result(spec, s - 1, f32::NAN))
    });
    assert!(p.applied().is_none());
    assert_eq!(st.age, u16::MAX);
}

/// A result older than the port's maximum age, or from the future, has no
/// effect.
pub fn a_stale_or_future_result_has_no_effect(spec: &PortSpec) {
    let max_age = spec.max_age(HZ);
    let mut p = Port::new(*spec);
    let (st, _) = run(&mut p, &cfg(0.0), 1_000, 100, true, &|s| {
        Some(result(spec, s - max_age - 1, 0.01))
    });
    assert!(p.applied().is_none());
    assert_eq!(st.age, u16::MAX);
    let mut p = Port::new(*spec);
    run(&mut p, &cfg(0.0), 1_000, 100, true, &|s| {
        Some(result(spec, s + 1, 0.01))
    });
    assert!(p.applied().is_none());
    // Across the counter's wrap a fresh result is still fresh.
    let mut p = Port::new(*spec);
    let (st, _) = run(&mut p, &cfg(0.0), u32::MAX - 5, 10, true, &|s| {
        Some(result(spec, s.wrapping_sub(1), 0.0))
    });
    assert_eq!(st.age, 1);
}

/// A result from another model is ignored and said once.
pub fn another_model_is_ignored(spec: &PortSpec) {
    let mut p = Port::new(*spec);
    let mut first = None;
    for k in 1..=50u32 {
        let mut r = result(spec, k - 1, 0.01);
        r.model_hash = HASH ^ 1;
        let st = p.step(
            &cfg(0.0),
            &Tick {
                seq: k,
                dt_s: DT,
                loop_hz: HZ,
                armed: true,
                flying: true,
                result: Some(&r),
            },
            &mut Tally::default(),
        );
        if st.events & port_events::MODEL_MISMATCH != 0 {
            assert!(first.is_none(), "said once");
            first = Some(k);
        }
        assert!(p.applied().is_none());
    }
    assert_eq!(first, Some(1));
}

/// Mode 0: nothing is read and nothing acts; mode 1 (shadow) computes the
/// term but never applies it.
pub fn off_and_shadow_never_act(spec: &PortSpec) {
    let mut p = Port::new(*spec);
    let off = PortConfig {
        mode: 0,
        ..cfg(0.0)
    };
    let (st, _) = run(&mut p, &off, 0, 100, true, &|s| {
        Some(result(spec, s - 1, 0.01))
    });
    assert_eq!(st, core_types::NnPortStatus::OFF);
    assert!(p.applied().is_none());
    let shadow = PortConfig {
        mode: 1,
        ..cfg(0.0)
    };
    let (st, _) = run(&mut p, &shadow, 0, 100, true, &|s| {
        Some(result(spec, s - 1, 0.01))
    });
    assert_eq!(st.state, NnPortState::Shadow);
    assert!(p.applied().is_none());
    if spec.actuates() {
        assert!(st.term[0] > 0.0, "shadow logs what it would add");
    }
}

/// An in-loop port does not act on the ground.
pub fn nothing_acts_on_the_ground(spec: &PortSpec) {
    if !spec.actuates() {
        return;
    }
    let mut p = Port::new(*spec);
    run(&mut p, &cfg(0.0), 0, 100, false, &|s| {
        Some(result(spec, s - 1, 0.01))
    });
    assert!(p.applied().is_none());
}
