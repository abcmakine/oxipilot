// SPDX-License-Identifier: BSD-3-Clause
//! The neural-network door at the `step()` contract (ADR-0054): a twin
//! fed results against one fed none, on the same inputs. No plant: the
//! rate loop's state depends on the inputs only, so a twin's torque is
//! the other's plus what the port added. The envelope of each port on its
//! own is in its file (`port_tests!`).

use crate::nn::signals as s;
use crate::*;
use core_types::nn::{NN_OUT_MAX, NnPort, NnPortState, NnPortStatus, NnResult, port_events};
use core_types::{GnssFix, GnssFixType, ImuSample, MagSample, ParamValue, RcInput, SensorId};

const G: f32 = 9.806_65;
pub(crate) const HASH: i32 = 0x0034_5678;

pub(crate) fn rc8(throttle_us: u16, arm_us: u16) -> RcInput {
    let mut r = RcInput::default();
    r.channels[..6].copy_from_slice(&[1500, 1500, throttle_us, 1500, arm_us, 1500]);
    r.channel_count = 8;
    r
}

/// One still step at `k` ms with GNSS and a compass, and `nn` as the
/// network's result.
pub(crate) fn step(a: &mut Autopilot, k: u64, r: RcInput, nn: Option<NnResult>) -> Outputs {
    let ts = Timestamp::from_micros(k * 1000);
    let imu = [ImuSample {
        t: ts,
        id: SensorId(0),
        // A small rate, so the rate loop has something to do.
        gyro_rps: Vec3::new(0.02, -0.01, 0.005),
        accel_mps2: Vec3::new(0.0, 0.0, -G),
        temp_c: 25.0,
        gyro_clipped: false,
        accel_clipped: false,
    }];
    let mag = [MagSample {
        t: ts,
        id: SensorId(0),
        field_gauss: Vec3::new(0.26, 0.0, 0.37),
    }];
    let gnss = [GnssFix {
        t: ts,
        id: SensorId(0),
        fix_type: GnssFixType::Fix3d,
        lat_1e7: 399_334_000,
        lon_1e7: 328_597_000,
        alt_mm: 938_000,
        vel_ned_mps: Vec3::ZERO,
        h_acc_m: 0.5,
        v_acc_m: 0.8,
        s_acc_mps: 0.1,
        satellites: 14,
        utc_us: 0,
    }];
    a.step(
        ts,
        &Inputs {
            imu: &imu,
            mag: &mag,
            gnss: if k.is_multiple_of(100) { &gnss } else { &[] },
            rc: Some(r),
            nn_result: nn,
            ..Inputs::empty()
        },
    )
}

pub(crate) fn set(a: &mut Autopilot, name: &str, v: i32) {
    tests::set_param(a, name, ParamValue::I32(v));
}

/// A SITL autopilot armed in Stabilize and counted in the air, at step
/// 3003, with the door on and the rate feedforward port in `mode`.
fn flying(rate_ff_mode: i32) -> Autopilot {
    let mut a = Autopilot::new(Config::sitl());
    set(&mut a, "NN_ENABLE", 1);
    set(&mut a, "NN_RATE_FF_MODE", rate_ff_mode);
    set(&mut a, "NN_RATE_FF_HASH", HASH);
    tests::set_param(&mut a, "NN_RAMP_S", ParamValue::F32(0.1));
    let idle = rc8(1000, 1000);
    for k in 0..3001 {
        step(&mut a, k, idle, None);
    }
    step(&mut a, 3001, rc8(1000, 2000), None);
    step(&mut a, 3002, rc8(1500, 2000), None);
    assert!(a.mode().allows_armed());
    a.landed = false;
    a
}

/// A result for `port` from the snapshot of the step before (age 1).
pub(crate) fn result(a: &Autopilot, port: NnPort, v: f32) -> NnResult {
    let mut y = [0.0; NN_OUT_MAX];
    y[..3].fill(v);
    #[allow(clippy::cast_possible_truncation)]
    let seq = a.step_count() as u32;
    NnResult {
        port: port as u8,
        len: 3,
        seq,
        #[allow(clippy::cast_sign_loss)]
        model_hash: HASH as u32,
        ood: 0,
        y,
    }
}

/// The two twins' outputs agree in everything but the ports' status.
fn same_but_status(a: &Outputs, b: &Outputs) -> bool {
    let mut b = *b;
    b.nn = a.nn;
    *a == b
}

#[test]
fn with_nn_enable_0_every_port_is_off_and_nothing_is_filled() {
    let mut a = Autopilot::new(Config::sitl());
    set(&mut a, "NN_RATE_FF_MODE", 2);
    set(&mut a, "NN_RATE_FF_HASH", HASH);
    let r = result(&a, NnPort::RateFeedforward, 0.05);
    let o = step(&mut a, 0, rc8(1000, 1000), Some(r));
    assert!(o.nn.iter().all(|p| *p == NnPortStatus::OFF));
    assert!(a.nn_snapshot().is_none());
}

#[test]
fn with_every_port_off_a_result_changes_nothing() {
    let mut a = flying(0);
    let mut b = flying(0);
    for k in 3003..3500 {
        let r = result(&b, NnPort::RateFeedforward, 0.05);
        let oa = step(&mut a, k, rc8(1500, 2000), None);
        let ob = step(&mut b, k, rc8(1500, 2000), Some(r));
        assert_eq!(oa, ob, "step {k}");
    }
}

#[test]
fn a_shadow_port_logs_its_term_and_adds_nothing() {
    let mut a = flying(1);
    let mut b = flying(1);
    let mut last = Outputs::default();
    for k in 3003..3500 {
        let r = result(&b, NnPort::RateFeedforward, 0.05);
        let oa = step(&mut a, k, rc8(1500, 2000), None);
        last = step(&mut b, k, rc8(1500, 2000), Some(r));
        assert!(same_but_status(&oa, &last), "step {k}");
    }
    let p = last.nn[NnPort::RateFeedforward as usize];
    assert_eq!(p.state, NnPortState::Shadow);
    assert!(p.term[0] > 0.0 && p.term[0] <= 0.05 + 1e-6);
}

#[test]
fn an_active_rate_feedforward_adds_its_bounded_term_to_the_torque() {
    let mut a = flying(2);
    let mut b = flying(2);
    let mut engaged = false;
    for k in 3003..3500 {
        // Far above the 0.10 bound for 0.2 s, then within it.
        let v = if k < 3200 { 1.0 } else { 0.05 };
        let r = result(&b, NnPort::RateFeedforward, v);
        let oa = step(&mut a, k, rc8(1500, 2000), None);
        let ob = step(&mut b, k, rc8(1500, 2000), Some(r));
        let p = ob.nn[NnPort::RateFeedforward as usize];
        engaged |= p.events & port_events::ENGAGED != 0;
        let d = ob.demanded_wrench.torque_nm - oa.demanded_wrench.torque_nm;
        assert!(d.x.abs() <= 0.10 + 1e-6, "step {k}: {d:?}");
        assert!((d.x - p.term[0]).abs() < 1e-6, "step {k}: {d:?} {p:?}");
    }
    assert!(engaged);
    let ff = b.nn_port_applied(NnPort::RateFeedforward);
    assert!(ff.is_some_and(|t| (t[0] - 0.05).abs() < 1e-6), "{ff:?}");
}

#[test]
fn a_stale_result_has_no_effect() {
    let mut a = flying(2);
    let mut b = flying(2);
    for k in 3003..3300 {
        let mut r = result(&b, NnPort::RateFeedforward, 0.05);
        r.seq = r.seq.wrapping_sub(5);
        let oa = step(&mut a, k, rc8(1500, 2000), None);
        let ob = step(&mut b, k, rc8(1500, 2000), Some(r));
        assert!(same_but_status(&oa, &ob), "step {k}");
        assert_eq!(
            ob.nn[NnPort::RateFeedforward as usize].state,
            NnPortState::Standby
        );
    }
}

#[test]
fn a_lost_source_ramps_out_over_a_tenth_of_a_second_and_then_adds_nothing() {
    let mut b = flying(2);
    for k in 3003..3300 {
        let r = result(&b, NnPort::RateFeedforward, 0.05);
        step(&mut b, k, rc8(1500, 2000), Some(r));
    }
    let port = NnPort::RateFeedforward as usize;
    let mut prev = 0.05f32;
    let mut zero_at = None;
    for k in 3300..3450 {
        let o = step(&mut b, k, rc8(1500, 2000), None);
        let term = o.nn[port].term[0];
        // Held while the last result is young enough (2 steps), then a
        // linear fall of at most 0.05 / 100 per step.
        assert!(
            term <= prev && prev - term <= 0.05 / 100.0 * 1.01,
            "step {k}: {prev} -> {term}"
        );
        if term == 0.0 && zero_at.is_none() {
            zero_at = Some(k);
        }
        prev = term;
    }
    assert!(zero_at.is_some_and(|k| k <= 3300 + 2 + 101), "{zero_at:?}");
    assert!(b.nn_port_applied(NnPort::RateFeedforward).is_none());
}

#[test]
fn the_snapshot_is_the_last_step_in_si_units() {
    let mut a = flying(0);
    step(&mut a, 3003, rc8(1500, 2000), None);
    let o = a.nn_snapshot().unwrap_or_else(|| panic!("NN_ENABLE 1"));
    #[allow(clippy::cast_possible_truncation)]
    let seq = a.step_count() as u32;
    assert_eq!(o.seq, seq);
    assert_eq!(o.t_us, 3_003_000);
    assert_eq!(usize::from(o.len), s::NN_OBS_LEN);
    assert_ne!(o.flags & core_types::nn::snapshot_flags::ARMED, 0);
    assert_ne!(o.flags & s::Group::Attitude.bit(), 0);
    assert!(o.x[s::RATE_X].is_finite());
    assert!(o.x[s::HOVER_THRUST].is_finite());
}

#[test]
fn a_shadow_monitor_judges_results_on_the_ground_and_counts_each_refusal() {
    // The bench case: disarmed, landed, the monitor in shadow. It reports
    // its state and age and counts what it took and why it refused,
    // without acting.
    let mut a = Autopilot::new(Config::sitl());
    set(&mut a, "NN_ENABLE", 1);
    set(&mut a, "NN_MON_MODE", 1);
    set(&mut a, "NN_MON_HASH", HASH);
    let idle = rc8(1000, 1000);
    step(&mut a, 0, idle, None);
    let score = |a: &Autopilot, v: f32| {
        let mut r = result(a, NnPort::Monitor, v);
        r.len = crate::nn::port_len(NnPort::Monitor);
        r
    };
    let r = score(&a, 0.5);
    let o = step(&mut a, 1, idle, Some(r));
    assert!(!a.mode().allows_armed());
    assert_eq!(o.nn[0].state, NnPortState::Shadow);
    assert_eq!(o.nn[0].age, 1);
    assert_eq!(o.nn[0].term[0], 0.5, "the score is visible");
    assert!(
        a.nn_port_applied(NnPort::Monitor).is_none(),
        "shadow never acts"
    );
    let mut foreign = score(&a, 0.5);
    foreign.model_hash ^= 1;
    step(&mut a, 2, idle, Some(foreign));
    let mut stale = score(&a, 0.5);
    stale.seq = stale.seq.wrapping_sub(10_000);
    step(&mut a, 3, idle, Some(stale));
    let r = score(&a, f32::NAN);
    step(&mut a, 4, idle, Some(r));
    let mut short = score(&a, 0.5);
    short.len = 2;
    step(&mut a, 5, idle, Some(short));
    let t = a.nn_tally(NnPort::Monitor);
    assert_eq!(
        (t.ok, t.foreign, t.stale, t.nonfinite, t.shape),
        (1, 1, 1, 1, 1)
    );
    // A result for another port is not the monitor's.
    let r = result(&a, NnPort::HoverThrust, 0.0);
    step(&mut a, 6, idle, Some(r));
    assert_eq!(a.nn_tally(NnPort::Monitor).ok, 1);
    // NN_ENABLE 0 clears the counts.
    set(&mut a, "NN_ENABLE", 0);
    step(&mut a, 7, idle, None);
    assert_eq!(a.nn_tally(NnPort::Monitor), crate::nn::Tally::default());
    assert!(!a.nn_on());
}
