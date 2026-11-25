// SPDX-License-Identifier: BSD-3-Clause
//! Tests of package E2 (ADR-0041 part 7): the delayed filter with IMU and
//! barometer.

use super::baro::{ground_effect_dead_zone, pressure_height_m};
use super::buffer::{Ring, Stamped};
use super::covariance::GRAVITY_MPS2;
use super::filter::{Config, Ekf, Unit};
use super::fuse::{Fusion, SparseRow};
use super::imu::{DownSampler, ImuInput, clipped_axes};
use super::output::{DelayedState, OutputPredictor};
use super::state::{ACCEL_BIAS, GYRO_BIAS, POS, VEL};
use core_math::QuatExt;
use core_types::{Quat, Vec3};

const IMU_US: u64 = 1_000;
const BARO_EVERY: u64 = 20;

/// ISA pressure at a height, Pa (the inverse of `pressure_height_m`).
fn isa_pa(h_m: f32) -> f32 {
    101_325.0 * libm::powf(1.0 - 2.255_77e-5 * h_m, 5.255_88)
}

/// A 1 kHz IMU and a 50 Hz barometer driving the filter, one delayed
/// unit per step.
struct Rig<const N: usize> {
    f: Ekf<N>,
    t_us: u64,
    k: u64,
    /// Calls to the delayed half every this many steps.
    unit_every: u64,
}

impl<const N: usize> Rig<N> {
    fn new(cfg: Config) -> Self {
        Self {
            f: Ekf::new(cfg),
            t_us: 0,
            k: 0,
            unit_every: 1,
        }
    }

    fn step(&mut self, gyro: Vec3, accel: Vec3, clip: [bool; 3], baro_h: Option<f32>) {
        self.t_us += IMU_US;
        self.k += 1;
        self.f.on_imu(&ImuInput {
            t_us: self.t_us,
            dt_s: 1e-3,
            gyro_rps: gyro,
            accel_mps2: accel,
            accel_clip: clip,
        });
        if let Some(h) = baro_h
            && self.k.is_multiple_of(BARO_EVERY)
        {
            self.f.push_baro(self.t_us, isa_pa(h));
        }
        if self.k.is_multiple_of(self.unit_every) {
            let _ = self.f.run_delayed_unit();
        }
    }

    /// At rest, level, barometer at `h`, for `s` seconds.
    fn rest(&mut self, s: f32, h: Option<f32>) {
        let still = Vec3::new(0.0, 0.0, -GRAVITY_MPS2);
        for _ in 0..secs(s) {
            self.step(Vec3::ZERO, still, [false; 3], h);
        }
    }
}

#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "test durations"
)]
fn secs(s: f32) -> u64 {
    (s * 1000.0) as u64
}

// ---- buffers, IMU ----

#[derive(Clone, Copy, Debug, PartialEq)]
struct T(u64);
impl Stamped for T {
    fn t_us(&self) -> u64 {
        self.0
    }
}

#[test]
fn a_full_ring_overwrites_its_oldest_entry() {
    let mut r: Ring<T, 8> = Ring::new(T(0), 3);
    assert!(!r.push(T(1)));
    assert!(!r.push(T(2)));
    assert!(!r.push(T(3)));
    assert!(r.push(T(4)), "the fourth push overwrites");
    assert_eq!(r.oldest(), Some(&T(2)));
    assert_eq!(r.newest(), Some(&T(4)));
    assert_eq!(r.pop_oldest(), Some(T(2)));
    assert_eq!(r.len(), 2);
}

#[test]
fn the_observation_at_the_horizon_is_the_newest_not_after_it_and_older_ones_are_dropped() {
    let mut r: Ring<T, 8> = Ring::new(T(0), 8);
    for t in [10_000, 20_000, 30_000, 40_000] {
        r.push(T(t));
    }
    assert_eq!(r.pop_first_older_than(5_000), None, "nothing at or before");
    assert_eq!(r.len(), 4);
    assert_eq!(r.pop_first_older_than(25_000), Some(T(20_000)));
    assert_eq!(
        r.len(),
        2,
        "10 000 and 20 000 are gone, 30 000 and 40 000 stay"
    );
    assert_eq!(r.oldest(), Some(&T(30_000)));
    // More than 100 ms old is not taken.
    assert_eq!(r.pop_first_older_than(200_000), None);
}

#[test]
fn ten_samples_at_one_kilohertz_make_one_period_with_the_exact_rotation() {
    let mut d = DownSampler::new(10_000);
    let w = Vec3::new(1.0, -2.0, 0.5);
    let mut entries = 0;
    let mut last = None;
    for k in 1..=200u64 {
        let s = ImuInput {
            t_us: k * 1000,
            dt_s: 1e-3,
            gyro_rps: w,
            accel_mps2: Vec3::new(0.0, 0.0, -GRAVITY_MPS2),
            accel_clip: [false; 3],
        };
        if let Some(e) = d.update(&s) {
            entries += 1;
            last = Some(e);
        }
    }
    // The filtered sample period starts at 5 ms, so the first periods are
    // shorter; after it settles every period is 10 samples.
    assert!((18..=30).contains(&entries), "{entries}");
    let e = last.expect("periods");
    assert!((e.d.dt_s - 0.01).abs() < 1e-6, "{}", e.d.dt_s);
    // A constant rate: the accumulated rotation is the rate times the time.
    let want = w * e.d.dt_s;
    let got = e.d.dtheta_rad;
    assert!((got - want).abs().max_abs() < 1e-5, "{got:?} vs {want:?}");
}

#[test]
fn the_rotating_frame_keeps_the_delta_velocity_of_a_fixed_force() {
    // A body yawing at 2 rad/s under a force fixed in the world: the
    // down-sampled delta velocity, rotated back to the start frame, is the
    // force times the time (sculling handled to first order).
    let mut d = DownSampler::new(10_000);
    let w = Vec3::new(0.0, 0.0, 2.0);
    let f_world = Vec3::new(3.0, 0.0, 0.0);
    let mut q = Quat::IDENTITY;
    let mut out = None;
    let mut q_start = q;
    let dq = Quat::from_rotvec(w * 1e-3);
    for k in 1..=40u64 {
        // The force at the middle of the sample.
        let q_mid = q.compose(Quat::from_rotvec(w * 0.5e-3));
        let q_next = q.compose(dq).normalize();
        let s = ImuInput {
            t_us: k * 1000,
            dt_s: 1e-3,
            gyro_rps: w,
            accel_mps2: q_mid.rotate_inv(f_world),
            accel_clip: [false; 3],
        };
        if let Some(e) = d.update(&s) {
            out = Some((e, q_start));
            q_start = q_next;
        }
        q = q_next;
    }
    let (e, q0) = out.expect("a period");
    // The entry's frame is the period's end frame: rotate to the world.
    let q_end = q0.compose(Quat::from_rotvec(e.d.dtheta_rad));
    let dv_world = q_end.rotate(e.d.dvel_mps);
    let want = f_world * e.d.dt_s;
    assert!(
        (dv_world - want).abs().max_abs() < 2e-3 * want.x,
        "{dv_world:?} vs {want:?}"
    );
}

#[test]
fn one_clip_flag_names_the_axis_at_full_scale() {
    let a = Vec3::new(3.0, -1.0, -156.9);
    assert_eq!(clipped_axes(a, true), [false, false, true]);
    assert_eq!(clipped_axes(a, false), [false; 3]);
    let both = Vec3::new(156.9, 2.0, -156.9);
    assert_eq!(clipped_axes(both, true), [true, false, true]);
}

// ---- start ----

fn tilt_alignment_and_initial_variances<const N: usize>() {
    let cfg = Config::EKF2;
    let mut r: Rig<N> = Rig::new(cfg);
    let q_true = Quat::from_euler(0.2, -0.1, 0.0);
    let f = q_true.rotate_inv(Vec3::new(0.0, 0.0, -GRAVITY_MPS2));
    // Not before the horizon is full.
    for _ in 0..150 {
        r.step(Vec3::ZERO, f, [false; 3], None);
    }
    assert!(
        !r.f.delayed.status.initialised,
        "N={N}: aligned before the horizon"
    );
    // Check right after the alignment (one prediction run).
    for _ in 0..200 {
        r.step(Vec3::ZERO, f, [false; 3], None);
        if r.f.delayed.status.initialised {
            break;
        }
    }
    let d = &r.f.delayed;
    assert!(d.status.initialised, "N={N}");
    let down = Vec3::new(0.0, 0.0, 1.0);
    let e = (d.d.x.q.rotate_inv(down) - q_true.rotate_inv(down))
        .abs()
        .max_abs();
    assert!(e < 1e-4, "N={N}: gravity direction error {e}");
    // EKF2's initial variances (decayed by at most the few periods run).
    let p = &d.d.p;
    let near = |a: f32, b: f32| (a - b).abs() <= 0.02 * b;
    for k in 0..3 {
        assert!(
            near(p[GYRO_BIAS + k][GYRO_BIAS + k], 0.1 * 0.1),
            "N={N} gyro bias {k}"
        );
        assert!(
            near(p[ACCEL_BIAS + k][ACCEL_BIAS + k], 0.2 * 0.2),
            "N={N} accel bias {k}"
        );
    }
    assert!(
        p[0][0] > 0.0099 && p[0][0] < 0.0101,
        "N={N} tilt {}",
        p[0][0]
    );
    assert!(
        p[1][1] > 0.0099 && p[1][1] < 0.0101,
        "N={N} tilt {}",
        p[1][1]
    );
    assert!(
        p[2][2] < 1e-6,
        "N={N}: yaw starts without uncertainty, {}",
        p[2][2]
    );
    // Velocity from the GNSS noise, height from the barometer noise.
    assert!(p[VEL][VEL] > 0.09 && p[VEL][VEL] < 0.1, "N={N}");
    assert!(
        p[POS + 2][POS + 2] > 12.25 && p[POS + 2][POS + 2] < 12.4,
        "N={N}"
    );
    // The output is aligned to the delayed solution with the correction,
    // written after the period's last unit (within one period of steps).
    for _ in 0..10 {
        r.step(Vec3::ZERO, f, [false; 3], None);
    }
    let o = r.f.output();
    let e = (o.q.rotate_inv(down) - q_true.rotate_inv(down))
        .abs()
        .max_abs();
    assert!(e < 1e-3, "N={N}: output gravity direction error {e}");
}

#[test]
fn ekf2_tilt_alignment_and_initial_variances_in_every_set() {
    tilt_alignment_and_initial_variances::<24>();
    tilt_alignment_and_initial_variances::<22>();
    tilt_alignment_and_initial_variances::<18>();
    tilt_alignment_and_initial_variances::<16>();
}

#[test]
fn no_alignment_while_turning_or_without_gravity() {
    let mut r: Rig<24> = Rig::new(Config::EKF2);
    let g = Vec3::new(0.0, 0.0, -GRAVITY_MPS2);
    for _ in 0..1000 {
        r.step(Vec3::new(0.0, 0.0, 0.3), g, [false; 3], None); // 17 deg/s
    }
    assert!(!r.f.delayed.status.initialised, "turning at 17 deg/s");
    let mut r: Rig<24> = Rig::new(Config::EKF2);
    for _ in 0..1000 {
        r.step(Vec3::ZERO, g * 0.7, [false; 3], None);
    }
    assert!(!r.f.delayed.status.initialised, "0.7 g");
}

// ---- output predictor ----

#[test]
fn the_output_follows_a_delayed_position_step_with_tau_pos() {
    // The predictor alone: at rest, corrections every 10 ms, the delayed
    // position steps by 1 m. The output error decays with the time
    // constant TAU_POS (0.25 s): to about 1/e after 0.25 s.
    let mut o = OutputPredictor::EMPTY;
    let g = Vec3::new(0.0, 0.0, -GRAVITY_MPS2);
    let mut x = DelayedState::ZERO;
    let (mut e0, mut e1, mut e4) = (0.0, 0.0, 0.0);
    let mut aligned = false;
    for k in 1..=3000u64 {
        let t = k * 1000;
        o.update(&ImuInput {
            t_us: t,
            dt_s: 1e-3,
            gyro_rps: Vec3::ZERO,
            accel_mps2: g,
            accel_clip: [false; 3],
        });
        if k % 10 == 0 {
            o.push_period();
            // The horizon 20 periods back.
            if k >= 200 {
                x.t_us = t - 190_000;
                if !aligned {
                    o.align(&x);
                    aligned = true;
                }
                if k == 1000 {
                    x.pos_ned_m = Vec3::new(0.0, 0.0, 1.0);
                }
                o.correct(&x, 0.25, 0.25);
            }
        }
        let e = 1.0 - o.current.pos_ned_m.z;
        match k {
            1000 => e0 = e,
            1250 => e1 = e,
            2000 => e4 = e,
            _ => {}
        }
    }
    assert!(e0 > 0.9, "the step is not in the output at once: {e0}");
    assert!((0.25..0.5).contains(&e1), "about 1/e after TAU_POS: {e1}");
    assert!(e4.abs() < 0.1, "settled after four time constants: {e4}");
}

#[test]
fn a_delayed_barometer_step_reaches_the_output_after_the_horizon() {
    let mut r: Rig<24> = Rig::new(Config::EKF2);
    r.rest(10.0, Some(100.0));
    let st = r.f.status();
    assert!(st.delayed.baro_hgt, "barometer fusing");
    let z0 = r.f.output().pos_ned_m.z;
    assert!(z0.abs() < 0.2, "{z0}");
    // The barometer reads 1 m higher (up is negative down).
    let mut first_move_ms = None;
    for k in 0..secs(20.0) {
        r.rest(0.001, Some(101.0));
        let z = r.f.output().pos_ned_m.z;
        if first_move_ms.is_none() && z < z0 - 0.01 {
            first_move_ms = Some(k);
        }
    }
    let first = first_move_ms.expect("the output moves");
    // Not before the horizon (200 ms) plus the barometer's half period.
    assert!(first >= 200, "moved after {first} ms");
    let z = r.f.output().pos_ned_m.z;
    assert!(
        (z - (z0 - 1.0)).abs() < 0.15,
        "settled to the new height: {z}"
    );
}

// ---- schedule ----

#[test]
fn time_slip_counts_periods_whose_units_overflow() {
    // Every step: no slip.
    let mut r: Rig<24> = Rig::new(Config::EKF2);
    r.rest(3.0, Some(0.0));
    let s = r.f.status().delayed;
    assert_eq!(s.time_slip_us, 0);
    assert_eq!(s.slipped_periods, 0);
    // A unit every 6 steps: 2 units need 12 steps, a period has 10.
    let mut r: Rig<24> = Rig::new(Config::EKF2);
    r.unit_every = 6;
    r.rest(1.5, Some(0.0));
    let s = r.f.status().delayed;
    assert!(s.slipped_periods > 0, "{s:?}");
    assert!(s.time_slip_us >= 10_000, "{s:?}");
    // Units that keep up again: the slip drains back to zero.
    r.unit_every = 1;
    r.rest(1.0, Some(0.0));
    assert_eq!(r.f.status().delayed.time_slip_us, 0);
}

#[test]
fn units_run_in_ekf2_order_one_per_call() {
    let mut r: Rig<24> = Rig::new(Config::EKF2);
    r.unit_every = u64::MAX;
    r.rest(0.25, None);
    let f = &mut r.f;
    let seq0 = f.correction.seq;
    assert_eq!(f.run_delayed_unit(), Unit::Predict);
    assert_eq!(f.run_delayed_unit(), Unit::Control);
    assert_eq!(f.correction.seq, seq0, "no correction before the last unit");
    assert_eq!(f.run_delayed_unit(), Unit::Height);
    // Fake position (EKF2 aligns the tilt with it) may queue scalars.
    while f.correction.seq == seq0 {
        assert_eq!(f.run_delayed_unit(), Unit::Fuse);
    }
    let seq = f.correction.seq;
    assert!(seq > 0, "the correction is written after the last unit");
}

// ---- faults ----

fn negative_variance_is_caught_and_rows_reset<const N: usize>() {
    let cfg = Config::EKF2;
    let mut f: Ekf<N> = Ekf::new(cfg);
    let d = &mut f.delayed;
    d.d.p = super::init::initial_covariance::<N>(&cfg);
    // An inconsistent covariance: height and down velocity correlated
    // beyond their variances.
    let (z, vz) = (POS + 2, VEL + 2);
    d.d.p[z][z] = 1.0;
    d.d.p[vz][vz] = 1e-6;
    d.d.p[z][vz] = 0.5;
    d.d.p[vz][z] = 0.5;
    let x0 = d.d.x;
    let h = SparseRow::new(&[(z, 1.0)]);
    let r = d.fuse_checked(&cfg, &h, 0.1, 0.01, f32::INFINITY);
    assert!(matches!(r, Fusion::Fault(_)), "N={N}: {r:?}");
    assert_eq!(d.d.x, x0, "N={N}: the state is not touched");
    assert_eq!(d.health.faults.negative_variance, 1);
    assert_eq!(d.health.faults.last_state, Some(5));
    // The velocity rows are reset to their initial variances, uncorrelated.
    for i in VEL..VEL + 3 {
        for k in 0..N {
            if k != i {
                assert!(d.d.p[i][k] == 0.0 && d.d.p[k][i] == 0.0, "N={N} [{i}][{k}]");
            }
        }
    }
    assert!((d.d.p[vz][vz] - 1.5 * 1.5 * 0.09).abs() < 1e-6, "N={N}");
    assert!((d.d.p[VEL][VEL] - 0.09).abs() < 1e-6, "N={N}");
    // The next fusion is applied.
    let r = d.fuse_checked(&cfg, &h, 0.1, 0.01, f32::INFINITY);
    assert!(matches!(r, Fusion::Applied { .. }), "N={N}: {r:?}");
}

#[test]
fn a_negative_variance_is_caught_and_the_rows_reset_in_every_set() {
    negative_variance_is_caught_and_rows_reset::<24>();
    negative_variance_is_caught_and_rows_reset::<22>();
    negative_variance_is_caught_and_rows_reset::<18>();
    negative_variance_is_caught_and_rows_reset::<16>();
}

#[test]
fn bias_states_are_held_within_their_limits() {
    let cfg = Config::EKF2;
    let mut f: Ekf<24> = Ekf::new(cfg);
    let d = &mut f.delayed;
    d.d.p = super::init::initial_covariance::<24>(&cfg);
    d.d.x.set_v3(GYRO_BIAS, Vec3::new(0.3, -0.5, 0.1));
    d.d.x.set_v3(ACCEL_BIAS, Vec3::new(-1.0, 0.2, 0.9));
    let h = SparseRow::new(&[(POS + 2, 1.0)]);
    let r = d.fuse_checked(&cfg, &h, 0.1, 1.0, f32::INFINITY);
    assert!(matches!(r, Fusion::Applied { .. }));
    let bg = d.d.x.gyro_bias_rps();
    let ba = d.d.x.accel_bias_mps2();
    assert_eq!(bg.x, 0.15, "GYR_B_LIM");
    assert_eq!(bg.y, -0.15);
    assert!((bg.z - 0.1).abs() < 1e-6, "inside the limit: unchanged");
    assert_eq!(ba.x, -0.4, "ABL_LIM");
    assert!((ba.y - 0.2).abs() < 1e-3);
    assert_eq!(ba.z, 0.4);
}

#[test]
fn a_variance_above_its_ceiling_is_reduced_by_a_zero_innovation() {
    let cfg = Config::EKF2;
    let mut f: Ekf<16> = Ekf::new(cfg);
    let d = &mut f.delayed;
    d.d.p = super::init::initial_covariance::<16>(&cfg);
    d.d.p[VEL][VEL] = 2e6;
    d.d.p[VEL][POS] = 1e3;
    d.d.p[POS][VEL] = 1e3;
    d.constrain_variances(&cfg);
    let v = d.d.p[VEL][VEL];
    assert!(v < 2e6 && v > 1.7e6, "about 10 % less: {v}");
    assert_eq!(d.d.p[VEL][POS], d.d.p[POS][VEL], "symmetric");
    // A variance below its floor is raised to it.
    d.d.p[POS][POS] = 0.0;
    d.constrain_variances(&cfg);
    assert_eq!(d.d.p[POS][POS], 1e-6);
}

// ---- barometer ----

#[test]
fn the_ground_effect_dead_zone_is_ekf2s() {
    assert_eq!(
        ground_effect_dead_zone(1.0, 4.0),
        1.0,
        "positive: untouched"
    );
    assert_eq!(ground_effect_dead_zone(-1.0, 4.0), 0.0, "inside: zero");
    assert_eq!(ground_effect_dead_zone(-4.0, 4.0), 0.0, "the edge");
    assert_eq!(ground_effect_dead_zone(-6.0, 4.0), -2.0, "below: shifted");
    assert_eq!(ground_effect_dead_zone(-1.0, 0.0), -1.0, "off with no zone");
    assert!(pressure_height_m(isa_pa(250.0)).is_some_and(|h| (h - 250.0).abs() < 0.05));
    assert_eq!(pressure_height_m(-1.0), None);
}

#[test]
fn in_ground_effect_a_barometer_reading_low_does_not_move_the_height() {
    // Converge at rest, then report airborne and in ground effect, and let
    // the barometer read 2 m low (rotor wash raises the static pressure):
    // the negative innovation falls in the 4 m dead zone and the height
    // stays.
    let run = |gnd_effect: bool| {
        let mut r: Rig<24> = Rig::new(Config::EKF2);
        r.rest(10.0, Some(0.0));
        let z0 = r.f.output().pos_ned_m.z;
        for k in 0..secs(3.0) {
            if k % 20 == 0 {
                r.f.push_flags(r.t_us, true, gnd_effect);
            }
            r.rest(0.001, Some(-2.0));
        }
        (r.f.output().pos_ned_m.z - z0, r.f.status().delayed)
    };
    let (dz_in, s_in) = run(true);
    let (dz_out, _) = run(false);
    assert!(s_in.gnd_effect, "{s_in:?}");
    assert!(dz_in.abs() < 0.05, "in ground effect: {dz_in}");
    assert!(
        dz_out > 1.0,
        "out of ground effect the height follows: {dz_out}"
    );
}

#[test]
fn the_ground_effect_flag_clears_on_the_ground_and_after_ten_seconds() {
    let mut r: Rig<24> = Rig::new(Config::EKF2);
    r.rest(2.0, Some(0.0));
    r.f.push_flags(r.t_us, true, true);
    r.rest(1.0, Some(0.0));
    assert!(r.f.status().delayed.gnd_effect);
    // Airborne, never set again: off after 10 s.
    for k in 0..secs(11.0) {
        if k % 20 == 0 {
            r.f.push_flags(r.t_us, true, false);
        }
        r.rest(0.001, Some(0.0));
    }
    assert!(!r.f.status().delayed.gnd_effect);
    // Set again, then on the ground: off at once.
    r.f.push_flags(r.t_us, true, true);
    r.rest(0.5, Some(0.0));
    assert!(r.f.status().delayed.gnd_effect);
    r.f.push_flags(r.t_us, false, false);
    r.rest(0.5, Some(0.0));
    assert!(!r.f.status().delayed.gnd_effect);
}

#[test]
fn barometer_fusion_stops_without_samples_and_restarts_with_a_reset() {
    // The barometer as the configured height reference (EKF2's default is
    // GNSS since E3b; `tests_e3b.rs` covers the barometer as its fallback).
    let mut cfg = Config::EKF2;
    cfg.hgt_ref = super::filter::HeightRef::Baro;
    let mut r: Rig<24> = Rig::new(cfg);
    r.rest(5.0, Some(50.0));
    assert!(r.f.status().delayed.baro_hgt);
    r.rest(1.0, None);
    assert!(
        !r.f.status().delayed.baro_hgt,
        "no sample for 0.4 s stops it"
    );
    let n0 = r.f.status().resets.pos_d_count;
    r.rest(2.0, Some(50.0));
    let s = r.f.status();
    assert!(s.delayed.baro_hgt, "restarts");
    assert_eq!(s.resets.pos_d_count, n0 + 1, "with a height reset");
}

// ---- accelerometer ----

#[test]
fn a_clipped_axis_inhibits_its_bias_and_gets_the_bad_accelerometer_noise() {
    let mut r: Rig<24> = Rig::new(Config::EKF2);
    r.rest(3.0, Some(0.0));
    let still = Vec3::new(0.0, 0.0, -GRAVITY_MPS2);
    // One period with z clipped: z inhibited, x and y learn.
    let mut seen = false;
    for _ in 0..12 {
        r.step(Vec3::ZERO, still, [false, false, true], Some(0.0));
        let h = &r.f.delayed.health;
        if h.accel_bias_inhibit[2] {
            seen = true;
            assert!(
                !h.accel_bias_inhibit[0] && !h.accel_bias_inhibit[1],
                "{h:?}"
            );
            assert_eq!(r.f.delayed.noise.acc_mps2.z, 4.9);
            assert_eq!(r.f.delayed.noise.acc_mps2.x, 0.35);
        }
    }
    // The queue delays the period by the horizon: run until it is taken.
    for _ in 0..250 {
        r.step(Vec3::ZERO, still, [false; 3], Some(0.0));
        if r.f.delayed.health.accel_bias_inhibit[2] {
            seen = true;
            assert!(!r.f.delayed.health.accel_bias_inhibit[0]);
            assert_eq!(r.f.delayed.noise.acc_mps2.z, 4.9);
        }
    }
    assert!(seen, "the clipped period inhibited the z bias");
    assert!(
        !r.f.status().delayed.bad_acc_clipping,
        "one period is not bad"
    );
}

#[test]
fn sustained_clipping_on_one_axis_is_the_bad_accelerometer_state() {
    let mut r: Rig<24> = Rig::new(Config::EKF2);
    r.rest(3.0, Some(0.0));
    let still = Vec3::new(0.0, 0.0, -GRAVITY_MPS2);
    let (mut set, mut clear_after_set) = (0u32, 0u32);
    for k in 0..secs(1.5) {
        r.step(Vec3::ZERO, still, [false, false, true], Some(0.0));
        if k >= secs(1.3) {
            if r.f.delayed.health.bad_acc_clipping {
                set += 1;
            } else if set > 0 {
                clear_after_set += 1;
            }
        }
    }
    // EKF2's counter: it rises while clipped and below its limit, else
    // falls, so a constantly clipped axis alternates between the limit
    // and one below it: critical every other period.
    let h = r.f.delayed.health;
    assert!(set > 0, "a second of clipping on z is critical: {h:?}");
    assert!(
        clear_after_set > 0,
        "and alternates, as EKF2's counter does"
    );
    assert!(h.clip_counter[2] >= 99, "{h:?}");
    assert!(h.accel_bias_inhibit[2]);
    // It clears as the counter falls.
    r.rest(2.5, Some(0.0));
    assert!(!r.f.status().delayed.bad_acc_clipping);
}

#[test]
fn a_fast_manoeuvre_inhibits_every_accelerometer_axis() {
    let mut r: Rig<24> = Rig::new(Config::EKF2);
    r.rest(3.0, Some(0.0));
    // 4 rad/s about z, above ABL_GYRLIM (3 rad/s).
    for _ in 0..400 {
        r.step(
            Vec3::new(0.0, 0.0, 4.0),
            Vec3::new(0.0, 0.0, -GRAVITY_MPS2),
            [false; 3],
            Some(0.0),
        );
    }
    assert_eq!(r.f.delayed.health.accel_bias_inhibit, [true; 3]);
}

// ---- holds ----

#[test]
fn at_rest_with_the_barometer_the_height_holds_and_nothing_faults() {
    let mut r: Rig<24> = Rig::new(Config::EKF2);
    r.rest(60.0, Some(30.0));
    let s = r.f.status();
    let o = r.f.output();
    assert!(o.pos_ned_m.z.abs() < 0.1, "{o:?}");
    assert!(o.vel_ned_mps.z.abs() < 0.05, "{o:?}");
    assert_eq!(s.delayed.faults.negative_variance, 0);
    assert_eq!(s.delayed.faults.innovation_variance, 0);
    assert_eq!(s.imu_dropped, 0);
    assert!(s.delayed.pos_d_var_m2 < 12.25, "{s:?}");
}
