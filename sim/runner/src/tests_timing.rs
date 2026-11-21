// SPDX-License-Identifier: GPL-3.0-or-later
//! Host-side cost breakdown of one control step (relative shares; absolute
//! numbers are the board's job). Run with:
//! `cargo test --release -p sim-runner timing -- --ignored --nocapture`

use super::*;
use core_estimator::{Estimator, EstimatorConfig};
use std::time::Instant;

fn per_call_ns(n: u32, mut f: impl FnMut(u32)) -> f64 {
    let t = Instant::now();
    for i in 0..n {
        f(i);
    }
    t.elapsed().as_nanos() as f64 / f64::from(n)
}

#[test]
#[ignore = "timing report, not a check"]
fn timing_breakdown_of_a_step() {
    // Fly a while so the estimator is initialised and the vehicle armed in
    // the air (the expensive path).
    let mut s = Sim::new(SimConfig {
        duration_s: 0.0,
        ..SimConfig::default()
    });
    s.set_rc(Some([1500, 1500, 1000, 1500]));
    for _ in 0..5000 {
        let _ = s.step();
    }
    s.send_command(Command::Arm);
    s.set_rc(Some([1500, 1500, 1480, 1500]));
    for _ in 0..3000 {
        let _ = s.step();
    }
    let n = 20_000;
    let step = per_call_ns(n, |_| {
        let _ = s.step();
    });
    // Estimator alone on synthetic IMU at rest.
    let mut e = Estimator::new(EstimatorConfig::multirotor_default());
    let mut t_us = 0u64;
    let imu = |t_us: u64| ImuSample {
        t: Timestamp::from_micros(t_us),
        id: SensorId(0),
        gyro_rps: Vec3::new(0.001, -0.002, 0.0005),
        accel_mps2: Vec3::new(0.0, 0.0, -9.806_65),
        temp_c: 25.0,
        gyro_clipped: false,
        accel_clipped: false,
    };
    for _ in 0..3000 {
        t_us += 1000;
        let sample = [imu(t_us)];
        let _ = e.update(Timestamp::from_micros(t_us), &Inputs::with_imu(&sample));
    }
    let est = per_call_ns(n, |_| {
        t_us += 1000;
        let sample = [imu(t_us)];
        let _ = e.update(Timestamp::from_micros(t_us), &Inputs::with_imu(&sample));
    });
    let state = per_call_ns(n, |i| {
        let _ = core::hint::black_box(e.state(Timestamp::from_micros(t_us + u64::from(i))));
    });
    // The pieces of one IMU prediction.
    use core_estimator::nav::{self, Cov, Nav};
    let x = Nav {
        q: core_types::Quat::IDENTITY,
        v: Vec3::new(1.0, 0.5, -0.2),
        p: Vec3::new(10.0, -3.0, -5.0),
        bg: Vec3::ZERO,
        ba: Vec3::ZERO,
    };
    let g = Vec3::new(0.0, 0.0, 9.806_65);
    let mut p = Cov::IDENTITY;
    let phi = nav::transition(&x, g, 0.001);
    let t_phi = per_call_ns(n, |_| {
        let _ = core::hint::black_box(nav::transition(core::hint::black_box(&x), g, 0.001));
    });
    let t_q = per_call_ns(n, |_| {
        let _ = core::hint::black_box(nav::process_noise(&x, 1e-6, 1e-4, 1e-10, 1e-8, 0.001));
    });
    let t_prop = per_call_ns(n, |_| {
        let _ = core::hint::black_box(nav::propagate(
            &x,
            Vec3::new(0.01, 0.0, 0.0),
            Vec3::new(0.0, 0.0, -9.8),
            g,
            0.001,
        ));
    });
    let t_cov = per_call_ns(n, |_| {
        p = core::hint::black_box(phi.mul_mat(&p).mul_transpose(&phi));
        p.symmetrize();
    });
    let blocks = nav::transition_blocks(&x, g, 0.001);
    let t_sparse = per_call_ns(n, |_| {
        p = core::hint::black_box(nav::propagate_cov(&p, &blocks));
        p.symmetrize();
    });
    println!("  block-sparse Phi*P*Phi^T + symmetrize: {t_sparse:.0} ns");
    println!("  nav::transition (Phi):                 {t_phi:.0} ns");
    println!("  nav::process_noise (Q):                {t_q:.0} ns");
    println!("  nav::propagate (state):                {t_prop:.0} ns");
    println!("  Phi*P*Phi^T + symmetrize:              {t_cov:.0} ns");
    println!("full sim step (physics + sensors + core): {step:.0} ns");
    println!("estimator.update (IMU only):              {est:.0} ns");
    println!("estimator.state() (one call):            {state:.0} ns");
}
