// SPDX-License-Identifier: BSD-3-Clause
//! Host cost of the EKF2 filter's arithmetic (ADR-0041 package E1), per
//! state set, beside today's filter. Reported, not gated; the board's
//! numbers come from `crates/firmware/src/bench.rs` (feature `ekf-bench`).
//! Run with:
//! `cargo test --release -p sim-runner timing_ekf -- --ignored --nocapture`

use core_estimator::ekf::covariance::{
    ImuDelta, Inhibit, Noise, predict_dense, predict_dense_flops, predict_flops, transition,
};
use core_estimator::ekf::fuse::{Fusion, SparseRow, fuse_flops, fuse_scalar};
use core_estimator::ekf::state::{ATT, POS, VEL};
use core_estimator::ekf::{Delayed, all_states, magmodel, ram_bytes};
use core_estimator::{Estimator, EstimatorConfig};
use core_types::{BaroSample, ImuSample, Inputs, SensorId, Timestamp, Vec3};
use std::hint::black_box;
use std::time::Instant;

const RUNS: usize = 10_000;

/// Mean and worst of `RUNS` timed calls of `f`, ns; `setup` runs before
/// each call, untimed. (The Windows clock ticks in 100 ns, so the mean of
/// many calls is the useful number; the worst includes preemption.)
fn time_with(mut setup: impl FnMut(usize), mut f: impl FnMut(usize)) -> (f64, f64) {
    let mut ns = Vec::with_capacity(RUNS);
    for i in 0..RUNS {
        setup(i);
        let t = Instant::now();
        f(i);
        ns.push(t.elapsed().as_nanos() as f64);
    }
    let mean = ns.iter().sum::<f64>() / RUNS as f64;
    let worst = ns.iter().copied().fold(0.0, f64::max);
    (mean, worst)
}

fn time(f: impl FnMut(usize)) -> (f64, f64) {
    time_with(|_| {}, f)
}

/// A recorded-like input sequence: a slow coning motion with vibration.
fn imu_seq() -> Vec<ImuDelta> {
    (0..RUNS)
        .map(|i| {
            let t = i as f32 * 0.01;
            ImuDelta {
                dtheta_rad: Vec3::new(0.02 * t.sin(), 0.015 * (1.3 * t).cos(), 0.005),
                dvel_mps: Vec3::new(
                    0.01 * (7.0 * t).sin(),
                    0.01 * (5.0 * t).cos(),
                    -0.098 + 0.005 * (11.0 * t).sin(),
                ),
                dt_s: 0.01,
            }
        })
        .collect()
}

/// A 4-entry Jacobian row (GNSS north position with an antenna offset:
/// position plus three attitude columns).
fn row() -> SparseRow {
    SparseRow::new(&[(POS, 1.0), (ATT, 0.02), (ATT + 1, -0.03), (ATT + 2, 0.05)])
}

/// One period's aiding, untimed: GNSS-like position and velocity on the
/// three axes, so the covariance stays bounded as in flight.
fn aid<const N: usize>(f: &mut Delayed<N>) {
    for k in 0..3 {
        let _ = f.fuse(
            &SparseRow::new(&[(POS + k, 1.0)]),
            0.01,
            0.25,
            5.0,
            all_states(N),
        );
        let _ = f.fuse(
            &SparseRow::new(&[(VEL + k, 1.0)]),
            0.01,
            0.09,
            5.0,
            all_states(N),
        );
    }
}

fn report<const N: usize>(imu: &[ImuDelta]) {
    let mut f = Delayed::<N>::zero();
    for i in 0..N {
        f.p[i][i] = 0.1;
    }
    let noise = Noise::EKF2;
    for d in imu.iter().take(1000) {
        f.predict(d, &noise, Inhibit::default());
        aid(&mut f);
    }
    let f = std::cell::RefCell::new(f);
    let (pred_mean, pred_max) = time_with(
        |_| aid(&mut f.borrow_mut()),
        |i| {
            f.borrow_mut()
                .predict(black_box(&imu[i]), &noise, Inhibit::default());
        },
    );
    let t = transition(&f.borrow().x, &imu[0]);
    let p0 = f.borrow().p;
    let pd = std::cell::RefCell::new(p0);
    let (dense_mean, dense_max) = time_with(
        |_| *pd.borrow_mut() = p0,
        |_| {
            predict_dense(
                black_box(&mut *pd.borrow_mut()),
                &t,
                &noise,
                Inhibit::default(),
            )
        },
    );
    let h = row();
    let mask = all_states(N);
    let mut applied = 0usize;
    let (fuse_mean, fuse_max) = time_with(
        |i| {
            let mut f = f.borrow_mut();
            f.predict(&imu[i], &noise, Inhibit::default());
            aid(&mut f);
        },
        |i| {
            let innov = 0.01 * ((i % 7) as f32 - 3.0);
            let mut f = f.borrow_mut();
            let r = black_box(fuse_scalar(black_box(&mut f.p), &h, innov, 0.25, 1e3, mask));
            applied += usize::from(matches!(r, Fusion::Applied { .. }));
        },
    );
    assert_eq!(applied, RUNS, "every timed fusion is applied ({applied})");
    println!(
        "{N:>2} states | predict (state + covariance) {pred_mean:>6.0} ns mean, {pred_max:>7.0} worst, {} flops \
         | dense reference {dense_mean:>6.0} / {dense_max:>7.0}, {} flops \
         | fuse (4 nnz) {fuse_mean:>5.0} / {fuse_max:>7.0}, {} flops | RAM {} B",
        predict_flops(N),
        predict_dense_flops(N),
        fuse_flops(N, 4),
        ram_bytes::<N>(),
    );
}

#[test]
#[ignore = "timing report, not a check"]
fn timing_ekf_per_state_set() {
    let imu = imu_seq();
    println!("EKF2 filter, host, mean/worst of {RUNS} calls:");
    report::<24>(&imu);
    report::<22>(&imu);
    report::<18>(&imu);
    report::<16>(&imu);
    let (mag_med, mag_max) = time(|i| {
        let lat = i32::try_from(i).unwrap_or(0) * 170_000 - 850_000_000;
        let _ = black_box(magmodel::lookup(black_box(lat), 290_000_000));
    });
    println!("magnetic model lookup: {mag_med:.0}/{mag_max:.0} ns");

    // Today's filter in the same build: an IMU-only update and one with a
    // barometer sample (its difference is the barometer fusion).
    let mut e = Estimator::new(EstimatorConfig::multirotor_default());
    let mut t_us = 0u64;
    let step = |e: &mut Estimator, baro: bool, t_us: &mut u64| {
        *t_us += 1000;
        let s = [ImuSample {
            t: Timestamp::from_micros(*t_us),
            id: SensorId(0),
            gyro_rps: Vec3::new(0.001, -0.002, 0.0005),
            accel_mps2: Vec3::new(0.0, 0.0, -9.806_65),
            temp_c: 25.0,
            gyro_clipped: false,
            accel_clipped: false,
        }];
        let b = [BaroSample {
            t: Timestamp::from_micros(*t_us),
            id: SensorId(0),
            pressure_pa: 99_400.0,
            temp_c: 20.0,
        }];
        let inputs = Inputs {
            imu: &s,
            baro: if baro { &b } else { &[] },
            ..Inputs::empty()
        };
        let _ = black_box(e.update(Timestamp::from_micros(*t_us), &inputs));
    };
    for i in 0..3000 {
        step(&mut e, i % 31 == 0, &mut t_us);
    }
    let (imu_med, imu_max) = time(|_| step(&mut e, false, &mut t_us));
    let (baro_med, baro_max) = time(|_| step(&mut e, true, &mut t_us));
    println!(
        "today's filter (15 states): update IMU only {imu_med:.0}/{imu_max:.0} ns, \
         with a barometer sample {baro_med:.0}/{baro_max:.0} ns"
    );
}
