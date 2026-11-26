// SPDX-License-Identifier: BSD-3-Clause
//! On-board cost measurement of the estimator's parts, run once at boot
//! before the control loop starts (DWT cycle counter, 168 MHz). Host
//! timings do not carry over to the F405 (no cache model, different FPU
//! and memory), so the numbers that matter are measured here.

use core::sync::atomic::{AtomicU32, Ordering};

use core_estimator::{Estimator, EstimatorConfig};
use core_types::{BaroSample, ImuSample, Inputs, SensorId, Timestamp, Vec3};
use cortex_m::peripheral::DWT;

/// Slots of the EKF2 bench (feature `ekf-bench`): prediction min, mean,
/// worst; fusion min, mean, worst; magnetic lookup mean; the text
/// rotation's turn. Zero without the feature, so `RESULT` and the image
/// are what they were.
#[cfg(feature = "ekf-bench")]
const EKF_SLOTS: usize = 8;
#[cfg(not(feature = "ekf-bench"))]
const EKF_SLOTS: usize = 0;

/// Average / max µs: IMU-only update, IMU + baro update, `state()`; then
/// the [`EKF_SLOTS`].
static RESULT: [AtomicU32; 5 + EKF_SLOTS] = [const { AtomicU32::new(0) }; 5 + EKF_SLOTS];

fn imu(t_us: u64) -> ImuSample {
    ImuSample {
        t: Timestamp::from_micros(t_us),
        id: SensorId(0),
        gyro_rps: Vec3::new(0.001, -0.002, 0.0005),
        accel_mps2: Vec3::new(0.0, 0.0, -9.806_65),
        temp_c: 25.0,
        gyro_clipped: false,
        accel_clipped: false,
    }
}

fn baro(t_us: u64) -> BaroSample {
    BaroSample {
        t: Timestamp::from_micros(t_us),
        id: SensorId(0),
        pressure_pa: 99_400.0,
        temp_c: 20.0,
    }
}

/// Runs `f` `n` times; returns (average, max) in µs.
fn time(n: u32, mut f: impl FnMut()) -> (u32, u32) {
    let (mut sum, mut max) = (0u64, 0u32);
    for _ in 0..n {
        let c0 = DWT::cycle_count();
        f();
        let c = DWT::cycle_count().wrapping_sub(c0);
        sum += u64::from(c);
        max = max.max(c);
    }
    let avg = u32::try_from(sum / u64::from(n.max(1))).unwrap_or(u32::MAX);
    (avg / crate::CYCLES_PER_US, max / crate::CYCLES_PER_US)
}

/// Measures and keeps the result for [`text`]. ~0.5 s.
pub fn run() {
    // SAFETY: enabling the cycle counter; nothing else uses DCB/DWT yet.
    unsafe {
        let mut cp = cortex_m::Peripherals::steal();
        cp.DCB.enable_trace();
        cp.DWT.enable_cycle_counter();
    }
    let mut e = Estimator::new(EstimatorConfig::multirotor_default());
    let mut t_us = 0u64;
    let step = |e: &mut Estimator, with_baro: bool, t_us: &mut u64| {
        *t_us += 1000;
        let s = [imu(*t_us)];
        let b = [baro(*t_us)];
        let inputs = Inputs {
            imu: &s,
            baro: if with_baro { &b } else { &[] },
            ..Inputs::empty()
        };
        let _ = core::hint::black_box(e.update(Timestamp::from_micros(*t_us), &inputs));
    };
    // Initialise and settle (baro reference, pseudo updates running).
    for i in 0..1500 {
        step(&mut e, i % 31 == 0, &mut t_us);
    }
    let (imu_avg, imu_max) = time(400, || step(&mut e, false, &mut t_us));
    let (baro_avg, baro_max) = time(60, || step(&mut e, true, &mut t_us));
    let (st, _) = time(200, || {
        let _ = core::hint::black_box(e.state(Timestamp::from_micros(t_us)));
    });
    for (slot, v) in RESULT
        .iter()
        .zip([imu_avg, imu_max, baro_avg, baro_max, st])
    {
        slot.store(v, Ordering::Relaxed);
    }
    #[cfg(feature = "ekf-bench")]
    for (slot, v) in RESULT.iter().skip(5).zip(ekf::run()) {
        slot.store(v, Ordering::Relaxed);
    }
}

/// `est us imu avg/max baro avg/max state`; with the feature `ekf-bench`
/// every other call gives the EKF2 line instead (see [`ekf::text`]).
pub fn text(t: &mut impl core::fmt::Write) {
    let r = |i: usize| RESULT[i].load(Ordering::Relaxed);
    #[cfg(feature = "ekf-bench")]
    if RESULT[5 + 7].fetch_add(1, Ordering::Relaxed) % 2 == 1 {
        ekf::text(t, |i| r(5 + i));
        return;
    }
    let _ = write!(
        t,
        "est us imu {}/{} baro {}/{} state {}",
        r(0),
        r(1),
        r(2),
        r(3),
        r(4)
    );
}

/// The EKF2 filter's arithmetic (ADR-0041 package E1) for the state set
/// this image is built with (`core-estimator` feature `ekf-22`, `ekf-18`
/// or `ekf-16`; none: 24). Boot only; nothing of it is in the control step.
#[cfg(feature = "ekf-bench")]
mod ekf {
    use core::hint::black_box;
    use core_estimator::ekf::covariance::{ImuDelta, Inhibit, Noise};
    use core_estimator::ekf::fuse::{Fusion, SparseRow};
    use core_estimator::ekf::state::{ATT, POS, VEL};
    use core_estimator::ekf::{Delayed, STATES, all_states, magmodel};
    use core_types::Vec3;
    use cortex_m::peripheral::DWT;

    const RUNS: u32 = 500;

    /// Runs `setup` (untimed) and `f` `RUNS` times; (min, mean, worst)
    /// in cycles.
    fn time3(mut setup: impl FnMut(u32), mut f: impl FnMut(u32)) -> [u32; 3] {
        let (mut sum, mut min, mut max) = (0u64, u32::MAX, 0u32);
        for i in 0..RUNS {
            setup(i);
            let c0 = DWT::cycle_count();
            f(i);
            let c = DWT::cycle_count().wrapping_sub(c0);
            sum += u64::from(c);
            min = min.min(c);
            max = max.max(c);
        }
        let mean = u32::try_from(sum / u64::from(RUNS)).unwrap_or(u32::MAX);
        [min, mean, max]
    }

    /// Cycles to whole µs, rounded.
    fn us(c: u32) -> u32 {
        c.saturating_add(crate::CYCLES_PER_US / 2) / crate::CYCLES_PER_US
    }

    fn imu(i: u32) -> ImuDelta {
        // A slow coning motion with vibration, 10 ms periods.
        let s = |k: u32| (f32::from(u16::try_from((i * k) % 200).unwrap_or(0)) - 100.0) * 1e-4;
        ImuDelta {
            dtheta_rad: Vec3::new(0.02 + s(7), 0.015 - s(3), 0.005),
            dvel_mps: Vec3::new(s(11), s(5), -0.098 + s(13)),
            dt_s: 0.01,
        }
    }

    /// One period's aiding, untimed: position and velocity on three axes.
    fn aid(f: &mut Delayed<STATES>) {
        for k in 0..3 {
            let m = all_states(STATES);
            let _ = f.fuse(&SparseRow::new(&[(POS + k, 1.0)]), 0.01, 0.25, 5.0, m);
            let _ = f.fuse(&SparseRow::new(&[(VEL + k, 1.0)]), 0.01, 0.09, 5.0, m);
        }
    }

    /// [prediction min, mean, worst; fusion min, mean, worst; lookup
    /// mean; 0], µs.
    pub fn run() -> [u32; 8] {
        let mut f = Delayed::<STATES>::zero();
        for i in 0..STATES {
            f.p[i][i] = 0.1;
        }
        let noise = Noise::EKF2;
        for i in 0..200 {
            f.predict(&imu(i), &noise, Inhibit::default());
            aid(&mut f);
        }
        let f = core::cell::RefCell::new(f);
        let pred = time3(
            |_| aid(&mut f.borrow_mut()),
            |i| {
                f.borrow_mut()
                    .predict(black_box(&imu(i)), &noise, Inhibit::default())
            },
        );
        // A 4-entry row: north position with an antenna offset.
        let h = SparseRow::new(&[(POS, 1.0), (ATT, 0.02), (ATT + 1, -0.03), (ATT + 2, 0.05)]);
        let mut applied = 0u32;
        let fuse = time3(
            |i| {
                let mut f = f.borrow_mut();
                f.predict(&imu(i), &noise, Inhibit::default());
                aid(&mut f);
            },
            |i| {
                let innov = 0.01 * (f32::from(u8::try_from(i % 7).unwrap_or(0)) - 3.0);
                let r = f
                    .borrow_mut()
                    .fuse(black_box(&h), innov, 0.25, 1e3, all_states(STATES));
                applied += u32::from(matches!(r, Fusion::Applied { .. }));
            },
        );
        let mag = time3(
            |_| {},
            |i| {
                let lat = i32::try_from(i).unwrap_or(0) * 3_000_000 - 750_000_000;
                let _ = black_box(magmodel::lookup(black_box(lat), 290_000_000));
            },
        );
        // A fusion that was not applied would time the wrong path: say so
        // with a worst of zero.
        let fuse_max = if applied == RUNS { us(fuse[2]) } else { 0 };
        [
            us(pred[0]),
            us(pred[1]),
            us(pred[2]),
            us(fuse[0]),
            us(fuse[1]),
            fuse_max,
            us(mag[1]),
            0,
        ]
    }

    /// `ekf24 us pred min/mean/max fuse min/mean/max mag mean`.
    pub fn text(t: &mut impl core::fmt::Write, r: impl Fn(usize) -> u32) {
        let _ = write!(
            t,
            "ekf{} us pred {}/{}/{} fuse {}/{}/{} mag {}",
            STATES,
            r(0),
            r(1),
            r(2),
            r(3),
            r(4),
            r(5),
            r(6)
        );
    }
}
