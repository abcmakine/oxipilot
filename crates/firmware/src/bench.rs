// SPDX-License-Identifier: GPL-3.0-or-later
//! On-board cost measurement of the estimator's parts, run once at boot
//! before the control loop starts (DWT cycle counter, 168 MHz). Host
//! timings do not carry over to the F405 (no cache model, different FPU
//! and memory), so the numbers that matter are measured here.

use core::sync::atomic::{AtomicU32, Ordering};

use core_estimator::{Estimator, EstimatorConfig};
use core_types::{BaroSample, ImuSample, Inputs, SensorId, Timestamp, Vec3};
use cortex_m::peripheral::DWT;

/// Average / max µs: IMU-only update, IMU + baro update, `state()`.
static RESULT: [AtomicU32; 5] = [const { AtomicU32::new(0) }; 5];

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
    (avg / 168, max / 168)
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
}

/// `est us imu avg/max baro avg/max state`.
pub fn text(t: &mut impl core::fmt::Write) {
    let r = |i: usize| RESULT[i].load(Ordering::Relaxed);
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
