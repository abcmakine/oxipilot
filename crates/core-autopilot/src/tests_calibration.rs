// SPDX-License-Identifier: BSD-3-Clause
//! The gyro, accelerometer (six sides) and compass calibrations at the
//! `step()` contract.

extern crate std;

use super::tests::{ap, cmd, events, flying_step, imu, rc_step, rc8, run_still, t};
use super::*;
use core_types::{ParamId, ParamUpdate, ParamValue, SensorId, Vec3};

/// `n` disarmed steps from step `k0` with this gyro reading: whether a
/// calibration ended, and how.
fn gyro_steps(
    a: &mut Autopilot,
    k0: u64,
    n: u64,
    gyro: impl Fn(u64) -> Vec3,
) -> (Option<bool>, Outputs) {
    let mut result = None;
    let mut last = Outputs::default();
    for k in k0..k0 + n {
        let ts = t(k * 1000);
        let mut s = imu(gyro(k));
        s.t = ts;
        s.accel_mps2 = Vec3::new(0.0, 0.0, -9.806_65);
        let o = a.step(
            ts,
            &Inputs {
                imu: &[s],
                ..Inputs::empty()
            },
        );
        for e in events(&o) {
            if let Event::GyroCalibration { ok } = e {
                assert!(result.is_none(), "one result per calibration");
                result = Some(ok);
            }
        }
        last = o;
    }
    (result, last)
}

fn start_gyro_cal(a: &mut Autopilot, k: u64) -> Outputs {
    let ts = t(k * 1000);
    let mut s = imu(Vec3::ZERO);
    s.t = ts;
    s.accel_mps2 = Vec3::new(0.0, 0.0, -9.806_65);
    a.step(
        ts,
        &Inputs {
            imu: &[s],
            commands: &[cmd(CommandSource::GroundStation, Command::CalibrateGyro)],
            ..Inputs::empty()
        },
    )
}

#[test]
fn a_gyro_calibration_on_a_still_vehicle_takes_the_new_bias() {
    let mut a = ap();
    let _ = run_still(&mut a, 0, 500, 0.0);
    // The sensor has drifted since the start-up measured it.
    let drift = Vec3::new(0.02, -0.01, 0.015);
    let _ = start_gyro_cal(&mut a, 500);
    let (result, o) = gyro_steps(&mut a, 501, 2100, |_| drift);
    assert_eq!(result, Some(true));
    let st = o.state;
    assert!(
        (st.gyro_bias_rps - drift).max_abs() < 3e-3,
        "{:?}",
        st.gyro_bias_rps
    );
    assert!(st.gyro_rps.max_abs() < 3e-3, "the rate reads zero again");
}

#[test]
fn a_gyro_calibration_fails_when_the_vehicle_is_moved() {
    let mut a = ap();
    let _ = run_still(&mut a, 0, 500, 0.0);
    let _ = start_gyro_cal(&mut a, 500);
    // Someone turns the frame half way through.
    let (moved, _) = gyro_steps(&mut a, 501, 2100, |k| {
        if (1200..1400).contains(&k) {
            Vec3::new(0.5, 0.0, 0.0)
        } else {
            Vec3::ZERO
        }
    });
    assert_eq!(moved, Some(false));
}

#[test]
fn a_gyro_calibration_is_refused_while_armed() {
    let mut a = Autopilot::new(Config::sitl());
    let _ = run_still(&mut a, 0, 500, 0.0);
    let _ = rc_step(&mut a, 500, rc8(1000, 1000, 1000));
    let _ = rc_step(&mut a, 501, rc8(1000, 2000, 1000));
    assert_eq!(a.mode(), FlightMode::Stabilize);
    let o = flying_step(
        &mut a,
        502,
        &[cmd(CommandSource::GroundStation, Command::CalibrateGyro)],
    );
    assert!(events(&o).any(|e| e
        == Event::CommandRejected {
            reason: RejectReason::NotDisarmed
        }));
}

/// `n` disarmed steps from step `k0` at rest with this raw accelerometer
/// reading; every event.
fn accel_steps(a: &mut Autopilot, k0: u64, n: u64, accel: Vec3) -> (u8, Option<bool>) {
    let (mut sides, mut end) = (0, None);
    for k in k0..k0 + n {
        let ts = t(k * 1000);
        let mut s = imu(Vec3::ZERO);
        s.t = ts;
        s.accel_mps2 = accel;
        let o = a.step(
            ts,
            &Inputs {
                imu: &[s],
                ..Inputs::empty()
            },
        );
        for e in events(&o) {
            match e {
                Event::AccelCalSide { done, .. } => sides = done,
                Event::AccelCalibration { ok } => end = Some(ok),
                _ => {}
            }
        }
    }
    (sides, end)
}

fn start_accel_cal(a: &mut Autopilot, k: u64) -> Outputs {
    let ts = t(k * 1000);
    let mut s = imu(Vec3::ZERO);
    s.t = ts;
    s.accel_mps2 = Vec3::new(0.0, 0.0, -9.806_65);
    a.step(
        ts,
        &Inputs {
            imu: &[s],
            commands: &[cmd(CommandSource::GroundStation, Command::CalibrateAccel)],
            ..Inputs::empty()
        },
    )
}

/// What a sensor with this offset and scale reads for a true specific
/// force (the calibration model is `true = (raw - offset) * scale`).
fn raw_accel(truth: Vec3, offset: Vec3, scale: Vec3) -> Vec3 {
    Vec3::new(
        truth.x / scale.x + offset.x,
        truth.y / scale.y + offset.y,
        truth.z / scale.z + offset.z,
    )
}

#[test]
fn the_six_side_calibration_finds_offset_and_scale() {
    const G: f32 = 9.806_65;
    let mut a = ap();
    let _ = run_still(&mut a, 0, 500, 0.0);
    let offset = Vec3::new(0.25, -0.4, 0.6);
    let scale = Vec3::new(1.02, 0.97, 1.05);
    let _ = start_accel_cal(&mut a, 500);
    // Level, nose up, nose down, left, right, upside down: any order.
    let sides = [
        Vec3::new(0.0, 0.0, -G),
        Vec3::new(G, 0.0, 0.0),
        Vec3::new(-G, 0.0, 0.0),
        Vec3::new(0.0, G, 0.0),
        Vec3::new(0.0, -G, 0.0),
        Vec3::new(0.0, 0.0, G),
    ];
    let mut k = 501;
    let mut end = None;
    for (i, side) in sides.iter().enumerate() {
        let (done, e) = accel_steps(&mut a, k, 1200, raw_accel(*side, offset, scale));
        k += 1200;
        if i < 5 {
            assert_eq!(
                done.count_ones() as usize,
                i + 1,
                "side {i} is measured once"
            );
            assert_eq!(e, None);
        }
        end = e;
    }
    assert_eq!(end, Some(true));
    let got_o = a.params().accel_cal.offset();
    let got_s = a.params().accel_cal.scale();
    assert!((got_o - offset).max_abs() < 1e-3, "{got_o:?}");
    assert!((got_s - scale).max_abs() < 1e-3, "{got_s:?}");
}

#[test]
fn a_side_is_not_measured_while_the_vehicle_is_turned_or_tilted() {
    let mut a = ap();
    let _ = run_still(&mut a, 0, 500, 0.0);
    let _ = start_accel_cal(&mut a, 500);
    // 45 degrees between two sides: no side.
    let (done, end) = accel_steps(&mut a, 501, 1500, Vec3::new(6.9, 0.0, -6.9));
    assert_eq!((done, end), (0, None));
    // Turning: the gyro says so.
    let mut done = 0;
    for k in 2001..3500 {
        let ts = t(k * 1000);
        let mut s = imu(Vec3::new(0.5, 0.0, 0.0));
        s.t = ts;
        s.accel_mps2 = Vec3::new(0.0, 0.0, -9.806_65);
        let o = a.step(
            ts,
            &Inputs {
                imu: &[s],
                ..Inputs::empty()
            },
        );
        for e in events(&o) {
            if let Event::AccelCalSide { done: d, .. } = e {
                done = d;
            }
        }
    }
    assert_eq!(done, 0);
}

#[test]
fn an_accel_calibration_with_no_progress_times_out_and_changes_nothing() {
    let mut a = ap();
    let _ = run_still(&mut a, 0, 500, 0.0);
    let _ = start_accel_cal(&mut a, 500);
    let (done, _) = accel_steps(&mut a, 501, 1200, Vec3::new(0.0, 0.0, -9.9));
    assert_eq!(done, 1, "level is measured");
    let (_, end) = accel_steps(&mut a, 1701, 61_000, Vec3::new(0.0, 0.0, -9.9));
    assert_eq!(end, Some(false));
    assert_eq!(a.params().accel_cal.offset(), Vec3::ZERO);
}

// ------------------------------------------------- compass calibration

/// Earth field (Gauss) in NED, northern mid-latitudes.
const EARTH_G: Vec3 = Vec3::new(0.21, 0.02, 0.43);

/// Runs the compass calibration from step `k0` for at most `n` steps (1
/// kHz, a compass sample every 20th step) while the vehicle is tumbled;
/// `raw` turns the true body field at step `k` into the chip's reading.
/// The IMU stays still (the calibration does not use it). Returns the
/// octants reported and the end.
fn mag_cal_steps(
    a: &mut Autopilot,
    k0: u64,
    n: u64,
    raw: impl Fn(u64, Vec3) -> Vec3,
) -> (u8, Option<(MagCalOutcome, u16)>) {
    use core_math::QuatExt as _;
    let (mut done, mut end) = (0, None);
    for k in k0..k0 + n {
        let ts = t(k * 1000);
        let mut s = imu(Vec3::ZERO);
        s.t = ts;
        #[allow(clippy::cast_precision_loss, reason = "test time")]
        let sec = (k - k0) as f32 * 0.001;
        let q = core_types::Quat::from_euler(sec * 1.3, 1.4 * libm::sinf(sec * 0.37), sec * 0.9);
        let mag = [core_types::MagSample {
            t: ts,
            id: SensorId(0),
            field_gauss: raw(k, q.rotate_inv(EARTH_G)),
        }];
        let commands = [cmd(CommandSource::GroundStation, Command::CalibrateMag)];
        let o = a.step(
            ts,
            &Inputs {
                imu: &[s],
                mag: if (k - k0).is_multiple_of(20) {
                    &mag
                } else {
                    &[]
                },
                commands: if k == k0 { &commands } else { &[] },
                ..Inputs::empty()
            },
        );
        for e in events(&o) {
            match e {
                Event::MagCalProgress { done: d } => done = d,
                Event::MagCalibration { outcome, field_mg } => end = Some((outcome, field_mg)),
                _ => {}
            }
        }
        if end.is_some() {
            break;
        }
    }
    (done, end)
}

#[test]
fn the_compass_calibration_finds_the_hard_iron_and_writes_it() {
    let mut a = ap();
    let _ = run_still(&mut a, 0, 500, 0.0);
    let offset = Vec3::new(0.15, -0.07, 0.22);
    let gain = Vec3::new(1.04, 0.97, 1.0);
    let (done, end) = mag_cal_steps(&mut a, 500, 120_000, |_, b| {
        Vec3::new(b.x * gain.x, b.y * gain.y, b.z * gain.z) + offset
    });
    assert_eq!(
        done, 0xFF,
        "every octant reported, the last with the result"
    );
    let Some((MagCalOutcome::Done, mg)) = end else {
        panic!("{end:?}");
    };
    assert!((400..560).contains(&mg), "{mg} mG");
    let got = a.params().mag_cal.offset();
    assert!((got - offset).max_abs() < 0.01, "{got:?}");
    let sc = a.params().mag_cal.scale();
    // The product of scale and gain is the same on every axis.
    let k = sc.x * gain.x;
    assert!((sc.y * gain.y - k).abs() < 0.01 && (sc.z * gain.z - k).abs() < 0.01);
}

#[test]
fn a_compass_calibration_with_a_moving_magnet_is_refused_and_changes_nothing() {
    let mut a = ap();
    let _ = run_still(&mut a, 0, 500, 0.0);
    let (_, end) = mag_cal_steps(&mut a, 500, 120_000, |k, b| {
        #[allow(clippy::cast_precision_loss, reason = "test time")]
        let s = k as f32 * 0.001;
        b + Vec3::new(0.2 * libm::sinf(s * 0.5), 0.0, 0.15 * libm::cosf(s * 0.3))
    });
    assert_eq!(end, Some((MagCalOutcome::BadFit, 0)));
    assert_eq!(a.params().mag_cal.offset(), Vec3::ZERO);
    assert_eq!(a.params().mag_cal.scale(), Vec3::new(1.0, 1.0, 1.0));
}

#[test]
fn a_compass_calibration_that_is_not_turned_times_out() {
    let mut a = ap();
    let _ = run_still(&mut a, 0, 500, 0.0);
    // Sitting on the desk: one reading, again and again.
    let (done, end) = mag_cal_steps(&mut a, 500, 130_000, |_, _| EARTH_G);
    assert_eq!(end, Some((MagCalOutcome::TimedOut, 0)));
    assert_ne!(done, 0xFF);
}

#[test]
fn a_compass_calibration_is_refused_while_armed_and_twice() {
    let mut a = Autopilot::new(Config::sitl());
    let _ = run_still(&mut a, 0, 500, 0.0);
    let start = [cmd(CommandSource::GroundStation, Command::CalibrateMag)];
    let o = flying_step(&mut a, 500, &start);
    assert!(!events(&o).any(|e| matches!(e, Event::CommandRejected { .. })));
    let o = flying_step(&mut a, 501, &start);
    assert!(events(&o).any(|e| e
        == Event::CommandRejected {
            reason: RejectReason::AlreadyInState
        }));
    // Arming ends it (the step after the arm: sensors come first).
    let _ = rc_step(&mut a, 502, rc8(1000, 1000, 1000));
    let _ = rc_step(&mut a, 503, rc8(1000, 2000, 1000));
    assert!(a.mode().allows_armed());
    let o = flying_step(&mut a, 504, &[]);
    assert!(events(&o).any(|e| e
        == Event::MagCalibration {
            outcome: MagCalOutcome::Cancelled,
            field_mg: 0
        }));
    let o = flying_step(&mut a, 505, &start);
    assert!(events(&o).any(|e| e
        == Event::CommandRejected {
            reason: RejectReason::NotDisarmed
        }));
}

#[test]
fn the_stored_compass_calibration_reaches_the_estimator() {
    // Hard iron of 0.3 G on y turns a level, north-facing vehicle's
    // heading by about 55 degrees; with MAG_OFF_Y set it is north again.
    use core_math::QuatExt as _;
    let heading_after = |off: f32| {
        let mut a = ap();
        let set = ParamUpdate {
            t: Timestamp::ZERO,
            id: ParamId::from_name("MAG_OFF_Y"),
            value: ParamValue::F32(off),
        };
        let mut o = Outputs::default();
        for k in 0..3000u64 {
            let ts = t(k * 1000);
            let mut s = imu(Vec3::ZERO);
            s.t = ts;
            let mag = [core_types::MagSample {
                t: ts,
                id: SensorId(0),
                field_gauss: Vec3::new(0.21, 0.3, 0.43),
            }];
            o = a.step(
                ts,
                &Inputs {
                    imu: &[s],
                    mag: if k.is_multiple_of(20) { &mag } else { &[] },
                    params: if k == 0 {
                        core::slice::from_ref(&set)
                    } else {
                        &[]
                    },
                    ..Inputs::empty()
                },
            );
        }
        o.state.att.to_euler().z
    };
    let raw = heading_after(0.0).abs();
    let fixed = heading_after(0.3).abs();
    assert!(raw > 0.3, "uncalibrated heading {raw}");
    assert!(fixed < 0.05, "calibrated heading {fixed}");
}
