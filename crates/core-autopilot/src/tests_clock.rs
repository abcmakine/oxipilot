// SPDX-License-Identifier: BSD-3-Clause
//! The step's clock (`clock.rs`): a step stamped before the last one is
//! not accepted, and a run of them after a forward jump re-anchors the
//! clock so supervision and control resume, at the `step()` contract.

use super::clock::TIME_REANCHOR_STEPS;
use super::*;
use core_types::{ImuSample, ParamId, ParamValue, RcInput, SensorId};

fn t(us: u64) -> Timestamp {
    Timestamp::from_micros(us)
}

fn events(o: &Outputs) -> impl Iterator<Item = Event> + '_ {
    o.events.iter().map(|(_, e)| e)
}

fn ap() -> Autopilot {
    let mut a = Autopilot::new(Config::sitl());
    // The transmitter supervises (`RC_NEED` 1); a position is not needed.
    a.params
        .set(&ParamId::from_name("RC_NEED"), ParamValue::I32(1), false)
        .unwrap();
    a.params
        .set(
            &ParamId::from_name("ARM_POS_REQ"),
            ParamValue::I32(1),
            false,
        )
        .unwrap();
    a
}

/// One still step stamped `step_us`, its samples stamped `sample_us` (the
/// sensors' own time), the transmitter in it when `rc` with its throttle
/// at `throttle_us`.
fn step(
    a: &mut Autopilot,
    step_us: u64,
    sample_us: u64,
    rc: Option<u16>,
    commands: &[StampedCommand],
) -> Outputs {
    let ts = t(sample_us);
    let imu = [ImuSample {
        t: ts,
        id: SensorId(0),
        gyro_rps: Vec3::ZERO,
        accel_mps2: Vec3::new(0.0, 0.0, -9.806_65),
        temp_c: 25.0,
        gyro_clipped: false,
        accel_clipped: false,
    }];
    let mag = [core_types::MagSample {
        t: ts,
        id: SensorId(0),
        field_gauss: Vec3::new(0.26, 0.0, 0.37),
    }];
    let baro = [core_types::BaroSample {
        t: ts,
        id: SensorId(0),
        pressure_pa: 92_000.0,
        temp_c: 25.0,
    }];
    let rc = rc.map(|thr| {
        let mut r = RcInput::default();
        r.channels[..4].copy_from_slice(&[1500, 1500, thr, 1500]);
        r.channel_count = 4;
        r
    });
    a.step(
        t(step_us),
        &Inputs {
            imu: &imu,
            mag: &mag,
            baro: if (sample_us / 1000).is_multiple_of(20) {
                &baro
            } else {
                &[]
            },
            commands,
            gcs_heartbeat: true,
            rc,
            ..Inputs::empty()
        },
    )
}

/// Armed in Stabilize and off the ground at full throttle; the next
/// step's time in ms.
fn flying() -> (Autopilot, u64) {
    let mut a = ap();
    for k in 0..3000 {
        let _ = step(&mut a, k * 1000, k * 1000, Some(1000), &[]);
    }
    let arm = [StampedCommand {
        t: Timestamp::ZERO,
        source: CommandSource::GroundStation,
        command: Command::Arm,
    }];
    let o = step(&mut a, 3_000_000, 3_000_000, Some(1000), &arm);
    assert_eq!(o.mode, FlightMode::Stabilize, "{:?}", o.events);
    for k in 3001..3100 {
        let _ = step(&mut a, k * 1000, k * 1000, Some(2000), &[]);
    }
    assert!(!a.landed, "it took off");
    (a, 3100)
}

#[test]
fn a_forward_jump_of_10_s_recovers_within_the_bound_and_failsafes_run_again() {
    let (mut a, k0) = flying();
    // One step stamped 10 s ahead; the sensors keep their own time.
    let _ = step(&mut a, k0 * 1000 + 10_000_000, k0 * 1000, Some(2000), &[]);
    let n0 = a.step_count();
    // The clock comes back: these steps are before the jump.
    let mut accepted_at = None;
    for k in k0 + 1..k0 + 1 + u64::from(TIME_REANCHOR_STEPS) + 5 {
        let o = step(&mut a, k * 1000, k * 1000, Some(2000), &[]);
        if a.step_count() > n0 && accepted_at.is_none() {
            accepted_at = Some(k - k0);
            assert!(
                events(&o).any(|e| matches!(e, Event::TimeRegression { .. })),
                "the re-anchor is told"
            );
        }
    }
    assert_eq!(
        accepted_at,
        Some(u64::from(TIME_REANCHOR_STEPS)),
        "re-anchored on the bound's step"
    );
    // From there on every step is accepted and quiet.
    let k1 = k0 + 1 + u64::from(TIME_REANCHOR_STEPS) + 5;
    let n1 = a.step_count();
    for k in k1..k1 + 10 {
        let o = step(&mut a, k * 1000, k * 1000, Some(2000), &[]);
        assert!(!events(&o).any(|e| matches!(e, Event::TimeRegression { .. })));
    }
    assert_eq!(a.step_count(), n1 + 10);
    // The transmitter is lost: supervision runs again and sees it within
    // the RC time-out, not 10 s later when the clock catches up.
    let mut lost_after_ms = None;
    for k in k1 + 10..k1 + 3000 {
        let o = step(&mut a, k * 1000, k * 1000, None, &[]);
        if events(&o).any(|e| e == Event::RcLost) {
            lost_after_ms = Some(k - (k1 + 10));
            break;
        }
    }
    let lost_after_ms = lost_after_ms.expect("RC loss is seen");
    assert!(lost_after_ms < 2000, "RC loss after {lost_after_ms} ms");
    assert_ne!(a.mode, FlightMode::Stabilize, "the RC loss failsafe acted");
}

#[test]
fn a_short_regression_keeps_the_old_anchor() {
    let (mut a, k0) = flying();
    let n0 = a.step_count();
    let last = (k0 - 1) * 1000;
    // One step short of the bound, 1 ms back, then the clock is fine again.
    for _ in 1..TIME_REANCHOR_STEPS {
        let o = step(&mut a, last - 1000, last - 1000, Some(2000), &[]);
        assert!(events(&o).any(|e| e == Event::TimeRegression { by_us: 1_000 }));
    }
    assert_eq!(a.step_count(), n0, "no regressed step is accepted");
    let _ = step(&mut a, k0 * 1000, k0 * 1000, Some(2000), &[]);
    assert_eq!(a.step_count(), n0 + 1);
    // The count started again: another short run is still refused whole.
    for _ in 1..TIME_REANCHOR_STEPS {
        let _ = step(&mut a, last, last, Some(2000), &[]);
    }
    assert_eq!(a.step_count(), n0 + 1);
}

#[test]
fn an_imu_that_never_answers_is_reported_a_second_after_the_re_anchor_not_the_jump() {
    // The very first step is stamped 100 s ahead; the clock then starts
    // from zero. With no IMU at all the silence is timed from the first
    // step, which the re-anchor brings back.
    let mut a = Autopilot::new(Config::sitl());
    let _ = a.step(t(100_000_000), &Inputs::empty());
    let mut reported_at = None;
    for k in 0..3000u64 {
        let o = a.step(t(k * 1000), &Inputs::empty());
        if events(&o).any(|e| {
            e == Event::SensorTimeout {
                id: SensorId(0),
                kind: SensorKind::Imu,
            }
        }) {
            reported_at = Some(k);
            break;
        }
    }
    let k = reported_at.expect("the silent IMU is reported");
    let anchor = u64::from(TIME_REANCHOR_STEPS) - 1;
    assert_eq!(k, anchor + 1001, "a second after the re-anchor");
}

#[test]
fn a_compass_calibration_started_in_the_jumped_step_times_out_on_its_own_time() {
    // Disarmed and still: the compass reads one value, so the calibration
    // only ends by its time-out. It is started in the one step stamped
    // 100 s ahead; the time-out comes 120 s after the re-anchor, not
    // 120 s after the jumped stamp.
    let mut a = ap();
    for k in 0..500 {
        let _ = step(&mut a, k * 1000, k * 1000, Some(1000), &[]);
    }
    let start = [StampedCommand {
        t: Timestamp::ZERO,
        source: CommandSource::GroundStation,
        command: Command::CalibrateMag,
    }];
    let o = step(&mut a, 600_000_000, 500_000, Some(1000), &start);
    assert!(!events(&o).any(|e| matches!(e, Event::CommandRejected { .. })));
    let timeout_ms = 120_000u64;
    let mut ended_at = None;
    for k in 501..501 + timeout_ms + 1000 {
        let o = step(&mut a, k * 1000, k * 1000, Some(1000), &[]);
        if let Some(outcome) = events(&o).find_map(|e| match e {
            Event::MagCalibration { outcome, .. } => Some(outcome),
            _ => None,
        }) {
            assert_eq!(outcome, MagCalOutcome::TimedOut);
            ended_at = Some(k);
            break;
        }
    }
    let k = ended_at.expect("the calibration ends");
    let anchor = 500 + u64::from(TIME_REANCHOR_STEPS);
    assert!(
        (anchor + timeout_ms..anchor + timeout_ms + 50).contains(&k),
        "ended at {k} ms"
    );
}

#[test]
fn an_imu_that_goes_quiet_right_after_a_re_anchor_is_seen_at_once() {
    let (mut a, k0) = flying();
    // One step stamped 10 s ahead takes an IMU sample: the estimator's
    // "last seen" is 10 s ahead too.
    let _ = step(&mut a, k0 * 1000 + 10_000_000, k0 * 1000, Some(2000), &[]);
    // The clock comes back and the IMU goes quiet at the same time.
    let mut r = RcInput::default();
    r.channels[..4].copy_from_slice(&[1500, 1500, 2000, 1500]);
    r.channel_count = 4;
    let mut reported_after_ms = None;
    for k in k0 + 1..k0 + 3000 {
        let o = a.step(
            t(k * 1000),
            &Inputs {
                rc: Some(r),
                ..Inputs::empty()
            },
        );
        if events(&o).any(|e| {
            e == Event::SensorTimeout {
                id: SensorId(0),
                kind: SensorKind::Imu,
            }
        }) {
            reported_after_ms = Some(k - k0);
            break;
        }
    }
    let ms = reported_after_ms.expect("the quiet IMU is reported");
    assert!(
        ms < 500,
        "reported {ms} ms after the jump, not when the clock caught up"
    );
}
