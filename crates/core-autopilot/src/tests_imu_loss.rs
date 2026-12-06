// SPDX-License-Identifier: BSD-3-Clause
//! IMU loss (DL262 to DL268) at the `step()` contract.

extern crate std;

use super::tests::{cmd, events, flying_in, imu, rc_step, rc8, run_still, saturate_gyro, t};
use super::*;
use core_types::{RcInput, SensorId, Vec3};

// ------------------------------------------------- IMU loss (DL262 to DL268)

/// A step with RC (throttle up, armed), the magnetometer and the GNSS of
/// [`run_still`], and no IMU sample: only the IMU is silent.
fn silent_step(a: &mut Autopilot, k: u64) -> Outputs {
    sensor_step(a, k, rc8(1600, 2000, 1000), false)
}

/// A step with RC frame `r`, the magnetometer and the GNSS of
/// [`run_still`], and a still IMU sample when `imu`.
fn sensor_step(a: &mut Autopilot, k: u64, r: RcInput, imu_on: bool) -> Outputs {
    let ts = t(k * 1000);
    let mut s = imu(Vec3::ZERO);
    s.t = ts;
    s.accel_mps2 = Vec3::new(0.0, 0.0, -9.806_65);
    let imu_a = [s];
    let mag = [core_types::MagSample {
        t: ts,
        id: SensorId(0),
        field_gauss: Vec3::new(0.26, 0.0, 0.37),
    }];
    let gnss = [core_types::GnssFix {
        t: ts,
        id: SensorId(0),
        fix_type: core_types::GnssFixType::Fix3d,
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
            imu: if imu_on { &imu_a } else { &[] },
            mag: &mag,
            gnss: if k.is_multiple_of(100) { &gnss } else { &[] },
            rc: Some(r),
            ..Inputs::empty()
        },
    )
}

fn imu_timeouts(o: &Outputs) -> usize {
    events(o)
        .filter(|e| {
            *e == Event::SensorTimeout {
                id: SensorId(0),
                kind: SensorKind::Imu,
            }
        })
        .count()
}

fn motor_spread(o: &Outputs) -> f32 {
    let m = o.actuators.active_motors();
    let hi = m.iter().copied().fold(f32::MIN, f32::max);
    let lo = m.iter().copied().fold(f32::MAX, f32::min);
    hi - lo
}

#[test]
fn a_silent_imu_in_the_air_keeps_the_mode_without_torque_then_disarms_at_a_second() {
    for mode in [
        FlightMode::Manual,
        FlightMode::Stabilize,
        FlightMode::AltHold,
        FlightMode::Land,
    ] {
        let mut a = flying_in(mode);
        // The last sample came at 501 ms. Up to 50 ms later nothing shows.
        let mut reported = 0;
        for k in 502..=551 {
            let o = silent_step(&mut a, k);
            reported += imu_timeouts(&o);
            assert_eq!(a.mode(), mode, "{mode:?} at {k} ms");
        }
        assert_eq!(reported, 0);
        assert!(!a.imu_lost());
        // Past it: reported once. The mode flies on (PX4 acts on a stale
        // attitude after 1 s, DL267), with no torque on the last gyro
        // reading, thrust kept, every output a number, no second report.
        let o = silent_step(&mut a, 552);
        assert_eq!(imu_timeouts(&o), 1, "{mode:?}");
        assert!(a.imu_lost());
        for k in 552..=1501 {
            let o = silent_step(&mut a, k);
            assert_eq!(imu_timeouts(&o), 0);
            assert_eq!(a.mode(), mode, "{mode:?} at {k} ms");
            let m = o.actuators.active_motors();
            assert!(m.iter().all(|v| v.is_finite()));
            assert!(motor_spread(&o) < 1e-6, "{mode:?}: torque at {k} ms");
            assert!(m[0] > a.params.allocation.mot_idle + 0.05, "{mode:?}");
            assert_eq!(o.demanded_wrench.torque_nm, Vec3::ZERO);
        }
        // One second after the last sample nothing can fly it: disarmed.
        let o = silent_step(&mut a, 1502);
        assert_eq!(a.mode(), FlightMode::Disarmed, "{mode:?}");
        assert!(o.actuators.active_motors().iter().all(|v| *v == 0.0));
    }
}

#[test]
fn a_silence_ending_just_under_a_second_does_not_disarm() {
    let mut a = flying_in(FlightMode::Stabilize);
    for k in 502..=1500 {
        let _ = silent_step(&mut a, k);
    }
    assert_eq!(a.mode(), FlightMode::Stabilize);
    // Back at 999 ms of silence: the vehicle is armed, the IMU healthy.
    let o = rc_step(&mut a, 1500, rc8(1600, 2000, 1000));
    assert!(a.mode().allows_armed(), "{:?}", a.mode());
    let _ = rc_step(&mut a, 1501, rc8(1600, 2000, 1000));
    assert!(!a.imu_lost());
    for k in 1502..3000 {
        let o2 = rc_step(&mut a, k, rc8(1600, 2000, 1000));
        assert!(a.mode().allows_armed(), "at {k} ms");
        assert_eq!(imu_timeouts(&o2), 0);
    }
    assert_eq!(imu_timeouts(&o), 0);
}

#[test]
fn a_silent_imu_on_the_ground_idles_the_motors_and_disarms() {
    let mut a = Autopilot::new(Config::sitl());
    let _ = run_still(&mut a, 0, 500, 0.0);
    let _ = rc_step(&mut a, 500, rc8(1000, 1000, 1000));
    let _ = rc_step(&mut a, 501, rc8(1000, 2000, 1000));
    assert_eq!(a.mode(), FlightMode::Stabilize);
    assert!(a.landed);
    let low = |a: &mut Autopilot, k: u64| {
        a.step(
            t(k * 1000),
            &Inputs {
                rc: Some(rc8(1000, 2000, 1000)),
                ..Inputs::empty()
            },
        )
    };
    let mut reported = 0;
    for k in 502..1600 {
        let o = low(&mut a, k);
        reported += imu_timeouts(&o);
        let expected = if k <= 1501 {
            FlightMode::Stabilize
        } else {
            FlightMode::Disarmed
        };
        assert_eq!(a.mode(), expected, "at {k} ms");
        let idle = a.params.allocation.mot_idle;
        assert!(
            o.actuators
                .active_motors()
                .iter()
                .all(|v| v.is_finite() && *v <= idle + 1e-3)
        );
    }
    assert_eq!(reported, 1);
    assert_eq!(a.mode(), FlightMode::Disarmed);
}

#[test]
fn an_imu_that_never_answers_is_reported_once_after_a_second() {
    let mut a = Autopilot::new(Config::sitl());
    assert!(a.imu_lost(), "no sample yet is not health");
    let mut reported = 0;
    for k in 0..=3000u64 {
        let o = a.step(t(k * 1000), &Inputs::empty());
        let n = imu_timeouts(&o);
        reported += n;
        if n > 0 {
            assert_eq!(k, 1001, "a second after the first step");
        }
    }
    assert_eq!(reported, 1);
    assert_eq!(
        a.arm_refusal(t(3_000_000)),
        Some(RejectReason::EstimatorNotReady)
    );
}

#[test]
fn disarmed_a_short_pause_is_no_fault_and_arming_is_accepted_at_once() {
    let not_ready = Some(RejectReason::EstimatorNotReady);
    // A pause of the step itself: 60 ms between two steps.
    let mut a = Autopilot::new(Config::sitl());
    let _ = run_still(&mut a, 0, 600, 0.0);
    let (_, o) = run_still(&mut a, 660, 1, 0.0);
    assert_eq!(imu_timeouts(&o), 0);
    assert!(o.state.flags.supports_attitude_control());
    assert_ne!(a.arm_refusal(t(660_000)), not_ready);
    // A pause of the samples: the steps go on, nothing arrives for 60 ms.
    let mut reported = 0;
    for k in 661..721 {
        reported += imu_timeouts(&a.step(t(k * 1000), &Inputs::empty()));
    }
    assert!(a.imu_lost());
    assert_eq!(a.arm_refusal(t(720_000)), not_ready, "silent: not yet");
    assert_eq!(reported, 0, "disarmed, 60 ms is not reported");
    // The first sample back: the arm is accepted on the next step (the
    // gap hid too little, at rest, to cost the attitude).
    let _ = rc_step(&mut a, 721, rc8(1000, 1000, 1000));
    let _ = rc_step(&mut a, 722, rc8(1000, 2000, 1000));
    assert_eq!(a.mode(), FlightMode::Stabilize);
}

#[test]
fn disarmed_a_silence_is_reported_after_a_second_and_arming_waits_for_the_attitude() {
    let mut a = Autopilot::new(Config::sitl());
    let o = a.step(t(0), &Inputs::empty());
    assert_eq!(imu_timeouts(&o), 0, "nothing was lost: it never answered");
    let _ = run_still(&mut a, 1, 600, 0.0);
    assert!(!a.imu_lost());
    let not_ready = Some(RejectReason::EstimatorNotReady);
    assert_ne!(a.arm_refusal(t(601_000)), not_ready);
    // Silence: no arming while it lasts, one report once it passes 1 s.
    let mut reported = 0;
    for k in 601..1800 {
        let o = a.step(t(k * 1000), &Inputs::empty());
        let n = imu_timeouts(&o);
        reported += n;
        if n > 0 {
            assert_eq!(k, 1601, "1 s after the last sample");
        }
        assert_eq!(a.imu_lost(), k > 650, "{k} ms");
        if k > 650 {
            assert_eq!(a.arm_refusal(t(k * 1000)), not_ready);
        }
    }
    assert_eq!(reported, 1);
    // Samples again: the sensor is healthy at once, the attitude is not
    // (what the vehicle turned by in 1.2 s is unknown), and arming waits
    // for it.
    let (_, o) = run_still(&mut a, 1800, 2, 0.0);
    assert!(!a.imu_lost());
    assert!(!o.state.flags.supports_attitude_control());
    assert_eq!(a.arm_refusal(t(1_802_000)), not_ready);
    let mut back = None;
    for k in 1802..20_000 {
        let (_, o) = run_still(&mut a, k, 1, 0.0);
        assert_eq!(imu_timeouts(&o), 0);
        if o.state.flags.supports_attitude_control() {
            back = Some(k);
            break;
        }
    }
    let back = back.expect("the attitude comes back on measurements");
    assert_ne!(a.arm_refusal(t(back * 1000)), not_ready);
    // A second loss is a second report.
    let mut again = 0;
    for k in back + 1..back + 1200 {
        again += imu_timeouts(&a.step(t(k * 1000), &Inputs::empty()));
    }
    assert_eq!(again, 1);
}

#[test]
fn samples_stamped_after_their_step_are_refused_and_said_so_once() {
    let mut a = flying_in(FlightMode::Stabilize);
    let rejected = |o: &Outputs| {
        events(o)
            .filter(|e| {
                *e == Event::SensorRejected {
                    id: SensorId(0),
                    kind: SensorKind::Imu,
                }
            })
            .count()
    };
    // A driver that stamps every sample 2 ms ahead of the step.
    let mut said = 0;
    let mut timeouts = 0;
    for k in 502..1600u64 {
        let ts = t(k * 1000);
        let mut s = imu(Vec3::ZERO);
        s.t = t((k + 2) * 1000);
        s.accel_mps2 = Vec3::new(0.0, 0.0, -9.806_65);
        let o = a.step(
            ts,
            &Inputs {
                imu: &[s],
                rc: Some(rc8(1600, 2000, 1000)),
                ..Inputs::empty()
            },
        );
        said += rejected(&o);
        timeouts += imu_timeouts(&o);
    }
    // Said once, then the silence it makes is reported and acted on as
    // any other: the disarm at 1 s does not come unexplained.
    assert_eq!(said, 1);
    assert_eq!(timeouts, 1);
    assert_eq!(a.mode(), FlightMode::Disarmed);
    assert_eq!(a.estimator.imu_future_stamps(), 1098);
}

/// Armed with a position (3 s of still steps with GNSS), in the air in
/// `mode`, entered by its own command: PositionHold, Return or Mission.
fn flying_with_position_in(mode: FlightMode) -> (Autopilot, u64) {
    let mut a = Autopilot::new(Config::sitl());
    // Room for the mission below (the firmware lends a static, ADR-0057 NP1).
    a.lend_mission_storage(std::boxed::Box::leak(std::boxed::Box::new(
        [core_types::MissionItem::Land; 4],
    )));
    let (_, o) = run_still(&mut a, 0, 3000, 0.0);
    assert!(o.state.flags.supports_position_control());
    let _ = sensor_step(&mut a, 3000, rc8(1000, 1000, 1000), true);
    let _ = sensor_step(&mut a, 3001, rc8(1000, 2000, 1000), true);
    assert_eq!(a.mode(), FlightMode::Stabilize);
    a.landed = false;
    let items = [core_types::MissionItem::Waypoint {
        lat_1e7: 399_334_000 + 900,
        lon_1e7: 328_597_000,
        alt_m: 5.0,
        hold_s: 0.0,
        accept_radius_m: 1.0,
    }];
    let command = match mode {
        FlightMode::ReturnToLaunch => Command::ReturnToLaunch,
        m => Command::SetMode(m),
    };
    let c = [cmd(CommandSource::GroundStation, command)];
    let ts = t(3_002_000);
    let mut s = imu(Vec3::ZERO);
    s.t = ts;
    s.accel_mps2 = Vec3::new(0.0, 0.0, -9.806_65);
    let o = a.step(
        ts,
        &Inputs {
            imu: &[s],
            rc: Some(rc8(1600, 2000, 1000)),
            mission: Some(&items),
            commands: &c,
            ..Inputs::empty()
        },
    );
    assert_eq!(a.mode(), mode, "{:?}", events(&o).next());
    (a, 3002)
}

#[test]
fn a_silent_imu_in_position_hold_return_and_mission_keeps_the_mode_then_disarms() {
    for mode in [
        FlightMode::PositionHold,
        FlightMode::ReturnToLaunch,
        FlightMode::Mission,
    ] {
        let (mut a, last) = flying_with_position_in(mode);
        let mut reported = 0;
        for k in last + 1..=last + 1000 {
            let o = sensor_step(&mut a, k, rc8(1600, 2000, 1000), false);
            reported += imu_timeouts(&o);
            assert_eq!(a.mode(), mode, "{mode:?} at {k} ms");
            assert!(o.actuators.active_motors().iter().all(|v| v.is_finite()));
            if k > last + 50 {
                assert_eq!(o.demanded_wrench.torque_nm, Vec3::ZERO, "{mode:?}");
            }
        }
        assert_eq!(reported, 1, "{mode:?}");
        let _ = sensor_step(&mut a, last + 1001, rc8(1600, 2000, 1000), false);
        assert_eq!(a.mode(), FlightMode::Disarmed, "{mode:?}");
    }
}

#[test]
fn a_silence_just_over_50_ms_in_a_turn_keeps_the_flight() {
    // Stabilize, the vehicle yawing at 1 rad/s; 60 ms without a sample,
    // then the same turn.
    let mut a = flying_in(FlightMode::Stabilize);
    let turning = |a: &mut Autopilot, k: u64| {
        let ts = t(k * 1000);
        let mut s = imu(Vec3::new(0.0, 0.0, 1.0));
        s.t = ts;
        s.accel_mps2 = Vec3::new(0.0, 0.0, -9.806_65);
        a.step(
            ts,
            &Inputs {
                imu: &[s],
                rc: Some(rc8(1600, 2000, 1000)),
                ..Inputs::empty()
            },
        )
    };
    for k in 502..1500 {
        let _ = turning(&mut a, k);
    }
    let mut reported = 0;
    for k in 1500..1560 {
        reported += imu_timeouts(&silent_step(&mut a, k));
    }
    assert_eq!(a.mode(), FlightMode::Stabilize);
    for k in 1560..2500 {
        let o = turning(&mut a, k);
        reported += imu_timeouts(&o);
        assert_eq!(a.mode(), FlightMode::Stabilize, "at {k} ms");
        assert!(o.state.flags.supports_attitude_control(), "at {k} ms");
    }
    assert_eq!(reported, 1);
}

#[test]
fn after_a_disarm_in_the_air_arming_needs_samples_and_the_attitude_back() {
    let mut a = flying_in(FlightMode::Stabilize);
    for k in 502..=1502 {
        let _ = silent_step(&mut a, k);
    }
    assert_eq!(a.mode(), FlightMode::Disarmed);
    let not_ready = Some(RejectReason::EstimatorNotReady);
    // Silent: refused. Samples back: refused while the attitude a second of
    // silence may have turned is not known again; accepted once it is (and
    // once the arm switch is cycled, as after any disarm).
    assert_eq!(a.arm_refusal(t(1_502_000)), not_ready);
    let (_, o) = run_still(&mut a, 1503, 2, 0.0);
    assert!(!a.imu_lost());
    assert!(!o.state.flags.supports_attitude_control());
    assert_eq!(a.arm_refusal(t(1_504_000)), not_ready);
    let mut back = None;
    for k in 1505..20_000 {
        let (_, o) = run_still(&mut a, k, 1, 0.0);
        if o.state.flags.supports_attitude_control() {
            back = Some(k);
            break;
        }
    }
    let back = back.expect("the attitude comes back on measurements");
    let _ = rc_step(&mut a, back + 1, rc8(1000, 1000, 1000));
    let _ = rc_step(&mut a, back + 2, rc8(1000, 2000, 1000));
    assert_eq!(a.mode(), FlightMode::Stabilize);
}

#[test]
fn the_imu_loss_is_reported_even_when_the_step_overflows_its_event_queue() {
    let mut a = flying_in(FlightMode::Stabilize);
    for k in 502..=551 {
        let _ = silent_step(&mut a, k);
    }
    // The step that declares the loss also brings four commands that are
    // refused and eight implausible samples: more events than the queue
    // holds.
    let bad = [imu(Vec3::new(f32::NAN, 0.0, 0.0)); 8];
    let c = [cmd(
        CommandSource::Onboard,
        Command::EmergencyStop { confirm: true },
    ); 4];
    let o = a.step(
        t(552_000),
        &Inputs {
            imu: &bad,
            commands: &c,
            rc: Some(rc8(1600, 2000, 1000)),
            ..Inputs::empty()
        },
    );
    assert!(o.events.dropped() > 0, "the queue did overflow");
    assert_eq!(imu_timeouts(&o), 1);
}

#[test]
fn a_mode_that_needs_the_attitude_is_not_flown_without_it_however_it_was_entered() {
    // The attitude is lost in the failsafe's hold; then the mode is put
    // back by a path that does not ask (here: by hand).
    let mut a = flying_in(FlightMode::Stabilize);
    saturate_gyro(&mut a, 502, 20);
    assert_eq!(a.mode(), FlightMode::SafetyOverride);
    for mode in [
        FlightMode::Stabilize,
        FlightMode::AltHold,
        FlightMode::PositionHold,
        FlightMode::Land,
        FlightMode::ReturnToLaunch,
        FlightMode::Mission,
    ] {
        a.mode = mode;
        let _ = rc_step(&mut a, 522, rc8(1600, 2000, 1000));
        assert!(!a.attitude_ok(t(522_000)));
        assert_eq!(a.mode(), FlightMode::SafetyOverride, "{mode:?}");
    }
}

#[test]
fn samples_back_after_a_long_gap_in_the_air_are_a_failsafe_that_does_not_step_the_outputs() {
    let mut a = flying_in(FlightMode::Stabilize);
    // Half a second without a sample, at rest: more than the gap may hide
    // and keep the attitude valid (about 350 ms, DL267).
    for k in 502..=1001 {
        let _ = silent_step(&mut a, k);
    }
    assert_eq!(a.mode(), FlightMode::Stabilize);
    let _ = rc_step(&mut a, 1002, rc8(1600, 2000, 1000));
    let o = rc_step(&mut a, 1003, rc8(1600, 2000, 1000));
    assert!(!a.imu_lost());
    assert!(!o.state.flags.attitude_valid);
    assert_eq!(a.mode(), FlightMode::SafetyOverride);
    // The failsafe keeps it (no hand-back to Stabilize) and no motor moves
    // by more than the descent's own creep. The rate loop starts from the
    // new reading: no kick from the old one.
    let mut prev = o;
    let mut largest = 0.0f32;
    for k in 1004..3000 {
        let o = rc_step(&mut a, k, rc8(1600, 2000, 1000));
        assert_eq!(a.mode(), FlightMode::SafetyOverride);
        assert_eq!(imu_timeouts(&o), 0);
        let (m, p) = (o.actuators.active_motors(), prev.actuators.active_motors());
        for (x, y) in m.iter().zip(p) {
            assert!(x.is_finite());
            largest = largest.max((x - y).abs());
        }
        prev = o;
    }
    assert!(largest < 0.005, "largest motor step {largest}");
}

#[test]
fn a_moved_mode_switch_takes_the_vehicle_back_from_the_failsafe_once_the_mode_can_fly() {
    let mut a = flying_in(FlightMode::Stabilize);
    let low = rc8(1600, 2000, 1000);
    let mid = rc8(1600, 2000, 1500);
    // Half a second of silence: the sample back finds the attitude
    // invalid, and the failsafe takes the vehicle.
    for k in 502..=1001 {
        let _ = sensor_step(&mut a, k, low, false);
    }
    let _ = sensor_step(&mut a, 1002, low, true);
    assert_eq!(a.mode(), FlightMode::SafetyOverride);
    assert!(!a.attitude_ok(t(1_002_000)));
    // The switch moved while the attitude is not known: AltHold cannot
    // fly, refused by its own check; the failsafe keeps the vehicle.
    let o = sensor_step(&mut a, 1003, mid, true);
    assert!(events(&o).any(|e| e
        == Event::CommandRejected {
            reason: RejectReason::EstimatorNotReady
        }));
    assert_eq!(a.mode(), FlightMode::SafetyOverride);
    // The attitude comes back; a switch that has not moved since does
    // nothing: no return to a mode by itself.
    let mut back = None;
    for k in 1004..20_000 {
        let _ = sensor_step(&mut a, k, mid, true);
        assert_eq!(a.mode(), FlightMode::SafetyOverride, "at {k} ms");
        if a.attitude_ok(t(k * 1000)) {
            back = Some(k);
            break;
        }
    }
    let back = back.expect("the attitude comes back");
    for k in back + 1..back + 500 {
        let _ = sensor_step(&mut a, k, mid, true);
    }
    assert_eq!(a.mode(), FlightMode::SafetyOverride);
    // Moved now: the pilot has the selected mode, by the SetMode path.
    let k = back + 500;
    let o = sensor_step(&mut a, k, low, true);
    assert_eq!(a.mode(), FlightMode::Stabilize);
    assert!(events(&o).any(|e| e
        == Event::ModeChanged {
            from: FlightMode::SafetyOverride,
            to: FlightMode::Stabilize
        }));
}

#[test]
fn a_late_step_that_brings_good_samples_is_flown_on_them_and_reports_the_gap_first() {
    // The step itself pauses 60 ms (no step between 501 and 562 ms), and
    // the one that comes brings a good sample and a roll stick.
    let mut a = flying_in(FlightMode::Manual);
    let mut r = rc8(1600, 2000, 1000);
    r.channels[0] = 1800;
    let o = rc_step(&mut a, 562, r);
    // The gap is reported, as the step's first event ...
    assert_eq!(imu_timeouts(&o), 1);
    assert_eq!(
        events(&o).next(),
        Some(Event::SensorTimeout {
            id: SensorId(0),
            kind: SensorKind::Imu
        })
    );
    // ... and the step is not flown as silent: the IMU is healthy, the
    // mode kept, and the stick gets its torque.
    assert!(!a.imu_lost());
    assert_eq!(a.mode(), FlightMode::Manual);
    assert!(
        o.demanded_wrench.torque_nm.x.abs() > 1e-4,
        "{:?}",
        o.demanded_wrench
    );
}

#[test]
fn the_rate_loop_takes_the_first_sample_back_as_its_start_not_as_a_jump() {
    // Lost while turning at 1 rad/s, back at rest: the derivative must not
    // see 1 rad/s vanish in one step.
    let mut a = flying_in(FlightMode::Manual);
    let turning = |a: &mut Autopilot, k: u64, w: f32| {
        let ts = t(k * 1000);
        let mut s = imu(Vec3::new(w, 0.0, 0.0));
        s.t = ts;
        s.accel_mps2 = Vec3::new(0.0, 0.0, -9.806_65);
        a.step(
            ts,
            &Inputs {
                imu: &[s],
                rc: Some(rc8(1600, 2000, 1000)),
                ..Inputs::empty()
            },
        )
    };
    for k in 502..520 {
        let _ = turning(&mut a, k, 1.0);
    }
    for k in 520..700 {
        let _ = silent_step(&mut a, k);
    }
    assert_eq!(a.mode(), FlightMode::Manual);
    // The step it returns is flown on its sample, from it: no kick.
    let o = turning(&mut a, 700, 0.0);
    assert!(!a.imu_lost());
    let mut largest = o.demanded_wrench.torque_nm.max_abs();
    for k in 701..760 {
        let o = turning(&mut a, k, 0.0);
        largest = largest.max(o.demanded_wrench.torque_nm.max_abs());
    }
    assert!(largest < 1e-3, "torque after the return: {largest}");
}
