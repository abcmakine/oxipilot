// SPDX-License-Identifier: BSD-3-Clause
//! The Land mode ("land here, now") at the `step()` contract.

extern crate std;

use super::{ap, cmd, events, flying_with_position, imu, rc_gnss_step, rc_step, rc8, run_still, t};
use crate::*;
use core_types::Vec3;

fn land_cmd(source: CommandSource) -> [StampedCommand; 2] {
    [
        cmd(source, Command::Land),
        cmd(source, Command::SetMode(FlightMode::Land)),
    ]
}

#[test]
fn land_is_refused_while_disarmed_as_not_armed() {
    // Before and after the estimate is ready: the reason is the same.
    let mut fresh = ap();
    let mut ready = Autopilot::new(Config::sitl());
    let _ = run_still(&mut ready, 0, 3000, 0.0);
    for (a, k) in [(&mut fresh, 1u64), (&mut ready, 3000)] {
        for source in [CommandSource::GroundStation, CommandSource::Rc] {
            for c in land_cmd(source) {
                let o = a.step(
                    t(k * 1000),
                    &Inputs {
                        commands: &[c],
                        ..Inputs::empty()
                    },
                );
                assert!(
                    events(&o).any(|e| e
                        == Event::CommandRejected {
                            reason: RejectReason::NotArmed
                        }),
                    "{c:?}"
                );
                assert_eq!(a.mode(), FlightMode::Disarmed);
            }
        }
    }
}

#[test]
fn land_from_every_flying_mode_is_accepted() {
    for (mode_us, from) in [(1000, FlightMode::Stabilize), (1500, FlightMode::AltHold)] {
        for c in land_cmd(CommandSource::GroundStation) {
            let mut a = flying_with_position(mode_us);
            assert_eq!(a.mode(), from);
            let o = rc_gnss_step(&mut a, 3003, rc8(1500, 2000, mode_us), &[c]);
            assert!(
                events(&o).any(|e| e
                    == Event::ModeChanged {
                        from,
                        to: FlightMode::Land
                    }),
                "{from:?} {c:?}"
            );
        }
    }
    // From PositionHold, Return and a failsafe hold too.
    for from in [
        FlightMode::PositionHold,
        FlightMode::ReturnToLaunch,
        FlightMode::SafetyOverride,
    ] {
        let mut a = flying_with_position(1000);
        if from == FlightMode::SafetyOverride {
            a.enter_failsafe(t(3_002_500), true, &mut EventQueue::default());
        } else {
            a.handle_command(
                t(3_002_500),
                &cmd(CommandSource::GroundStation, Command::SetMode(from)),
                &mut EventQueue::default(),
            );
        }
        assert_eq!(a.mode(), from);
        let _ = rc_gnss_step(
            &mut a,
            3003,
            rc8(1500, 2000, 1000),
            &[cmd(CommandSource::GroundStation, Command::Land)],
        );
        assert_eq!(a.mode(), FlightMode::Land, "{from:?}");
    }
}

#[test]
fn land_descends_detects_the_touchdown_and_disarms() {
    let mut a = flying_with_position(1500);
    let o = rc_gnss_step(
        &mut a,
        3003,
        rc8(1500, 2000, 1500),
        &[cmd(CommandSource::GroundStation, Command::Land)],
    );
    assert_eq!(a.mode(), FlightMode::Land);
    assert!(o.is_armed());
    // Asking again is "already so".
    let o = rc_gnss_step(
        &mut a,
        3004,
        rc8(1500, 2000, 1500),
        &[cmd(CommandSource::Rc, Command::SetMode(FlightMode::Land))],
    );
    assert!(events(&o).any(|e| e
        == Event::CommandRejected {
            reason: RejectReason::AlreadyInState
        }));
    // The still IMU is a vehicle on the ground: the touchdown suspicion,
    // the thrust ramp, landed, and the disarm 1 s later, as in the
    // failsafe landing. The mode switch at the same position and the RC
    // link do not take it out of Land.
    let mut disarmed_at = None;
    for k in 3005..7000 {
        let o = rc_gnss_step(&mut a, k, rc8(1500, 2000, 1500), &[]);
        if !o.is_armed() {
            disarmed_at = Some(k);
            break;
        }
        assert_eq!(a.mode(), FlightMode::Land, "step {k}");
    }
    let k = disarmed_at.expect("did not disarm");
    // 300 ms confirm + 700 ms ramp + 1 s on the ground.
    assert!((5000..5200).contains(&k), "disarmed at step {k}");
    assert_eq!(a.mode(), FlightMode::Disarmed);
}

#[test]
fn the_pilot_leaves_land_with_the_mode_switch_or_a_command() {
    // A ground station Land; the mode switch's next change takes over.
    let mut a = flying_with_position(1000);
    let _ = rc_gnss_step(
        &mut a,
        3003,
        rc8(1500, 2000, 1000),
        &[cmd(CommandSource::GroundStation, Command::Land)],
    );
    let _ = rc_gnss_step(&mut a, 3004, rc8(1500, 2000, 1000), &[]);
    assert_eq!(a.mode(), FlightMode::Land);
    let _ = rc_gnss_step(&mut a, 3005, rc8(1500, 2000, 1500), &[]);
    assert_eq!(a.mode(), FlightMode::AltHold);
    // A command.
    let mut a = flying_with_position(1000);
    let _ = rc_gnss_step(
        &mut a,
        3003,
        rc8(1500, 2000, 1000),
        &[cmd(CommandSource::GroundStation, Command::Land)],
    );
    let _ = rc_gnss_step(
        &mut a,
        3004,
        rc8(1500, 2000, 1000),
        &[cmd(
            CommandSource::GroundStation,
            Command::SetMode(FlightMode::PositionHold),
        )],
    );
    assert_eq!(a.mode(), FlightMode::PositionHold);
}

#[test]
fn land_is_a_mode_switch_slot() {
    let mut a = Autopilot::new(Config::sitl());
    a.params
        .set(
            &core_types::ParamId::from_name("RC_MODE4"),
            core_types::ParamValue::I32(7),
            false,
        )
        .unwrap();
    assert_eq!(params::mode_from_code(7), Some(FlightMode::Land));
    let _ = run_still(&mut a, 0, 3000, 0.0);
    let _ = rc_gnss_step(&mut a, 3000, rc8(1000, 1000, 1000), &[]);
    let _ = rc_gnss_step(&mut a, 3001, rc8(1000, 2000, 1000), &[]);
    a.landed = false;
    let _ = rc_gnss_step(&mut a, 3002, rc8(1500, 2000, 1500), &[]);
    assert_eq!(a.mode(), FlightMode::Land);
    let _ = rc_gnss_step(&mut a, 3003, rc8(1500, 2000, 1000), &[]);
    assert_eq!(a.mode(), FlightMode::Stabilize);
    // 8 is still no mode.
    assert!(
        a.params
            .set(
                &core_types::ParamId::from_name("RC_MODE4"),
                core_types::ParamValue::I32(8),
                false,
            )
            .is_err()
    );
}

#[test]
fn a_fence_forced_landing_cannot_be_left_not_even_for_land() {
    let mut a = flying_with_position(1000);
    // Outside the fence in the air: the forced SafetyOverride landing.
    a.fence_forced = true;
    a.enter_failsafe(t(3_002_500), false, &mut EventQueue::default());
    assert_eq!(a.mode(), FlightMode::SafetyOverride);
    for c in [
        cmd(CommandSource::GroundStation, Command::Land),
        cmd(CommandSource::Rc, Command::SetMode(FlightMode::Land)),
        cmd(
            CommandSource::GroundStation,
            Command::SetMode(FlightMode::Stabilize),
        ),
        // Nor for a Return: the configured action stands (ADR-0035).
        cmd(CommandSource::GroundStation, Command::ReturnToLaunch),
        cmd(
            CommandSource::Rc,
            Command::SetMode(FlightMode::ReturnToLaunch),
        ),
    ] {
        let mut q = EventQueue::default();
        a.handle_command(t(3_003_000), &c, &mut q);
        assert!(
            q.iter().any(|(_, e)| e
                == Event::CommandRejected {
                    reason: RejectReason::ComplianceDenied
                }),
            "{c:?}"
        );
        assert_eq!(a.mode(), FlightMode::SafetyOverride, "{c:?}");
    }
    // The mode switch cannot either.
    let _ = rc_gnss_step(&mut a, 3004, rc8(1500, 2000, 1500), &[]);
    assert_eq!(a.mode(), FlightMode::SafetyOverride);
}

#[test]
fn a_fence_forced_landing_takes_its_point_where_the_vehicle_stops() {
    // ADR-0035, PX4's behaviour: while the vehicle still moves the landing
    // point rides with it; once it is slow, that point is kept.
    let mut a = flying_with_position(1000);
    a.fence_forced = true;
    a.enter_failsafe(t(3_002_500), false, &mut EventQueue::default());
    a.brake_to_stop = true;
    let mut st = core_types::State {
        pos_ned_m: Vec3::new(40.0, 5.0, -8.0),
        vel_ned_mps: Vec3::new(3.0, 0.5, 0.0),
        ..Default::default()
    };
    let _ = a.position_attitude_setpoint(&st, 0.001, false);
    assert_eq!(a.pos_sp_ne, [40.0, 5.0], "the point follows while braking");
    assert!(a.brake_to_stop);
    st.pos_ned_m = Vec3::new(41.0, 5.2, -8.0);
    st.vel_ned_mps = Vec3::new(0.2, 0.1, 0.0);
    let _ = a.position_attitude_setpoint(&st, 0.001, false);
    assert!(!a.brake_to_stop, "slow: braking is over");
    // From here the point holds while the vehicle moves (the wind).
    st.pos_ned_m = Vec3::new(41.5, 5.0, -8.0);
    let _ = a.position_attitude_setpoint(&st, 0.001, false);
    assert_ne!(a.pos_sp_ne, [41.5, 5.0]);
    // A Return or any other landing does not brake this way.
    a.enter_land(t(3_003_000), &mut EventQueue::default());
    assert!(!a.brake_to_stop);
}

#[test]
fn land_without_a_height_estimate_is_refused() {
    // IMU only: attitude, no height (see the failsafe test above).
    let mut a = Autopilot::new(Config::sitl());
    for k in 0..1500 {
        let ts = t(k * 1000);
        let mut s = imu(Vec3::ZERO);
        s.t = ts;
        s.accel_mps2 = Vec3::new(0.0, 0.0, -9.806_65);
        let _ = a.step(
            ts,
            &Inputs {
                imu: &[s],
                ..Inputs::empty()
            },
        );
    }
    let _ = rc_step(&mut a, 1500, rc8(1000, 1000, 1000));
    let _ = rc_step(&mut a, 1501, rc8(1000, 2000, 1000));
    assert_eq!(a.mode(), FlightMode::Stabilize);
    a.landed = false;
    let mut q = EventQueue::default();
    a.handle_command(
        t(1_502_000),
        &cmd(CommandSource::GroundStation, Command::Land),
        &mut q,
    );
    assert!(q.iter().any(|(_, e)| e
        == Event::CommandRejected {
            reason: RejectReason::MissingSensorForMode
        }));
    assert_eq!(a.mode(), FlightMode::Stabilize);
}

/// One still step at `k` ms with the IMU and the range samples `range`.
fn range_step(a: &mut Autopilot, k: u64, range: &[core_types::RangeSample]) -> Outputs {
    let mut s = imu(Vec3::ZERO);
    s.t = t(k * 1000);
    s.accel_mps2 = Vec3::new(0.0, 0.0, -9.806_65);
    a.step(
        t(k * 1000),
        &Inputs {
            imu: &[s],
            range,
            ..Inputs::empty()
        },
    )
}

/// A downward range sample at `k` ms: `distance_m`, quality `quality`,
/// the ray along `direction_body`.
fn ranged(k: u64, distance_m: f32, quality: u8, direction_body: Vec3) -> core_types::RangeSample {
    core_types::RangeSample {
        t: t(k * 1000),
        id: core_types::SensorId(0),
        distance_m,
        quality,
        direction_body,
    }
}

#[test]
fn with_a_valid_range_the_landing_crawls_below_the_band() {
    let mut a = flying_with_position(1500);
    let _ = rc_gnss_step(
        &mut a,
        3003,
        rc8(1500, 2000, 1500),
        &[cmd(CommandSource::GroundStation, Command::Land)],
    );
    assert_eq!(a.mode(), FlightMode::Land);
    let down = Vec3::new(0.0, 0.0, 1.0);
    // 0.6 m to the ground, under LAND_CRAWL_ALT (1 m): LAND_CRAWL_VEL.
    let _ = range_step(&mut a, 3004, &[ranged(3004, 0.6, 200, down)]);
    let st = a.estimator.state(t(3_004_000));
    assert!((a.land_descent_mps(&st) - 0.3).abs() < 1e-6);
    // Above the band: the landing rate (FS_DESCENT_VEL 0.7 near home).
    let _ = range_step(&mut a, 3005, &[ranged(3005, 1.5, 200, down)]);
    assert!((a.land_descent_mps(&st) - 0.7).abs() < 1e-6);
    // An invalid sample (quality 0) or one looking sideways is no height:
    // the last valid one (1.5 m) stands while fresh.
    let _ = range_step(
        &mut a,
        3006,
        &[
            ranged(3006, 0.6, 0, down),
            ranged(3006, 0.6, 200, Vec3::new(1.0, 0.0, 0.0)),
        ],
    );
    assert!((a.land_descent_mps(&st) - 0.7).abs() < 1e-6);
    // A sensor that stops is dropped after 200 ms.
    let _ = range_step(&mut a, 3007, &[ranged(3007, 0.6, 200, down)]);
    assert!((a.land_descent_mps(&st) - 0.3).abs() < 1e-6);
    let _ = range_step(&mut a, 3300, &[]);
    assert!((a.land_descent_mps(&st) - 0.7).abs() < 1e-6);
}

#[test]
fn without_a_range_the_landing_keeps_todays_speed() {
    let mut a = flying_with_position(1500);
    let _ = rc_gnss_step(
        &mut a,
        3003,
        rc8(1500, 2000, 1500),
        &[cmd(CommandSource::GroundStation, Command::Land)],
    );
    let st = a.estimator.state(t(3_003_000));
    // Near home, under LAND_FINAL_ALT: FS_DESCENT_VEL to the ground.
    assert!((a.land_descent_mps(&st) - 0.7).abs() < 1e-6);
}
