// SPDX-License-Identifier: BSD-3-Clause
//! The thrust hop (`Command::ThrustHop`) and the tilt cut-off at the
//! `step()` contract, with `RC_NEED` 0 and no plant (the vehicle stands
//! still). The flight itself is in the SITL scenarios
//! (`scenarios/gcs/thrust_hop*.toml`).

use super::*;
use core_types::{ImuSample, ParamId, ParamValue, SensorId};

const G: f32 = 9.806_65;

fn t(us: u64) -> Timestamp {
    Timestamp::from_micros(us)
}

fn gcs(command: Command) -> StampedCommand {
    StampedCommand {
        t: Timestamp::ZERO,
        source: CommandSource::GroundStation,
        command,
    }
}

pub(super) fn events(o: &Outputs) -> impl Iterator<Item = Event> + '_ {
    o.events.iter().map(|(_, e)| e)
}

fn rejected(o: &Outputs) -> Option<RejectReason> {
    events(o).find_map(|e| match e {
        Event::ArmRejected { reason } | Event::CommandRejected { reason } => Some(reason),
        _ => None,
    })
}

fn hop_end(o: &Outputs) -> Option<HopEnd> {
    events(o).find_map(|e| match e {
        Event::ThrustHopEnded { reason } => Some(reason),
        _ => None,
    })
}

fn ap(config: Config) -> Autopilot {
    let mut a = Autopilot::new(config);
    a.params
        .set(&ParamId::from_name("RC_NEED"), ParamValue::I32(0), false)
        .unwrap();
    a
}

/// One step at `k` ms with the vehicle rolled by `roll` rad and turning at
/// `roll_rate` rad/s about body x, a heartbeat every second, `commands`.
fn step(
    a: &mut Autopilot,
    k: u64,
    roll: f32,
    roll_rate: f32,
    commands: &[StampedCommand],
) -> Outputs {
    let ts = t(k * 1000);
    let imu = [ImuSample {
        t: ts,
        id: SensorId(0),
        gyro_rps: Vec3::new(roll_rate, 0.0, 0.0),
        accel_mps2: Vec3::new(0.0, G * libm::sinf(roll), -G * libm::cosf(roll)),
        temp_c: 25.0,
        gyro_clipped: false,
        accel_clipped: false,
    }];
    let mag = [core_types::MagSample {
        t: ts,
        id: SensorId(0),
        field_gauss: Vec3::new(0.26, 0.0, 0.37),
    }];
    a.step(
        ts,
        &Inputs {
            imu: &imu,
            mag: &mag,
            commands,
            gcs_heartbeat: k.is_multiple_of(1000) || !commands.is_empty(),
            ..Inputs::empty()
        },
    )
}

/// Level, still steps from `k0` for `n` ms; the last output.
pub(super) fn run(a: &mut Autopilot, k0: u64, n: u64) -> Outputs {
    let mut o = Outputs::default();
    for k in k0..k0 + n {
        o = step(a, k, 0.0, 0.0, &[]);
    }
    o
}

fn command(a: &mut Autopilot, k: u64, c: Command) -> Outputs {
    step(a, k, 0.0, 0.0, &[gcs(c)])
}

/// Booted, the estimate ready, armed at 500 ms in Stabilize.
pub(super) fn armed(config: Config) -> Autopilot {
    let mut a = ap(config);
    let _ = run(&mut a, 0, 500);
    let o = command(&mut a, 500, Command::Arm);
    assert_eq!(rejected(&o), None);
    assert_eq!(a.mode(), FlightMode::Stabilize);
    // The tilt tests hold an armed vehicle at idle for 2 s.
    super::tests::idle_disarm_after_5_s(&mut a);
    a
}

const HOP: Command = Command::ThrustHop {
    ceiling: 0.4,
    ramp_s: 1.0,
    hold_s: 1.0,
};

fn motors(o: &Outputs) -> &[f32] {
    o.actuators.active_motors()
}

#[test]
fn a_hop_ramps_holds_ramps_down_and_disarms_by_itself() {
    let mut a = armed(Config::sitl());
    let o = command(&mut a, 501, HOP);
    assert_eq!(rejected(&o), None);
    assert!(events(&o).any(|e| e
        == Event::ThrustHopStarted {
            ceiling: 0.4,
            ramp_s: 1.0,
            hold_s: 1.0
        }));
    // Idle 0.055 to 0.4 in 1 s: 0.2275 half way, every motor (level, still).
    let o = run(&mut a, 502, 499);
    for m in motors(&o) {
        assert!((m - 0.2275).abs() < 0.01, "{:?}", motors(&o));
    }
    let o = run(&mut a, 1001, 1000);
    for m in motors(&o) {
        assert!((m - 0.4).abs() < 0.01, "{:?}", motors(&o));
    }
    // The planned end is said once, when the ramp down starts.
    let mut ends = 0;
    let mut disarmed_at = None;
    for k in 2001..3700 {
        let o = step(&mut a, k, 0.0, 0.0, &[]);
        if let Some(r) = hop_end(&o) {
            assert_eq!(r, HopEnd::Completed);
            ends += 1;
        }
        if disarmed_at.is_none() && a.mode() == FlightMode::Disarmed {
            disarmed_at = Some(k);
        }
    }
    assert_eq!(ends, 1);
    // Up 0.5..1.5 s, hold to 2.5 s, down at the same rate: idle at 3.5 s.
    let at = disarmed_at.expect("disarmed by itself");
    assert!((3495..=3510).contains(&at), "{at}");
}

#[test]
fn a_hop_is_refused_with_the_reason_that_applies() {
    let mut a = ap(Config::sitl());
    let _ = run(&mut a, 0, 500);
    assert_eq!(
        rejected(&command(&mut a, 500, HOP)),
        Some(RejectReason::NotArmed)
    );
    let _ = command(&mut a, 501, Command::Arm);
    for bad in [f32::NAN, f32::INFINITY] {
        for c in [
            Command::ThrustHop {
                ceiling: bad,
                ramp_s: 1.0,
                hold_s: 1.0,
            },
            Command::ThrustHop {
                ceiling: 0.3,
                ramp_s: bad,
                hold_s: 1.0,
            },
            Command::ThrustHop {
                ceiling: 0.3,
                ramp_s: 1.0,
                hold_s: bad,
            },
        ] {
            assert_eq!(
                rejected(&command(&mut a, 502, c)),
                Some(RejectReason::OutOfRange),
                "{c:?}"
            );
        }
    }
    let zero = Command::ThrustHop {
        ceiling: 0.0,
        ramp_s: 1.0,
        hold_s: 1.0,
    };
    assert_eq!(
        rejected(&command(&mut a, 503, zero)),
        Some(RejectReason::OutOfRange)
    );
    assert_eq!(rejected(&command(&mut a, 504, HOP)), None);
    // A second hop, and a take-off, while one runs.
    assert_eq!(
        rejected(&command(&mut a, 505, HOP)),
        Some(RejectReason::AlreadyInState)
    );
    assert_eq!(
        rejected(&command(&mut a, 506, Command::Takeoff { alt_m: 0.3 })),
        Some(RejectReason::AlreadyInState)
    );
}

#[test]
fn hop_arguments_are_clamped_and_said_as_used() {
    let mut a = armed(Config::sitl());
    let o = command(
        &mut a,
        501,
        Command::ThrustHop {
            ceiling: 3.0,
            ramp_s: 0.01,
            hold_s: 60.0,
        },
    );
    assert!(events(&o).any(|e| e
        == Event::ThrustHopStarted {
            ceiling: 1.0,
            ramp_s: hop::RAMP_MIN_S,
            hold_s: hop::HOLD_MAX_S
        }));
}

#[test]
fn land_during_a_hop_ramps_down_from_where_it_is_and_disarms() {
    let mut a = armed(Config::sitl());
    let _ = command(&mut a, 501, HOP);
    let _ = run(&mut a, 502, 499);
    // At about 0.23, Land: under 90 % of hover the vehicle has not left the
    // ground, so no Land mode, the hop's own ramp down (HL1: one that left
    // it with a vertical estimate lands in Land, the SITL scenarios).
    let o = command(&mut a, 1001, Command::Land);
    assert_eq!(rejected(&o), None);
    assert_eq!(hop_end(&o), Some(HopEnd::Land));
    assert_eq!(a.mode(), FlightMode::Stabilize);
    // A second Land has nothing left to end.
    assert_eq!(
        rejected(&command(&mut a, 1002, Command::Land)),
        Some(RejectReason::AlreadyInState)
    );
    // 0.16 above idle at 0.32/s: idle after 0.5 s.
    let _ = run(&mut a, 1003, 480);
    assert_eq!(a.mode(), FlightMode::Stabilize);
    let _ = run(&mut a, 1483, 40);
    assert_eq!(a.mode(), FlightMode::Disarmed);
}

#[test]
fn the_rate_integrator_stays_at_zero_until_the_hop_leaves_the_ground() {
    // Standing 3 degrees off level (a floor that is not flat): the
    // attitude loop asks for a correction the floor holds back.
    let roll = 3.0_f32.to_radians();
    let mut a = ap(Config::sitl());
    for k in 0..500 {
        let _ = step(&mut a, k, roll, 0.0, &[]);
    }
    let _ = step(&mut a, 500, roll, 0.0, &[gcs(Command::Arm)]);
    assert_eq!(a.mode(), FlightMode::Stabilize);
    // Ramp to 0.6 over 1 s with the default hover 0.5: off the ground
    // (0.45) after about 0.7 s.
    let hop = Command::ThrustHop {
        ceiling: 0.6,
        ramp_s: 1.0,
        hold_s: 2.0,
    };
    assert_eq!(rejected(&step(&mut a, 501, roll, 0.0, &[gcs(hop)])), None);
    for k in 502..1150 {
        let _ = step(&mut a, k, roll, 0.0, &[]);
        assert_eq!(a.att_ctrl.integrator(), Vec3::ZERO, "{k} ms");
    }
    for k in 1150..1600 {
        let _ = step(&mut a, k, roll, 0.0, &[]);
    }
    // Off the ground it integrates (a real tilt in the air is the
    // integrator's to correct).
    assert!(a.att_ctrl.integrator().x.abs() > 0.0);
}

#[test]
fn a_lost_ground_station_ends_the_hop_without_a_failsafe() {
    let mut a = armed(Config::sitl());
    let _ = command(
        &mut a,
        501,
        Command::ThrustHop {
            ceiling: 0.4,
            ramp_s: 1.0,
            hold_s: 10.0,
        },
    );
    // No heartbeat after 1 s: lost 3 s later, at 4 s.
    let mut lost = None;
    for k in 502..5100 {
        let ts = t(k * 1000);
        let imu = [ImuSample {
            t: ts,
            id: SensorId(0),
            gyro_rps: Vec3::ZERO,
            accel_mps2: Vec3::new(0.0, 0.0, -G),
            temp_c: 25.0,
            gyro_clipped: false,
            accel_clipped: false,
        }];
        let o = a.step(
            ts,
            &Inputs {
                imu: &imu,
                gcs_heartbeat: k == 1000,
                ..Inputs::empty()
            },
        );
        if let Some(r) = hop_end(&o) {
            assert_eq!(r, HopEnd::LinkLost);
            assert!(events(&o).any(|e| e == Event::GroundStationLost));
            lost = Some(k);
        }
        assert_ne!(a.mode(), FlightMode::SafetyOverride, "{k}");
    }
    assert_eq!(lost, Some(4001));
    // 0.32 above idle at 0.32/s: disarmed 1 s after the loss.
    assert_eq!(a.mode(), FlightMode::Disarmed);
}

#[test]
fn a_disarm_on_the_ground_ends_the_hop_and_in_the_air_needs_the_forced_one() {
    let mut a = armed(Config::sitl());
    let _ = command(&mut a, 501, HOP);
    let _ = run(&mut a, 502, 100);
    // Low thrust, on the ground: a plain disarm.
    let o = command(&mut a, 602, Command::Disarm);
    assert_eq!(rejected(&o), None);
    assert_eq!(hop_end(&o), Some(HopEnd::Disarmed));
    assert_eq!(a.mode(), FlightMode::Disarmed);
    // Near the model's hover the vehicle counts as off the ground.
    let mut a = armed(Config::sitl());
    let _ = command(
        &mut a,
        501,
        Command::ThrustHop {
            ceiling: 0.9,
            ramp_s: 1.0,
            hold_s: 5.0,
        },
    );
    let _ = run(&mut a, 502, 1500);
    assert!(!a.landed);
    assert_eq!(
        rejected(&command(&mut a, 2002, Command::Disarm)),
        Some(RejectReason::NotLanded)
    );
    let o = command(&mut a, 2003, Command::EmergencyStop { confirm: true });
    assert_eq!(hop_end(&o), Some(HopEnd::Disarmed));
    assert_eq!(a.mode(), FlightMode::Disarmed);
}

#[test]
fn the_bench_profile_does_not_cap_a_hop_and_its_output_is_the_level_command() {
    let config = Config {
        compliance: core_types::ComplianceConfig::bench(),
        ..Config::sitl()
    };
    let mut a = armed(config);
    let o = command(
        &mut a,
        501,
        Command::ThrustHop {
            ceiling: 0.9,
            ramp_s: 1.0,
            hold_s: 2.0,
        },
    );
    // The profile's cap does not apply to a hop: the ceiling is kept.
    assert!(events(&o).any(|e| matches!(
        e,
        Event::ThrustHopStarted { ceiling, .. } if (ceiling - 0.9).abs() < 1e-6
    )));
    // The output is the ceiling itself (not squeezed), above the cap.
    let o = run(&mut a, 502, 1500);
    for m in motors(&o) {
        assert!((m - 0.9).abs() < 0.01, "{:?}", motors(&o));
        assert!(*m > BENCH_MOTOR_MAX);
    }
    // Half way up: idle + half, as without the profile.
    let mut a = armed(Config {
        compliance: core_types::ComplianceConfig::bench(),
        ..Config::sitl()
    });
    let _ = command(
        &mut a,
        501,
        Command::ThrustHop {
            ceiling: 0.4,
            ramp_s: 1.0,
            hold_s: 1.0,
        },
    );
    let o = run(&mut a, 502, 499);
    for m in motors(&o) {
        assert!((m - 0.2275).abs() < 0.01, "{:?}", motors(&o));
    }
}

#[test]
fn the_inverse_of_the_bench_squeeze_is_exact() {
    for m in [0.0f32, 0.05, IDLE_CMD, 0.1, 0.25, 0.4, BENCH_MOTOR_MAX] {
        assert!((bench_scale(bench_unscale(m)) - m).abs() < 1e-6, "{m}");
    }
    assert!(bench_scale(bench_unscale(0.9)) <= BENCH_MOTOR_MAX);
    assert_eq!(bench_unscale(f32::NAN), 0.0);
}

/// Armed level, then rolled from level to `roll` at 4 rad/s and held
/// there; the step at which the motors stopped (`None`: never in `ms`).
pub(super) fn tip_to(a: &mut Autopilot, roll: f32, ms: u64) -> (Option<u64>, Option<u8>) {
    let rate = 4.0;
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "test"
    )]
    let turn_ms = (roll / rate * 1000.0) as u64;
    let mut cut = None;
    let mut deg = None;
    for i in 0..ms {
        let k = 600 + i;
        #[allow(clippy::cast_precision_loss, reason = "test")]
        let (r, w) = if i < turn_ms {
            (rate * i as f32 / 1000.0, rate)
        } else {
            (roll, 0.0)
        };
        let o = step(a, k, r, w, &[]);
        if let Some(d) = events(&o).find_map(|e| match e {
            Event::TiltCutoff { tilt_deg } => Some(tilt_deg),
            _ => None,
        }) {
            deg = Some(d);
        }
        if cut.is_none() && a.mode() == FlightMode::Disarmed {
            cut = Some(i);
        }
    }
    (cut, deg)
}

#[test]
fn a_vehicle_on_its_side_is_stopped_after_the_cut_off_time() {
    let mut a = armed(Config::sitl());
    // The whole flight (CRASH_AIR 2; the default 0 is off), after steady
    // flight (the runaway guard would take the forced tip first).
    a.params.crash.crash_air = 2;
    a.crash.deactivate_runaway();
    let _ = run(&mut a, 501, 99);
    let (cut, deg) = tip_to(&mut a, core::f32::consts::FRAC_PI_2, 2000);
    // 60 degrees are reached after about 260 ms of the turn; then 300 ms.
    let cut = cut.expect("stopped");
    assert!((500..800).contains(&cut), "{cut}");
    assert!(deg.is_some_and(|d| d > 60), "{deg:?}");
}

#[test]
fn a_tilt_under_the_limit_or_too_short_does_not_stop_the_motors() {
    // 50 degrees held: under the limit.
    let mut a = armed(Config::sitl());
    // The whole flight (CRASH_AIR 2; the default 0 is off), after steady
    // flight (the runaway guard would take the forced tip first).
    a.params.crash.crash_air = 2;
    a.crash.deactivate_runaway();
    let _ = run(&mut a, 501, 99);
    assert_eq!(tip_to(&mut a, 0.87, 2000).0, None);
    // A single sample far off (an IMU spike the estimator does not
    // follow) is not a tilt either.
    let mut a = armed(Config::sitl());
    // The whole flight (CRASH_AIR 2; the default 0 is off), after steady
    // flight (the runaway guard would take the forced tip first).
    a.params.crash.crash_air = 2;
    a.crash.deactivate_runaway();
    let _ = run(&mut a, 501, 99);
    let _ = step(&mut a, 600, core::f32::consts::PI, 0.0, &[]);
    let _ = run(&mut a, 601, 1000);
    assert!(a.mode().allows_armed());
    // Beyond the limit for 0.2 s, then back level.
    let mut a = armed(Config::sitl());
    // The whole flight (CRASH_AIR 2; the default 0 is off), after steady
    // flight (the runaway guard would take the forced tip first).
    a.params.crash.crash_air = 2;
    a.crash.deactivate_runaway();
    let _ = run(&mut a, 501, 99);
    for i in 0..600u64 {
        #[allow(clippy::cast_precision_loss, reason = "test")]
        let (r, w) = match i {
            0..300 => (4.0 * i as f32 / 1000.0, 4.0),
            300..500 => (1.2, 0.0),
            _ => (1.2 - 4.0 * (i - 500) as f32 / 1000.0, -4.0),
        };
        let _ = step(&mut a, 600 + i, r, w, &[]);
    }
    let _ = run(&mut a, 1200, 500);
    assert!(a.mode().allows_armed());
}

#[test]
fn the_tilt_cut_off_is_not_in_manual_nor_while_disarmed() {
    // Disarmed upside down from the start: nothing to stop, no event.
    let mut a = ap(Config::sitl());
    for k in 0..3000 {
        let o = step(&mut a, k, core::f32::consts::PI, 0.0, &[]);
        assert!(!events(&o).any(|e| matches!(e, Event::TiltCutoff { .. })));
    }
    // Manual (rate mode) may fly upside down.
    let mut a = armed(Config::sitl());
    // The whole flight (CRASH_AIR 2; the default 0 is off), after steady
    // flight (the runaway guard would take the forced tip first).
    a.params.crash.crash_air = 2;
    a.crash.deactivate_runaway();
    a.mode = FlightMode::Manual;
    a.rc_used = false;
    let _ = run(&mut a, 501, 99);
    // Manual needs a gyro sample each step, which `step` gives.
    assert_eq!(tip_to(&mut a, core::f32::consts::PI * 0.9, 2000).0, None);
}

/// A step with the magnetometer and a heartbeat and no IMU sample.
fn silent(a: &mut Autopilot, k: u64) -> Outputs {
    let ts = t(k * 1000);
    let mag = [core_types::MagSample {
        t: ts,
        id: SensorId(0),
        field_gauss: Vec3::new(0.26, 0.0, 0.37),
    }];
    a.step(
        ts,
        &Inputs {
            mag: &mag,
            gcs_heartbeat: k.is_multiple_of(1000),
            ..Inputs::empty()
        },
    )
}

#[test]
fn a_hop_rides_out_a_short_imu_gap_and_stops_at_a_second_of_silence() {
    let mut a = armed(Config::sitl());
    let o = command(&mut a, 501, HOP);
    assert_eq!(rejected(&o), None);
    let _ = run(&mut a, 502, 698);
    // 100 ms without a sample during the ramp: the hop goes on, level, with
    // no torque on the stale gyro reading.
    for k in 1200..1300 {
        let o = silent(&mut a, k);
        assert_eq!(hop_end(&o), None, "at {k} ms");
        assert!(a.mode().allows_armed());
        if k > 1250 {
            assert_eq!(o.demanded_wrench.torque_nm, Vec3::ZERO);
        }
    }
    // Back: the ramp carries on to its ceiling at 1.5 s.
    let o = run(&mut a, 1300, 200);
    assert!(a.hop.is_some_and(|h| h.ended().is_none()));
    for m in motors(&o) {
        assert!((m - 0.4).abs() < 0.01, "{:?}", motors(&o));
    }
    // A second of silence stops it: the disarm, the hop's end said so.
    let mut end = None;
    for k in 1500..2600 {
        let o = silent(&mut a, k);
        end = end.or(hop_end(&o));
    }
    assert_eq!(a.mode(), FlightMode::Disarmed);
    assert_eq!(end, Some(HopEnd::Disarmed));
}
