// SPDX-License-Identifier: BSD-3-Clause
//! Closed-loop compliance tests (F13): the geofence actually prevents a
//! breach in position modes, forces Return after a breach in Stabilize, and
//! Remote ID gates arming.
//!
//! RC order AETR in µs: `[roll, pitch, throttle, yaw]`.

use super::*;
use core_types::{Event, FenceAction, FlightMode, GeofenceConfig, RejectReason, RemoteIdStatus};

const MID: u16 = 1500;
const THROTTLE_LOW: u16 = 1000;

/// 40 m radius, 20 m ceiling, 5 m buffer, Return on breach.
fn fenced(seed: u64, remote_id_required: bool) -> Sim {
    Sim::new(SimConfig {
        duration_s: 0.0,
        seed,
        compliance: ComplianceConfig {
            geofence: GeofenceConfig {
                enabled: true,
                max_radius_m: 40.0,
                max_alt_m: 20.0,
                margin_m: 5.0,
                action: FenceAction::Return,
            },
            remote_id_required,
            traffic_required: false,
            bench_profile: false,
        },
        ..SimConfig::default()
    })
}

#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "short positive test durations"
)]
fn run(s: &mut Sim, seconds: f32, mut each: impl FnMut(&StepRecord)) {
    for _ in 0..(seconds * 1000.0) as usize {
        let r = s.step();
        each(&r);
    }
}

fn horizontal_m(s: &Sim) -> f32 {
    let p = s.truth().pos_ned_m;
    libm::sqrtf(p.x * p.x + p.y * p.y)
}

fn arm(s: &mut Sim) {
    s.set_rc(Some([MID, MID, THROTTLE_LOW, MID]));
    run(s, 5.0, |_| {});
    s.send_command(Command::Arm);
    run(s, 0.3, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::Stabilize, "not armed");
}

fn take_off_in(s: &mut Sim, mode: FlightMode, alt_m: f32) {
    arm(s);
    s.send_command(Command::SetMode(FlightMode::AltHold));
    run(s, 0.1, |_| {});
    s.set_rc(Some([MID, MID, 1900, MID]));
    let mut steps = 0;
    while s.truth().altitude_m() < alt_m {
        let _ = s.step();
        steps += 1;
        assert!(steps < 20_000, "could not reach {alt_m} m in 20 s");
    }
    s.set_rc(Some([MID, MID, MID, MID]));
    run(s, 1.0, |_| {});
    if mode != FlightMode::AltHold {
        s.send_command(Command::SetMode(mode));
        run(s, 0.1, |_| {});
    }
    assert_eq!(s.autopilot().mode(), mode);
}

#[test]
fn position_hold_stops_at_the_radius_with_full_stick() {
    let mut s = fenced(41, false);
    take_off_in(&mut s, FlightMode::PositionHold, 5.0);
    // Full forward stick for 25 s (POS_VEL_MAX, PX4's 10 m/s: 250 m). It
    // brakes at the speed that stops in the distance left (POS_ACC_HOR,
    // POS_JERK_MAX).
    s.set_rc(Some([MID, 2000, MID, MID]));
    let mut farthest: f32 = 0.0;
    let mut fastest: f32 = 0.0;
    let mut breached = false;
    run(&mut s, 25.0, |r| {
        let v = r.truth.vel_ned_mps;
        fastest = fastest.max(libm::sqrtf(v.x * v.x + v.y * v.y));
        farthest = farthest.max(libm::sqrtf(
            r.truth.pos_ned_m.x * r.truth.pos_ned_m.x + r.truth.pos_ned_m.y * r.truth.pos_ned_m.y,
        ));
        breached |= r.outputs.compliance.geofence.is_outside();
    });
    std::println!("fence 40 m: fastest {fastest:.2} m/s, farthest {farthest:.2} m");
    assert!(!breached, "fence breached");
    assert!(farthest < 40.0, "reached {farthest:.1} m");
    assert!(farthest > 34.0, "stopped too early at {farthest:.1} m");
    assert_eq!(s.autopilot().mode(), FlightMode::PositionHold);
    // Stick released: holds there; stick back: flies home normally.
    s.set_rc(Some([MID, 1000, MID, MID]));
    run(&mut s, 4.0, |_| {});
    assert!(
        horizontal_m(&s) < 30.0,
        "inward motion limited: {}",
        horizontal_m(&s)
    );
}

#[test]
fn althold_stops_under_the_ceiling() {
    let mut s = fenced(42, false);
    take_off_in(&mut s, FlightMode::AltHold, 3.0);
    s.set_rc(Some([MID, MID, 2000, MID]));
    let mut highest: f32 = 0.0;
    run(&mut s, 20.0, |r| {
        highest = highest.max(r.truth.altitude_m())
    });
    assert!(highest < 20.0, "climbed to {highest:.1} m");
    assert!(highest > 16.0, "stopped too early at {highest:.1} m");
    assert!(matches!(s.autopilot().mode(), FlightMode::AltHold));
}

#[test]
fn stabilize_breach_forces_return_and_blocks_manual_modes() {
    let mut s = fenced(43, false);
    take_off_in(&mut s, FlightMode::Stabilize, 5.0);
    // Stabilize cannot be limited: pitch forward and hold altitude roughly.
    s.set_rc(Some([MID, 1650, 1650, MID]));
    let mut breach = None;
    let mut steps = 0;
    while breach.is_none() {
        let r = s.step();
        breach = r
            .outputs
            .events
            .iter()
            .find(|(_, e)| matches!(e, Event::GeofenceBreach { .. }))
            .map(|(_, e)| e);
        steps += 1;
        assert!(steps < 40_000, "no breach in 40 s ({} m)", horizontal_m(&s));
    }
    assert!(matches!(breach, Some(Event::GeofenceBreach { .. })));
    assert_eq!(s.autopilot().mode(), FlightMode::ReturnToLaunch);

    // Outside: the operator cannot take over.
    s.set_rc(Some([MID, MID, MID, MID]));
    s.send_command(Command::SetMode(FlightMode::Stabilize));
    let r = s.step();
    assert!(r.outputs.events.iter().any(|(_, e)| matches!(
        e,
        Event::CommandRejected {
            reason: RejectReason::ComplianceDenied
        }
    )));
    assert_eq!(s.autopilot().mode(), FlightMode::ReturnToLaunch);

    // Back inside: restored, and control can be taken back.
    let mut restored = false;
    run(&mut s, 30.0, |r| {
        restored |= r
            .outputs
            .events
            .iter()
            .any(|(_, e)| matches!(e, Event::GeofenceRestored));
    });
    assert!(restored, "never back inside ({} m)", horizontal_m(&s));
    assert!(s.truth().altitude_m() < 20.0);
    s.send_command(Command::SetMode(FlightMode::PositionHold));
    run(&mut s, 0.1, |_| {});
    if s.autopilot().mode() != FlightMode::Disarmed {
        assert_eq!(s.autopilot().mode(), FlightMode::PositionHold);
    }
}

#[test]
fn a_land_action_lands_outside_where_it_stopped_and_not_even_return_overrides_it() {
    // ADR-0035: with the action Land, the forced landing outside cannot be
    // swapped for a Return (nor any other mode) by command or RC switch.
    let mut s = Sim::new(SimConfig {
        duration_s: 0.0,
        seed: 46,
        compliance: ComplianceConfig {
            geofence: GeofenceConfig {
                enabled: true,
                max_radius_m: 30.0,
                max_alt_m: 20.0,
                margin_m: 5.0,
                action: FenceAction::Land,
            },
            ..ComplianceConfig::sitl()
        },
        ..SimConfig::default()
    });
    take_off_in(&mut s, FlightMode::AltHold, 5.0);
    // AltHold does not slow down at the fence: fly out with the pitch stick.
    s.set_rc(Some([MID, 1700, MID, MID]));
    let mut steps = 0;
    while !s.step().outputs.compliance.geofence.is_outside() {
        steps += 1;
        assert!(steps < 40_000, "no breach in 40 s ({} m)", horizontal_m(&s));
    }
    run(&mut s, 0.1, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::SafetyOverride);
    for c in [
        Command::ReturnToLaunch,
        Command::SetMode(FlightMode::ReturnToLaunch),
        Command::SetMode(FlightMode::PositionHold),
        Command::Land,
    ] {
        s.send_command(c);
        let r = s.step();
        assert!(
            r.outputs.events.iter().any(|(_, e)| matches!(
                e,
                Event::CommandRejected {
                    reason: RejectReason::ComplianceDenied
                }
            )),
            "{c:?} was not refused"
        );
        assert_eq!(s.autopilot().mode(), FlightMode::SafetyOverride, "{c:?}");
    }
    // As PX4: it brakes and lands where it stopped, outside the fence; it
    // is neither flown back to the breach point nor driven back inside, so
    // the fence is not restored before the touchdown.
    let mut touchdown = None;
    let mut restored = false;
    run(&mut s, 30.0, |r| {
        restored |= touchdown.is_none()
            && r.outputs
                .events
                .iter()
                .any(|(_, e)| matches!(e, Event::GeofenceRestored));
        if r.impact_speed_mps.is_some() && touchdown.is_none() {
            let p = r.truth.pos_ned_m;
            touchdown = Some(libm::sqrtf(p.x * p.x + p.y * p.y));
        }
    });
    let d = touchdown.expect("did not land");
    assert!(
        d > 31.0,
        "landed {d:.1} m from home, not outside the 30 m fence"
    );
    assert!(!restored, "back inside before the touchdown");
    assert_eq!(s.autopilot().mode(), FlightMode::Disarmed);
}

#[test]
fn required_remote_id_gates_arming() {
    let mut s = fenced(45, true);
    s.set_rc(Some([MID, MID, THROTTLE_LOW, MID]));
    run(&mut s, 5.0, |_| {});
    s.send_command(Command::Arm);
    let r = s.step();
    assert!(r.outputs.events.iter().any(|(_, e)| matches!(
        e,
        Event::ArmRejected {
            reason: RejectReason::ComplianceDenied
        }
    )));
    assert_eq!(r.outputs.compliance.remote_id, RemoteIdStatus::Pending);

    s.set_remote_id(Some(RemoteIdReport { healthy: true }));
    run(&mut s, 0.1, |_| {});
    s.send_command(Command::Arm);
    run(&mut s, 0.1, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::Stabilize);

    // Transmitter goes silent in flight: alarm once, no forced action.
    s.set_remote_id(None);
    let mut failed = 0;
    run(&mut s, 4.0, |r| {
        failed += r
            .outputs
            .events
            .iter()
            .filter(|(_, e)| matches!(e, Event::RemoteIdFailed))
            .count();
    });
    assert_eq!(failed, 1);
    assert_eq!(
        s.step().outputs.compliance.remote_id,
        RemoteIdStatus::Failed
    );
}

// ---------------------------------------------------------- bench profile

fn bench() -> Sim {
    Sim::new(SimConfig {
        initial_alt_m: 0.0,
        compliance: ComplianceConfig::bench(),
        ..SimConfig::default()
    })
}

#[test]
fn the_bench_profile_arms_without_remote_id_and_caps_the_motors() {
    let mut s = bench();
    s.set_rc(Some([MID, MID, THROTTLE_LOW, MID]));
    run(&mut s, 5.0, |_| {});
    s.send_command(Command::Arm);
    run(&mut s, 0.3, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::Stabilize);
    s.set_rc(Some([MID, MID, 2000, MID]));
    let mut max = 0.0f32;
    let mut alt = 0.0f32;
    run(&mut s, 3.0, |r| {
        max = r
            .outputs
            .actuators
            .motors
            .iter()
            .copied()
            .fold(max, f32::max);
        alt = alt.max(-r.truth.pos_ned_m.z);
    });
    assert!(max <= core_autopilot::BENCH_MOTOR_MAX, "motor {max}");
    assert!(
        alt < 0.05,
        "a capped bench vehicle must not lift off: {alt} m"
    );
}

#[test]
fn the_bench_profile_disarms_after_its_time_limit() {
    let mut s = bench();
    s.set_rc(Some([MID, MID, THROTTLE_LOW, MID]));
    run(&mut s, 5.0, |_| {});
    s.send_command(Command::Arm);
    run(&mut s, 0.3, |_| {});
    // Full (capped) throttle: not idle, so only the time limit can end it.
    s.set_rc(Some([MID, MID, 2000, MID]));
    run(&mut s, 59.0, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::Stabilize);
    run(&mut s, 1.5, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::Disarmed);
}

#[test]
fn the_regulated_profile_still_refuses_arming_without_remote_id() {
    let mut s = Sim::new(SimConfig {
        initial_alt_m: 0.0,
        compliance: ComplianceConfig::regulated(),
        ..SimConfig::default()
    });
    s.set_rc(Some([MID, MID, THROTTLE_LOW, MID]));
    run(&mut s, 5.0, |_| {});
    s.send_command(Command::Arm);
    run(&mut s, 0.3, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::Disarmed);
}
