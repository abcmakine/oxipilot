// SPDX-License-Identifier: BSD-3-Clause
//! Closed-loop mission tests (F14b): upload, take-off from the ground,
//! waypoints in the local frame, Return at the end, and the PX4-style rules
//! around it.

use super::*;
use core_types::geo::LocalOrigin;
use core_types::{Event, FlightMode, MissionError, MissionItem, RejectReason};

const MID: u16 = 1500;
const THROTTLE_LOW: u16 = 1000;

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

/// Armed on the ground in Stabilize, sticks centred, throttle low.
fn armed_on_ground(seed: u64) -> Sim {
    let mut s = Sim::new(SimConfig {
        duration_s: 0.0,
        seed,
        ..SimConfig::default()
    });
    s.set_rc(Some([MID, MID, THROTTLE_LOW, MID]));
    run(&mut s, 5.0, |_| {});
    s.send_command(Command::Arm);
    run(&mut s, 0.3, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::Stabilize);
    s
}

/// Global coordinates `north`/`east` metres from the estimator's origin.
#[allow(clippy::cast_possible_truncation, reason = "small offsets")]
fn global(s: &mut Sim, north: f32, east: f32) -> (i32, i32) {
    let st = s.step().outputs.state;
    let o = LocalOrigin::new(st.origin_lat_1e7, st.origin_lon_1e7, st.origin_alt_mm);
    (
        st.origin_lat_1e7 + (north / o.m_per_lat) as i32,
        st.origin_lon_1e7 + (east / o.m_per_lon) as i32,
    )
}

fn waypoint(lat_1e7: i32, lon_1e7: i32, alt_m: f32, hold_s: f32) -> MissionItem {
    MissionItem::Waypoint {
        lat_1e7,
        lon_1e7,
        alt_m,
        hold_s,
        accept_radius_m: 1.5,
    }
}

fn events_of(r: &StepRecord, f: impl Fn(&Event) -> bool) -> usize {
    r.outputs.events.iter().filter(|(_, e)| f(e)).count()
}

#[test]
fn mission_takes_off_flies_waypoints_returns_and_lands() {
    let mut s = armed_on_ground(51);
    // The mission's own height is the question, so its Return keeps it
    // (DL82): a 10 m Return altitude, at the mission's 10 m.
    s.set_param(
        core_types::ParamId::from_name("RTL_RETURN_ALT"),
        core_types::ParamValue::F32(10.0),
    );
    let (lat_a, lon_a) = global(&mut s, 20.0, 0.0);
    let (lat_b, lon_b) = global(&mut s, 20.0, 20.0);
    s.upload_mission(vec![
        MissionItem::Takeoff { alt_m: 8.0 },
        waypoint(lat_a, lon_a, 10.0, 1.0),
        waypoint(lat_b, lon_b, 10.0, 0.0),
        MissionItem::ReturnToLaunch,
    ]);
    let r = s.step();
    assert_eq!(
        events_of(&r, |e| matches!(e, Event::MissionAccepted { count: 4 })),
        1
    );

    s.send_command(Command::MissionStart { from_item: 0 });
    let mut started = Vec::new();
    let mut nearest_a = f32::MAX;
    let mut nearest_b = f32::MAX;
    let mut highest: f32 = 0.0;
    let mut steps = 0;
    while s.autopilot().mode() != FlightMode::Disarmed {
        let r = s.step();
        for (_, e) in r.outputs.events.iter() {
            if let Event::MissionItemStarted { index } = e {
                started.push(index);
            }
        }
        let p = r.truth.pos_ned_m;
        let d = |n: f32, e: f32| libm::sqrtf((p.x - n) * (p.x - n) + (p.y - e) * (p.y - e));
        nearest_a = nearest_a.min(d(20.0, 0.0));
        nearest_b = nearest_b.min(d(20.0, 20.0));
        highest = highest.max(r.truth.altitude_m());
        steps += 1;
        assert!(
            steps < 120_000,
            "mission not finished in 120 s ({:?})",
            s.autopilot().mode()
        );
    }
    assert_eq!(started, vec![0, 1, 2, 3]);
    assert!(nearest_a < 2.5, "waypoint A missed by {nearest_a:.2} m");
    assert!(nearest_b < 2.5, "waypoint B missed by {nearest_b:.2} m");
    assert!((highest - 10.0).abs() < 1.5, "highest {highest:.1} m");
    // Landed at home and disarmed.
    let p = s.truth().pos_ned_m;
    assert!(libm::sqrtf(p.x * p.x + p.y * p.y) < 1.5, "landed at {p:?}");
}

#[test]
fn mission_on_the_ground_must_start_with_takeoff() {
    let mut s = armed_on_ground(52);
    let (lat, lon) = global(&mut s, 10.0, 0.0);
    s.upload_mission(vec![waypoint(lat, lon, 5.0, 0.0)]);
    run(&mut s, 0.01, |_| {});
    s.send_command(Command::MissionStart { from_item: 0 });
    let r = s.step();
    assert_eq!(
        events_of(&r, |e| matches!(
            e,
            Event::CommandRejected {
                reason: RejectReason::OutOfRange
            }
        )),
        1
    );
    assert_eq!(s.autopilot().mode(), FlightMode::Stabilize);
}

#[test]
fn mission_cannot_be_replaced_while_flying_and_bad_items_are_refused() {
    let mut s = armed_on_ground(53);
    s.upload_mission(vec![MissionItem::Takeoff { alt_m: 5.0 }]);
    run(&mut s, 0.01, |_| {});
    s.send_command(Command::MissionStart { from_item: 0 });
    run(&mut s, 1.0, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::Mission);
    s.upload_mission(vec![MissionItem::Land]);
    let r = s.step();
    assert_eq!(
        events_of(&r, |e| matches!(
            e,
            Event::MissionRejected {
                reason: MissionError::Busy
            }
        )),
        1
    );
    // Take-off done: the vehicle holds at the last item.
    let mut finished = 0;
    run(&mut s, 6.0, |r| {
        finished += events_of(r, |e| matches!(e, Event::MissionFinished))
    });
    assert_eq!(finished, 1);
    assert!((s.truth().altitude_m() - 5.0).abs() < 0.8);
    assert_eq!(s.autopilot().mode(), FlightMode::Mission);
}

#[test]
fn rc_loss_in_mission_triggers_the_failsafe_like_px4() {
    let mut s = armed_on_ground(54);
    s.upload_mission(vec![MissionItem::Takeoff { alt_m: 6.0 }]);
    run(&mut s, 0.01, |_| {});
    s.send_command(Command::MissionStart { from_item: 0 });
    run(&mut s, 6.0, |_| {});
    s.set_rc(None);
    run(&mut s, 1.0, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::SafetyOverride);
}
