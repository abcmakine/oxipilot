// SPDX-License-Identifier: BSD-3-Clause
//! Closed-loop mission speed tests: the cruise speed `MIS_VEL_CRUISE`,
//! `DO_CHANGE_SPEED` as a mission item and as a command (-1: no change),
//! and a fast mission that still reaches its last waypoint.

use super::*;
use core_types::geo::LocalOrigin;
use core_types::{Event, FlightMode, MissionItem, ParamId, ParamValue};

const MID: u16 = 1500;
const THROTTLE_LOW: u16 = 1000;
const ALT_M: f32 = 10.0;

/// Armed on the ground in Stabilize, sticks centred, throttle low.
fn armed_on_ground(seed: u64) -> Sim {
    let mut s = Sim::new(SimConfig {
        duration_s: 0.0,
        seed,
        ..SimConfig::default()
    });
    s.set_rc(Some([MID, MID, THROTTLE_LOW, MID]));
    for _ in 0..5000 {
        s.step();
    }
    s.send_command(Command::Arm);
    for _ in 0..300 {
        s.step();
    }
    assert_eq!(s.autopilot().mode(), FlightMode::Stabilize);
    s
}

/// A waypoint `north`/`east` metres from the estimator's origin.
#[allow(clippy::cast_possible_truncation, reason = "small offsets")]
fn waypoint(s: &mut Sim, north: f32, east: f32) -> MissionItem {
    let st = s.step().outputs.state;
    let o = LocalOrigin::new(st.origin_lat_1e7, st.origin_lon_1e7, st.origin_alt_mm);
    MissionItem::Waypoint {
        lat_1e7: st.origin_lat_1e7 + (north / o.m_per_lat) as i32,
        lon_1e7: st.origin_lon_1e7 + (east / o.m_per_lon) as i32,
        alt_m: ALT_M,
        hold_s: 0.0,
        accept_radius_m: 1.5,
    }
}

/// What a mission flew: the fastest true ground speed while each item
/// was current, and whether it finished.
struct Flown {
    peak_mps: Vec<f32>,
    finished: bool,
    end_ned: [f32; 2],
}

/// Uploads `items`, starts the mission and flies it for at most
/// `limit_s`; `each` sees every step (to send a command mid-leg).
#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "short positive test durations"
)]
fn fly(
    s: &mut Sim,
    items: Vec<MissionItem>,
    limit_s: f32,
    mut each: impl FnMut(&mut Sim, &StepRecord),
) -> Flown {
    let n = items.len();
    s.upload_mission(items);
    s.step();
    s.send_command(Command::MissionStart { from_item: 0 });
    let mut peak_mps = vec![0.0f32; n];
    let mut finished = false;
    for _ in 0..(limit_s * 1000.0) as usize {
        let r = s.step();
        let v = r.truth.vel_ned_mps;
        let i = s.autopilot().mission_index().min(n - 1);
        peak_mps[i] = peak_mps[i].max(libm::sqrtf(v.x * v.x + v.y * v.y));
        if r.outputs
            .events
            .iter()
            .any(|(_, e)| matches!(e, Event::MissionFinished))
        {
            finished = true;
            break;
        }
        each(s, &r);
    }
    let p = s.truth().pos_ned_m;
    Flown {
        peak_mps,
        finished,
        end_ned: [p.x, p.y],
    }
}

fn set(s: &mut Sim, name: &str, v: f32) {
    s.set_param(ParamId::from_name(name), ParamValue::F32(v));
}

#[test]
fn a_mission_flies_its_legs_at_the_cruise_speed() {
    let mut s = armed_on_ground(61);
    set(&mut s, "MIS_VEL_CRUISE", 8.0);
    let a = waypoint(&mut s, 70.0, 0.0);
    let f = fly(
        &mut s,
        vec![MissionItem::Takeoff { alt_m: ALT_M }, a],
        60.0,
        |_, _| {},
    );
    assert!(f.finished, "not finished");
    let v = f.peak_mps[1];
    assert!(
        (7.2..=8.8).contains(&v),
        "leg flown at {v:.2} m/s, cruise 8"
    );
}

#[test]
fn a_change_speed_item_sets_the_speed_of_the_legs_after_it() {
    let mut s = armed_on_ground(62);
    let a = waypoint(&mut s, 60.0, 0.0);
    let b = waypoint(&mut s, 60.0, 60.0);
    let f = fly(
        &mut s,
        vec![
            MissionItem::Takeoff { alt_m: ALT_M },
            a,
            MissionItem::ChangeSpeed { speed_mps: 9.0 },
            b,
        ],
        60.0,
        |_, _| {},
    );
    assert!(f.finished, "not finished");
    // The first leg at the default cruise speed (5 m/s), the second at 9.
    assert!(f.peak_mps[1] < 5.8, "first leg {:.2} m/s", f.peak_mps[1]);
    assert!(
        (8.1..=9.9).contains(&f.peak_mps[3]),
        "second leg {:.2} m/s",
        f.peak_mps[3]
    );
}

#[test]
fn a_change_speed_of_minus_one_keeps_the_speed() {
    let mut s = armed_on_ground(63);
    let a = waypoint(&mut s, 60.0, 0.0);
    let b = waypoint(&mut s, 60.0, 60.0);
    let mut sent = false;
    let f = fly(
        &mut s,
        vec![
            MissionItem::Takeoff { alt_m: ALT_M },
            MissionItem::ChangeSpeed { speed_mps: 8.0 },
            a,
            MissionItem::ChangeSpeed { speed_mps: -1.0 },
            b,
        ],
        60.0,
        |s, _| {
            // The command's -1 on the last leg changes nothing either.
            if !sent && s.autopilot().mission_index() == 4 {
                s.send_command(Command::ChangeSpeed { speed_mps: -1.0 });
                sent = true;
            }
        },
    );
    assert!(f.finished && sent, "finished {} sent {sent}", f.finished);
    for leg in [2, 4] {
        let v = f.peak_mps[leg];
        assert!((7.2..=8.8).contains(&v), "item {leg} flown at {v:.2} m/s");
    }
}

#[test]
fn a_change_speed_command_changes_the_leg_being_flown() {
    let mut s = armed_on_ground(64);
    let a = waypoint(&mut s, 120.0, 0.0);
    let mut sent = false;
    let f = fly(
        &mut s,
        vec![MissionItem::Takeoff { alt_m: ALT_M }, a],
        60.0,
        |s, r| {
            // Halfway along the leg: faster.
            if !sent && r.truth.pos_ned_m.x > 40.0 {
                s.send_command(Command::ChangeSpeed { speed_mps: 9.0 });
                sent = true;
            }
        },
    );
    assert!(f.finished && sent, "finished {} sent {sent}", f.finished);
    let v = f.peak_mps[1];
    assert!(
        (8.1..=9.9).contains(&v),
        "leg flown at {v:.2} m/s after 9 asked"
    );
}

#[test]
fn a_fast_mission_reaches_its_last_waypoint_under_the_speed_limit() {
    // The comparison's aggressive case: cruise 12 on 80 m legs. The
    // speed stays at POS_VEL_MAX (10; the velocity loop overshoots it by
    // under a tenth) and every waypoint is reached.
    let mut s = armed_on_ground(65);
    set(&mut s, "MIS_VEL_CRUISE", 12.0);
    let a = waypoint(&mut s, 80.0, 0.0);
    let b = waypoint(&mut s, 80.0, 80.0);
    let c = waypoint(&mut s, 0.0, 80.0);
    let d = waypoint(&mut s, 0.0, 0.0);
    let f = fly(
        &mut s,
        vec![MissionItem::Takeoff { alt_m: ALT_M }, a, b, c, d],
        90.0,
        |_, _| {},
    );
    assert!(f.finished, "not finished, peaks {:?}", f.peak_mps);
    for leg in 1..=4 {
        let v = f.peak_mps[leg];
        assert!(
            (8.5..=11.0).contains(&v),
            "item {leg} flown at {v:.2} m/s, peaks {:?}",
            f.peak_mps
        );
    }
    let [n, e] = f.end_ned;
    assert!(libm::sqrtf(n * n + e * e) < 2.0, "ended at {n:.1}, {e:.1}");
}
