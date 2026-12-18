// SPDX-License-Identifier: BSD-3-Clause
//! The triplet the navigator builds (ADR-0056 NV2).

extern crate std;

use super::*;
use crate::multirotor::navigation::NAV_PROFILE;

const LAT: i32 = 410_000_000;
const LON: i32 = 290_000_000;

fn state_at(x: f32, y: f32, alt_m: f32, origin: bool) -> core_types::State {
    let mut st = core_types::State {
        pos_ned_m: Vec3::new(x, y, -alt_m),
        ..core_types::State::default()
    };
    if origin {
        st.origin_lat_1e7 = LAT;
        st.origin_lon_1e7 = LON;
        st.origin_alt_mm = 100_000;
    }
    st
}

fn waypoint(lat_1e7: i32, alt_m: f32, accept_radius_m: f32) -> MissionItem {
    MissionItem::Waypoint {
        lat_1e7,
        lon_1e7: LON,
        alt_m,
        hold_s: 0.0,
        accept_radius_m,
    }
}

fn mission(items: &[MissionItem]) -> Mission<'static> {
    let mut m = Mission::new();
    m.lend(std::boxed::Box::leak(
        std::vec![MissionItem::Land; items.len()].into_boxed_slice(),
    ));
    m.replace(items).unwrap();
    m
}

#[test]
fn an_item_out_of_range_gives_an_invalid_set_point() {
    let mut nav = Navigator::new(NAV_PROFILE);
    let m = mission(&[MissionItem::Takeoff { alt_m: 5.0 }]);
    nav.start_item(3);
    let st = state_at(0.0, 0.0, 0.0, true);
    assert_eq!(nav.item_targets(&m, &st), ItemStart::Targets);
    assert!(!nav.triplet.current.valid);
}

#[test]
fn an_origin_of_zero_gives_no_target() {
    let mut nav = Navigator::new(NAV_PROFILE);
    let m = mission(&[waypoint(LAT + 1000, 10.0, 0.0)]);
    nav.start_item(0);
    let st = state_at(0.0, 0.0, 10.0, false);
    assert_eq!(nav.item_targets(&m, &st), ItemStart::NoTarget);
    assert!(!nav.triplet.current.valid);
}

#[test]
fn a_reset_shifts_the_local_point_and_not_the_global_one() {
    let mut nav = Navigator::new(NAV_PROFILE);
    let st = state_at(12.0, -3.0, 8.0, true);
    nav.land_here(&st);
    let before = nav.triplet.current;
    assert!(before.valid && before.kind == SetpointKind::Land);
    assert_ne!(before.lat_1e7, 0);
    nav.follow_reset(Vec3::new(2.0, 1.0, -0.5), true, true);
    let after = nav.triplet.current;
    assert_eq!(after.pos_ned_m, Vec3::new(14.0, -2.0, -8.5));
    assert_eq!(
        (after.lat_1e7, after.lon_1e7, after.alt_amsl_mm),
        (before.lat_1e7, before.lon_1e7, before.alt_amsl_mm)
    );
}

#[test]
fn a_waypoint_keeps_its_global_point_and_the_next_item_is_known() {
    let mut nav = Navigator::new(NAV_PROFILE);
    nav.home_alt_m = 2.0;
    let m = mission(&[waypoint(LAT + 1000, 10.0, 0.0), MissionItem::Land]);
    nav.start_item(0);
    let st = state_at(0.0, 0.0, 12.0, true);
    assert_eq!(nav.item_targets(&m, &st), ItemStart::Targets);
    let cur = nav.triplet.current;
    assert_eq!(cur.kind, SetpointKind::Position);
    assert_eq!((cur.lat_1e7, cur.lon_1e7), (LAT + 1000, LON));
    assert_eq!(cur.altitude_m(), 12.0, "10 m above a home at 2 m");
    assert!((cur.pos_ned_m.x - 11.13).abs() < 0.05, "{cur:?}");
    assert_eq!(cur.accept_radius_m, NAV_PROFILE.accept_radius_m);
    let next = nav.triplet.next;
    assert_eq!(next.kind, SetpointKind::Land);
    assert_eq!(
        next.pos_ned_m, cur.pos_ned_m,
        "lands where the waypoint left it"
    );
}

#[test]
fn the_point_before_becomes_the_leg_start() {
    let mut nav = Navigator::new(NAV_PROFILE);
    let m = mission(&[
        MissionItem::Takeoff { alt_m: 5.0 },
        waypoint(LAT + 1000, 5.0, 2.0),
    ]);
    let st = state_at(1.0, 1.0, 0.0, true);
    nav.start_item(0);
    nav.item_targets(&m, &st);
    let takeoff = nav.triplet.current;
    assert_eq!(takeoff.kind, SetpointKind::Takeoff);
    assert_eq!(nav.triplet.next.kind, SetpointKind::Position);
    nav.start_item(1);
    nav.item_targets(&m, &st);
    assert_eq!(nav.triplet.previous.kind, SetpointKind::Takeoff);
    assert_eq!(nav.triplet.previous.pos_ned_m, takeoff.pos_ned_m);
    assert_eq!(
        nav.triplet.current.accept_radius_m, 2.0,
        "the item's own radius"
    );
    assert!(!nav.triplet.next.valid, "nothing after the last item");
}

#[test]
fn return_climbs_in_place_then_goes_home_at_the_same_height() {
    let mut nav = Navigator::new(NAV_PROFILE);
    nav.home_ne = Some([0.0, 0.0]);
    let st = state_at(30.0, 40.0, 5.0, true);
    nav.begin_return(Timestamp::ZERO, &st, 20.0, None);
    let climb = nav.triplet.current;
    assert_eq!(climb.kind, SetpointKind::Position);
    assert_eq!((climb.pos_ned_m.x, climb.pos_ned_m.y), (30.0, 40.0));
    assert_eq!(climb.altitude_m(), 20.0);
    assert_eq!(nav.triplet.next.pos_ned_m, Vec3::new(0.0, 0.0, -20.0));
    let high = state_at(30.0, 40.0, 20.0, true);
    let phase = nav.advance_return(Timestamp::ZERO, &high, Duration::from_millis(0));
    assert_eq!(phase, Some(RtlPhase::Return));
    assert_eq!(nav.triplet.current.pos_ned_m, Vec3::new(0.0, 0.0, -20.0));
    assert_eq!(nav.triplet.previous.pos_ned_m, climb.pos_ned_m);
    assert_eq!(nav.triplet.next.kind, SetpointKind::Loiter);
}

#[test]
fn a_finished_mission_holds_its_last_point() {
    let mut nav = Navigator::new(NAV_PROFILE);
    let m = mission(&[MissionItem::Takeoff { alt_m: 5.0 }]);
    nav.start_item(0);
    nav.item_targets(&m, &state_at(0.0, 0.0, 0.0, true));
    let p = nav.triplet.current.pos_ned_m;
    assert_eq!(nav.next_item(m.len()), None);
    assert_eq!(nav.triplet.current.kind, SetpointKind::Loiter);
    assert_eq!(nav.triplet.current.pos_ned_m, p);
}

fn guided(lat_1e7: i32, lon_1e7: i32, alt_m: f32, amsl: bool) -> GuidedTarget {
    GuidedTarget {
        lat_1e7,
        lon_1e7,
        alt_m,
        amsl,
    }
}

#[test]
fn a_sea_level_height_is_taken_on_the_origins_scale() {
    // Origin 100 m above sea level, home 2 m above the origin: 150 m
    // above sea level is 48 m above home.
    let mut nav = Navigator::new(NAV_PROFILE);
    nav.home_alt_m = 2.0;
    let st = state_at(0.0, 0.0, 2.0, true);
    let h = nav.height_above_home(&st, 150.0, true).unwrap();
    assert!((h - 48.0).abs() < 1e-3, "{h}");
    assert_eq!(nav.height_above_home(&st, 20.0, false), Some(20.0));
    // Without an origin a sea-level height means nothing here.
    let st = state_at(0.0, 0.0, 2.0, false);
    assert_eq!(nav.height_above_home(&st, 150.0, true), None);
}

#[test]
fn a_guided_point_keeps_what_it_does_not_give() {
    let mut nav = Navigator::new(NAV_PROFILE);
    nav.home_alt_m = 1.0;
    let st = state_at(3.0, 4.0, 10.0, true);
    // No point, no height: the kept ones.
    let p = nav
        .guided_point(&st, guided(0, 0, f32::NAN, false), [5.0, 6.0], 12.0)
        .unwrap();
    assert_eq!(p, Vec3::new(5.0, 6.0, -12.0));
    // A height only: the kept point, home plus the height.
    let p = nav
        .guided_point(&st, guided(0, 0, 7.0, false), [5.0, 6.0], 12.0)
        .unwrap();
    assert_eq!(p, Vec3::new(5.0, 6.0, -8.0));
    // A global point 0.0001 degree north (11.1 m), the height kept.
    let g = guided(LAT + 1000, LON, f32::NAN, false);
    let p = nav.guided_point(&st, g, [5.0, 6.0], 12.0).unwrap();
    assert!((p.x - 11.1).abs() < 0.1 && p.y.abs() < 0.01, "{p:?}");
    assert_eq!(p.z, -12.0);
}

#[test]
fn a_global_point_without_an_origin_is_no_point() {
    let nav = Navigator::new(NAV_PROFILE);
    let st = state_at(0.0, 0.0, 10.0, false);
    let g = guided(LAT, LON, 5.0, false);
    assert!(nav.guided_point(&st, g, [0.0, 0.0], 10.0).is_none());
}

#[test]
fn hold_starts_its_leg_where_the_vehicle_is() {
    let mut nav = Navigator::new(NAV_PROFILE);
    let st = state_at(1.0, 2.0, 5.0, true);
    nav.hold_at(&st, Vec3::new(20.0, 0.0, -8.0), 2.0, f32::NAN);
    let t = nav.triplet;
    assert_eq!(t.current.kind, SetpointKind::Loiter);
    assert_eq!(t.current.pos_ned_m, Vec3::new(20.0, 0.0, -8.0));
    assert_eq!(t.current.cruise_mps, 2.0);
    assert_eq!(t.previous.pos_ned_m, Vec3::new(1.0, 2.0, -5.0));
    assert!(!t.next.valid);
}

#[test]
fn a_finished_take_off_becomes_a_hold_at_its_point() {
    let mut nav = Navigator::new(NAV_PROFILE);
    let st = state_at(1.0, 2.0, 0.0, true);
    let sp = nav.takeoff_point(&st, st.pos_ned_m, 5.0);
    nav.set_current(sp);
    nav.takeoff_to_hold();
    assert_eq!(nav.triplet.current.kind, SetpointKind::Loiter);
    assert_eq!(nav.triplet.current.pos_ned_m, Vec3::new(1.0, 2.0, -5.0));
}

/// A class that cannot stop (the plane's profile, ADR-0060): circles of
/// 80 m, 10 m acceptance, Return ends circling over home.
const CIRCLING: NavProfile = NavProfile {
    can_hold_point: false,
    lands_in_place: false,
    accept_radius_m: 10.0,
    alt_accept_m: 10.0,
    loiter_radius_min_m: 80.0,
    return_end: ReturnEnd::Loiter,
    return_arrive_radius_m: 90.0,
    return_arrive_speed_mps: f32::INFINITY,
};

#[test]
fn a_class_that_cannot_stop_climbs_for_return_on_a_circle() {
    let mut nav = Navigator::new(CIRCLING);
    nav.home_ne = Some([0.0, 0.0]);
    let st = state_at(300.0, 0.0, 40.0, true);
    nav.begin_return(Timestamp::ZERO, &st, 60.0, None);
    let climb = nav.triplet.current;
    assert_eq!(climb.kind, SetpointKind::Loiter);
    assert_eq!(climb.loiter_radius_m, 80.0);
    let low = state_at(300.0, 0.0, 49.0, true);
    assert_eq!(
        nav.advance_return(Timestamp::ZERO, &low, Duration::ZERO),
        None
    );
    let near = state_at(300.0, 0.0, 51.0, true);
    assert_eq!(
        nav.advance_return(Timestamp::ZERO, &near, Duration::ZERO),
        Some(RtlPhase::Return),
        "within the vertical acceptance of the return height"
    );
}

#[test]
fn a_return_that_ends_circling_never_descends() {
    let mut nav = Navigator::new(CIRCLING);
    nav.home_ne = Some([0.0, 0.0]);
    let high = state_at(300.0, 0.0, 60.0, true);
    nav.begin_return(Timestamp::ZERO, &high, 60.0, None);
    nav.advance_return(Timestamp::ZERO, &high, Duration::ZERO);
    let fast_near_home = state_at(85.0, 0.0, 60.0, true);
    assert_eq!(
        nav.advance_return(Timestamp::ZERO, &fast_near_home, Duration::ZERO),
        Some(RtlPhase::Loiter),
        "at its circle's radius, whatever its speed"
    );
    assert_eq!(nav.triplet.current.kind, SetpointKind::Loiter);
    let later = Timestamp::from_micros(3_600_000_000);
    assert_eq!(
        nav.advance_return(later, &fast_near_home, Duration::ZERO),
        None
    );
    assert_eq!(nav.triplet.current.kind, SetpointKind::Loiter);
}

#[test]
fn a_waypoint_flown_past_is_reached() {
    let mut nav = Navigator::new(CIRCLING);
    let m = mission(&[waypoint(LAT, 10.0, 0.0), waypoint(LAT + 4492, 10.0, 0.0)]);
    let st = state_at(0.0, 0.0, 10.0, true);
    nav.start_item(0);
    nav.item_targets(&m, &st);
    nav.start_item(1);
    nav.item_targets(&m, &st);
    let to = nav.triplet.current.pos_ned_m;
    let item = nav.current_item(&m);
    // 30 m to the side of the waypoint, 1 m past it along the leg.
    let past = state_at(to.x + 1.0, 30.0, 10.0, true);
    assert!(nav.item_done(Timestamp::ZERO, item, &past, [to.x, to.y], 10.0));
    let before = state_at(to.x - 1.0, 30.0, 10.0, true);
    let mut again = Navigator::new(CIRCLING);
    again.start_item(0);
    again.item_targets(&m, &st);
    again.start_item(1);
    again.item_targets(&m, &st);
    assert!(!again.item_done(Timestamp::ZERO, item, &before, [to.x, to.y], 10.0));
    let mut hover = Navigator::new(NAV_PROFILE);
    hover.start_item(0);
    hover.item_targets(&m, &st);
    hover.start_item(1);
    hover.item_targets(&m, &st);
    assert!(
        !hover.item_done(Timestamp::ZERO, item, &past, [to.x, to.y], 10.0),
        "a class that holds a point must reach it"
    );
}

#[test]
fn a_held_waypoint_becomes_a_circle_for_a_class_that_cannot_stop() {
    let held = MissionItem::Waypoint {
        lat_1e7: LAT + 4492,
        lon_1e7: LON,
        alt_m: 10.0,
        hold_s: 30.0,
        accept_radius_m: 0.0,
    };
    let m = mission(&[held]);
    let st = state_at(0.0, 0.0, 10.0, true);
    let mut nav = Navigator::new(CIRCLING);
    nav.start_item(0);
    nav.item_targets(&m, &st);
    let cur = nav.triplet.current;
    assert_eq!(cur.kind, SetpointKind::Loiter);
    // On the circle (80 m out) counts as there; the hold runs from then.
    let on_circle = state_at(cur.pos_ned_m.x, 80.0, 10.0, true);
    let item = nav.current_item(&m);
    let p = [cur.pos_ned_m.x, cur.pos_ned_m.y];
    assert!(!nav.item_done(Timestamp::ZERO, item, &on_circle, p, 10.0));
    let t = Timestamp::from_micros(30_000_000);
    assert!(nav.item_done(t, item, &on_circle, p, 10.0));
    let mut hover = Navigator::new(NAV_PROFILE);
    hover.start_item(0);
    hover.item_targets(&m, &st);
    assert_eq!(hover.triplet.current.kind, SetpointKind::Position);
}
