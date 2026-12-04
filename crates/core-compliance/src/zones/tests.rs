// SPDX-License-Identifier: BSD-3-Clause
use super::*;

const LAT0: i32 = 410_000_000;
const LON0: i32 = 290_000_000;

/// A fence item `n` m north and `e` m east of the origin (small offsets).
fn at(shape: FenceShape, n: f32, e: f32) -> FenceItem {
    let o = LocalOrigin::new(LAT0, LON0, 0);
    let back = o.to_ned(LAT0 + 1_000_000, LON0 + 1_000_000, 0);
    #[allow(clippy::cast_possible_truncation, reason = "test offsets")]
    FenceItem {
        shape,
        lat_1e7: LAT0 + (n / back.x * 1_000_000.0) as i32,
        lon_1e7: LON0 + (e / back.y * 1_000_000.0) as i32,
    }
}

/// A square polygon of side `2 h` centred `c`.
fn square(inclusion: bool, c: [f32; 2], h: f32) -> [FenceItem; 4] {
    let shape = if inclusion {
        FenceShape::PolygonInclusion { vertices: 4 }
    } else {
        FenceShape::PolygonExclusion { vertices: 4 }
    };
    [
        at(shape, c[0] - h, c[1] - h),
        at(shape, c[0] - h, c[1] + h),
        at(shape, c[0] + h, c[1] + h),
        at(shape, c[0] + h, c[1] - h),
    ]
}

fn plan<'s>(room: &'s mut [FencePoint], items: &[FenceItem]) -> FencePlan<'s> {
    let mut p = FencePlan::new();
    p.lend(room);
    assert_eq!(p.replace(items), Ok(()));
    p.place(LAT0, LON0);
    p
}

fn known(d: PlanDistance) -> (u8, f32, f32) {
    match d {
        PlanDistance::Known {
            zone,
            judged_m,
            now_m,
        } => (zone, judged_m, now_m),
        other => panic!("not measured: {other:?}"),
    }
}

#[test]
fn inside_an_inclusion_polygon_is_the_distance_to_its_nearest_edge() {
    let mut room = [FencePoint::EMPTY; 8];
    let p = plan(&mut room, &square(true, [0.0, 0.0], 50.0));
    let (zone, judged, now) = known(p.distance(Some([10.0, 0.0]), [10.0, 0.0]));
    assert_eq!(zone, ZONE_PLAN_FIRST);
    assert!((judged - 40.0).abs() < 0.5, "{judged}");
    assert!((now - 40.0).abs() < 0.5);
    let (_, out, _) = known(p.distance(Some([60.0, 0.0]), [60.0, 0.0]));
    assert!((out + 10.0).abs() < 0.5, "outside by 10 m: {out}");
}

#[test]
fn inside_an_exclusion_polygon_is_outside_the_allowed_area() {
    let mut room = [FencePoint::EMPTY; 8];
    let p = plan(&mut room, &square(false, [100.0, 0.0], 20.0));
    let (_, inside, _) = known(p.distance(Some([100.0, 5.0]), [100.0, 5.0]));
    assert!((inside + 15.0).abs() < 0.5, "{inside}");
    let (_, clear, _) = known(p.distance(Some([0.0, 0.0]), [0.0, 0.0]));
    assert!((clear - 80.0).abs() < 0.5, "{clear}");
}

#[test]
fn circles_measure_from_their_centre() {
    let mut room = [FencePoint::EMPTY; 8];
    let items = [
        at(FenceShape::CircleInclusion { radius_m: 100.0 }, 0.0, 0.0),
        at(FenceShape::CircleExclusion { radius_m: 10.0 }, 0.0, 50.0),
    ];
    let p = plan(&mut room, &items);
    // 30 m from the exclusion's edge, 70 m from the inclusion's: the
    // exclusion decides.
    let (zone, d, _) = known(p.distance(Some([0.0, 10.0]), [0.0, 10.0]));
    assert_eq!(zone, ZONE_PLAN_FIRST + 1);
    assert!((d - 30.0).abs() < 0.5, "{d}");
    let (_, d, _) = known(p.distance(Some([0.0, 52.0]), [0.0, 52.0]));
    assert!(d < 0.0, "inside the exclusion: {d}");
}

#[test]
fn being_inside_any_one_inclusion_is_enough() {
    let mut room = [FencePoint::EMPTY; 8];
    let items = [
        at(FenceShape::CircleInclusion { radius_m: 20.0 }, 0.0, 0.0),
        at(FenceShape::CircleInclusion { radius_m: 20.0 }, 0.0, 100.0),
    ];
    let p = plan(&mut room, &items);
    let (zone, d, _) = known(p.distance(Some([0.0, 95.0]), [0.0, 95.0]));
    assert_eq!(zone, ZONE_PLAN_FIRST + 1);
    assert!((d - 15.0).abs() < 0.5);
    let (_, d, _) = known(p.distance(Some([0.0, 50.0]), [0.0, 50.0]));
    assert!(d < 0.0, "between the two: {d}");
}

#[test]
fn the_stop_point_is_judged_and_the_position_kept_for_the_backup() {
    let mut room = [FencePoint::EMPTY; 8];
    let p = plan(&mut room, &square(true, [0.0, 0.0], 50.0));
    let (_, judged, now) = known(p.distance(Some([40.0, 0.0]), [58.0, 0.0]));
    assert!((judged + 8.0).abs() < 0.5, "{judged}");
    assert!((now - 10.0).abs() < 0.5, "{now}");
}

#[test]
fn without_an_origin_or_a_position_the_zones_are_unknown_not_a_permission() {
    let mut room = [FencePoint::EMPTY; 8];
    let mut p = FencePlan::new();
    p.lend(&mut room);
    assert_eq!(p.distance(Some([0.0; 2]), [0.0; 2]), PlanDistance::NoZones);
    p.replace(&square(true, [0.0, 0.0], 50.0)).unwrap();
    assert_eq!(p.distance(Some([0.0; 2]), [0.0; 2]), PlanDistance::Unknown);
    p.place(LAT0, LON0);
    assert_eq!(p.distance(None, [0.0; 2]), PlanDistance::Unknown);
    assert_eq!(
        p.distance(Some([f32::NAN, 0.0]), [0.0; 2]),
        PlanDistance::Unknown
    );
    p.place(0, 0);
    assert_eq!(p.distance(Some([0.0; 2]), [0.0; 2]), PlanDistance::Unknown);
}

#[test]
fn a_broken_polygon_or_too_many_items_leave_the_plan_in_force() {
    let mut room = [FencePoint::EMPTY; 5];
    let mut p = FencePlan::new();
    p.lend(&mut room);
    let sq = square(true, [0.0, 0.0], 50.0);
    p.replace(&sq).unwrap();
    assert_eq!(
        p.replace(&sq[..3]),
        Err(PlanError::Malformed { index: 3 }),
        "a four-vertex polygon cut at three"
    );
    let mut mixed = sq;
    mixed[2].shape = FenceShape::PolygonExclusion { vertices: 4 };
    assert_eq!(p.replace(&mixed), Err(PlanError::Malformed { index: 2 }));
    let six = [sq[0]; 6];
    assert_eq!(p.replace(&six), Err(PlanError::TooManyItems));
    assert_eq!(p.len(), 4);
    p.place(LAT0, LON0);
    assert!(matches!(
        p.distance(Some([0.0; 2]), [0.0; 2]),
        PlanDistance::Known { .. }
    ));
    assert_eq!(p.replace(&[]), Ok(()));
    assert_eq!(p.distance(Some([0.0; 2]), [0.0; 2]), PlanDistance::NoZones);
}

#[test]
fn a_return_point_alone_is_no_zone() {
    let mut room = [FencePoint::EMPTY; 2];
    let p = plan(
        &mut room,
        &[at(FenceShape::ReturnPoint { alt_m: 10.0 }, 0.0, 0.0)],
    );
    assert!(!p.has_zones());
    assert_eq!(p.distance(Some([0.0; 2]), [0.0; 2]), PlanDistance::NoZones);
}

#[test]
fn a_degenerate_polygon_does_not_panic() {
    let mut room = [FencePoint::EMPTY; 4];
    let shape = FenceShape::PolygonInclusion { vertices: 3 };
    let p = plan(&mut room, &[at(shape, 0.0, 0.0); 3]);
    let (_, d, _) = known(p.distance(Some([3.0, 4.0]), [3.0, 4.0]));
    assert!(d.is_finite() && d < 0.0, "{d}");
}
