// SPDX-License-Identifier: BSD-3-Clause
use super::*;

const RAD_TO_DEG: f32 = 180.0 / PI;

fn deg(lat: f32, lon: f32) -> (f32, f32, f32) {
    let m = lookup_deg(lat, lon);
    (
        m.declination_rad * RAD_TO_DEG,
        m.inclination_rad * RAD_TO_DEG,
        m.strength_gauss * 1e5,
    )
}

/// The publisher's test values for 2027.5 at height 0 (the table's date
/// and height; `tools/magtable/data/WMM2025_TEST_VALUES.txt`): latitude,
/// longitude, declination deg, inclination deg, strength nT. The points
/// lie on the grid, so the only error is the table's rounding (0.005
/// degree, 5 nT) and f32.
const PUBLISHED_2027_5: [(f32, f32, f32, f32, f32); 3] = [
    (80.0, 0.0, 2.59, 83.24, 55253.9),
    (0.0, 120.0, -0.24, -14.65, 41036.9),
    (-80.0, -120.0, 68.49, -71.92, 54474.2),
];

#[test]
fn the_lookup_reproduces_the_publishers_test_values() {
    for (lat, lon, d, i, f) in PUBLISHED_2027_5 {
        let (gd, gi, gf) = deg(lat, lon);
        assert!((gd - d).abs() < 0.011, "{lat} {lon}: D {gd} vs {d}");
        assert!((gi - i).abs() < 0.011, "{lat} {lon}: I {gi} vs {i}");
        assert!((gf - f).abs() < 6.0, "{lat} {lon}: F {gf} vs {f}");
    }
}

#[test]
fn the_integer_and_degree_lookups_agree() {
    let a = lookup(412_000_000, 289_000_000);
    let b = lookup_deg(41.2, 28.9);
    assert!((a.declination_rad - b.declination_rad).abs() < 1e-5);
    assert!((a.strength_gauss - b.strength_gauss).abs() < 1e-6);
}

/// Between grid points the value stays within its four corners
/// (declination away from its wrap).
#[test]
fn a_point_inside_a_cell_lies_between_its_corners() {
    let (d, i, f) = deg(45.0, 15.0);
    let c: [(f32, f32, f32); 4] = [
        deg(40.0, 10.0),
        deg(40.0, 20.0),
        deg(50.0, 10.0),
        deg(50.0, 20.0),
    ];
    let within = |v: f32, k: fn(&(f32, f32, f32)) -> f32| {
        let lo = c.iter().map(k).fold(f32::MAX, f32::min);
        let hi = c.iter().map(k).fold(f32::MIN, f32::max);
        (lo - 1e-3..=hi + 1e-3).contains(&v)
    };
    assert!(within(d, |x| x.0) && within(i, |x| x.1) && within(f, |x| x.2));
}

#[test]
fn the_date_line_is_continuous() {
    for lat in [-75.0, -33.0, 0.0, 21.0, 64.0] {
        let east = lookup(lat_1e7(lat), 1_799_999_999);
        let west = lookup(lat_1e7(lat), -1_799_999_999);
        let edge_e = lookup(lat_1e7(lat), 1_800_000_000);
        let edge_w = lookup(lat_1e7(lat), -1_800_000_000);
        assert_eq!(edge_e, edge_w, "lat {lat}");
        assert!(
            (east.declination_rad - west.declination_rad).abs() < 1e-4,
            "lat {lat}"
        );
        assert!(
            (east.strength_gauss - west.strength_gauss).abs() < 1e-5,
            "lat {lat}"
        );
    }
}

fn lat_1e7(lat: f32) -> i32 {
    #[allow(clippy::cast_possible_truncation, reason = "test latitudes")]
    let v = (lat * 1e7) as i32;
    v
}

#[test]
fn the_poles_give_a_steep_field() {
    for lon in [-180.0, -90.0, 0.0, 45.0, 180.0] {
        let n = lookup_deg(90.0, lon);
        let s = lookup_deg(-90.0, lon);
        assert!(n.is_known() && s.is_known());
        assert!(n.inclination_rad * RAD_TO_DEG > 80.0, "north {lon}: {n:?}");
        assert!(s.inclination_rad * RAD_TO_DEG < -70.0, "south {lon}: {s:?}");
        assert!(n.declination_rad.abs() <= PI && s.declination_rad.abs() <= PI);
    }
    // The extreme integer inputs land on the grid's corners.
    assert!(lookup(900_000_000, 1_800_000_000).is_known());
    assert!(lookup(-900_000_000, -1_800_000_000).is_known());
}

#[test]
fn outside_the_globe_is_neutral() {
    for (lat, lon) in [
        (900_000_001, 0),
        (-900_000_001, 0),
        (0, 1_800_000_001),
        (0, -1_800_000_001),
        (i32::MIN, i32::MIN),
        (i32::MAX, i32::MAX),
    ] {
        let m = lookup(lat, lon);
        assert_eq!(m, MagField::NEUTRAL, "{lat} {lon}");
        assert!(!m.is_known());
    }
}

#[test]
fn a_non_finite_position_is_neutral() {
    for (lat, lon) in [
        (f32::NAN, 0.0),
        (0.0, f32::NAN),
        (f32::INFINITY, 0.0),
        (0.0, f32::NEG_INFINITY),
        (90.5, 0.0),
        (0.0, -180.5),
    ] {
        assert_eq!(lookup_deg(lat, lon), MagField::NEUTRAL, "{lat} {lon}");
    }
}

#[test]
fn every_position_on_a_coarse_sweep_is_known_and_finite() {
    let mut lat = -900_000_000_i32;
    while lat <= 900_000_000 {
        let mut lon = -1_800_000_000_i32;
        while lon <= 1_800_000_000 {
            let m = lookup(lat, lon);
            assert!(m.is_known(), "{lat} {lon}");
            assert!(m.declination_rad.is_finite() && m.inclination_rad.is_finite());
            assert!((0.2..0.7).contains(&m.strength_gauss), "{lat} {lon}: {m:?}");
            lon += 70_000_000;
        }
        lat += 30_000_000;
    }
}
