// SPDX-License-Identifier: BSD-3-Clause
//! Lookup in the world magnetic model tables: bilinear interpolation of
//! the four grid corners around a position (ADR-0041 part 4). E1 uses it
//! to time the lookup and to keep the tables in the image; E4 checks it
//! against the model's published test values.

use super::magtable::{
    DECLINATION, INCLINATION, LAT_MIN_DEG, LAT_N, LON_MIN_DEG, LON_N, STEP_DEG, STRENGTH, Table,
};

/// The model's field at one position.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MagField {
    /// Declination, rad (east of true north positive).
    pub declination_rad: f32,
    /// Inclination, rad (down positive).
    pub inclination_rad: f32,
    /// Strength, gauss.
    pub strength_ga: f32,
}

/// Cell index and fraction along one axis, from a 1e-7 degree coordinate.
fn cell(coord_1e7: i32, min_deg: i32, cells: usize) -> (usize, f32) {
    let step = i64::from(STEP_DEG) * 10_000_000;
    let span = step * i64::try_from(cells).unwrap_or(0);
    let off = (i64::from(coord_1e7) - i64::from(min_deg) * 10_000_000).clamp(0, span);
    let i = (off / step).min(i64::try_from(cells).unwrap_or(1) - 1);
    let rest = i32::try_from(off - i * step).unwrap_or(0);
    let frac = rest as f32 / step as f32;
    (usize::try_from(i).unwrap_or(0), frac)
}

fn at(t: &Table, i: usize, j: usize) -> f32 {
    f32::from(t.get(i).and_then(|r| r.get(j)).copied().unwrap_or(0))
}

fn bilinear(t: &Table, i: usize, j: usize, fi: f32, fj: f32) -> f32 {
    let a = at(t, i, j) + (at(t, i, j + 1) - at(t, i, j)) * fj;
    let b = at(t, i + 1, j) + (at(t, i + 1, j + 1) - at(t, i + 1, j)) * fj;
    a + (b - a) * fi
}

/// The field at a latitude and longitude (1e-7 degrees); outside the
/// grid the nearest edge is used.
#[must_use]
pub fn lookup(lat_1e7: i32, lon_1e7: i32) -> MagField {
    let (i, fi) = cell(lat_1e7, LAT_MIN_DEG, LAT_N - 1);
    let (j, fj) = cell(lon_1e7, LON_MIN_DEG, LON_N - 1);
    MagField {
        declination_rad: bilinear(&DECLINATION, i, j, fi, fj) * 1e-4,
        inclination_rad: bilinear(&INCLINATION, i, j, fi, fj) * 1e-4,
        strength_ga: bilinear(&STRENGTH, i, j, fi, fj) * 1e-4,
    }
}
