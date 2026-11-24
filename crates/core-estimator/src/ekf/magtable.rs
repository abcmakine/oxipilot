// SPDX-License-Identifier: BSD-3-Clause
//! World magnetic model tables: **placeholder values** of the final shape
//! and size (ADR-0041 part 4 and part 8, decision 5), so that flash is
//! measured with them. Package E4 replaces this file with the output of
//! `tools/magtable` (the public WMM coefficients); until then the values
//! are a smooth made-up pattern and must not be used for navigation.
//!
//! Grid: latitude -90..=90 and longitude -180..=180 degrees, 10 degree
//! spacing (19 x 37), EKF2's layout. Units (DL92): declination and
//! inclination in 1e-4 rad, strength in 1e-4 gauss, all `i16`.
//! Three tables of 19 x 37 x 2 bytes: 4218 bytes.

/// Number of latitude rows.
pub const LAT_N: usize = 19;
/// Number of longitude columns.
pub const LON_N: usize = 37;
/// Grid spacing, degrees.
pub const STEP_DEG: i32 = 10;
/// Latitude of row 0, degrees.
pub const LAT_MIN_DEG: i32 = -90;
/// Longitude of column 0, degrees.
pub const LON_MIN_DEG: i32 = -180;

/// One table.
pub type Table = [[i16; LON_N]; LAT_N];

// The indices are below 37 and every value is within +-16 000.
#[allow(clippy::cast_possible_truncation)]
const fn placeholder(kind: i32) -> Table {
    let mut t = [[0i16; LON_N]; LAT_N];
    let mut i = 0;
    while i < LAT_N {
        let mut j = 0;
        while j < LON_N {
            let (a, b) = (i as i32, j as i32);
            let v = match kind {
                0 => ((a * 7 + b * 13) % 61 - 30) * 100,
                1 => (a - 9) * 1600 + (b % 5) * 10,
                _ => 2500 + a * 100 + b * 3,
            };
            t[i][j] = v as i16;
            j += 1;
        }
        i += 1;
    }
    t
}

/// Declination, 1e-4 rad (placeholder).
pub static DECLINATION: Table = placeholder(0);
/// Inclination, 1e-4 rad (placeholder).
pub static INCLINATION: Table = placeholder(1);
/// Field strength, 1e-4 gauss (placeholder).
pub static STRENGTH: Table = placeholder(2);
