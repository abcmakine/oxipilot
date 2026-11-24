// SPDX-License-Identifier: BSD-3-Clause
//! World magnetic model table generator (ADR-0041 package E4).
//!
//! Reads the public WMM coefficient file (`data/WMM.COF`), evaluates the
//! spherical-harmonic model itself (no web calculator, no other project's
//! table), and writes `crates/core-estimator/src/magmodel/table.rs`: the
//! declination, inclination and total field strength on a latitude and
//! longitude grid as 16-bit integer constants.
//!
//! The model is the one the publisher's technical report describes
//! ("The US/UK World Magnetic Model for 2025-2030"): the geodetic position
//! on the WGS84 ellipsoid is turned into a geocentric one, the field is
//! summed over Schmidt semi-normalised associated Legendre functions up to
//! degree 12 at the reference radius 6371.2 km, and the result is rotated
//! back into the geodetic frame. `f64` is used throughout: this is a host
//! tool, the core never sees it.

use std::fmt::Write as _;

/// Highest degree of the model.
pub const N_MAX: usize = 12;
/// The model's reference radius (geomagnetic reference sphere), km.
pub const A_REF_KM: f64 = 6371.2;
/// WGS84 semi-major axis, km.
const WGS84_A_KM: f64 = 6378.137;
/// WGS84 flattening.
const WGS84_F: f64 = 1.0 / 298.257_223_563;

/// The grid EKF2 uses (read from PX4 as numbers only): 10 degrees,
/// latitude -90..=90, longitude -180..=180, 19 x 37 points.
pub const STEP_DEG: i32 = 10;
/// The date the committed table is evaluated at: the middle of WMM2025's
/// validity (2025.0 to the end of 2029), so that the secular change it
/// leaves out is smallest over the model's life.
pub const TABLE_YEAR: f64 = 2027.5;
/// The day the model expires, as the publisher states it.
pub const EXPIRES: &str = "2029-12-31";

/// The coefficients of one model.
#[derive(Debug, Clone)]
pub struct Model {
    /// Epoch, decimal year.
    pub epoch: f64,
    /// Model name as the file's header gives it (`WMM-2025`).
    pub name: String,
    /// Release date as the file's header gives it.
    pub release: String,
    g: [[f64; N_MAX + 1]; N_MAX + 1],
    h: [[f64; N_MAX + 1]; N_MAX + 1],
    g_dot: [[f64; N_MAX + 1]; N_MAX + 1],
    h_dot: [[f64; N_MAX + 1]; N_MAX + 1],
}

/// The field at one point.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Field {
    /// North component, nT.
    pub x_nt: f64,
    /// East component, nT.
    pub y_nt: f64,
    /// Down component, nT.
    pub z_nt: f64,
    /// Horizontal intensity, nT.
    pub h_nt: f64,
    /// Total intensity, nT.
    pub f_nt: f64,
    /// Declination, degrees east of true north.
    pub decl_deg: f64,
    /// Inclination, degrees, positive down.
    pub incl_deg: f64,
}

impl Model {
    /// Parses a coefficient file: a header line (epoch, model name, release
    /// date), then one row per degree and order (`n m g h g_dot h_dot`),
    /// ended by a line of nines. Every `(n, m)` up to degree 12 must be
    /// present exactly once.
    pub fn parse(text: &str) -> Result<Self, String> {
        let mut lines = text.lines().map(str::trim).filter(|l| !l.is_empty());
        let header = lines.next().ok_or("empty file")?;
        let mut head = header.split_whitespace();
        let epoch: f64 = head
            .next()
            .and_then(|s| s.parse().ok())
            .ok_or("header: no epoch")?;
        let name = head.next().ok_or("header: no model name")?.to_string();
        let release = head.next().unwrap_or("").to_string();
        let zero = [[0.0; N_MAX + 1]; N_MAX + 1];
        let mut m = Self {
            epoch,
            name,
            release,
            g: zero,
            h: zero,
            g_dot: zero,
            h_dot: zero,
        };
        let mut seen = [[false; N_MAX + 1]; N_MAX + 1];
        for line in lines {
            if line.starts_with("9999") {
                break;
            }
            let f: Vec<&str> = line.split_whitespace().collect();
            if f.len() != 6 {
                return Err(format!("row with {} fields: {line}", f.len()));
            }
            let n: usize = f[0].parse().map_err(|_| format!("bad degree: {line}"))?;
            let o: usize = f[1].parse().map_err(|_| format!("bad order: {line}"))?;
            if n == 0 || n > N_MAX || o > n {
                return Err(format!("degree/order out of range: {line}"));
            }
            if seen[n][o] {
                return Err(format!("duplicate row: {line}"));
            }
            seen[n][o] = true;
            let v: Result<Vec<f64>, _> = f[2..].iter().map(|s| s.parse::<f64>()).collect();
            let v = v.map_err(|_| format!("bad coefficient: {line}"))?;
            m.g[n][o] = v[0];
            m.h[n][o] = v[1];
            m.g_dot[n][o] = v[2];
            m.h_dot[n][o] = v[3];
        }
        for (n, row) in seen.iter().enumerate().skip(1) {
            if row.iter().take(n + 1).any(|s| !s) {
                return Err(format!("degree {n} incomplete"));
            }
        }
        Ok(m)
    }

    /// The field at a geodetic latitude and longitude (degrees), a height
    /// above the WGS84 ellipsoid (km) and a decimal year.
    pub fn field(&self, lat_deg: f64, lon_deg: f64, height_km: f64, year: f64) -> Field {
        // At a geographic pole the east component's 1/cos(latitude) has a
        // finite limit; it is taken along the given meridian by staying a
        // hair off the pole.
        let lat = lat_deg.clamp(-89.999_999, 89.999_999).to_radians();
        let lon = lon_deg.to_radians();
        let dt = year - self.epoch;

        // Geodetic to geocentric (spherical) coordinates.
        let e2 = WGS84_F * (2.0 - WGS84_F);
        let (sin_lat, cos_lat) = lat.sin_cos();
        let rc = WGS84_A_KM / (1.0 - e2 * sin_lat * sin_lat).sqrt();
        let p = (rc + height_km) * cos_lat;
        let z = (rc * (1.0 - e2) + height_km) * sin_lat;
        let r = p.hypot(z);
        let lat_c = (z / r).asin();

        let (x, s) = lat_c.sin_cos();
        let (pnm, dpnm) = schmidt_legendre(x, s);

        let mut xp = 0.0;
        let mut yp = 0.0;
        let mut zp = 0.0;
        let ratio = A_REF_KM / r;
        let mut rn = ratio * ratio; // (a/r)^(n+2) for n = 0
        for n in 1..=N_MAX {
            rn *= ratio;
            let nf = n as f64;
            for o in 0..=n {
                let g = self.g[n][o] + dt * self.g_dot[n][o];
                let h = self.h[n][o] + dt * self.h_dot[n][o];
                let (sin_ml, cos_ml) = (o as f64 * lon).sin_cos();
                let gc = g * cos_ml + h * sin_ml;
                // X' = -sum(dP/d(latitude)) = sum(dP/d(colatitude)).
                xp += rn * gc * dpnm[n][o];
                yp += rn * (o as f64) * (g * sin_ml - h * cos_ml) * pnm[n][o];
                zp -= (nf + 1.0) * rn * gc * pnm[n][o];
            }
        }
        yp /= s;

        let psi = lat_c - lat;
        let (sin_psi, cos_psi) = psi.sin_cos();
        let x_nt = xp * cos_psi - zp * sin_psi;
        let z_nt = xp * sin_psi + zp * cos_psi;
        let y_nt = yp;
        let h_nt = x_nt.hypot(y_nt);
        Field {
            x_nt,
            y_nt,
            z_nt,
            h_nt,
            f_nt: h_nt.hypot(z_nt),
            decl_deg: y_nt.atan2(x_nt).to_degrees(),
            incl_deg: z_nt.atan2(h_nt).to_degrees(),
        }
    }
}

/// Schmidt semi-normalised associated Legendre functions `P[n][m]` of
/// `x = sin(geocentric latitude)` and their derivatives with respect to the
/// colatitude, `s = cos(latitude)`. The Gauss-normalised recursion is run
/// first (no division by `s`, so it is exact at the poles) and each term is
/// scaled to Schmidt's normalisation afterwards.
fn schmidt_legendre(
    x: f64,
    s: f64,
) -> ([[f64; N_MAX + 1]; N_MAX + 1], [[f64; N_MAX + 1]; N_MAX + 1]) {
    let mut p = [[0.0; N_MAX + 1]; N_MAX + 1];
    let mut dp = [[0.0; N_MAX + 1]; N_MAX + 1];
    p[0][0] = 1.0;
    for n in 1..=N_MAX {
        for m in 0..=n {
            if n == m {
                p[n][m] = s * p[n - 1][m - 1];
                dp[n][m] = s * dp[n - 1][m - 1] + x * p[n - 1][m - 1];
            } else if n == 1 {
                p[n][m] = x * p[n - 1][m];
                dp[n][m] = x * dp[n - 1][m] - s * p[n - 1][m];
            } else {
                let (nf, mf) = (n as f64, m as f64);
                let k = if n - 1 > m {
                    ((nf - 1.0) * (nf - 1.0) - mf * mf) / ((2.0 * nf - 1.0) * (2.0 * nf - 3.0))
                } else {
                    0.0
                };
                let p2 = if n >= 2 { p[n - 2][m] } else { 0.0 };
                let dp2 = if n >= 2 { dp[n - 2][m] } else { 0.0 };
                p[n][m] = x * p[n - 1][m] - k * p2;
                dp[n][m] = x * dp[n - 1][m] - s * p[n - 1][m] - k * dp2;
            }
        }
    }
    // Gauss to Schmidt: S(n,0) = S(n-1,0) (2n-1)/n,
    // S(n,m) = S(n,m-1) sqrt((n-m+1)(δ(m,1)+1)/(n+m)).
    let mut f = [[0.0; N_MAX + 1]; N_MAX + 1];
    f[0][0] = 1.0;
    for n in 1..=N_MAX {
        let nf = n as f64;
        f[n][0] = f[n - 1][0] * (2.0 * nf - 1.0) / nf;
        for m in 1..=n {
            let mf = m as f64;
            let j = if m == 1 { 2.0 } else { 1.0 };
            f[n][m] = f[n][m - 1] * ((nf - mf + 1.0) * j / (nf + mf)).sqrt();
        }
    }
    for n in 0..=N_MAX {
        for m in 0..=n {
            p[n][m] *= f[n][m];
            dp[n][m] *= f[n][m];
        }
    }
    (p, dp)
}

/// One table of the grid, row-major: latitude rows from -90, longitude
/// columns from -180.
pub type Grid = Vec<Vec<i16>>;

/// The three tables at a given step (degrees).
#[derive(Debug, Clone, PartialEq)]
pub struct Tables {
    /// Grid step, degrees.
    pub step_deg: i32,
    /// Declination, 0.01 degree.
    pub decl_cdeg: Grid,
    /// Inclination, 0.01 degree.
    pub incl_cdeg: Grid,
    /// Total intensity, 10 nT.
    pub strength_10nt: Grid,
}

fn quantise(v: f64) -> i16 {
    let r = v.round().clamp(f64::from(i16::MIN), f64::from(i16::MAX));
    #[allow(clippy::cast_possible_truncation, reason = "clamped to the i16 range")]
    let q = r as i16;
    q
}

/// Evaluates the model on the grid at height 0 on the ellipsoid.
pub fn tables(model: &Model, step_deg: i32, year: f64) -> Tables {
    let rows = 180 / step_deg + 1;
    let cols = 360 / step_deg + 1;
    let mut t = Tables {
        step_deg,
        decl_cdeg: Vec::new(),
        incl_cdeg: Vec::new(),
        strength_10nt: Vec::new(),
    };
    for i in 0..rows {
        let lat = f64::from(-90 + i * step_deg);
        let (mut d, mut inc, mut f) = (Vec::new(), Vec::new(), Vec::new());
        for j in 0..cols {
            // The last column is the first one again (180 = -180), so the
            // date line has one value.
            let lon = f64::from(-180 + (j % (cols - 1)) * step_deg);
            let b = model.field(lat, lon, 0.0, year);
            d.push(quantise(b.decl_deg * 100.0));
            inc.push(quantise(b.incl_deg * 100.0));
            f.push(quantise(b.f_nt / 10.0));
        }
        t.decl_cdeg.push(d);
        t.incl_cdeg.push(inc);
        t.strength_10nt.push(f);
    }
    t
}

/// Bilinear interpolation of the tables, the core's algorithm in `f64`
/// (declination corners unwrapped around the first one). Returns
/// (declination deg, inclination deg, strength nT).
pub fn interpolate(t: &Tables, lat_deg: f64, lon_deg: f64) -> (f64, f64, f64) {
    let step = f64::from(t.step_deg);
    let rows = t.decl_cdeg.len();
    let cols = t.decl_cdeg[0].len();
    let fi = ((lat_deg + 90.0) / step).clamp(0.0, (rows - 1) as f64);
    let fj = ((lon_deg + 180.0) / step).clamp(0.0, (cols - 1) as f64);
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "clamped to the grid"
    )]
    let (i, j) = ((fi as usize).min(rows - 2), (fj as usize).min(cols - 2));
    let (a, b) = (fi - i as f64, fj - j as f64);
    let bil = |g: &Grid, unwrap: bool| {
        let c00 = f64::from(g[i][j]);
        let fix = |v: i16| {
            let v = f64::from(v);
            if !unwrap {
                v
            } else if v - c00 > 18000.0 {
                v - 36000.0
            } else if v - c00 < -18000.0 {
                v + 36000.0
            } else {
                v
            }
        };
        let (c01, c10, c11) = (fix(g[i][j + 1]), fix(g[i + 1][j]), fix(g[i + 1][j + 1]));
        (c00 * (1.0 - b) + c01 * b) * (1.0 - a) + (c10 * (1.0 - b) + c11 * b) * a
    };
    let mut d = bil(&t.decl_cdeg, true) / 100.0;
    if d > 180.0 {
        d -= 360.0;
    } else if d < -180.0 {
        d += 360.0;
    }
    (
        d,
        bil(&t.incl_cdeg, false) / 100.0,
        bil(&t.strength_10nt, false) * 10.0,
    )
}

/// Worst interpolation errors of a table against the model itself on a
/// 1-degree grid: (declination deg for |lat| <= 50, declination deg for
/// |lat| <= 60, inclination deg, strength nT), the last two over all
/// latitudes.
pub fn worst_error(model: &Model, t: &Tables, year: f64) -> (f64, f64, f64, f64) {
    let (mut d50, mut d60, mut inc, mut f) = (0.0_f64, 0.0_f64, 0.0_f64, 0.0_f64);
    for lat in -90_i32..=90 {
        for lon in -180..180 {
            let (latf, lonf) = (f64::from(lat), f64::from(lon));
            let b = model.field(latf, lonf, 0.0, year);
            let (dd, ii, ff) = interpolate(t, latf, lonf);
            let mut e = (dd - b.decl_deg).abs();
            if e > 180.0 {
                e = 360.0 - e;
            }
            if lat.abs() <= 50 {
                d50 = d50.max(e);
            }
            if lat.abs() <= 60 {
                d60 = d60.max(e);
            }
            inc = inc.max((ii - b.incl_deg).abs());
            f = f.max((ff - b.f_nt).abs());
        }
    }
    (d50, d60, inc, f)
}

fn write_grid(out: &mut String, doc: &str, name: &str, g: &Grid) {
    let _ = writeln!(out, "/// {doc}");
    let _ = writeln!(out, "#[rustfmt::skip]");
    let _ = writeln!(out, "pub static {name}: [[i16; COLS]; ROWS] = [");
    for row in g {
        out.push_str("    [");
        for (k, v) in row.iter().enumerate() {
            if k > 0 {
                out.push(',');
            }
            let _ = write!(out, "{v:>6}");
        }
        out.push_str("],\n");
    }
    out.push_str("];\n");
}

/// The generated Rust source of `magmodel/table.rs`.
pub fn render(model: &Model, t: &Tables, year: f64) -> String {
    let rows = t.decl_cdeg.len();
    let cols = t.decl_cdeg[0].len();
    let mut out = String::new();
    out.push_str("// SPDX-License-Identifier: BSD-3-Clause\n");
    out.push_str("//! World magnetic model table. Generated by `tools/magtable`; do not edit\n");
    out.push_str("//! by hand (`cargo run -p magtable -- --write`).\n");
    out.push_str("//!\n");
    let _ = writeln!(
        out,
        "//! Model {} (epoch {:.1}, coefficient file of {}), evaluated for {year:.1}",
        model.name, model.epoch, model.release
    );
    out.push_str("//! at height 0 on the WGS84 ellipsoid. The model expires on ");
    out.push_str(EXPIRES);
    out.push_str(".\n");
    out.push_str("//! The values are derived from the World Magnetic Model (NOAA NCEI and the\n");
    out.push_str("//! British Geological Survey), U.S. Government material that its publisher\n");
    out.push_str("//! states is in the public domain and may be used freely by the public\n");
    out.push_str(
        "//! (17 U.S.C. 403 notice). Terms and source: `tools/magtable/data/README.md`.\n\n",
    );
    let _ = writeln!(out, "/// Model name.");
    let _ = writeln!(out, "pub const MODEL: &str = \"{}\";", model.name);
    let _ = writeln!(
        out,
        "/// The decimal year the table was evaluated at, times 10."
    );
    #[allow(clippy::cast_possible_truncation, reason = "a decimal year times 10")]
    let year_x10 = (year * 10.0).round() as i32;
    let _ = writeln!(out, "pub const YEAR_X10: i32 = {year_x10};");
    let _ = writeln!(out, "/// The day the model expires.");
    let _ = writeln!(out, "pub const EXPIRES: &str = \"{EXPIRES}\";");
    let _ = writeln!(out, "/// Grid step, degrees.");
    let _ = writeln!(out, "pub const STEP_DEG: i32 = {};", t.step_deg);
    let _ = writeln!(out, "/// Latitude rows, from -90 degrees.");
    let _ = writeln!(out, "pub const ROWS: usize = {rows};");
    let _ = writeln!(
        out,
        "/// Longitude columns, from -180 degrees (the last is 180 again)."
    );
    let _ = writeln!(out, "pub const COLS: usize = {cols};\n");
    write_grid(
        &mut out,
        "Declination, 0.01 degree, positive east.",
        "DECLINATION_CDEG",
        &t.decl_cdeg,
    );
    out.push('\n');
    write_grid(
        &mut out,
        "Inclination, 0.01 degree, positive down.",
        "INCLINATION_CDEG",
        &t.incl_cdeg,
    );
    out.push('\n');
    write_grid(
        &mut out,
        "Total field strength, 10 nT.",
        "STRENGTH_10NT",
        &t.strength_10nt,
    );
    out
}

/// The committed coefficient file.
pub const COEFFICIENTS: &str = include_str!("../data/WMM.COF");

/// The table as committed: the model of `data/WMM.COF` at [`TABLE_YEAR`]
/// on EKF2's 10-degree grid.
pub fn committed_source() -> Result<String, String> {
    let model = Model::parse(COEFFICIENTS)?;
    let t = tables(&model, STEP_DEG, TABLE_YEAR);
    Ok(render(&model, &t, TABLE_YEAR))
}

#[cfg(test)]
mod tests;
