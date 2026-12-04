// SPDX-License-Identifier: BSD-3-Clause
//! Global <-> local NED conversion shared by the estimator and the mission.
//!
//! Equirectangular projection around a local origin: accurate to well under
//! a metre within a few kilometres, which covers Tier 0 missions. The
//! estimator and the mission sequencer must use the same projection, or a
//! waypoint would land in a different place than the vehicle thinks it is.

use crate::vec::Vec3;

/// WGS-84 equatorial radius, m.
pub const EARTH_RADIUS_M: f32 = 6_378_137.0;
/// Radians per 1e-7 degree.
pub const RAD_PER_1E7DEG: f32 = core::f32::consts::PI / 180.0 * 1e-7;

/// Local NED origin fixed by GNSS.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct LocalOrigin {
    /// Latitude, 1e-7 degree.
    pub lat_1e7: i32,
    /// Longitude, 1e-7 degree.
    pub lon_1e7: i32,
    /// Height above the ellipsoid, mm.
    pub alt_mm: i32,
    /// North metres per 1e-7 degree of latitude.
    pub m_per_lat: f32,
    /// East metres per 1e-7 degree of longitude (`cos(latitude)` included).
    pub m_per_lon: f32,
}

impl LocalOrigin {
    /// Origin at the given global position.
    #[must_use]
    pub fn new(lat_1e7: i32, lon_1e7: i32, alt_mm: i32) -> Self {
        #[allow(
            clippy::cast_precision_loss,
            reason = "latitude in 1e-7 degree; f32 is enough for the angle"
        )]
        let lat_rad = lat_1e7 as f32 * RAD_PER_1E7DEG;
        let m_per_lat = EARTH_RADIUS_M * RAD_PER_1E7DEG;
        Self {
            lat_1e7,
            lon_1e7,
            alt_mm,
            m_per_lat,
            m_per_lon: m_per_lat * libm::cosf(lat_rad),
        }
    }

    /// Global position to local NED. Differences are taken in `i64` (no
    /// overflow) and longitude wraps at ±180°.
    #[must_use]
    #[allow(
        clippy::cast_precision_loss,
        reason = "small differences; f32 is enough"
    )]
    pub fn to_ned(self, lat: i32, lon: i32, alt_mm: i32) -> Vec3 {
        let dlat = i64::from(lat) - i64::from(self.lat_1e7);
        let mut dlon = i64::from(lon) - i64::from(self.lon_1e7);
        if dlon > 1_800_000_000 {
            dlon -= 3_600_000_000;
        } else if dlon < -1_800_000_000 {
            dlon += 3_600_000_000;
        }
        let dalt = i64::from(alt_mm) - i64::from(self.alt_mm);
        Vec3::new(
            dlat as f32 * self.m_per_lat,
            dlon as f32 * self.m_per_lon,
            -(dalt as f32) * 1e-3,
        )
    }

    /// Local NED to global: latitude and longitude in 1e-7 degree and
    /// the height in mm on the origin's height scale, the inverse of
    /// [`Self::to_ned`]. `None` for a point that is not finite. Latitude
    /// is held within ±90°, longitude wraps at ±180°, the height saturates.
    #[must_use]
    #[allow(
        clippy::cast_possible_truncation,
        reason = "rounded f32 to i64 saturates; the sums are clamped to i32"
    )]
    pub fn to_global(self, p: Vec3) -> Option<(i32, i32, i32)> {
        if !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite()) {
            return None;
        }
        let dlat = libm::roundf(p.x / self.m_per_lat) as i64;
        let dlon = if self.m_per_lon > 0.0 {
            libm::roundf(p.y / self.m_per_lon) as i64
        } else {
            0
        };
        let lat = (i64::from(self.lat_1e7) + dlat).clamp(-900_000_000, 900_000_000);
        let mut lon = (i64::from(self.lon_1e7) + dlon) % 3_600_000_000;
        if lon > 1_800_000_000 {
            lon -= 3_600_000_000;
        } else if lon < -1_800_000_000 {
            lon += 3_600_000_000;
        }
        let alt = i64::from(self.alt_mm) - libm::roundf(p.z * 1e3) as i64;
        let alt = alt.clamp(i64::from(i32::MIN), i64::from(i32::MAX));
        Some((
            i32::try_from(lat).unwrap_or(0),
            i32::try_from(lon).unwrap_or(0),
            i32::try_from(alt).unwrap_or(0),
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn one_millidegree_north_is_about_111_m() {
        let o = LocalOrigin::new(410_000_000, 290_000_000, 0);
        let p = o.to_ned(410_010_000, 290_000_000, 0);
        assert!((p.x - 111.32).abs() < 0.1, "{p:?}");
        assert!(p.y.abs() < 1e-3);
    }

    #[test]
    fn east_shrinks_with_latitude_and_up_is_negative_down() {
        let o = LocalOrigin::new(600_000_000, 0, 1000);
        let p = o.to_ned(600_000_000, 10_000, 3000);
        // cos(60°) = 0.5
        assert!((p.y - 55.66).abs() < 0.05, "{p:?}");
        assert!((p.z + 2.0).abs() < 1e-6);
    }

    #[test]
    fn a_local_point_goes_back_to_its_global_point() {
        let o = LocalOrigin::new(410_000_000, 290_000_000, 50_000);
        let p = o.to_ned(410_012_345, 289_993_210, 62_000);
        let (lat, lon, alt) = o.to_global(p).unwrap();
        assert!((lat - 410_012_345).abs() <= 1, "{lat}");
        assert!((lon - 289_993_210).abs() <= 1, "{lon}");
        assert!((alt - 62_000).abs() <= 1, "{alt}");
    }

    #[test]
    fn a_point_that_is_not_a_number_has_no_global_point() {
        let o = LocalOrigin::new(410_000_000, 290_000_000, 0);
        assert_eq!(o.to_global(Vec3::new(f32::NAN, 0.0, 0.0)), None);
    }

    #[test]
    fn longitude_wraps_at_the_antimeridian() {
        let o = LocalOrigin::new(0, 1_799_999_000, 0);
        let p = o.to_ned(0, -1_799_999_000, 0);
        assert!(p.y > 0.0 && p.y < 30.0, "{p:?}");
    }
}
