// SPDX-License-Identifier: GPL-3.0-or-later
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
    fn longitude_wraps_at_the_antimeridian() {
        let o = LocalOrigin::new(0, 1_799_999_000, 0);
        let p = o.to_ned(0, -1_799_999_000, 0);
        assert!(p.y > 0.0 && p.y < 30.0, "{p:?}");
    }
}
