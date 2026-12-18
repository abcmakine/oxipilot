// SPDX-License-Identifier: BSD-3-Clause
//! The mission items of a `mission` event.

use core_types::MissionItem;
use serde::Deserialize;
use sim_sensors::GeoOrigin;

use super::*;

/// A mission item of a `mission` event, as a ground station would upload
/// it; a waypoint is given north and east of the simulation origin and
/// turned into latitude and longitude at the upload.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(tag = "item", rename_all = "snake_case", deny_unknown_fields)]
pub enum MissionEntry {
    /// `MissionItem::Takeoff`: climb in place to `alt_m` above home.
    Takeoff {
        /// Height above home, m.
        alt_m: f32,
    },
    /// `MissionItem::Waypoint`.
    Waypoint {
        /// North of the simulation origin, m.
        north_m: f32,
        /// East of the simulation origin, m.
        east_m: f32,
        /// Height above home, m.
        alt_m: f32,
        /// Wait after arriving, s (default 0).
        #[serde(default)]
        hold_s: f32,
        /// Arrival radius, m (default 0: the core's default).
        #[serde(default)]
        accept_radius_m: f32,
    },
    /// `MissionItem::Land`: land where it is.
    Land,
    /// `MissionItem::ReturnToLaunch`.
    Return,
    /// `MissionItem::ChangeSpeed`: the ground speed from here on, m/s
    /// (not positive: no change).
    ChangeSpeed {
        /// Ground speed, m/s.
        speed_mps: f32,
    },
}

/// Earth radius of the simulated GNSS receiver, m (`sim_sensors`).
const EARTH_RADIUS_M: f32 = 6_378_137.0;

/// The global point `north_m`, `east_m` of the simulation origin, as the
/// simulated receiver would report it (the same spherical conversion).
#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss,
    reason = "offsets within 10 km, as the simulated receiver"
)]
pub(crate) fn ne_to_global(origin: &GeoOrigin, north_m: f32, east_m: f32) -> (i32, i32) {
    let rad_to_1e7deg = 180.0 / core::f32::consts::PI * 1e7;
    let lat0_rad = origin.lat_1e7 as f32 * 1e-7 * core::f32::consts::PI / 180.0;
    let dlat = north_m / EARTH_RADIUS_M * rad_to_1e7deg;
    let dlon = east_m / (EARTH_RADIUS_M * lat0_rad.cos()) * rad_to_1e7deg;
    (
        origin.lat_1e7.saturating_add(dlat.round() as i32),
        origin.lon_1e7.saturating_add(dlon.round() as i32),
    )
}

impl MissionEntry {
    /// The core's item; a waypoint's position as the simulated receiver
    /// would report that point ([`ne_to_global`]).
    pub(super) fn item(self, origin: &GeoOrigin) -> MissionItem {
        match self {
            Self::Takeoff { alt_m } => MissionItem::Takeoff { alt_m },
            Self::Waypoint {
                north_m,
                east_m,
                alt_m,
                hold_s,
                accept_radius_m,
            } => {
                let (lat_1e7, lon_1e7) = ne_to_global(origin, north_m, east_m);
                MissionItem::Waypoint {
                    lat_1e7,
                    lon_1e7,
                    alt_m,
                    hold_s,
                    accept_radius_m,
                }
            }
            Self::Land => MissionItem::Land,
            Self::Return => MissionItem::ReturnToLaunch,
            Self::ChangeSpeed { speed_mps } => MissionItem::ChangeSpeed { speed_mps },
        }
    }

    /// Whether the values are finite and within what a scenario needs
    /// (the core checks the rest at the upload).
    pub(super) fn valid(self) -> bool {
        match self {
            Self::Takeoff { alt_m } => finite_in(alt_m, 0.0, 1000.0),
            Self::Waypoint {
                north_m,
                east_m,
                alt_m,
                hold_s,
                accept_radius_m,
            } => {
                finite_in(north_m, -10_000.0, 10_000.0)
                    && finite_in(east_m, -10_000.0, 10_000.0)
                    && finite_in(alt_m, -1000.0, 1000.0)
                    && finite_in(hold_s, 0.0, 3600.0)
                    && finite_in(accept_radius_m, 0.0, 1000.0)
            }
            Self::ChangeSpeed { speed_mps } => finite_in(speed_mps, -1.0, 100.0),
            Self::Land | Self::Return => true,
        }
    }
}
