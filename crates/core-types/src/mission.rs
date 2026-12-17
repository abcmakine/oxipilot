// SPDX-License-Identifier: BSD-3-Clause
//! Mission items as the core sees them.
//!
//! A mission is uploaded as a whole (`Inputs::mission`) and is therefore in
//! the log. Positions are global (`lat_1e7`, `lon_1e7`); heights are above
//! home, like MAVLink `MAV_FRAME_GLOBAL_RELATIVE_ALT`.

/// One mission step.
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum MissionItem {
    /// Climb in place to `alt_m` above home (required first item when the
    /// mission is started on the ground).
    Takeoff {
        /// Height above home, m.
        alt_m: f32,
    },
    /// Fly to a position and optionally wait there.
    Waypoint {
        /// Latitude, 1e-7 degree.
        lat_1e7: i32,
        /// Longitude, 1e-7 degree.
        lon_1e7: i32,
        /// Height above home, m.
        alt_m: f32,
        /// Time to wait after arriving, s.
        hold_s: f32,
        /// Horizontal distance that counts as arrived, m.
        accept_radius_m: f32,
    },
    /// Change the horizontal speed from here on (MAVLink
    /// `DO_CHANGE_SPEED`); done at once, the vehicle stays where it is
    /// going.
    ChangeSpeed {
        /// Ground speed for the items after this one, m/s; not positive
        /// (MAVLink's -1): no change.
        speed_mps: f32,
    },
    /// Land where the vehicle is, then disarm.
    Land,
    /// Return to home and land (the mission ends).
    ReturnToLaunch,
}

/// Why an uploaded mission was refused.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "plain", derive(oxi_plain::Plain))]
pub enum MissionError {
    /// More items than the storage lent to the core holds (its size is
    /// the MCU table's `[plans] mission`, ADR-0057 NP1).
    TooManyItems,
    /// An item has a non-finite or out-of-range value.
    InvalidItem {
        /// Index of the first bad item.
        index: u16,
    },
    /// A mission cannot be replaced while it is being flown.
    Busy,
}
