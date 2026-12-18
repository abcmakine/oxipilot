// SPDX-License-Identifier: BSD-3-Clause
//! The mission protocol's messages.

use crate::{Message, R, W};

msg!(
    /// MISSION_CURRENT (#42): item being flown (extensions omitted).
    MissionCurrent, id = 42, crc = 28, len = 2, {
        /// Sequence number.
        seq: u16,
    }
);

msg!(
    /// MISSION_REQUEST_LIST (#43): ground station asks for the mission.
    MissionRequestList, id = 43, crc = 132, len = 3, {
        /// Target system.
        target_system: u8,
        /// Target component.
        target_component: u8,
        /// `MAV_MISSION_TYPE` (extension; 0 = mission).
        mission_type: u8,
    }
);

msg!(
    /// MISSION_COUNT (#44): number of items (start of upload or download).
    MissionCount, id = 44, crc = 221, len = 5, {
        /// Number of items.
        count: u16,
        /// Target system.
        target_system: u8,
        /// Target component.
        target_component: u8,
        /// `MAV_MISSION_TYPE` (extension).
        mission_type: u8,
    }
);

msg!(
    /// MISSION_CLEAR_ALL (#45).
    MissionClearAll, id = 45, crc = 232, len = 3, {
        /// Target system.
        target_system: u8,
        /// Target component.
        target_component: u8,
        /// `MAV_MISSION_TYPE` (extension).
        mission_type: u8,
    }
);

msg!(
    /// MISSION_ACK (#47): end of a transfer, with `MAV_MISSION_RESULT`.
    MissionAck, id = 47, crc = 153, len = 4, {
        /// Target system.
        target_system: u8,
        /// Target component.
        target_component: u8,
        /// `MAV_MISSION_RESULT` ([`mission_result`]).
        result: u8,
        /// `MAV_MISSION_TYPE` (extension).
        mission_type: u8,
    }
);

msg!(
    /// MISSION_REQUEST_INT (#51): request item `seq`.
    MissionRequestInt, id = 51, crc = 196, len = 5, {
        /// Sequence number.
        seq: u16,
        /// Target system.
        target_system: u8,
        /// Target component.
        target_component: u8,
        /// `MAV_MISSION_TYPE` (extension).
        mission_type: u8,
    }
);

msg!(
    /// MISSION_ITEM_INT (#73): one item, positions as 1e-7 degree integers.
    MissionItemInt, id = 73, crc = 38, len = 38, {
        /// Command parameter 1 (waypoint: hold time, s).
        param1: f32,
        /// Command parameter 2 (waypoint: acceptance radius, m).
        param2: f32,
        /// Command parameter 3.
        param3: f32,
        /// Command parameter 4 (yaw).
        param4: f32,
        /// Latitude, 1e-7 degree.
        x: i32,
        /// Longitude, 1e-7 degree.
        y: i32,
        /// Altitude, m (frame dependent).
        z: f32,
        /// Sequence number.
        seq: u16,
        /// `MAV_CMD`.
        command: u16,
        /// Target system.
        target_system: u8,
        /// Target component.
        target_component: u8,
        /// `MAV_FRAME`.
        frame: u8,
        /// Current item flag.
        current: u8,
        /// Continue automatically.
        autocontinue: u8,
        /// `MAV_MISSION_TYPE` (extension).
        mission_type: u8,
    }
);
