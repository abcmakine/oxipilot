// SPDX-License-Identifier: BSD-3-Clause
//! MAVLink enum values used by the messages (`MAV_SEVERITY`, `MAV_CMD`, ...).
/// `MAV_SEVERITY` values.
pub mod severity {
    /// System is unusable.
    pub const CRITICAL: u8 = 2;
    /// Error.
    pub const ERROR: u8 = 3;
    /// Warning.
    pub const WARNING: u8 = 4;
    /// Normal but significant.
    pub const NOTICE: u8 = 5;
    /// Informational.
    pub const INFO: u8 = 6;
}

/// `MAV_MISSION_RESULT` values.
pub mod mission_result {
    /// Accepted.
    pub const ACCEPTED: u8 = 0;
    /// Generic error.
    pub const ERROR: u8 = 1;
    /// Frame not supported.
    pub const UNSUPPORTED_FRAME: u8 = 2;
    /// Command not supported.
    pub const UNSUPPORTED: u8 = 3;
    /// Too many items.
    pub const NO_SPACE: u8 = 4;
    /// An item is invalid.
    pub const INVALID: u8 = 5;
    /// Not accepted now (e.g. mission is being flown).
    pub const DENIED: u8 = 14;
    /// An item came with a sequence number that was not asked for, or a
    /// download asked for one past the end.
    pub const INVALID_SEQUENCE: u8 = 13;
    /// The transfer was given up (the other side stopped answering).
    pub const OPERATION_CANCELLED: u8 = 15;
}

/// `MAV_MISSION_TYPE` values: which plan a mission-protocol message is about.
pub mod mission_type {
    /// The mission.
    pub const MISSION: u8 = 0;
    /// The fence.
    pub const FENCE: u8 = 1;
    /// The rally points.
    pub const RALLY: u8 = 2;
    /// Every plan (`MISSION_CLEAR_ALL` only).
    pub const ALL: u8 = 255;
}

/// `MAV_FRAME` values used for mission items.
pub mod frame {
    /// Global, altitude above mean sea level (float lat/lon variant).
    pub const GLOBAL: u8 = 0;
    /// `MAV_FRAME_MISSION`: an item that is not a point (a `DO_` command).
    pub const MISSION: u8 = 2;
    /// Global, altitude above mean sea level, integer lat/lon.
    pub const GLOBAL_INT: u8 = 5;
    /// Global, altitude relative to home (float lat/lon variant).
    pub const GLOBAL_RELATIVE_ALT: u8 = 3;
    /// Global, altitude relative to home, integer lat/lon.
    pub const GLOBAL_RELATIVE_ALT_INT: u8 = 6;
}

/// `MAV_PARAM_TYPE` values used by Oxipilot. Integers are sent C-cast into
/// the float field (the value, not its bits).
pub mod param_type {
    /// 32-bit signed integer.
    pub const INT32: u8 = 6;
    /// 32-bit float.
    pub const REAL32: u8 = 9;
}

/// `MAV_CMD` values.
pub mod cmd {
    /// NAV_RETURN_TO_LAUNCH.
    pub const NAV_RETURN_TO_LAUNCH: u16 = 20;
    /// NAV_LAND.
    pub const NAV_LAND: u16 = 21;
    /// NAV_TAKEOFF.
    pub const NAV_TAKEOFF: u16 = 22;
    /// DO_SET_MODE (param1 base_mode, param2 custom_mode).
    pub const DO_SET_MODE: u16 = 176;
    /// `MAV_CMD_DO_CHANGE_SPEED` (param1 `SPEED_TYPE`, param2 the speed,
    /// -1 no change; param3 throttle).
    pub const DO_CHANGE_SPEED: u16 = 178;
    /// `MAV_CMD_DO_CHANGE_ALTITUDE` (param1 the height, param2 its
    /// `MAV_FRAME`).
    pub const DO_CHANGE_ALTITUDE: u16 = 186;
    /// `MAV_CMD_DO_REPOSITION` (param1 ground speed, param2
    /// `MAV_DO_REPOSITION_FLAGS`, param4 yaw, x/y/z the point).
    pub const DO_REPOSITION: u16 = 192;
    /// `MAV_CMD_NAV_WAYPOINT`.
    pub const NAV_WAYPOINT: u16 = 16;
    /// `MAV_CMD_PREFLIGHT_CALIBRATION` (param1 1: gyro).
    pub const PREFLIGHT_CALIBRATION: u16 = 241;
    /// `MAV_CMD_PREFLIGHT_STORAGE` (param1 1: write parameters).
    pub const PREFLIGHT_STORAGE: u16 = 245;
    /// `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN` (param1 3: stay in bootloader).
    pub const PREFLIGHT_REBOOT_SHUTDOWN: u16 = 246;
    /// `MAV_CMD_MISSION_START` (param1: first item).
    pub const MISSION_START: u16 = 300;
    /// `MAV_CMD_REQUEST_MESSAGE`: param1 the message id to send once.
    pub const REQUEST_MESSAGE: u16 = 512;
    /// `MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES`: send AUTOPILOT_VERSION.
    pub const REQUEST_AUTOPILOT_CAPABILITIES: u16 = 520;
    /// COMPONENT_ARM_DISARM (param1: 1 arm, 0 disarm).
    pub const COMPONENT_ARM_DISARM: u16 = 400;
    /// `MAV_CMD_LOGGING_START`: start (Oxipilot: restart, header first)
    /// the LOGGING_DATA stream.
    pub const LOGGING_START: u16 = 2510;
    /// `MAV_CMD_LOGGING_STOP`: stop the LOGGING_DATA stream.
    pub const LOGGING_STOP: u16 = 2511;
    /// Oxipilot's thrust hop, in the user range (`MAV_CMD_USER_3`, next to
    /// the board's beep 31010 and ESC identification 31011): param1 the
    /// level motor command it ramps to, `(0, 1]`; param2 the ramp time, s;
    /// param3 the hold time, s. No standard command has an open-loop
    /// thrust form (`NAV_TAKEOFF` is a height).
    pub const THRUST_HOP: u16 = 31012;
    /// `MAV_CMD_NAV_FENCE_RETURN_POINT` (fence plan): where to go on a
    /// breach.
    pub const NAV_FENCE_RETURN_POINT: u16 = 5000;
    /// `MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION` (param1: vertex count).
    pub const NAV_FENCE_POLYGON_VERTEX_INCLUSION: u16 = 5001;
    /// `MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION` (param1: vertex count).
    pub const NAV_FENCE_POLYGON_VERTEX_EXCLUSION: u16 = 5002;
    /// `MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION` (param1: radius, m).
    pub const NAV_FENCE_CIRCLE_INCLUSION: u16 = 5003;
    /// `MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION` (param1: radius, m).
    pub const NAV_FENCE_CIRCLE_EXCLUSION: u16 = 5004;
    /// `MAV_CMD_NAV_RALLY_POINT` (rally plan).
    pub const NAV_RALLY_POINT: u16 = 5100;
}

/// `MAV_RESULT` values.
pub mod result {
    /// Accepted.
    pub const ACCEPTED: u8 = 0;
    /// Cannot be applied now.
    pub const TEMPORARILY_REJECTED: u8 = 1;
    /// Denied.
    pub const DENIED: u8 = 2;
    /// Accepted but could not be done.
    pub const FAILED: u8 = 4;
    /// Not supported.
    pub const UNSUPPORTED: u8 = 3;
}

/// `MAV_MODE_FLAG` bits.
pub mod mode_flag {
    /// The custom mode (custom_mode) is valid.
    pub const CUSTOM_MODE_ENABLED: u8 = 1;
    /// Hardware in the loop is on (`SYS_HITL` 1, ADR-0055).
    pub const HIL_ENABLED: u8 = 32;
    /// Motors armed.
    pub const SAFETY_ARMED: u8 = 128;
}

/// `MAV_STATE` values.
pub mod state {
    /// Can be armed, standing by.
    pub const STANDBY: u8 = 3;
    /// In flight / armed.
    pub const ACTIVE: u8 = 4;
    /// Failsafe.
    pub const CRITICAL: u8 = 5;
}

/// Oxipilot's `custom_mode` mapping: the flight mode order (the same as the
/// tags in the log schema). These constants are a contract with the ground
/// station.
pub mod custom_mode {
    /// Disarmed.
    pub const DISARMED: u32 = 0;
    /// Manual.
    pub const MANUAL: u32 = 1;
    /// Stabilize.
    pub const STABILIZE: u32 = 2;
    /// AltHold.
    pub const ALT_HOLD: u32 = 3;
    /// PositionHold.
    pub const POSITION_HOLD: u32 = 4;
    /// Mission.
    pub const MISSION: u32 = 5;
    /// ReturnToLaunch.
    pub const RETURN_TO_LAUNCH: u32 = 6;
    /// Land.
    pub const LAND: u32 = 7;
    /// SafetyOverride (failsafe).
    pub const SAFETY_OVERRIDE: u32 = 8;
    /// Hold: loiter at a point (PX4's AUTO_LOITER).
    pub const HOLD: u32 = 9;
    /// Takeoff: climb to the take-off height, then Hold (PX4's
    /// AUTO_TAKEOFF).
    pub const TAKEOFF: u32 = 10;
}
