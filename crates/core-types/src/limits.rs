// SPDX-License-Identifier: GPL-3.0-or-later
//! Compile-time size limits.
//!
//! Since dynamic memory allocation after init is forbidden (ADR-0003), every
//! collection must have an upper bound. These limits are kept in one place
//! so that the F405 RAM budget can be reasoned about by looking at a single file.
//!
//! Raising the limits directly affects the RAM budget and the size gate measures it in every
//! PR; so raising one is a budget decision, not a convenience decision.

/// Number of IMUs that can be read at the same time.
///
/// Tier 0 uses a single IMU; the limit is 3 because Tier 1 does multi-IMU voting
/// and the same type definition is used in both profiles (only the number of
/// filled elements changes).
pub const MAX_IMU: usize = 3;

/// Number of magnetometers (typically one on the board, one in the GNSS module).
pub const MAX_MAG: usize = 2;

/// Number of barometers.
pub const MAX_BARO: usize = 2;

/// Number of GNSS receivers (dual placement for RTK heading).
pub const MAX_GNSS: usize = 2;

/// Number of range sensors (lidar, sonar).
pub const MAX_RANGE: usize = 2;

/// Number of motor outputs. 12: enough for octocopter + coaxial layouts.
pub const MAX_MOTORS: usize = 12;

/// Number of servo outputs. 8 is enough for fixed-wing (aileron/elevator/rudder/flap) and VTOL
/// tilt mechanisms.
pub const MAX_SERVOS: usize = 8;

/// Total actuator channels.
pub const MAX_ACTUATORS: usize = MAX_MOTORS + MAX_SERVOS;

/// Number of RC channels (SBUS 16 + 2 digital; CRSF 16).
pub const MAX_RC_CHANNELS: usize = 18;

/// Number of events that can be produced in one `step()` call.
///
/// If events overflow, the oldest is not dropped, **the counter is incremented**: an event
/// silently disappearing is the worst scenario in accident analysis (see
/// [`crate::event::EventQueue`]).
pub const MAX_EVENTS_PER_STEP: usize = 8;

/// Number of parameter changes that can be processed in one `step()` call.
pub const MAX_PARAM_UPDATES_PER_STEP: usize = 4;

/// Number of commands that can be processed in one `step()` call.
pub const MAX_COMMANDS_PER_STEP: usize = 4;

/// Upper limit on the number of vertices of the geofence polygon (Tier 0).
///
/// Since SHT-İHA wants the geofence to actually prevent a breach, not only warn,
/// this limit is the real capacity of the compliance module and is declared
/// in the board documentation.
pub const MAX_GEOFENCE_VERTICES: usize = 32;

/// Number of geofence zones defined at the same time (inclusion + exclusion zones).
pub const MAX_GEOFENCE_ZONES: usize = 8;

/// Upper limit on the number of mission items, Tier 0.
pub const MAX_MISSION_ITEMS: usize = 64;
