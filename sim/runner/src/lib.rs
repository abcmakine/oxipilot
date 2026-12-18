// SPDX-License-Identifier: BSD-3-Clause
//! SITL runner.
//!
//! Physics, the vehicle model, the sensor models and the core run in **lockstep**: at each
//! step the sensors are sampled, `Autopilot::step()` is called, and the resulting motor
//! commands go to the vehicle model and from there to the physics. Real time is not awaited;
//! the simulation advances as fast as the processor allows (accelerated time).
//! This is a direct payoff of ADR-0003's "time is an argument" rule.
//!
//! The conversion between simulation types (`sim-*`) and core types
//! (`core-types`) is done in this crate.
//!
//! For now physics and control run at the same rate (1:1). Physics sub-steps
//! (e.g. 4 kHz physics / 1 kHz control) will be added when needed.
//!
//! If [`Sim::set_log`] is given, the input and output of every step are written in the input-complete log
//! schema (`oxi-log`, ADR-0006); the `replay` tool re-runs this log in the core.
//!
//!
//! The [`scenario`] module runs TOML scenario files (timed fault injection +
//! structured checks) on this simulation.

use core_autopilot::{Autopilot, Config};
use core_types::MissionItem;

// What the `tests*` modules take from here through `use super::*`.
#[cfg(test)]
use core_autopilot::params::Table as _;
#[cfg(test)]
use core_types::{
    Command, ComplianceConfig, ImuSample, Inputs, ParamId, ParamValue, RemoteIdReport, SensorId,
    Timestamp, Vec3,
};
#[cfg(test)]
use sim_physics::{BodyState, Environment, V3};
#[cfg(test)]
use sim_sensors::GeoOrigin;
#[cfg(test)]
use sim_vehicles::QuadParams;

/// Mission items the SITL's core takes: the largest MCU table's `[plans]
/// mission` (the H7's, `mcu/stm32h743.toml`; ADR-0057 NP1).
pub const SITL_MISSION_ITEMS: usize = 1000;
/// Fence items the SITL keeps (the H7's `[plans] fence`).
pub const SITL_FENCE_ITEMS: usize = 128;
/// Rally points the SITL keeps (the H7's `[plans] rally`).
pub const SITL_RALLY_POINTS: usize = 32;

/// A core with its mission and fence storage lent, as the firmware lends its static
/// (here allocated once per core and never freed: a process runs a few).
#[must_use]
pub fn new_core(cfg: Config) -> Autopilot {
    let mut ap = Autopilot::new(cfg);
    ap.lend_mission_storage(Box::leak(
        vec![MissionItem::Land; SITL_MISSION_ITEMS].into_boxed_slice(),
    ));
    ap.lend_fence_storage(Box::leak(
        vec![core_autopilot::FencePoint::EMPTY; SITL_FENCE_ITEMS].into_boxed_slice(),
    ));
    ap
}

mod config;
mod convert;
mod log_sink;
mod sim;
mod summary;
pub use config::*;
use convert::{to_baro, to_gnss, to_imu, to_mag};
use log_sink::LogSink;
pub use sim::*;
pub use summary::*;

pub mod external;
pub mod external_plane;
pub mod mavlink_link;
pub mod plane;
pub mod scenario;
pub mod watchdog;

#[cfg(test)]
mod tests;
#[cfg(test)]
mod tests_airframe;
#[cfg(test)]
mod tests_battery;
#[cfg(test)]
mod tests_compliance;
#[cfg(test)]
mod tests_dead_reckoning;
#[cfg(test)]
mod tests_estimator;
#[cfg(test)]
mod tests_flight;
#[cfg(test)]
mod tests_mission;
#[cfg(test)]
mod tests_mission_speed;
#[cfg(test)]
mod tests_nano;
#[cfg(test)]
mod tests_plane;
#[cfg(test)]
mod tests_takeoff;
#[cfg(test)]
mod tests_timing;
#[cfg(test)]
mod tests_timing_ekf;
#[cfg(test)]
mod tests_watchdog;
