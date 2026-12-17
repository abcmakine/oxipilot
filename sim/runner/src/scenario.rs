// SPDX-License-Identifier: BSD-3-Clause
//! TOML scenarios: timed fault injection and structured checks.
//!
//! Scenarios are data, not code (plan §6.5). A file has three sections:
//!
//! ```toml
//! [scenario]
//! name = "imu_corruption"
//! vehicle = "quad_x_2kg"
//! duration_s = 3.0
//! seed = 7                      # optional, default 1
//! initial_alt_m = 10.0          # optional, default 0
//! wind_ned_mps = [3.0, 0.0, 0.0] # optional, mean wind
//! gust = { sigma_mps = 1.0, tau_s = 3.0 }  # optional, gusts on top
//! params = { RC_NEED = 0 }      # optional, the core's table at boot
//!
//! [scenario.geofence]           # optional, else the SITL default
//! radius_m = 30.0
//! ceiling_m = 30.0
//! margin_m = 5.0                # optional, default 5
//! action = "return"             # warn | return | land
//!
//! [scenario.plant]              # optional, errors the core is not told
//! drag_ns_per_m = 0.5           # (and thrust_scale, cg_offset_m, ...)
//! gnss_drift_m = 1.0            # wandering GNSS solution, 1 sigma
//! gnss_drift_tau_s = 60.0
//!
//! [[events]]
//! t_s = 0.0
//! kind = "rc"                   # the transmitter sends these from now
//! sticks = [1500, 1500, 1000, 1500]  # µs, roll pitch throttle yaw
//!                               # (rc_off: the transmitter goes silent)
//!
//! [[events]]
//! t_s = 5.3
//! kind = "command"
//! command = "set_mode"          # needs flight_mode, the core's name
//! flight_mode = "PositionHold"
//!
//! [[events]]
//! t_s = 1.0
//! kind = "sensor_fault"         # or "sensor_restore"
//! target = "imu0"               # imu0 | baro0 | gnss0 | mag0
//! mode = "dropout"              # off | dropout | corrupt (imu0 only)
//!                               # | offset (gnss0, mag0)
//! prob = 0.5                    # dropout only
//! offset_m = [10.0, 0.0]        # gnss0 offset: the reported position
//!                               # jumps north/east by this, m
//! rate_mps = [0.3, 0.0]         # gnss0 offset, optional: it then keeps
//!                               # walking at this, m/s (Doppler right)
//! heading_deg = 60.0            # mag0 offset: the field it sees turns
//!                               # about the vertical by this, degrees
//!
//! [[events]]
//! t_s = 6.0
//! kind = "command"              # a ground-station command to the core
//! command = "takeoff"           # arm | disarm | takeoff | land | return
//!                               # | set_mode | thrust_hop | mission_start
//!                               # | reposition | change_altitude
//!                               # | change_speed
//! alt_m = 0.3                   # takeoff, change_altitude; reposition
//!                               # optional (above home)
//! # reposition: north_m, east_m (of the origin), ground_speed_mps optional
//! # change_speed: ground_speed_mps (not positive: no change)
//! # thrust_hop: ceiling = 0.74 (level motor command), ramp_s, hold_s
//!
//! [[events]]
//! t_s = 7.0
//! kind = "motor_fault"          # the plant's motor `motor` (0-based)
//! motor = 2                     # gives `scale` of its thrust (0: dead)
//! scale = 0.0
//!
//! [[events]]
//! t_s = 12.0
//! kind = "gcs_link_down"        # the 1 Hz ground-station heartbeat stops
//!                               # (gcs_link_up starts it)
//!
//! [[events]]
//! t_s = 4.0
//! kind = "mission"              # the ground station uploads a mission;
//! items = [                     # waypoints north/east of the simulation
//!   { item = "takeoff", alt_m = 8.0 },          # origin, m; heights
//!   { item = "waypoint", north_m = 20.0, east_m = 0.0, alt_m = 10.0,
//!     hold_s = 1.0, accept_radius_m = 1.5 },   # above home (the last
//!   { item = "land" },                          # two optional, 0)
//! ]                             # (or { item = "return" }, or
//!                               # { item = "change_speed", speed_mps = 8.0 })
//! # then command = "mission_start" runs it from its first item
//!
//! [[events]]
//! t_s = 0.5
//! kind = "fence"                # the ground station uploads a fence plan
//! zones = [                     # (ADR-0057 NP6; `scenario_fence.rs`)
//!   { zone = "circle_exclusion", north_m = 20.0, east_m = 0.0, radius_m = 5.0 },
//! ]
//!
//! [[events]]
//! t_s = 2.0
//! kind = "param"                # the ground station sets a parameter
//! param = "RTL_RETURN_ALT"      # (PARAM_SET; the core may refuse it)
//! value = 15.0
//!
//! [[events]]
//! t_s = 3.0
//! kind = "remote_id"            # the Remote ID transmitter reports this
//! healthy = true                # every step (remote_id_off: silent);
//!                               # [scenario] remote_id_required = true
//!                               # makes the core need it to arm
//!
//! [[events]]
//! t_s = 9.0
//! kind = "clock_jump"           # the next step is stamped this far ahead,
//! jump_s = 10.0                 # the following ones on time again
//!
//! [[events]]
//! t_s = 6.0
//! kind = "launch"               # a plane (vehicle = "plane" or
//! speed_mps = 11.0              # "flying_wing") is held still at its
//!                               # initial height until it is thrown
//!
//! [[assert]]
//! check = "events"
//! event = "SensorRejected"
//! from_s = 1.0
//! to_s = 2.0
//! min = 1
//! ```
//!
//! Checks are structured fields, not free-text expressions: writing an expression
//! parser and documenting it is more expensive than the few fields that
//! replace it. The fields each `check` accepts are written in [`Check`];
//! an unrelated field or an unknown key is an error (so that a typo does not silently
//! turn into a check that always passes).
//!
//! If no `from_s`/`to_s` window is given, the check covers the whole run. A step's
//! time is its start time.

use std::io::{self};
use std::path::{Path, PathBuf};

use serde::Deserialize;

/// Upper limit of a scenario's duration, s. So that a CI gate does not
/// accidentally run for hours.
pub const MAX_DURATION_S: f32 = 3600.0;

// ------------------------------------------------------------------ schema

/// A scenario file.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Scenario {
    /// Run definition.
    pub scenario: Header,
    /// Timed events (fault injection).
    #[serde(default)]
    pub events: Vec<FaultEvent>,
    /// Checks evaluated at the end of the run.
    #[serde(default, rename = "assert")]
    pub asserts: Vec<Assert>,
}

// --------------------------------------------------------- reading, validation

/// Parses and validates the scenario text.
///
/// # Errors
///
/// A TOML error, an unknown field or an inconsistent value.
pub fn parse(text: &str) -> Result<Scenario, String> {
    let mut sc: Scenario = toml::from_str(text).map_err(|e| e.to_string())?;
    sc.validate()?;
    // Events with the same time are applied in file order (stable sort).
    sc.events.sort_by(|a, b| a.t_s.total_cmp(&b.t_s));
    Ok(sc)
}

/// Reads from a file.
///
/// # Errors
///
/// A read error or a [`parse`] error.
pub fn load(path: &Path) -> Result<Scenario, String> {
    let text = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
    parse(&text)
}

/// Returns `path` if it is a file, or all `.toml` files under it
/// (recursive, sorted) if it is a directory.
///
/// # Errors
///
/// If the directory cannot be read.
pub fn collect(path: &Path) -> io::Result<Vec<PathBuf>> {
    if !path.is_dir() {
        return Ok(vec![path.to_path_buf()]);
    }
    let mut out = Vec::new();
    let mut stack = vec![path.to_path_buf()];
    while let Some(d) = stack.pop() {
        for e in std::fs::read_dir(&d)? {
            let p = e?.path();
            if p.is_dir() {
                stack.push(p);
            } else if p.extension().is_some_and(|x| x == "toml") {
                out.push(p);
            }
        }
    }
    out.sort();
    Ok(out)
}

fn finite_in(v: f32, lo: f32, hi: f32) -> bool {
    v.is_finite() && (lo..=hi).contains(&v)
}

impl Scenario {
    fn validate(&self) -> Result<(), String> {
        let h = &self.scenario;
        if h.name.trim().is_empty() {
            return Err("scenario.name is empty".into());
        }
        if !(h.duration_s.is_finite() && h.duration_s > 0.0 && h.duration_s <= MAX_DURATION_S) {
            return Err(format!(
                "scenario.duration_s must be in (0, {MAX_DURATION_S}]: {}",
                h.duration_s
            ));
        }
        if !finite_in(h.initial_alt_m, 0.0, 10_000.0) {
            return Err(format!(
                "scenario.initial_alt_m must be in [0, 10000]: {}",
                h.initial_alt_m
            ));
        }
        if h.wind_ned_mps.iter().any(|w| !finite_in(*w, -100.0, 100.0)) {
            return Err("scenario.wind_ned_mps components must be within [-100, 100] m/s".into());
        }
        if let Some(r) = h.rate_hz
            && !finite_in(r, 10.0, 10_000.0)
        {
            return Err(format!("scenario.rate_hz must be in [10, 10000]: {r}"));
        }
        if let Some(b) = h.battery
            && !(matches!(b.cells, 1..=14)
                && finite_in(b.charge, 0.0, 1.0)
                && finite_in(b.capacity_ah, 0.01, 1000.0))
        {
            return Err(format!(
                "scenario.battery: cells 1..14, charge [0, 1], capacity_ah [0.01, 1000]: {b:?}"
            ));
        }
        h.boot_params()?;
        if let Some(p) = h.plant {
            p.validate()?;
        }
        if let Some(g) = h.gust
            && !(finite_in(g.sigma_mps, 0.0, 20.0) && finite_in(g.tau_s, 0.1, 600.0))
        {
            return Err("scenario.gust: sigma_mps 0..20, tau_s 0.1..600".into());
        }
        if let Some(f) = h.geofence {
            f.validate()?;
        }
        for (i, e) in self.events.iter().enumerate() {
            e.validate(h.duration_s)
                .map_err(|m| format!("events[{i}]: {m}"))?;
        }
        // A scenario with no check is not refused here (a configuration
        // can be parsed on its own); its run is invalid, never passed
        // (`Report::verdict`, DL256).
        for (i, a) in self.asserts.iter().enumerate() {
            a.validate().map_err(|m| format!("assert[{i}]: {m}"))?;
            // The last step is at `duration_s` less one period: a window
            // that starts at the end looks at nothing.
            if a.from_s.is_some_and(|f| f >= h.duration_s) {
                return Err(format!(
                    "assert[{i}]: from_s is not before the end of the run ({} s): the window is empty",
                    h.duration_s
                ));
            }
        }
        Ok(())
    }
}

#[path = "scenario_assert.rs"]
mod assert;
#[path = "scenario_events.rs"]
mod events;
#[path = "scenario_header.rs"]
mod header;
#[path = "scenario_judge.rs"]
mod judge;
#[path = "scenario_mission.rs"]
mod mission;
#[path = "scenario_run.rs"]
mod run;
pub use assert::*;
pub use events::*;
pub use header::*;
use judge::{Acc, non_finite};
pub use mission::*;
pub use run::*;

#[path = "scenario_fence.rs"]
mod fence;

#[path = "scenario_inputs.rs"]
mod inputs;
pub use fence::FenceEntry;

#[cfg(test)]
#[path = "scenario_tests.rs"]
mod tests;
