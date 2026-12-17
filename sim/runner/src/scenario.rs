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

use std::collections::BTreeMap;
use std::fmt;
use std::io::{self, Write};
use std::path::{Path, PathBuf};

use core_types::{
    Command, ComplianceConfig, Event, FenceAction, FlightMode, GeofenceConfig, MissionItem,
    ParamValue, Severity,
};
use serde::Deserialize;
use sim_physics::V3;
use sim_sensors::GeoOrigin;

use crate::{GustConfig, Sim, SimConfig, StepRecord, Summary};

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

/// The `[scenario]` section.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Header {
    /// Scenario name (shown in the report).
    pub name: String,
    /// Free-form description.
    #[serde(default)]
    pub description: String,
    /// Vehicle model.
    pub vehicle: Vehicle,
    /// Duration to simulate, s.
    pub duration_s: f32,
    /// Master seed.
    #[serde(default = "default_seed")]
    pub seed: u64,
    /// Initial height, m.
    #[serde(default)]
    pub initial_alt_m: f32,
    /// Mean wind, NED, m/s.
    #[serde(default)]
    pub wind_ned_mps: [f32; 3],
    /// Gusts on top of the mean wind, none if not given.
    #[serde(default)]
    pub gust: Option<GustDef>,
    /// The geofence (`[scenario.geofence]`); the SITL default (300 m
    /// radius, 120 m ceiling, Return) if not given.
    #[serde(default)]
    pub geofence: Option<FenceDef>,
    /// Control and physics rate, Hz; the runner default if not given.
    #[serde(default)]
    pub rate_hz: Option<f32>,
    /// A battery pack with a voltage monitor; none if not given (as on a
    /// board without a battery sensor).
    #[serde(default)]
    pub battery: Option<BatteryDef>,
    /// Errors put into the plant and the sensors (`[scenario.plant]`),
    /// none if not given: what a real small vehicle carries (ADR-0030).
    #[serde(default)]
    pub plant: Option<PlantErrors>,
    /// Parameters the core boots with, by name (the rest are defaults), as
    /// a board loads its stored table. Nothing about the plant's size
    /// reaches the core (ADR-0030).
    #[serde(default)]
    pub params: BTreeMap<String, f32>,
    /// Remote ID is required to arm, as in the firmware's default
    /// compliance (`ComplianceConfig::regulated`); default `false`, the
    /// SITL profile. The transmitter is silent until a `remote_id` event.
    #[serde(default)]
    pub remote_id_required: bool,
}

/// `[scenario.plant]`: the errors of a real vehicle, all optional. The core
/// is told none of them.
#[derive(Clone, Copy, Debug, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PlantErrors {
    /// Per-motor thrust multiplier, the frame table's order.
    pub thrust_scale: Option<[f32; 4]>,
    /// Centre of gravity from the motors' centre, body FRD, m.
    pub cg_offset_m: Option<[f32; 3]>,
    /// Floor slope the vehicle starts on, `[roll, pitch]`, degrees.
    pub floor_tilt_deg: Option<[f32; 2]>,
    /// Yaw moment per newton of thrust, m.
    pub yaw_per_thrust_m: Option<f32>,
    /// Motor time constant, s.
    pub motor_tau_s: Option<f32>,
    /// Viscous yaw friction of the floor, N·m·s (absent: the floor holds
    /// the yaw).
    pub yaw_friction_nms: Option<f32>,
    /// Fixed accelerometer offset, body, m/s².
    pub accel_offset_mps2: Option<[f32; 3]>,
    /// Propeller wash on the barometer: pressure rise on the floor per unit
    /// mean motor command, Pa (`BaroWash`; absent: none).
    pub baro_wash_pa: Option<f32>,
    /// Height where that rise has faded to zero, m (default 0.5).
    pub baro_wash_height_m: Option<f32>,
    /// Time constant of the wash behind the motor command, s (HL3; default
    /// 0: at once).
    pub baro_wash_tau_s: Option<f32>,
    /// Accelerometer shift per unit mean motor command, body, m/s² (HL3,
    /// `ImuVibration`).
    pub accel_vib_bias_mps2: Option<[f32; 3]>,
    /// Accelerometer noise 1σ per unit mean motor command, m/s² (HL3).
    pub accel_vib_noise_mps2: Option<f32>,
    /// Linear air drag, N/(m/s) (the 2 kg model's 0.1 makes wind nearly
    /// harmless; 0.5 is a realistic frame). Without `params` the core
    /// boots with it as `EKF_DRAG`, as from an airframe file.
    pub drag_ns_per_m: Option<f32>,
    /// Slowly wandering GNSS position error, 1σ per horizontal axis, m.
    pub gnss_drift_m: Option<f32>,
    /// Correlation time of that wander, s (default 60).
    pub gnss_drift_tau_s: Option<f32>,
}

/// `gust = { sigma_mps = 1.0, tau_s = 2.0 }`: seeded Gauss-Markov gusts
/// (`GustConfig`).
#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GustDef {
    /// Horizontal standard deviation, m/s.
    pub sigma_mps: f32,
    /// Correlation time, s.
    pub tau_s: f32,
}

/// `[scenario.geofence]`: a cylinder around home.
#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FenceDef {
    /// Horizontal radius, m.
    pub radius_m: f32,
    /// Height ceiling above home, m.
    pub ceiling_m: f32,
    /// Buffer zone inside the boundary, m (default 5).
    #[serde(default = "default_margin")]
    pub margin_m: f32,
    /// Action on a breach in the air.
    pub action: FenceActionName,
}

const fn default_margin() -> f32 {
    5.0
}

/// `FenceAction` by name.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FenceActionName {
    /// `FenceAction::Warn`.
    Warn,
    /// `FenceAction::Return`.
    Return,
    /// `FenceAction::Land`.
    Land,
}

impl FenceDef {
    fn validate(&self) -> Result<(), String> {
        if finite_in(self.margin_m, 0.0, 100.0)
            && finite_in(self.radius_m, self.margin_m + 1.0, 100_000.0)
            && finite_in(self.ceiling_m, self.margin_m + 1.0, 10_000.0)
        {
            Ok(())
        } else {
            Err(
                "scenario.geofence: margin_m 0..100, radius_m and ceiling_m at least margin_m + 1"
                    .into(),
            )
        }
    }

    fn config(&self) -> GeofenceConfig {
        GeofenceConfig {
            enabled: true,
            max_radius_m: self.radius_m,
            max_alt_m: self.ceiling_m,
            margin_m: self.margin_m,
            action: match self.action {
                FenceActionName::Warn => FenceAction::Warn,
                FenceActionName::Return => FenceAction::Return,
                FenceActionName::Land => FenceAction::Land,
            },
        }
    }
}

impl PlantErrors {
    fn validate(&self) -> Result<(), String> {
        let ok = self
            .thrust_scale
            .is_none_or(|t| t.iter().all(|v| finite_in(*v, 0.5, 1.5)))
            && self
                .cg_offset_m
                .is_none_or(|c| c.iter().all(|v| finite_in(*v, -0.05, 0.05)))
            && self
                .floor_tilt_deg
                .is_none_or(|f| f.iter().all(|v| finite_in(*v, -20.0, 20.0)))
            && self
                .yaw_per_thrust_m
                .is_none_or(|v| finite_in(v, -0.01, 0.01))
            && self.motor_tau_s.is_none_or(|v| finite_in(v, 0.005, 0.5))
            && self.yaw_friction_nms.is_none_or(|v| finite_in(v, 0.0, 1.0))
            && self
                .accel_offset_mps2
                .is_none_or(|a| a.iter().all(|v| finite_in(*v, -2.0, 2.0)))
            && self.baro_wash_pa.is_none_or(|v| finite_in(v, 0.0, 500.0))
            && self.baro_wash_tau_s.is_none_or(|v| finite_in(v, 0.0, 10.0))
            && self
                .accel_vib_bias_mps2
                .is_none_or(|c| c.iter().all(|v| finite_in(*v, -5.0, 5.0)))
            && self
                .accel_vib_noise_mps2
                .is_none_or(|v| finite_in(v, 0.0, 50.0))
            && self
                .baro_wash_height_m
                .is_none_or(|v| finite_in(v, 0.01, 10.0))
            && self.drag_ns_per_m.is_none_or(|v| finite_in(v, 0.0, 2.0))
            && self.gnss_drift_m.is_none_or(|v| finite_in(v, 0.0, 20.0))
            && self
                .gnss_drift_tau_s
                .is_none_or(|v| finite_in(v, 1.0, 3600.0));
        if ok {
            Ok(())
        } else {
            Err("scenario.plant: a value out of range (thrust_scale 0.5..1.5, cg_offset_m within 5 cm, floor_tilt_deg within 20, yaw_per_thrust_m within 0.01, motor_tau_s 0.005..0.5, yaw_friction_nms 0..1, accel_offset_mps2 within 2, baro_wash_pa 0..500, baro_wash_height_m 0.01..10, baro_wash_tau_s 0..10, accel_vib_bias_mps2 within 5, accel_vib_noise_mps2 0..50, drag_ns_per_m 0..2, gnss_drift_m 0..20, gnss_drift_tau_s 1..3600)".into())
        }
    }
}

/// `battery = { cells = 4, charge = 0.05 }`: the 4S 5 Ah model
/// (`BatteryParams::lipo_4s_5ah`) with these values changed.
#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BatteryDef {
    /// Cells in series.
    #[serde(default = "default_cells")]
    pub cells: u8,
    /// State of charge at the start, `[0, 1]`.
    #[serde(default = "default_charge")]
    pub charge: f32,
    /// Capacity, Ah.
    #[serde(default = "default_capacity")]
    pub capacity_ah: f32,
}

const fn default_cells() -> u8 {
    4
}
const fn default_charge() -> f32 {
    1.0
}
const fn default_capacity() -> f32 {
    5.0
}

const fn default_seed() -> u64 {
    1
}

/// Vehicle model.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
pub enum Vehicle {
    /// 2 kg X-quad (`QuadParams::quad_x_2kg`).
    #[serde(rename = "quad_x_2kg")]
    QuadX2kg,
    /// 30 g brushed nano quad (`QuadParams::quad_nano`).
    #[serde(rename = "quad_nano")]
    QuadNano,
    /// 1 kg conventional trainer (`PlaneParams::trainer_1kg`), held still
    /// until a `launch` event throws it (ADR-0052 FW4). The quad's plant
    /// errors (`thrust_scale`, `cg_offset_m`, ...) and `motor_fault` do
    /// not reach a plane.
    #[serde(rename = "plane")]
    Plane,
    /// 0.8 kg flying wing (`PlaneParams::flying_wing_800g`), held until
    /// launched.
    #[serde(rename = "flying_wing")]
    FlyingWing,
}

impl Vehicle {
    /// The plane plant of a plane vehicle, `None` for a quad.
    #[must_use]
    pub const fn plane(self) -> Option<sim_vehicles::plane::PlaneParams> {
        match self {
            Self::QuadX2kg | Self::QuadNano => None,
            Self::Plane => Some(sim_vehicles::plane::PlaneParams::trainer_1kg()),
            Self::FlyingWing => Some(sim_vehicles::plane::PlaneParams::flying_wing_800g()),
        }
    }
}

/// `[[events]]` entry.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FaultEvent {
    /// Time of application, s. Applied before the first step at or after
    /// this time.
    pub t_s: f32,
    /// Event kind.
    pub kind: EventKind,
    /// Target sensor (sensor events only).
    #[serde(default)]
    pub target: Option<Target>,
    /// Fault mode (required for `sensor_fault`).
    #[serde(default)]
    pub mode: Option<FaultMode>,
    /// Probability that a sample is lost, `[0, 1]` (`dropout` only).
    #[serde(default)]
    pub prob: Option<f32>,
    /// The step in the reported GNSS position, north and east, m (`offset`
    /// only).
    #[serde(default)]
    pub offset_m: Option<[f32; 2]>,
    /// The offset's walk after its step, north and east, m/s (`offset` of
    /// `gnss0` only, optional).
    #[serde(default)]
    pub rate_mps: Option<[f32; 2]>,
    /// The turn of the field the compass sees, degrees (`offset` of `mag0`
    /// only).
    #[serde(default)]
    pub heading_deg: Option<f32>,
    /// The command (`command` only).
    #[serde(default)]
    pub command: Option<CommandName>,
    /// Height, m: the take-off's (`command = "takeoff"`), a change of
    /// altitude's (`change_altitude`), a reposition's (optional), above
    /// home.
    #[serde(default)]
    pub alt_m: Option<f32>,
    /// A reposition's point north of the simulation origin, m.
    #[serde(default)]
    pub north_m: Option<f32>,
    /// A reposition's point east of the simulation origin, m.
    #[serde(default)]
    pub east_m: Option<f32>,
    /// A reposition's ground speed, m/s (optional).
    #[serde(default)]
    pub ground_speed_mps: Option<f32>,
    /// Thrust hop ceiling, level motor command (`command = "thrust_hop"`).
    #[serde(default)]
    pub ceiling: Option<f32>,
    /// Thrust hop ramp time, s (`command = "thrust_hop"`).
    #[serde(default)]
    pub ramp_s: Option<f32>,
    /// Thrust hop hold time, s (`command = "thrust_hop"`).
    #[serde(default)]
    pub hold_s: Option<f32>,
    /// Plant motor index, 0-based (`motor_fault` only).
    #[serde(default)]
    pub motor: Option<usize>,
    /// Share of its thrust the motor still gives, `[0, 1]` (`motor_fault`).
    #[serde(default)]
    pub scale: Option<f32>,
    /// The mode to select (`command = "set_mode"` only).
    #[serde(default)]
    pub flight_mode: Option<ModeName>,
    /// Stick positions, µs, AETR `[roll, pitch, throttle, yaw]` (`rc` only).
    #[serde(default)]
    pub sticks: Option<[u16; 4]>,
    /// Throw speed along the nose, m/s (`launch` only).
    #[serde(default)]
    pub speed_mps: Option<f32>,
    /// The mission's items, in order (`mission` only).
    #[serde(default)]
    pub items: Option<Vec<MissionEntry>>,
    /// The fence plan's zones, in order (`fence` only).
    #[serde(default)]
    pub zones: Option<Vec<FenceEntry>>,
    /// The parameter's name (`param` only; `scenario_inputs.rs`).
    #[serde(default)]
    pub param: Option<String>,
    /// The value it is set to, taken as the parameter's type (`param`).
    #[serde(default)]
    pub value: Option<f32>,
    /// What the Remote ID transmitter reports (`remote_id` only).
    #[serde(default)]
    pub healthy: Option<bool>,
    /// How far ahead the next step is stamped, s (`clock_jump` only).
    #[serde(default)]
    pub jump_s: Option<f32>,
}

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
    fn item(self, origin: &GeoOrigin) -> MissionItem {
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
    fn valid(self) -> bool {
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

/// A ground-station command a scenario can send.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CommandName {
    /// `Command::Arm`.
    Arm,
    /// `Command::Disarm`.
    Disarm,
    /// `Command::Takeoff` (needs `alt_m`).
    Takeoff,
    /// `Command::Land`.
    Land,
    /// `Command::ThrustHop` (needs `ceiling`, `ramp_s`, `hold_s`).
    ThrustHop,
    /// `Command::SetMode` (needs `flight_mode`).
    SetMode,
    /// `Command::ReturnToLaunch`.
    Return,
    /// `Command::MissionStart` from the first item.
    MissionStart,
    /// `Command::Reposition` ("go here", ADR-0057 NP4): needs `north_m`
    /// and `east_m` (of the simulation origin); `alt_m` (above home) and
    /// `ground_speed_mps` optional.
    Reposition,
    /// `Command::ChangeAltitude` (needs `alt_m`, above home).
    ChangeAltitude,
    /// `Command::ChangeSpeed` (needs `ground_speed_mps`; not positive: no
    /// change).
    ChangeSpeed,
}

/// Event kind.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EventKind {
    /// Apply a fault to the sensor.
    SensorFault,
    /// Return the sensor to a healthy state (on, lossless, uncorrupted).
    SensorRestore,
    /// Send a ground-station command (`command`, `alt_m`).
    Command,
    /// The ground station's heartbeat starts (1 Hz, the first at once).
    GcsLinkUp,
    /// The ground station's heartbeat stops (the link is gone).
    GcsLinkDown,
    /// A motor of the simulated vehicle loses thrust (`motor`, `scale`):
    /// the plant's own thrust scale, nothing the core is told.
    MotorFault,
    /// The RC transmitter sends `sticks` from now on (50 Hz).
    Rc,
    /// The RC transmitter goes silent (the link is lost).
    RcOff,
    /// A held plane is thrown at `speed_mps` along its nose.
    Launch,
    /// The ground station uploads `items` as the mission.
    Mission,
    /// The ground station uploads `zones` as the fence plan.
    Fence,
    /// The ground station sets the parameter `param` to `value`.
    Param,
    /// The Remote ID transmitter reports `healthy` every step from now.
    RemoteId,
    /// The Remote ID transmitter goes silent.
    RemoteIdOff,
    /// The next step is stamped `jump_s` ahead, the ones after it on time
    /// again (a clock that jumped forward once).
    ClockJump,
}

/// Target sensor. For now there is one instance of each kind.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Target {
    /// IMU.
    Imu0,
    /// Barometer.
    Baro0,
    /// GNSS.
    Gnss0,
    /// Magnetometer.
    Mag0,
}

impl Target {
    const fn index(self) -> usize {
        match self {
            Self::Imu0 => 0,
            Self::Baro0 => 1,
            Self::Gnss0 => 2,
            Self::Mag0 => 3,
        }
    }

    const fn name(self) -> &'static str {
        match self {
            Self::Imu0 => "imu0",
            Self::Baro0 => "baro0",
            Self::Gnss0 => "gnss0",
            Self::Mag0 => "mag0",
        }
    }
}

/// Fault mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FaultMode {
    /// The sensor produces no measurements.
    Off,
    /// Each sample is lost with probability `prob`.
    Dropout,
    /// Samples go to the core as NaN (`imu0` only).
    Corrupt,
    /// `gnss0`: the reported position jumps by `offset_m`; `mag0`: the
    /// field turns by `heading_deg`. A restore takes it back.
    Offset,
}

/// `[[assert]]` entry.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Assert {
    /// What is being measured.
    pub check: Check,
    /// Window start, s (inclusive).
    #[serde(default)]
    pub from_s: Option<f32>,
    /// Window end, s (inclusive).
    #[serde(default)]
    pub to_s: Option<f32>,
    /// Lower bound (inclusive).
    #[serde(default)]
    pub min: Option<f32>,
    /// Upper bound (inclusive).
    #[serde(default)]
    pub max: Option<f32>,
    /// Expected mode for `mode`.
    #[serde(default)]
    pub equals: Option<ModeName>,
    /// Sensor for `samples`.
    #[serde(default)]
    pub sensor: Option<Target>,
    /// Severity filter for `events`.
    #[serde(default)]
    pub severity: Option<SeverityName>,
    /// Event-kind filter for `events`.
    #[serde(default)]
    pub event: Option<EventName>,
    /// The window starts this long after the first touchdown inside
    /// `from_s`..`to_s`, s (0: at the contact; HL2: what the core commands
    /// at and after it); no touchdown, no steps, and the check fails. Not
    /// for the touchdown checks.
    #[serde(default)]
    pub after_touchdown_s: Option<f32>,
}

/// Check kind and the fields it accepts.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Check {
    /// The mode equals `equals` throughout the window; at the last step if there is no window. Fields:
    /// `equals`, window.
    Mode,
    /// Number of events in the window; filtered by `severity` and/or `event`.
    /// Fields: `min`/`max`, `severity`, `event`, window.
    Events,
    /// Number of events dropped due to capacity overflow. Fields: `min`/`max`, window.
    DroppedEvents,
    /// Number of samples given to the core. Fields: `sensor`, `min`/`max`,
    /// window.
    Samples,
    /// Highest altitude in the window, m. Fields: `min`/`max`, window.
    MaxAltM,
    /// Lowest altitude in the window, m. Fields: `min`/`max`, window.
    MinAltM,
    /// Time of the first touchdown in the window, s; fails if there is no touchdown.
    /// Fields: `min`/`max`, window.
    TouchdownTimeS,
    /// Impact speed of the first touchdown in the window, m/s; fails if
    /// there is no touchdown. Fields: `min`/`max`, window.
    TouchdownSpeedMps,
    /// There must be no touchdown in the window. Fields: window.
    NoTouchdown,
    /// Largest motor command in the window. Fields: `min`/`max`, window.
    MaxMotorCmd,
    /// Largest true tilt (body z from the vertical) in the window,
    /// degrees. Fields: `min`/`max`, window.
    MaxTiltDeg,
    /// Largest horizontal distance from where the vehicle was at the start
    /// of the window, m. Fields: `min`/`max`, window.
    MaxDriftM,
    /// Largest heading change from the start of the window, degrees.
    /// Fields: `min`/`max`, window.
    MaxYawChangeDeg,
    /// Largest horizontal distance from home (where the vehicle starts,
    /// the simulation origin), m. Fields: `min`/`max`, window.
    MaxHomeDistM,
    /// Horizontal distance from home at the first touchdown in the window,
    /// m; fails if there is no touchdown. Fields: `min`/`max`, window.
    TouchdownHomeDistM,
    /// Largest horizontal error of the core's position estimate against
    /// the true position, m, over the steps where the core calls its
    /// position valid; fails if it never does. Fields: `min`/`max`, window.
    MaxPosErrorM,
    /// Largest error of the core's heading estimate against the true
    /// heading, degrees, over the steps where the core calls its heading
    /// valid; fails if it never does. Fields: `min`/`max`, window.
    MaxHeadingErrorDeg,
    /// Largest commanded tilt (the core's attitude target, its body z from
    /// the vertical), degrees, over the steps where the attitude loop ran.
    /// On the simulated floor, which holds the vehicle still, this and the
    /// two below are the precondition of a tip-over the floor cannot show
    /// (HL2). Fields: `min`/`max`, window.
    MaxTiltSpDeg,
    /// Largest horizontal share of the commanded thrust: the mean motor
    /// command times the sine of the commanded tilt (1 = every motor at
    /// full command, thrust horizontal), over the steps where the attitude
    /// loop ran. Fields: `min`/`max`, window.
    MaxLateralThrust,
    /// Largest roll/pitch torque the motors applied, N·m (the plant's
    /// wrench, about body x and y). Fields: `min`/`max`, window.
    MaxTiltTorqueNm,
    /// Largest true pitch, degrees, nose up positive. Fields: `min`/`max`,
    /// window.
    MaxPitchDeg,
    /// Smallest true pitch, degrees. Fields: `min`/`max`, window.
    MinPitchDeg,
    /// Largest true roll, degrees, right wing down positive. Fields:
    /// `min`/`max`, window.
    MaxRollDeg,
    /// Smallest true roll, degrees. Fields: `min`/`max`, window.
    MinRollDeg,
    /// Largest angle of attack, degrees (a plane only; none for a quad).
    /// Fields: `min`/`max`, window.
    MaxAlphaDeg,
    /// Largest airspeed, m/s (a plane only). Fields: `min`/`max`, window.
    MaxAirspeedMps,
    /// Smallest airspeed, m/s (a plane only). Fields: `min`/`max`, window.
    MinAirspeedMps,
}

impl Check {
    const fn name(self) -> &'static str {
        match self {
            Self::Mode => "mode",
            Self::Events => "events",
            Self::DroppedEvents => "dropped_events",
            Self::Samples => "samples",
            Self::MaxAltM => "max_alt_m",
            Self::MinAltM => "min_alt_m",
            Self::TouchdownTimeS => "touchdown_time_s",
            Self::TouchdownSpeedMps => "touchdown_speed_mps",
            Self::NoTouchdown => "no_touchdown",
            Self::MaxMotorCmd => "max_motor_cmd",
            Self::MaxTiltDeg => "max_tilt_deg",
            Self::MaxDriftM => "max_drift_m",
            Self::MaxYawChangeDeg => "max_yaw_change_deg",
            Self::MaxHomeDistM => "max_home_dist_m",
            Self::TouchdownHomeDistM => "touchdown_home_dist_m",
            Self::MaxPosErrorM => "max_pos_error_m",
            Self::MaxHeadingErrorDeg => "max_heading_error_deg",
            Self::MaxTiltSpDeg => "max_tilt_sp_deg",
            Self::MaxLateralThrust => "max_lateral_thrust",
            Self::MaxTiltTorqueNm => "max_tilt_torque_nm",
            Self::MaxPitchDeg => "max_pitch_deg",
            Self::MinPitchDeg => "min_pitch_deg",
            Self::MaxRollDeg => "max_roll_deg",
            Self::MinRollDeg => "min_roll_deg",
            Self::MaxAlphaDeg => "max_alpha_deg",
            Self::MaxAirspeedMps => "max_airspeed_mps",
            Self::MinAirspeedMps => "min_airspeed_mps",
        }
    }

    const fn takes_range(self) -> bool {
        !matches!(self, Self::Mode | Self::NoTouchdown)
    }
}

/// Flight mode name (same as the variant name in the core).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[allow(missing_docs, reason = "the variants mirror FlightMode one to one")]
pub enum ModeName {
    Disarmed,
    Manual,
    Stabilize,
    AltHold,
    PositionHold,
    Mission,
    ReturnToLaunch,
    Land,
    SafetyOverride,
    Hold,
    Takeoff,
}

impl ModeName {
    /// No wildcard arm: a mode added to the core does not
    /// compile until it is named here too.
    const fn of(m: FlightMode) -> Self {
        match m {
            FlightMode::Disarmed => Self::Disarmed,
            FlightMode::Manual => Self::Manual,
            FlightMode::Stabilize => Self::Stabilize,
            FlightMode::AltHold => Self::AltHold,
            FlightMode::PositionHold => Self::PositionHold,
            FlightMode::Mission => Self::Mission,
            FlightMode::ReturnToLaunch => Self::ReturnToLaunch,
            FlightMode::Land => Self::Land,
            FlightMode::SafetyOverride => Self::SafetyOverride,
            FlightMode::Hold => Self::Hold,
            FlightMode::Takeoff => Self::Takeoff,
        }
    }

    const fn mode(self) -> FlightMode {
        match self {
            Self::Disarmed => FlightMode::Disarmed,
            Self::Manual => FlightMode::Manual,
            Self::Stabilize => FlightMode::Stabilize,
            Self::AltHold => FlightMode::AltHold,
            Self::PositionHold => FlightMode::PositionHold,
            Self::Mission => FlightMode::Mission,
            Self::ReturnToLaunch => FlightMode::ReturnToLaunch,
            Self::Land => FlightMode::Land,
            Self::SafetyOverride => FlightMode::SafetyOverride,
            Self::Hold => FlightMode::Hold,
            Self::Takeoff => FlightMode::Takeoff,
        }
    }
}

/// Event severity.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
#[allow(missing_docs, reason = "the variants mirror Severity one to one")]
pub enum SeverityName {
    Info,
    Warning,
    Critical,
}

impl SeverityName {
    const fn of(s: Severity) -> Self {
        match s {
            Severity::Info => Self::Info,
            Severity::Warning => Self::Warning,
            Severity::Critical => Self::Critical,
        }
    }
}

/// Event kind name (same as the `Event` variant name in the core).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[allow(missing_docs, reason = "the variants mirror Event one to one")]
pub enum EventName {
    ModeChanged,
    ArmRejected,
    CommandRejected,
    SensorRejected,
    SensorTimeout,
    GeofenceBreach,
    EstimatorDiverged,
    ActuatorSaturated,
    LoopOverrun,
    ParamRejected,
    TimeRegression,
    HeadingReset,
    RcLost,
    RcRestored,
    RemoteIdFailed,
    GeofenceRestored,
    MissionAccepted,
    MissionRejected,
    MissionItemStarted,
    MissionFinished,
    GyroCalibration,
    AccelCalSide,
    AccelCalibration,
    HoverThrustLearned,
    BatteryDetected,
    BatteryWarning,
    BatteryCritical,
    MagCalProgress,
    MagCalibration,
    GroundStationLost,
    GroundStationRestored,
    ThrustHopStarted,
    ThrustHopEnded,
    TiltCutoff,
    ArmedWithoutPosition,
    HomeSetInAir,
    GeofenceEscalated,
    ReturnStalled,
    RunawayTakeoff,
    NoTakeoff,
    Impact,
    UpsideDown,
    CompassInconsistent,
    PositionReset,
}

impl EventName {
    /// No wildcard arm: see [`ModeName::of`].
    const fn of(e: &Event) -> Self {
        match e {
            Event::ModeChanged { .. } => Self::ModeChanged,
            Event::ArmRejected { .. } => Self::ArmRejected,
            Event::CommandRejected { .. } => Self::CommandRejected,
            Event::SensorRejected { .. } => Self::SensorRejected,
            Event::SensorTimeout { .. } => Self::SensorTimeout,
            Event::GeofenceBreach { .. } => Self::GeofenceBreach,
            Event::EstimatorDiverged { .. } => Self::EstimatorDiverged,
            Event::ActuatorSaturated => Self::ActuatorSaturated,
            Event::LoopOverrun { .. } => Self::LoopOverrun,
            Event::ParamRejected { .. } => Self::ParamRejected,
            Event::TimeRegression { .. } => Self::TimeRegression,
            Event::HeadingReset { .. } => Self::HeadingReset,
            Event::RcLost => Self::RcLost,
            Event::RcRestored => Self::RcRestored,
            Event::RemoteIdFailed => Self::RemoteIdFailed,
            Event::GeofenceRestored => Self::GeofenceRestored,
            Event::MissionAccepted { .. } => Self::MissionAccepted,
            Event::MissionRejected { .. } => Self::MissionRejected,
            Event::MissionItemStarted { .. } => Self::MissionItemStarted,
            Event::MissionFinished => Self::MissionFinished,
            Event::GyroCalibration { .. } => Self::GyroCalibration,
            Event::AccelCalSide { .. } => Self::AccelCalSide,
            Event::AccelCalibration { .. } => Self::AccelCalibration,
            Event::HoverThrustLearned { .. } => Self::HoverThrustLearned,
            Event::BatteryDetected { .. } => Self::BatteryDetected,
            Event::BatteryWarning { .. } => Self::BatteryWarning,
            Event::BatteryCritical { .. } => Self::BatteryCritical,
            Event::MagCalProgress { .. } => Self::MagCalProgress,
            Event::MagCalibration { .. } => Self::MagCalibration,
            Event::GroundStationLost => Self::GroundStationLost,
            Event::GroundStationRestored => Self::GroundStationRestored,
            Event::ThrustHopStarted { .. } => Self::ThrustHopStarted,
            Event::ThrustHopEnded { .. } => Self::ThrustHopEnded,
            Event::TiltCutoff { .. } => Self::TiltCutoff,
            Event::ArmedWithoutPosition => Self::ArmedWithoutPosition,
            Event::HomeSetInAir => Self::HomeSetInAir,
            Event::GeofenceEscalated { .. } => Self::GeofenceEscalated,
            Event::ReturnStalled { .. } => Self::ReturnStalled,
            Event::RunawayTakeoff { .. } => Self::RunawayTakeoff,
            Event::NoTakeoff => Self::NoTakeoff,
            Event::Impact { .. } => Self::Impact,
            Event::UpsideDown => Self::UpsideDown,
            Event::CompassInconsistent => Self::CompassInconsistent,
            Event::PositionReset { .. } => Self::PositionReset,
        }
    }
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

impl FaultEvent {
    fn validate(&self, duration_s: f32) -> Result<(), String> {
        // The last step is one period before `duration_s`: an event at the
        // end would never be applied (DL256).
        if !(finite_in(self.t_s, 0.0, duration_s) && self.t_s < duration_s) {
            return Err(format!(
                "t_s must be in [0, {duration_s}) (an event at the end of the run is never applied): {}",
                self.t_s
            ));
        }
        inputs::validate(self)?;
        let sensor = matches!(self.kind, EventKind::SensorFault | EventKind::SensorRestore);
        if sensor != self.target.is_some() {
            return Err(if sensor {
                "a sensor event requires target".into()
            } else {
                "target is only used with sensor events".into()
            });
        }
        if (self.kind == EventKind::Command) != self.command.is_some() {
            return Err("command goes with kind = \"command\" (and it requires one)".into());
        }
        let height_needed = matches!(
            self.command,
            Some(CommandName::Takeoff | CommandName::ChangeAltitude)
        );
        let reposition = self.command == Some(CommandName::Reposition);
        if (self.alt_m.is_some() && !(height_needed || reposition))
            || (height_needed && self.alt_m.is_none())
        {
            return Err(
                "alt_m goes with command = \"takeoff\" or \"change_altitude\" (which \
                 require one) or \"reposition\""
                    .into(),
            );
        }
        if self.north_m.is_some() != reposition || self.east_m.is_some() != reposition {
            return Err(
                "north_m and east_m go with command = \"reposition\" (and it requires both)".into(),
            );
        }
        let speed = self.command == Some(CommandName::ChangeSpeed);
        if (self.ground_speed_mps.is_some() && !(reposition || speed))
            || (speed && self.ground_speed_mps.is_none())
        {
            return Err(
                "ground_speed_mps goes with command = \"reposition\" or \"change_speed\" \
                 (which requires one)"
                    .into(),
            );
        }
        if speed
            && !self
                .ground_speed_mps
                .is_some_and(|v| finite_in(v, -1.0, 100.0))
        {
            return Err("change_speed: ground_speed_mps finite, -1..=100".into());
        }
        if reposition
            && ![self.north_m, self.east_m, self.alt_m, self.ground_speed_mps]
                .into_iter()
                .flatten()
                .all(|v| finite_in(v, -10_000.0, 10_000.0))
        {
            return Err("reposition: north_m, east_m, alt_m, ground_speed_mps finite".into());
        }
        let hop = self.command == Some(CommandName::ThrustHop);
        for (name, v) in [
            ("ceiling", self.ceiling),
            ("ramp_s", self.ramp_s),
            ("hold_s", self.hold_s),
        ] {
            if v.is_some() != hop {
                return Err(format!(
                    "{name} goes with command = \"thrust_hop\" (and it requires one)"
                ));
            }
        }
        let fault = self.kind == EventKind::MotorFault;
        if self.motor.is_some() != fault || self.scale.is_some() != fault {
            return Err(
                "motor and scale go with kind = \"motor_fault\" (and it requires both)".into(),
            );
        }
        if fault
            && !(self.motor.is_some_and(|m| m < sim_vehicles::MAX_MOTORS)
                && self.scale.is_some_and(|x| finite_in(x, 0.0, 1.0)))
        {
            return Err("motor_fault: motor 0..7, scale [0, 1]".into());
        }
        if self.flight_mode.is_some() != (self.command == Some(CommandName::SetMode)) {
            return Err(
                "flight_mode goes with command = \"set_mode\" (and it requires one)".into(),
            );
        }
        let launch = self.kind == EventKind::Launch;
        if self.speed_mps.is_some() != launch {
            return Err("speed_mps goes with kind = \"launch\" (and it requires one)".into());
        }
        if launch && !self.speed_mps.is_some_and(|v| finite_in(v, 0.0, 50.0)) {
            return Err("launch: speed_mps within 0..50".into());
        }
        let mission = self.kind == EventKind::Mission;
        if self.items.is_some() != mission {
            return Err("items go with kind = \"mission\" (and it requires them)".into());
        }
        if let Some(items) = &self.items
            && (items.is_empty() || !items.iter().all(|i| i.valid()))
        {
            return Err("mission: at least one item, every value finite and in range".into());
        }
        let fence = self.kind == EventKind::Fence;
        if self.zones.is_some() != fence {
            return Err("zones go with kind = \"fence\" (and it requires them)".into());
        }
        if let Some(zones) = &self.zones
            && !zones.iter().all(FenceEntry::valid)
        {
            return Err("fence: every zone finite and in range, polygons of 3..64 vertices".into());
        }
        let rc = self.kind == EventKind::Rc;
        if self.sticks.is_some() != rc {
            return Err("sticks go with kind = \"rc\" (and it requires them)".into());
        }
        if rc
            && self
                .sticks
                .is_some_and(|s| s.iter().any(|v| !(800..=2200).contains(v)))
        {
            return Err("rc: sticks must be within 800..2200 µs".into());
        }
        if !sensor && (self.mode.is_some() || self.prob.is_some()) {
            return Err("mode/prob are only used with sensor events".into());
        }
        if !sensor {
            return Ok(());
        }
        let offset = self.mode == Some(FaultMode::Offset);
        let gnss = self.target == Some(Target::Gnss0);
        let mag = self.target == Some(Target::Mag0);
        if (offset && gnss) != self.offset_m.is_some()
            || (offset && mag) != self.heading_deg.is_some()
        {
            return Err("offset_m goes with an offset of gnss0, heading_deg with one of mag0 (and each requires it)".into());
        }
        if self.rate_mps.is_some()
            && !(offset
                && gnss
                && self
                    .rate_mps
                    .is_some_and(|r| r.iter().all(|v| finite_in(*v, -50.0, 50.0))))
        {
            return Err("rate_mps goes with an offset of gnss0, within 50 m/s".into());
        }
        if offset
            && !(self
                .offset_m
                .is_some_and(|o| o.iter().all(|v| finite_in(*v, -10_000.0, 10_000.0)))
                || self
                    .heading_deg
                    .is_some_and(|d| finite_in(d, -180.0, 180.0)))
        {
            return Err("offset: gnss0 offset_m within 10 km, mag0 heading_deg within 180".into());
        }
        match (self.kind, self.mode, self.prob) {
            (EventKind::SensorRestore, None, None) => Ok(()),
            (EventKind::SensorRestore, ..) => Err("sensor_restore takes no mode/prob".into()),
            (EventKind::SensorFault, None, _) => Err("sensor_fault requires mode".into()),
            (EventKind::SensorFault, Some(FaultMode::Dropout), Some(p)) => {
                if finite_in(p, 0.0, 1.0) {
                    Ok(())
                } else {
                    Err(format!("prob must be in [0, 1]: {p}"))
                }
            }
            (EventKind::SensorFault, Some(FaultMode::Dropout), None) => {
                Err("dropout requires prob".into())
            }
            (EventKind::SensorFault, Some(_), Some(_)) => {
                Err("prob is only used with dropout".into())
            }
            (EventKind::SensorFault, Some(FaultMode::Corrupt), None)
                if self.target != Some(Target::Imu0) =>
            {
                Err("corrupt is only modelled for imu0 for now".into())
            }
            (EventKind::SensorFault, Some(_), None) => Ok(()),
            (
                EventKind::Command
                | EventKind::GcsLinkUp
                | EventKind::GcsLinkDown
                | EventKind::MotorFault
                | EventKind::Rc
                | EventKind::RcOff
                | EventKind::Launch
                | EventKind::Mission
                | EventKind::Fence
                | EventKind::Param
                | EventKind::RemoteId
                | EventKind::RemoteIdOff
                | EventKind::ClockJump,
                ..,
            ) => Ok(()),
        }
    }

    fn apply(&self, sim: &mut Sim, origin: &GeoOrigin) {
        if inputs::apply(self, sim) {
            return;
        }
        let target = match (self.kind, self.target) {
            (EventKind::Command, _) => {
                let c = match self.command {
                    Some(CommandName::Arm) => Command::Arm,
                    Some(CommandName::Disarm) => Command::Disarm,
                    Some(CommandName::Takeoff) => Command::Takeoff {
                        alt_m: self.alt_m.unwrap_or(f32::NAN),
                    },
                    Some(CommandName::Land) => Command::Land,
                    Some(CommandName::ThrustHop) => Command::ThrustHop {
                        ceiling: self.ceiling.unwrap_or(f32::NAN),
                        ramp_s: self.ramp_s.unwrap_or(f32::NAN),
                        hold_s: self.hold_s.unwrap_or(f32::NAN),
                    },
                    Some(CommandName::SetMode) => match self.flight_mode {
                        Some(m) => Command::SetMode(m.mode()),
                        // Validation rejects this.
                        None => return,
                    },
                    Some(CommandName::Return) => Command::ReturnToLaunch,
                    Some(CommandName::MissionStart) => Command::MissionStart { from_item: 0 },
                    Some(CommandName::Reposition) => {
                        let (lat_1e7, lon_1e7) = ne_to_global(
                            origin,
                            self.north_m.unwrap_or(0.0),
                            self.east_m.unwrap_or(0.0),
                        );
                        Command::Reposition {
                            lat_1e7,
                            lon_1e7,
                            alt_m: self.alt_m.unwrap_or(f32::NAN),
                            amsl: false,
                            speed_mps: self.ground_speed_mps.unwrap_or(f32::NAN),
                            yaw_rad: f32::NAN,
                        }
                    }
                    Some(CommandName::ChangeAltitude) => Command::ChangeAltitude {
                        alt_m: self.alt_m.unwrap_or(f32::NAN),
                        amsl: false,
                    },
                    Some(CommandName::ChangeSpeed) => Command::ChangeSpeed {
                        speed_mps: self.ground_speed_mps.unwrap_or(f32::NAN),
                    },
                    // Validation rejects this.
                    None => return,
                };
                sim.send_command(c);
                return;
            }
            (EventKind::Rc, _) => {
                sim.set_rc(self.sticks);
                return;
            }
            (EventKind::RcOff, _) => {
                sim.set_rc(None);
                return;
            }
            (EventKind::Launch, _) => {
                sim.launch(self.speed_mps.unwrap_or(0.0));
                return;
            }
            (EventKind::Mission, _) => {
                let items = self.items.as_deref().unwrap_or(&[]);
                sim.upload_mission(items.iter().map(|i| i.item(origin)).collect());
                return;
            }
            (EventKind::Fence, _) => {
                let mut items = Vec::new();
                for z in self.zones.as_deref().unwrap_or(&[]) {
                    z.push_items(origin, &mut items);
                }
                sim.upload_fence(items);
                return;
            }
            (EventKind::GcsLinkUp, _) => {
                sim.set_gcs_link(true);
                return;
            }
            (EventKind::GcsLinkDown, _) => {
                sim.set_gcs_link(false);
                return;
            }
            (EventKind::MotorFault, _) => {
                if let (Some(m), Some(x)) = (self.motor, self.scale)
                    && let Some(k) = sim.vehicle_mut().params.thrust_scale.get_mut(m)
                {
                    *k = x;
                }
                return;
            }
            (_, Some(t)) => t,
            // Validation rejects this.
            (_, None) => return,
        };
        let s = sim.sensors_mut();
        let c = match target {
            Target::Imu0 => &mut s.imu.cfg.common,
            Target::Baro0 => &mut s.baro.cfg.common,
            Target::Gnss0 => &mut s.gnss.cfg.common,
            Target::Mag0 => &mut s.mag.cfg.common,
        };
        match (self.kind, self.mode) {
            (EventKind::SensorRestore, _) => {
                c.enabled = true;
                c.dropout_prob = 0.0;
                if target == Target::Imu0 {
                    sim.set_imu_corrupt(false);
                }
                if target == Target::Gnss0 {
                    sim.sensors_mut().gnss.cfg.offset_m = [0.0; 2];
                    sim.sensors_mut().gnss.cfg.offset_rate_mps = [0.0; 2];
                }
                if target == Target::Mag0 {
                    sim.sensors_mut().mag.cfg.heading_offset_rad = 0.0;
                }
            }
            (EventKind::SensorFault, Some(FaultMode::Offset)) => {
                let s = sim.sensors_mut();
                if let Some(o) = self.offset_m {
                    s.gnss.cfg.offset_m = o;
                    s.gnss.cfg.offset_rate_mps = self.rate_mps.unwrap_or([0.0; 2]);
                }
                if let Some(d) = self.heading_deg {
                    s.mag.cfg.heading_offset_rad = d.to_radians();
                }
            }
            (EventKind::SensorFault, Some(FaultMode::Off)) => c.enabled = false,
            (EventKind::SensorFault, Some(FaultMode::Dropout)) => {
                c.dropout_prob = self.prob.unwrap_or(0.0);
            }
            (EventKind::SensorFault, Some(FaultMode::Corrupt)) => sim.set_imu_corrupt(true),
            // Validation rejects these; the others returned above.
            (EventKind::SensorFault, None)
            | (
                EventKind::Command
                | EventKind::GcsLinkUp
                | EventKind::GcsLinkDown
                | EventKind::MotorFault
                | EventKind::Rc
                | EventKind::RcOff
                | EventKind::Launch
                | EventKind::Mission
                | EventKind::Fence
                | EventKind::Param
                | EventKind::RemoteId
                | EventKind::RemoteIdOff
                | EventKind::ClockJump,
                _,
            ) => {}
        }
    }
}

impl Assert {
    fn validate(&self) -> Result<(), String> {
        let c = self.check;
        let reject = |field: &str, present: bool| {
            if present {
                Err(format!("{field} is not used for {}", c.name()))
            } else {
                Ok(())
            }
        };
        reject("equals", self.equals.is_some() && c != Check::Mode)?;
        reject("sensor", self.sensor.is_some() && c != Check::Samples)?;
        reject("severity", self.severity.is_some() && c != Check::Events)?;
        reject("event", self.event.is_some() && c != Check::Events)?;
        reject(
            "min/max",
            !c.takes_range() && (self.min.is_some() || self.max.is_some()),
        )?;
        reject(
            "after_touchdown_s",
            self.after_touchdown_s.is_some()
                && matches!(
                    c,
                    Check::TouchdownTimeS
                        | Check::TouchdownSpeedMps
                        | Check::NoTouchdown
                        | Check::TouchdownHomeDistM
                ),
        )?;
        if c == Check::Mode && self.equals.is_none() {
            return Err("mode requires equals".into());
        }
        if c == Check::Samples && self.sensor.is_none() {
            return Err("samples requires sensor".into());
        }
        if c.takes_range() && self.min.is_none() && self.max.is_none() {
            return Err(format!("{} requires min or max", c.name()));
        }
        if self
            .after_touchdown_s
            .is_some_and(|d| !(0.0..=60.0).contains(&d))
        {
            return Err("after_touchdown_s must be within 0..60 s".into());
        }
        if [self.min, self.max, self.from_s, self.to_s]
            .into_iter()
            .flatten()
            .any(|v| !v.is_finite())
        {
            return Err("numeric fields must be finite".into());
        }
        if let (Some(a), Some(b)) = (self.min, self.max)
            && a > b
        {
            return Err(format!("min > max: {a} > {b}"));
        }
        if let (Some(a), Some(b)) = (self.from_s, self.to_s)
            && a > b
        {
            return Err(format!("from_s > to_s: {a} > {b}"));
        }
        Ok(())
    }

    fn in_window(&self, t_s: f32) -> bool {
        self.from_s.is_none_or(|a| t_s >= a) && self.to_s.is_none_or(|b| t_s <= b)
    }

    fn describe(&self) -> String {
        let mut s = String::from(self.check.name());
        if let Some(m) = self.equals {
            s += &format!(" == {m:?}");
        }
        if let Some(x) = self.sensor {
            s += &format!(" [{}]", x.name());
        }
        if let Some(x) = self.event {
            s += &format!(" [{x:?}]");
        }
        if let Some(x) = self.severity {
            s += &format!(" [{x:?}]");
        }
        if let Some(d) = self.after_touchdown_s {
            s += &format!(" [from touchdown + {d} s]");
        }
        match (self.min, self.max) {
            (Some(a), Some(b)) => s += &format!(" ∈ [{a}, {b}]"),
            (Some(a), None) => s += &format!(" ≥ {a}"),
            (None, Some(b)) => s += &format!(" ≤ {b}"),
            (None, None) => {}
        }
        if self.from_s.is_some() || self.to_s.is_some() {
            let f = |v: Option<f32>, d: &str| v.map_or_else(|| d.to_string(), |x| format!("{x}"));
            s += &format!(" @ {}..{} s", f(self.from_s, "start"), f(self.to_s, "end"));
        }
        s
    }
}

// ------------------------------------------------------------- run

/// Measurements accumulated in a check's window.
#[derive(Clone, Copy, Debug, Default)]
struct Acc {
    steps: u64,
    count: u64,
    max: Option<f32>,
    min: Option<f32>,
    touchdown: Option<(f32, f32)>,
    mode_violation: Option<(f32, FlightMode)>,
    last_mode: Option<FlightMode>,
    /// Horizontal position and heading at the start of the window.
    start: Option<(f32, f32, f32)>,
    /// Distance from home at the first touchdown in the window, m.
    touchdown_home: Option<f32>,
    /// `after_touchdown_s`: when the touchdown that opens the window was
    /// seen, s.
    touched_s: Option<f32>,
}

/// True heading of the body x axis, degrees.
fn true_yaw_deg(b: &sim_physics::BodyState) -> f32 {
    let x = b.att.rotate(V3::new(1.0, 0.0, 0.0));
    x.y.atan2(x.x).to_degrees()
}

/// `d` wrapped into `[-180, 180]`, degrees.
fn wrap_deg(mut d: f32) -> f32 {
    if d > 180.0 {
        d -= 360.0;
    } else if d < -180.0 {
        d += 360.0;
    }
    d
}

/// Horizontal error of the core's position estimate, m: the true position
/// is moved into the estimator's frame (its local origin is its first GNSS
/// solution, not the simulation origin).
#[allow(
    clippy::cast_precision_loss,
    reason = "the origin differences are small"
)]
fn position_error_m(rec: &StepRecord, origin: &GeoOrigin) -> f32 {
    let s = &rec.outputs.state;
    let m_per_1e7 = 6_378_137.0 * core::f32::consts::PI / 180.0 * 1e-7;
    let lat0 = (origin.lat_1e7 as f32 * 1e-7).to_radians();
    let dn = (s.origin_lat_1e7 - origin.lat_1e7) as f32 * m_per_1e7;
    let de = (s.origin_lon_1e7 - origin.lon_1e7) as f32 * m_per_1e7 * lat0.cos();
    let p = rec.truth.pos_ned_m;
    let (en, ee) = (p.x - dn - s.pos_ned_m.x, p.y - de - s.pos_ned_m.y);
    (en * en + ee * ee).sqrt()
}

/// Heading of the core's attitude estimate, degrees.
fn estimated_yaw_deg(q: &core_types::Quat) -> f32 {
    (2.0 * (q.w * q.z + q.x * q.y))
        .atan2(1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        .to_degrees()
}

/// The larger of the two, and `NaN` once either is: `f32::max` drops a
/// `NaN`, which would let a sample that is not a number pass every bound.
/// A `NaN` measurement is in no range, so the check fails.
fn fmax(a: Option<f32>, b: f32) -> Option<f32> {
    Some(match a {
        Some(a) if a.is_nan() || b.is_nan() => f32::NAN,
        Some(a) => a.max(b),
        None => b,
    })
}

/// As [`fmax`], the smaller.
fn fmin(a: Option<f32>, b: f32) -> Option<f32> {
    Some(match a {
        Some(a) if a.is_nan() || b.is_nan() => f32::NAN,
        Some(a) => a.min(b),
        None => b,
    })
}

/// The always-on check (DL255): what in this step is not a finite number
/// (`None`: nothing). A core that commands `NaN` for one step, or a plant
/// state that left the numbers, is a failed run whatever the scenario
/// asserts: the plant reads a `NaN` command as zero and no bound sees it.
fn non_finite(rec: &StepRecord) -> Option<String> {
    let a = &rec.outputs.actuators;
    let b = &rec.truth;
    let v3 = |v: V3| v.x.is_finite() && v.y.is_finite() && v.z.is_finite();
    let what = if let Some(i) = a.motors.iter().position(|m| !m.is_finite()) {
        format!("motor command {i} is {}", a.motors[i])
    } else if let Some(i) = a.servos.iter().position(|s| !s.is_finite()) {
        format!("servo command {i} is {}", a.servos[i])
    } else if !v3(b.pos_ned_m) {
        "the true position is not finite".to_owned()
    } else if !v3(b.vel_ned_mps) {
        "the true velocity is not finite".to_owned()
    } else if !v3(b.omega_body_rps) {
        "the true body rate is not finite".to_owned()
    } else if ![b.att.w, b.att.x, b.att.y, b.att.z]
        .iter()
        .all(|q| q.is_finite())
    {
        "the true attitude is not finite".to_owned()
    } else {
        return None;
    };
    #[allow(clippy::cast_precision_loss, reason = "the time is small")]
    let t_s = rec.t_us as f32 * 1e-6;
    Some(format!("at t = {t_s:.3} s {what}"))
}

impl Acc {
    #[allow(clippy::cast_precision_loss, reason = "the time is small")]
    fn update(&mut self, a: &Assert, rec: &StepRecord, origin: &GeoOrigin) {
        let t_s = rec.t_us as f32 * 1e-6;
        if !a.in_window(t_s) {
            return;
        }
        if let Some(d) = a.after_touchdown_s {
            if self.touched_s.is_none() && rec.impact_speed_mps.is_some() {
                self.touched_s = Some(t_s);
            }
            if self.touched_s.is_none_or(|at| t_s < at + d) {
                return;
            }
        }
        let o = &rec.outputs;
        self.steps += 1;
        self.last_mode = Some(o.mode);
        match a.check {
            Check::Mode => {
                if self.mode_violation.is_none()
                    && a.equals.is_some_and(|m| m != ModeName::of(o.mode))
                {
                    self.mode_violation = Some((t_s, o.mode));
                }
            }
            Check::Events => {
                let n = o
                    .events
                    .iter()
                    .filter(|(_, e)| {
                        a.event.is_none_or(|x| x == EventName::of(e))
                            && a.severity
                                .is_none_or(|x| x == SeverityName::of(e.severity()))
                    })
                    .count();
                self.count += n as u64;
            }
            Check::DroppedEvents => self.count += u64::from(o.events.dropped()),
            Check::Samples => {
                if let Some(s) = a.sensor {
                    self.count += u64::from(rec.sampled[s.index()]);
                }
            }
            Check::MaxAltM => self.max = fmax(self.max, rec.truth.altitude_m()),
            Check::MinAltM => self.min = fmin(self.min, rec.truth.altitude_m()),
            Check::TouchdownTimeS | Check::TouchdownSpeedMps | Check::NoTouchdown => {
                if let (None, Some(v)) = (self.touchdown, rec.impact_speed_mps) {
                    self.touchdown = Some((t_s, v));
                }
            }
            Check::MaxMotorCmd => {
                self.max = o.actuators.motors.iter().fold(self.max, |m, &x| fmax(m, x));
            }
            Check::MaxDriftM | Check::MaxYawChangeDeg => {
                let b = &rec.truth;
                let yaw = true_yaw_deg(b);
                let (x0, y0, yaw0) = *self
                    .start
                    .get_or_insert((b.pos_ned_m.x, b.pos_ned_m.y, yaw));
                let v = if a.check == Check::MaxDriftM {
                    let (dx, dy) = (b.pos_ned_m.x - x0, b.pos_ned_m.y - y0);
                    (dx * dx + dy * dy).sqrt()
                } else {
                    wrap_deg(yaw - yaw0).abs()
                };
                self.max = fmax(self.max, v);
            }
            Check::MaxHomeDistM => {
                let p = rec.truth.pos_ned_m;
                self.max = fmax(self.max, (p.x * p.x + p.y * p.y).sqrt());
            }
            Check::TouchdownHomeDistM => {
                if let (None, Some(_)) = (self.touchdown_home, rec.impact_speed_mps) {
                    let p = rec.truth.pos_ned_m;
                    self.touchdown_home = Some((p.x * p.x + p.y * p.y).sqrt());
                }
            }
            Check::MaxPosErrorM => {
                if o.state.flags.horizontal_position_valid {
                    self.max = fmax(self.max, position_error_m(rec, origin));
                }
            }
            Check::MaxHeadingErrorDeg => {
                if o.state.flags.heading_valid {
                    let d = wrap_deg(estimated_yaw_deg(&o.state.att) - true_yaw_deg(&rec.truth));
                    self.max = fmax(self.max, d.abs());
                }
            }
            Check::MaxTiltDeg => {
                let z = rec
                    .truth
                    .att
                    .rotate(V3::new(0.0, 0.0, 1.0))
                    .z
                    .clamp(-1.0, 1.0);
                self.max = fmax(self.max, z.acos().to_degrees());
            }
            Check::MaxTiltSpDeg | Check::MaxLateralThrust => {
                if let Some(q) = rec.att_sp {
                    // The world z of the body z axis of a unit quaternion.
                    let z = (1.0 - 2.0 * (q.x * q.x + q.y * q.y)).clamp(-1.0, 1.0);
                    let tilt = z.acos();
                    let v = if a.check == Check::MaxTiltSpDeg {
                        tilt.to_degrees()
                    } else {
                        let n = usize::from(o.actuators.motor_count).min(o.actuators.motors.len());
                        let mean = if n > 0 {
                            o.actuators.motors[..n].iter().sum::<f32>() / n as f32
                        } else {
                            0.0
                        };
                        mean * tilt.sin()
                    };
                    self.max = fmax(self.max, v);
                }
            }
            Check::MaxTiltTorqueNm => {
                let tq = rec.wrench.torque_body_nm;
                self.max = fmax(self.max, tq.x.hypot(tq.y));
            }
            Check::MaxPitchDeg | Check::MinPitchDeg | Check::MaxRollDeg | Check::MinRollDeg => {
                let (roll, pitch) = crate::plane::roll_pitch_deg(rec.truth.att);
                let v = if matches!(a.check, Check::MaxPitchDeg | Check::MinPitchDeg) {
                    pitch
                } else {
                    roll
                };
                if matches!(a.check, Check::MaxPitchDeg | Check::MaxRollDeg) {
                    self.max = fmax(self.max, v);
                } else {
                    self.min = fmin(self.min, v);
                }
            }
            Check::MaxAlphaDeg => {
                if let Some(air) = rec.air {
                    self.max = fmax(self.max, air.alpha_rad.to_degrees());
                }
            }
            Check::MaxAirspeedMps => {
                if let Some(air) = rec.air {
                    self.max = fmax(self.max, air.airspeed_mps);
                }
            }
            Check::MinAirspeedMps => {
                if let Some(air) = rec.air {
                    self.min = fmin(self.min, air.airspeed_mps);
                }
            }
        }
    }

    /// The verdict and the text of the measured value.
    fn verdict(&self, a: &Assert) -> (Verdict, String) {
        // No step was looked at: nothing could have failed the check. With
        // `after_touchdown_s` the missing touchdown is itself the failure.
        if self.steps == 0 && a.after_touchdown_s.is_none() {
            return (Verdict::NoEvidence, "no steps in the window".into());
        }
        let (passed, measured) = self.judged(a);
        let v = if passed {
            Verdict::Passed
        } else {
            Verdict::Failed
        };
        (v, measured)
    }

    /// `(passed, text of the measured value)`.
    #[allow(clippy::cast_precision_loss, reason = "the counters are below 2^24")]
    fn judged(&self, a: &Assert) -> (bool, String) {
        if self.steps == 0 {
            return (false, "no steps in the window".into());
        }
        let range = |v: f32| a.min.is_none_or(|m| v >= m) && a.max.is_none_or(|m| v <= m);
        let num = |v: Option<f32>| match v {
            // Small values (torques of a 30 g vehicle) in three figures.
            Some(v) if v != 0.0 && v.abs() < 0.01 => (range(v), format!("{v:.3e}")),
            Some(v) => (range(v), format!("{v:.3}")),
            None => (false, "no measurement".into()),
        };
        match a.check {
            Check::Mode => match (self.mode_violation, self.last_mode) {
                // Every step if a window is given; only the last step otherwise.
                (Some((t, m)), _) if a.from_s.is_some() || a.to_s.is_some() => {
                    (false, format!("at t = {t:.3} s: {:?}", ModeName::of(m)))
                }
                (_, Some(m)) => (
                    a.equals == Some(ModeName::of(m)),
                    format!("{:?}", ModeName::of(m)),
                ),
                (_, None) => (false, "no measurement".into()),
            },
            Check::Events | Check::DroppedEvents | Check::Samples => {
                (range(self.count as f32), self.count.to_string())
            }
            Check::MaxAltM
            | Check::MaxMotorCmd
            | Check::MaxTiltDeg
            | Check::MaxDriftM
            | Check::MaxYawChangeDeg
            | Check::MaxHomeDistM
            | Check::MaxPosErrorM
            | Check::MaxHeadingErrorDeg
            | Check::MaxTiltSpDeg
            | Check::MaxLateralThrust
            | Check::MaxTiltTorqueNm
            | Check::MaxPitchDeg
            | Check::MaxRollDeg
            | Check::MaxAlphaDeg
            | Check::MaxAirspeedMps => num(self.max),
            Check::TouchdownHomeDistM => num(self.touchdown_home),
            Check::MinAltM | Check::MinPitchDeg | Check::MinRollDeg | Check::MinAirspeedMps => {
                num(self.min)
            }
            Check::TouchdownTimeS => num(self.touchdown.map(|(t, _)| t)),
            Check::TouchdownSpeedMps => num(self.touchdown.map(|(_, v)| v)),
            Check::NoTouchdown => match self.touchdown {
                None => (true, "no touchdown".into()),
                Some((t, v)) => (false, format!("t = {t:.3} s, {v:.2} m/s")),
            },
        }
    }
}

/// What a check, or a run, came to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Verdict {
    /// Looked at, and held.
    Passed,
    /// Looked at, and did not hold.
    Failed,
    /// Nothing was looked at that could have failed it: the scenario is
    /// invalid, not passed (DL256).
    NoEvidence,
}

/// The result of a check.
#[derive(Clone, Debug)]
pub struct AssertResult {
    /// Readable description.
    pub description: String,
    /// Whether it passed.
    pub passed: bool,
    /// The verdict: `passed` apart, a check that did not pass either
    /// failed or had nothing to look at.
    pub verdict: Verdict,
    /// Measured value.
    pub measured: String,
}

/// Run report of a scenario.
#[derive(Clone, Debug)]
pub struct Report {
    /// Scenario name.
    pub name: String,
    /// Number of events applied.
    pub events_applied: usize,
    /// Number of events the scenario gives.
    pub events_given: usize,
    /// The always-on check: the first value that was not a finite number
    /// (a motor or servo command, the plant's state). The run stopped
    /// there and failed.
    pub fault: Option<String>,
    /// Run summary.
    pub summary: Summary,
    /// Check results, in file order.
    pub results: Vec<AssertResult>,
}

impl Report {
    /// Whether the run is a pass: every check passed on evidence, every
    /// event was applied and every number was finite.
    #[must_use]
    pub fn passed(&self) -> bool {
        self.verdict() == Verdict::Passed
    }

    /// The run's verdict. A failure outranks missing evidence; a run with
    /// no check, with a check that looked at nothing, or with an event
    /// that was never applied did not show what it says it shows.
    #[must_use]
    pub fn verdict(&self) -> Verdict {
        let any = |v| self.results.iter().any(|r| r.verdict == v);
        if self.fault.is_some() || any(Verdict::Failed) {
            Verdict::Failed
        } else if self.results.is_empty()
            || any(Verdict::NoEvidence)
            || self.events_applied != self.events_given
        {
            Verdict::NoEvidence
        } else {
            Verdict::Passed
        }
    }
}

impl fmt::Display for Report {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let s = &self.summary;
        writeln!(
            f,
            "{} — {:.3} s ({} steps), {} events applied",
            self.name, s.sim_time_s, s.steps, self.events_applied
        )?;
        writeln!(
            f,
            "  samples (imu/baro/gnss/mag): {:?}, events (info/warning/critical): {:?}",
            s.samples, s.events
        )?;
        if let Some(what) = &self.fault {
            writeln!(f, "  [FAILED] every number finite → {what}; run stopped")?;
        }
        for r in &self.results {
            let tag = match r.verdict {
                Verdict::Passed => "PASSED",
                Verdict::Failed => "FAILED",
                Verdict::NoEvidence => "NO EVIDENCE",
            };
            writeln!(f, "  [{tag}] {} → {}", r.description, r.measured)?;
        }
        if self.results.is_empty() {
            writeln!(f, "  [NO EVIDENCE] the scenario has no check")?;
        }
        if self.fault.is_none() && self.events_applied != self.events_given {
            writeln!(
                f,
                "  [NO EVIDENCE] {} of {} events were never applied",
                self.events_given - self.events_applied,
                self.events_given
            )?;
        }
        Ok(())
    }
}

impl Header {
    /// The core's parameter table at boot: the defaults with `params` set
    /// on them (a value is taken as the parameter's own type); `None`
    /// without `params`.
    ///
    /// # Errors
    ///
    /// An unknown name, a value that is not of the parameter's type (a
    /// fraction for an integer), or one the table refuses.
    pub fn boot_params(&self) -> Result<Option<core_autopilot::params::Params>, String> {
        use core_autopilot::params::{Params, Table};
        if self.params.is_empty() {
            return Ok(None);
        }
        let mut p = Params::DEFAULT;
        for (name, &v) in &self.params {
            let def = p
                .index_of(&core_types::ParamId::from_name(name))
                .and_then(|i| Params::DEFS.get(i))
                .map(|d| &d.param)
                .ok_or_else(|| format!("scenario.params: unknown parameter {name}"))?;
            #[allow(
                clippy::cast_possible_truncation,
                clippy::float_cmp,
                reason = "an exact integer is checked"
            )]
            let value = match def.default {
                ParamValue::F32(_) => ParamValue::F32(v),
                ParamValue::I32(_) if v == (v as i32) as f32 => ParamValue::I32(v as i32),
                ParamValue::Bool(_) if v == 0.0 || v == 1.0 => ParamValue::Bool(v == 1.0),
                _ => return Err(format!("scenario.params: {name} = {v} is not its type")),
            };
            p.set(&core_types::ParamId::from_name(name), value, false)
                .map_err(|e| format!("scenario.params: {name} = {v}: {e:?}"))?;
        }
        Ok(Some(p))
    }

    /// Runner configuration.
    #[must_use]
    pub fn sim_config(&self) -> SimConfig {
        let d = SimConfig::default();
        // Validated in `parse`; a run of an unvalidated header boots the
        // defaults.
        let params = self.boot_params().ok().flatten();
        let [n, e, dn] = self.wind_ned_mps;
        SimConfig {
            duration_s: self.duration_s,
            seed: self.seed,
            initial_alt_m: self.initial_alt_m,
            rate_hz: self.rate_hz.unwrap_or(d.rate_hz),
            env: sim_physics::Environment {
                wind_ned_mps: V3::new(n, e, dn),
                ground_yaw_friction_nms: self.plant.and_then(|p| p.yaw_friction_nms),
                ..d.env
            },
            quad: {
                let mut q = match self.vehicle {
                    // A plane flies its own plant; the quad stays idle.
                    Vehicle::QuadX2kg | Vehicle::Plane | Vehicle::FlyingWing => {
                        sim_vehicles::QuadParams::quad_x_2kg()
                    }
                    Vehicle::QuadNano => sim_vehicles::QuadParams::quad_nano(),
                };
                if let Some(p) = self.plant {
                    if let Some(t) = p.thrust_scale {
                        q.thrust_scale[..4].copy_from_slice(&t);
                    }
                    if let Some([x, y, z]) = p.cg_offset_m {
                        q.cg_offset_m = V3::new(x, y, z);
                    }
                    if let Some(k) = p.yaw_per_thrust_m {
                        q.yaw_torque_per_thrust_m = k;
                    }
                    if let Some(t) = p.motor_tau_s {
                        q.motor_tau_s = t;
                    }
                    if let Some(k) = p.drag_ns_per_m {
                        q.drag_ns_per_m = k;
                    }
                }
                q
            },
            gust: self.gust.map_or(d.gust, |g| GustConfig {
                sigma_mps: g.sigma_mps,
                tau_s: g.tau_s,
            }),
            compliance: ComplianceConfig {
                remote_id_required: self.remote_id_required,
                ..self.geofence.map_or(d.compliance, |f| ComplianceConfig {
                    geofence: f.config(),
                    ..ComplianceConfig::sitl()
                })
            },
            params,
            floor_tilt_rad: self
                .plant
                .and_then(|p| p.floor_tilt_deg)
                .map_or([0.0; 2], |[r, p]| [r.to_radians(), p.to_radians()]),
            baro_wash: crate::BaroWash {
                pa_per_cmd: self.plant.and_then(|p| p.baro_wash_pa).unwrap_or(0.0),
                height_m: self.plant.and_then(|p| p.baro_wash_height_m).unwrap_or(0.5),
                tau_s: self.plant.and_then(|p| p.baro_wash_tau_s).unwrap_or(0.0),
            },
            imu_vibration: crate::ImuVibration {
                bias_mps2_per_cmd: self
                    .plant
                    .and_then(|p| p.accel_vib_bias_mps2)
                    .map_or(V3::ZERO, |[x, y, z]| V3::new(x, y, z)),
                noise_mps2_per_cmd: self
                    .plant
                    .and_then(|p| p.accel_vib_noise_mps2)
                    .unwrap_or(0.0),
            },
            plane: self.vehicle.plane(),
            held: self.vehicle.plane().is_some(),
            battery: self.battery.map(|b| sim_vehicles::battery::BatteryParams {
                cells: b.cells,
                charge: b.charge,
                capacity_ah: b.capacity_ah,
                ..sim_vehicles::battery::BatteryParams::lipo_4s_5ah()
            }),
            ..d
        }
    }
}

/// Runs the scenario; writes an input-complete log if `log` is given.
///
/// # Errors
///
/// If the log cannot be written.
#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "durations and times passed validation: positive and bounded"
)]
pub fn run(sc: &Scenario, log: Option<Box<dyn Write>>) -> io::Result<Report> {
    let cfg = sc.scenario.sim_config();
    let mut sim = Sim::new(cfg);
    if let Some([x, y, z]) = sc.scenario.plant.and_then(|p| p.accel_offset_mps2) {
        sim.sensors_mut().imu.cfg.accel_offset_mps2 = V3::new(x, y, z);
    }
    if let Some(p) = sc.scenario.plant {
        let g = &mut sim.sensors_mut().gnss.cfg;
        if let Some(s) = p.gnss_drift_m {
            g.drift_sigma_m = s;
        }
        if let Some(t) = p.gnss_drift_tau_s {
            g.drift_tau_s = t;
        }
    }
    if let Some(w) = log {
        sim.set_log(w)?;
    }
    let steps = (cfg.duration_s * cfg.rate_hz) as u64;
    let event_us: Vec<u64> = sc
        .events
        .iter()
        .map(|e| (e.t_s * 1e6).round() as u64)
        .collect();
    let mut next = 0;
    let mut accs = vec![Acc::default(); sc.asserts.len()];
    let mut sum = Summary::start(&sim);
    let mut fault = None;
    for k in 0..steps {
        let t_us = k * sim.period_us;
        while next < sc.events.len() && event_us[next] <= t_us {
            sc.events[next].apply(&mut sim, &cfg.origin);
            next += 1;
        }
        let rec = sim.step();
        sum.record(&rec);
        for (acc, a) in accs.iter_mut().zip(&sc.asserts) {
            acc.update(a, &rec, &cfg.origin);
        }
        fault = non_finite(&rec);
        if fault.is_some() {
            break;
        }
    }
    sum.finish(&sim);
    sim.finish_log()?;
    let results = accs
        .iter()
        .zip(&sc.asserts)
        .map(|(acc, a)| {
            let (verdict, measured) = acc.verdict(a);
            AssertResult {
                description: a.describe(),
                passed: verdict == Verdict::Passed,
                verdict,
                measured,
            }
        })
        .collect();
    Ok(Report {
        name: sc.scenario.name.clone(),
        events_applied: next,
        events_given: sc.events.len(),
        fault,
        summary: sum,
        results,
    })
}

#[path = "scenario_fence.rs"]
mod fence;

#[path = "scenario_inputs.rs"]
mod inputs;
pub use fence::FenceEntry;

#[cfg(test)]
#[path = "scenario_tests.rs"]
mod tests;
