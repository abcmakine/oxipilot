// SPDX-License-Identifier: BSD-3-Clause
//! Common types of the autopilot core.
//!
//! This crate defines the language that all layers of the core speak: time,
//! sensor samples, state, actuator commands and the `Inputs`/`Outputs`
//! contract.
//!
//! # Binding constraints
//!
//! - **Zero mandatory dependencies.** Only `core` is used. `serde` is an
//!   optional feature and is enabled for host tools (log decoder, scenario reader);
//!   it does not enter the Tier 0 firmware.
//! - **`no_std`, no allocation.** All collections are fixed-size.
//! - **Time is an argument, not a call** (ADR-0003). This crate deliberately
//!   does *not* offer a `now()`-like function: [`Timestamp`] can only
//!   be given from outside. This single constraint is what makes it possible to run SITL accelerated and to
//!   replay input-complete logs.
//! - **`f32` discipline.** The F405 FPU is single precision; `f64`
//!   is not used in the core. Geographic coordinates are therefore kept integer-scaled
//!   (see [`GnssFix`]).
//!
//! # Unit notation
//!
//! For scalar units, a **field name suffix** is used instead of a newtype
//! wrapper (`gyro_rps`, `accel_mps2`, `pressure_pa`). This is consistent with embedded autopilot
//! practice and does not create newtype friction in matrix/vector math.
//! The unit is always explicit in the field name and in the doc comment.
#![no_std]
#![forbid(unsafe_code)]
#![deny(missing_docs)]

pub mod actuator;
pub mod command;
pub mod compliance;
pub mod event;
pub mod geo;
pub mod io;
pub mod limits;
pub mod mission;
pub mod mode;
pub mod nav;
#[cfg(feature = "nn")]
pub mod nn;
pub mod param;
pub mod plan;
pub mod rc;
pub mod reset;
pub mod sensor;
pub mod state;
pub mod time;
pub mod vec;
pub mod vehicle_spec;

pub use actuator::{ActuatorSet, SaturationFlags};
pub use command::{Command, CommandSource, StampedCommand};
pub use compliance::{
    ComplianceConfig, ComplianceVerdict, FenceAction, GeofenceConfig, GeofenceVerdict,
    RemoteIdReport, RemoteIdStatus, TrafficServiceStatus,
};
pub use event::{
    Event, EventQueue, HopEnd, MagCalOutcome, RejectReason, RestartReason, SensorKind, Severity,
};
pub use io::{Inputs, Outputs};
pub use limits::*;
pub use mission::{MissionError, MissionItem};
pub use mode::{ControlMode, FlightMode};
pub use nav::{NavProfile, ReturnEnd, Setpoint, SetpointKind, SetpointTriplet};
#[cfg(feature = "nn")]
pub use nn::{
    NN_OBS_MAX, NN_OUT_MAX, NN_PORTS, NN_TERM_MAX, NnPort, NnPortState, NnPortStatus, NnResult,
    NnSnapshot,
};
pub use param::{ParamId, ParamUpdate, ParamValue};
pub use plan::{FenceItem, FenceShape, PlanKind, RallyPoint, fence_plan_break};
pub use rc::{LinkQuality, RcInput};
pub use reset::ResetCause;
pub use sensor::{
    AirspeedSample, BaroSample, BatterySample, ESC_PERIOD_STOPPED_US, EscRpmSample,
    GYRO_PLAUSIBLE_RPS, GnssFix, GnssFixType, ImuSample, MAX_ESC_OUTPUTS, MagSample, RangeSample,
    SensorId, erpm_of_period, mechanical_rpm,
};
pub use state::{State, StateFlags};
pub use time::{Duration, Timestamp};
pub use vec::{Quat, Vec3};
pub use vehicle_spec::{DofSpec, Domain, Wrench};
