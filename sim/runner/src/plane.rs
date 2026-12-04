// SPDX-License-Identifier: BSD-3-Clause
//! The plane in the SITL (ADR-0052 FW4): what the core is told about a
//! plane plant, and the true attitude the plane's checks read.
//!
//! The core learns the class and the layout as a board tells it, through
//! `FRAME_CLASS` and `FW_AIRFRAME`; nothing of the plant's size, mass or
//! coefficients (ADR-0030).

use core_autopilot::params::{Params, Table as _};
use core_types::{ParamId, ParamValue};
use sim_physics::Quat;
use sim_vehicles::plane::PlaneParams;

/// The core's vehicle for the plant `p`: a plane of its layout, `None`
/// in a build without the plane class.
#[must_use]
pub fn core_vehicle(p: &PlaneParams) -> Option<core_vehicle::Vehicle> {
    core_vehicle::Vehicle::from_plane(core_vehicle::PlaneParams::from_code(i32::from(
        p.airframe.code,
    )))
}

/// Sets the parameters a plane board boots with: the plane class and the
/// plant's layout.
pub fn set_class_params(table: &mut Params, p: &PlaneParams) {
    for (name, v) in [
        ("FRAME_CLASS", 1),
        ("FW_AIRFRAME", i32::from(p.airframe.code)),
    ] {
        let _ = table.set(&ParamId::from_name(name), ParamValue::I32(v), false);
    }
}

/// True roll and pitch of `q` (body to world), degrees: roll right wing
/// down positive, pitch nose up positive.
#[must_use]
pub fn roll_pitch_deg(q: Quat) -> (f32, f32) {
    let roll = (2.0 * (q.w * q.x + q.y * q.z)).atan2(1.0 - 2.0 * (q.x * q.x + q.y * q.y));
    let pitch = (2.0 * (q.w * q.y - q.z * q.x)).clamp(-1.0, 1.0).asin();
    (roll.to_degrees(), pitch.to_degrees())
}
