// SPDX-License-Identifier: GPL-3.0-or-later
//! The autopilot's parameter table (schema).
//!
//! Order is part of the log and MAVLink schema (`param_index`); append new
//! parameters at the end. Names are Oxipilot's own; where a PX4 parameter
//! has the same cause and effect it is named in the description.

use core_types::{Duration, ParamValue};
use oxi_params::{ParamDef, ParamSet};

/// Number of parameters.
pub const COUNT: usize = 26;

/// Parameter set of this autopilot.
pub type Params = ParamSet<COUNT>;

/// Stabilize: maximum tilt.
pub const STAB_TILT_MAX: usize = 0;
/// Stabilize/AltHold: yaw rate at full stick.
pub const STAB_YAW_RATE: usize = 1;
/// AltHold: climb rate at full stick.
pub const ALT_VEL_UP: usize = 2;
/// AltHold: descent rate at full stick.
pub const ALT_VEL_DOWN: usize = 3;
/// PositionHold: horizontal speed at full stick.
pub const POS_VEL_MAX: usize = 4;
/// PositionHold/Return: maximum tilt.
pub const POS_TILT_MAX: usize = 5;
/// Return: height above home to return at.
pub const RTL_RETURN_ALT: usize = 6;
/// Return: loiter over home before landing.
pub const RTL_LOITER_T: usize = 7;
/// Return: climb rate.
pub const RTL_CLIMB_VEL: usize = 8;
/// Failsafe: hold before the action.
pub const FS_HOLD_T: usize = 9;
/// Failsafe: descent rate.
pub const FS_DESCENT_VEL: usize = 10;
/// Idle on the ground this long: disarm.
pub const DISARM_IDLE_T: usize = 11;
/// RC frames missing this long: RC lost.
pub const RC_TIMEOUT_T: usize = 12;
/// Bench profile at the next boot (the platform reads it before it builds
/// the compliance configuration).
pub const BENCH_PROFILE: usize = 13;
/// Video transmitter flight power, mW. Read by the platform's VTX task;
/// the core does not use it (one table for every parameter, as in
/// ArduPilot and PX4).
pub const VTX_POWER: usize = 14;
/// Video transmitter at its lowest power while disarmed (platform).
pub const VTX_LOW_DISARM: usize = 15;
/// Receiver protocol on the port with the RC role (ADR-0014).
pub const RC_PROTO: usize = 25;
/// `SER1_FUNC`: the first of six per-UART role choices (ADR-0014),
/// `SER_FUNC_FIRST + n - 1` for UART n. Read by the platform at boot.
pub const SER_FUNC_FIRST: usize = 16;
/// Take-off mass, kg.
pub const VEH_MASS: usize = 22;
/// Distance from the centre to a motor, m.
pub const VEH_ARM: usize = 23;
/// Thrust of one motor at full command, N.
pub const VEH_THRUST_MAX: usize = 24;

const fn f(
    name: &'static str,
    default: f32,
    min: f32,
    max: f32,
    disarmed_only: bool,
    unit: &'static str,
    doc: &'static str,
) -> ParamDef {
    ParamDef {
        name,
        default: ParamValue::F32(default),
        min,
        max,
        disarmed_only,
        unit,
        doc,
    }
}

/// The table.
pub static DEFS: [ParamDef; COUNT] = [
    f(
        "STAB_TILT_MAX",
        30.0,
        5.0,
        60.0,
        false,
        "deg",
        "Stabilize: tilt at full roll/pitch stick",
    ),
    f(
        "STAB_YAW_RATE",
        115.0,
        10.0,
        360.0,
        false,
        "deg/s",
        "Yaw rate at full yaw stick",
    ),
    f(
        "ALT_VEL_UP",
        2.5,
        0.5,
        8.0,
        false,
        "m/s",
        "AltHold: climb rate at full stick (PX4 MPC_Z_VEL_MAX_UP)",
    ),
    f(
        "ALT_VEL_DOWN",
        1.5,
        0.3,
        5.0,
        false,
        "m/s",
        "AltHold: descent rate at full stick (PX4 MPC_Z_VEL_MAX_DN)",
    ),
    f(
        "POS_VEL_MAX",
        5.0,
        0.5,
        15.0,
        false,
        "m/s",
        "PositionHold: speed at full stick",
    ),
    f(
        "POS_TILT_MAX",
        25.0,
        5.0,
        45.0,
        false,
        "deg",
        "PositionHold/Return: maximum tilt (PX4 MPC_TILTMAX_AIR)",
    ),
    f(
        "RTL_RETURN_ALT",
        10.0,
        2.0,
        120.0,
        false,
        "m",
        "Return: height above home (PX4 RTL_RETURN_ALT)",
    ),
    f(
        "RTL_LOITER_T",
        2.0,
        0.0,
        60.0,
        false,
        "s",
        "Return: loiter over home before landing",
    ),
    f(
        "RTL_CLIMB_VEL",
        2.5,
        0.5,
        8.0,
        false,
        "m/s",
        "Return: climb rate",
    ),
    f(
        "FS_HOLD_T",
        5.0,
        0.0,
        30.0,
        false,
        "s",
        "Failsafe: hold before the action (PX4 COM_FAIL_ACT_T)",
    ),
    f(
        "FS_DESCENT_VEL",
        0.7,
        0.3,
        3.0,
        false,
        "m/s",
        "Failsafe/Return: landing descent rate",
    ),
    f(
        "DISARM_IDLE_T",
        5.0,
        1.0,
        60.0,
        false,
        "s",
        "Disarm after idling on the ground (PX4 COM_DISARM_LAND)",
    ),
    f(
        "RC_TIMEOUT_T",
        0.5,
        0.1,
        5.0,
        true,
        "s",
        "RC lost after this long without frames (PX4 COM_RC_LOSS_T)",
    ),
    ParamDef {
        name: "BENCH_PROFILE",
        default: ParamValue::Bool(false),
        min: 0.0,
        max: 1.0,
        disarmed_only: true,
        unit: "",
        doc: "Bench profile from the next boot: no Remote ID, motors capped, timed arm",
    },
    ParamDef {
        name: "VTX_POWER",
        default: ParamValue::I32(25),
        min: 0.0,
        max: 1000.0,
        disarmed_only: false,
        unit: "mW",
        doc: "VTX power when armed, rounded down to a level the VTX has (ArduPilot VTX_POWER); 25 mW is the 5.8 GHz limit in TR/EU",
    },
    ParamDef {
        name: "VTX_LOW_DISARM",
        default: ParamValue::Bool(true),
        min: 0.0,
        max: 1.0,
        disarmed_only: false,
        unit: "",
        doc: "VTX at its lowest power while disarmed (Betaflight vtx_low_power_disarm)",
    },
    ParamDef {
        name: "SER1_FUNC",
        default: ParamValue::I32(-1),
        min: -1.0,
        max: 4.0,
        disarmed_only: true,
        unit: "",
        doc: "UART1 role from the next boot: -1 board default, 0 none, 1 telemetry (MAVLink 2), 2 RC receiver, 3 GPS, 4 VTX",
    },
    ParamDef {
        name: "SER2_FUNC",
        default: ParamValue::I32(-1),
        min: -1.0,
        max: 4.0,
        disarmed_only: true,
        unit: "",
        doc: "UART2 role from the next boot: -1 board default, 0 none, 1 telemetry (MAVLink 2), 2 RC receiver, 3 GPS, 4 VTX",
    },
    ParamDef {
        name: "SER3_FUNC",
        default: ParamValue::I32(-1),
        min: -1.0,
        max: 4.0,
        disarmed_only: true,
        unit: "",
        doc: "UART3 role from the next boot: -1 board default, 0 none, 1 telemetry (MAVLink 2), 2 RC receiver, 3 GPS, 4 VTX",
    },
    ParamDef {
        name: "SER4_FUNC",
        default: ParamValue::I32(-1),
        min: -1.0,
        max: 4.0,
        disarmed_only: true,
        unit: "",
        doc: "UART4 role from the next boot: -1 board default, 0 none, 1 telemetry (MAVLink 2), 2 RC receiver, 3 GPS, 4 VTX",
    },
    ParamDef {
        name: "SER5_FUNC",
        default: ParamValue::I32(-1),
        min: -1.0,
        max: 4.0,
        disarmed_only: true,
        unit: "",
        doc: "UART5 role from the next boot: -1 board default, 0 none, 1 telemetry (MAVLink 2), 2 RC receiver, 3 GPS, 4 VTX",
    },
    ParamDef {
        name: "SER6_FUNC",
        default: ParamValue::I32(-1),
        min: -1.0,
        max: 4.0,
        disarmed_only: true,
        unit: "",
        doc: "UART6 role from the next boot: -1 board default, 0 none, 1 telemetry (MAVLink 2), 2 RC receiver, 3 GPS, 4 VTX",
    },
    f(
        "VEH_MASS",
        2.0,
        0.05,
        50.0,
        true,
        "kg",
        "Take-off mass with battery, from the next boot; the controller scales every motor command with it",
    ),
    f(
        "VEH_ARM",
        0.25,
        0.02,
        2.0,
        true,
        "m",
        "Distance from the centre to a motor axis, from the next boot (half the diagonal motor-to-motor size)",
    ),
    f(
        "VEH_THRUST_MAX",
        12.0,
        0.2,
        500.0,
        true,
        "N",
        "Thrust of one motor at full command, from the next boot (9.81 N per kgf on the motor's data sheet)",
    ),
    ParamDef {
        name: "RC_PROTO",
        default: ParamValue::I32(0),
        min: 0.0,
        max: 2.0,
        disarmed_only: true,
        unit: "",
        doc: "Receiver protocol on the RC port, from the next boot: 0 board default, 1 CRSF / ExpressLRS, 2 SBUS",
    },
];

/// The vehicle the table describes (`VEH_*`); read once at boot.
///
/// The moments of inertia are not asked for (few users can measure them):
/// they scale with mass and arm squared from the reference 2 kg / 0.25 m
/// vehicle, which is exact for geometrically similar frames.
#[must_use]
pub fn vehicle(p: &Params) -> core_vehicle::Vehicle {
    core_vehicle::Vehicle::QuadX(core_vehicle::QuadXParams::scaled(
        p.f32(VEH_MASS),
        p.f32(VEH_ARM),
        p.f32(VEH_THRUST_MAX),
    ))
}

/// A parameter in seconds as a [`Duration`].
#[must_use]
pub fn seconds(p: &Params, index: usize) -> Duration {
    let s = p.f32(index);
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "validated range, at most 60 s"
    )]
    let us = if s.is_finite() && s > 0.0 {
        (s * 1e6) as i64
    } else {
        0
    };
    Duration::from_micros(us)
}

/// A parameter in degrees as radians.
#[must_use]
pub fn radians(p: &Params, index: usize) -> f32 {
    p.f32(index).to_radians()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_default_is_valid_and_names_fit_mavlink() {
        let p = Params::new(&DEFS);
        for (i, d) in DEFS.iter().enumerate() {
            assert!(d.name.len() <= 16 && d.name.is_ascii(), "{}", d.name);
            let mut q = p;
            assert_eq!(
                q.set(&core_types::ParamId::from_name(d.name), d.default, false),
                Ok(i),
                "{}",
                d.name
            );
        }
    }

    #[test]
    fn default_vehicle_parameters_give_the_reference_vehicle() {
        let v = vehicle(&Params::new(&DEFS));
        assert_eq!(
            v,
            core_vehicle::Vehicle::QuadX(core_vehicle::QuadXParams::quad_x_2kg())
        );
    }

    #[test]
    fn a_light_vehicle_gets_proportionally_less_inertia() {
        let mut p = Params::new(&DEFS);
        for (name, v) in [
            ("VEH_MASS", 0.6),
            ("VEH_ARM", 0.11),
            ("VEH_THRUST_MAX", 9.0),
        ] {
            p.set(
                &core_types::ParamId::from_name(name),
                ParamValue::F32(v),
                false,
            )
            .unwrap();
        }
        let core_vehicle::Vehicle::QuadX(q) = vehicle(&p);
        assert!((q.mass_kg - 0.6).abs() < 1e-6 && (q.max_thrust_n - 9.0).abs() < 1e-6);
        // 0.02 * (0.6 / 2) * (0.11 / 0.25)^2
        assert!((q.inertia_kgm2.x - 0.001_161_6).abs() < 1e-6);
        assert!((q.inertia_kgm2.z - 2.0 * q.inertia_kgm2.x).abs() < 1e-7);
    }

    #[test]
    fn names_are_unique() {
        for (i, a) in DEFS.iter().enumerate() {
            assert!(DEFS[i + 1..].iter().all(|b| b.name != a.name), "{}", a.name);
        }
    }

    #[test]
    fn unit_helpers_convert() {
        let p = Params::new(&DEFS);
        assert_eq!(seconds(&p, FS_HOLD_T), Duration::from_millis(5000));
        assert!((radians(&p, STAB_TILT_MAX) - core::f32::consts::FRAC_PI_6).abs() < 1e-6);
    }
}
