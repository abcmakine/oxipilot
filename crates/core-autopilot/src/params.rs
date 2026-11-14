// SPDX-License-Identifier: GPL-3.0-or-later
//! The autopilot's parameter table (schema).
//!
//! Order is part of the log and MAVLink schema (`param_index`); append new
//! parameters at the end. Names are Oxipilot's own; where a PX4 parameter
//! has the same cause and effect it is named in the description.

use core_types::{Duration, FlightMode, ParamValue};
use oxi_params::{ParamDef, ParamSet};

/// Number of parameters.
pub const COUNT: usize = 45;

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
pub const RC_PROTO: usize = 22;
/// `OUT1_FUNC`: the first of [`OUTPUTS`] per-output roles (ADR-0015).
pub const OUT_FUNC_FIRST: usize = 23;
/// Outputs a role can be given to.
pub const OUTPUTS: usize = 8;
/// Spin direction reversed, a bit per output (platform, ADR-0015).
pub const MOT_REV: usize = 31;
/// `RC_MAP_ROLL`, then pitch, throttle, yaw: 1-based receiver channels.
pub const RC_MAP_FIRST: usize = 32;
/// Arm switch channel, 1-based (0: none).
pub const RC_ARM_CH: usize = 36;
/// Mode switch channel, 1-based (0: none).
pub const RC_MODE_CH: usize = 37;
/// `RC_MODE1`: the first of [`MODE_POSITIONS`] modes of the mode switch.
pub const RC_MODE_FIRST: usize = 38;
/// Positions of the mode switch.
pub const MODE_POSITIONS: usize = 6;
/// Flight log content (platform, ADR-0013): 0 off, 1 normal, 2 replay.
pub const LOG_MODE: usize = 44;
/// `SER1_FUNC`: the first of six per-UART role choices (ADR-0014),
/// `SER_FUNC_FIRST + n - 1` for UART n. Read by the platform at boot.
pub const SER_FUNC_FIRST: usize = 16;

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
    ParamDef {
        name: "RC_PROTO",
        default: ParamValue::I32(0),
        min: 0.0,
        max: 2.0,
        disarmed_only: true,
        unit: "",
        doc: "Receiver protocol on the RC port, from the next boot: 0 board default, 1 CRSF / ExpressLRS, 2 SBUS",
    },
    ParamDef {
        name: "OUT1_FUNC",
        default: ParamValue::I32(-1),
        min: -1.0,
        max: 8.0,
        disarmed_only: true,
        unit: "",
        doc: "Output M1 role from the next boot: -1 board default, 0 none, 1..8 motor position of the frame (quad X: 1 front right, 2 rear left, 3 front left, 4 rear right)",
    },
    ParamDef {
        name: "OUT2_FUNC",
        default: ParamValue::I32(-1),
        min: -1.0,
        max: 8.0,
        disarmed_only: true,
        unit: "",
        doc: "Output M2 role from the next boot: -1 board default, 0 none, 1..8 motor position of the frame (quad X: 1 front right, 2 rear left, 3 front left, 4 rear right)",
    },
    ParamDef {
        name: "OUT3_FUNC",
        default: ParamValue::I32(-1),
        min: -1.0,
        max: 8.0,
        disarmed_only: true,
        unit: "",
        doc: "Output M3 role from the next boot: -1 board default, 0 none, 1..8 motor position of the frame (quad X: 1 front right, 2 rear left, 3 front left, 4 rear right)",
    },
    ParamDef {
        name: "OUT4_FUNC",
        default: ParamValue::I32(-1),
        min: -1.0,
        max: 8.0,
        disarmed_only: true,
        unit: "",
        doc: "Output M4 role from the next boot: -1 board default, 0 none, 1..8 motor position of the frame (quad X: 1 front right, 2 rear left, 3 front left, 4 rear right)",
    },
    ParamDef {
        name: "OUT5_FUNC",
        default: ParamValue::I32(-1),
        min: -1.0,
        max: 8.0,
        disarmed_only: true,
        unit: "",
        doc: "Output M5 role from the next boot: -1 board default, 0 none, 1..8 motor position of the frame (quad X: 1 front right, 2 rear left, 3 front left, 4 rear right)",
    },
    ParamDef {
        name: "OUT6_FUNC",
        default: ParamValue::I32(-1),
        min: -1.0,
        max: 8.0,
        disarmed_only: true,
        unit: "",
        doc: "Output M6 role from the next boot: -1 board default, 0 none, 1..8 motor position of the frame (quad X: 1 front right, 2 rear left, 3 front left, 4 rear right)",
    },
    ParamDef {
        name: "OUT7_FUNC",
        default: ParamValue::I32(-1),
        min: -1.0,
        max: 8.0,
        disarmed_only: true,
        unit: "",
        doc: "Output M7 role from the next boot: -1 board default, 0 none, 1..8 motor position of the frame (quad X: 1 front right, 2 rear left, 3 front left, 4 rear right)",
    },
    ParamDef {
        name: "OUT8_FUNC",
        default: ParamValue::I32(-1),
        min: -1.0,
        max: 8.0,
        disarmed_only: true,
        unit: "",
        doc: "Output M8 role from the next boot: -1 board default, 0 none, 1..8 motor position of the frame (quad X: 1 front right, 2 rear left, 3 front left, 4 rear right)",
    },
    ParamDef {
        name: "MOT_REV",
        default: ParamValue::I32(0),
        min: 0.0,
        max: 255.0,
        disarmed_only: true,
        unit: "",
        doc: "Motor spin reversed, a bit per output (bit 0 = M1); sent to the ESCs as DShot commands while disarmed",
    },
    ParamDef {
        name: "RC_MAP_ROLL",
        default: ParamValue::I32(1),
        min: 1.0,
        max: 16.0,
        disarmed_only: true,
        unit: "",
        doc: "Receiver channel of the roll stick",
    },
    ParamDef {
        name: "RC_MAP_PITCH",
        default: ParamValue::I32(2),
        min: 1.0,
        max: 16.0,
        disarmed_only: true,
        unit: "",
        doc: "Receiver channel of the pitch stick",
    },
    ParamDef {
        name: "RC_MAP_THR",
        default: ParamValue::I32(3),
        min: 1.0,
        max: 16.0,
        disarmed_only: true,
        unit: "",
        doc: "Receiver channel of the throttle stick",
    },
    ParamDef {
        name: "RC_MAP_YAW",
        default: ParamValue::I32(4),
        min: 1.0,
        max: 16.0,
        disarmed_only: true,
        unit: "",
        doc: "Receiver channel of the yaw stick",
    },
    ParamDef {
        name: "RC_ARM_CH",
        default: ParamValue::I32(5),
        min: 0.0,
        max: 16.0,
        disarmed_only: true,
        unit: "",
        doc: "Arm switch channel (0: none): arms on low-to-high with throttle low, disarms when low on the ground or at low throttle",
    },
    ParamDef {
        name: "RC_MODE_CH",
        default: ParamValue::I32(6),
        min: 0.0,
        max: 16.0,
        disarmed_only: false,
        unit: "",
        doc: "Mode switch channel (0: none); six positions, RC_MODE1..6",
    },
    ParamDef {
        name: "RC_MODE1",
        default: ParamValue::I32(2),
        min: 2.0,
        max: 6.0,
        disarmed_only: false,
        unit: "",
        doc: "Flight mode at mode switch position 1: 2 Stabilize, 3 AltHold, 4 PositionHold, 5 Mission, 6 Return",
    },
    ParamDef {
        name: "RC_MODE2",
        default: ParamValue::I32(2),
        min: 2.0,
        max: 6.0,
        disarmed_only: false,
        unit: "",
        doc: "Flight mode at mode switch position 2: 2 Stabilize, 3 AltHold, 4 PositionHold, 5 Mission, 6 Return",
    },
    ParamDef {
        name: "RC_MODE3",
        default: ParamValue::I32(3),
        min: 2.0,
        max: 6.0,
        disarmed_only: false,
        unit: "",
        doc: "Flight mode at mode switch position 3: 2 Stabilize, 3 AltHold, 4 PositionHold, 5 Mission, 6 Return",
    },
    ParamDef {
        name: "RC_MODE4",
        default: ParamValue::I32(3),
        min: 2.0,
        max: 6.0,
        disarmed_only: false,
        unit: "",
        doc: "Flight mode at mode switch position 4: 2 Stabilize, 3 AltHold, 4 PositionHold, 5 Mission, 6 Return",
    },
    ParamDef {
        name: "RC_MODE5",
        default: ParamValue::I32(4),
        min: 2.0,
        max: 6.0,
        disarmed_only: false,
        unit: "",
        doc: "Flight mode at mode switch position 5: 2 Stabilize, 3 AltHold, 4 PositionHold, 5 Mission, 6 Return",
    },
    ParamDef {
        name: "RC_MODE6",
        default: ParamValue::I32(4),
        min: 2.0,
        max: 6.0,
        disarmed_only: false,
        unit: "",
        doc: "Flight mode at mode switch position 6: 2 Stabilize, 3 AltHold, 4 PositionHold, 5 Mission, 6 Return",
    },
    ParamDef {
        name: "LOG_MODE",
        default: ParamValue::I32(1),
        min: 0.0,
        max: 2.0,
        disarmed_only: true,
        unit: "",
        doc: "Flight log from the next boot: 0 off, 1 normal (IMU 250 Hz, state 25 Hz, every other input; PX4's default profile), 2 replay (every input of every step, for exact replay; PX4 SDLOG_PROFILE replay)",
    },
];

/// `p` as the header of a log that holds every input of every step
/// (`LOG_MODE` 2): what host tools (SITL, the JSBSim bridge, the MSP bench)
/// write, so `replay` accepts their logs. The core does not read `LOG_MODE`.
#[must_use]
pub fn for_replay_log(p: &Params) -> Params {
    let mut out = *p;
    let _ = out.set(
        &core_types::ParamId::from_name("LOG_MODE"),
        ParamValue::I32(2),
        false,
    );
    out
}

/// `OUTn_FUNC = -1`: the quad-X numbering most boards are printed and wired
/// for (Betaflight's: M1 rear right, M2 front right, M3 rear left, M4 front
/// left), as core positions (1 front right, 2 rear left, 3 front left,
/// 4 rear right).
const DEFAULT_OUT: [i32; OUTPUTS] = [4, 1, 2, 3, 0, 0, 0, 0];

/// Motors of the frame (quad X today; ADR-0015 leaves room for more).
pub const FRAME_MOTORS: usize = 4;

/// The core motor index (0-based) each output drives, `None` for none or
/// for a position the frame does not have.
#[must_use]
pub fn motor_outputs(p: &Params) -> [Option<usize>; OUTPUTS] {
    let mut out = [None; OUTPUTS];
    for (k, slot) in out.iter_mut().enumerate() {
        let v = match p.i32(OUT_FUNC_FIRST + k) {
            -1 => DEFAULT_OUT[k],
            v => v,
        };
        *slot = usize::try_from(v - 1).ok().filter(|&m| m < FRAME_MOTORS);
    }
    out
}

/// Every motor position of the frame is driven by exactly one output, and
/// no output names a position the frame does not have.
#[must_use]
pub fn motor_outputs_valid(p: &Params) -> bool {
    let mut seen = [0u8; FRAME_MOTORS];
    for (k, default) in DEFAULT_OUT.iter().enumerate() {
        let v = match p.i32(OUT_FUNC_FIRST + k) {
            -1 => *default,
            v => v,
        };
        match usize::try_from(v - 1) {
            Ok(m) if m < FRAME_MOTORS => seen[m] += 1,
            Ok(_) => return false,
            Err(_) => {}
        }
    }
    seen.iter().all(|&n| n == 1)
}

/// The flight mode of an `RC_MODEn` value (the heartbeat's mode numbers).
#[must_use]
pub const fn mode_from_code(c: i32) -> Option<FlightMode> {
    match c {
        2 => Some(FlightMode::Stabilize),
        3 => Some(FlightMode::AltHold),
        4 => Some(FlightMode::PositionHold),
        5 => Some(FlightMode::Mission),
        6 => Some(FlightMode::ReturnToLaunch),
        _ => None,
    }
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
    fn the_default_outputs_give_each_motor_position_one_output() {
        let p = Params::new(&DEFS);
        assert!(motor_outputs_valid(&p));
        // M1 rear right, M2 front right, M3 rear left, M4 front left.
        assert_eq!(
            motor_outputs(&p),
            [Some(3), Some(0), Some(1), Some(2), None, None, None, None]
        );
    }

    #[test]
    fn a_motor_position_without_an_output_or_with_two_is_not_valid() {
        let mut p = Params::new(&DEFS);
        let set = |p: &mut Params, name: &str, v: i32| {
            p.set(
                &core_types::ParamId::from_name(name),
                ParamValue::I32(v),
                false,
            )
            .unwrap();
        };
        set(&mut p, "OUT1_FUNC", 1);
        assert!(
            !motor_outputs_valid(&p),
            "front right twice, rear right none"
        );
        set(&mut p, "OUT2_FUNC", 4);
        assert!(motor_outputs_valid(&p), "swapped is fine");
        set(&mut p, "OUT3_FUNC", 0);
        assert!(!motor_outputs_valid(&p), "rear left has no output");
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
