// SPDX-License-Identifier: BSD-3-Clause
//! The autopilot's parameter table (schema).
//!
//! Order is part of the log and MAVLink schema (`param_index`); append new
//! parameters at the end. Names are Oxipilot's own; where a PX4 parameter
//! has the same cause and effect it is named in the description.

use core_types::{Duration, FlightMode, ParamValue};
use core_vehicle::{Frame, MAX_FRAME_MOTORS};
use oxi_params::{ParamDef, ParamSet};

/// Number of parameters.
pub const COUNT: usize = 100;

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
/// PX4).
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
/// Multirotor frame (ADR-0016), read by the platform at boot.
pub const FRAME_TYPE: usize = 45;
/// Video transmitter band (platform): 0 leave as it is, 1 A .. 5 R.
pub const VTX_BAND: usize = 46;
/// Video transmitter channel in the band, 1..=8 (platform).
pub const VTX_CHANNEL: usize = 47;
/// Video transmitter protocol on the VTX port: 0 board default, 1
/// SmartAudio, 2 IRC Tramp (platform, next boot).
pub const VTX_PROTO: usize = 48;
/// Video transmitter frequency, MHz; 0: use `VTX_BAND`/`VTX_CHANNEL`.
pub const VTX_FREQ: usize = 49;
/// Video transmitter power level, 1-based; 0: choose by `VTX_POWER`.
pub const VTX_LEVEL: usize = 50;
/// Pit mode while disarmed, where the transmitter supports it.
pub const VTX_PIT: usize = 51;
/// Return switch channel, 1-based (0: none).
pub const RC_RTL_CH: usize = 52;
/// Kill switch channel, 1-based (0: none).
pub const RC_KILL_CH: usize = 53;
/// Manual (rate) mode: roll and pitch rate at full stick.
pub const ACRO_RATE: usize = 54;
/// Manual (rate) mode: yaw rate at full stick.
pub const ACRO_YAW_RATE: usize = 55;
/// Manual (rate) mode: expo of the roll and pitch sticks, 0 linear .. 1.
pub const ACRO_EXPO: usize = 56;
/// Manual (rate) mode: expo of the yaw stick.
pub const ACRO_EXPO_Y: usize = 57;
/// `ACC_OFF_X`: first of three accelerometer offsets (x, y, z).
pub const ACC_OFF_FIRST: usize = 58;
/// `ACC_SCALE_X`: first of three accelerometer scales (x, y, z).
pub const ACC_SCALE_FIRST: usize = 61;
/// Allocation airmode (ADR-0019): 0 off, 1 roll/pitch, 2 roll/pitch/yaw.
pub const ALLOC_AIRMODE: usize = 64;
/// Main gyro low-pass cutoff, Hz.
pub const GYRO_LPF_HZ: usize = 65;
/// Normalised hover thrust each arm starts from: written by the core at
/// disarm after a flight that learned it (B5, ADR-0030), saved by the
/// platform.
pub const THR_HOVER: usize = 66;
/// Battery cells in series, 0 counted from the voltage (B2); the first of
/// the battery group: `BAT_CELLS`, `BAT_WARN_V`, `BAT_CRIT_V`,
/// `BAT_CRIT_ACT`, `BAT_V_SCALE`.
pub const BAT_CELLS: usize = 67;
/// Battery warning voltage per cell.
pub const BAT_WARN_V: usize = 68;
/// Battery critical voltage per cell.
pub const BAT_CRIT_V: usize = 69;
/// What the critical battery level does in the air: 0 warn, 1 Land,
/// 2 Return (Land when Return is not possible).
pub const BAT_CRIT_ACT: usize = 70;
/// Battery voltage divider scale (pack volts per volt at the ADC pin);
/// read by the platform.
pub const BAT_V_SCALE: usize = 71;
/// Magnetometer mounting rotation (read by the platform).
pub const MAG_ROT: usize = 72;
/// `MAG_OFF_X`: first of three compass offsets (x, y, z).
pub const MAG_OFF_FIRST: usize = 73;
/// `MAG_SCALE_X`: first of three compass scales (x, y, z).
pub const MAG_SCALE_FIRST: usize = 76;
/// Whether the platform saves a learned `THR_HOVER` by itself (read by the
/// platform).
pub const THR_HOVER_SAVE: usize = 79;
/// Cell voltage the automatic cell count divides by.
pub const BAT_DET_V: usize = 80;
/// Lowest motor command while armed.
pub const MOT_IDLE: usize = 81;
/// Bidirectional DShot (B11): 0 off, 1 on; read by the platform at boot,
/// and by the arm check (`RejectReason::NoEscRpm`).
pub const MOT_BIDIR: usize = 82;
/// Magnet poles of the motors, for mechanical rpm from the ESCs' eRPM
/// (read by the platform; display only).
pub const MOT_POLES: usize = 83;
/// Whether arming needs an RC transmitter (1, default) or the ground
/// station is the supervising link (0).
pub const RC_NEED: usize = 84;
/// The take-off height `Command::Takeoff` climbs to when the command gives
/// none, m (DL70).
pub const TKO_ALT_MAX: usize = 85;
/// Where the flight log goes (platform, ADR-0028): 0 the board's default,
/// then the destination numbers of `oxi_board::logdest`.
pub const LOG_DEST: usize = 86;
/// Roll and pitch rate P (ADR-0030, PX4 `MC_ROLLRATE_P` / `MC_PITCHRATE_P`).
pub const RATE_RP_P: usize = 87;
/// Roll and pitch rate I (PX4 `MC_ROLLRATE_I` / `MC_PITCHRATE_I`).
pub const RATE_RP_I: usize = 88;
/// Roll and pitch rate D (PX4 `MC_ROLLRATE_D` / `MC_PITCHRATE_D`).
pub const RATE_RP_D: usize = 89;
/// Yaw rate P (PX4 `MC_YAWRATE_P`).
pub const RATE_Y_P: usize = 90;
/// Yaw rate I (PX4 `MC_YAWRATE_I`).
pub const RATE_Y_I: usize = 91;
/// Low-pass cutoff of the rate loop's D term, Hz (PX4 `IMU_DGYRO_CUTOFF`).
pub const GYRO_DLPF_HZ: usize = 92;
/// Drag fusion of the estimator without GNSS: the vehicle's linear drag
/// over its mass, 1/s; 0 off (PX4 `EKF2_DRAG_CTRL` and `EKF2_MCOEF`).
pub const EKF_DRAG: usize = 93;
/// Whether arming without a horizontal position is allowed (ADR-0035
/// amendment; PX4 `COM_ARM_WO_GPS` encoding since storage format 2): 0
/// refuses (`RejectReason::NoPosition`), 1 (default) arms with a warning,
/// 2 arms without one.
pub const ARM_POS_REQ: usize = 94;
/// Whether arming needs a confirmed Remote ID broadcast (ADR-0039):
/// true (default) refuses without one. Read by the platform at boot.
pub const RID_REQUIRED: usize = 95;
/// Height above home below which an automatic landing (Return, Land, the
/// failsafe's descent, a mission's Land) slows from `ALT_VEL_DOWN` towards
/// `FS_DESCENT_VEL`, m (PX4 `MPC_LAND_ALT1`).
pub const LAND_SLOW_ALT: usize = 96;
/// Height above home below which an automatic landing descends at
/// `FS_DESCENT_VEL`, m (PX4 `MPC_LAND_ALT2`).
pub const LAND_FINAL_ALT: usize = 97;
/// Horizontal acceleration of PositionHold's braking, m/s^2 (PX4
/// `MPC_ACC_HOR`): the fence's braking distance.
pub const POS_ACC_HOR: usize = 98;
/// Horizontal jerk of PositionHold's braking, m/s^3 (PX4 `MPC_JERK_MAX`):
/// the fence's braking distance.
pub const POS_JERK_MAX: usize = 99;

/// The hover thrust a vehicle with no learned one starts from (normalised
/// collective; PX4's `MPC_THR_HOVER` default).
pub const THR_HOVER_DEFAULT: f32 = 0.5;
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
        convert: oxi_params::Convert::Same,
    }
}

/// The table.
pub static DEFS: [ParamDef; COUNT] = [
    f(
        "STAB_TILT_MAX",
        35.0,
        5.0,
        60.0,
        false,
        "deg",
        "Stabilize: tilt at full roll/pitch stick",
    ),
    f(
        "STAB_YAW_RATE",
        150.0,
        10.0,
        360.0,
        false,
        "deg/s",
        "Yaw rate at full yaw stick",
    ),
    f(
        "ALT_VEL_UP",
        3.0,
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
        "AltHold: descent rate at full stick; also an automatic landing's descent above LAND_SLOW_ALT (PX4 MPC_Z_VEL_MAX_DN, which PX4's landing uses the same way)",
    ),
    f(
        "POS_VEL_MAX",
        10.0,
        0.5,
        15.0,
        false,
        "m/s",
        "PositionHold: speed at full stick",
    ),
    f(
        "POS_TILT_MAX",
        45.0,
        5.0,
        45.0,
        false,
        "deg",
        "PositionHold/Return: maximum tilt (PX4 MPC_TILTMAX_AIR)",
    ),
    f(
        "RTL_RETURN_ALT",
        60.0,
        2.0,
        120.0,
        false,
        "m",
        "Return: height above home (PX4 RTL_RETURN_ALT)",
    ),
    f(
        "RTL_LOITER_T",
        0.0,
        0.0,
        60.0,
        false,
        "s",
        "Return: loiter over home before landing",
    ),
    f(
        "RTL_CLIMB_VEL",
        3.0,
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
        "Automatic landing (Return, Land, failsafe, mission Land): descent rate below LAND_FINAL_ALT, and the whole descent without a height (PX4 MPC_LAND_SPEED)",
    ),
    f(
        "DISARM_IDLE_T",
        2.0,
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
        doc: "Bench profile from the next boot: no Remote ID, motors capped at 50 %, arm timed to 60 s, arming allowed on USB power",
        convert: oxi_params::Convert::Same,
    },
    ParamDef {
        name: "VTX_POWER",
        default: ParamValue::I32(25),
        min: 0.0,
        max: 1000.0,
        disarmed_only: false,
        unit: "mW",
        doc: "VTX power when armed, rounded down to a level the VTX has (PX4's VTX driver has VTX_POWER); 25 mW is the 5.8 GHz limit in TR/EU",
        convert: oxi_params::Convert::Same,
    },
    ParamDef {
        name: "VTX_LOW_DISARM",
        default: ParamValue::Bool(true),
        min: 0.0,
        max: 1.0,
        disarmed_only: false,
        unit: "",
        doc: "VTX at its lowest power while disarmed",
        convert: oxi_params::Convert::Same,
    },
    ParamDef {
        name: "SER1_FUNC",
        default: ParamValue::I32(-1),
        min: -1.0,
        max: 4.0,
        disarmed_only: true,
        unit: "",
        doc: "UART1 role from the next boot: -1 board default, 0 none, 1 telemetry (MAVLink 2), 2 RC receiver, 3 GPS, 4 VTX",
        convert: oxi_params::Convert::Same,
    },
    ParamDef {
        name: "SER2_FUNC",
        default: ParamValue::I32(-1),
        min: -1.0,
        max: 4.0,
        disarmed_only: true,
        unit: "",
        doc: "UART2 role from the next boot: -1 board default, 0 none, 1 telemetry (MAVLink 2), 2 RC receiver, 3 GPS, 4 VTX",
        convert: oxi_params::Convert::Same,
    },
    ParamDef {
        name: "SER3_FUNC",
        default: ParamValue::I32(-1),
        min: -1.0,
        max: 4.0,
        disarmed_only: true,
        unit: "",
        doc: "UART3 role from the next boot: -1 board default, 0 none, 1 telemetry (MAVLink 2), 2 RC receiver, 3 GPS, 4 VTX",
        convert: oxi_params::Convert::Same,
    },
    ParamDef {
        name: "SER4_FUNC",
        default: ParamValue::I32(-1),
        min: -1.0,
        max: 4.0,
        disarmed_only: true,
        unit: "",
        doc: "UART4 role from the next boot: -1 board default, 0 none, 1 telemetry (MAVLink 2), 2 RC receiver, 3 GPS, 4 VTX",
        convert: oxi_params::Convert::Same,
    },
    ParamDef {
        name: "SER5_FUNC",
        default: ParamValue::I32(-1),
        min: -1.0,
        max: 4.0,
        disarmed_only: true,
        unit: "",
        doc: "UART5 role from the next boot: -1 board default, 0 none, 1 telemetry (MAVLink 2), 2 RC receiver, 3 GPS, 4 VTX",
        convert: oxi_params::Convert::Same,
    },
    ParamDef {
        name: "SER6_FUNC",
        default: ParamValue::I32(-1),
        min: -1.0,
        max: 4.0,
        disarmed_only: true,
        unit: "",
        doc: "UART6 role from the next boot: -1 board default, 0 none, 1 telemetry (MAVLink 2), 2 RC receiver, 3 GPS, 4 VTX",
        convert: oxi_params::Convert::Same,
    },
    ParamDef {
        name: "RC_PROTO",
        default: ParamValue::I32(0),
        min: 0.0,
        max: 2.0,
        disarmed_only: true,
        unit: "",
        doc: "Receiver protocol on the RC port, from the next boot: 0 board default, 1 CRSF / ExpressLRS, 2 SBUS",
        convert: oxi_params::Convert::Same,
    },
    ParamDef {
        name: "OUT1_FUNC",
        default: ParamValue::I32(-1),
        min: -1.0,
        max: 8.0,
        disarmed_only: true,
        unit: "",
        doc: "Output M1 role from the next boot: -1 board default, 0 none, 1..8 motor position of the frame (quad X: 1 front right, 2 rear left, 3 front left, 4 rear right)",
        convert: oxi_params::Convert::Same,
    },
    ParamDef {
        name: "OUT2_FUNC",
        default: ParamValue::I32(-1),
        min: -1.0,
        max: 8.0,
        disarmed_only: true,
        unit: "",
        doc: "Output M2 role from the next boot: -1 board default, 0 none, 1..8 motor position of the frame (quad X: 1 front right, 2 rear left, 3 front left, 4 rear right)",
        convert: oxi_params::Convert::Same,
    },
    ParamDef {
        name: "OUT3_FUNC",
        default: ParamValue::I32(-1),
        min: -1.0,
        max: 8.0,
        disarmed_only: true,
        unit: "",
        doc: "Output M3 role from the next boot: -1 board default, 0 none, 1..8 motor position of the frame (quad X: 1 front right, 2 rear left, 3 front left, 4 rear right)",
        convert: oxi_params::Convert::Same,
    },
    ParamDef {
        name: "OUT4_FUNC",
        default: ParamValue::I32(-1),
        min: -1.0,
        max: 8.0,
        disarmed_only: true,
        unit: "",
        doc: "Output M4 role from the next boot: -1 board default, 0 none, 1..8 motor position of the frame (quad X: 1 front right, 2 rear left, 3 front left, 4 rear right)",
        convert: oxi_params::Convert::Same,
    },
    ParamDef {
        name: "OUT5_FUNC",
        default: ParamValue::I32(-1),
        min: -1.0,
        max: 8.0,
        disarmed_only: true,
        unit: "",
        doc: "Output M5 role from the next boot: -1 board default, 0 none, 1..8 motor position of the frame (quad X: 1 front right, 2 rear left, 3 front left, 4 rear right)",
        convert: oxi_params::Convert::Same,
    },
    ParamDef {
        name: "OUT6_FUNC",
        default: ParamValue::I32(-1),
        min: -1.0,
        max: 8.0,
        disarmed_only: true,
        unit: "",
        doc: "Output M6 role from the next boot: -1 board default, 0 none, 1..8 motor position of the frame (quad X: 1 front right, 2 rear left, 3 front left, 4 rear right)",
        convert: oxi_params::Convert::Same,
    },
    ParamDef {
        name: "OUT7_FUNC",
        default: ParamValue::I32(-1),
        min: -1.0,
        max: 8.0,
        disarmed_only: true,
        unit: "",
        doc: "Output M7 role from the next boot: -1 board default, 0 none, 1..8 motor position of the frame (quad X: 1 front right, 2 rear left, 3 front left, 4 rear right)",
        convert: oxi_params::Convert::Same,
    },
    ParamDef {
        name: "OUT8_FUNC",
        default: ParamValue::I32(-1),
        min: -1.0,
        max: 8.0,
        disarmed_only: true,
        unit: "",
        doc: "Output M8 role from the next boot: -1 board default, 0 none, 1..8 motor position of the frame (quad X: 1 front right, 2 rear left, 3 front left, 4 rear right)",
        convert: oxi_params::Convert::Same,
    },
    ParamDef {
        name: "MOT_REV",
        default: ParamValue::I32(0),
        min: 0.0,
        max: 255.0,
        disarmed_only: true,
        unit: "",
        doc: "Motor spin reversed, a bit per output (bit 0 = M1); sent to the ESCs as DShot commands while disarmed",
        convert: oxi_params::Convert::Same,
    },
    ParamDef {
        name: "RC_MAP_ROLL",
        default: ParamValue::I32(1),
        min: 1.0,
        max: 16.0,
        disarmed_only: true,
        unit: "",
        doc: "Receiver channel of the roll stick",
        convert: oxi_params::Convert::Same,
    },
    ParamDef {
        name: "RC_MAP_PITCH",
        default: ParamValue::I32(2),
        min: 1.0,
        max: 16.0,
        disarmed_only: true,
        unit: "",
        doc: "Receiver channel of the pitch stick",
        convert: oxi_params::Convert::Same,
    },
    ParamDef {
        name: "RC_MAP_THR",
        default: ParamValue::I32(3),
        min: 1.0,
        max: 16.0,
        disarmed_only: true,
        unit: "",
        doc: "Receiver channel of the throttle stick",
        convert: oxi_params::Convert::Same,
    },
    ParamDef {
        name: "RC_MAP_YAW",
        default: ParamValue::I32(4),
        min: 1.0,
        max: 16.0,
        disarmed_only: true,
        unit: "",
        doc: "Receiver channel of the yaw stick",
        convert: oxi_params::Convert::Same,
    },
    ParamDef {
        name: "RC_ARM_CH",
        default: ParamValue::I32(5),
        min: 0.0,
        max: 16.0,
        disarmed_only: true,
        unit: "",
        doc: "Arm switch channel (0: none): arms on low-to-high with throttle low, disarms when low on the ground or at low throttle",
        convert: oxi_params::Convert::Same,
    },
    ParamDef {
        name: "RC_MODE_CH",
        default: ParamValue::I32(6),
        min: 0.0,
        max: 16.0,
        disarmed_only: false,
        unit: "",
        doc: "Mode switch channel (0: none); six positions, RC_MODE1..6",
        convert: oxi_params::Convert::Same,
    },
    ParamDef {
        name: "RC_MODE1",
        default: ParamValue::I32(2),
        min: 1.0,
        max: 7.0,
        disarmed_only: false,
        unit: "",
        doc: "Flight mode at mode switch position 1: 1 Manual (rate), 2 Stabilize, 3 AltHold, 4 PositionHold, 5 Mission, 6 Return, 7 Land",
        convert: oxi_params::Convert::Same,
    },
    ParamDef {
        name: "RC_MODE2",
        default: ParamValue::I32(2),
        min: 1.0,
        max: 7.0,
        disarmed_only: false,
        unit: "",
        doc: "Flight mode at mode switch position 2: 1 Manual (rate), 2 Stabilize, 3 AltHold, 4 PositionHold, 5 Mission, 6 Return, 7 Land",
        convert: oxi_params::Convert::Same,
    },
    ParamDef {
        name: "RC_MODE3",
        default: ParamValue::I32(3),
        min: 1.0,
        max: 7.0,
        disarmed_only: false,
        unit: "",
        doc: "Flight mode at mode switch position 3: 1 Manual (rate), 2 Stabilize, 3 AltHold, 4 PositionHold, 5 Mission, 6 Return, 7 Land",
        convert: oxi_params::Convert::Same,
    },
    ParamDef {
        name: "RC_MODE4",
        default: ParamValue::I32(3),
        min: 1.0,
        max: 7.0,
        disarmed_only: false,
        unit: "",
        doc: "Flight mode at mode switch position 4: 1 Manual (rate), 2 Stabilize, 3 AltHold, 4 PositionHold, 5 Mission, 6 Return, 7 Land",
        convert: oxi_params::Convert::Same,
    },
    ParamDef {
        name: "RC_MODE5",
        default: ParamValue::I32(4),
        min: 1.0,
        max: 7.0,
        disarmed_only: false,
        unit: "",
        doc: "Flight mode at mode switch position 5: 1 Manual (rate), 2 Stabilize, 3 AltHold, 4 PositionHold, 5 Mission, 6 Return, 7 Land",
        convert: oxi_params::Convert::Same,
    },
    ParamDef {
        name: "RC_MODE6",
        default: ParamValue::I32(4),
        min: 1.0,
        max: 7.0,
        disarmed_only: false,
        unit: "",
        doc: "Flight mode at mode switch position 6: 1 Manual (rate), 2 Stabilize, 3 AltHold, 4 PositionHold, 5 Mission, 6 Return, 7 Land",
        convert: oxi_params::Convert::Same,
    },
    ParamDef {
        name: "LOG_MODE",
        default: ParamValue::I32(1),
        min: 0.0,
        max: 2.0,
        disarmed_only: true,
        unit: "",
        doc: "Flight log from the next boot: 0 off, 1 normal (IMU 250 Hz, state 25 Hz, every other input; PX4's default profile), 2 replay (every input of every step, for exact replay; PX4 SDLOG_PROFILE replay)",
        convert: oxi_params::Convert::Same,
    },
    ParamDef {
        name: "FRAME_TYPE",
        default: ParamValue::I32(0),
        min: 0.0,
        max: 5.0,
        disarmed_only: true,
        unit: "",
        doc: "Multirotor frame from the next boot: 0 quad X, 1 quad +, 2 hexa X, 3 hexa +, 4 octo X, 5 octo +",
        convert: oxi_params::Convert::Same,
    },
    ParamDef {
        name: "VTX_BAND",
        default: ParamValue::I32(0),
        min: 0.0,
        max: 5.0,
        disarmed_only: false,
        unit: "",
        doc: "VTX band: 0 leave the transmitter as it is, 1 A, 2 B, 3 E, 4 F (Fatshark), 5 R (Raceband)",
        convert: oxi_params::Convert::Same,
    },
    ParamDef {
        name: "VTX_CHANNEL",
        default: ParamValue::I32(1),
        min: 1.0,
        max: 8.0,
        disarmed_only: false,
        unit: "",
        doc: "VTX channel in VTX_BAND, 1..8 (used when VTX_BAND is not 0)",
        convert: oxi_params::Convert::Same,
    },
    ParamDef {
        name: "VTX_PROTO",
        default: ParamValue::I32(0),
        min: 0.0,
        max: 2.0,
        disarmed_only: true,
        unit: "",
        doc: "VTX protocol on the VTX port, from the next boot: 0 board default, 1 SmartAudio, 2 IRC Tramp",
        convert: oxi_params::Convert::Same,
    },
    ParamDef {
        name: "VTX_FREQ",
        default: ParamValue::I32(0),
        min: 0.0,
        max: 6000.0,
        disarmed_only: false,
        unit: "MHz",
        doc: "VTX frequency set directly (custom band tables); 0: use VTX_BAND and VTX_CHANNEL",
        convert: oxi_params::Convert::Same,
    },
    ParamDef {
        name: "VTX_LEVEL",
        default: ParamValue::I32(0),
        min: 0.0,
        max: 8.0,
        disarmed_only: false,
        unit: "",
        doc: "VTX power level by number (1 = the transmitter's lowest); 0: choose by VTX_POWER",
        convert: oxi_params::Convert::Same,
    },
    ParamDef {
        name: "VTX_PIT",
        default: ParamValue::Bool(false),
        min: 0.0,
        max: 1.0,
        disarmed_only: false,
        unit: "",
        doc: "VTX pit mode while disarmed where the transmitter supports it (SmartAudio 2.1, Tramp); otherwise VTX_LOW_DISARM applies",
        convert: oxi_params::Convert::Same,
    },
    ParamDef {
        name: "RC_RTL_CH",
        default: ParamValue::I32(0),
        min: 0.0,
        max: 16.0,
        disarmed_only: true,
        unit: "",
        doc: "Return switch channel (0: none): high starts Return, low gives the mode switch back",
        convert: oxi_params::Convert::Same,
    },
    ParamDef {
        name: "RC_KILL_CH",
        default: ParamValue::I32(0),
        min: 0.0,
        max: 16.0,
        disarmed_only: true,
        unit: "",
        doc: "Kill switch channel (0: none): high stops the motors at once, also in the air; arming is refused while it is high",
        convert: oxi_params::Convert::Same,
    },
    f(
        "ACRO_RATE",
        100.0,
        30.0,
        1000.0,
        false,
        "deg/s",
        "Manual (rate) mode: roll and pitch rate at full stick; nothing levels the vehicle (PX4 MC_ACRO_R_MAX)",
    ),
    f(
        "ACRO_YAW_RATE",
        100.0,
        30.0,
        1000.0,
        false,
        "deg/s",
        "Manual (rate) mode: yaw rate at full stick (PX4 MC_ACRO_Y_MAX)",
    ),
    f(
        "ACRO_EXPO",
        0.0,
        0.0,
        1.0,
        false,
        "",
        "Manual (rate) mode: roll and pitch stick expo, 0 linear, 1 cubic: softer around centre, same rate at full stick (PX4 MC_ACRO_EXPO)",
    ),
    f(
        "ACRO_EXPO_Y",
        0.0,
        0.0,
        1.0,
        false,
        "",
        "Manual (rate) mode: yaw stick expo (PX4 MC_ACRO_EXPO_Y)",
    ),
    f(
        "ACC_OFF_X",
        0.0,
        -3.0,
        3.0,
        true,
        "m/s^2",
        "Accelerometer offset, body x: the reading is used as (raw - offset) * scale. Written by the six-side calibration (PX4 CAL_ACC0_XOFF); 0 means not calibrated",
    ),
    f(
        "ACC_OFF_Y",
        0.0,
        -3.0,
        3.0,
        true,
        "m/s^2",
        "Accelerometer offset, body y: the reading is used as (raw - offset) * scale. Written by the six-side calibration (PX4 CAL_ACC0_YOFF); 0 means not calibrated",
    ),
    f(
        "ACC_OFF_Z",
        0.0,
        -3.0,
        3.0,
        true,
        "m/s^2",
        "Accelerometer offset, body z: the reading is used as (raw - offset) * scale. Written by the six-side calibration (PX4 CAL_ACC0_ZOFF); 0 means not calibrated",
    ),
    f(
        "ACC_SCALE_X",
        1.0,
        0.8,
        1.2,
        true,
        "",
        "Accelerometer scale, body x (PX4 CAL_ACC0_XSCALE). Written by the six-side calibration",
    ),
    f(
        "ACC_SCALE_Y",
        1.0,
        0.8,
        1.2,
        true,
        "",
        "Accelerometer scale, body y (PX4 CAL_ACC0_YSCALE). Written by the six-side calibration",
    ),
    f(
        "ACC_SCALE_Z",
        1.0,
        0.8,
        1.2,
        true,
        "",
        "Accelerometer scale, body z (PX4 CAL_ACC0_ZSCALE). Written by the six-side calibration",
    ),
    ParamDef {
        name: "ALLOC_AIRMODE",
        default: ParamValue::I32(0),
        min: 0.0,
        max: 2.0,
        disarmed_only: true,
        unit: "",
        doc: "How the collective thrust makes room for the torques when the motors saturate (PX4 MC_AIRMODE): 0 thrust is only lowered, roll/pitch gives way at low thrust (default, as PX4); 1 thrust moves up or down for roll/pitch, yaw never raises it; 2 thrust moves for yaw too",
        convert: oxi_params::Convert::Same,
    },
    f(
        "GYRO_LPF_HZ",
        40.0,
        10.0,
        200.0,
        true,
        "Hz",
        "Main gyro low-pass cutoff from the next boot (second order). The rate loop's P and D act on the filtered gyro. Lower is smoother and slower (PX4 IMU_GYRO_CUTOFF and its default); small, stiff frames fly higher",
    ),
    f(
        "THR_HOVER",
        THR_HOVER_DEFAULT,
        0.1,
        0.8,
        true,
        "",
        "Hover thrust each arm starts from: the motor command that holds the vehicle in a hover (PX4 MPC_THR_HOVER and its default; PX4's Crazyflie airframe sets 0.7). Learned in flight by PX4's hover thrust estimator within this value +-0.2 and written by the autopilot at disarm after a flight whose estimate converged for at least 2 s (not under BENCH_PROFILE nor in a thrust hop); the board then saves it. Set 0.5 to learn again",
    ),
    ParamDef {
        name: "BAT_CELLS",
        default: ParamValue::I32(0),
        min: 0.0,
        max: 12.0,
        disarmed_only: true,
        unit: "",
        doc: "Battery cells in series (PX4 BAT1_N_CELLS; PX4's 0 means unknown). 0 counts them from the voltage once it has stood still for 0.5 s (one more than the voltage over BAT_DET_V; raised later if the voltage is more than the counted cells can hold, never lowered; 7, 9, 11 taken for 8, 10, 12): a pack plugged in under about 3.2 V a cell is counted one short, set the count then",
        convert: oxi_params::Convert::Same,
    },
    f(
        "BAT_WARN_V",
        3.5,
        2.8,
        4.2,
        false,
        "V",
        "Battery warning voltage per cell (PX4 sets its BAT_LOW_THR as a state of charge instead): arming is refused under it, and in flight the filtered voltage held under it for 2 s raises one warning",
    ),
    f(
        "BAT_CRIT_V",
        3.3,
        2.5,
        4.2,
        false,
        "V",
        "Battery critical voltage per cell (PX4 BAT_CRIT_THR, as a state of charge): the filtered voltage held under it for 2 s raises one critical event, and in the air BAT_CRIT_ACT acts. Taken as at most BAT_WARN_V",
    ),
    ParamDef {
        name: "BAT_CRIT_ACT",
        default: ParamValue::I32(1),
        min: 0.0,
        max: 2.0,
        disarmed_only: false,
        unit: "",
        doc: "What the critical battery level does in the air (PX4 COM_LOW_BAT_ACT): 0 warn only, 1 Land where it is (default), 2 Return home (Land when Return is not possible). A landing already under way is kept; the pilot can take over with a mode change",
        convert: oxi_params::Convert::Same,
    },
    f(
        "BAT_V_SCALE",
        11.0,
        1.0,
        100.0,
        true,
        "",
        "Battery voltage divider: pack volts per volt at the ADC pin (PX4 BAT1_V_DIV). Read by the board; check against a multimeter",
    ),
    ParamDef {
        name: "MAG_ROT",
        default: ParamValue::I32(-1),
        min: -1.0,
        max: 7.0,
        disarmed_only: true,
        unit: "",
        doc: "Compass mounting, the chip's axes to the vehicle's: -1 the board file's rotation, else 0 cw0, 1 cw90, 2 cw180, 3 cw270, 4 cw0_flip, 5 cw90_flip, 6 cw180_flip, 7 cw270_flip, the names meaning what Betaflight's align_mag does (PX4 CAL_MAG0_ROT for the same job, with its own table). A compass in a GNSS module needs the module's own mounting. Read by the platform; takes effect at once while disarmed",
        convert: oxi_params::Convert::Same,
    },
    f(
        "MAG_OFF_X",
        0.0,
        -1.5,
        1.5,
        true,
        "G",
        "Compass hard-iron offset, body x: the reading is used as (raw - offset) * scale. Written by the compass calibration (PX4 CAL_MAG0_XOFF); 0 means not calibrated",
    ),
    f(
        "MAG_OFF_Y",
        0.0,
        -1.5,
        1.5,
        true,
        "G",
        "Compass hard-iron offset, body y (PX4 CAL_MAG0_YOFF). Written by the compass calibration",
    ),
    f(
        "MAG_OFF_Z",
        0.0,
        -1.5,
        1.5,
        true,
        "G",
        "Compass hard-iron offset, body z (PX4 CAL_MAG0_ZOFF). Written by the compass calibration",
    ),
    f(
        "MAG_SCALE_X",
        1.0,
        0.8,
        1.25,
        true,
        "",
        "Compass scale, body x: the diagonal soft-iron and axis-gain correction (PX4 CAL_MAG0_XSCALE). Written by the compass calibration",
    ),
    f(
        "MAG_SCALE_Y",
        1.0,
        0.8,
        1.25,
        true,
        "",
        "Compass scale, body y (PX4 CAL_MAG0_YSCALE). Written by the compass calibration",
    ),
    f(
        "MAG_SCALE_Z",
        1.0,
        0.8,
        1.25,
        true,
        "",
        "Compass scale, body z (PX4 CAL_MAG0_ZSCALE). Written by the compass calibration",
    ),
    ParamDef {
        name: "THR_HOVER_SAVE",
        default: ParamValue::I32(0),
        min: 0.0,
        max: 1.0,
        disarmed_only: true,
        unit: "",
        doc: "What the board does with a hover thrust learned in flight (ADR-0022): 0 (default) keeps it until power-off and says so, the operator saves it with Save; 1 saves the whole parameter table by itself 8 s after the disarm and restarts. On the F405 a save erases a flash sector across a reset: power lost in that second or two loses the stored table",
        convert: oxi_params::Convert::Same,
    },
    f(
        "BAT_DET_V",
        4.25,
        3.6,
        4.5,
        true,
        "V",
        "Highest voltage of a charged cell for the automatic cell count with BAT_CELLS 0: the count is one more than the pack voltage over it, taken once the voltage has stood still. Raise it for high-voltage cells (4.35 V)",
    ),
    f(
        "MOT_IDLE",
        0.055,
        0.02,
        0.2,
        true,
        "",
        "Lowest motor command while armed, as a share of full command (PX4 DSHOT_MIN and its default; brushed motors want more, the Crazyflie 0.08): the motors do not drop below it in the air, so they keep turning and answer at once. Too low and a motor can stop or lose sync in a fast descent; too high and the vehicle will not come down at low throttle",
    ),
    ParamDef {
        name: "MOT_BIDIR",
        default: ParamValue::I32(0),
        min: 0.0,
        max: 1.0,
        disarmed_only: true,
        unit: "",
        doc: "Bidirectional DShot from the next boot (ADR-0025): 0 (default) normal DShot; 1 inverted frames, and the ESCs answer each frame with their motor speed (Bluejay, BLHeli_32, AM32). An ESC without it does not spin on inverted frames, so with 1 arming is refused until every ESC has answered; a board that cannot read the replies says so at boot and keeps normal DShot",
        convert: oxi_params::Convert::Same,
    },
    ParamDef {
        name: "MOT_POLES",
        default: ParamValue::I32(14),
        min: 2.0,
        max: 48.0,
        disarmed_only: false,
        unit: "",
        doc: "Magnet poles of the motors (count the magnets on the bell; 14 on most 5-inch motors), to turn the ESCs' electrical rpm into motor rpm for display; does not affect flight",
        convert: oxi_params::Convert::Same,
    },
    ParamDef {
        name: "RC_NEED",
        default: ParamValue::I32(1),
        min: 0.0,
        max: 1.0,
        disarmed_only: true,
        unit: "",
        doc: "Which link supervises the flight: 1 (default) the RC transmitter, arming needs its frames and the throttle stick low; 0 the ground station, arming needs its HEARTBEAT within the last 3 s instead, and its silence for 3 s while armed starts the failsafe as an RC loss does (FS_HOLD_T, then Return, Land or the level descent). With 0 an RC transmitter still works if present (sticks, switches, its own loss), and the stick modes stay refused without it",
        convert: oxi_params::Convert::Same,
    },
    f(
        "TKO_ALT_MAX",
        2.5,
        0.1,
        50.0,
        false,
        "m",
        "Take-off height: a take-off command (MAVLink NAV_TAKEOFF) that gives no height (NaN) climbs to this height above the ground reference; one that gives a height climbs to that, below the fence ceiling (PX4 MIS_TAKEOFF_ALT)",
    ),
    ParamDef {
        name: "LOG_DEST",
        default: ParamValue::I32(0),
        min: 0.0,
        max: 3.0,
        disarmed_only: true,
        unit: "",
        doc: "Where the flight log goes from the next boot (ADR-0028), among the destinations the board file declares: 0 (default) the board's own default, 1 the board's SPI log flash, 2 a live stream over the USB cable (MAVLink LOGGING_DATA; logget --stream saves it), 3 a region of the MCU's flash (reserved, no firmware writes it yet). A destination the board does not offer is refused at boot with a warning and the board's default is used; a LOG_MODE above the destination's limit is lowered to it, also with a warning",
        convert: oxi_params::Convert::Same,
    },
    f(
        "RATE_RP_P",
        0.15,
        0.01,
        0.6,
        false,
        "",
        "Roll and pitch rate P: normalised torque per rad/s of rate error (PX4 MC_ROLLRATE_P and MC_PITCHRATE_P, one value for both; PX4's default). Depends on the vehicle class: PX4's Crazyflie airframe flies 0.07",
    ),
    f(
        "RATE_RP_I",
        0.2,
        0.0,
        2.0,
        false,
        "",
        "Roll and pitch rate I: normalised torque per rad of integrated rate error (PX4 MC_ROLLRATE_I and MC_PITCHRATE_I; PX4's default). The integrator is limited to 0.3 and frozen while the thrust says maybe landed",
    ),
    f(
        "RATE_RP_D",
        0.003,
        0.0,
        0.03,
        false,
        "",
        "Roll and pitch rate D: normalised torque per rad/s2, on the filtered gyro (PX4 MC_ROLLRATE_D and MC_PITCHRATE_D; PX4's default). PX4's Crazyflie airframe flies 0.002",
    ),
    f(
        "RATE_Y_P",
        0.2,
        0.0,
        3.0,
        false,
        "",
        "Yaw rate P (PX4 MC_YAWRATE_P; PX4's default)",
    ),
    f(
        "RATE_Y_I",
        0.1,
        0.0,
        1.0,
        false,
        "",
        "Yaw rate I (PX4 MC_YAWRATE_I; PX4's default)",
    ),
    f(
        "GYRO_DLPF_HZ",
        20.0,
        10.0,
        200.0,
        true,
        "Hz",
        "Low-pass cutoff on the rate loop's D term (the derivative of the filtered gyro), from the next boot (PX4 IMU_DGYRO_CUTOFF and its default). Lower is quieter motors and less phase margin; PX4's Crazyflie airframe flies 70",
    ),
    f(
        "EKF_DRAG",
        0.0,
        0.0,
        1.0,
        true,
        "1/s",
        "Drag fusion of the estimator from the next boot: the horizontal specific force a multirotor's drag makes per m/s of airspeed (linear drag over mass; PX4 EKF2_MCOEF, which PX4 fuses only with EKF2_DRAG_CTRL, off by default). 0 (default) off. Gives a velocity, and the tilt with it, without GNSS when set near the vehicle's value: about 0.05 for 5- to 10-inch quads, about 0.2 for a 30 g nano; a wrong value is worse than none",
    ),
    ParamDef {
        name: "ARM_POS_REQ",
        default: ParamValue::I32(1),
        min: 0.0,
        max: 2.0,
        disarmed_only: false,
        unit: "",
        doc: "Arming without a horizontal position (a GNSS fix), PX4 COM_ARM_WO_GPS's values. 0: refused (\"no position (ARM_POS_REQ 0)\"), as PX4 with a Return fence action does. 1 (default): the vehicle arms without one in the modes that need none (Stabilize, AltHold, Manual), says \"no position: horizontal fence and Return off\", keeps the ceiling from the arming point, and sets home in the air when a position arrives. 2: the same without the warning. A table saved before storage format 2 (0 allow, 1 refuse) is converted on load",
        convert: oxi_params::Convert::Remap {
            before: 2,
            map: &[(0, 1), (1, 0)],
        },
    },
    ParamDef {
        name: "RID_REQUIRED",
        default: ParamValue::Bool(true),
        min: 0.0,
        max: 1.0,
        disarmed_only: true,
        unit: "",
        doc: "Whether arming needs a confirmed Remote ID broadcast, from the next boot. true (default): arming is refused without one. false: arming does not look at Remote ID, and nothing else changes (geofence, checks and failsafes as in normal flight, no motor cap, no time limit); the vehicle says so every other second and the log header records it. Turning it off is the operator's declaration that the flight needs no Remote ID. BENCH_PROFILE, when on, decides instead",
        convert: oxi_params::Convert::Same,
    },
    f(
        "LAND_SLOW_ALT",
        10.0,
        0.0,
        122.0,
        false,
        "m",
        "Automatic landing: height above home below which the descent slows from ALT_VEL_DOWN, reaching FS_DESCENT_VEL at LAND_FINAL_ALT (PX4 MPC_LAND_ALT1); read as at least LAND_FINAL_ALT",
    ),
    f(
        "LAND_FINAL_ALT",
        5.0,
        0.0,
        122.0,
        false,
        "m",
        "Automatic landing: height above home below which the descent is FS_DESCENT_VEL (PX4 MPC_LAND_ALT2)",
    ),
    f(
        "POS_ACC_HOR",
        3.0,
        2.0,
        15.0,
        false,
        "m/s^2",
        "PositionHold: horizontal braking acceleration; the outward speed near the geofence radius is the one that stops at this rate in the distance left (PX4 MPC_ACC_HOR)",
    ),
    f(
        "POS_JERK_MAX",
        8.0,
        0.5,
        500.0,
        false,
        "m/s^3",
        "PositionHold: horizontal jerk; the braking acceleration near the geofence is taken as reached 2 POS_ACC_HOR / POS_JERK_MAX late (PX4 MPC_JERK_MAX)",
    ),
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

/// The frame `FRAME_TYPE` names (quad X for an unknown value).
#[must_use]
pub fn frame(p: &Params) -> Frame {
    Frame::from_code(p.i32(FRAME_TYPE)).unwrap_or(Frame::QuadX)
}

/// The vehicle the platform builds at boot (ADR-0030): the `FRAME_TYPE`
/// frame, its rotors turning the frame table's way or, with
/// `spin_reversed` (the board file says so, ADR-0024), every one the
/// other way. The control path uses the frame and that sign only; the
/// rest is the 5-inch class's numbers, which nothing in the core reads
/// (the estimator's drag comes from `EKF_DRAG`): the vehicle stays in the
/// log header for its layout.
#[must_use]
pub fn vehicle(p: &Params, spin_reversed: bool) -> core_vehicle::MultirotorParams {
    let mut v = core_vehicle::MultirotorParams::quad_x_5inch();
    v.frame = frame(p);
    if spin_reversed {
        v.yaw_moment_per_thrust_m = -v.yaw_moment_per_thrust_m;
    }
    v
}

/// `OUTn_FUNC = -1` for output `k` (0-based) on `frame`. Quad X: the
/// numbering most boards are printed and wired for (Betaflight's: M1 rear
/// right, M2 front right, M3 rear left, M4 front left) as core positions
/// (1 front right, 2 rear left, 3 front left, 4 rear right). The other
/// frames list their motors in Betaflight's order already: output n drives
/// motor n.
fn default_out(frame: Frame, k: usize) -> i32 {
    const QUAD_X: [i32; 4] = [4, 1, 2, 3];
    match frame {
        Frame::QuadX => QUAD_X.get(k).copied().unwrap_or(0),
        f if k < f.motors() => i32::try_from(k + 1).unwrap_or(0),
        _ => 0,
    }
}

/// No board positions: every `OUTn_FUNC` -1 is the frame's default.
pub const NO_BOARD_POSITIONS: [u8; OUTPUTS] = [0; OUTPUTS];

/// The resolved `OUTn_FUNC` of output `k` (0-based): set, it is itself;
/// -1, the board file's position for that output (`board`, 0: none
/// given), else the frame's default.
fn out_code(p: &Params, frame: Frame, k: usize, board: &[u8; OUTPUTS]) -> i32 {
    match p.i32(OUT_FUNC_FIRST + k) {
        -1 => match board.get(k).copied().unwrap_or(0) {
            0 => default_out(frame, k),
            b => i32::from(b),
        },
        v => v,
    }
}

/// The core motor index (0-based) each output drives on `frame`, `None`
/// for none or for a position the frame does not have.
#[must_use]
pub fn motor_outputs(p: &Params, frame: Frame, board: &[u8; OUTPUTS]) -> [Option<usize>; OUTPUTS] {
    let mut out = [None; OUTPUTS];
    for (k, slot) in out.iter_mut().enumerate() {
        *slot = usize::try_from(out_code(p, frame, k, board) - 1)
            .ok()
            .filter(|&m| m < frame.motors());
    }
    out
}

/// Every motor position of `frame` is driven by exactly one output, no
/// output names a position the frame does not have, and none drives a
/// motor from an output the board does not have (`board_outputs`; 0: not
/// known, not checked).
#[must_use]
pub fn motor_outputs_valid(
    p: &Params,
    frame: Frame,
    board_outputs: u8,
    board: &[u8; OUTPUTS],
) -> bool {
    let mut seen = [0u8; MAX_FRAME_MOTORS];
    for k in 0..OUTPUTS {
        match usize::try_from(out_code(p, frame, k, board) - 1) {
            Ok(m) if m < frame.motors() => {
                if board_outputs != 0 && k >= usize::from(board_outputs) {
                    return false;
                }
                seen[m] += 1;
            }
            Ok(_) => return false,
            Err(_) => {}
        }
    }
    seen[..frame.motors()].iter().all(|&n| n == 1)
}

/// The four sticks and the two switches each have their own channel
/// (a switch set to 0 is unused).
#[must_use]
pub fn rc_channels_valid(p: &Params) -> bool {
    let mut used = 0u32;
    let chans = (0..4).map(|k| p.i32(RC_MAP_FIRST + k)).chain([
        p.i32(RC_ARM_CH),
        p.i32(RC_MODE_CH),
        p.i32(RC_RTL_CH),
        p.i32(RC_KILL_CH),
    ]);
    for c in chans {
        if c == 0 {
            continue;
        }
        let Some(bit) = u32::try_from(c).ok().filter(|c| *c < 32).map(|c| 1 << c) else {
            return false;
        };
        if used & bit != 0 {
            return false;
        }
        used |= bit;
    }
    true
}

/// The flight mode of an `RC_MODEn` value (the heartbeat's mode numbers).
#[must_use]
pub const fn mode_from_code(c: i32) -> Option<FlightMode> {
    match c {
        1 => Some(FlightMode::Manual),
        2 => Some(FlightMode::Stabilize),
        3 => Some(FlightMode::AltHold),
        4 => Some(FlightMode::PositionHold),
        5 => Some(FlightMode::Mission),
        6 => Some(FlightMode::ReturnToLaunch),
        7 => Some(FlightMode::Land),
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

/// The battery levels (`BAT_CELLS`, `BAT_WARN_V`, `BAT_CRIT_V`).
#[must_use]
pub fn battery(p: &Params) -> crate::battery::Thresholds {
    crate::battery::Thresholds {
        cells: p.i32(BAT_CELLS),
        detect_cell_v: p.f32(BAT_DET_V),
        warn_cell_v: p.f32(BAT_WARN_V),
        crit_cell_v: p.f32(BAT_CRIT_V),
    }
}

/// Three consecutive `f32` parameters from `first` as a vector.
#[must_use]
pub fn vec3(p: &Params, first: usize) -> core_types::Vec3 {
    core_types::Vec3::new(p.f32(first), p.f32(first + 1), p.f32(first + 2))
}

/// Writes a vector into three consecutive parameters (as a disarmed
/// change); `false` when a value is out of range, and then earlier axes
/// may already be written.
pub fn set_vec3(p: &mut Params, first: usize, v: core_types::Vec3) -> bool {
    [v.x, v.y, v.z].into_iter().enumerate().all(|(i, x)| {
        DEFS.get(first + i).is_some_and(|d| {
            p.set(
                &core_types::ParamId::from_name(d.name),
                ParamValue::F32(x),
                false,
            )
            .is_ok()
        })
    })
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
    fn every_index_constant_points_at_the_parameter_of_its_name() {
        // (index constant, the names from it on): a group constant
        // (`*_FIRST`) names every member, so a shifted table fails here.
        let groups: [(usize, &[&str]); 46] = [
            (STAB_TILT_MAX, &["STAB_TILT_MAX"]),
            (STAB_YAW_RATE, &["STAB_YAW_RATE"]),
            (ALT_VEL_UP, &["ALT_VEL_UP"]),
            (ALT_VEL_DOWN, &["ALT_VEL_DOWN"]),
            (POS_VEL_MAX, &["POS_VEL_MAX"]),
            (POS_TILT_MAX, &["POS_TILT_MAX"]),
            (RTL_RETURN_ALT, &["RTL_RETURN_ALT"]),
            (RTL_LOITER_T, &["RTL_LOITER_T"]),
            (RTL_CLIMB_VEL, &["RTL_CLIMB_VEL"]),
            (FS_HOLD_T, &["FS_HOLD_T"]),
            (FS_DESCENT_VEL, &["FS_DESCENT_VEL"]),
            (DISARM_IDLE_T, &["DISARM_IDLE_T"]),
            (RC_TIMEOUT_T, &["RC_TIMEOUT_T"]),
            (BENCH_PROFILE, &["BENCH_PROFILE"]),
            (VTX_POWER, &["VTX_POWER"]),
            (VTX_LOW_DISARM, &["VTX_LOW_DISARM"]),
            (
                SER_FUNC_FIRST,
                &[
                    "SER1_FUNC",
                    "SER2_FUNC",
                    "SER3_FUNC",
                    "SER4_FUNC",
                    "SER5_FUNC",
                    "SER6_FUNC",
                ],
            ),
            (RC_PROTO, &["RC_PROTO"]),
            (
                OUT_FUNC_FIRST,
                &[
                    "OUT1_FUNC",
                    "OUT2_FUNC",
                    "OUT3_FUNC",
                    "OUT4_FUNC",
                    "OUT5_FUNC",
                    "OUT6_FUNC",
                    "OUT7_FUNC",
                    "OUT8_FUNC",
                ],
            ),
            (MOT_REV, &["MOT_REV"]),
            (
                RC_MAP_FIRST,
                &["RC_MAP_ROLL", "RC_MAP_PITCH", "RC_MAP_THR", "RC_MAP_YAW"],
            ),
            (RC_ARM_CH, &["RC_ARM_CH"]),
            (RC_MODE_CH, &["RC_MODE_CH"]),
            (
                RC_MODE_FIRST,
                &[
                    "RC_MODE1", "RC_MODE2", "RC_MODE3", "RC_MODE4", "RC_MODE5", "RC_MODE6",
                ],
            ),
            (
                LOG_MODE,
                &[
                    "LOG_MODE",
                    "FRAME_TYPE",
                    "VTX_BAND",
                    "VTX_CHANNEL",
                    "VTX_PROTO",
                    "VTX_FREQ",
                    "VTX_LEVEL",
                    "VTX_PIT",
                    "RC_RTL_CH",
                    "RC_KILL_CH",
                ],
            ),
            (ACRO_RATE, &["ACRO_RATE"]),
            (ACRO_YAW_RATE, &["ACRO_YAW_RATE"]),
            (ACRO_EXPO, &["ACRO_EXPO", "ACRO_EXPO_Y"]),
            (ACC_OFF_FIRST, &["ACC_OFF_X", "ACC_OFF_Y", "ACC_OFF_Z"]),
            (
                ACC_SCALE_FIRST,
                &["ACC_SCALE_X", "ACC_SCALE_Y", "ACC_SCALE_Z"],
            ),
            (ALLOC_AIRMODE, &["ALLOC_AIRMODE"]),
            (GYRO_LPF_HZ, &["GYRO_LPF_HZ"]),
            (THR_HOVER, &["THR_HOVER"]),
            (
                BAT_CELLS,
                &[
                    "BAT_CELLS",
                    "BAT_WARN_V",
                    "BAT_CRIT_V",
                    "BAT_CRIT_ACT",
                    "BAT_V_SCALE",
                ],
            ),
            (MAG_ROT, &["MAG_ROT"]),
            (MAG_OFF_FIRST, &["MAG_OFF_X", "MAG_OFF_Y", "MAG_OFF_Z"]),
            (
                MAG_SCALE_FIRST,
                &["MAG_SCALE_X", "MAG_SCALE_Y", "MAG_SCALE_Z"],
            ),
            (THR_HOVER_SAVE, &["THR_HOVER_SAVE"]),
            (BAT_DET_V, &["BAT_DET_V"]),
            (MOT_IDLE, &["MOT_IDLE"]),
            (MOT_BIDIR, &["MOT_BIDIR"]),
            (MOT_POLES, &["MOT_POLES"]),
            (RC_NEED, &["RC_NEED"]),
            (TKO_ALT_MAX, &["TKO_ALT_MAX"]),
            (LOG_DEST, &["LOG_DEST"]),
            (
                RATE_RP_P,
                &[
                    "RATE_RP_P",
                    "RATE_RP_I",
                    "RATE_RP_D",
                    "RATE_Y_P",
                    "RATE_Y_I",
                    "GYRO_DLPF_HZ",
                    "EKF_DRAG",
                    "ARM_POS_REQ",
                    "RID_REQUIRED",
                    "LAND_SLOW_ALT",
                    "LAND_FINAL_ALT",
                    "POS_ACC_HOR",
                    "POS_JERK_MAX",
                ],
            ),
        ];
        // The single constants inside the runs above, checked by name too.
        let singles = [
            (FRAME_TYPE, "FRAME_TYPE"),
            (VTX_BAND, "VTX_BAND"),
            (VTX_CHANNEL, "VTX_CHANNEL"),
            (VTX_PROTO, "VTX_PROTO"),
            (VTX_FREQ, "VTX_FREQ"),
            (VTX_LEVEL, "VTX_LEVEL"),
            (VTX_PIT, "VTX_PIT"),
            (RC_RTL_CH, "RC_RTL_CH"),
            (RC_KILL_CH, "RC_KILL_CH"),
            (ACRO_EXPO_Y, "ACRO_EXPO_Y"),
            (BAT_WARN_V, "BAT_WARN_V"),
            (BAT_CRIT_V, "BAT_CRIT_V"),
            (BAT_CRIT_ACT, "BAT_CRIT_ACT"),
            (BAT_V_SCALE, "BAT_V_SCALE"),
        ];
        let mut seen = [false; COUNT];
        for (first, names) in groups {
            for (k, name) in names.iter().enumerate() {
                let i = first + k;
                assert_eq!(DEFS.get(i).map(|d| d.name), Some(*name), "index {i}");
                assert!(!seen[i], "{name} covered twice");
                seen[i] = true;
            }
        }
        for (i, name) in singles {
            assert_eq!(DEFS[i].name, name, "index {i}");
        }
        assert_eq!(OUTPUTS, 8);
        assert_eq!(MODE_POSITIONS, 6);
        // Every entry of the table has its constant.
        assert!(seen.iter().all(|s| *s), "{seen:?}");
    }

    #[test]
    fn the_default_outputs_give_each_motor_position_one_output() {
        let p = Params::new(&DEFS);
        assert!(motor_outputs_valid(
            &p,
            Frame::QuadX,
            0,
            &NO_BOARD_POSITIONS
        ));
        // M1 rear right, M2 front right, M3 rear left, M4 front left.
        assert_eq!(
            motor_outputs(&p, Frame::QuadX, &NO_BOARD_POSITIONS),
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
            !motor_outputs_valid(&p, Frame::QuadX, 0, &NO_BOARD_POSITIONS),
            "front right twice, rear right none"
        );
        set(&mut p, "OUT2_FUNC", 4);
        assert!(
            motor_outputs_valid(&p, Frame::QuadX, 0, &NO_BOARD_POSITIONS),
            "swapped is fine"
        );
        set(&mut p, "OUT3_FUNC", 0);
        assert!(
            !motor_outputs_valid(&p, Frame::QuadX, 0, &NO_BOARD_POSITIONS),
            "rear left has no output"
        );
    }

    #[test]
    fn other_frames_default_to_output_n_drives_motor_n_and_check_the_board() {
        let p = Params::new(&DEFS);
        assert!(motor_outputs_valid(&p, Frame::HexX, 0, &NO_BOARD_POSITIONS));
        assert_eq!(
            motor_outputs(&p, Frame::HexX, &NO_BOARD_POSITIONS),
            [
                Some(0),
                Some(1),
                Some(2),
                Some(3),
                Some(4),
                Some(5),
                None,
                None
            ]
        );
        // A hexa on a board with four motor outputs cannot arm.
        assert!(!motor_outputs_valid(
            &p,
            Frame::HexX,
            4,
            &NO_BOARD_POSITIONS
        ));
        assert!(motor_outputs_valid(
            &p,
            Frame::QuadX,
            4,
            &NO_BOARD_POSITIONS
        ));
        assert!(motor_outputs_valid(
            &p,
            Frame::OctoPlus,
            8,
            &NO_BOARD_POSITIONS
        ));
    }

    #[test]
    fn two_rc_functions_on_one_channel_are_not_valid() {
        let mut p = Params::new(&DEFS);
        assert!(rc_channels_valid(&p));
        let set = |p: &mut Params, name: &str, v: i32| {
            p.set(
                &core_types::ParamId::from_name(name),
                ParamValue::I32(v),
                false,
            )
            .unwrap();
        };
        set(&mut p, "RC_MODE_CH", 5);
        assert!(
            !rc_channels_valid(&p),
            "arm and mode switch share channel 5"
        );
        set(&mut p, "RC_MODE_CH", 0);
        assert!(rc_channels_valid(&p), "an unused switch does not count");
        set(&mut p, "RC_MAP_YAW", 3);
        assert!(!rc_channels_valid(&p), "yaw and throttle share channel 3");
    }

    #[test]
    fn the_vehicle_is_the_frame_and_the_spin_of_the_board() {
        let mut p = Params::new(&DEFS);
        assert_eq!(
            vehicle(&p, false),
            core_vehicle::MultirotorParams::quad_x_5inch()
        );
        p.set(
            &core_types::ParamId::from_name("FRAME_TYPE"),
            ParamValue::I32(2),
            false,
        )
        .unwrap();
        let v = vehicle(&p, true);
        assert_eq!(v.frame, Frame::HexX);
        assert!(v.yaw_moment_per_thrust_m < 0.0);
    }

    #[test]
    fn a_board_file_position_is_the_default_and_a_set_output_overrides_it() {
        // The Crazyflie's order (its board file: M1 front right, M2 rear
        // right, M3 rear left, M4 front left).
        let board = [1, 4, 2, 3, 0, 0, 0, 0];
        let mut p = Params::new(&DEFS);
        assert_eq!(
            motor_outputs(&p, Frame::QuadX, &board)[..4],
            [Some(0), Some(3), Some(1), Some(2)]
        );
        assert!(motor_outputs_valid(&p, Frame::QuadX, 4, &board));
        // Without the board's order: the frame's default (Betaflight's).
        assert_eq!(
            motor_outputs(&p, Frame::QuadX, &NO_BOARD_POSITIONS)[..4],
            [Some(3), Some(0), Some(1), Some(2)]
        );
        // OUT2_FUNC set overrides the board.
        p.set(
            &core_types::ParamId::from_name("OUT2_FUNC"),
            ParamValue::I32(3),
            false,
        )
        .unwrap();
        p.set(
            &core_types::ParamId::from_name("OUT4_FUNC"),
            ParamValue::I32(4),
            false,
        )
        .unwrap();
        assert_eq!(
            motor_outputs(&p, Frame::QuadX, &board)[..4],
            [Some(0), Some(2), Some(1), Some(3)]
        );
    }

    #[test]
    fn names_are_unique() {
        for (i, a) in DEFS.iter().enumerate() {
            assert!(DEFS[i + 1..].iter().all(|b| b.name != a.name), "{}", a.name);
        }
    }

    /// A table saved by a build before storage format 2: `p` encoded with
    /// the magic's last digit set to `1`.
    fn saved_as_format_1(p: &Params, buf: &mut [u8]) -> usize {
        let n = p.encode(buf);
        buf[3] = b'1';
        let crc = oxi_params::crc32(&buf[..n - 4]);
        buf[n - 4..n].copy_from_slice(&crc.to_le_bytes());
        n
    }

    #[test]
    fn arm_pos_req_saved_in_the_old_encoding_keeps_its_meaning() {
        // Before format 2: 0 allowed arming without a position, 1 refused.
        // Now PX4's COM_ARM_WO_GPS: 0 refuses, 1 allows with a warning.
        let mut buf = [0u8; 4096];
        for (old, new) in [(0, 1), (1, 0)] {
            let mut saved = Params::new(&DEFS);
            // The old number as the old build stored it.
            saved
                .set(
                    &core_types::ParamId::from_name("ARM_POS_REQ"),
                    ParamValue::I32(old),
                    false,
                )
                .unwrap();
            let n = saved_as_format_1(&saved, &mut buf);
            let mut p = Params::new(&DEFS);
            let (applied, skipped) = p.load(&buf[..n]).unwrap();
            assert_eq!((applied, skipped), (COUNT, 0));
            assert_eq!(p.i32(ARM_POS_REQ), new, "saved {old}");
        }
    }

    #[test]
    fn a_table_saved_now_loads_unchanged() {
        let mut buf = [0u8; 4096];
        let mut saved = Params::new(&DEFS);
        saved
            .set(
                &core_types::ParamId::from_name("ARM_POS_REQ"),
                ParamValue::I32(2),
                false,
            )
            .unwrap();
        let n = saved.encode(&mut buf);
        let mut p = Params::new(&DEFS);
        assert_eq!(p.load(&buf[..n]), Ok((COUNT, 0)));
        assert_eq!(p, saved);
    }

    #[test]
    fn unit_helpers_convert() {
        let p = Params::new(&DEFS);
        assert_eq!(seconds(&p, FS_HOLD_T), Duration::from_millis(5000));
        assert!((radians(&p, STAB_TILT_MAX) - 35.0f32.to_radians()).abs() < 1e-6);
    }
}
