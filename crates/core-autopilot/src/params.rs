// SPDX-License-Identifier: BSD-3-Clause
//! The autopilot's parameter table (ADR-0043).
//!
//! Each module declares the parameters it reads as a group beside its
//! code (`group!` in its crate's `params.rs`); [`Params`] composes them
//! with `table!` and the control step reads fields
//! (`self.params.rate.rp_p`). The MAVLink `param_index` is the position
//! in [`Params::DEFS`](oxi_params::Table::DEFS) for this build; the
//! store, the log and every change are keyed by name. Names are
//! Oxipilot's own; where a PX4 parameter has the same cause and effect it
//! is named in the description.
//!
//! This file holds the table, the groups of the step itself (radio
//! control, arming, the estimator's one parameter until ADR-0041 E7 gives
//! the filter its own groups) and the helpers that span groups;
//! [`platform`] holds what only the platform reads, until PM3.

use core_types::{Duration, FlightMode, ParamId, ParamValue, Vec3};
use core_vehicle::{Frame, MAX_FRAME_MOTORS};
use oxi_params::Def;
pub use oxi_params::{Group, Table};

pub mod platform;

pub use crate::accel_cal::params::AccelCalParams;
pub use crate::battery::params::BatteryParams;
pub use crate::fence::params::FenceParams;
pub use crate::hover::params::HoverParams;
pub use crate::mag_cal::params::MagCalParams;
pub use crate::multirotor::guards::params::CrashParams;
pub use platform::{OutputParams, PortParams, SensorParams, SystemParams, VtxParams};

oxi_params::table! {
    /// The core's parameter table: every group the core reads, then the
    /// platform's (until PM3). In the log header and in `Inputs::params`
    /// by name.
    pub struct Params {
        /// Rate controller (core-control).
        pub rate: core_control::RateParams,
        /// Manual (rate) mode (core-control).
        pub manual: core_control::ManualParams,
        /// Stabilize (core-control).
        pub stabilize: core_control::StabilizeParams,
        /// AltHold (core-control).
        pub altitude: core_control::AltitudeParams,
        /// PositionHold (core-control).
        pub position: core_control::PositionParams,
        /// Failsafe (core-failsafe).
        pub failsafe: core_failsafe::FailsafeParams,
        /// Return (core-mission).
        pub rtl: core_mission::ReturnParams,
        /// Take-off and landing (core-mission).
        pub landing: core_mission::LandingParams,
        /// Allocation (core-allocation).
        pub allocation: core_allocation::AllocationParams,
        /// Battery monitor.
        pub battery: BatteryParams,
        /// Hover thrust.
        pub hover: HoverParams,
        /// Radio control.
        pub rc: RcParams,
        /// Arming.
        pub arming: ArmingParams,
        /// Crash protection.
        pub crash: CrashParams,
        /// Geofence: the fence plan (ADR-0057 NP6).
        pub fence: FenceParams,
        /// Estimator.
        pub estimator: EstimatorParams,
        /// Accelerometer calibration.
        pub accel_cal: AccelCalParams,
        /// Compass calibration.
        pub mag_cal: MagCalParams,
        /// System (platform).
        pub system: SystemParams,
        /// Ports (platform).
        pub ports: PortParams,
        /// Frame and outputs (platform; the core reads the frame, the
        /// outputs and `MOT_BIDIR`).
        pub outputs: OutputParams,
        /// Video transmitter (platform).
        pub vtx: VtxParams,
        /// Sensors (platform).
        pub sensors: SensorParams,
        /// Plane: airframe and trims (ADR-0052).
        #[cfg(feature = "plane")]
        pub plane: crate::plane::params::PlaneParams,
        /// The vehicle class, in a build with more than one (ADR-0052).
        #[cfg(feature = "plane")]
        pub class: crate::plane::params::ClassParams,
        /// Plane Stabilize: stick angles, attitude loop (ADR-0052 FW5).
        #[cfg(feature = "plane")]
        pub fw_att: crate::plane::params::FwAttParams,
        /// Plane rate controller (ADR-0052 FW5).
        #[cfg(feature = "plane")]
        pub fw_rate: crate::plane::params::FwRateParams,
        /// Plane failsafe circle (ADR-0052 FW5).
        #[cfg(feature = "plane")]
        pub fw_fs: crate::plane::params::FwFailsafeParams,
        /// Plane AltHold (ADR-0052 FW8).
        #[cfg(feature = "plane")]
        pub fw_alt: crate::plane::params::FwAltParams,
        /// Plane launch detection (ADR-0052 FW8).
        #[cfg(feature = "plane")]
        pub fw_laun: crate::plane::params::FwLaunchParams,
        /// Neural network (ADR-0054).
        #[cfg(feature = "nn")]
        pub nn: crate::nn::params::NnParams,
        /// Neural network, the platform's side: sources, the on-board
        /// runner, the companion link (ADR-0054 NNb, NNc).
        #[cfg(feature = "nn")]
        pub nn_platform: crate::nn::params::NnPlatformParams,
    }
}

/// Outputs a function can be given to (`OUT1_FUNC` .. `OUT16_FUNC`,
/// ADR-0048: the board image's `MAX_OUTPUTS`).
pub const OUTPUTS: usize = 16;
/// Positions of the mode switch (`RC_MODE1` .. `RC_MODE6`).
pub const MODE_POSITIONS: usize = 6;
/// The hover thrust a vehicle with no learned one starts from (normalised
/// collective; PX4's `MPC_THR_HOVER` default, `THR_HOVER`'s).
pub const THR_HOVER_DEFAULT: f32 = HoverParams::DEFAULT.thr_hover;

oxi_params::group! {
    /// Radio control.
    pub struct RcParams in "Radio control" {
        /// Receiver channel of the roll stick
        pub map_roll: i32 = 1 as "RC_MAP_ROLL", range 1..=16, flags [DISARMED_ONLY];
        /// Receiver channel of the pitch stick
        pub map_pitch: i32 = 2 as "RC_MAP_PITCH", range 1..=16, flags [DISARMED_ONLY];
        /// Receiver channel of the throttle stick
        pub map_thr: i32 = 3 as "RC_MAP_THR", range 1..=16, flags [DISARMED_ONLY];
        /// Receiver channel of the yaw stick
        pub map_yaw: i32 = 4 as "RC_MAP_YAW", range 1..=16, flags [DISARMED_ONLY];
        /// Arm switch channel (0: none): arms on entering its band (RC_ARM_LO..RC_ARM_HI) with
        /// throttle low, disarms out of it on the ground or at low throttle
        pub arm_ch: i32 = 5 as "RC_ARM_CH", range 0..=16, flags [DISARMED_ONLY];
        /// Arm switch on from this pulse (us, inclusive); on while RC_ARM_LO <= pulse < RC_ARM_HI.
        /// LO >= HI refuses arming
        pub arm_lo_us: i32 = 1700 as "RC_ARM_LO", range 900..=2100, flags [DISARMED_ONLY];
        /// Arm switch on below this pulse (us, exclusive); 2100 also takes every pulse at and above
        /// 2100
        pub arm_hi_us: i32 = 2100 as "RC_ARM_HI", range 900..=2100, flags [DISARMED_ONLY];
        /// Mode switch channel (0: none); six positions, RC_MODE1..6
        pub mode_ch: i32 = 6 as "RC_MODE_CH", range 0..=16;
        /// Flight mode at mode switch position 1: 1 Manual (rate), 2 Stabilize, 3 AltHold, 4
        /// PositionHold, 5 Mission, 6 Return, 7 Land
        pub mode1: i32 = 2 as "RC_MODE1", range 1..=7;
        /// Flight mode at mode switch position 2: 1 Manual (rate), 2 Stabilize, 3 AltHold, 4
        /// PositionHold, 5 Mission, 6 Return, 7 Land
        pub mode2: i32 = 2 as "RC_MODE2", range 1..=7;
        /// Flight mode at mode switch position 3: 1 Manual (rate), 2 Stabilize, 3 AltHold, 4
        /// PositionHold, 5 Mission, 6 Return, 7 Land
        pub mode3: i32 = 3 as "RC_MODE3", range 1..=7;
        /// Flight mode at mode switch position 4: 1 Manual (rate), 2 Stabilize, 3 AltHold, 4
        /// PositionHold, 5 Mission, 6 Return, 7 Land
        pub mode4: i32 = 3 as "RC_MODE4", range 1..=7;
        /// Flight mode at mode switch position 5: 1 Manual (rate), 2 Stabilize, 3 AltHold, 4
        /// PositionHold, 5 Mission, 6 Return, 7 Land
        pub mode5: i32 = 4 as "RC_MODE5", range 1..=7;
        /// Flight mode at mode switch position 6: 1 Manual (rate), 2 Stabilize, 3 AltHold, 4
        /// PositionHold, 5 Mission, 6 Return, 7 Land
        pub mode6: i32 = 4 as "RC_MODE6", range 1..=7;
        /// Return switch channel (0: none): in its band (RC_RTL_LO..RC_RTL_HI) starts Return, out
        /// of it gives the mode switch back
        pub rtl_ch: i32 = 0 as "RC_RTL_CH", range 0..=16, flags [DISARMED_ONLY];
        /// Kill switch channel (0: none): in its band (RC_KILL_LO..RC_KILL_HI) stops the motors at
        /// once, also in the air; arming is refused while it is on
        pub kill_ch: i32 = 0 as "RC_KILL_CH", range 0..=16, flags [DISARMED_ONLY];
        /// Kill switch on from this pulse (us, inclusive); on while RC_KILL_LO <= pulse <
        /// RC_KILL_HI. LO >= HI refuses arming
        pub kill_lo_us: i32 = 1700 as "RC_KILL_LO", range 900..=2100, flags [DISARMED_ONLY];
        /// Kill switch on below this pulse (us, exclusive); 2100 also takes every pulse at and
        /// above 2100
        pub kill_hi_us: i32 = 2100 as "RC_KILL_HI", range 900..=2100, flags [DISARMED_ONLY];
        /// Return switch on from this pulse (us, inclusive); on while RC_RTL_LO <= pulse <
        /// RC_RTL_HI. LO >= HI refuses arming
        pub rtl_lo_us: i32 = 1700 as "RC_RTL_LO", range 900..=2100, flags [DISARMED_ONLY];
        /// Return switch on below this pulse (us, exclusive); 2100 also takes every pulse at and
        /// above 2100
        pub rtl_hi_us: i32 = 2100 as "RC_RTL_HI", range 900..=2100, flags [DISARMED_ONLY];
        /// Which link supervises the flight: 1 (default) the RC transmitter, arming needs its frames
        /// and the throttle stick low; 0 the ground station, arming needs its HEARTBEAT within the last
        /// 3 s instead, and its silence for 3 s while armed starts the failsafe as an RC loss does
        /// (FS_HOLD_T, then Return, Land or the level descent). With 0 an RC transmitter still works if
        /// present (sticks, switches, its own loss), and the stick modes stay refused without it
        pub need: i32 = 1 as "RC_NEED", range 0..=1, flags [DISARMED_ONLY];
    }
}

oxi_params::group! {
    /// Arming.
    pub struct ArmingParams in "Arming" {
        /// Arming without a horizontal position (a GNSS fix), PX4 COM_ARM_WO_GPS's values. 0: refused
        /// ("no position (ARM_POS_REQ 0)"), as PX4 with a Return fence action does. 1 (default): the
        /// vehicle arms without one in the modes that need none (Stabilize, AltHold, Manual), says "no
        /// position: horizontal fence and Return off", keeps the ceiling from the arming point, and
        /// sets home in the air when a position arrives. 2: the same without the warning. A table saved
        /// before storage format 2 (0 allow, 1 refuse) is converted on load
        pub pos_req: i32 = 1 as "ARM_POS_REQ", range 0..=2, convert oxi_params::Convert::Remap { before: 2, map: &[(0, 1), (1, 0)] };
        /// Disarm after idling on the ground (PX4 COM_DISARM_LAND)
        pub disarm_idle_s: f32 = 2.0 as "DISARM_IDLE_T", range 1.0..=60.0, unit "s";
    }
}

oxi_params::group! {
    /// Estimator.
    pub struct EstimatorParams in "Estimator" {
        /// Drag fusion of the estimator from the next boot: the horizontal specific force a
        /// multirotor's drag makes per m/s of airspeed (linear drag over mass; PX4 EKF2_MCOEF, which
        /// PX4 fuses only with EKF2_DRAG_CTRL, off by default). 0 (default) off. Gives a velocity, and
        /// the tilt with it, without GNSS when set near the vehicle's value: about 0.05 for 5- to
        /// 10-inch quads, about 0.2 for a 30 g nano; a wrong value is worse than none
        pub drag: f32 = 0.0 as "EKF_DRAG", range 0.0..=1.0, unit "1/s", flags [DISARMED_ONLY];
        /// Magnetic declination, positive east, used from the next boot until a GNSS position gives
        /// the world magnetic model's, and without GNSS (indoor flight; PX4 EKF2_MAG_DECL). 0
        /// (default) unknown: the heading is magnetic until a GNSS position
        pub mag_decl_deg: f32 = 0.0 as "EKF_MAG_DECL", range -180.0..=180.0, unit "deg", flags [DISARMED_ONLY];
    }
}

impl RcParams {
    /// `RC_MAP_ROLL`, `RC_MAP_PITCH`, `RC_MAP_THR`, `RC_MAP_YAW`: 1-based
    /// receiver channels in AETR order.
    #[must_use]
    pub const fn map(&self) -> [i32; 4] {
        [self.map_roll, self.map_pitch, self.map_thr, self.map_yaw]
    }

    /// `RC_MODE1` .. `RC_MODE6`: the mode of each switch position.
    #[must_use]
    pub const fn modes(&self) -> [i32; MODE_POSITIONS] {
        [
            self.mode1, self.mode2, self.mode3, self.mode4, self.mode5, self.mode6,
        ]
    }
}

impl AccelCalParams {
    /// `ACC_OFF_X`, `ACC_OFF_Y`, `ACC_OFF_Z`.
    #[must_use]
    pub const fn offset(&self) -> Vec3 {
        Vec3::new(self.off_x_mps2, self.off_y_mps2, self.off_z_mps2)
    }

    /// `ACC_SCALE_X`, `ACC_SCALE_Y`, `ACC_SCALE_Z`.
    #[must_use]
    pub const fn scale(&self) -> Vec3 {
        Vec3::new(self.scale_x, self.scale_y, self.scale_z)
    }
}

impl MagCalParams {
    /// `MAG_OFF_X`, `MAG_OFF_Y`, `MAG_OFF_Z`.
    #[must_use]
    pub const fn offset(&self) -> Vec3 {
        Vec3::new(self.off_x_g, self.off_y_g, self.off_z_g)
    }

    /// `MAG_SCALE_X`, `MAG_SCALE_Y`, `MAG_SCALE_Z`.
    #[must_use]
    pub const fn scale(&self) -> Vec3 {
        Vec3::new(self.scale_x, self.scale_y, self.scale_z)
    }
}

/// `p` as the header of a log that holds every input of every step
/// (`LOG_MODE` 2): what host tools (SITL, the JSBSim bridge, the MSP bench)
/// write, so `replay` accepts their logs. The core does not read `LOG_MODE`.
#[must_use]
pub fn for_replay_log(p: &Params) -> Params {
    let mut out = *p;
    out.system.log_mode = 2;
    out
}

/// The frame `FRAME_TYPE` names (quad X for an unknown value).
#[must_use]
pub fn frame(p: &Params) -> Frame {
    Frame::from_code(p.outputs.frame_type).unwrap_or(Frame::QuadX)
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
        f @ (Frame::QuadPlus | Frame::HexX | Frame::HexPlus | Frame::OctoX | Frame::OctoPlus) => {
            if k < f.motors() {
                i32::try_from(k + 1).unwrap_or(0)
            } else {
                0
            }
        }
    }
}

/// No board functions: every `OUTn_FUNC` -1 is the frame's default.
pub const NO_BOARD_FUNCTIONS: [u16; OUTPUTS] = [0; OUTPUTS];

/// Highest motor code of `OUTn_FUNC` (ADR-0048 2.2): motor at frame
/// position 1..=this (`MAX_MOTORS`). Higher codes (servo 33.., the later
/// functions) never drive a motor.
pub const MOTOR_CODES: i32 = 12;

/// The board file's default function of each output, in output order
/// (`Config::board_functions`, ADR-0048 3.1): a `[out.motor]` pin its
/// `positions` entry (1..8) or 0 when the board gives none (the frame's
/// default), a `[out.servo]` pin servo *k* (`SERVO_CODE_BASE + k`).
#[must_use]
pub fn board_function_of_servo(k: usize) -> u16 {
    u16::try_from(k).map_or(0, |k| SERVO_CODE_BASE.saturating_add(k))
}

/// Servo 1's function code (MAVLink's `ACTUATOR_OUTPUT_FUNCTION_SERVO1`).
pub const SERVO_CODE_BASE: u16 = 33;

/// The resolved `OUTn_FUNC` of output `k` (0-based): set, it is itself;
/// -1, the board file's function for that output (`board`, 0: none
/// given), else the frame's default.
fn out_code(p: &Params, frame: Frame, k: usize, board: &[u16; OUTPUTS]) -> i32 {
    match p.outputs.out_func().get(k).copied().unwrap_or(0) {
        -1 => match board.get(k).copied().unwrap_or(0) {
            0 => default_out(frame, k),
            b => i32::from(b),
        },
        v => v,
    }
}

/// The core motor index (0-based) each output drives on `frame`, `None`
/// for none, a function that is not a motor, or a position the frame does
/// not have.
#[must_use]
pub fn motor_outputs(p: &Params, frame: Frame, board: &[u16; OUTPUTS]) -> [Option<usize>; OUTPUTS] {
    let mut out = [None; OUTPUTS];
    for (k, slot) in out.iter_mut().enumerate() {
        let c = out_code(p, frame, k, board);
        *slot = usize::try_from(c - 1)
            .ok()
            .filter(|&m| c <= MOTOR_CODES && m < frame.motors());
    }
    out
}

/// Every motor position of `frame` is driven by exactly one output, no
/// output names a motor position the frame does not have, and none drives
/// a motor from an output the board does not have (`board_outputs`; 0: not
/// known, not checked). Functions that are not motors are not counted.
#[must_use]
pub fn motor_outputs_valid(
    p: &Params,
    frame: Frame,
    board_outputs: u8,
    board: &[u16; OUTPUTS],
) -> bool {
    let mut seen = [0u8; MAX_FRAME_MOTORS];
    for k in 0..OUTPUTS {
        let c = out_code(p, frame, k, board);
        if !(1..=MOTOR_CODES).contains(&c) {
            continue;
        }
        match usize::try_from(c - 1) {
            Ok(m) if m < frame.motors() => {
                if board_outputs != 0 && k >= usize::from(board_outputs) {
                    return false;
                }
                seen[m] += 1;
            }
            _ => return false,
        }
    }
    seen[..frame.motors()].iter().all(|&n| n == 1)
}

/// The four sticks and the switches each have their own channel (a switch
/// set to 0 is unused), and an assigned arm, kill or return switch has a
/// band that can be on (`LO < HI`).
#[must_use]
pub fn rc_channels_valid(p: &Params) -> bool {
    let mut used = 0u32;
    let rc = &p.rc;
    let bands = [
        (rc.arm_ch, rc.arm_lo_us, rc.arm_hi_us),
        (rc.kill_ch, rc.kill_lo_us, rc.kill_hi_us),
        (rc.rtl_ch, rc.rtl_lo_us, rc.rtl_hi_us),
    ];
    if bands.iter().any(|&(ch, lo, hi)| ch != 0 && lo >= hi) {
        return false;
    }
    let chans = rc
        .map()
        .into_iter()
        .chain([rc.arm_ch, rc.mode_ch, rc.rtl_ch, rc.kill_ch]);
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

/// The flight mode of an `RC_MODEn` value (the heartbeat's mode numbers,
/// [`FlightMode::from_selected_code`]).
#[must_use]
pub const fn mode_from_code(c: i32) -> Option<FlightMode> {
    FlightMode::from_selected_code(c)
}

/// A parameter in seconds as a [`Duration`] (not finite or not positive:
/// zero).
#[must_use]
pub fn seconds(s: f32) -> Duration {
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

/// The battery levels (`BAT_CELLS`, `BAT_DET_V`, `BAT_WARN_V`,
/// `BAT_CRIT_V`, `BAT_EMERG_V`).
#[must_use]
pub const fn battery(p: &Params) -> crate::battery::Thresholds {
    crate::battery::Thresholds {
        cells: p.battery.cells,
        detect_cell_v: p.battery.detect_cell_v,
        warn_cell_v: p.battery.warn_cell_v,
        crit_cell_v: p.battery.crit_cell_v,
        emerg_cell_v: p.battery.emerg_cell_v,
    }
}

/// Writes a vector into the three parameters `defs` names, x, y, z (as a
/// disarmed change, checked against their ranges); `false` when a value
/// is out of range or `defs` has fewer than three, and then earlier axes
/// may already be written.
pub fn set_vec3<'a>(p: &mut Params, defs: impl Iterator<Item = &'a Def>, v: Vec3) -> bool {
    let mut n = 0;
    for (d, x) in defs.zip([v.x, v.y, v.z]) {
        if p.set(&ParamId::from_name(d.param.name), ParamValue::F32(x), false)
            .is_err()
        {
            return false;
        }
        n += 1;
    }
    n == 3
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The core's table before ADR-0043 (PM1's fixture): 100 parameters,
    /// every value off its default.
    const PM1: &[u8] = include_bytes!("../../params/tests/fixtures/core-table-pm1.oxp");

    /// The fixture's entries, decoded by hand.
    fn pm1_entries() -> impl Iterator<Item = (ParamId, ParamValue)> {
        let n = oxi_params::image_len(PM1).unwrap();
        PM1[6..n - 4].chunks_exact(oxi_params::ENTRY_LEN).map(|e| {
            let mut name = [0u8; 16];
            name.copy_from_slice(&e[..16]);
            let raw = [e[17], e[18], e[19], e[20]];
            let v = match e[16] {
                0 => ParamValue::Bool(u32::from_le_bytes(raw) != 0),
                1 => ParamValue::I32(i32::from_le_bytes(raw)),
                2 => ParamValue::F32(f32::from_le_bytes(raw)),
                t => panic!("tag {t}"),
            };
            (ParamId::from_bytes(name), v)
        })
    }

    #[test]
    fn a_table_saved_before_the_groups_loads_with_every_value() {
        let mut p = Params::DEFAULT;
        // The same names as before the move: every entry of the image found
        // a parameter but ALLOC_AIRMODE, renamed AIRMODE without its prefix
        // (DL351): not migrated, it keeps the default.
        assert_eq!(p.load(PM1), Ok((99, 1)));
        // The count is the move's 104 plus SER7_FUNC and
        // SER8_FUNC (DL317), OUT9_FUNC..OUT16_FUNC (ADR-0048 AO2) and
        // OUT_TIM1..OUT_TIM8 (AO3), LAUNCH_CTL (DL351) and CRASH_AIR and
        // CRASH_GND (DL355), RC_KILL_LO, RC_KILL_HI, RC_RTL_LO and
        // RC_RTL_HI (DL357, switch bands), RC_ARM_LO and RC_ARM_HI
        // (DL358, arm switch band), GYRO_RPM_EN, GYRO_RPM_HMC and
        // GYRO_RPM_MIN (the gyro's RPM notch), GF_PREDICT (ADR-0057
        // NP6), EKF_MAG_DECL (DL481), LAND_CRAWL_ALT and LAND_CRAWL_VEL
        // (DL487), MIS_VEL_CRUISE (DL489), BAT_EMERG_V (the battery
        // emergency level, D12), which
        // the image predates;
        // with the plane class (ADR-0052) also FW_AIRFRAME, the three
        // FW_TRIM_* and FRAME_CLASS, and FW5's 7 stabilize, 12 rate and
        // 3 failsafe FW_* parameters, FW8's 8 altitude-hold and 4 launch
        // FW_* parameters; with the neural-network door
        // (ADR-0054) the 32 NN_* parameters.
        let plane = if cfg!(feature = "plane") { 39 } else { 0 };
        let nn = if cfg!(feature = "nn") { 32 } else { 0 };
        assert_eq!(Params::COUNT, 140 + plane + nn);
        let old = ParamId::from_name("ALLOC_AIRMODE");
        assert!(p.index_of(&old).is_none());
        let i = p.index_of(&ParamId::from_name("AIRMODE")).unwrap();
        assert_eq!(p.get(i), Some(Params::DEFS[i].param.default));
        for (id, v) in pm1_entries().filter(|(id, _)| *id != old) {
            let i = p.index_of(&id).unwrap();
            assert_eq!(p.get(i), Some(v), "{id:?}");
            assert_ne!(Some(v), Some(Params::DEFS[i].param.default), "{id:?}");
        }
    }

    #[test]
    fn a_group_field_is_the_parameter_of_its_name() {
        let mut p = Params::DEFAULT;
        p.set(
            &ParamId::from_name("RATE_RP_P"),
            ParamValue::F32(0.3),
            false,
        )
        .unwrap();
        p.set(&ParamId::from_name("RC_MODE6"), ParamValue::I32(7), false)
            .unwrap();
        p.set(&ParamId::from_name("VTX_PIT"), ParamValue::Bool(true), true)
            .unwrap();
        assert_eq!(p.rate.rp_p, 0.3);
        assert_eq!(p.rc.modes()[5], 7);
        assert!(p.vtx.pit);
    }

    #[test]
    fn every_default_is_valid_and_names_fit_mavlink() {
        let p = Params::DEFAULT;
        for (i, d) in Params::DEFS.iter().enumerate() {
            let d = &d.param;
            assert!(d.name.len() <= 16 && d.name.is_ascii(), "{}", d.name);
            let mut q = p;
            assert_eq!(
                q.set(&ParamId::from_name(d.name), d.default, false),
                Ok(i),
                "{}",
                d.name
            );
            assert_eq!(p.get(i), Some(d.default), "{}", d.name);
        }
    }

    fn set_i32(p: &mut Params, name: &str, v: i32) {
        p.set(&ParamId::from_name(name), ParamValue::I32(v), false)
            .unwrap();
    }

    #[test]
    fn the_default_outputs_give_each_motor_position_one_output() {
        let p = Params::DEFAULT;
        assert!(motor_outputs_valid(
            &p,
            Frame::QuadX,
            0,
            &NO_BOARD_FUNCTIONS
        ));
        // M1 rear right, M2 front right, M3 rear left, M4 front left.
        assert_eq!(
            motor_outputs(&p, Frame::QuadX, &NO_BOARD_FUNCTIONS)[..8],
            [Some(3), Some(0), Some(1), Some(2), None, None, None, None]
        );
    }

    #[test]
    fn a_motor_position_without_an_output_or_with_two_is_not_valid() {
        let mut p = Params::DEFAULT;
        set_i32(&mut p, "OUT1_FUNC", 1);
        assert!(
            !motor_outputs_valid(&p, Frame::QuadX, 0, &NO_BOARD_FUNCTIONS),
            "front right twice, rear right none"
        );
        set_i32(&mut p, "OUT2_FUNC", 4);
        assert!(
            motor_outputs_valid(&p, Frame::QuadX, 0, &NO_BOARD_FUNCTIONS),
            "swapped is fine"
        );
        set_i32(&mut p, "OUT3_FUNC", 0);
        assert!(
            !motor_outputs_valid(&p, Frame::QuadX, 0, &NO_BOARD_FUNCTIONS),
            "rear left has no output"
        );
    }

    #[test]
    fn other_frames_default_to_output_n_drives_motor_n_and_check_the_board() {
        let p = Params::DEFAULT;
        assert!(motor_outputs_valid(&p, Frame::HexX, 0, &NO_BOARD_FUNCTIONS));
        assert_eq!(
            motor_outputs(&p, Frame::HexX, &NO_BOARD_FUNCTIONS)[..8],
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
            &NO_BOARD_FUNCTIONS
        ));
        assert!(motor_outputs_valid(
            &p,
            Frame::QuadX,
            4,
            &NO_BOARD_FUNCTIONS
        ));
        assert!(motor_outputs_valid(
            &p,
            Frame::OctoPlus,
            8,
            &NO_BOARD_FUNCTIONS
        ));
    }

    #[test]
    fn two_rc_functions_on_one_channel_are_not_valid() {
        let mut p = Params::DEFAULT;
        assert!(rc_channels_valid(&p));
        set_i32(&mut p, "RC_MODE_CH", 5);
        assert!(
            !rc_channels_valid(&p),
            "arm and mode switch share channel 5"
        );
        set_i32(&mut p, "RC_MODE_CH", 0);
        assert!(rc_channels_valid(&p), "an unused switch does not count");
        set_i32(&mut p, "RC_MAP_YAW", 3);
        assert!(!rc_channels_valid(&p), "yaw and throttle share channel 3");
    }

    #[test]
    fn a_switch_band_that_can_never_be_on_is_not_valid() {
        let mut p = Params::DEFAULT;
        set_i32(&mut p, "RC_KILL_LO", 1700);
        set_i32(&mut p, "RC_KILL_HI", 1700);
        assert!(
            rc_channels_valid(&p),
            "an unused kill switch does not count"
        );
        set_i32(&mut p, "RC_KILL_CH", 8);
        assert!(!rc_channels_valid(&p), "kill band 1700..1700 is empty");
        set_i32(&mut p, "RC_KILL_HI", 2100);
        assert!(rc_channels_valid(&p));
        set_i32(&mut p, "RC_RTL_CH", 7);
        set_i32(&mut p, "RC_RTL_LO", 1500);
        set_i32(&mut p, "RC_RTL_HI", 1300);
        assert!(!rc_channels_valid(&p), "return band LO above HI");
        set_i32(&mut p, "RC_RTL_HI", 2100);
        assert!(rc_channels_valid(&p));
        // The arm switch is on channel 5 by default, so its band counts.
        set_i32(&mut p, "RC_ARM_LO", 1800);
        set_i32(&mut p, "RC_ARM_HI", 1800);
        assert!(!rc_channels_valid(&p), "arm band 1800..1800 is empty");
        set_i32(&mut p, "RC_ARM_CH", 0);
        assert!(rc_channels_valid(&p), "an unused arm switch does not count");
    }

    #[test]
    fn the_vehicle_is_the_frame_and_the_spin_of_the_board() {
        let mut p = Params::DEFAULT;
        assert_eq!(
            vehicle(&p, false),
            core_vehicle::MultirotorParams::quad_x_5inch()
        );
        set_i32(&mut p, "FRAME_TYPE", 2);
        let v = vehicle(&p, true);
        assert_eq!(v.frame, Frame::HexX);
        assert!(v.yaw_moment_per_thrust_m < 0.0);
    }

    #[test]
    fn a_board_file_position_is_the_default_and_a_set_output_overrides_it() {
        // The Crazyflie's order (its board file: M1 front right, M2 rear
        // right, M3 rear left, M4 front left).
        let mut board = NO_BOARD_FUNCTIONS;
        board[..4].copy_from_slice(&[1, 4, 2, 3]);
        let mut p = Params::DEFAULT;
        assert_eq!(
            motor_outputs(&p, Frame::QuadX, &board)[..4],
            [Some(0), Some(3), Some(1), Some(2)]
        );
        assert!(motor_outputs_valid(&p, Frame::QuadX, 4, &board));
        // Without the board's order: the frame's default (Betaflight's).
        assert_eq!(
            motor_outputs(&p, Frame::QuadX, &NO_BOARD_FUNCTIONS)[..4],
            [Some(3), Some(0), Some(1), Some(2)]
        );
        // OUT2_FUNC set overrides the board.
        set_i32(&mut p, "OUT2_FUNC", 3);
        set_i32(&mut p, "OUT4_FUNC", 4);
        assert_eq!(
            motor_outputs(&p, Frame::QuadX, &board)[..4],
            [Some(0), Some(2), Some(1), Some(3)]
        );
    }

    #[test]
    fn sixteen_outputs_and_motor_codes_up_to_twelve() {
        let mut p = Params::DEFAULT;
        // OUT9..OUT16 exist and default to the board's function.
        assert_eq!(p.outputs.out_func(), [-1; OUTPUTS]);
        // Motor 4 moved from OUT1 to OUT16: valid where the board has 16.
        set_i32(&mut p, "OUT1_FUNC", 0);
        set_i32(&mut p, "OUT16_FUNC", 4);
        assert_eq!(
            motor_outputs(&p, Frame::QuadX, &NO_BOARD_FUNCTIONS)[15],
            Some(3)
        );
        assert!(motor_outputs_valid(
            &p,
            Frame::QuadX,
            16,
            &NO_BOARD_FUNCTIONS
        ));
        // ... and not on a board with four outputs: an output past the board.
        assert!(!motor_outputs_valid(
            &p,
            Frame::QuadX,
            4,
            &NO_BOARD_FUNCTIONS
        ));
        // Code 12 is a motor code, but a quad has no position 12.
        set_i32(&mut p, "OUT16_FUNC", 12);
        assert!(!motor_outputs_valid(
            &p,
            Frame::QuadX,
            0,
            &NO_BOARD_FUNCTIONS
        ));
        assert_eq!(
            motor_outputs(&p, Frame::QuadX, &NO_BOARD_FUNCTIONS)[15],
            None
        );
        assert!(
            p.set(&ParamId::from_name("OUT1_FUNC"), ParamValue::I32(13), false)
                .is_err()
        );
    }

    #[test]
    fn a_servo_output_of_the_board_is_not_a_motor() {
        // Four motors, then a servo pin: the servo's default (code 33)
        // drives no motor and does not refuse arming.
        let mut board = NO_BOARD_FUNCTIONS;
        board[4] = board_function_of_servo(0);
        assert_eq!(board[4], 33);
        let p = Params::DEFAULT;
        assert_eq!(motor_outputs(&p, Frame::QuadX, &board)[4], None);
        assert!(motor_outputs_valid(&p, Frame::QuadX, 5, &board));
        // A duplicate stays a refusal with the servo there.
        let mut p = Params::DEFAULT;
        set_i32(&mut p, "OUT5_FUNC", 1);
        assert!(!motor_outputs_valid(&p, Frame::QuadX, 5, &board));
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
        // Room for the whole table of any build (a plane build with the
        // neural-network door is past the F4 store's 4096 bytes: that limit
        // is the firmware's compile-time check, per image).
        let mut buf = [0u8; 8192];
        for (old, new) in [(0, 1), (1, 0)] {
            let mut saved = Params::DEFAULT;
            // The old number as the old build stored it.
            set_i32(&mut saved, "ARM_POS_REQ", old);
            let n = saved_as_format_1(&saved, &mut buf);
            let mut p = Params::DEFAULT;
            let (applied, skipped) = p.load(&buf[..n]).unwrap();
            assert_eq!((applied, skipped), (Params::COUNT, 0));
            assert_eq!(p.arming.pos_req, new, "saved {old}");
        }
    }

    #[test]
    fn a_table_saved_now_loads_unchanged() {
        // Room for the whole table of any build (a plane build with the
        // neural-network door is past the F4 store's 4096 bytes: that limit
        // is the firmware's compile-time check, per image).
        let mut buf = [0u8; 8192];
        let mut saved = Params::DEFAULT;
        set_i32(&mut saved, "ARM_POS_REQ", 2);
        let n = saved.encode(&mut buf);
        let mut p = Params::DEFAULT;
        assert_eq!(p.load(&buf[..n]), Ok((Params::COUNT, 0)));
        assert_eq!(p, saved);
    }

    #[test]
    fn a_calibration_vector_is_written_within_its_ranges() {
        let mut p = Params::DEFAULT;
        let v = Vec3::new(0.1, -0.2, 0.3);
        assert!(set_vec3(&mut p, AccelCalParams::DEFS.iter(), v));
        assert_eq!(p.accel_cal.offset(), v);
        // A scale of 2 is outside 0.8..=1.25: refused.
        assert!(!set_vec3(
            &mut p,
            MagCalParams::DEFS.iter().skip(3),
            Vec3::new(2.0, 1.0, 1.0)
        ));
        assert_eq!(p.mag_cal.scale(), Vec3::new(1.0, 1.0, 1.0));
    }

    #[test]
    fn seconds_convert_and_a_bad_value_is_zero() {
        assert_eq!(seconds(5.0), Duration::from_millis(5000));
        assert_eq!(seconds(f32::NAN), Duration::from_micros(0));
        assert_eq!(seconds(-1.0), Duration::from_micros(0));
    }
}
