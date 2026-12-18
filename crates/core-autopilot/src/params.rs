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
//! [`platform`] holds what only the platform reads, until PM3; `outputs`
//! the output functions and `rc` the radio-control checks.

use core_types::{Duration, FlightMode, ParamId, ParamValue, Vec3};
use core_vehicle::{Frame, MAX_FRAME_MOTORS};
use oxi_params::Def;
pub use oxi_params::{Group, Table};

mod outputs;
pub mod platform;
mod rc;

pub use crate::accel_cal::params::AccelCalParams;
pub use crate::battery::params::BatteryParams;
pub use crate::fence::params::FenceParams;
pub use crate::hover::params::HoverParams;
pub use crate::mag_cal::params::MagCalParams;
pub use crate::multirotor::guards::params::CrashParams;
pub use outputs::{
    MOTOR_CODES, NO_BOARD_FUNCTIONS, SERVO_CODE_BASE, board_function_of_servo, frame,
    motor_outputs, motor_outputs_valid, vehicle,
};
pub use platform::{OutputParams, PortParams, SensorParams, SystemParams, VtxParams};
pub use rc::{mode_from_code, rc_channels_valid};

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
        /// Plane navigation (ADR-0060).
        #[cfg(feature = "plane")]
        pub fw_nav: crate::plane::params::FwNavParams,
        /// Plane take-off and landing (ADR-0060 PN2, PN3).
        #[cfg(feature = "plane")]
        pub fw_lnd: crate::plane::params::FwLandParams,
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
mod tests;
