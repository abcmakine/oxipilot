// SPDX-License-Identifier: BSD-3-Clause
//! The compass calibration's results (ADR-0043), a group of the core's table
//! ([`crate::params::Params`]).

oxi_params::group! {
    /// Compass calibration.
    pub struct MagCalParams in "Compass calibration" {
        /// Compass hard-iron offset, body x: the reading is used as (raw - offset) * scale. Written by
        /// the compass calibration (PX4 CAL_MAG0_XOFF); 0 means not calibrated
        pub off_x_g: f32 = 0.0 as "MAG_OFF_X", range -1.5..=1.5, unit "G", flags [DISARMED_ONLY];
        /// Compass hard-iron offset, body y (PX4 CAL_MAG0_YOFF). Written by the compass calibration
        pub off_y_g: f32 = 0.0 as "MAG_OFF_Y", range -1.5..=1.5, unit "G", flags [DISARMED_ONLY];
        /// Compass hard-iron offset, body z (PX4 CAL_MAG0_ZOFF). Written by the compass calibration
        pub off_z_g: f32 = 0.0 as "MAG_OFF_Z", range -1.5..=1.5, unit "G", flags [DISARMED_ONLY];
        /// Compass scale, body x: the diagonal soft-iron and axis-gain correction (PX4
        /// CAL_MAG0_XSCALE). Written by the compass calibration
        pub scale_x: f32 = 1.0 as "MAG_SCALE_X", range 0.8..=1.25, flags [DISARMED_ONLY];
        /// Compass scale, body y (PX4 CAL_MAG0_YSCALE). Written by the compass calibration
        pub scale_y: f32 = 1.0 as "MAG_SCALE_Y", range 0.8..=1.25, flags [DISARMED_ONLY];
        /// Compass scale, body z (PX4 CAL_MAG0_ZSCALE). Written by the compass calibration
        pub scale_z: f32 = 1.0 as "MAG_SCALE_Z", range 0.8..=1.25, flags [DISARMED_ONLY];
    }
}
