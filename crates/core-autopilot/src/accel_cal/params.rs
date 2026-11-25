// SPDX-License-Identifier: BSD-3-Clause
//! The accelerometer calibration's results (ADR-0043), a group of the core's table
//! ([`crate::params::Params`]).

oxi_params::group! {
    /// Accelerometer calibration.
    pub struct AccelCalParams in "Accelerometer calibration" {
        /// Accelerometer offset, body x: the reading is used as (raw - offset) * scale. Written by the
        /// six-side calibration (PX4 CAL_ACC0_XOFF); 0 means not calibrated
        pub off_x_mps2: f32 = 0.0 as "ACC_OFF_X", range -3.0..=3.0, unit "m/s^2", flags [DISARMED_ONLY];
        /// Accelerometer offset, body y: the reading is used as (raw - offset) * scale. Written by the
        /// six-side calibration (PX4 CAL_ACC0_YOFF); 0 means not calibrated
        pub off_y_mps2: f32 = 0.0 as "ACC_OFF_Y", range -3.0..=3.0, unit "m/s^2", flags [DISARMED_ONLY];
        /// Accelerometer offset, body z: the reading is used as (raw - offset) * scale. Written by the
        /// six-side calibration (PX4 CAL_ACC0_ZOFF); 0 means not calibrated
        pub off_z_mps2: f32 = 0.0 as "ACC_OFF_Z", range -3.0..=3.0, unit "m/s^2", flags [DISARMED_ONLY];
        /// Accelerometer scale, body x (PX4 CAL_ACC0_XSCALE). Written by the six-side calibration
        pub scale_x: f32 = 1.0 as "ACC_SCALE_X", range 0.8..=1.2, flags [DISARMED_ONLY];
        /// Accelerometer scale, body y (PX4 CAL_ACC0_YSCALE). Written by the six-side calibration
        pub scale_y: f32 = 1.0 as "ACC_SCALE_Y", range 0.8..=1.2, flags [DISARMED_ONLY];
        /// Accelerometer scale, body z (PX4 CAL_ACC0_ZSCALE). Written by the six-side calibration
        pub scale_z: f32 = 1.0 as "ACC_SCALE_Z", range 0.8..=1.2, flags [DISARMED_ONLY];
    }
}
