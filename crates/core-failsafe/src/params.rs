// SPDX-License-Identifier: BSD-3-Clause
//! The failsafe's parameters (ADR-0043): groups declared beside the code that reads them and
//! composed into the core's table, `core_autopilot::params::Params`.

oxi_params::group! {
    /// Failsafe.
    pub struct FailsafeParams in "Failsafe" {
        /// Failsafe: hold before the action (PX4 COM_FAIL_ACT_T)
        pub hold_s: f32 = 5.0 as "FS_HOLD_T", range 0.0..=30.0, unit "s", flags [MULTIROTOR];
        /// Automatic landing (Return, Land, failsafe, mission Land): descent rate below LAND_FINAL_ALT,
        /// and the whole descent without a height (PX4 MPC_LAND_SPEED)
        pub descent_vel_mps: f32 = 0.7 as "FS_DESCENT_VEL", range 0.3..=3.0, unit "m/s", flags [MULTIROTOR];
        /// RC lost after this long without frames (PX4 COM_RC_LOSS_T)
        pub rc_timeout_s: f32 = 0.5 as "RC_TIMEOUT_T", range 0.1..=5.0, unit "s", flags [DISARMED_ONLY];
    }
}
