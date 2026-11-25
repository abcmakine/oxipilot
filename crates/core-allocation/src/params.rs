// SPDX-License-Identifier: BSD-3-Clause
//! The allocation's parameters (ADR-0043): groups declared beside the code that reads them and
//! composed into the core's table, `core_autopilot::params::Params`.

oxi_params::group! {
    /// Allocation.
    pub struct AllocationParams in "Allocation" {
        /// How the collective thrust makes room for the torques when the motors saturate (PX4
        /// MC_AIRMODE): 0 thrust is only lowered, roll/pitch gives way at low thrust (default, as PX4);
        /// 1 thrust moves up or down for roll/pitch, yaw never raises it; 2 thrust moves for yaw too
        pub airmode: i32 = 0 as "ALLOC_AIRMODE", range 0..=2, flags [DISARMED_ONLY];
        /// Lowest motor command while armed, as a share of full command (PX4 DSHOT_MIN and its default;
        /// brushed motors want more, the Crazyflie 0.08): the motors do not drop below it in the air,
        /// so they keep turning and answer at once. Too low and a motor can stop or lose sync in a fast
        /// descent; too high and the vehicle will not come down at low throttle
        pub mot_idle: f32 = 0.055 as "MOT_IDLE", range 0.02..=0.2, flags [DISARMED_ONLY];
    }
}
