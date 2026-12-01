// SPDX-License-Identifier: BSD-3-Clause
//! The allocation's parameters (ADR-0043): groups declared beside the code that reads them and
//! composed into the core's table, `core_autopilot::params::Params`.

oxi_params::group! {
    /// Allocation.
    pub struct AllocationParams in "Allocation", class MULTIROTOR {
        /// How the collective thrust makes room for the torques when the motors saturate (PX4
        /// MC_AIRMODE): 0 thrust is only lowered, roll/pitch gives way at low thrust (PX4's default);
        /// 1 thrust moves up or down for roll/pitch, yaw never raises it; 2 thrust moves for yaw too
        /// (default: full authority at zero throttle on every axis; a large yaw demand raises the
        /// thrust whatever the stick or the climb loop asks). On the
        /// ground (landed) LAUNCH_CTL decides whether it applies
        pub airmode: i32 = 2 as "AIRMODE", range 0..=2, flags [DISARMED_ONLY];
        /// Launch control: on the ground with a manual throttle (Stabilize, Manual), the vehicle
        /// can yaw, hop or tilt to take off. 1 (default): while landed the rate integrator is held
        /// at zero, P and D act on the sticks and airmode stays on, so a stick leans the vehicle on
        /// its feet at zero throttle and centring it returns every motor to idle. Motors spin up on
        /// a stick move: keep clear of the propellers. 0: airmode is off while landed and the
        /// motors stay at idle at the bottom of the stick whatever the sticks do
        pub launch_ctl: bool = true as "LAUNCH_CTL", flags [DISARMED_ONLY];
        /// Lowest motor command while armed, as a share of full command (PX4 DSHOT_MIN and its default;
        /// brushed motors want more, the Crazyflie 0.08): the motors do not drop below it in the air,
        /// so they keep turning and answer at once. Too low and a motor can stop or lose sync in a fast
        /// descent; too high and the vehicle will not come down at low throttle
        pub mot_idle: f32 = 0.055 as "MOT_IDLE", range 0.02..=0.2, flags [DISARMED_ONLY];
    }
}
