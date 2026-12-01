// SPDX-License-Identifier: BSD-3-Clause
//! The hover thrust's parameters (ADR-0043), a group of the core's table
//! ([`crate::params::Params`]).

oxi_params::group! {
    /// Hover thrust.
    pub struct HoverParams in "Hover thrust", class MULTIROTOR {
        /// Hover thrust each arm starts from: the motor command that holds the vehicle in a hover (PX4
        /// MPC_THR_HOVER and its default; PX4's Crazyflie airframe sets 0.7). Learned in flight by
        /// PX4's hover thrust estimator within this value +-0.2 and written by the autopilot at disarm
        /// after a flight whose estimate converged for at least 2 s (not under BENCH_PROFILE nor in a
        /// thrust hop); the board then saves it. Set 0.5 to learn again
        pub thr_hover: f32 = 0.5 as "THR_HOVER", range 0.1..=0.8, flags [DISARMED_ONLY];
        /// What the board does with a hover thrust learned in flight (ADR-0022): 0 (default) keeps it
        /// until power-off and says so, the operator saves it with Save; 1 saves the whole parameter
        /// table by itself 8 s after the disarm and restarts. On the F405 a save erases a flash sector
        /// across a reset: power lost in that second or two loses the stored table
        pub thr_hover_save: i32 = 0 as "THR_HOVER_SAVE", range 0..=1, flags [DISARMED_ONLY];
    }
}
