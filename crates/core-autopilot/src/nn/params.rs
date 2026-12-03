// SPDX-License-Identifier: BSD-3-Clause
//! The neural-network door's parameters (ADR-0054, ADR-0043), only in a
//! build with the `nn` feature. Per port: a mode, a gain that can only
//! lower its hard bound, and the hash of the model it accepts results
//! from (runtime data, so a new model needs no new image).

oxi_params::group! {
    /// Neural network.
    pub struct NnParams in "Neural network", class MULTIROTOR {
        /// The neural-network door: 0 (default) off, the step does nothing for it beyond one branch and every port reports off; 1 the ports follow their own NN_*_MODE
        pub enable: i32 = 0 as "NN_ENABLE", range 0..=1, flags [DISARMED_ONLY];
        /// What a network problem (a model mismatch) does: 0 (default) drops the port and says why; 1 also refuses arming (the refusal is stage NNb; today 1 acts as 0)
        pub strict: i32 = 0 as "NN_STRICT", range 0..=1;
        /// Time an engaged port's blend takes from 0 to 1 after its first valid result in flight
        pub ramp_s: f32 = 1.0 as "NN_RAMP_S", range 0.1..=10.0, unit "s";
        /// Monitor port: 0 (default) off, 1 shadow, 2 active (a score for the log and the ground station; it never actuates)
        pub mon_mode: i32 = 0 as "NN_MON_MODE", range 0..=2;
        /// Monitor port: the model hash (the 32 bits of the network's hash) whose results it takes; any other is refused
        pub mon_hash: i32 = 0 as "NN_MON_HASH", range -2147483648..=2147483647, flags [DISARMED_ONLY];
        /// Rate feedforward port (torque per axis after the rate PID, bound 0.10): 0 (default) off, 1 shadow (computed and logged, not applied), 2 active
        pub rate_ff_mode: i32 = 0 as "NN_RATE_FF_MODE", range 0..=2, flags [DISARMED_ONLY];
        /// Rate feedforward port: fraction of its hard bound that applies (lowers it, never raises it)
        pub rate_ff_gain: f32 = 1.0 as "NN_RATE_FF_GAIN", range 0.0..=1.0;
        /// Rate feedforward port: the model hash whose results it takes
        pub rate_ff_hash: i32 = 0 as "NN_RATE_FF_HASH", range -2147483648..=2147483647, flags [DISARMED_ONLY];
        /// Rate set-point residual port (body-rate target, bound 0.5 rad/s): 0 (default) off, 1 shadow, 2 active
        pub rate_sp_mode: i32 = 0 as "NN_RATE_SP_MODE", range 0..=2, flags [DISARMED_ONLY];
        /// Rate set-point residual port: fraction of its hard bound that applies
        pub rate_sp_gain: f32 = 1.0 as "NN_RATE_SP_GAIN", range 0.0..=1.0;
        /// Rate set-point residual port: the model hash whose results it takes
        pub rate_sp_hash: i32 = 0 as "NN_RATE_SP_HASH", range -2147483648..=2147483647, flags [DISARMED_ONLY];
        /// Acceleration residual port (acceleration set point, bound 1.5 m/s2 horizontal and 0.15 x hover thrust vertical): 0 (default) off, 1 shadow, 2 active
        pub acc_mode: i32 = 0 as "NN_ACC_MODE", range 0..=2, flags [DISARMED_ONLY];
        /// Acceleration residual port: fraction of its hard bound that applies
        pub acc_gain: f32 = 1.0 as "NN_ACC_GAIN", range 0.0..=1.0;
        /// Acceleration residual port: the model hash whose results it takes
        pub acc_hash: i32 = 0 as "NN_ACC_HASH", range -2147483648..=2147483647, flags [DISARMED_ONLY];
        /// Hover-thrust correction port (added to the hover-thrust estimate, bound 0.05): 0 (default) off, 1 shadow, 2 active
        pub hover_mode: i32 = 0 as "NN_HOVER_MODE", range 0..=2, flags [DISARMED_ONLY];
        /// Hover-thrust correction port: fraction of its hard bound that applies
        pub hover_gain: f32 = 1.0 as "NN_HOVER_GAIN", range 0.0..=1.0;
        /// Hover-thrust correction port: the model hash whose results it takes
        pub hover_hash: i32 = 0 as "NN_HOVER_HASH", range -2147483648..=2147483647, flags [DISARMED_ONLY];
    }
}
