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
        /// What a network problem does: 0 (default) drops the port and says why (NN off: ...); 1 also refuses arming while a port in active mode is not fed, is fed by another model or over its budget
        pub strict: i32 = 0 as "NN_STRICT", range 0..=1;
        /// Time an engaged port's blend takes from 0 to 1 after its first valid result in flight
        pub ramp_s: f32 = 1.0 as "NN_RAMP_S", range 0.1..=10.0, unit "s";
        /// Monitor port: 0 (default) off, 1 shadow, 2 active (a score for the log and the ground station; it never actuates)
        pub mon_mode: i32 = 0 as "NN_MON_MODE", range 0..=2;
        /// Monitor port: the model whose results it takes, as the low 24 bits of the network's hash (a MAVLink parameter is a float, exact to 2^24); any other is refused
        pub mon_hash: i32 = 0 as "NN_MON_HASH", range 0..=16777215, flags [DISARMED_ONLY];
        /// Rate feedforward port (torque per axis after the rate PID, bound 0.10): 0 (default) off, 1 shadow (computed and logged, not applied), 2 active
        pub rate_ff_mode: i32 = 0 as "NN_RATE_FF_MODE", range 0..=2, flags [DISARMED_ONLY];
        /// Rate feedforward port: fraction of its hard bound that applies (lowers it, never raises it)
        pub rate_ff_gain: f32 = 1.0 as "NN_RATE_FF_GAIN", range 0.0..=1.0;
        /// Rate feedforward port: the model whose results it takes (the low 24 bits of its hash)
        pub rate_ff_hash: i32 = 0 as "NN_RATE_FF_HASH", range 0..=16777215, flags [DISARMED_ONLY];
        /// Rate set-point residual port (body-rate target, bound 0.5 rad/s): 0 (default) off, 1 shadow, 2 active
        pub rate_sp_mode: i32 = 0 as "NN_RATE_SP_MODE", range 0..=2, flags [DISARMED_ONLY];
        /// Rate set-point residual port: fraction of its hard bound that applies
        pub rate_sp_gain: f32 = 1.0 as "NN_RATE_SP_GAIN", range 0.0..=1.0;
        /// Rate set-point residual port: the model whose results it takes (the low 24 bits of its hash)
        pub rate_sp_hash: i32 = 0 as "NN_RATE_SP_HASH", range 0..=16777215, flags [DISARMED_ONLY];
        /// Acceleration residual port (acceleration set point, bound 1.5 m/s2 horizontal and 0.15 x hover thrust vertical): 0 (default) off, 1 shadow, 2 active
        pub acc_mode: i32 = 0 as "NN_ACC_MODE", range 0..=2, flags [DISARMED_ONLY];
        /// Acceleration residual port: fraction of its hard bound that applies
        pub acc_gain: f32 = 1.0 as "NN_ACC_GAIN", range 0.0..=1.0;
        /// Acceleration residual port: the model whose results it takes (the low 24 bits of its hash)
        pub acc_hash: i32 = 0 as "NN_ACC_HASH", range 0..=16777215, flags [DISARMED_ONLY];
        /// Hover-thrust correction port (added to the hover-thrust estimate, bound 0.05): 0 (default) off, 1 shadow, 2 active
        pub hover_mode: i32 = 0 as "NN_HOVER_MODE", range 0..=2, flags [DISARMED_ONLY];
        /// Hover-thrust correction port: fraction of its hard bound that applies
        pub hover_gain: f32 = 1.0 as "NN_HOVER_GAIN", range 0.0..=1.0;
        /// Hover-thrust correction port: the model whose results it takes (the low 24 bits of its hash)
        pub hover_hash: i32 = 0 as "NN_HOVER_HASH", range 0..=16777215, flags [DISARMED_ONLY];
    }
}

oxi_params::group! {
    /// Neural network: the platform's side (stage NNb/NNc): which result
    /// instance feeds each port, the on-board runner and the companion
    /// link. Read by the firmware and `sim-runner`, never by the step.
    pub struct NnPlatformParams in "Neural network", class MULTIROTOR {
        /// Monitor port: the result instance it takes, 0 (default) the on-board runner, 1 a companion over MAVLink (OXI_NN_RESULT)
        pub mon_src: i32 = 0 as "NN_MON_SRC", range 0..=1;
        /// Rate feedforward port: the result instance it takes (0 on-board runner, 1 companion)
        pub rate_ff_src: i32 = 0 as "NN_RATE_FF_SRC", range 0..=1;
        /// Rate set-point residual port: the result instance it takes (0 on-board runner, 1 companion)
        pub rate_sp_src: i32 = 0 as "NN_RATE_SP_SRC", range 0..=1;
        /// Acceleration residual port: the result instance it takes (0 on-board runner, 1 companion)
        pub acc_src: i32 = 0 as "NN_ACC_SRC", range 0..=1;
        /// Hover-thrust correction port: the result instance it takes (0 on-board runner, 1 companion)
        pub hover_src: i32 = 0 as "NN_HOVER_SRC", range 0..=1;
        /// The on-board runner's rate (the reference runner on the NN executor, result instance 0); 0 stops it
        pub run_hz: i32 = 50 as "NN_RUN_HZ", range 0..=1000, unit "Hz";
        /// The port the on-board runner's results are for (0 monitor, 1 rate feedforward, 2 rate set-point residual, 3 acceleration residual, 4 hover thrust)
        pub run_port: i32 = 0 as "NN_RUN_PORT", range 0..=4;
        /// The on-board runner's input 0: an index of the observation vector (default 4, RATE_X)
        pub run_in0: i32 = 4 as "NN_RUN_IN0", range 0..=63;
        /// The on-board runner's input 1: an index of the observation vector (default 5, RATE_Y)
        pub run_in1: i32 = 5 as "NN_RUN_IN1", range 0..=63;
        /// The on-board runner's input 2: an index of the observation vector (default 6, RATE_Z)
        pub run_in2: i32 = 6 as "NN_RUN_IN2", range 0..=63;
        /// The on-board runner's input 3: an index of the observation vector (default 26, MOTOR_0)
        pub run_in3: i32 = 26 as "NN_RUN_IN3", range 0..=63;
        /// The on-board runner's input 4: an index of the observation vector (default 34, BAT_V)
        pub run_in4: i32 = 34 as "NN_RUN_IN4", range 0..=63;
        /// The on-board runner's input 5: an index of the observation vector (default 35, BAT_A)
        pub run_in5: i32 = 35 as "NN_RUN_IN5", range 0..=63;
        /// The most of the time the on-board runner may take, over its own last second (it skips a turn above it)
        pub duty_max: i32 = 50 as "NN_DUTY_MAX", range 1..=90, unit "%";
        /// Rate of the observation vector sent to a companion over MAVLink (OXI_NN_SNAPSHOT) while NN_ENABLE is 1; 0 (default) sends none
        pub tx_hz: i32 = 0 as "NN_TX_HZ", range 0..=250, unit "Hz";
    }
}
