// SPDX-License-Identifier: BSD-3-Clause
//! The fence plan's parameters (ADR-0043, ADR-0057 NP6), a group of the
//! core's table ([`crate::params::Params`]).

oxi_params::group! {
    /// Geofence.
    pub struct FenceParams in "Geofence" {
        /// Fence plan: judge its polygons and circles where the vehicle would stop (its velocity,
        /// braking at POS_ACC_HOR with POS_JERK_MAX) as well as where it is, so the fence action
        /// starts before the boundary is crossed (PX4 GF_PREDICT). The cylinder around home is not
        /// predicted: its radius caps the outward speed in the position modes instead
        pub predict: i32 = 1 as "GF_PREDICT", range 0..=1;
    }
}
