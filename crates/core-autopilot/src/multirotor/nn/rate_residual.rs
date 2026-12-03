// SPDX-License-Identifier: BSD-3-Clause
//! The rate set-point residual port: a term added to the body-rate target
//! of every rate-loop step (`core-control`'s `set_rate_sp_residual`).

use core_types::nn::NnPort;

use super::port::{Bound, PortSpec};

/// Rate set-point residual: 0.5 rad/s per axis, 10 rad/s², 5 steps.
pub const SPEC: PortSpec = PortSpec {
    port: NnPort::RateSetpointResidual as u8,
    len: 3,
    bound: Bound::PerAxis([0.5, 0.5, 0.5]),
    slew_per_s: 10.0,
    max_age_1khz: 5,
    refuse_ood: true,
};

port_tests!(SPEC);
