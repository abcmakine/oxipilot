// SPDX-License-Identifier: BSD-3-Clause
//! The hover-thrust correction port: a term added to the hover-thrust
//! estimate the control step uses (`control.rs`); the estimator itself
//! learns on without it.

use core_types::nn::NnPort;

use super::port::{Bound, PortSpec};

/// Hover-thrust correction: ±0.05 normalised, 0.05 /s, 200 steps.
pub const SPEC: PortSpec = PortSpec {
    port: NnPort::HoverThrust as u8,
    len: 1,
    bound: Bound::PerAxis([0.05, 0.0, 0.0]),
    slew_per_s: 0.05,
    max_age_1khz: 200,
    refuse_ood: true,
};

port_tests!(SPEC);
