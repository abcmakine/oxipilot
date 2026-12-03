// SPDX-License-Identifier: BSD-3-Clause
//! The rate feedforward port: a term added to the normalised torque per
//! axis after the rate PID, before the allocator (ADR-0054 section 5.2).

use core_types::nn::NnPort;

use super::port::{Bound, PortSpec};

/// Rate feedforward: 0.10 normalised torque per axis, 1.0 /s, 2 steps.
pub const SPEC: PortSpec = PortSpec {
    port: NnPort::RateFeedforward as u8,
    len: 3,
    bound: Bound::PerAxis([0.10, 0.10, 0.10]),
    slew_per_s: 1.0,
    max_age_1khz: 2,
    refuse_ood: true,
};

port_tests!(SPEC);
