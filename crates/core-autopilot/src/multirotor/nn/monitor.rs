// SPDX-License-Identifier: BSD-3-Clause
//! The monitor port: a score for events, the log and (stage NNb, under
//! `NN_STRICT` 1) a pre-arm refusal; it never actuates.

use core_types::nn::NnPort;

use super::port::{Bound, PortSpec};

/// The monitor: no bound, no slew; the score as the network sent it.
pub const SPEC: PortSpec = PortSpec {
    port: NnPort::Monitor as u8,
    len: 1,
    bound: Bound::None,
    slew_per_s: f32::INFINITY,
    max_age_1khz: 200,
    refuse_ood: false,
};

port_tests!(SPEC);
