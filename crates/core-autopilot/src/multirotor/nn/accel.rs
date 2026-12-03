// SPDX-License-Identifier: BSD-3-Clause
//! The acceleration residual port: a term added to the acceleration set
//! point, north and east before the tilt (`flight.rs`), up before the
//! collective (`control.rs`). Up by 0.15 g is 0.15 x the hover thrust,
//! since the collective is `hover * (1 + a / g)`.

use core_types::nn::NnPort;

use super::port::{Bound, PortSpec};

/// Acceleration residual: 1.5 m/s² horizontal (length), 0.15 x hover
/// thrust vertical (0.15 g), 10 m/s³, 20 steps. Components: north, east,
/// up, m/s².
pub const SPEC: PortSpec = PortSpec {
    port: NnPort::AccelerationResidual as u8,
    len: 3,
    bound: Bound::Horizontal {
        horizontal: 1.5,
        vertical: 0.15 * crate::GRAVITY_MPS2,
    },
    slew_per_s: 10.0,
    max_age_1khz: 20,
    refuse_ood: true,
};

port_tests!(SPEC);
