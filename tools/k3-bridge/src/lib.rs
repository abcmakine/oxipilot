// SPDX-License-Identifier: BSD-3-Clause
//! The K3 flight controller's MAVLink bridge (ADR-0059 Decision 7): runs on
//! the board's Linux, opens the R5F's RPMsg endpoint and forwards whole
//! MAVLink frames between it and a UDP ground station. The forwarding is
//! host-tested ([`forward`], [`frames`]); only opening the endpoint is
//! Linux's ([`rpmsg`]).

pub mod forward;
pub mod frames;
#[cfg(target_os = "linux")]
pub mod rpmsg;
