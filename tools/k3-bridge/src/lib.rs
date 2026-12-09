// SPDX-License-Identifier: BSD-3-Clause
//! The K3 flight controller's MAVLink bridge (ADR-0059 Decision 7): runs on
//! the board's Linux, opens the R5F's RPMsg endpoint and forwards whole
//! MAVLink frames between it and a UDP ground station; with `--log`, writes
//! the flight log from the R5F's log endpoint into `.oxl` files
//! ([`log_file`], ADR-0059 Decision 9). The forwarding and the log files
//! are host-tested ([`forward`], [`frames`], [`log_file`]); only opening
//! the endpoint is Linux's ([`rpmsg`]).

pub mod forward;
pub mod frames;
pub mod log_file;
#[cfg(target_os = "linux")]
pub mod rpmsg;
