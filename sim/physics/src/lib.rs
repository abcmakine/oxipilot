// SPDX-License-Identifier: Apache-2.0
//! Rigid-body dynamics and environment model.
//!
//! `no_std`: the same code runs on the host (SITL) and on the MCU (SIH, sim-in-hardware).
//! SIH is the only layer that catches the "the code is correct but does not keep up with the loop" error
//! (plan §6.5); it comes for free because the physics is written `no_std`.
//!
//! # Frames
//!
//! - World: NED (x north, y east, z down). The ground surface is `z = ground_z_m`;
//!   height is `-z`.
//! - Body: FRD (x forward, y right, z down).
//! - The attitude `att` is the body-to-world transform.
//!
//! # Licence note
//!
//! This crate is Apache-2.0 and cannot use the GPL `core-types`; that is why it carries its own
//! small [`math`] module (ADR-0004 update). The conversion from simulation types
//! to core types is done inside the GPL `sim-runner`.
#![no_std]
#![forbid(unsafe_code)]
#![deny(missing_docs)]

pub mod body;
pub mod math;

pub use body::{
    BodyParams, BodyState, Environment, MAX_CONTACT_DECEL_MPS2, StepInfo, Wrench, step,
};
pub use math::{Quat, V3};
