// SPDX-License-Identifier: BSD-3-Clause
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
//! # Independence note
//!
//! This crate does not use `core-types`; it carries its own small [`math`] module (a licence
//! rule until ADR-0040, kept so the models can be used without the core). The conversion from
//! simulation types to core types is done inside `sim-runner`.
#![no_std]
#![forbid(unsafe_code)]
#![deny(missing_docs)]

pub mod body;
pub mod math;

pub use body::{
    BodyParams, BodyState, Environment, MAX_CONTACT_DECEL_MPS2, StepInfo, Wrench, step,
};
pub use math::{Quat, V3};
