// SPDX-License-Identifier: GPL-3.0-or-later
//! SO(3)/SE_2(3) Lie group operations, quaternion, fixed-size matrix helpers.
//!
//! `core-types` carries only data types; everything that needs a transcendental
//! function (`sqrt`, `sin`, `atan2`) is here and works in `no_std` with `libm`.
//!
//! - [`ext`]: norm, normalization, quaternion product, rotation, Euler
//!   conversions for `Vec3`/`Quat` (extension traits).
//! - [`mat`]: fixed-size matrix type `Mat<R, C>` that lives on the stack.
//! - [`so3`]: SO(3) exponential/logarithm maps and the left Jacobian.
//! - [`se23`]: SE₂(3) (attitude + velocity + position) group operations.
//!
//! The rules are the same as for the core: `f32` only, no allocation, no panic. Undefined cases such as
//! normalizing a zero-length vector return a neutral value.
#![no_std]
#![forbid(clippy::mem_forget)]
#![forbid(unsafe_code)]
#![deny(missing_docs)]

pub mod ext;
pub mod filter;
pub mod mat;
pub mod se23;
pub mod so3;

pub use ext::{QuatExt, Vec3Ext};
pub use mat::{Mat, Mat3};
pub use se23::Se23;

#[cfg(test)]
mod tests;
