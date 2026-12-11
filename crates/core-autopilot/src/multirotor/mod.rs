// SPDX-License-Identifier: BSD-3-Clause
//! Multirotor-only code (ADR-0046): what holds for a vehicle that flies
//! on a thrust vector along body z and lands vertically. The rest of the
//! crate is the vehicle-independent part (modes, arming, RC, failsafe,
//! mission, commands); a new vehicle class gets its own folder beside
//! this one.

pub(crate) mod blind;
mod control;
pub(crate) mod drag;
mod flight;
pub(crate) mod ground;
pub(crate) mod guards;
pub mod hop;
pub mod hover;
mod landed;
pub(crate) mod liftoff;
pub(crate) mod motors;
pub(crate) mod navigation;
#[cfg(feature = "nn")]
pub mod nn;
mod takeoff;
