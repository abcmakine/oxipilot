// SPDX-License-Identifier: BSD-3-Clause
//! The sub class (ADR-0053), only with the `sub` feature: a skeleton, no
//! code until stage S1.
//!
//! A sub is an underwater vehicle, a remotely operated vehicle (ROV) on a
//! tether first. Its frames, in the `core-vehicle` frame table planned for
//! stage S2, are vectored thruster layouts (six thrusters with four
//! vectored horizontally and two vertical, and eight-thruster heavy
//! layouts), mixed by the same allocation as a multirotor's motors but in
//! six degrees of freedom and with reversible thrust. Depth comes from a
//! water pressure sensor, not from a barometer or GNSS (no GNSS under
//! water).
//!
//! Files planned here, by stage (ADR-0053 section "Sub"):
//!
//! - `mod.rs`: the class's control step (step 7 for a sub), its safe
//!   state (thrusters stopped, the vehicle floats up if ballasted to) and
//!   output check (S2);
//! - `params.rs`: the `SUB_*` parameter groups (S2 on);
//! - `depth.rs`: depth from the pressure sensor and depth hold (S4);
//! - `attitude.rs`: attitude and heading hold in six degrees of freedom
//!   (S4).
//!
//! Until S1 this folder holds this comment only (ADR-0046, amendment of
//! 2026-12-02).
