// SPDX-License-Identifier: BSD-3-Clause
//! The rover class (ADR-0053), only with the `rover` feature: a skeleton,
//! no code until stage R1.
//!
//! A rover is a ground vehicle on wheels or tracks, and a boat is a frame
//! of the same class (a surface vessel steers and throttles in the plane
//! of the water as a rover does on the ground). Its frames, in the
//! `core-vehicle` frame table planned for stage R2: ackermann (steering
//! servo and throttle), differential or skid steering (left and right
//! drive), and boat (differential thrust, or rudder and throttle).
//!
//! Files planned here, by stage (ADR-0053 section "Rover"):
//!
//! - `mod.rs`: the class's control step (step 7 for a rover), its safe
//!   state and output check (R2);
//! - `mix.rs`: steering and throttle to the frame's outputs (R2);
//! - `params.rs`: the `RV_*` parameter groups (R2 on);
//! - `speed.rs` and `steer.rs`: ground speed and yaw rate or heading
//!   control (R4);
//! - `nav.rs`: waypoint following with a pure-pursuit path (R6).
//!
//! Until R1 this folder holds this comment only (ADR-0046, amendment of
//! 2026-12-02).
