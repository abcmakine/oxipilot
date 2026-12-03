// SPDX-License-Identifier: BSD-3-Clause
//! The VTOL class (ADR-0053), only with the `vtol` feature: a skeleton, no
//! code until stage V1.
//!
//! A VTOL takes off and lands as a multirotor and cruises as a plane. It
//! is its own class but owns little: it reuses the multirotor's control
//! (`crate::multirotor`) in hover and the plane's (`crate::plane`) in
//! cruise, and adds the transition between them and the blending of the
//! two sets of outputs. A VTOL build therefore needs both the multirotor
//! code and the `plane` feature. Its frames, in the `core-vehicle` frame
//! table planned for stage V2: the quadplane (four lift motors and a
//! conventional plane with its own pusher or puller) first; the
//! tailsitter and the tilt-rotor later, each a new table entry with its
//! own transition.
//!
//! Files planned here, by stage (ADR-0053 section "VTOL"):
//!
//! - `mod.rs`: the class's control step, choosing hover, transition or
//!   cruise (V2);
//! - `transition.rs`: the front and back transitions, their airspeed or
//!   time thresholds and their abort (V4);
//! - `blend.rs`: the lift motors and the plane's outputs mixed during a
//!   transition (V4);
//! - `params.rs`: the `VT_*` parameter groups (V2 on).
//!
//! Until V1 this folder holds this comment only (ADR-0046, amendment of
//! 2026-12-02).
