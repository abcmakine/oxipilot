// SPDX-License-Identifier: BSD-3-Clause
//! Control: attitude (P) → angular rate (PID) and vertical speed (PI).
//!
//! # The rate loop (ADR-0030)
//!
//! PX4's multicopter rate controller (`mc_rate_control`, its behaviour and
//! default numbers; clean-room log 2026-11-19), in our own code:
//!
//! ```text
//! τ = K · (P ⊙ e + ∫ I ⊙ e dt − D ⊙ dω_f/dt + FF ⊙ ω_sp),   e = ω_sp − ω_f
//! ```
//!
//! `τ` is a **normalised torque**, as PX4's: 1 is the full demand the
//! normalised mixer maps to the actuators (ADR-0030), not newton-metres, so
//! nothing in the loop knows the vehicle's mass, inertia or motors and the
//! gains depend on the vehicle class (PX4 tunes them per airframe). `ω_f`
//! is the gyro through the main low-pass (`GYRO_LPF_HZ`, ADR-0021); the
//! derivative is taken on it, not on the error (a set point step gives no
//! kick), and low-passed again ([`AttitudeGains::d_filter_hz`],
//! `GYRO_DLPF_HZ`, PX4 `IMU_DGYRO_CUTOFF`, default [`D_LPF_HZ`]).
//! Oxipilot has no feed-forward and `K` is 1 (PX4's defaults).
//!
//! The integrator, as PX4's: bounded per axis ([`AttitudeGains::i_max`],
//! PX4 `MC_RR_INT_LIM` 0.3), its gain reduced for large errors (the
//! factor `1 − (e / 400 deg/s)²`, PX4's remedy for the bounce-back after a
//! flip), not grown towards a side the mixer could not deliver on the last
//! step, frozen while the caller says the vehicle may be landed
//! ([`AttitudeController::set_integrating`]: PX4 freezes it while landed or
//! maybe landed), and cleared by a reset (PX4 at disarm).
#![no_std]
#![forbid(unsafe_code)]
#![forbid(clippy::mem_forget)]
#![deny(missing_docs)]

pub mod params;
pub mod rpm_notch;
pub use params::{AltitudeParams, ManualParams, PositionParams, RateParams, StabilizeParams};
pub use rpm_notch::{RpmNotch, RpmNotchConfig};

mod attitude;
mod stick;
mod tilt;
mod velocity;

pub use attitude::{
    AttitudeController, AttitudeGains, AttitudeSetpoint, D_LPF_HZ, I_FACTOR_RPS, YAW_TORQUE_LPF_HZ,
};
pub use stick::{StickAccelerationXy, StickLimits};
pub use tilt::{attitude_from_euler, tilt_compensate, tilt_compensated_thrust, tilt_from_accel};
pub use velocity::{ClimbRateController, HorizontalVelocityController};

pub(crate) fn clamp_sym(v: f32, lim: f32) -> f32 {
    if v.is_nan() {
        0.0
    } else {
        v.clamp(-lim.abs(), lim.abs())
    }
}
