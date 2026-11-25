// SPDX-License-Identifier: BSD-3-Clause
//! The estimator that follows PX4's EKF2 (ADR-0041), written beside
//! today's filter. **Not in use yet**: nothing in the core calls it until
//! package E7. Package E1 holds the state layout, the covariance
//! arithmetic and the output predictor's data, to measure their cost.
//!
//! The arithmetic is generic over the number of error states `N`, so the
//! tests and the host timing cover the four sets in one build; the set a
//! firmware is built with is [`STATES`], chosen by a feature of this
//! crate (`ekf-22`, `ekf-18`, `ekf-16`; none: 24, the default).
//!
//! - [`state`]: the layout of the four sets, the nominal state, injection.
//! - [`covariance`]: the nominal prediction and the block-form covariance
//!   prediction (and the dense reference).
//! - [`fuse`]: one scalar fusion with EKF2's gate and variance checks.
//! - [`output`]: the output predictor.
//! - [`buffer`]: the fixed-size ring buffers (package E2).
//! - [`imu`]: IMU increments, down-sampling, clipping (E2).
//! - [`init`]: tilt alignment and the initial variances (E2).
//! - [`baro`]: barometer height fusion (E2).
//! - [`health`]: variance and state limits, numerical faults, bias
//!   inhibition, bad accelerometer (E2).
//! - [`filter`]: the filter behind the boundary of ADR-0041 part 6:
//!   both halves, the queues, the correction (E2).
//! - [`checks`]: PX4's GNSS quality checks and the 10 s start (E3).
//! - [`gnss`]: GNSS position and velocity fusion, `GPS_MODE`, the
//!   queued scalar operations (E3).
//! - [`reset`]: horizontal velocity, position and yaw resets with their
//!   deltas, the local origin (E3).
//! - [`aiding`]: fake position, dead reckoning, the validity and accuracy
//!   of the horizontal solution (E3; fake position planned for E6).
//! - [`hgt_bias`]: the bias of a height source against the filter's
//!   height (E3b).
//! - [`gnss_hgt`]: GNSS height fusion and the height reference with its
//!   fallback (E3b).
//! - [`magmodel`]: the world magnetic model (E4), re-exported from the
//!   crate's top-level [`crate::magmodel`]; E1's placeholder tables are
//!   gone (DL170).

pub mod aiding;
pub mod baro;
pub mod buffer;
pub mod checks;
pub mod covariance;
pub mod filter;
pub mod fuse;
pub mod gnss;
pub mod gnss_hgt;
pub mod health;
pub mod hgt_bias;
pub mod imu;
pub mod init;
pub use crate::magmodel;
pub mod output;
pub mod reset;
pub mod state;

#[cfg(test)]
mod tests;
#[cfg(test)]
mod tests_e2;
#[cfg(test)]
mod tests_e3;
#[cfg(test)]
mod tests_e3b;

#[cfg(any(
    all(feature = "ekf-22", feature = "ekf-18"),
    all(feature = "ekf-22", feature = "ekf-16"),
    all(feature = "ekf-18", feature = "ekf-16"),
))]
compile_error!("choose at most one of the features ekf-22, ekf-18, ekf-16");

/// Error states of the set this build uses (ADR-0041 decision 3).
#[cfg(feature = "ekf-22")]
pub const STATES: usize = 22;
/// Error states of the set this build uses (ADR-0041 decision 3).
#[cfg(feature = "ekf-18")]
pub const STATES: usize = 18;
/// Error states of the set this build uses (ADR-0041 decision 3).
#[cfg(feature = "ekf-16")]
pub const STATES: usize = 16;
/// Error states of the set this build uses (ADR-0041 decision 3).
#[cfg(not(any(feature = "ekf-22", feature = "ekf-18", feature = "ekf-16")))]
pub const STATES: usize = 24;

/// The delayed half's data for `N` error states: the state at the fusion
/// horizon and its covariance (ADR-0041 part 6). The IMU and observation
/// queues arrive with E2.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Delayed<const N: usize> {
    /// The state at the fusion horizon.
    pub x: state::Nominal<N>,
    /// Its covariance.
    pub p: covariance::Cov<N>,
}

impl<const N: usize> Delayed<N> {
    /// Zero state, zero covariance.
    #[must_use]
    pub const fn zero() -> Self {
        Self {
            x: state::Nominal::zero(),
            p: [[0.0; N]; N],
        }
    }

    /// One prediction of the state and the covariance.
    pub fn predict(
        &mut self,
        d: &covariance::ImuDelta,
        noise: &covariance::Noise,
        inhibit: covariance::Inhibit,
    ) {
        let t = covariance::transition(&self.x, d);
        covariance::predict(&mut self.p, &t, noise, inhibit);
        self.x = covariance::predict_state(&self.x, d);
    }

    /// One scalar fusion; an applied correction is injected into the state.
    pub fn fuse(
        &mut self,
        h: &fuse::SparseRow,
        innovation: f32,
        obs_var: f32,
        gate_sd: f32,
        gain_mask: u32,
    ) -> fuse::Fusion<N> {
        let r = fuse::fuse_scalar(&mut self.p, h, innovation, obs_var, gate_sd, gain_mask);
        if let fuse::Fusion::Applied { dx, .. } = &r {
            self.x.inject(dx);
        }
        r
    }
}

/// The gain mask that lets every one of `n` states be corrected.
#[must_use]
pub const fn all_states(n: usize) -> u32 {
    if n >= 32 { u32::MAX } else { (1u32 << n) - 1 }
}

/// Bytes of RAM of E1's part of the filter for `N` error states: the
/// delayed state and covariance and the output predictor (with its
/// history ring). The whole filter is [`filter_ram_bytes`].
#[must_use]
pub const fn ram_bytes<const N: usize>() -> usize {
    core::mem::size_of::<Delayed<N>>() + core::mem::size_of::<output::OutputPredictor>()
}

/// Bytes of RAM of the whole filter of `N` error states (package E2):
/// both halves, the IMU and observation queues and the correction.
#[must_use]
pub const fn filter_ram_bytes<const N: usize>() -> usize {
    core::mem::size_of::<filter::Ekf<N>>()
}
