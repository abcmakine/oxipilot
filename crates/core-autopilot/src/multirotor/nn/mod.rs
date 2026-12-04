// SPDX-License-Identifier: BSD-3-Clause
//! The multirotor's neural-network ports (ADR-0054 section 5.2): where a
//! network's result may act, each with its hard bound, slew limit and
//! maximum age. One port per file, its envelope one [`port::PortSpec`]
//! constant; [`port`] is the state machine they share. Only in a build
//! with the `nn` feature; at run time only with `NN_ENABLE` 1.
//!
//! Each term enters before the allocator and the output check, at one
//! line of the loop it acts on (`control.rs`, `flight.rs`, `core-control`),
//! and adds nothing at all (not even a zero) while its port is not acting,
//! so the loop's numbers are those of a build without the door.

/// Every port's envelope tests, in its own file: `port_tests!(SPEC);`.
macro_rules! port_tests {
    ($spec:path) => {
        #[cfg(test)]
        mod port_tests {
            use super::*;
            use crate::multirotor::nn::testkit as k;
            #[test]
            fn a_result_above_the_bound_is_clamped() {
                k::above_the_bound_is_clamped(&$spec);
            }
            #[test]
            fn the_gain_lowers_the_bound() {
                k::the_gain_lowers_the_bound(&$spec);
            }
            #[test]
            fn the_term_is_slew_limited() {
                k::the_term_is_slew_limited(&$spec);
            }
            #[test]
            fn the_blend_ramps_in() {
                k::the_blend_ramps_in(&$spec);
            }
            #[test]
            fn a_lost_source_decays_to_zero() {
                k::a_lost_source_decays_to_zero(&$spec);
            }
            #[test]
            fn a_saturated_port_latches_until_disarm() {
                k::a_saturated_port_latches_until_disarm(&$spec);
            }
            #[test]
            fn a_nan_result_has_no_effect() {
                k::a_nan_result_has_no_effect(&$spec);
            }
            #[test]
            fn a_stale_or_future_result_has_no_effect() {
                k::a_stale_or_future_result_has_no_effect(&$spec);
            }
            #[test]
            fn another_model_is_ignored() {
                k::another_model_is_ignored(&$spec);
            }
            #[test]
            fn off_and_shadow_never_act() {
                k::off_and_shadow_never_act(&$spec);
            }
            #[test]
            fn nothing_acts_on_the_ground() {
                k::nothing_acts_on_the_ground(&$spec);
            }
        }
    };
}

pub mod accel;
pub mod boot;
pub mod hover;
pub mod monitor;
pub mod port;
pub mod rate_ff;
pub mod rate_residual;
mod strict;
#[cfg(test)]
mod testkit;

use core_types::nn::{NN_PORTS, NnPort, NnResult};
use core_types::{Inputs, Outputs, Vec3};

use crate::Autopilot;
use crate::nn::params::NnParams;
use boot::{NnOff, NnPlatform};
pub use port::Tally;
use port::{Port, PortConfig, Tick};

/// The ports' state, in the order of `NnPort::ALL`.
#[derive(Clone, Debug)]
pub struct Nn {
    ports: [Port; NN_PORTS],
    /// What each port did with its results (for the platform's status).
    tally: [Tally; NN_PORTS],
    /// `NN_ENABLE` was 1 on the last step (a change to 0 resets the ports).
    on: bool,
    /// The torque the last step commanded (the observation vector).
    pub(crate) last_torque: Vec3,
    /// The last step ran under position control (the position error is
    /// known).
    pub(crate) position_control: bool,
    /// What the platform can feed the ports with (the boot check);
    /// `None`: not told, nothing is checked.
    platform: Option<NnPlatform>,
}

impl Nn {
    /// Every port off.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            ports: [
                Port::new(monitor::SPEC),
                Port::new(rate_ff::SPEC),
                Port::new(rate_residual::SPEC),
                Port::new(accel::SPEC),
                Port::new(hover::SPEC),
            ],
            tally: [Tally {
                ok: 0,
                foreign: 0,
                shape: 0,
                stale: 0,
                nonfinite: 0,
                ood: 0,
            }; NN_PORTS],
            on: false,
            last_torque: Vec3::ZERO,
            position_control: false,
            platform: None,
        }
    }

    fn applied(&self, p: NnPort) -> Option<[f32; core_types::nn::NN_TERM_MAX]> {
        self.ports[p as usize].applied()
    }

    /// The rate feedforward's torque, normalised (`None`: nothing added).
    #[must_use]
    pub fn rate_ff(&self) -> Option<Vec3> {
        self.applied(NnPort::RateFeedforward)
            .map(|t| Vec3::new(t[0], t[1], t[2]))
    }

    /// The rate set-point residual, rad/s.
    #[must_use]
    pub fn rate_sp_residual(&self) -> Option<Vec3> {
        self.applied(NnPort::RateSetpointResidual)
            .map(|t| Vec3::new(t[0], t[1], t[2]))
    }

    /// The acceleration residual, north and east, m/s².
    #[must_use]
    pub fn accel_ne(&self) -> Option<[f32; 2]> {
        self.applied(NnPort::AccelerationResidual)
            .map(|t| [t[0], t[1]])
    }

    /// The acceleration residual, up, m/s².
    #[must_use]
    pub fn accel_up(&self) -> Option<f32> {
        self.applied(NnPort::AccelerationResidual).map(|t| t[2])
    }

    /// The hover-thrust correction, normalised.
    #[must_use]
    pub fn hover(&self) -> Option<f32> {
        self.applied(NnPort::HoverThrust).map(|t| t[0])
    }
}

impl Default for Nn {
    fn default() -> Self {
        Self::new()
    }
}

/// The outputs a result for port `p` carries (`NnResult::len`).
#[must_use]
pub const fn port_len(p: NnPort) -> u8 {
    match p {
        NnPort::Monitor => monitor::SPEC.len,
        NnPort::RateFeedforward => rate_ff::SPEC.len,
        NnPort::RateSetpointResidual => rate_residual::SPEC.len,
        NnPort::AccelerationResidual => accel::SPEC.len,
        NnPort::HoverThrust => hover::SPEC.len,
    }
}

/// A port's runtime settings from the `NN` group.
fn config(p: &NnParams, port: NnPort) -> PortConfig {
    #[allow(
        clippy::cast_sign_loss,
        reason = "a hash is stored as the bits of an i32"
    )]
    let (mode, gain, hash) = match port {
        NnPort::Monitor => (p.mon_mode, 1.0, p.mon_hash as u32),
        NnPort::RateFeedforward => (p.rate_ff_mode, p.rate_ff_gain, p.rate_ff_hash as u32),
        NnPort::RateSetpointResidual => (p.rate_sp_mode, p.rate_sp_gain, p.rate_sp_hash as u32),
        NnPort::AccelerationResidual => (p.acc_mode, p.acc_gain, p.acc_hash as u32),
        NnPort::HoverThrust => (p.hover_mode, p.hover_gain, p.hover_hash as u32),
    };
    PortConfig {
        mode,
        gain,
        hash,
        ramp_s: p.ramp_s,
    }
}

impl Autopilot {
    /// The ports' step (before control): each port takes this step's
    /// result if it is its own, and its status goes into `out.nn`. With
    /// `NN_ENABLE` 0 this is one branch (the ports' code is out of line)
    /// and every port reports off.
    #[inline]
    pub(crate) fn nn_ports(&mut self, input: &Inputs<'_>, out: &mut Outputs) {
        if self.params.nn.enable == 1 || self.nn.on {
            self.nn_ports_on(input, out);
        }
    }

    #[inline(never)]
    fn nn_ports_on(&mut self, input: &Inputs<'_>, out: &mut Outputs) {
        if self.params.nn.enable != 1 {
            let platform = self.nn.platform;
            self.nn = Nn::new();
            self.nn.platform = platform;
            return;
        }
        self.nn.on = true;
        let dt_s = self.config.dt_s();
        let armed = self.mode.allows_armed();
        #[allow(clippy::cast_possible_truncation, reason = "the step counter wraps")]
        let seq = self.steps as u32;
        let result: Option<&NnResult> = input.nn_result.as_ref();
        for (i, p) in NnPort::ALL.into_iter().enumerate() {
            let tick = Tick {
                seq,
                dt_s,
                loop_hz: self.config.loop_rate_hz,
                armed,
                flying: armed && !self.landed,
                result: result.filter(|r| r.port == p as u8),
            };
            out.nn[i] =
                self.nn.ports[i].step(&config(&self.params.nn, p), &tick, &mut self.nn.tally[i]);
        }
    }

    /// What the observation vector needs of this step's outputs (after
    /// control); nothing with `NN_ENABLE` 0.
    #[inline]
    pub(crate) fn nn_record(&mut self, out: &Outputs) {
        if self.nn.on {
            self.nn.last_torque = out.demanded_wrench.torque_nm;
            self.nn.position_control = out.control_mode == core_types::ControlMode::PositionControl;
        }
    }

    /// What port `p` did with its results since `NN_ENABLE` went to 1
    /// (zero while it is 0), for the platform's status line.
    #[must_use]
    pub fn nn_tally(&self, p: NnPort) -> Tally {
        self.nn.tally[p as usize]
    }

    /// The platform tells what it can feed the ports with (once, at boot):
    /// from then on [`Self::nn_off`] checks each port against it, and
    /// under `NN_STRICT` 1 an active port that fails refuses arming.
    pub fn set_nn_platform(&mut self, platform: NnPlatform) {
        self.nn.platform = Some(platform);
    }

    /// Why port `p` is off at boot (ADR-0054 section 6a), against the
    /// platform's facts and the parameters now; `None`: it can be fed, or
    /// the platform did not say what it carries.
    #[must_use]
    pub fn nn_off(&self, p: NnPort) -> Option<NnOff> {
        let platform = self.nn.platform?;
        boot::check(p, &self.params, &platform, self.config.loop_rate_hz)
    }

    /// Whether the door ran in the last step (`NN_ENABLE` 1).
    #[must_use]
    pub const fn nn_on(&self) -> bool {
        self.nn.on
    }

    /// What a port adds this step (`None`: nothing), for tests and
    /// diagnostics.
    #[must_use]
    pub fn nn_port_applied(&self, p: NnPort) -> Option<[f32; core_types::nn::NN_TERM_MAX]> {
        self.nn.applied(p)
    }
}
