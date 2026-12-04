// SPDX-License-Identifier: BSD-3-Clause
//! The per-port boot check (ADR-0054 sections 6a and 7, stage NNe): can
//! the source a port is bound to (`NN_<PORT>_SRC`) feed it at all, in
//! time, within the board's budget, with the model the port expects? A
//! port that fails is off: the platform does not hand it a result, says
//! once why (`NN off: <port> <why>`, [`NnOff::write`]), and under
//! `NN_STRICT` 1 an active port that fails refuses arming
//! ([`NnOff::reject_reason`]).
//!
//! A pure function of the parameters, the loop rate and what the platform
//! carries ([`NnPlatform`]), so the board, the SITL and a test run the
//! same check and it can be run again whenever a parameter changes (the
//! "boot" is when a model and its bindings are taken, not only the
//! power-on).

use core_types::RejectReason;
use core_types::nn::NnPort;

use super::port::{HASH_MASK, PortSpec};
use crate::nn::signals::NN_OBS_LEN;
use crate::params::Params;

/// The smallest maximum age (steps at 1 kHz) a companion can serve: a few
/// ms of round trip over a link (ADR-0054 section 7, model (d)).
pub const COMPANION_MIN_AGE_1KHZ: u32 = 20;

/// The on-board runner's model, as the image carries it.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct NnRunner {
    /// The model's hash (the port compares its low 24 bits).
    pub hash: u32,
    /// Multiply-accumulates of one inference.
    pub macs: u32,
    /// The observation-vector indices it reads (`NN_RUN_IN0..`), at most 6.
    pub inputs: u8,
}

/// What the platform can feed the ports with: the facts of the image and
/// the board, not parameters.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct NnPlatform {
    /// The on-board runner (result instance 0); `None`: the image has none.
    pub runner: Option<NnRunner>,
    /// The board's budget, multiply-accumulates per ms of the core
    /// (`[nn] step_macs_per_ms`); 0: not known, the budget is not checked.
    pub step_macs_per_ms: u32,
}

/// Why a port is off at boot.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum NnOff {
    /// Its source does not feed it: no on-board runner in the image, the
    /// runner is stopped (`NN_RUN_HZ` 0) or runs for another port
    /// (`NN_RUN_PORT`).
    NoSource,
    /// Its source cannot deliver within the port's maximum age: a
    /// companion for a port younger than [`COMPANION_MIN_AGE_1KHZ`], or a
    /// runner slower than the port's age allows.
    Latency,
    /// The runner at `NN_RUN_HZ` takes more of the core than
    /// `NN_DUTY_MAX` of the board's budget.
    Budget,
    /// The runner's model is not the one the port expects
    /// (`NN_<PORT>_HASH`), low 24 bits of each.
    Model {
        /// The runner's model.
        got: u32,
        /// The port's parameter.
        want: u32,
    },
    /// A runner input (`NN_RUN_INn`) is not an index of the image's
    /// observation vector.
    Input {
        /// Which input, 0..
        n: u8,
        /// Its index.
        index: u8,
    },
}

impl NnOff {
    /// The arm refusal it is under `NN_STRICT` 1 for an active port.
    #[must_use]
    pub const fn reject_reason(self) -> RejectReason {
        match self {
            Self::NoSource => RejectReason::NnNoSource,
            Self::Latency | Self::Budget => RejectReason::NnBudget,
            Self::Model { .. } | Self::Input { .. } => RejectReason::NnModelMismatch,
        }
    }

    /// The words after `NN off: <port> `.
    ///
    /// # Errors
    /// Those of `w`.
    pub fn write(self, w: &mut impl core::fmt::Write) -> core::fmt::Result {
        match self {
            Self::NoSource => w.write_str("no source"),
            Self::Latency => w.write_str("latency"),
            Self::Budget => w.write_str("budget"),
            Self::Model { got, want } => write!(w, "model {got:06x} != {want:06x}"),
            Self::Input { n, index } => write!(w, "input {n} index {index}"),
        }
    }
}

/// A port's short name, as in the status lines (`NN_<PORT>_*` in lower
/// case).
#[must_use]
pub const fn port_name(p: NnPort) -> &'static str {
    match p {
        NnPort::Monitor => "mon",
        NnPort::RateFeedforward => "rate_ff",
        NnPort::RateSetpointResidual => "rate_sp",
        NnPort::AccelerationResidual => "acc",
        NnPort::HoverThrust => "hover",
    }
}

/// The port's mode (`NN_<PORT>_MODE`: 0 off, 1 shadow, 2 active).
#[must_use]
pub const fn port_mode(p: &Params, port: NnPort) -> i32 {
    let n = &p.nn;
    match port {
        NnPort::Monitor => n.mon_mode,
        NnPort::RateFeedforward => n.rate_ff_mode,
        NnPort::RateSetpointResidual => n.rate_sp_mode,
        NnPort::AccelerationResidual => n.acc_mode,
        NnPort::HoverThrust => n.hover_mode,
    }
}

/// The port's envelope.
const fn spec(p: NnPort) -> PortSpec {
    match p {
        NnPort::Monitor => super::monitor::SPEC,
        NnPort::RateFeedforward => super::rate_ff::SPEC,
        NnPort::RateSetpointResidual => super::rate_residual::SPEC,
        NnPort::AccelerationResidual => super::accel::SPEC,
        NnPort::HoverThrust => super::hover::SPEC,
    }
}

/// The port's source and expected hash (`NN_<PORT>_SRC`, `_HASH`).
fn binding(p: &Params, port: NnPort) -> (i32, i32) {
    let (n, s) = (&p.nn, &p.nn_platform);
    match port {
        NnPort::Monitor => (s.mon_src, n.mon_hash),
        NnPort::RateFeedforward => (s.rate_ff_src, n.rate_ff_hash),
        NnPort::RateSetpointResidual => (s.rate_sp_src, n.rate_sp_hash),
        NnPort::AccelerationResidual => (s.acc_src, n.acc_hash),
        NnPort::HoverThrust => (s.hover_src, n.hover_hash),
    }
}

/// Whether `port` can be fed by its source; `Some`: why not. Checked in
/// this order: the source, the runner's inputs, its model, the age, the
/// budget.
#[must_use]
pub fn check(port: NnPort, p: &Params, platform: &NnPlatform, loop_hz: f32) -> Option<NnOff> {
    let spec = spec(port);
    let (src, hash) = binding(p, port);
    if src == 1 {
        // A companion: its model is known only from its results (the
        // port refuses another hash then); the age is known now.
        return (spec.max_age_1khz < COMPANION_MIN_AGE_1KHZ).then_some(NnOff::Latency);
    }
    let run = &p.nn_platform;
    let Some(runner) = platform.runner.filter(|_| src == 0) else {
        return Some(NnOff::NoSource);
    };
    if run.run_hz <= 0 || run.run_port != port as i32 {
        return Some(NnOff::NoSource);
    }
    let ins = [
        run.run_in0,
        run.run_in1,
        run.run_in2,
        run.run_in3,
        run.run_in4,
        run.run_in5,
    ];
    for (n, &i) in ins.iter().enumerate().take(usize::from(runner.inputs)) {
        if usize::try_from(i).map_or(true, |i| i >= NN_OBS_LEN) {
            #[allow(clippy::cast_possible_truncation, reason = "six inputs, 0..=63")]
            return Some(NnOff::Input {
                n: n as u8,
                index: i.clamp(0, 255) as u8,
            });
        }
    }
    #[allow(
        clippy::cast_sign_loss,
        reason = "a hash is stored as the bits of an i32"
    )]
    let want = hash as u32 & HASH_MASK;
    let got = runner.hash & HASH_MASK;
    if got != want {
        return Some(NnOff::Model { got, want });
    }
    // The runner delivers once per period: the age reaches a period.
    #[allow(clippy::cast_precision_loss, reason = "rates are small")]
    let period_steps = libm::ceilf(loop_hz / run.run_hz as f32);
    // A loop rate that is not a number gives no period: late.
    #[allow(clippy::cast_precision_loss, reason = "ages are small")]
    let in_time = period_steps <= spec.max_age(loop_hz) as f32;
    if !in_time {
        return Some(NnOff::Latency);
    }
    if platform.step_macs_per_ms > 0 {
        // MACs per ms the runner needs against the share it may take.
        let need = u64::from(runner.macs) * u64::from(run.run_hz.unsigned_abs()) * 100;
        let may = u64::from(platform.step_macs_per_ms)
            * 1000
            * u64::from(run.duty_max.clamp(0, 100).unsigned_abs());
        if need > may {
            return Some(NnOff::Budget);
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    const RUNNER: NnPlatform = NnPlatform {
        runner: Some(NnRunner {
            hash: 0xAD6C_A29B,
            macs: 64,
            inputs: 6,
        }),
        step_macs_per_ms: 500,
    };

    /// The defaults with the hover port bound to the runner's model.
    fn hover_on_runner() -> Params {
        let mut p = Params::default();
        p.nn_platform.run_port = NnPort::HoverThrust as i32;
        p.nn.hover_hash = 0x6C_A29B;
        p
    }

    #[test]
    fn a_port_bound_to_the_runner_with_its_model_is_on() {
        assert_eq!(
            check(NnPort::HoverThrust, &hover_on_runner(), &RUNNER, 1000.0),
            None
        );
    }

    #[test]
    fn an_image_without_a_runner_has_no_source() {
        let none = NnPlatform {
            runner: None,
            step_macs_per_ms: 0,
        };
        assert_eq!(
            check(NnPort::HoverThrust, &hover_on_runner(), &none, 1000.0),
            Some(NnOff::NoSource)
        );
    }

    #[test]
    fn a_runner_for_another_port_or_stopped_is_no_source() {
        let p = hover_on_runner();
        assert_eq!(
            check(NnPort::Monitor, &p, &RUNNER, 1000.0),
            Some(NnOff::NoSource)
        );
        let mut p = hover_on_runner();
        p.nn_platform.run_hz = 0;
        assert_eq!(
            check(NnPort::HoverThrust, &p, &RUNNER, 1000.0),
            Some(NnOff::NoSource)
        );
    }

    #[test]
    fn another_model_hash_is_named_in_the_verdict() {
        let mut p = hover_on_runner();
        p.nn.hover_hash = 0x12_3456;
        assert_eq!(
            check(NnPort::HoverThrust, &p, &RUNNER, 1000.0),
            Some(NnOff::Model {
                got: 0x6C_A29B,
                want: 0x12_3456
            })
        );
    }

    #[test]
    fn an_input_outside_the_vector_is_refused() {
        let mut p = hover_on_runner();
        p.nn_platform.run_in3 = 63;
        assert_eq!(
            check(NnPort::HoverThrust, &p, &RUNNER, 1000.0),
            Some(NnOff::Input { n: 3, index: 63 })
        );
    }

    #[test]
    fn a_companion_cannot_feed_the_rate_ports() {
        let mut p = Params::default();
        p.nn_platform.rate_ff_src = 1;
        p.nn_platform.rate_sp_src = 1;
        p.nn_platform.acc_src = 1;
        p.nn_platform.hover_src = 1;
        p.nn_platform.mon_src = 1;
        let c = |port| check(port, &p, &RUNNER, 1000.0);
        assert_eq!(c(NnPort::RateFeedforward), Some(NnOff::Latency));
        assert_eq!(c(NnPort::RateSetpointResidual), Some(NnOff::Latency));
        assert_eq!(c(NnPort::AccelerationResidual), None);
        assert_eq!(c(NnPort::HoverThrust), None);
        assert_eq!(c(NnPort::Monitor), None);
    }

    #[test]
    fn a_runner_slower_than_the_port_age_is_latency() {
        let mut p = Params::default();
        p.nn_platform.run_port = NnPort::RateFeedforward as i32;
        p.nn.rate_ff_hash = 0x6C_A29B;
        // 50 Hz at 1 kHz: a result every 20 steps, the port takes 2.
        assert_eq!(
            check(NnPort::RateFeedforward, &p, &RUNNER, 1000.0),
            Some(NnOff::Latency)
        );
        p.nn_platform.run_hz = 500;
        assert_eq!(check(NnPort::RateFeedforward, &p, &RUNNER, 1000.0), None);
    }

    #[test]
    fn a_runner_over_its_share_of_the_budget_is_refused() {
        let mut p = hover_on_runner();
        // 64 MACs x 1000 Hz = 64 MAC/ms; 10 % of 500 MAC/ms is 50.
        p.nn_platform.run_hz = 1000;
        p.nn_platform.duty_max = 10;
        assert_eq!(
            check(NnPort::HoverThrust, &p, &RUNNER, 1000.0),
            Some(NnOff::Budget)
        );
        p.nn_platform.duty_max = 13;
        assert_eq!(check(NnPort::HoverThrust, &p, &RUNNER, 1000.0), None);
        // An unknown budget is not checked.
        p.nn_platform.duty_max = 1;
        let unknown = NnPlatform {
            step_macs_per_ms: 0,
            ..RUNNER
        };
        assert_eq!(check(NnPort::HoverThrust, &p, &unknown, 1000.0), None);
    }

    #[test]
    fn every_verdict_fits_a_status_text() {
        let all = [
            NnOff::NoSource,
            NnOff::Latency,
            NnOff::Budget,
            NnOff::Model {
                got: 0xFF_FFFF,
                want: 0xFF_FFFF,
            },
            NnOff::Input { n: 5, index: 255 },
        ];
        for v in all {
            let mut s = Buf(0);
            let _ = core::fmt::Write::write_str(&mut s, "NN off: rate_ff ");
            v.write(&mut s).unwrap();
            assert!(s.0 <= 50, "{v:?}: {} bytes", s.0);
        }
    }

    struct Buf(usize);
    impl core::fmt::Write for Buf {
        fn write_str(&mut self, s: &str) -> core::fmt::Result {
            self.0 += s.len();
            Ok(())
        }
    }
}
