// SPDX-License-Identifier: BSD-3-Clause
//! The neural-network door's messages (ADR-0054 sections 4 and 5): the
//! observation vector the step publishes, the result a network sends
//! back, and each port's status in `Outputs`. Only in a build with the
//! `nn` feature; without it nothing here exists and the step's code is
//! the same as before the door (ADR-0054 section 6).
//!
//! The signals of the vector (their order, units and validity groups) are
//! declared in `core-autopilot` (`nn::signals`), where the step's state is;
//! this module holds only the shapes that cross a core or a link.

/// Slots of the observation vector. A fixed 64 for now: its build-time
/// setting from the board's `[nn]` table is stage NNb (ADR-0054 section
/// 11, "Sizes").
pub const NN_OBS_MAX: usize = 64;

/// Outputs a result can carry. A fixed 8 for now (stage NNb: `[nn]`).
pub const NN_OUT_MAX: usize = 8;

/// The ports of the multirotor (ADR-0054 section 5.2), in the order of
/// [`NnPort`] and of `Outputs::nn`.
pub const NN_PORTS: usize = 5;

/// Components of a port's term kept in its status (the widest port, the
/// acceleration and rate ports, has three).
pub const NN_TERM_MAX: usize = 3;

/// The observation vector, published after every step
/// (`Autopilot::nn_snapshot`). Raw SI values in the order of the schema's
/// signal table; an unknown value is `NaN` with its group's bit in
/// `flags` clear.
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "plain", derive(oxi_plain::Plain))]
pub struct NnSnapshot {
    /// Version of the signal table (the newest schema of its lines).
    pub schema: u16,
    /// Signals used in `x`; the rest is `NaN`.
    pub len: u8,
    /// The step counter of the step that filled it (wrapping).
    pub seq: u32,
    /// That step's time, µs.
    pub t_us: u64,
    /// State bits and one validity bit per signal group ([`snapshot_flags`]).
    pub flags: u32,
    /// The signals, raw SI units.
    pub x: [f32; NN_OBS_MAX],
}

/// The bits of [`NnSnapshot::flags`].
pub mod snapshot_flags {
    /// The vehicle is armed.
    pub const ARMED: u32 = 1 << 0;
    /// The vehicle counts as landed.
    pub const LANDED: u32 = 1 << 1;
    /// A failsafe is in force (its hold phase or its action).
    pub const FAILSAFE: u32 = 1 << 2;
    /// The platform's control loop is overloaded (`Inputs::system_overloaded`).
    pub const OVERLOADED: u32 = 1 << 3;
    /// The first validity bit: signal group `g` is valid when bit
    /// `GROUP_VALID_SHIFT + g` is set (groups are numbered in the signal
    /// table, at most 16).
    pub const GROUP_VALID_SHIFT: u32 = 8;
    /// The flight mode's code (`FlightMode::code`) sits in bits 24..31.
    pub const MODE_SHIFT: u32 = 24;
}

/// A network's result for one port. `None` in `Inputs::nn_result` is
/// "nothing new this step", never a fault.
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "plain", derive(oxi_plain::Plain))]
pub struct NnResult {
    /// The port this result is for ([`NnPort`] as a number).
    pub port: u8,
    /// Outputs used in `y`; must be the port's own length.
    pub len: u8,
    /// The `seq` of the snapshot it was computed from.
    pub seq: u32,
    /// The model that computed it; must be the port's expected hash.
    pub model_hash: u32,
    /// Inputs outside the model's training range (0: none).
    pub ood: u8,
    /// The outputs, SI units, in the port's order.
    pub y: [f32; NN_OUT_MAX],
}

/// The ports of the multirotor (ADR-0054 section 5.2). The numbers are
/// part of the result contract and of the log; a new port is appended.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u8)]
pub enum NnPort {
    /// A score: no actuation.
    Monitor = 0,
    /// Added to the normalised torque per axis after the rate PID.
    RateFeedforward = 1,
    /// Added to the body-rate set point.
    RateSetpointResidual = 2,
    /// Added to the acceleration set point (north, east, up).
    AccelerationResidual = 3,
    /// Added to the hover-thrust estimate.
    HoverThrust = 4,
}

impl NnPort {
    /// Every port, in the order of `Outputs::nn`.
    pub const ALL: [Self; NN_PORTS] = [
        Self::Monitor,
        Self::RateFeedforward,
        Self::RateSetpointResidual,
        Self::AccelerationResidual,
        Self::HoverThrust,
    ];

    /// The port of a result's `port` byte; `None` for no port.
    #[must_use]
    pub const fn from_u8(v: u8) -> Option<Self> {
        if (v as usize) < NN_PORTS {
            Some(Self::ALL[v as usize])
        } else {
            None
        }
    }
}

/// What a port is doing this step.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
#[cfg_attr(feature = "plain", derive(oxi_plain::Plain))]
pub enum NnPortState {
    /// Its mode parameter is 0: nothing is read.
    #[default]
    Off,
    /// Mode 1: results are checked and the term computed and logged, never
    /// applied.
    Shadow,
    /// Mode 2, nothing applied yet: disarmed, landed, or no valid result.
    Standby,
    /// Mode 2 and the term is applied (blend above zero, or decaying).
    Engaged,
    /// A plausibility fault: the term is zero until disarm.
    Latched,
}

/// The bits of [`NnPortStatus::events`]: what happened to the port in this
/// step (each is raised once per occurrence, not every step).
pub mod port_events {
    /// The port engaged: its first valid result in flight, after an arm
    /// or after the term had decayed to zero.
    pub const ENGAGED: u8 = 1 << 0;
    /// A plausibility fault latched the port off until disarm.
    pub const LATCHED: u8 = 1 << 1;
    /// A result carried another model hash than the port expects (raised
    /// once until a matching result arrives).
    pub const MODEL_MISMATCH: u8 = 1 << 2;
}

/// A port's status in `Outputs::nn`, so the log shows what the network
/// did every step (ADR-0054 section 5.3).
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "plain", derive(oxi_plain::Plain))]
pub struct NnPortStatus {
    /// What the port is doing.
    pub state: NnPortState,
    /// [`port_events`] raised in this step.
    pub events: u8,
    /// The blend factor `b`, 0..1.
    pub blend: f32,
    /// The term after clamp, slew and blend: what is added (in shadow:
    /// what would be added). The monitor's score for the monitor. Unused
    /// components are 0.
    pub term: [f32; NN_TERM_MAX],
    /// Age of the port's newest valid result, steps; `u16::MAX` for none
    /// or older.
    pub age: u16,
}

impl NnPortStatus {
    /// A port that is off.
    pub const OFF: Self = Self {
        state: NnPortState::Off,
        events: 0,
        blend: 0.0,
        term: [0.0; NN_TERM_MAX],
        age: u16::MAX,
    };
}

impl Default for NnPortStatus {
    fn default() -> Self {
        Self::OFF
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_port_byte_outside_the_table_is_no_port() {
        for p in NnPort::ALL {
            assert_eq!(NnPort::from_u8(p as u8), Some(p));
        }
        assert_eq!(NnPort::from_u8(5), None);
        assert_eq!(NN_PORTS, 5);
        assert_eq!(NnPort::from_u8(u8::MAX), None);
    }

    #[test]
    fn a_status_starts_off_with_no_result() {
        let s = NnPortStatus::default();
        assert_eq!(s.state, NnPortState::Off);
        assert_eq!(s.age, u16::MAX);
        assert_eq!(s.blend, 0.0);
    }
}
