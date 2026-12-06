// SPDX-License-Identifier: BSD-3-Clause
//! A port's envelope and its state machine (ADR-0054 sections 5.2 and
//! 5.3), the same for every port: the result is checked, then the term is
//! clamped to the bound, slew-limited and blended; it ramps in over
//! `NN_RAMP_S`, decays to zero over [`DECAY_S`] when the result goes, and
//! latches off until disarm on a plausibility fault.
//!
//! A port is one [`PortSpec`] constant in its own file; everything about a
//! model (its hash, and in a later stage its source instance) comes from
//! runtime data ([`PortConfig`], from the parameters), never from code.

use core_types::nn::{NN_TERM_MAX, NnPortState, NnPortStatus, NnResult, port_events};

/// The term decays from its last value to zero over this time when the
/// result goes (stale, refused, landed): a constant, not a parameter.
pub const DECAY_S: f32 = 0.1;
/// At the bound or slew-limited for longer than this latches the port.
pub const SATURATED_LATCH_S: f32 = 0.5;
/// The window over which refused or stale steps are counted.
pub const WINDOW_S: f32 = 1.0;
/// More than this share of refused or stale steps in a window latches it.
pub const BAD_SHARE_MAX: f32 = 0.1;
/// The bits of a model hash a port compares: the low 24. A port's
/// expected hash is a parameter, and a MAVLink parameter travels as a
/// `float`, which carries an integer exactly only up to 2^24; with the
/// full 32 bits a hash set from a ground station would never match.
pub const HASH_MASK: u32 = 0x00FF_FFFF;

/// How the bound applies to the term's components.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Bound {
    /// The port does not actuate (the monitor): the term is the raw value.
    None,
    /// Each component within `±bound[i]`.
    PerAxis([f32; NN_TERM_MAX]),
    /// Components 0 and 1 by the length of their vector (`horizontal`),
    /// component 2 within `±vertical` (the acceleration residual).
    Horizontal {
        /// Length bound of components 0 and 1.
        horizontal: f32,
        /// Bound of component 2.
        vertical: f32,
    },
}

/// A port's envelope: constants of the core, which a parameter may lower
/// (the gain) and never raise. Reviewing a new port is reviewing these.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct PortSpec {
    /// The port's number in the result contract.
    pub port: u8,
    /// The outputs a result for it carries.
    pub len: u8,
    /// The hard bound.
    pub bound: Bound,
    /// The slew limit per component, units per second (infinite: none).
    pub slew_per_s: f32,
    /// The maximum age of a result in steps at 1 kHz (scaled to the loop
    /// rate, at least one step).
    pub max_age_1khz: u32,
    /// Whether an out-of-distribution result is refused (every in-loop
    /// port; the monitor takes it).
    pub refuse_ood: bool,
}

impl PortSpec {
    /// Whether the port adds a term in the loop.
    #[must_use]
    pub const fn actuates(&self) -> bool {
        !matches!(self.bound, Bound::None)
    }

    /// The maximum age at `loop_hz`, steps.
    #[must_use]
    pub fn max_age(&self, loop_hz: f32) -> u32 {
        #[allow(clippy::cast_precision_loss, reason = "ages are small")]
        let a = self.max_age_1khz as f32 * loop_hz / 1000.0;
        if a.is_finite() && a >= 1.0 {
            #[allow(
                clippy::cast_possible_truncation,
                clippy::cast_sign_loss,
                reason = "finite, at least 1"
            )]
            let n = libm::roundf(a).min(1.0e6) as u32;
            n
        } else {
            1
        }
    }
}

/// A port's runtime settings, from the parameters.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct PortConfig {
    /// 0 off, 1 shadow, 2 active (anything else: off).
    pub mode: i32,
    /// Lowers the bound: 0..1 (outside, or not a number: 0).
    pub gain: f32,
    /// The model the port accepts results from.
    pub hash: u32,
    /// The blend's ramp from 0 to 1, s (not positive: at once).
    pub ramp_s: f32,
}

/// What a port gets each step.
#[derive(Clone, Copy, Debug)]
pub struct Tick<'a> {
    /// This step's counter (wrapping).
    pub seq: u32,
    /// The step's period, s.
    pub dt_s: f32,
    /// The loop rate, Hz.
    pub loop_hz: f32,
    /// The vehicle is armed.
    pub armed: bool,
    /// The vehicle is in the air (armed and not landed): only then does
    /// an in-loop port act.
    pub flying: bool,
    /// This step's result, if it is for this port.
    pub result: Option<&'a NnResult>,
}

/// A port's state.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Port {
    spec: PortSpec,
    /// The newest accepted result: its `seq` and values.
    last: Option<(u32, [f32; NN_TERM_MAX])>,
    /// The clamped, slew-limited term, before the blend.
    term: [f32; NN_TERM_MAX],
    /// The blend, 0..1.
    blend: f32,
    /// The blend's fall per second while decaying (0: not decaying).
    decay_per_s: f32,
    /// A valid result acted since the arm or since the term last reached
    /// zero (the next valid one raises `ENGAGED`).
    engaged: bool,
    latched: bool,
    saturated_s: f32,
    /// The clamped target of the previous step (the network's own rate).
    prev_target: Option<[f32; NN_TERM_MAX]>,
    window_steps: u32,
    window_bad: u32,
    mismatch_said: bool,
    /// What the port adds this step (`None`: nothing at all).
    applied: Option<[f32; NN_TERM_MAX]>,
}

/// Why a result is not taken.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Refused {
    /// Another model's hash.
    Model,
    /// Not the port's length.
    Shape,
    /// Older than the port's maximum age, or a `seq` in the future.
    Stale,
    /// A non-finite output.
    NonFinite,
    /// Out of distribution, at a port that refuses it.
    Ood,
}

/// What a port did with the results it was given, counted since `NN_ENABLE`
/// went to 1 (wrapping): for the platform's status line, not logged (the
/// log has each result and each port's state).
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Tally {
    /// Taken.
    pub ok: u32,
    /// Refused: another model's hash.
    pub foreign: u32,
    /// Refused: not the port's length.
    pub shape: u32,
    /// Refused: too old, or from the future.
    pub stale: u32,
    /// Refused: a non-finite output.
    pub nonfinite: u32,
    /// Refused: out of distribution (in-loop ports).
    pub ood: u32,
}

impl Tally {
    /// The sum of two tallies (every port's, for one line).
    #[must_use]
    pub const fn plus(self, o: Self) -> Self {
        Self {
            ok: self.ok.wrapping_add(o.ok),
            foreign: self.foreign.wrapping_add(o.foreign),
            shape: self.shape.wrapping_add(o.shape),
            stale: self.stale.wrapping_add(o.stale),
            nonfinite: self.nonfinite.wrapping_add(o.nonfinite),
            ood: self.ood.wrapping_add(o.ood),
        }
    }

    fn count(&mut self, r: Result<(), Refused>) {
        let n = match r {
            Ok(()) => &mut self.ok,
            Err(Refused::Model) => &mut self.foreign,
            Err(Refused::Shape) => &mut self.shape,
            Err(Refused::Stale) => &mut self.stale,
            Err(Refused::NonFinite) => &mut self.nonfinite,
            Err(Refused::Ood) => &mut self.ood,
        };
        *n = n.wrapping_add(1);
    }
}

impl Port {
    /// A port of `spec`, off.
    #[must_use]
    pub const fn new(spec: PortSpec) -> Self {
        Self {
            spec,
            last: None,
            term: [0.0; NN_TERM_MAX],
            blend: 0.0,
            decay_per_s: 0.0,
            engaged: false,
            latched: false,
            saturated_s: 0.0,
            prev_target: None,
            window_steps: 0,
            window_bad: 0,
            mismatch_said: false,
            applied: None,
        }
    }

    /// The term to add this step; `None` adds nothing (so the loop's
    /// numbers are those of a build without the port).
    #[must_use]
    pub const fn applied(&self) -> Option<[f32; NN_TERM_MAX]> {
        self.applied
    }

    /// Whether the newest result it took is still within its maximum age
    /// at step `seq` (its source is feeding it).
    #[must_use]
    pub fn fresh(&self, seq: u32, loop_hz: f32) -> bool {
        self.last
            .and_then(|(s, _)| Self::age(seq, s))
            .is_some_and(|a| a <= self.spec.max_age(loop_hz))
    }

    /// Whether the last result it refused was another model's, with no
    /// valid one since.
    #[must_use]
    pub const fn mismatched(&self) -> bool {
        self.mismatch_said
    }

    /// Back to off (mode 0, or `NN_ENABLE` 0).
    pub fn reset(&mut self) {
        *self = Self::new(self.spec);
    }

    fn age(seq_now: u32, seq: u32) -> Option<u32> {
        let a = seq_now.wrapping_sub(seq);
        // A seq in the future wraps to a huge age.
        (a <= u32::MAX / 2).then_some(a)
    }

    fn check(
        &self,
        r: &NnResult,
        cfg: &PortConfig,
        tick: &Tick<'_>,
    ) -> Result<[f32; NN_TERM_MAX], Refused> {
        if (r.model_hash ^ cfg.hash) & HASH_MASK != 0 {
            return Err(Refused::Model);
        }
        let n = usize::from(self.spec.len);
        if r.len != self.spec.len || n > NN_TERM_MAX || n == 0 {
            return Err(Refused::Shape);
        }
        let fresh =
            Self::age(tick.seq, r.seq).is_some_and(|a| a <= self.spec.max_age(tick.loop_hz));
        if !fresh {
            return Err(Refused::Stale);
        }
        if !r.y[..n].iter().all(|v| v.is_finite()) {
            return Err(Refused::NonFinite);
        }
        if self.spec.refuse_ood && r.ood > 0 {
            return Err(Refused::Ood);
        }
        let mut y = [0.0; NN_TERM_MAX];
        y[..n].copy_from_slice(&r.y[..n]);
        Ok(y)
    }

    /// The bound scaled by the gain, applied to `y`; whether it cut.
    fn clamp(&self, y: [f32; NN_TERM_MAX], gain: f32) -> ([f32; NN_TERM_MAX], bool) {
        match self.spec.bound {
            Bound::None => (y, false),
            Bound::PerAxis(b) => {
                let mut out = y;
                let mut cut = false;
                for i in 0..NN_TERM_MAX {
                    let lim = b[i] * gain;
                    out[i] = y[i].clamp(-lim, lim);
                    cut |= out[i] != y[i];
                }
                (out, cut)
            }
            Bound::Horizontal {
                horizontal,
                vertical,
            } => {
                let (h, v) = (horizontal * gain, vertical * gain);
                let n = libm::sqrtf(y[0] * y[0] + y[1] * y[1]);
                let k = if n > h && n > 0.0 { h / n } else { 1.0 };
                let z = y[2].clamp(-v, v);
                ([y[0] * k, y[1] * k, z], k < 1.0 || z != y[2])
            }
        }
    }

    /// One step; the port's status for `Outputs::nn`. What it did with
    /// this step's result is counted in `tally`.
    pub fn step(&mut self, cfg: &PortConfig, tick: &Tick<'_>, tally: &mut Tally) -> NnPortStatus {
        let mode = if (0..=2).contains(&cfg.mode) {
            cfg.mode
        } else {
            0
        };
        if mode == 0 {
            self.reset();
            return NnPortStatus::OFF;
        }
        let gain = if cfg.gain.is_finite() {
            cfg.gain.clamp(0.0, 1.0)
        } else {
            0.0
        };
        let mut events = 0;
        // 1. The incoming result.
        let mut refused = false;
        if let Some(r) = tick.result {
            let verdict = self.check(r, cfg, tick);
            tally.count(verdict.map(|_| ()));
            match verdict {
                Ok(y) => {
                    // Not over a newer one (results out of order).
                    let newer = self.last.is_none_or(|(seq, _)| {
                        Self::age(tick.seq, r.seq) <= Self::age(tick.seq, seq)
                    });
                    if newer {
                        self.last = Some((r.seq, y));
                    }
                    self.mismatch_said = false;
                }
                Err(why) => {
                    refused = true;
                    if why == Refused::Model && !self.mismatch_said {
                        self.mismatch_said = true;
                        events |= port_events::MODEL_MISMATCH;
                    }
                }
            }
        }
        // 2. The newest valid result, if it is still young enough.
        let max_age = self.spec.max_age(tick.loop_hz);
        let age = self.last.and_then(|(seq, _)| Self::age(tick.seq, seq));
        let current = match (self.last, age) {
            (Some((_, y)), Some(a)) if a <= max_age => Some(y),
            _ => None,
        };
        let age_u16 = match (current, age) {
            (Some(_), Some(a)) => u16::try_from(a).unwrap_or(u16::MAX),
            _ => u16::MAX,
        };
        // 3. Disarmed: nothing acts and the latch clears.
        if !tick.armed {
            let last = self.last;
            let said = self.mismatch_said;
            self.reset();
            self.last = last;
            self.mismatch_said = said;
            let term = if self.spec.actuates() {
                [0.0; NN_TERM_MAX]
            } else {
                current.unwrap_or([0.0; NN_TERM_MAX])
            };
            return NnPortStatus {
                state: if mode == 1 {
                    NnPortState::Shadow
                } else {
                    NnPortState::Standby
                },
                events,
                blend: 0.0,
                term,
                age: age_u16,
            };
        }
        if self.latched {
            self.applied = None;
            return NnPortStatus {
                state: NnPortState::Latched,
                events,
                blend: 0.0,
                term: [0.0; NN_TERM_MAX],
                age: age_u16,
            };
        }
        // 4. The term.
        let valid = current.is_some() && (tick.flying || !self.spec.actuates());
        let mut fault = false;
        if !self.spec.actuates() {
            // The monitor: the score as it is, no blend.
            self.term = current.unwrap_or([0.0; NN_TERM_MAX]);
            self.blend = if valid { 1.0 } else { 0.0 };
            if valid && !self.engaged {
                events |= port_events::ENGAGED;
            }
            self.engaged |= valid;
        } else if let Some(y) = current.filter(|_| valid) {
            let (target, cut) = self.clamp(y, gain);
            let step = self.spec.slew_per_s * tick.dt_s;
            for (v, goal) in self.term.iter_mut().zip(target) {
                let d = goal - *v;
                *v += if step.is_finite() {
                    d.clamp(-step, step)
                } else {
                    d
                };
            }
            // Slew-limited as a fault: the network's own output moves
            // faster than the slew limit (an approach to a steady target
            // is limited by design and is not one).
            let slewed = self.prev_target.is_some_and(|p| {
                (0..NN_TERM_MAX).any(|i| (target[i] - p[i]).abs() > step * 1.000_1)
            });
            self.prev_target = Some(target);
            let ramp = if cfg.ramp_s.is_finite() && cfg.ramp_s > 0.0 {
                tick.dt_s / cfg.ramp_s
            } else {
                1.0
            };
            if !self.engaged {
                events |= port_events::ENGAGED;
                self.engaged = true;
            }
            self.blend = (self.blend + ramp).min(1.0);
            self.decay_per_s = 0.0;
            self.saturated_s = if cut || slewed {
                self.saturated_s + tick.dt_s
            } else {
                0.0
            };
            fault |= self.saturated_s > SATURATED_LATCH_S;
        } else {
            // No valid result (or on the ground): the last term decays
            // linearly to zero over DECAY_S, the blend carrying the fall.
            if self.decay_per_s <= 0.0 {
                self.decay_per_s = self.blend / DECAY_S;
            }
            self.blend = (self.blend - self.decay_per_s * tick.dt_s).max(0.0);
            self.saturated_s = 0.0;
            self.prev_target = None;
            if self.blend <= 0.0 {
                self.blend = 0.0;
                self.term = [0.0; NN_TERM_MAX];
                self.decay_per_s = 0.0;
                self.engaged = false;
            }
        }
        // 5. Plausibility: refused or stale steps over a window, counted
        //    once the port has acted in this flight.
        if self.engaged || self.window_steps > 0 {
            self.window_steps += 1;
            if refused || (current.is_none() && (tick.flying || !self.spec.actuates())) {
                self.window_bad += 1;
            }
            #[allow(clippy::cast_precision_loss, reason = "counts of steps")]
            let full = self.window_steps as f32 * tick.dt_s >= WINDOW_S;
            if full {
                #[allow(clippy::cast_precision_loss, reason = "counts of steps")]
                let share = self.window_bad as f32 / self.window_steps as f32;
                fault |= share > BAD_SHARE_MAX;
                self.window_steps = 0;
                self.window_bad = 0;
            }
        }
        if fault {
            self.latched = true;
            self.term = [0.0; NN_TERM_MAX];
            self.blend = 0.0;
            self.applied = None;
            return NnPortStatus {
                state: NnPortState::Latched,
                events: events | port_events::LATCHED,
                blend: 0.0,
                term: [0.0; NN_TERM_MAX],
                age: age_u16,
            };
        }
        let out = if self.spec.actuates() {
            self.term.map(|v| v * self.blend)
        } else {
            self.term
        };
        let acting = self.spec.actuates() && self.blend > 0.0;
        self.applied = (mode == 2 && acting).then_some(out);
        let state = match (mode, acting || (!self.spec.actuates() && valid)) {
            (1, _) => NnPortState::Shadow,
            (_, true) => NnPortState::Engaged,
            (_, false) => NnPortState::Standby,
        };
        NnPortStatus {
            state,
            events,
            blend: self.blend,
            term: out,
            age: age_u16,
        }
    }
}
