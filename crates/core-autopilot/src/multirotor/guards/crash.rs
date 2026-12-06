// SPDX-License-Identifier: BSD-3-Clause
//! The crash guards (DL355): the runaway take-off guard, always on, and
//! the guards on the ground of `CRASH_GND`. Plain state machines, one
//! sample per armed step; [`crate::Autopilot`] builds the sample after the
//! control step and acts on the verdict. Clean room: from the behaviour
//! specifications of Betaflight's runaway take-off prevention and landing
//! disarm and of PX4's preflight inaction disarm (no source of either).
//!
//! The runaway guard reads the rate loop's torque before allocation,
//! normalised as the mixer's demand (ADR-0030): 1 is the full demand about
//! that axis, as Betaflight's PID sum of 1000. So "60 % of full authority"
//! is a torque of 0.6 or more, "under 10 %" one under 0.1. The thrust is
//! the collective set point, `[0, 1]` of the motor command.

use core_types::{Duration, Event, Timestamp, Vec3};

/// Runaway: the torque at which an axis is near its limit, normalised.
pub(crate) const RUNAWAY_TORQUE: f32 = 0.6;
/// Runaway: the roll and pitch rate that shows the vehicle turns, rad/s
/// (15 deg/s). A bench without propellers stays under it.
pub(crate) const RUNAWAY_RATE_RP_RPS: f32 = 15.0 * DEG;
/// Runaway: the same for yaw, rad/s (50 deg/s).
pub(crate) const RUNAWAY_RATE_YAW_RPS: f32 = 50.0 * DEG;
/// Runaway: how long both must hold in a row.
pub(crate) const RUNAWAY_T: Duration = Duration::from_millis(75);
/// Steady flight: every axis' torque under this, normalised.
const STEADY_TORQUE: f32 = 0.1;
/// Steady flight: this thrust or more with a stick deflected...
const STEADY_THRUST: f32 = 0.2;
/// ...at least this much (the largest of roll, pitch and yaw, `[0, 1]`)...
const STEADY_STICK: f32 = 0.15;
/// ...or this thrust alone.
const STEADY_THRUST_ALONE: f32 = 0.4;
/// From this thrust on the steady time counts double.
const STEADY_FAST_THRUST: f32 = 0.75;
/// Accumulated steady time after which the runaway guard is off for the
/// rest of the arm, s.
pub(crate) const STEADY_S: f32 = 0.5;

/// `CRASH_AIR` 1 and 3: the cut-off acts from arming until this long
/// after the take-off (PX4: 3 s after its 1 s spool-up, from arming).
pub(crate) const LAUNCH_WINDOW: Duration = Duration::from_millis(4000);
/// `CRASH_GND` 1: the take-off must come within this of arming (PX4
/// `COM_DISARM_PRFLT`).
pub(crate) const NO_TAKEOFF_T: Duration = Duration::from_millis(10_000);

/// Impact: corner of the accelerometer low-pass the jerk is taken from,
/// Hz (Betaflight's accelerometer low-pass default).
const IMPACT_LPF_HZ: f32 = 25.0;
/// Impact: the jerk of the filtered specific force beyond which a landing
/// is an impact, g/s: Betaflight's "relatively safe" landing disarm
/// setting (100, times 10). Through the 25 Hz low-pass a sudden change of
/// `Δ` g shows as about `136 Δ` g/s at 1 kHz (`157 Δ` continuous), so
/// this is a sudden change of 6 to 7 g; a touchdown whose specific force
/// rises over 10 ms or more stays under it up to about 10 g. In SITL,
/// flight with the scenarios' strongest vibration (3 m/s² per unit motor
/// command) peaks at 132 g/s; the simulated floor stops the vehicle at
/// 15 g at every speed, so every SITL touchdown shows about 2100 g/s and is
/// an impact there (DL355).
pub(crate) const IMPACT_JERK_GPS: f32 = 1000.0;
/// Impact and upside down: the throttle stick at the bottom, `[0, 1]`.
const THROTTLE_LOW: f32 = 0.05;
/// Impact: the roll, pitch and yaw sticks within this of the centre.
const STICK_CENTRED: f32 = 0.05;
/// Upside down: a tilt beyond this, rad (90 degrees).
const UPSIDE_TILT_RAD: f32 = 90.0 * DEG;
/// Upside down: the rotation rate under this, rad/s (20 deg/s, PX4's
/// landed rotation limit).
const UPSIDE_RATE_RPS: f32 = 20.0 * DEG;
/// Upside down: the specific force within this share of 1 g (on the
/// ground, not falling).
const UPSIDE_G_SHARE: f32 = 0.2;
/// Upside down: how long it must hold.
pub(crate) const UPSIDE_T: Duration = Duration::from_millis(1000);

const DEG: f32 = core::f32::consts::PI / 180.0;
const G_MPS2: f32 = 9.806_65;

/// `CRASH_AIR`: when the tilt cut-off acts.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum CrashAir {
    /// 0: never.
    Off,
    /// 1: in the launch window, in the self-levelling modes.
    Launch,
    /// 2: the whole flight in the self-levelling modes.
    Flight,
    /// 3: as 2, and in Manual (rate) in the launch window.
    FlightAndManualLaunch,
}

impl CrashAir {
    /// The level of a parameter value; out of range is off.
    pub(crate) const fn from_code(c: i32) -> Self {
        match c {
            1 => Self::Launch,
            2 => Self::Flight,
            3 => Self::FlightAndManualLaunch,
            _ => Self::Off,
        }
    }
}

/// `CRASH_GND`: which guards act on the ground.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum CrashGnd {
    /// 0: none.
    Off,
    /// 1: the disarm without a take-off.
    NoTakeoff,
    /// 2: as 1, an impact latches landed, upside down disarms.
    Landing,
    /// 3: as 2, an impact disarms.
    LandingDisarm,
}

impl CrashGnd {
    /// The level of a parameter value; out of range is off.
    pub(crate) const fn from_code(c: i32) -> Self {
        match c {
            1 => Self::NoTakeoff,
            2 => Self::Landing,
            3 => Self::LandingDisarm,
            _ => Self::Off,
        }
    }

    /// Whether the impact and upside-down guards act.
    pub(crate) const fn watches_landing(self) -> bool {
        match self {
            Self::Off | Self::NoTakeoff => false,
            Self::Landing | Self::LandingDisarm => true,
        }
    }
}

/// Where the arm is, as the guards see it.
#[derive(Clone, Copy, PartialEq, Debug)]
enum Phase {
    /// Not armed.
    Disarmed,
    /// Armed, not yet off the ground.
    OnGround { armed_at: Timestamp },
    /// Left the ground once in this arm.
    Flown { took_off_at: Timestamp },
}

/// The runaway take-off guard.
#[derive(Clone, Copy, PartialEq, Debug)]
enum Runaway {
    /// No axis is near its limit and turning.
    Watching { steady_s: f32 },
    /// `axis` has been near its limit and turning since `since`.
    Tripping {
        since: Timestamp,
        axis: u8,
        steady_s: f32,
    },
    /// Steady flight was seen: off until the next arm.
    Deactivated,
}

/// The upside-down guard.
#[derive(Clone, Copy, PartialEq, Debug)]
enum UpsideDown {
    /// Not lying upside down.
    Upright,
    /// Lying upside down since `since`.
    Inverted { since: Timestamp },
}

/// The RC sticks, as the guards read them.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Sticks {
    /// Roll, pitch and yaw, `[-1, 1]`.
    pub(crate) roll: f32,
    /// See `roll`.
    pub(crate) pitch: f32,
    /// See `roll`.
    pub(crate) yaw: f32,
    /// Throttle, `[0, 1]`.
    pub(crate) throttle: f32,
}

impl Sticks {
    /// The largest roll, pitch or yaw deflection, `[0, 1]`.
    fn deflection(&self) -> f32 {
        self.roll.abs().max(self.pitch.abs()).max(self.yaw.abs())
    }

    /// Throttle at the bottom and the other sticks centred.
    fn at_rest(&self) -> bool {
        self.throttle <= THROTTLE_LOW && self.deflection() <= STICK_CENTRED
    }
}

/// One armed step, as the guards read it.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Sample {
    pub(crate) t: Timestamp,
    /// The step's period, s.
    pub(crate) dt_s: f32,
    /// The core believes it is on the ground.
    pub(crate) landed: bool,
    /// The rate loop's torque before allocation, normalised.
    pub(crate) torque: Vec3,
    /// The collective set point, `[0, 1]`.
    pub(crate) thrust: f32,
    /// Body rates, rad/s.
    pub(crate) gyro_rps: Vec3,
    /// The last accelerometer reading (specific force, body), m/s².
    pub(crate) accel_mps2: Vec3,
    /// Tilt from the vertical, rad (NaN: no attitude).
    pub(crate) tilt_rad: f32,
    /// Fresh RC sticks, if any.
    pub(crate) sticks: Option<Sticks>,
}

/// What the autopilot must do.
#[derive(Clone, Copy, PartialEq, Debug)]
pub(crate) enum Verdict {
    /// Nothing.
    Continue,
    /// Report the event and latch landed (clearing the rate integrator).
    LatchLanded(Event),
    /// Report the event and disarm.
    Disarm(Event),
}

/// The crash guards' state for one arm.
#[derive(Clone, Copy, PartialEq, Debug)]
pub(crate) struct CrashGuards {
    phase: Phase,
    runaway: Runaway,
    upside: UpsideDown,
    /// The low-passed specific force the jerk is taken from (`None` until
    /// the first finite reading of the arm).
    accel_f: Option<Vec3>,
}

impl CrashGuards {
    pub(crate) const fn new() -> Self {
        Self {
            phase: Phase::Disarmed,
            runaway: Runaway::Watching { steady_s: 0.0 },
            upside: UpsideDown::Upright,
            accel_f: None,
        }
    }

    /// The step's clock was re-anchored to `t` (`clock.rs`): the times
    /// after it are pulled back to it, so a guard's time runs from there
    /// rather than waiting for the clock to catch up.
    pub(crate) fn reanchor(&mut self, t: Timestamp) {
        match &mut self.phase {
            Phase::OnGround { armed_at: s } | Phase::Flown { took_off_at: s } => *s = (*s).min(t),
            Phase::Disarmed => {}
        }
        if let Runaway::Tripping { since, .. } = &mut self.runaway {
            *since = (*since).min(t);
        }
        if let UpsideDown::Inverted { since } = &mut self.upside {
            *since = (*since).min(t);
        }
    }

    /// Armed at `t`: every guard starts again.
    pub(crate) const fn arm(&mut self, t: Timestamp) {
        *self = Self::new();
        self.phase = Phase::OnGround { armed_at: t };
    }

    /// Not armed.
    pub(crate) const fn disarm(&mut self) {
        *self = Self::new();
    }

    /// The launch window of `CRASH_AIR` 1 and 3: from arming until
    /// [`LAUNCH_WINDOW`] after the take-off. Disarmed is in it (the step
    /// that arms runs the cut-off before these guards see the arm).
    pub(crate) fn in_launch_window(&self, t: Timestamp) -> bool {
        match self.phase {
            Phase::Disarmed | Phase::OnGround { .. } => true,
            Phase::Flown { took_off_at } => t.duration_since(took_off_at) < LAUNCH_WINDOW,
        }
    }

    /// Whether the runaway guard is still watching (tests, telemetry).
    #[cfg(test)]
    pub(crate) const fn runaway_active(&self) -> bool {
        !matches!(self.runaway, Runaway::Deactivated)
    }

    /// As after steady flight: the runaway guard is off until the next
    /// arm (tests of the other guards that force a fast turn).
    #[cfg(test)]
    pub(crate) const fn deactivate_runaway(&mut self) {
        self.runaway = Runaway::Deactivated;
    }

    /// One armed step.
    pub(crate) fn step(&mut self, s: &Sample, gnd: CrashGnd) -> Verdict {
        self.phase = match self.phase {
            Phase::Disarmed => Phase::OnGround { armed_at: s.t },
            Phase::OnGround { .. } if !s.landed => Phase::Flown { took_off_at: s.t },
            p @ (Phase::OnGround { .. } | Phase::Flown { .. }) => p,
        };
        if let Some(axis) = self.runaway_step(s) {
            return Verdict::Disarm(Event::RunawayTakeoff { axis });
        }
        if gnd == CrashGnd::Off {
            return Verdict::Continue;
        }
        if let Phase::OnGround { armed_at } = self.phase
            && s.t.duration_since(armed_at) >= NO_TAKEOFF_T
        {
            return Verdict::Disarm(Event::NoTakeoff);
        }
        if !gnd.watches_landing() {
            return Verdict::Continue;
        }
        if self.upside_step(s) {
            return Verdict::Disarm(Event::UpsideDown);
        }
        let jerk = self.jerk_gps(s);
        let flown = matches!(self.phase, Phase::Flown { .. });
        if flown && !s.landed && s.sticks.is_some_and(|k| k.at_rest()) && jerk > IMPACT_JERK_GPS {
            #[allow(
                clippy::cast_possible_truncation,
                clippy::cast_sign_loss,
                reason = "clamped to the u16 range"
            )]
            let jerk_gps = jerk.clamp(0.0, f32::from(u16::MAX)) as u16;
            let disarmed = gnd == CrashGnd::LandingDisarm;
            let e = Event::Impact { jerk_gps, disarmed };
            return if disarmed {
                Verdict::Disarm(e)
            } else {
                Verdict::LatchLanded(e)
            };
        }
        Verdict::Continue
    }

    /// The runaway take-off guard; `Some(axis)` when it trips.
    fn runaway_step(&mut self, s: &Sample) -> Option<u8> {
        let steady_s = match self.runaway {
            Runaway::Deactivated => return None,
            Runaway::Watching { steady_s } | Runaway::Tripping { steady_s, .. } => steady_s,
        };
        let tq = s.torque.to_array();
        let w = s.gyro_rps.to_array();
        let limit = [
            RUNAWAY_RATE_RP_RPS,
            RUNAWAY_RATE_RP_RPS,
            RUNAWAY_RATE_YAW_RPS,
        ];
        // A NaN torque or rate is neither near the limit nor steady.
        let mut over = None;
        let mut steady_axes = true;
        for i in 0..3 {
            if tq[i].abs() >= RUNAWAY_TORQUE && w[i].abs() > limit[i] && over.is_none() {
                #[allow(clippy::cast_possible_truncation, reason = "0..3")]
                {
                    over = Some(i as u8);
                }
            }
            steady_axes &= tq[i].abs() < STEADY_TORQUE;
        }
        let stick = s.sticks.map_or(0.0, |k| k.deflection());
        let steady = steady_axes
            && ((s.thrust >= STEADY_THRUST && stick >= STEADY_STICK)
                || s.thrust >= STEADY_THRUST_ALONE);
        let steady_s = if steady {
            let k = if s.thrust >= STEADY_FAST_THRUST {
                2.0
            } else {
                1.0
            };
            steady_s + k * s.dt_s
        } else {
            steady_s
        };
        if steady_s >= STEADY_S {
            self.runaway = Runaway::Deactivated;
            return None;
        }
        self.runaway = match (self.runaway, over) {
            (_, None) => Runaway::Watching { steady_s },
            (Runaway::Tripping { since, axis, .. }, Some(_)) => {
                if s.t.duration_since(since) >= RUNAWAY_T {
                    self.runaway = Runaway::Watching { steady_s };
                    return Some(axis);
                }
                Runaway::Tripping {
                    since,
                    axis,
                    steady_s,
                }
            }
            (Runaway::Watching { .. } | Runaway::Deactivated, Some(axis)) => Runaway::Tripping {
                since: s.t,
                axis,
                steady_s,
            },
        };
        None
    }

    /// The upside-down guard; `true` when it trips.
    fn upside_step(&mut self, s: &Sample) -> bool {
        let g = norm(s.accel_mps2) / G_MPS2;
        let inverted = s.tilt_rad > UPSIDE_TILT_RAD
            && norm(s.gyro_rps) < UPSIDE_RATE_RPS
            && (g - 1.0).abs() < UPSIDE_G_SHARE
            && s.sticks.is_some_and(|k| k.throttle <= THROTTLE_LOW);
        self.upside = match (self.upside, inverted) {
            (_, false) => UpsideDown::Upright,
            (UpsideDown::Upright, true) => UpsideDown::Inverted { since: s.t },
            (UpsideDown::Inverted { since }, true) => {
                if s.t.duration_since(since) >= UPSIDE_T {
                    self.upside = UpsideDown::Upright;
                    return true;
                }
                UpsideDown::Inverted { since }
            }
        };
        false
    }

    /// The jerk of the low-passed specific force, g/s (0 without a
    /// previous finite reading).
    fn jerk_gps(&mut self, s: &Sample) -> f32 {
        if !s.accel_mps2.is_finite() || s.dt_s <= 0.0 {
            return 0.0;
        }
        let rc = 1.0 / (2.0 * core::f32::consts::PI * IMPACT_LPF_HZ);
        let alpha = s.dt_s / (s.dt_s + rc);
        let Some(prev) = self.accel_f else {
            self.accel_f = Some(s.accel_mps2);
            return 0.0;
        };
        let next = prev + (s.accel_mps2 - prev) * alpha;
        self.accel_f = Some(next);
        norm(next - prev) / s.dt_s / G_MPS2
    }
}

/// Euclidean length.
fn norm(v: Vec3) -> f32 {
    libm::sqrtf(v.norm_squared())
}
