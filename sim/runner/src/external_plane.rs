// SPDX-License-Identifier: BSD-3-Clause
//! The plane's external profile (ADR-0052 FW7, FW8): a flying wing in an
//! external simulator (JSBSim's `oxiwing`), flown in Stabilize and AltHold
//! by a scripted pilot and checked on the simulator's true state.
//!
//! The adapter holds the wing in the hand 1.8 m up and throws it level at
//! 11 m/s at [`LAUNCH_S`] (it knows the time, the core does not). The core
//! boots with launch detection on (`FW_LAUN_DETCN_ON` 1, FW8): the motor
//! waits for the throw. The profile, as the FW5 and FW8 scenarios on the
//! FW4 plant:
//!
//! | time, s | sticks | checked |
//! |---|---|---|
//! | 5.0 / 5.3 | arm, Stabilize | armed, Stabilize entered |
//! | 5.5 - 14 | centred, throttle 60 % | 5.5 - 6: motor stopped; by 6.15 started; 8 - 14: wings level |
//! | 14 - 20 | full right roll | 16 - 20: bank near `FW_R_LIM` |
//! | 20 - 24 | centred | 22 - 24: wings level again |
//! | 24 - 28 | pitch back 30 % | 25.5 - 28: nose up near the stick's angle |
//! | 28 - 30 | centred | - |
//! | 30 | AltHold | AltHold entered |
//! | 30 - 40 | centred | 34 - 40: height within 1.5 m of the height at 30 s |
//! | 40 - 43 | full back pitch | - |
//! | 43 - 52 | centred | 48 - 52: 4 .. 8 m above it (6 m asked) |
//! | 52 - end | transmitter silent | 62 - end: the failsafe circle at `FW_FS_BANK` |
//!
//! From 6.5 s on the wing must stay off the ground. The limits are those
//! of the FW5 and FW8 scenarios, a little wider where JSBSim's wing is not
//! the plant the gains were tuned on (decision-log rows of FW7 and FW8).

use std::io::{self, Write};
use std::net::SocketAddr;
use std::time::Duration as StdDuration;

use core_autopilot::{Autopilot, Config};
use core_types::{Command, FlightMode, Outputs, RcInput, Timestamp};
use oxi_simlink::{SensorFrame, flag};
use sim_vehicles::plane::PlaneParams;

use crate::external::{Pilot, serve};

/// The adapter's hand launch, s (its `--launch`).
pub const LAUNCH_S: f32 = 6.0;
/// Length of the profile, s: the adapter's `--duration` must reach it.
pub const END_S: f32 = 72.0;

const ARM_S: f32 = 5.0;
const STABILIZE_S: f32 = 5.3;
const THROTTLE_S: f32 = 5.5;
const ROLL_S: (f32, f32) = (14.0, 20.0);
const PITCH_S: (f32, f32) = (24.0, 28.0);
const ALTHOLD_S: f32 = 30.0;
const CLIMB_S: (f32, f32) = (40.0, 43.0);
const RC_LOST_S: f32 = 52.0;

const RC_PERIOD_US: u64 = 20_000;
const MID: u16 = 1500;
/// Throttle of the flight, 60 %: `FW_THR_TRIM`'s default.
const THROTTLE: u16 = 1600;
/// Pitch stick 30 % back: 7.5° nose up with `FW_P_LIM_MAX` 25°.
const PITCH_BACK: u16 = 1350;
const PITCH_BACK_DEG: f32 = 7.5;
/// `FW_R_LIM`'s default, the bank at full roll stick.
const R_LIM_DEG: f32 = 45.0;
/// `FW_FS_BANK`'s default, the failsafe circle's bank.
const FS_BANK_DEG: f32 = 15.0;
/// The climb the full back stick asks for in AltHold: `FW_T_CLMB_MAX`'s
/// default for [`CLIMB_S`].
const CLIMB_M: f32 = 6.0;

/// A range seen, `(lowest, highest)`; empty until a value is added.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Span(pub f32, pub f32);

impl Default for Span {
    fn default() -> Self {
        Self(f32::INFINITY, f32::NEG_INFINITY)
    }
}

impl Span {
    fn add(&mut self, v: f32) {
        self.0 = self.0.min(v);
        self.1 = self.1.max(v);
    }

    fn within(&self, lo: f32, hi: f32) -> bool {
        self.0 <= self.1 && self.0 >= lo && self.1 <= hi
    }
}

/// What the plane run saw (true state, degrees and metres).
#[derive(Clone, Copy, Debug, Default)]
pub struct PlaneSummary {
    /// Sensor frames processed.
    pub frames: u64,
    /// Packets rejected as undecodable.
    pub rejected: u64,
    /// Whether the wing armed.
    pub armed: bool,
    /// Whether Stabilize was entered.
    pub stabilize: bool,
    /// Highest motor command in the hand, from the throttle up to the throw.
    pub motor_held: f32,
    /// Highest motor command in the 0.15 s after the throw.
    pub motor_thrown: f32,
    /// True height when AltHold was entered, m (`None`: never entered).
    pub althold_alt_m: Option<f32>,
    /// Height above it while holding, 34 - 40 s, m.
    pub hold_dev: Span,
    /// Height above it after the climb, 48 - 52 s, m.
    pub climb_dev: Span,
    /// Roll and pitch while level, 8 - 14 s.
    pub level_roll: Span,
    /// Pitch while level, 8 - 14 s.
    pub level_pitch: Span,
    /// Roll at full right stick, 16 - 20 s.
    pub bank: Span,
    /// Roll after the stick is centred, 22 - 24 s.
    pub relevel_roll: Span,
    /// Pitch with the stick back, 25.5 - 28 s.
    pub pitch_up: Span,
    /// Roll in the failsafe circle, 42 s to the end.
    pub circle_roll: Span,
    /// Mode in the circle (the last one seen).
    pub circle_mode: Option<FlightMode>,
    /// Lowest true altitude from 6.5 s, m.
    pub min_alt_m: f32,
    /// Highest true altitude, m.
    pub max_alt_m: f32,
    /// Time of the last frame, s.
    pub end_s: f32,
}

impl PlaneSummary {
    /// The plane profile's pass criteria; the failed ones, described.
    #[must_use]
    pub fn failures(&self) -> Vec<String> {
        let mut f = Vec::new();
        let mut need = |ok: bool, what: String| {
            if !ok {
                f.push(what);
            }
        };
        need(self.armed, "did not arm".into());
        need(self.stabilize, "could not enter Stabilize".into());
        need(
            self.motor_held <= 0.0,
            format!(
                "launch detection: motor {:.2} in the hand before the throw",
                self.motor_held
            ),
        );
        need(
            self.motor_thrown >= 0.5,
            format!(
                "launch detection: motor {:.2} after the throw",
                self.motor_thrown
            ),
        );
        need(
            self.althold_alt_m.is_some(),
            "could not enter AltHold".into(),
        );
        need(
            self.hold_dev.within(-1.5, 1.5),
            format!(
                "AltHold: height {:?} m off the held one, ±1.5",
                self.hold_dev
            ),
        );
        need(
            self.climb_dev.within(CLIMB_M - 2.0, CLIMB_M + 2.0),
            format!(
                "AltHold climb: height {:?} m above the held one, 4..8",
                self.climb_dev
            ),
        );
        need(
            self.end_s >= END_S - 0.5,
            format!("the run ended at {:.1} s", self.end_s),
        );
        need(
            self.min_alt_m > 0.3,
            format!("touched the ground (lowest {:.2} m)", self.min_alt_m),
        );
        need(
            self.level_roll.within(-5.0, 5.0),
            format!("level: roll {:?} outside ±5°", self.level_roll),
        );
        need(
            self.level_pitch.within(-3.0, 10.0),
            format!("level: pitch {:?} outside -3..10°", self.level_pitch),
        );
        need(
            self.bank.within(R_LIM_DEG - 10.0, R_LIM_DEG + 5.0),
            format!("roll step: bank {:?} outside 35..50°", self.bank),
        );
        need(
            self.relevel_roll.within(-5.0, 5.0),
            format!(
                "after the roll step: roll {:?} outside ±5°",
                self.relevel_roll
            ),
        );
        need(
            self.pitch_up
                .within(PITCH_BACK_DEG - 3.0, PITCH_BACK_DEG + 3.0),
            format!("pitch step: pitch {:?} outside 4.5..10.5°", self.pitch_up),
        );
        need(
            self.circle_roll
                .within(FS_BANK_DEG - 4.0, FS_BANK_DEG + 4.0),
            format!(
                "RC-loss circle: roll {:?} outside 11..19°",
                self.circle_roll
            ),
        );
        need(
            matches!(self.circle_mode, Some(m) if m != FlightMode::Stabilize && m.allows_armed()),
            format!("RC-loss circle: mode {:?}", self.circle_mode),
        );
        f
    }
}

struct PlanePilot {
    next_rc_us: u64,
    sum: PlaneSummary,
}

#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "the profile's times are small and positive"
)]
fn us(s: f32) -> u64 {
    (s * 1e6) as u64
}

impl Pilot for PlanePilot {
    fn inputs(&mut self, t_us: u64, _last: Option<&Outputs>) -> (Option<RcInput>, Vec<Command>) {
        let mut cmds = Vec::new();
        // One step is 1 ms: each command is sent in the step its time falls in.
        let now = |s: f32| (us(s)..us(s) + 1000).contains(&t_us);
        if now(ARM_S) {
            cmds.push(Command::Arm);
        }
        if now(STABILIZE_S) {
            cmds.push(Command::SetMode(FlightMode::Stabilize));
        }
        if now(ALTHOLD_S) {
            cmds.push(Command::SetMode(FlightMode::AltHold));
        }
        let within = |(a, b): (f32, f32)| (us(a)..us(b)).contains(&t_us);
        let throttle = if t_us >= us(THROTTLE_S) {
            THROTTLE
        } else {
            1000
        };
        let roll = if within(ROLL_S) { 2000 } else { MID };
        let pitch = if within(PITCH_S) {
            PITCH_BACK
        } else if within(CLIMB_S) {
            1000
        } else {
            MID
        };
        let rc = (t_us < us(RC_LOST_S) && t_us >= self.next_rc_us).then(|| {
            self.next_rc_us = t_us + RC_PERIOD_US;
            let mut r = RcInput {
                t: Timestamp::from_micros(t_us),
                channel_count: 4,
                ..RcInput::default()
            };
            r.channels[..4].copy_from_slice(&[roll, pitch, throttle, MID]);
            r
        });
        (rc, cmds)
    }

    #[allow(clippy::cast_precision_loss, reason = "seconds of a run")]
    fn observe(&mut self, f: &SensorFrame, out: &Outputs) {
        let s = &mut self.sum;
        let t = f.t_us as f32 * 1e-6;
        s.end_s = t;
        s.armed |= out.mode.allows_armed();
        s.stabilize |= out.mode == FlightMode::Stabilize;
        let motor = out.actuators.motors[0];
        if (THROTTLE_S + 0.1..LAUNCH_S).contains(&t) {
            s.motor_held = s.motor_held.max(motor);
        }
        if (LAUNCH_S..LAUNCH_S + 0.15).contains(&t) {
            s.motor_thrown = s.motor_thrown.max(motor);
        }
        if !f.has(flag::TRUTH) {
            return;
        }
        let [w, x, y, z] = f.truth_att;
        let (roll, pitch) = crate::plane::roll_pitch_deg(sim_physics::Quat { w, x, y, z });
        let alt = -f.truth_pos_ned_m[2];
        s.max_alt_m = s.max_alt_m.max(alt);
        if t >= LAUNCH_S + 0.5 {
            s.min_alt_m = s.min_alt_m.min(alt);
        }
        let at = |a: f32, b: f32| (a..b).contains(&t);
        if at(8.0, ROLL_S.0) {
            s.level_roll.add(roll);
            s.level_pitch.add(pitch);
        }
        if at(ROLL_S.0 + 2.0, ROLL_S.1) {
            s.bank.add(roll);
        }
        if at(ROLL_S.1 + 2.0, PITCH_S.0) {
            s.relevel_roll.add(roll);
        }
        if at(PITCH_S.0 + 1.5, PITCH_S.1) {
            s.pitch_up.add(pitch);
        }
        if s.althold_alt_m.is_none() && out.mode == FlightMode::AltHold {
            s.althold_alt_m = Some(alt);
        }
        if let Some(h) = s.althold_alt_m {
            if at(ALTHOLD_S + 4.0, CLIMB_S.0) {
                s.hold_dev.add(alt - h);
            }
            if at(CLIMB_S.1 + 5.0, RC_LOST_S) {
                s.climb_dev.add(alt - h);
            }
        }
        if t >= RC_LOST_S + 10.0 {
            s.circle_roll.add(roll);
            s.circle_mode = Some(out.mode);
        }
    }
}

/// Flies the plane profile with the core booted as the plant `p` (its
/// class and layout, as [`crate::plane::set_class_params`] sets them for the
/// SITL), serving the simulator at `bind`.
///
/// # Errors
///
/// If the socket cannot be opened or the log cannot be written.
pub fn run_external_plane(
    bind: SocketAddr,
    p: &PlaneParams,
    log: Option<Box<dyn Write>>,
    idle_timeout: StdDuration,
) -> io::Result<PlaneSummary> {
    let mut cfg = Config::sitl();
    if let Some(v) = crate::plane::core_vehicle(p) {
        cfg.vehicle = v;
    }
    crate::plane::set_class_params(&mut cfg.params, p);
    // FW8: the motor waits for the adapter's throw.
    cfg.params.fw_laun.detcn_on = 1;
    // A plane flies out of the quad's 300 m cylinder in under 20 s; without
    // navigation it has no Return to fly (ADR-0052 section 6 item 6), so the
    // fence is wide and only warns, as in the FW4 plant's scenarios.
    cfg.compliance.geofence.max_radius_m = 5000.0;
    cfg.compliance.geofence.max_alt_m = 500.0;
    cfg.compliance.geofence.action = core_types::FenceAction::Warn;
    let mut pilot = PlanePilot {
        next_rc_us: 0,
        sum: PlaneSummary {
            min_alt_m: f32::INFINITY,
            max_alt_m: f32::NEG_INFINITY,
            ..PlaneSummary::default()
        },
    };
    let link = serve(bind, Autopilot::new(cfg), log, idle_timeout, &mut pilot)?;
    let mut sum = pilot.sum;
    sum.frames = link.frames;
    sum.rejected = link.rejected;
    Ok(sum)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pilot() -> PlanePilot {
        PlanePilot {
            next_rc_us: 0,
            sum: PlaneSummary::default(),
        }
    }

    #[test]
    fn a_run_that_saw_nothing_does_not_pass() {
        let f = PlaneSummary::default().failures();
        assert!(f.iter().any(|x| x.contains("did not arm")), "{f:?}");
        assert!(f.iter().any(|x| x.contains("level: roll")), "{f:?}");
    }

    #[test]
    fn the_pilot_arms_once_then_asks_for_stabilize_then_althold_once() {
        let mut p = pilot();
        let (mut arms, mut stab, mut alt) = (0, 0, 0);
        for k in 0..us(END_S) / 1000 {
            for c in p.inputs(k * 1000, None).1 {
                match c {
                    Command::Arm => arms += 1,
                    Command::SetMode(FlightMode::Stabilize) => stab += 1,
                    Command::SetMode(FlightMode::AltHold) => alt += 1,
                    other => panic!("unexpected {other:?}"),
                }
            }
        }
        assert_eq!((arms, stab, alt), (1, 1, 1));
    }

    #[test]
    fn the_transmitter_rolls_then_falls_silent_at_the_rc_loss() {
        let mut p = pilot();
        let mut last_rc = 0;
        let mut rolled = false;
        for k in 0..us(END_S) / 1000 {
            if let (Some(r), _) = p.inputs(k * 1000, None) {
                last_rc = k * 1000;
                rolled |= r.channels[0] == 2000;
            }
        }
        assert!(rolled);
        assert!(last_rc < us(RC_LOST_S) && last_rc >= us(RC_LOST_S) - RC_PERIOD_US);
    }
}
