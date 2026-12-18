// SPDX-License-Identifier: BSD-3-Clause
//! The plane's failsafe without navigation (ADR-0052 section 6 items 3
//! to 5, stage FW5): what the plane flies in a mode the pilot does not
//! fly (the failsafe, Return, Land, Mission) when it has no position to
//! navigate with.
//!
//! - **Hold** (the shared failsafe's `FS_HOLD_T`, waiting for the link):
//!   wings level, pitch level, the motor at `FW_THR_TRIM`.
//! - **Circle**: a bank of `FW_FS_BANK`, pitch level, the motor at
//!   `FW_THR_TRIM`, for `FW_FS_LOIT_T` from the hold's end.
//! - **Glide**: the motor off, the same bank, pitch at `FW_FS_PITCH`, a
//!   gliding circle down. A mode a critical battery forced (Land, or the
//!   failsafe's descent) goes straight to it: no motor.
//!
//! The shared supervision decides the mode; this decides the plane's
//! setpoints in it. With a position the plane navigates instead
//! (ADR-0060): RC loss goes to Return (after the failsafe's hold, a circle
//! where the link was lost), Return circles over home down to
//! `RTL_DESCEND_ALT`, Land lands with the motor (PN3), and the battery's
//! critical level returns, its emergency level lands (Q4). Without one,
//! Return, Mission and Land fly this circle on the same timer: the shared
//! Return's progress check turns a circling Return into Land after a few
//! seconds (it never comes nearer home), and that must not cut the
//! powered circle short.

use core_types::{FlightMode, Timestamp};

use super::params::{FwAttParams, FwFailsafeParams};
use crate::params;

/// What the failsafe flies.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum Phase {
    /// Wings level, the motor at trim.
    Hold,
    /// The powered circle.
    Circle,
    /// The gliding circle, motor off.
    Glide,
}

/// The setpoints of a phase: roll and pitch, rad, and the throttle.
#[derive(Clone, Copy, PartialEq, Debug)]
pub(crate) struct Setpoint {
    /// Roll, right wing down positive.
    pub roll_rad: f32,
    /// Pitch, nose up positive.
    pub pitch_rad: f32,
    /// Throttle, `[0, 1]`.
    pub throttle: f32,
}

/// The failsafe's timer: when its circle began.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub(crate) struct Circle {
    since: Option<Timestamp>,
}

impl Circle {
    /// Not circling.
    pub(crate) const fn new() -> Self {
        Self { since: None }
    }

    /// Pulls its time back to `t` after the step clock was re-anchored.
    pub(crate) fn reanchor(&mut self, t: Timestamp) {
        crate::clock::not_after(&mut self.since, t);
    }

    /// Forgets the circle (the plane left the failsafe's modes).
    pub(crate) fn reset(&mut self) {
        self.since = None;
    }

    /// The phase at `t` in `mode`: `holding` while the shared failsafe
    /// waits for the link, `battery` when a critical battery forced the
    /// mode. The circle's time starts at the first step past the hold.
    pub(crate) fn phase(
        &mut self,
        t: Timestamp,
        mode: FlightMode,
        holding: bool,
        battery: bool,
        fs: &FwFailsafeParams,
    ) -> Phase {
        if battery {
            return Phase::Glide;
        }
        if holding && mode == FlightMode::SafetyOverride {
            self.since = None;
            return Phase::Hold;
        }
        let since = *self.since.get_or_insert(t);
        if t.duration_since(since) < params::seconds(fs.fs_loit_s) {
            Phase::Circle
        } else {
            Phase::Glide
        }
    }
}

/// The setpoints of `phase`.
#[must_use]
pub(crate) fn setpoint(phase: Phase, att: &FwAttParams, fs: &FwFailsafeParams) -> Setpoint {
    let bank = fs.fs_bank_deg.to_radians();
    let thr = att.thr_trim.clamp(0.0, 1.0);
    match phase {
        Phase::Hold => Setpoint {
            roll_rad: 0.0,
            pitch_rad: 0.0,
            throttle: thr,
        },
        Phase::Circle => Setpoint {
            roll_rad: bank,
            pitch_rad: 0.0,
            throttle: thr,
        },
        Phase::Glide => Setpoint {
            roll_rad: bank,
            pitch_rad: fs.fs_pitch_deg.to_radians(),
            throttle: 0.0,
        },
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::params::Group as _;

    fn at(s: f32) -> Timestamp {
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        Timestamp::from_micros((s * 1e6) as u64)
    }

    #[test]
    fn hold_then_circle_then_glide() {
        let fs = FwFailsafeParams::DEFAULT;
        let mut c = Circle::new();
        let so = FlightMode::SafetyOverride;
        assert_eq!(c.phase(at(1.0), so, true, false, &fs), Phase::Hold);
        assert_eq!(c.phase(at(3.0), so, false, false, &fs), Phase::Circle);
        let end = 3.0 + fs.fs_loit_s;
        assert_eq!(
            c.phase(at(end - 0.01), so, false, false, &fs),
            Phase::Circle
        );
        assert_eq!(c.phase(at(end), so, false, false, &fs), Phase::Glide);
        // Return without a position flies the same circle (with one the
        // plane navigation flies it, ADR-0060).
        c.reset();
        let rtl = FlightMode::ReturnToLaunch;
        assert_eq!(c.phase(at(10.0), rtl, false, false, &fs), Phase::Circle);
    }

    #[test]
    fn a_critical_battery_glides_at_once_with_the_motor_off() {
        let (att, fs) = (FwAttParams::DEFAULT, FwFailsafeParams::DEFAULT);
        let mut c = Circle::new();
        let p = c.phase(at(1.0), FlightMode::SafetyOverride, true, true, &fs);
        assert_eq!(p, Phase::Glide);
        // Land without the battery flies the circle on its timer (the
        // shared Return's progress check turns a circling Return into it).
        assert_eq!(
            c.phase(at(1.0), FlightMode::Land, false, false, &fs),
            Phase::Circle
        );
        let s = setpoint(p, &att, &fs);
        assert_eq!(s.throttle, 0.0);
        assert!(s.roll_rad > 0.0 && s.pitch_rad < 0.0, "{s:?}");
    }
}
