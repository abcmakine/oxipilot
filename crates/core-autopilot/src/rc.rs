// SPDX-License-Identifier: BSD-3-Clause
//! RC reading: sticks, channels, the kill switch and the switches.

use super::*;

/// The top of a band switch's range (us): a band ending here takes every
/// pulse at and above it.
const SWITCH_TOP_US: i32 = 2100;

/// The arm and return switches' last readings; only this module reads or
/// writes them.
#[derive(Clone, Debug)]
pub(crate) struct Switches {
    /// Arm switch state (`None` until the first reading).
    arm_sw: Option<bool>,
    /// Return switch state (`None` until the first reading).
    rtl_sw: Option<bool>,
}

impl Switches {
    /// No reading yet.
    pub(crate) const fn new() -> Self {
        Self {
            arm_sw: None,
            rtl_sw: None,
        }
    }
}

impl Autopilot {
    /// The pilot's stick is the thrust (Stabilize, Manual).
    pub(crate) fn manual_throttle(&self) -> bool {
        self.mode.has_manual_throttle()
    }

    pub(crate) fn attitude_ok(&self, t: Timestamp) -> bool {
        self.estimator.state(t).flags.supports_attitude_control()
    }

    pub(crate) fn rc_ok(&self, t: Timestamp) -> bool {
        match (self.rc, self.rc_t) {
            (Some(rc), Some(at)) => {
                !rc.link.failsafe
                    && t.duration_since(at) <= params::seconds(self.params.failsafe.rc_timeout_s)
            }
            _ => false,
        }
    }

    /// An RC stick `[-1, 1]`; `axis` is `RC_ROLL` .. `RC_YAW`, the
    /// receiver channel comes from `RC_MAP_*`. `None` without the channel,
    /// and while the last frame is not fresh (`rc_ok` at the step's time,
    /// `rc_fresh`): a stale frame's stick is not the pilot's hand now.
    /// With `RC_NEED` 1 a stale frame has already started the failsafe;
    /// with 0 a frame seen once before arming must not tilt a commanded
    /// hover.
    pub(crate) fn stick(&self, axis: usize) -> Option<f32> {
        if !self.rc_fresh {
            return None;
        }
        let ch = self.params.rc.map().get(axis).copied().unwrap_or(0) - 1;
        self.rc
            .and_then(|r| r.normalized(usize::try_from(ch).ok()?))
    }

    /// A raw receiver channel, 1-based as in the parameters; `None` for 0,
    /// a missing channel, or a lost link.
    pub(crate) fn rc_channel_us(&self, ch: i32) -> Option<u16> {
        let rc = self.rc?;
        if rc.link.failsafe {
            return None;
        }
        rc.raw(usize::try_from(ch - 1).ok()?)
    }

    /// A band switch (arm, kill, return): `Some(true)` while `lo <= us < hi`,
    /// where `hi` at the top of the range (2100 us) also takes every pulse
    /// above it, so the stick's end is never lost. `None` without the
    /// channel or without a fresh frame (PX4: a lost link is no switch
    /// position). An empty band (`lo >= hi`) is never on; arming refuses
    /// it (`rc_channels_valid`).
    pub(crate) fn band_switch(&self, ch: i32, lo: i32, hi: i32) -> Option<bool> {
        if !self.rc_fresh {
            return None;
        }
        let us = i32::from(self.rc_channel_us(ch)?);
        Some(lo < hi && us >= lo && (us < hi || hi >= SWITCH_TOP_US))
    }

    /// Whether this step's RC frame is fresh (`rc_fresh`). Without one the
    /// arm and return switches are no position and are forgotten, so the
    /// first frame after a loss sets their state without an edge (PX4): a
    /// switch raised during the loss neither arms nor starts Return.
    pub(crate) fn rc_freshness(&mut self, t: Timestamp) {
        self.rc_fresh = self.rc_ok(t);
        if !self.rc_fresh {
            self.switches.arm_sw = None;
            self.switches.rtl_sw = None;
        }
    }

    /// The kill switch is in its band (`RC_KILL_LO` .. `RC_KILL_HI`, by
    /// default 1700 us and above). Off without the channel or a fresh
    /// frame.
    pub(crate) fn kill_switch_on(&self) -> bool {
        let rc = &self.params.rc;
        self.band_switch(rc.kill_ch, rc.kill_lo_us, rc.kill_hi_us) == Some(true)
    }

    /// The arm and mode switches (ADR-0015), on every fresh RC frame. They
    /// act through `handle_command`, so a switch gets exactly the checks a
    /// ground station command gets.
    pub(crate) fn rc_switches(&mut self, t: Timestamp, events: &mut EventQueue) {
        let cmd = |command| StampedCommand {
            t,
            source: CommandSource::Rc,
            command,
        };
        // Kill switch (PX4's kill switch): on stops the motors at once,
        // wherever the vehicle is; `arm_reject_reason` keeps it from
        // arming, whoever asks.
        // A plane's kill switch stops the motor only and stays armed: its
        // surfaces keep flying (ADR-0052, `plane_control`).
        #[cfg(feature = "plane")]
        let kill_disarms = !self.is_plane();
        #[cfg(not(feature = "plane"))]
        let kill_disarms = true;
        if kill_disarms && self.kill_switch_on() && self.mode.allows_armed() {
            self.handle_command(t, &cmd(Command::EmergencyStop { confirm: true }), events);
        }
        // Arm switch: high in its band (`RC_ARM_LO` .. `RC_ARM_HI`, by
        // default 1700 us and above), low out of it. Without the channel
        // or a fresh frame nothing changes, and the switch is forgotten
        // (`rc_freshness`): the first frame after a loss sets the state
        // without an edge.
        let rc = &self.params.rc;
        let arm = self.band_switch(rc.arm_ch, rc.arm_lo_us, rc.arm_hi_us);
        if arm.is_none() {
            self.switches.arm_sw = None;
        }
        if let Some(high) = arm {
            // The first reading sets the state without an edge: a switch
            // already high at boot must be cycled. Said once, so the pilot
            // knows why the vehicle does not arm.
            let rising = self.switches.arm_sw == Some(false) && high;
            if self.switches.arm_sw.is_none() && high && self.mode == FlightMode::Disarmed {
                events.push(
                    t,
                    Event::ArmRejected {
                        reason: RejectReason::ArmSwitchHigh,
                    },
                );
            }
            self.switches.arm_sw = Some(high);
            if rising && self.mode == FlightMode::Disarmed {
                self.handle_command(t, &cmd(Command::Arm), events);
                // A refused arm keeps the switch high: cycle it to retry.
            } else if !high && self.mode.allows_armed() {
                // A bumped switch does not cut the motors in flight: low
                // disarms on the ground, or in Stabilize with the throttle
                // at the bottom (the motors are at idle then anyway). With
                // an automatic throttle the stick at the bottom is a normal
                // descent, so only the ground counts.
                let throttle_low = self.manual_throttle()
                    && self
                        .stick(RC_THROTTLE)
                        .is_some_and(|v| 0.5 * (v + 1.0) < THROTTLE_IDLE_MAX);
                if self.landed || throttle_low {
                    self.handle_command(t, &cmd(Command::Disarm), events);
                }
            }
        }
        // Return switch: tracked on every frame, armed or not, and the
        // first reading sets the state without an edge (as the arm switch):
        // arming with it already high does not start Return. Without a
        // fresh frame it is no position and is forgotten, so the first
        // frame after a loss is not an edge either (PX4).
        let rc = &self.params.rc;
        let rtl = match self.band_switch(rc.rtl_ch, rc.rtl_lo_us, rc.rtl_hi_us) {
            Some(high) => Some((high, self.switches.rtl_sw.replace(high))),
            None => {
                self.switches.rtl_sw = None;
                None
            }
        };
        // Mode switch: acts on a change of position, and once after arming.
        // In the failsafe only on a change (PX4's takeover by the mode
        // switch, DL268): one that has not moved since does nothing, and a
        // mode the vehicle cannot fly now is refused by its own checks.
        if !self.mode.allows_armed() {
            self.mode_pos = None;
            return;
        }
        // Return switch: a rising edge starts Return; back to low hands the
        // mode back to the mode switch's position. While Return flies, the
        // mode switch waits; a refused Return does not take it away.
        if let Some((high, was)) = rtl {
            if high && was == Some(false) {
                self.handle_command(t, &cmd(Command::ReturnToLaunch), events);
            } else if !high && was == Some(true) {
                self.mode_pos = None;
            }
            if high && self.mode == FlightMode::ReturnToLaunch {
                return;
            }
        }
        let Some(us) = self.rc_channel_us(self.params.rc.mode_ch) else {
            return;
        };
        let pos = mode_switch_position(us);
        if self.mode_pos == Some(pos) {
            return;
        }
        let first = self.mode_pos.is_none();
        self.mode_pos = Some(pos);
        if first && self.mode == FlightMode::SafetyOverride {
            // The position the failsafe found is not a request.
            return;
        }
        if let Some(m) =
            params::mode_from_code(self.params.rc.modes().get(pos).copied().unwrap_or(0))
            && m != self.mode
        {
            self.handle_command(t, &cmd(Command::SetMode(m)), events);
        }
    }
}

/// Stick expo as in PX4: `(1 - e) x + e x^3`, so the full stick still
/// gives the full rate while the centre is softer. `e` outside 0..=1 is
/// clamped.
pub(crate) fn expo(x: f32, e: f32) -> f32 {
    let e = if e.is_finite() {
        e.clamp(0.0, 1.0)
    } else {
        0.0
    };
    let x = x.clamp(-1.0, 1.0);
    (1.0 - e) * x + e * x * x * x
}

/// Position 0..=5 of a six-position mode switch. The boundaries are the
/// midpoints between the pulse widths six-position switches commonly send
/// (1165, 1295, 1425, 1555, 1685, 1815 us), so a 3-position switch lands
/// on 0, 3 and 5.
pub(crate) const fn mode_switch_position(us: u16) -> usize {
    match us {
        0..1230 => 0,
        1230..1360 => 1,
        1360..1490 => 2,
        1490..1620 => 3,
        1620..1750 => 4,
        _ => 5,
    }
}
