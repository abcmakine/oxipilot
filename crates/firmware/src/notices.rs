// SPDX-License-Identifier: BSD-3-Clause
//! Core events the pilot must see at once: an arm refusal and its reason,
//! a refused command, a mode change, calibration progress, a thrust hop's
//! start and end, the tilt cut-off, an arm without a position and a home
//! set in the air. The control
//! interrupt queues them ([`scan`]); the telemetry loop sends them in
//! order, one STATUSTEXT each ([`take`]).
//!
//! The queue is a single-producer, single-consumer ring of [`QUEUE`]
//! atomics, lock-free and allocation-free: the producer is the control
//! interrupt, which never waits; the consumer is the telemetry task, which
//! the interrupt may preempt but never the other way round. When the
//! consumer falls more than [`QUEUE`] notices behind, the oldest are
//! dropped (counted in [`dropped`]); every event is in the flight log
//! anyway.

use core::fmt::Write as _;

use core::sync::atomic::{AtomicU32, Ordering};

use core_types::{Event, FlightMode, Outputs, RejectReason};
use oxi_mavlink::{StatusText, Text50, severity};

/// Notices the queue holds (a power of two, so the index wraps cleanly).
pub const QUEUE: usize = 8;
/// `kind << 16 | a << 8 | b` of notice `n` at `SLOTS[n % QUEUE]`.
static SLOTS: [AtomicU32; QUEUE] = [const { AtomicU32::new(0) }; QUEUE];
/// Notices published (written by the interrupt only).
static PUBLISHED: AtomicU32 = AtomicU32::new(0);
/// The next notice the telemetry loop sends (written by it only).
static NEXT: AtomicU32 = AtomicU32::new(0);
/// Notices overwritten before they were sent.
static DROPPED: AtomicU32 = AtomicU32::new(0);
/// Arm and command refusals seen (`ArmRejected`, `CommandRejected`):
/// a ground station command whose answer is not in the mode alone (a
/// take-off from AltHold) is acknowledged by this not moving.
static REFUSALS: AtomicU32 = AtomicU32::new(0);

/// Arm and command refusals the core has raised so far (wraps).
pub fn refusals() -> u32 {
    REFUSALS.load(Ordering::Relaxed)
}

const ARM_REFUSED: u32 = 1;
const COMMAND_REFUSED: u32 = 2;
const MODE: u32 = 3;
const GYRO_CAL: u32 = 4;
const ACCEL_SIDE: u32 = 5;
const ACCEL_CAL: u32 = 6;
/// `a << 8 | b` is the learned hover thrust in thousandths.
const HOVER_THRUST: u32 = 7;
/// Battery notices: `a << 8 | b` is the pack voltage in centivolts, the
/// cell count rides in bits 24..31.
const BATTERY_FOUND: u32 = 8;
/// See [`BATTERY_FOUND`] (no cell count).
const BATTERY_LOW: u32 = 9;
/// See [`BATTERY_FOUND`] (no cell count).
const BATTERY_CRITICAL: u32 = 10;

#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "a pack voltage: positive, under 655 V"
)]
fn centivolts(v: f32) -> u32 {
    if v.is_finite() && v > 0.0 {
        ((v * 100.0) as u32).min(0xFFFF)
    } else {
        0
    }
}
const MAG_OCTANT: u32 = 11;
const MAG_CAL: u32 = 12;
/// A thrust hop started: `a` the ceiling in percent, `b` the ramp in
/// tenths of a second, bits 24..31 the hold in tenths (at most 25.5 s).
const HOP_START: u32 = 13;
/// A thrust hop ended: `b` the `HopEnd` code.
const HOP_END: u32 = 14;
/// The tilt cut-off acted: `b` the tilt in degrees.
const TILT_CUT: u32 = 15;
/// Armed without a horizontal position (no payload).
const NO_POSITION: u32 = 16;
/// Home set in the air (no payload).
const HOME_IN_AIR: u32 = 17;
/// The fence action escalated: `a` 1 to the level descent, 0 to the
/// landing; `b` the zone.
const FENCE_ESCALATED: u32 = 18;
/// A Return stalled and lands: `b` 1 its climb, 0 the way home.
const RETURN_STALLED: u32 = 19;
/// The runaway take-off guard disarmed: `b` the axis (0 roll, 1 pitch,
/// 2 yaw).
const RUNAWAY: u32 = 20;
/// No take-off within 10 s of arming: disarmed (no payload).
const NO_TAKEOFF: u32 = 21;
/// An impact: `b` 1 disarmed (`CRASH_GND` 3), 0 landed.
const IMPACT: u32 = 22;
/// Lying upside down: disarmed (no payload).
const UPSIDE_DOWN: u32 = 23;
/// The estimator reset the heading to the compass; the change, degrees,
/// as an `i16` in the payload.
const HEADING_RESET: u32 = 24;
/// The compass was refused and found inconsistent: the heading was kept.
const COMPASS_INCONSISTENT: u32 = 25;
/// The estimator restarted: the reason code in `a`, the count (saturated
/// at 255) in `b`.
const ESTIMATOR_RESTART: u32 = 26;
/// The estimator reset its position to GNSS; metres in the payload.
const POSITION_RESET: u32 = 27;

/// Queues the step's notices, in event order; called from the control
/// interrupt. Never blocks: a full queue overwrites its oldest entry.
pub fn scan(o: &Outputs) {
    for (_, e) in o.events.iter() {
        if matches!(e, Event::ArmRejected { .. } | Event::CommandRejected { .. }) {
            let _ = REFUSALS.fetch_add(1, Ordering::Relaxed);
        }
        let v = match e {
            Event::ArmRejected { reason } => ARM_REFUSED << 16 | (reason as u32) << 8,
            Event::CommandRejected { reason } => COMMAND_REFUSED << 16 | (reason as u32) << 8,
            Event::ModeChanged { from, to } => MODE << 16 | (from as u32) << 8 | to as u32,
            Event::GyroCalibration { ok } => GYRO_CAL << 16 | u32::from(ok),
            Event::AccelCalSide { side, done } => {
                ACCEL_SIDE << 16 | u32::from(side) << 8 | u32::from(done)
            }
            Event::AccelCalibration { ok } => ACCEL_CAL << 16 | u32::from(ok),
            Event::BatteryDetected { cells, voltage_v } => {
                (u32::from(cells) << 8 | BATTERY_FOUND) << 16 | centivolts(voltage_v)
            }
            Event::BatteryWarning { voltage_v } => BATTERY_LOW << 16 | centivolts(voltage_v),
            Event::BatteryCritical { voltage_v } => BATTERY_CRITICAL << 16 | centivolts(voltage_v),
            Event::HoverThrustLearned { hover } => {
                crate::params::note_hover(hover);
                #[allow(
                    clippy::cast_possible_truncation,
                    clippy::cast_sign_loss,
                    reason = "THR_HOVER is 0.05..0.95: 50..950"
                )]
                let milli = (hover * 1000.0) as u32 & 0xFFFF;
                HOVER_THRUST << 16 | milli
            }
            Event::MagCalProgress { done } => MAG_OCTANT << 16 | u32::from(done),
            Event::ThrustHopStarted {
                ceiling,
                ramp_s,
                hold_s,
            } => {
                let pct = oxi_report::whole(ceiling * 100.0).min(255);
                let ramp = oxi_report::whole(ramp_s * 10.0).min(255);
                let hold = oxi_report::whole(hold_s * 10.0).min(255);
                (hold << 8 | HOP_START) << 16 | pct << 8 | ramp
            }
            Event::ThrustHopEnded { reason } => HOP_END << 16 | reason as u32,
            Event::TiltCutoff { tilt_deg } => TILT_CUT << 16 | u32::from(tilt_deg),
            Event::ArmedWithoutPosition => NO_POSITION << 16,
            Event::HomeSetInAir => HOME_IN_AIR << 16,
            Event::GeofenceEscalated { zone, level } => {
                FENCE_ESCALATED << 16 | u32::from(level) << 8 | u32::from(zone)
            }
            Event::ReturnStalled { climbing } => RETURN_STALLED << 16 | u32::from(climbing),
            Event::RunawayTakeoff { axis } => RUNAWAY << 16 | u32::from(axis),
            Event::NoTakeoff => NO_TAKEOFF << 16,
            Event::Impact { disarmed, .. } => IMPACT << 16 | u32::from(disarmed),
            Event::UpsideDown => UPSIDE_DOWN << 16,
            #[allow(clippy::cast_sign_loss, reason = "the i16's bits, read back as i16")]
            Event::HeadingReset { delta_deg } => HEADING_RESET << 16 | u32::from(delta_deg as u16),
            Event::CompassInconsistent => COMPASS_INCONSISTENT << 16,
            Event::EstimatorDiverged { reason, count } => {
                ESTIMATOR_RESTART << 16 | (reason as u32) << 8 | u32::from(count.min(255))
            }
            Event::PositionReset { moved_m } => POSITION_RESET << 16 | u32::from(moved_m),
            // Outcome in the top 4 bits of the payload, field mG below.
            Event::MagCalibration { outcome, field_mg } => {
                MAG_CAL << 16 | (outcome as u32) << 12 | u32::from(field_mg.min(4095))
            }
            _ => continue,
        };
        let n = PUBLISHED.load(Ordering::Relaxed);
        SLOTS[n as usize % QUEUE].store(v, Ordering::Relaxed);
        // Release: the slot is written before the count says so.
        PUBLISHED.store(n.wrapping_add(1), Ordering::Release);
    }
}

/// The oldest notice not sent yet, or `None`. Called from the telemetry
/// task only. A slot the interrupt overwrote while it was being read is
/// detected by the count and skipped.
fn pop() -> Option<u32> {
    let mut next = NEXT.load(Ordering::Relaxed);
    loop {
        let published = PUBLISHED.load(Ordering::Acquire);
        let behind = published.wrapping_sub(next);
        if behind == 0 {
            return None;
        }
        #[allow(clippy::cast_possible_truncation, reason = "QUEUE is 8")]
        if behind > QUEUE as u32 {
            // Overrun: the oldest are gone; continue with the oldest kept.
            let _ = DROPPED.fetch_add(behind - QUEUE as u32, Ordering::Relaxed);
            next = published.wrapping_sub(QUEUE as u32);
        }
        let v = SLOTS[next as usize % QUEUE].load(Ordering::Relaxed);
        // Still valid if the producer has not come round to this slot again.
        let after = PUBLISHED.load(Ordering::Acquire);
        #[allow(clippy::cast_possible_truncation, reason = "QUEUE is 8")]
        if after.wrapping_sub(next) <= QUEUE as u32 {
            NEXT.store(next.wrapping_add(1), Ordering::Relaxed);
            return Some(v);
        }
    }
}

/// Notices dropped because the telemetry loop fell behind.
pub fn dropped() -> u32 {
    DROPPED.load(Ordering::Relaxed)
}

/// The next notice to send, oldest first; each is given once.
pub fn take() -> Option<StatusText> {
    let v = pop()?;
    let (a, b) = ((v >> 8) & 0xFF, v & 0xFF);
    let mut t = Buf { b: [0; 50], n: 0 };
    let cv = v & 0xFFFF;
    let sev = match (v >> 16) & 0xFF {
        ARM_REFUSED if a == RejectReason::AlreadyInState as u32 => {
            let _ = write!(t, "arm refused: already armed");
            severity::WARNING
        }
        ARM_REFUSED => {
            let _ = write!(t, "arm refused: {}", reason(a));
            severity::WARNING
        }
        COMMAND_REFUSED => {
            let _ = write!(t, "refused: {}", reason(a));
            severity::WARNING
        }
        ACCEL_SIDE => {
            // "accel cal 3/6: nose up done [x-x--x]": the flags are in
            // side order (level, upside down, nose up, nose down, left,
            // right); the ground station reads them.
            const SIDES: [&str; 6] = [
                "level",
                "upside down",
                "nose up",
                "nose down",
                "left",
                "right",
            ];
            let name = SIDES.get(a as usize).copied().unwrap_or("?");
            let _ = write!(t, "accel cal {}/6: {} done [", b.count_ones(), name);
            for i in 0..6 {
                let _ = t.write_char(if b & (1 << i) != 0 { 'x' } else { '-' });
            }
            let _ = t.write_char(']');
            severity::INFO
        }
        ACCEL_CAL if b == 1 => {
            let _ = write!(t, "accel calibration done: Save to keep it");
            severity::INFO
        }
        ACCEL_CAL => {
            let _ = write!(t, "accel calibration failed: nothing changed");
            severity::WARNING
        }
        BATTERY_FOUND => {
            let _ = write!(t, "battery {}S, {}.{:02} V", v >> 24, cv / 100, cv % 100);
            severity::INFO
        }
        BATTERY_LOW => {
            let _ = write!(t, "battery low: {}.{:02} V", cv / 100, cv % 100);
            severity::WARNING
        }
        BATTERY_CRITICAL => {
            let _ = write!(t, "BATTERY CRITICAL: {}.{:02} V", cv / 100, cv % 100);
            severity::CRITICAL
        }
        HOVER_THRUST => {
            let milli = (a << 8) | b;
            #[allow(clippy::cast_precision_loss, reason = "at most 65535")]
            let hover = milli as f32 / 1000.0;
            let _ = write!(
                t,
                "hover thrust {}.{:03} learned",
                milli / 1000,
                milli % 1000
            );
            if crate::params::hover_differs(hover) {
                let _ = if crate::params::hover_autosave() {
                    write!(t, ": saving, reboot in 8 s")
                } else {
                    write!(t, ": Save to keep it")
                };
            }
            severity::INFO
        }
        MAG_OCTANT => {
            // "mag cal 5/8: keep turning [xx-x-xx-]": octant flags in
            // bit order (x, y, z signs: ---, +--, -+-, ++-, --+, ...).
            let next = if b == 0xFF { "fitting" } else { "keep turning" };
            let _ = write!(t, "mag cal {}/8: {next} [", b.count_ones());
            for i in 0..8 {
                let _ = t.write_char(if b & (1 << i) != 0 { 'x' } else { '-' });
            }
            let _ = t.write_char(']');
            severity::INFO
        }
        MAG_CAL => {
            let field = v & 0x0FFF;
            let (text, sev) = match (v >> 12) & 0x0F {
                0 => ("mag calibration done", severity::INFO),
                1 => (
                    "mag calibration failed: not turned enough",
                    severity::WARNING,
                ),
                2 => (
                    "mag calibration failed: readings inconsistent",
                    severity::WARNING,
                ),
                3 => ("mag calibration failed: out of range", severity::WARNING),
                _ => ("mag calibration cancelled: armed", severity::WARNING),
            };
            let _ = if field > 0 {
                write!(t, "{text}: {field} mG, Save to keep it")
            } else {
                write!(t, "{text}")
            };
            sev
        }
        HEADING_RESET => {
            #[allow(clippy::cast_possible_truncation, reason = "the i16's bits")]
            let delta = (v & 0xFFFF) as u16 as i16;
            let _ = write!(t, "heading reset to compass: {delta:+} deg");
            severity::WARNING
        }
        ESTIMATOR_RESTART => {
            #[allow(clippy::cast_possible_truncation, reason = "a reason code")]
            let name = core_types::RestartReason::from_code(a as u8).map_or("?", |r| r.name());
            let _ = write!(t, "ESTIMATOR RESTARTED #{b}: {name}");
            severity::CRITICAL
        }
        POSITION_RESET => {
            let _ = write!(t, "position reset to GNSS: {} m", v & 0xFFFF);
            severity::WARNING
        }
        COMPASS_INCONSISTENT => {
            let _ = write!(t, "compass inconsistent: heading kept");
            severity::WARNING
        }
        HOP_START => return Some(oxi_report::hop_started_text(a, b, v >> 24)),
        HOP_END => return Some(oxi_report::hop_ended_text(b)),
        TILT_CUT => return Some(oxi_report::tilt_cutoff_text(b)),
        NO_POSITION => {
            return Some(oxi_report::warning_text(oxi_report::ARMED_WITHOUT_POSITION));
        }
        HOME_IN_AIR => return Some(oxi_report::warning_text(oxi_report::HOME_SET_IN_AIR)),
        FENCE_ESCALATED if a == 1 => {
            return Some(oxi_report::critical_text(oxi_report::FENCE_ESCALATED_LEVEL));
        }
        FENCE_ESCALATED => return Some(oxi_report::critical_text(oxi_report::FENCE_ESCALATED)),
        RETURN_STALLED if b == 1 => {
            return Some(oxi_report::critical_text(oxi_report::RETURN_NO_CLIMB));
        }
        RETURN_STALLED => {
            return Some(oxi_report::critical_text(oxi_report::RETURN_NO_PROGRESS));
        }
        RUNAWAY => {
            let text = match b {
                0 => oxi_report::RUNAWAY_ROLL,
                1 => oxi_report::RUNAWAY_PITCH,
                _ => oxi_report::RUNAWAY_YAW,
            };
            return Some(oxi_report::critical_text(text));
        }
        NO_TAKEOFF => return Some(oxi_report::warning_text(oxi_report::NO_TAKEOFF)),
        IMPACT if b == 1 => return Some(oxi_report::warning_text(oxi_report::IMPACT_DISARMED)),
        IMPACT => return Some(oxi_report::warning_text(oxi_report::IMPACT_LANDED)),
        UPSIDE_DOWN => return Some(oxi_report::warning_text(oxi_report::UPSIDE_DOWN)),
        GYRO_CAL if b == 1 => {
            let _ = write!(t, "gyro calibration done");
            severity::INFO
        }
        GYRO_CAL => {
            let _ = write!(t, "gyro calibration failed: vehicle moved");
            severity::WARNING
        }
        _ => {
            let _ = write!(t, "mode {} -> {}", mode(a), mode(b));
            severity::INFO
        }
    };
    Some(StatusText {
        severity: sev,
        text: Text50(t.b),
    })
}

/// `prearm: <reason>` (B7a): why an arm request would be refused now, in
/// the words of `arm refused: <reason>` (the same table, [`reason`]).
/// Severity notice: a state, not an event.
pub fn prearm_text(code: u32) -> StatusText {
    oxi_report::prearm_text(reason(code))
}

pub(crate) fn reason(code: u32) -> &'static str {
    // The table is shared with the SITL (`oxi_report`); the two causes
    // only the board knows come from its state.
    oxi_report::reason_text(
        code,
        oxi_report::PlatformContext {
            fault: crate::boot::platform_fault_text(),
            power_hold: crate::boot::power_hold(),
        },
    )
}

fn mode(code: u32) -> &'static str {
    const ALL: [FlightMode; 11] = [
        FlightMode::Disarmed,
        FlightMode::Manual,
        FlightMode::Stabilize,
        FlightMode::AltHold,
        FlightMode::PositionHold,
        FlightMode::Mission,
        FlightMode::ReturnToLaunch,
        FlightMode::Land,
        FlightMode::SafetyOverride,
        FlightMode::Hold,
        FlightMode::Takeoff,
    ];
    match ALL.into_iter().find(|m| *m as u32 == code) {
        Some(FlightMode::Disarmed) => "Disarmed",
        Some(FlightMode::Manual) => "Manual",
        Some(FlightMode::Stabilize) => "Stabilize",
        Some(FlightMode::AltHold) => "AltHold",
        Some(FlightMode::PositionHold) => "PosHold",
        Some(FlightMode::Mission) => "Mission",
        Some(FlightMode::ReturnToLaunch) => "Return",
        Some(FlightMode::Land) => "Land",
        Some(FlightMode::SafetyOverride) => "Failsafe",
        Some(FlightMode::Hold) => "Hold",
        Some(FlightMode::Takeoff) => "Takeoff",
        None => "?",
    }
}

struct Buf {
    b: [u8; 50],
    n: usize,
}

impl core::fmt::Write for Buf {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        for &c in s.as_bytes() {
            if self.n < 50 {
                self.b[self.n] = c;
                self.n += 1;
            }
        }
        Ok(())
    }
}
