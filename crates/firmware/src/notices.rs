// SPDX-License-Identifier: GPL-3.0-or-later
//! Core events the pilot must see at once: an arm refusal and its reason,
//! a refused command, a mode change, calibration progress. The control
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

const ARM_REFUSED: u32 = 1;
const COMMAND_REFUSED: u32 = 2;
const MODE: u32 = 3;
const GYRO_CAL: u32 = 4;
const ACCEL_SIDE: u32 = 5;
const ACCEL_CAL: u32 = 6;
/// `a << 8 | b` is the learned thrust gain in thousandths.
const THRUST_GAIN: u32 = 7;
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

/// Queues the step's notices, in event order; called from the control
/// interrupt. Never blocks: a full queue overwrites its oldest entry.
pub fn scan(o: &Outputs) {
    for (_, e) in o.events.iter() {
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
            Event::ThrustGainLearned { gain } => {
                crate::params::note_gain(gain);
                #[allow(
                    clippy::cast_possible_truncation,
                    clippy::cast_sign_loss,
                    reason = "THR_GAIN is 0.3..5: 300..5000"
                )]
                let milli = (gain * 1000.0) as u32 & 0xFFFF;
                THRUST_GAIN << 16 | milli
            }
            Event::MagCalProgress { done } => MAG_OCTANT << 16 | u32::from(done),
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
        THRUST_GAIN => {
            let milli = (a << 8) | b;
            #[allow(clippy::cast_precision_loss, reason = "at most 65535")]
            let gain = milli as f32 / 1000.0;
            let _ = write!(
                t,
                "thrust gain {}.{:03} learned",
                milli / 1000,
                milli % 1000
            );
            if crate::params::gain_differs(gain) {
                let _ = if crate::params::gain_autosave() {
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
    let mut t = Buf { b: [0; 50], n: 0 };
    let _ = write!(t, "prearm: {}", reason(code));
    StatusText {
        severity: severity::NOTICE,
        text: Text50(t.b),
    }
}

fn reason(code: u32) -> &'static str {
    const ALL: [RejectReason; 26] = [
        RejectReason::EstimatorNotReady,
        RejectReason::ModeUnsupportedForVehicle,
        RejectReason::MissingSensorForMode,
        RejectReason::ComplianceDenied,
        RejectReason::FailsafeActive,
        RejectReason::AlreadyInState,
        RejectReason::UnauthorizedSource,
        RejectReason::ConfirmationRequired,
        RejectReason::OutOfRange,
        RejectReason::TypeMismatch,
        RejectReason::ClockFault,
        RejectReason::RcMissing,
        RejectReason::ThrottleNotLow,
        RejectReason::NotArmed,
        RejectReason::UnexpectedReset,
        RejectReason::MotorOutputs,
        RejectReason::RcChannels,
        RejectReason::KillSwitch,
        RejectReason::NotLevel,
        RejectReason::PlatformFault,
        RejectReason::NotLanded,
        RejectReason::NotDisarmed,
        RejectReason::OutputsHeld,
        RejectReason::SystemOverloaded,
        RejectReason::BatteryLow,
        RejectReason::ArmSwitchHigh,
    ];
    match ALL.into_iter().find(|r| *r as u32 == code) {
        Some(RejectReason::EstimatorNotReady) => "estimator not ready",
        Some(RejectReason::ModeUnsupportedForVehicle) => "mode not for this vehicle",
        Some(RejectReason::MissingSensorForMode) => "no position for this mode",
        Some(RejectReason::ComplianceDenied) => "compliance (Remote ID/fence)",
        Some(RejectReason::FailsafeActive) => "failsafe active",
        Some(RejectReason::AlreadyInState) => "already so",
        Some(RejectReason::UnauthorizedSource) => "not from this source",
        Some(RejectReason::ConfirmationRequired) => "needs confirmation",
        Some(RejectReason::OutOfRange) => "out of range",
        Some(RejectReason::TypeMismatch) => "wrong type",
        Some(RejectReason::ClockFault) => "clock fault",
        Some(RejectReason::RcMissing) => "no RC",
        Some(RejectReason::ThrottleNotLow) => "throttle not low",
        Some(RejectReason::NotArmed) => "not armed",
        Some(RejectReason::UnexpectedReset) => "unexpected reset, reboot",
        Some(RejectReason::MotorOutputs) => "motor outputs (OUTn_FUNC)",
        Some(RejectReason::RcChannels) => "two RC functions on one channel",
        Some(RejectReason::KillSwitch) => "kill switch is on",
        Some(RejectReason::NotLevel) => "not level (or IMU rotation wrong)",
        // Which fault, from the platform's boot state.
        Some(RejectReason::PlatformFault) => crate::platform_fault_text(),
        Some(RejectReason::NotLanded) => "in the air (force: param2 21196)",
        Some(RejectReason::NotDisarmed) => "disarm first",
        Some(RejectReason::OutputsHeld) if crate::syslink::power_hold() => {
            "charging or on USB power: unplug"
        }
        Some(RejectReason::OutputsHeld) => "ESC link in use, wait 5 s",
        Some(RejectReason::SystemOverloaded) => "system overloaded",
        Some(RejectReason::BatteryLow) => "battery low (BAT_WARN_V)",
        Some(RejectReason::ArmSwitchHigh) => "arm switch was on: off, then on",
        None => "?",
    }
}

fn mode(code: u32) -> &'static str {
    const ALL: [FlightMode; 9] = [
        FlightMode::Disarmed,
        FlightMode::Manual,
        FlightMode::Stabilize,
        FlightMode::AltHold,
        FlightMode::PositionHold,
        FlightMode::Mission,
        FlightMode::ReturnToLaunch,
        FlightMode::Land,
        FlightMode::SafetyOverride,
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
