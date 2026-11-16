// SPDX-License-Identifier: GPL-3.0-or-later
//! Core events the pilot must see at once: an arm refusal and its reason,
//! a refused command, a mode change. The control interrupt keeps the
//! latest one; the telemetry loop sends it as one STATUSTEXT.

use core::fmt::Write as _;
use core::sync::atomic::{AtomicU32, Ordering};

use core_types::{Event, FlightMode, Outputs, RejectReason};
use oxi_mavlink::{StatusText, Text50, severity};

/// `kind << 16 | a << 8 | b` of the latest notice; 0: none.
static LATEST: AtomicU32 = AtomicU32::new(0);
/// Notices published, and the count the telemetry loop has sent.
static PUBLISHED: AtomicU32 = AtomicU32::new(0);
static SENT: AtomicU32 = AtomicU32::new(0);

const ARM_REFUSED: u32 = 1;
const COMMAND_REFUSED: u32 = 2;
const MODE: u32 = 3;
const GYRO_CAL: u32 = 4;
const ACCEL_SIDE: u32 = 5;
const ACCEL_CAL: u32 = 6;

/// Keeps the step's last notice; called from the control interrupt.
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
            _ => continue,
        };
        LATEST.store(v, Ordering::Relaxed);
        let _ = PUBLISHED.fetch_add(1, Ordering::Relaxed);
    }
}

/// The notice to send, once.
pub fn take() -> Option<StatusText> {
    let p = PUBLISHED.load(Ordering::Relaxed);
    if p == SENT.swap(p, Ordering::Relaxed) {
        return None;
    }
    let v = LATEST.load(Ordering::Relaxed);
    let (a, b) = ((v >> 8) & 0xFF, v & 0xFF);
    let mut t = Buf { b: [0; 50], n: 0 };
    let sev = match v >> 16 {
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

fn reason(code: u32) -> &'static str {
    const ALL: [RejectReason; 22] = [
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
