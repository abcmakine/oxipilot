// SPDX-License-Identifier: GPL-3.0-or-later
//! What the vehicle tells the ground station about itself, in MAVLink
//! words: the `SYS_STATUS` sensor bits, the `prearm: <reason>` line, the
//! boot line with its reset cause, and the height message.
//!
//! One home for the firmware and the SITL (`sim-runner`), so a ground
//! station's pre-flight card reads the same report from both and the
//! texts are written once (OxiDeck `docs/contract.md`, B7a). The caller
//! gathers the facts (which sensor exists, which task is healthy, what the
//! core's arm check said); this crate only turns them into messages.
//!
//! GPL because it reads the core's types (`RejectReason`, `ResetCause`,
//! `State`); the Apache interface crates cannot depend on it (ADR-0004).
//! `no_std`, allocation-free, no clock: every time is an argument.

#![cfg_attr(not(test), no_std)]

use core::fmt::Write as _;

use core_types::{RejectReason, ResetCause, State};
use oxi_mavlink::{LocalPositionNed, StatusText, SysStatus, Text50, severity};

/// The facts behind one `SYS_STATUS`. A sensor field is `None` when the
/// vehicle does not have that sensor (the bit is then not present), and
/// `Some(healthy)` when it has.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Health {
    /// The IMU: the gyro and accelerometer bits together.
    pub imu: Option<bool>,
    /// The compass.
    pub mag: Option<bool>,
    /// The barometer.
    pub baro: Option<bool>,
    /// The GNSS receiver (healthy: a 3D fix recently).
    pub gps: Option<bool>,
    /// The RC receiver or ground sticks (healthy: frames recently).
    pub rc: Option<bool>,
    /// The on-board log.
    pub logging: Option<bool>,
    /// Pack voltage, V; `None`: no battery known (the bit is not present).
    pub battery_v: Option<f32>,
    /// Pack current, A; `None`: not measured.
    pub battery_a: Option<f32>,
    /// The battery is under its warning level (its bit unhealthy).
    pub battery_low: bool,
    /// The estimate is good enough for attitude control (`AHRS`).
    pub ahrs: bool,
    /// Armed, or an arm request would be accepted now (`PREARM_CHECK`).
    pub prearm: bool,
    /// Main loop load, %; `None`: not measured.
    pub load_percent: Option<u32>,
}

/// `SYS_STATUS` from `h`: the estimate (`AHRS`) and the arm check
/// (`PREARM_CHECK`) are always present; each sensor as its field says.
#[must_use]
pub fn sys_status(h: &Health) -> SysStatus {
    SysStatus::battery(h.battery_v, h.battery_a)
        .with_sensor(SysStatus::SENSOR_GYRO, h.imu)
        .with_sensor(SysStatus::SENSOR_ACCEL, h.imu)
        .with_sensor(SysStatus::SENSOR_BARO, h.baro)
        .with_sensor(SysStatus::SENSOR_MAG, h.mag)
        .with_sensor(SysStatus::SENSOR_GPS, h.gps)
        .with_sensor(SysStatus::SENSOR_RC_RECEIVER, h.rc)
        .with_sensor(SysStatus::SENSOR_LOGGING, h.logging)
        .with_sensor(
            SysStatus::SENSOR_BATTERY,
            h.battery_v.map(|_| !h.battery_low),
        )
        .with_sensor(SysStatus::SENSOR_AHRS, Some(h.ahrs))
        .with_sensor(SysStatus::SENSOR_PREARM_CHECK, Some(h.prearm))
        .with_load_percent(h.load_percent)
}

/// Every [`RejectReason`], so a code (`reason as u32`) maps back.
const REASONS: [RejectReason; 28] = [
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
    RejectReason::NoEscRpm,
    RejectReason::NoGroundStation,
];

/// The reason whose code (`reason as u32`) is `code`.
#[must_use]
pub fn reject_reason(code: u32) -> Option<RejectReason> {
    REASONS.into_iter().find(|r| *r as u32 == code)
}

/// What the platform adds to two reasons whose cause only it knows.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PlatformContext {
    /// The text of `PlatformFault` (which fault, from the boot state).
    pub fault: &'static str,
    /// `OutputsHeld` because the vehicle is charging or on USB power
    /// (otherwise an ESC link session holds them).
    pub power_hold: bool,
}

impl PlatformContext {
    /// A platform with no boot fault text of its own and no power hold
    /// (the SITL).
    pub const PLAIN: Self = Self {
        fault: "platform fault",
        power_hold: false,
    };
}

/// The words after `arm refused: `, `refused: ` and `prearm: ` for the
/// reason code `code` (`"?"` for a code no reason has). The ground
/// station maps the `prearm:` lines with the same table.
#[must_use]
pub fn reason_text(code: u32, platform: PlatformContext) -> &'static str {
    match reject_reason(code) {
        Some(RejectReason::EstimatorNotReady) => "estimator not ready",
        Some(RejectReason::ModeUnsupportedForVehicle) => "mode not for this vehicle",
        Some(RejectReason::MissingSensorForMode) => "no position/height for this mode",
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
        Some(RejectReason::PlatformFault) => platform.fault,
        Some(RejectReason::NotLanded) => "in the air (force: param2 21196)",
        Some(RejectReason::NotDisarmed) => "disarm first",
        Some(RejectReason::OutputsHeld) if platform.power_hold => {
            "charging or on USB power: unplug"
        }
        Some(RejectReason::OutputsHeld) => "ESC link in use, wait 5 s",
        Some(RejectReason::SystemOverloaded) => "system overloaded",
        Some(RejectReason::BatteryLow) => "battery low (BAT_WARN_V)",
        Some(RejectReason::ArmSwitchHigh) => "arm switch was on: off, then on",
        Some(RejectReason::NoEscRpm) => "no ESC rpm reply (MOT_BIDIR 1)",
        Some(RejectReason::NoGroundStation) => "no ground station heartbeat",
        None => "?",
    }
}

/// `prearm: <reason>` (B7a): why an arm request would be refused now, in
/// the words of `arm refused: <reason>`. Severity notice: a state, not an
/// event.
#[must_use]
pub fn prearm_text(reason: &str) -> StatusText {
    let mut t = Buf::new();
    let _ = write!(t, "prearm: {reason}");
    StatusText {
        severity: severity::NOTICE,
        text: Text50(t.b),
    }
}

/// The reset cause whose code (`cause as u8`) is `code`; `Unknown` for
/// any other.
#[must_use]
pub fn reset_cause(code: u8) -> ResetCause {
    [
        ResetCause::PowerOn,
        ResetCause::Pin,
        ResetCause::Software,
        ResetCause::Watchdog,
        ResetCause::Brownout,
    ]
    .into_iter()
    .find(|c| *c as u8 == code)
    .unwrap_or(ResetCause::Unknown)
}

/// The reset cause as the boot line says it (the faults in capitals).
#[must_use]
pub const fn reset_name(cause: ResetCause) -> &'static str {
    match cause {
        ResetCause::PowerOn => "power-on",
        ResetCause::Pin => "pin",
        ResetCause::Software => "software",
        ResetCause::Watchdog => "WATCHDOG",
        ResetCause::Brownout => "BROWNOUT",
        ResetCause::Unknown => "unknown",
    }
}

/// The text of a boot without a problem.
pub const READY: &str = "Oxipilot ready";

/// The longest boot problem text that still leaves room for
/// `"; reset: BROWNOUT"` in a STATUSTEXT's 50 characters.
pub const MAX_PROBLEM_LEN: usize = 33;

/// The boot line (B7a): `Oxipilot ready, reset: <cause>`, or
/// `<problem>; reset: <cause>` after a boot problem; every boot line
/// carries the reset cause. A ready boot is critical after a watchdog or
/// brown-out reset, else info; a problem's severity is the caller's
/// (`problem_severity`), raised to critical by such a reset.
#[must_use]
pub fn boot_text(problem: Option<&str>, reset: ResetCause, problem_severity: u8) -> StatusText {
    let mut t = Buf::new();
    let fault = reset.is_fault();
    let severity = match problem {
        None => {
            let _ = write!(t, "{READY}, reset: {}", reset_name(reset));
            if fault {
                severity::CRITICAL
            } else {
                severity::INFO
            }
        }
        Some(p) => {
            let _ = write!(t, "{p}; reset: {}", reset_name(reset));
            if fault {
                severity::CRITICAL
            } else {
                problem_severity
            }
        }
    };
    StatusText {
        severity,
        text: Text50(t.b),
    }
}

/// `LOCAL_POSITION_NED` from the estimate at `time_boot_ms`: the height
/// (`z`, down) and the climb rate (`vz`), with north and east only where
/// the estimate has them (NaN otherwise). `None` while the height
/// estimate is not valid: no height is then sent at all, so a ground
/// station never stops a climb on a number the vehicle does not trust.
///
/// `height_m` is `Outputs::height_m`, the height above the ground
/// reference: `z` is its negative, so a vehicle standing disarmed reads
/// zero however far the barometer has drifted since power-up.
#[must_use]
pub fn local_position(s: &State, height_m: f32, time_boot_ms: u32) -> Option<LocalPositionNed> {
    let f = s.flags;
    let height =
        f.initialized && f.vertical_valid && height_m.is_finite() && s.vel_ned_mps.z.is_finite();
    if !height {
        return None;
    }
    let pos = f.horizontal_position_valid;
    let vel = f.horizontal_velocity_valid;
    let known = |ok: bool, v: f32| if ok { v } else { f32::NAN };
    Some(LocalPositionNed {
        time_boot_ms,
        x: known(pos, s.pos_ned_m.x),
        y: known(pos, s.pos_ned_m.y),
        z: -height_m,
        vx: known(vel, s.vel_ned_mps.x),
        vy: known(vel, s.vel_ned_mps.y),
        vz: s.vel_ned_mps.z,
    })
}

/// A STATUSTEXT's 50 bytes, written without allocation; what does not
/// fit is cut.
struct Buf {
    b: [u8; 50],
    n: usize,
}

impl Buf {
    const fn new() -> Self {
        Self { b: [0; 50], n: 0 }
    }
}

impl core::fmt::Write for Buf {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        for &c in s.as_bytes() {
            if let Some(d) = self.b.get_mut(self.n) {
                *d = c;
                self.n += 1;
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests;
