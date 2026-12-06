// SPDX-License-Identifier: BSD-3-Clause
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
//! It reads the core's types (`RejectReason`, `ResetCause`, `State`), so
//! it sits on the platform side, not among the interface crates.
//! `no_std`, allocation-free, no clock: every time is an argument.
//!
//! [`plans`] is the vehicle's side of the MAVLink mission protocol for the
//! mission, the fence and the rally points (ADR-0057 NP1), on storage its
//! caller lends.

#![cfg_attr(not(test), no_std)]

pub mod plans;

use core::fmt::Write as _;

use core_types::{Event, HopEnd, RejectReason, ResetCause, State};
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
const REASONS: [RejectReason; 34] = [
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
    RejectReason::NoPosition,
    RejectReason::NnModelMismatch,
    RejectReason::NnBudget,
    RejectReason::NnNoSource,
    RejectReason::OnGround,
    RejectReason::OutsideFence,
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
        Some(RejectReason::MissingSensorForMode) => "no position, height or heading",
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
        Some(RejectReason::RcChannels) => "RC channel shared or switch LO >= HI",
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
        Some(RejectReason::NoPosition) => "no position (ARM_POS_REQ 0)",
        Some(RejectReason::NnModelMismatch) => "NN model mismatch (NN_STRICT 1)",
        Some(RejectReason::NnBudget) => "NN over budget or late (NN_STRICT 1)",
        Some(RejectReason::NnNoSource) => "NN port has no result (NN_STRICT 1)",
        Some(RejectReason::OnGround) => "on the ground: take off first",
        Some(RejectReason::OutsideFence) => "outside the fence",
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

/// `thrust hop: to 45%, ramp 1.5 s, hold 2.0 s` (info): a thrust hop
/// started, with the arguments in effect (the core's clamping applied):
/// `ceiling_pct` whole percent, `ramp_ds` and `hold_ds` in tenths of a
/// second. Every hop line starts with `thrust hop`, so a ground station
/// can tell them from the rest.
#[must_use]
pub fn hop_started_text(ceiling_pct: u32, ramp_ds: u32, hold_ds: u32) -> StatusText {
    let mut t = Buf::new();
    let _ = write!(
        t,
        "thrust hop: to {ceiling_pct}%, ramp {}.{} s, hold {}.{} s",
        ramp_ds / 10,
        ramp_ds % 10,
        hold_ds / 10,
        hold_ds % 10
    );
    StatusText {
        severity: severity::INFO,
        text: Text50(t.b),
    }
}

/// Why a thrust hop ended (`HopEnd as u32`), as its line:
/// `thrust hop: <why>, ramping down` when its ramp down starts, `thrust
/// hop ended: <why>` when the motors stopped at once. Info for the planned
/// end and Land, warning otherwise.
#[must_use]
pub fn hop_ended_text(code: u32) -> StatusText {
    let reason = core_types::HopEnd::ALL
        .into_iter()
        .find(|r| *r as u32 == code);
    let (text, sev) = match reason {
        Some(HopEnd::Completed) => ("thrust hop: hold done, ramping down", severity::INFO),
        Some(HopEnd::Land) => ("thrust hop: Land, ramping down", severity::INFO),
        Some(HopEnd::LinkLost) => ("thrust hop: link lost, ramping down", severity::WARNING),
        Some(HopEnd::BatteryCritical) => (
            "thrust hop: battery critical, ramping down",
            severity::WARNING,
        ),
        Some(HopEnd::AttitudeLost) => {
            ("thrust hop: attitude lost, ramping down", severity::WARNING)
        }
        Some(HopEnd::Disarmed) => ("thrust hop ended: disarmed", severity::WARNING),
        Some(HopEnd::ModeChanged) => (
            "thrust hop ended: another mode took over",
            severity::WARNING,
        ),
        None => ("thrust hop ended: ?", severity::WARNING),
    };
    StatusText {
        severity: sev,
        text: Text50::from_text(text),
    }
}

/// `TILT CUT-OFF: 87 deg, motors stopped` (critical).
#[must_use]
pub fn tilt_cutoff_text(tilt_deg: u32) -> StatusText {
    let mut t = Buf::new();
    let _ = write!(t, "TILT CUT-OFF: {tilt_deg} deg, motors stopped");
    StatusText {
        severity: severity::CRITICAL,
        text: Text50(t.b),
    }
}

/// `no position: horizontal fence and Return off` (warning): armed
/// without a horizontal position (ADR-0035 amendment); the ceiling works.
pub const ARMED_WITHOUT_POSITION: &str = "no position: horizontal fence and Return off";
/// `home set in the air, not the take-off point` (warning): a position
/// arrived in the air; the horizontal fence acts from here.
pub const HOME_SET_IN_AIR: &str = "home set in the air, not the take-off point";
/// `fence: still going out, landing` (critical): the fence action did not
/// bring the vehicle back, it escalates to the forced landing (D7c).
pub const FENCE_ESCALATED: &str = "fence: still going out, landing";
/// `fence: still going out, landing level` (critical): the forced landing
/// went on going out; it descends level (D7c).
pub const FENCE_ESCALATED_LEVEL: &str = "fence: still going out, landing level";
/// `Return: no way home, landing` (critical): a Return got no closer to
/// home for its bounded time (D7c).
pub const RETURN_NO_PROGRESS: &str = "Return: no way home, landing";
/// `Return: cannot climb, landing` (critical): a Return's climb gained
/// nothing for its bounded time (D7c).
pub const RETURN_NO_CLIMB: &str = "Return: cannot climb, landing";
/// `runaway take-off (roll): disarmed` (critical), and the same for pitch
/// and yaw: the runaway take-off guard disarmed.
pub const RUNAWAY_ROLL: &str = "runaway take-off (roll): disarmed";
/// See [`RUNAWAY_ROLL`].
pub const RUNAWAY_PITCH: &str = "runaway take-off (pitch): disarmed";
/// See [`RUNAWAY_ROLL`].
pub const RUNAWAY_YAW: &str = "runaway take-off (yaw): disarmed";
/// `no take-off in 10 s: disarmed` (warning, `CRASH_GND` 1 and above).
pub const NO_TAKEOFF: &str = "no take-off in 10 s: disarmed";
/// `impact: landed` (warning, `CRASH_GND` 2).
pub const IMPACT_LANDED: &str = "impact: landed";
/// `impact: disarmed` (warning, `CRASH_GND` 3).
pub const IMPACT_DISARMED: &str = "impact: disarmed";
/// `upside down: disarmed` (warning, `CRASH_GND` 2 and above).
pub const UPSIDE_DOWN: &str = "upside down: disarmed";

/// A warning line with a fixed text.
#[must_use]
pub fn warning_text(text: &str) -> StatusText {
    StatusText {
        severity: severity::WARNING,
        text: Text50::from_text(text),
    }
}

/// A critical line with a fixed text.
#[must_use]
pub fn critical_text(text: &str) -> StatusText {
    StatusText {
        severity: severity::CRITICAL,
        text: Text50::from_text(text),
    }
}

/// The line for a core event the operator must see at once that has no
/// other home (the thrust hop's start and end, the tilt cut-off and the
/// crash guards, an arm without a position, a home set in the air);
/// `None` for every other event. The SITL sends these as they come; the board
/// packs them into its notice queue and calls the functions above.
#[must_use]
pub fn event_text(e: &Event) -> Option<StatusText> {
    match *e {
        Event::ThrustHopStarted {
            ceiling,
            ramp_s,
            hold_s,
        } => Some(hop_started_text(
            whole(ceiling * 100.0),
            whole(ramp_s * 10.0),
            whole(hold_s * 10.0),
        )),
        Event::ThrustHopEnded { reason } => Some(hop_ended_text(reason as u32)),
        Event::TiltCutoff { tilt_deg } => Some(tilt_cutoff_text(u32::from(tilt_deg))),
        Event::ArmedWithoutPosition => Some(warning_text(ARMED_WITHOUT_POSITION)),
        Event::HomeSetInAir => Some(warning_text(HOME_SET_IN_AIR)),
        Event::GeofenceEscalated { level: false, .. } => Some(critical_text(FENCE_ESCALATED)),
        Event::GeofenceEscalated { level: true, .. } => Some(critical_text(FENCE_ESCALATED_LEVEL)),
        Event::ReturnStalled { climbing: false } => Some(critical_text(RETURN_NO_PROGRESS)),
        Event::ReturnStalled { climbing: true } => Some(critical_text(RETURN_NO_CLIMB)),
        Event::RunawayTakeoff { axis: 0 } => Some(critical_text(RUNAWAY_ROLL)),
        Event::RunawayTakeoff { axis: 1 } => Some(critical_text(RUNAWAY_PITCH)),
        Event::RunawayTakeoff { .. } => Some(critical_text(RUNAWAY_YAW)),
        Event::NoTakeoff => Some(warning_text(NO_TAKEOFF)),
        Event::Impact {
            disarmed: false, ..
        } => Some(warning_text(IMPACT_LANDED)),
        Event::Impact { disarmed: true, .. } => Some(warning_text(IMPACT_DISARMED)),
        Event::UpsideDown => Some(warning_text(UPSIDE_DOWN)),
        _ => None,
    }
}

/// `v` rounded to a whole number, 0 for a negative or non-finite value.
#[must_use]
pub fn whole(v: f32) -> u32 {
    if v.is_finite() && v > 0.0 {
        #[allow(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            reason = "positive, capped"
        )]
        let n = (v + 0.5).min(1.0e6) as u32;
        n
    } else {
        0
    }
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
