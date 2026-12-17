// SPDX-License-Identifier: BSD-3-Clause
//! MAVLink commands: mapping to core commands, the motor test, the
//! command handler and its acknowledgement, metadata, reboot.

use core::sync::atomic::Ordering;
use core_types::{FlightMode, Outputs, ResetCause, Timestamp};

use oxi_mavlink::{
    CommandAck, CommandInt, CommandLong, MAX_FRAME_LEN, StatusText, Text50, cmd, encode, result,
    severity,
};

use crate::boot::Starter;
use crate::link::VEHICLE;
use crate::shared::{
    CMD_ESC_BEEP, CMD_MOTOR_TEST, COMMANDS, HANG_TEST, MOTOR_COUNT, OUTPUTS, TO_BOOTLOADER,
    TO_ROM_LOADER, WANT_DFU, WANT_REBOOT,
};
use crate::target::reset::{RESET_BY_COMMAND, usb_attach};
use crate::target::transport::{Transport, write};
use crate::{escid, layout, log, metadata, motors, notices, params};

/// The core command a `COMMAND_LONG` asks for: arm and disarm
/// (`COMPONENT_ARM_DISARM`, param1 exactly 1 or 0) or a flight mode
/// (`DO_SET_MODE`, param2 = `custom_mode`, an exact integer 1..=7) or
/// `NAV_LAND`, or `NAV_TAKEOFF` (the height above the ground in param7).
/// `None` when the command is not one of these; `Some(Err(result))` when
/// it is but its values are not accepted. Mode 0 never disarms here.
/// `THRUST_HOP` (31012) is the thrust hop (param1..3). `DO_REPOSITION`
/// and `DO_CHANGE_ALTITUDE` (ADR-0057 NP4) are decoded by
/// `oxi_mavlink::guided`, from `int`'s integer point when the command
/// came as `COMMAND_INT`.
/// `PREFLIGHT_CALIBRATION` with param1 exactly 1 starts a gyro
/// calibration, with param5 exactly 1 the six-side accelerometer
/// calibration; every other calibration is not supported.
pub(crate) fn core_command(
    c: &CommandLong,
    int: Option<&CommandInt>,
) -> Option<Result<core_types::Command, u8>> {
    use core_types::Command;
    if let Some(k) = guided_command(c, int) {
        return Some(k);
    }
    #[allow(clippy::float_cmp, reason = "exact protocol values")]
    if c.command == cmd::PREFLIGHT_CALIBRATION {
        return Some(if c.param1 == 1.0 {
            Ok(Command::CalibrateGyro)
        } else if c.param5 == 1.0 {
            Ok(Command::CalibrateAccel)
        } else if c.param2 == 1.0 {
            Ok(Command::CalibrateMag)
        } else {
            Err(result::UNSUPPORTED)
        });
    }
    #[allow(clippy::float_cmp, reason = "exact protocol values")]
    if c.command == cmd::COMPONENT_ARM_DISARM {
        // As PX4 and ArduPilot: param2 21196 forces a disarm (the core
        // takes it as a confirmed emergency stop, honoured in the air);
        // without it the core refuses a disarm in the air (`NotLanded`).
        return Some(if c.param1 == 1.0 {
            Ok(Command::Arm)
        } else if c.param1 == 0.0 && c.param2 == FORCE_DISARM {
            Ok(Command::EmergencyStop { confirm: true })
        } else if c.param1 == 0.0 {
            Ok(Command::Disarm)
        } else {
            Err(result::DENIED)
        });
    }
    if c.command == cmd::DO_SET_MODE {
        // 1..=7, the `custom_mode` numbers (7 is Land, the ground
        // station's Land button); the decoder the SITL shares.
        return Some(
            core_types::FlightMode::from_set_mode(c.param2)
                .map(Command::SetMode)
                .ok_or(result::DENIED),
        );
    }
    if c.command == cmd::NAV_LAND {
        // "Land here", as SITL and PX4/ArduPilot take it (the Land action
        // of QGroundControl); the position parameters are not used.
        return Some(Ok(Command::Land));
    }
    if c.command == cmd::THRUST_HOP {
        // The thrust hop (ADR-0024): param1 the level motor command it
        // ramps to, param2 the ramp, param3 the hold, s. Values that are
        // not numbers, or a ceiling that is not above zero, never reach
        // the core; the core clamps the rest.
        let ok =
            c.param1.is_finite() && c.param1 > 0.0 && c.param2.is_finite() && c.param3.is_finite();
        return Some(if ok {
            Ok(Command::ThrustHop {
                ceiling: c.param1,
                ramp_s: c.param2,
                hold_s: c.param3,
            })
        } else {
            Err(result::DENIED)
        });
    }
    if c.command == cmd::NAV_TAKEOFF {
        // A take-off from where the vehicle stands, the height above it
        // in param7 (as ArduPilot and PX4 ground stations send a relative
        // take-off); the position parameters are not used. A height that
        // is not a positive number is refused, so it never reaches the
        // core as a take-off.
        return Some(if c.param7.is_finite() && c.param7 > 0.0 {
            Ok(Command::Takeoff { alt_m: c.param7 })
        } else {
            Err(result::DENIED)
        });
    }
    None
}

/// `DO_REPOSITION`, `DO_CHANGE_ALTITUDE` and `DO_CHANGE_SPEED` as core
/// commands; `None`
/// for another command.
fn guided_command(
    c: &CommandLong,
    int: Option<&CommandInt>,
) -> Option<Result<core_types::Command, u8>> {
    use core_types::Command;
    use oxi_mavlink::guided;
    let reposition = |r: guided::Reposition| Command::Reposition {
        lat_1e7: r.lat_1e7,
        lon_1e7: r.lon_1e7,
        alt_m: r.alt_m,
        amsl: r.amsl,
        speed_mps: r.speed_mps,
        yaw_rad: r.yaw_rad,
    };
    let change = |a: guided::ChangeAltitude| Command::ChangeAltitude {
        alt_m: a.alt_m,
        amsl: a.amsl,
    };
    match int {
        Some(i) => guided::reposition_int(i).map(|r| r.map(reposition)),
        None => guided::reposition_long(c).map(|r| r.map(reposition)),
    }
    .or_else(|| guided::change_altitude(c).map(|r| r.map(change)))
    .or_else(|| {
        guided::change_speed(c).map(|r| r.map(|speed_mps| Command::ChangeSpeed { speed_mps }))
    })
}

/// `MAV_CMD_COMPONENT_ARM_DISARM` param2 magic value that forces a disarm.
pub(crate) const FORCE_DISARM: f32 = 21196.0;

/// Starts, renews or stops a motor test; the limits that hold while it
/// runs are enforced in `motors.rs`.
pub(crate) fn motor_test(c: &CommandLong, armed: bool) -> u8 {
    let now = u32::try_from(embassy_time::Instant::now().as_millis()).unwrap_or(u32::MAX);
    let count = f32::from(MOTOR_COUNT.load(Ordering::Relaxed));
    #[allow(clippy::float_cmp, reason = "exact protocol values")]
    let ok = !armed
        && now >= motors::TEST_NOT_BEFORE_MS
        && c.param2 == 0.0
        && c.param1 >= 1.0
        && c.param1 <= count
        && (0.0..=100.0).contains(&c.param3)
        && c.param4 > 0.0;
    if !ok {
        motors::stop_test();
        return result::DENIED;
    }
    if c.param3 == 0.0 {
        motors::stop_test();
        return result::ACCEPTED;
    }
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "checked ranges"
    )]
    {
        let ms = ((c.param4 * 1000.0) as u32).min(motors::TEST_MAX_MS);
        motors::start_test(
            c.param1 as u8,
            (c.param3 * 10.0) as u16,
            now.saturating_add(ms),
        );
    }
    result::ACCEPTED
}

pub(crate) async fn handle_command(
    c: &CommandLong,
    int: Option<&CommandInt>,
    class: &mut Transport,
    seq: &mut u8,
) {
    // Addressed to another system: not ours to answer.
    if c.target_system != 0 && c.target_system != VEHICLE.sysid {
        return;
    }
    let reboot = c.command == cmd::PREFLIGHT_REBOOT_SHUTDOWN;
    let armed = is_armed();
    #[allow(clippy::float_cmp, reason = "exact protocol values")]
    let save = c.command == cmd::PREFLIGHT_STORAGE && c.param1 == 1.0;
    #[allow(clippy::float_cmp, reason = "exact protocol values")]
    let hang = reboot && c.param1 == HANG_TEST_PARAM1;
    #[allow(clippy::float_cmp, reason = "exact protocol values")]
    let dfu = reboot && (c.param1 == 3.0 || c.param1 == ROM_LOADER_PARAM1);
    #[allow(clippy::float_cmp, reason = "exact protocol values")]
    let rom = reboot && c.param1 == ROM_LOADER_PARAM1;
    #[allow(clippy::float_cmp, reason = "exact protocol values")]
    let replug = reboot && c.param1 == REPLUG_TEST_PARAM1;
    #[allow(clippy::float_cmp, reason = "exact protocol values")]
    let restart = reboot && c.param1 == 1.0;
    let esc_busy = escid::busy();
    let r = if esc_busy
        && (dfu
            || restart
            || hang
            || replug
            || save
            || c.command == CMD_MOTOR_TEST
            || c.command == CMD_ESC_BEEP
            || c.command == escid::CMD_ESC_IDENTIFY)
    {
        // ADR-0018: an ESC link session holds the motor pins; nothing that
        // drives them, stalls the CPU or resets the board meanwhile.
        result::DENIED
    } else if (dfu || restart || hang || replug) && armed {
        // They stop the control loop or drop the ground link: never in
        // flight.
        result::DENIED
    } else if (dfu || restart || replug) && !RESET_BY_COMMAND {
        // A family whose core is restarted by another (ADR-0059: Linux
        // restarts the K3's R5F) has none of these.
        result::UNSUPPORTED
    } else if replug {
        result::ACCEPTED
    } else if rom && (layout::STARTER == Starter::Interim || layout::ROM_LOADER.is_none()) {
        // ADR-0033 BC7e: under the bootloader the board shipped with
        // (ADR-0042 9.2 stage 1) nothing of ours may reach its sectors, and
        // the chip's ROM loader could write them; the board is reloaded
        // through that bootloader (param1 3) only. A chip whose MCU table
        // gives no `[rom_loader]` has no address to jump to.
        result::UNSUPPORTED
    } else if dfu {
        #[allow(clippy::float_cmp, reason = "exact protocol values")]
        let to = if c.param1 == ROM_LOADER_PARAM1 {
            TO_ROM_LOADER
        } else {
            TO_BOOTLOADER
        };
        WANT_DFU.store(to, Ordering::Relaxed);
        result::ACCEPTED
    } else if restart {
        // Plain reboot (system reset), after the ACK, as the DFU reboot.
        WANT_REBOOT.store(true, Ordering::Relaxed);
        result::ACCEPTED
    } else if hang {
        result::ACCEPTED
    } else if save && armed {
        result::DENIED
    } else if c.command == cmd::LOGGING_START || c.command == cmd::LOGGING_STOP {
        // ADR-0028: the USB log stream starts over (header first) or
        // stops; only on USB and only with the stream as destination.
        if class.is_radio() || !log::stream_selected() {
            result::DENIED
        } else {
            log::stream_command(c.command == cmd::LOGGING_START);
            result::ACCEPTED
        }
    } else if c.command == cmd::REQUEST_AUTOPILOT_CAPABILITIES {
        result::ACCEPTED
    } else if c.command == cmd::REQUEST_MESSAGE {
        // Only COMPONENT_METADATA (ADR-0048 AO1) and AUTOPILOT_VERSION are
        // sent on request; the streamed messages come anyway.
        if metadata_requested(c) || version_requested(c) {
            result::ACCEPTED
        } else {
            result::UNSUPPORTED
        }
    } else if let Some(k) = core_command(c, int) {
        match k {
            Ok(command) => {
                motors::stop_test();
                let refusals = notices::refusals();
                COMMANDS.publish(core_types::StampedCommand {
                    t: Timestamp::ZERO,
                    source: core_types::CommandSource::GroundStation,
                    command,
                });
                match Done::after(command) {
                    // Arm, disarm, mode: answer with what the core did, a
                    // few control steps later (the reason follows as
                    // STATUSTEXT). The telemetry loop waits 20 ms.
                    Some(done) => {
                        embassy_time::Timer::after_millis(VERDICT_WAIT_MS).await;
                        let refused = notices::refusals() != refusals;
                        if done.seen(OUTPUTS.latest().as_ref(), refused) {
                            result::ACCEPTED
                        } else {
                            result::DENIED
                        }
                    }
                    // Calibrations: "handed to the core"; the outcome is a
                    // STATUSTEXT.
                    None => result::ACCEPTED,
                }
            }
            Err(r) => {
                let why = if c.command == cmd::COMPONENT_ARM_DISARM {
                    // B8: every arm refusal is said, this one too.
                    Some("arm refused: param1 must be 1 (0 disarms)")
                } else if c.command == cmd::NAV_TAKEOFF {
                    Some("refused: take-off height (param7) must be > 0")
                } else if c.command == cmd::THRUST_HOP {
                    Some("refused: thrust hop needs param1 > 0, ramp, hold")
                } else if c.command == cmd::DO_REPOSITION {
                    Some("refused: reposition point or frame")
                } else if c.command == cmd::DO_CHANGE_ALTITUDE {
                    Some("refused: altitude not a number, frame not 0/3")
                } else if c.command == cmd::DO_CHANGE_SPEED {
                    Some("refused: speed type (param1) not 0 or 1")
                } else {
                    None
                };
                if let Some(why) = why {
                    let st = StatusText {
                        severity: severity::WARNING,
                        text: Text50::from_text(why),
                    };
                    let mut b = [0u8; MAX_FRAME_LEN];
                    let n = encode(&st, *seq, VEHICLE, &mut b);
                    *seq = seq.wrapping_add(1);
                    let _ = write(class, &b[..n]).await;
                }
                r
            }
        }
    } else if save && !params::fits() {
        // Never claim a save that cannot happen.
        result::FAILED
    } else if c.command == CMD_MOTOR_TEST {
        motor_test(c, armed)
    } else if c.command == CMD_ESC_BEEP {
        #[allow(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            reason = "checked range"
        )]
        let tone = c.param1 as u8;
        if armed || !(1.0..=5.0).contains(&c.param1) {
            result::DENIED
        } else {
            motors::BEEP_TONE.store(tone, Ordering::Relaxed);
            motors::BEEP_LEFT.store(motors::beep_frames(), Ordering::Relaxed);
            result::ACCEPTED
        }
    } else if c.command == escid::CMD_ESC_IDENTIFY {
        #[allow(clippy::float_cmp, reason = "exact protocol value")]
        let all = c.param1 == 0.0;
        let now = u32::try_from(embassy_time::Instant::now().as_millis()).unwrap_or(u32::MAX);
        if all && escid::try_start(armed, now, MOTOR_COUNT.load(Ordering::Relaxed)).is_ok() {
            result::ACCEPTED
        } else {
            result::DENIED
        }
    } else if save {
        escid::SAVE_PENDING.store(true, Ordering::Relaxed);
        result::ACCEPTED
    } else {
        result::UNSUPPORTED
    };
    send_ack(c.command, r, class, seq).await;
    if r == result::ACCEPTED {
        if c.command == cmd::REQUEST_AUTOPILOT_CAPABILITIES
            || (c.command == cmd::REQUEST_MESSAGE && version_requested(c))
        {
            send_version(class, seq).await;
        } else if c.command == cmd::REQUEST_MESSAGE {
            send_metadata(class, seq).await;
        }
    }
    if save && !armed && params::fits() {
        // Across a reset: the next boot erases and writes sector 10
        // before the control loop and the watchdog start.
        embassy_time::Timer::after_millis(50).await;
        // Armed since the command arrived (RC switch): no reset in flight.
        if is_armed() {
            escid::SAVE_PENDING.store(false, Ordering::Relaxed);
            send_ack(c.command, result::DENIED, class, seq).await;
        } else {
            params::save(true);
            // Returned: nothing was saved, no reset is coming.
            escid::SAVE_PENDING.store(false, Ordering::Relaxed);
        }
    }
    if replug && r == result::ACCEPTED {
        // The cable pull, without a hand on the cable: the pull-up goes
        // away, the host sees the device leave, and two seconds later it
        // comes back and is enumerated again. The ACK below is written
        // while the host is gone, so a packet is waiting in the USB core
        // exactly as after a real pull with a battery in.
        embassy_time::Timer::after_millis(20).await;
        usb_attach(false);
        send_ack(c.command, result::ACCEPTED, class, seq).await;
        embassy_time::Timer::after_millis(2000).await;
        usb_attach(true);
    }
    if hang && !armed {
        // After the ACK is out, so the ground station sees it accepted.
        embassy_time::Timer::after_millis(20).await;
        if is_armed() {
            send_ack(c.command, result::DENIED, class, seq).await;
        } else {
            HANG_TEST.store(true, Ordering::Relaxed);
        }
    }
}

/// How long a ground station command waits for the core's verdict, ms: 20
/// control steps; the command is handed over in the next one.
pub(crate) const VERDICT_WAIT_MS: u64 = 20;

/// What the core's outputs show once it has carried out a command whose
/// `COMMAND_ACK` reflects its answer.
#[derive(Clone, Copy)]
pub(crate) enum Done {
    /// Armed (`true`) or disarmed.
    Armed(bool),
    /// In this mode (already being in it counts, as in PX4).
    Mode(FlightMode),
    /// A take-off: in AltHold (no position), Takeoff or Hold (with one),
    /// and the core refused nothing meanwhile (it may have been in AltHold
    /// already, on the ground).
    Takeoff,
    /// A thrust hop: still armed and the core refused nothing meanwhile
    /// (the hop's start is its own STATUSTEXT).
    Hop,
    /// A reposition or a change of altitude: in Hold and the core
    /// refused nothing meanwhile.
    Guided,
    /// A change of speed: in Mission or Hold and the core refused nothing
    /// meanwhile.
    Speed,
    /// Land: in Land (already in it counts), or, during a thrust hop
    /// (which Land ends without a mode change), still armed and nothing
    /// refused.
    Land,
}

impl Done {
    /// For arm, disarm, emergency stop and mode commands; `None` for the
    /// others (calibrations).
    const fn after(command: core_types::Command) -> Option<Self> {
        use core_types::Command;
        match command {
            Command::Arm => Some(Self::Armed(true)),
            Command::Disarm
            | Command::EmergencyStop { .. }
            | Command::SetMode(FlightMode::Disarmed) => Some(Self::Armed(false)),
            Command::SetMode(FlightMode::Land) => Some(Self::Land),
            Command::SetMode(m) => Some(Self::Mode(m)),
            Command::Land => Some(Self::Land),
            Command::Takeoff { .. } => Some(Self::Takeoff),
            Command::ThrustHop { .. } => Some(Self::Hop),
            Command::Reposition { .. } | Command::ChangeAltitude { .. } => Some(Self::Guided),
            Command::ChangeSpeed { .. } => Some(Self::Speed),
            _ => None,
        }
    }

    /// `refused`: the core refused a command or an arm since this one was
    /// handed over.
    fn seen(self, o: Option<&Outputs>, refused: bool) -> bool {
        match self {
            Self::Armed(a) => o.is_some_and(Outputs::is_armed) == a,
            // A take-off already at its height is in Hold by now.
            Self::Mode(FlightMode::Takeoff) => {
                !refused
                    && o.is_some_and(|o| matches!(o.mode, FlightMode::Takeoff | FlightMode::Hold))
            }
            Self::Mode(m) => o.is_some_and(|o| o.mode == m),
            Self::Guided => !refused && o.is_some_and(|o| o.mode == FlightMode::Hold),
            Self::Speed => {
                !refused
                    && o.is_some_and(|o| matches!(o.mode, FlightMode::Mission | FlightMode::Hold))
            }
            // With a position the take-off is the Takeoff mode's, in
            // Hold once at its height; without, AltHold's.
            Self::Takeoff => {
                !refused
                    && o.is_some_and(|o| {
                        matches!(
                            o.mode,
                            FlightMode::AltHold | FlightMode::Takeoff | FlightMode::Hold
                        )
                    })
            }
            Self::Hop => !refused && o.is_some_and(Outputs::is_armed),
            Self::Land => {
                o.is_some_and(|o| o.mode == FlightMode::Land || (!refused && o.is_armed()))
            }
        }
    }
}

/// Whether the core's latest outputs say armed (none yet: not armed).
pub(crate) fn is_armed() -> bool {
    OUTPUTS.latest().is_some_and(|o| o.is_armed())
}

/// `MAV_CMD_REQUEST_MESSAGE` for `COMPONENT_METADATA` (param1 397).
pub(crate) fn metadata_requested(c: &CommandLong) -> bool {
    #[allow(clippy::float_cmp, reason = "exact protocol value")]
    let asked = c.param1 == 397.0;
    asked
}

/// `MAV_CMD_REQUEST_MESSAGE` for `AUTOPILOT_VERSION` (param1 148).
pub(crate) fn version_requested(c: &CommandLong) -> bool {
    #[allow(clippy::float_cmp, reason = "exact protocol value")]
    let asked = c.param1 == 148.0;
    asked
}

/// `AUTOPILOT_VERSION`: the firmware's version, build hash and the MCU's
/// unique id (`version::message`).
pub(crate) async fn send_version(class: &mut Transport, seq: &mut u8) {
    let m = crate::version::message();
    let mut b = [0u8; MAX_FRAME_LEN];
    let n = encode(&m, *seq, VEHICLE, &mut b);
    *seq = seq.wrapping_add(1);
    let _ = write(class, &b[..n]).await;
}

/// `COMPONENT_METADATA`: the general metadata file of this image's board,
/// by URI and CRC-32 (written at build, ADR-0048 AO1).
pub(crate) async fn send_metadata(class: &mut Transport, seq: &mut u8) {
    let m = oxi_mavlink::ComponentMetadata {
        time_boot_ms: u32::try_from(embassy_time::Instant::now().as_millis()).unwrap_or(u32::MAX),
        file_crc: metadata::GENERAL_CRC,
        uri: oxi_mavlink::Text100::from_text(metadata::GENERAL_URI),
    };
    let mut b = [0u8; MAX_FRAME_LEN];
    let n = encode(&m, *seq, VEHICLE, &mut b);
    *seq = seq.wrapping_add(1);
    let _ = write(class, &b[..n]).await;
}

pub(crate) async fn send_ack(command: u16, r: u8, class: &mut Transport, seq: &mut u8) {
    let mut b = [0u8; MAX_FRAME_LEN];
    let n = encode(&CommandAck { command, result: r }, *seq, VEHICLE, &mut b);
    *seq = seq.wrapping_add(1);
    let _ = write(class, &b[..n]).await;
}

/// `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN` param1 value that enters the chip's
/// ROM loader (not a MAVLink value; refused while armed). The explicit
/// second command of ADR-0042 part 3: the ROM loader can overwrite
/// OxiBoot, so param1 3 ("stay in the bootloader") never goes there on a
/// board with a layout. For OxiBoot's first install and recovery.
pub(crate) const ROM_LOADER_PARAM1: f32 = 97.0;

/// `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN` param1 value for the bench
/// watchdog test (not a MAVLink value; refused while armed).
pub(crate) const HANG_TEST_PARAM1: f32 = 99.0;

/// `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN` param1 value for the bench USB
/// replug test: the board leaves the bus for two seconds and comes back
/// (not a MAVLink value; refused while armed).
pub(crate) const REPLUG_TEST_PARAM1: f32 = 98.0;

pub(crate) const fn core_reset(c: oxi_hal::ResetCause) -> ResetCause {
    match c {
        oxi_hal::ResetCause::PowerOn => ResetCause::PowerOn,
        oxi_hal::ResetCause::Pin => ResetCause::Pin,
        oxi_hal::ResetCause::Software => ResetCause::Software,
        oxi_hal::ResetCause::Watchdog => ResetCause::Watchdog,
        oxi_hal::ResetCause::Brownout => ResetCause::Brownout,
        oxi_hal::ResetCause::Unknown => ResetCause::Unknown,
    }
}
