// SPDX-License-Identifier: GPL-3.0-or-later
//! DShot frame encoding.
//!
//! Written from the publicly documented DShot protocol; no third-party code
//! was used (clean room).
//!
//! A frame is 16 bits, sent MSB first: an 11-bit value, a telemetry
//! request bit and a 4-bit checksum (XOR of the three nibbles of the first
//! 12 bits). Bidirectional DShot inverts the checksum. Value `0` stops the
//! motor, `1..=47` are ESC commands, `48..=2047` throttle.
//!
//! On the wire every bit has the same period; a `1` is high for 3/4 of it,
//! a `0` for 3/8. [`pulse_widths`] turns a frame into timer compare values
//! for a DMA burst, which is all a timer-based [`PwmOut`] needs.
//!
//! [`PwmOut`]: oxi_hal::pwm::PwmOut

use oxi_hal::pwm::OutputProtocol;

/// Highest 11-bit value.
pub const MAX_VALUE: u16 = 2047;
/// Lowest throttle value; below it are commands.
pub const MIN_THROTTLE: u16 = 48;
/// Bits per frame.
pub const FRAME_BITS: usize = 16;
/// Idle (low) bit slots after a frame, so the ESC sees the frame end.
pub const RESET_SLOTS: usize = 2;

/// ESC commands (values `1..=47`, plus `0` = stop).
///
/// The ESC acts on a command only when it is repeated (at least 6 frames
/// for settings) while the motors are stopped; that sequencing belongs to
/// the platform's disarmed-only command path, never to the throttle path
/// ([`validate_raw`](oxi_hal::pwm::validate_raw) rejects `1..=47`).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u16)]
pub enum Command {
    /// Motor stop.
    MotorStop = 0,
    /// Beep, tone 1.
    Beep1 = 1,
    /// Beep, tone 2.
    Beep2 = 2,
    /// Beep, tone 3.
    Beep3 = 3,
    /// Beep, tone 4.
    Beep4 = 4,
    /// Beep, tone 5.
    Beep5 = 5,
    /// Request ESC information.
    EscInfo = 6,
    /// Spin direction 1.
    SpinDirection1 = 7,
    /// Spin direction 2.
    SpinDirection2 = 8,
    /// 3D mode off.
    Mode3dOff = 9,
    /// 3D mode on.
    Mode3dOn = 10,
    /// Save settings.
    SaveSettings = 12,
    /// Spin direction normal.
    SpinDirectionNormal = 20,
    /// Spin direction reversed.
    SpinDirectionReversed = 21,
}

/// Encodes `value` (masked to 11 bits) into a frame.
#[must_use]
pub const fn frame(value: u16, telemetry: bool) -> u16 {
    let v = ((value & MAX_VALUE) << 1) | telemetry as u16;
    let crc = (v ^ (v >> 4) ^ (v >> 8)) & 0x0F;
    (v << 4) | crc
}

/// Encodes a frame for bidirectional DShot (inverted checksum).
#[must_use]
pub const fn frame_bidirectional(value: u16, telemetry: bool) -> u16 {
    frame(value, telemetry) ^ 0x0F
}

/// Encodes an ESC command; commands are sent with the telemetry bit set.
#[must_use]
pub const fn command_frame(cmd: Command) -> u16 {
    frame(cmd as u16, true)
}

/// Whether the checksum of `f` is valid (normal, not bidirectional).
#[must_use]
pub const fn checksum_ok(f: u16) -> bool {
    frame(f >> 5, f & 0x10 != 0) == f
}

/// Bit rate in bits per second; `None` for analog protocols.
#[must_use]
pub const fn bit_rate(protocol: OutputProtocol) -> Option<u32> {
    match protocol {
        OutputProtocol::DShot150 => Some(150_000),
        OutputProtocol::DShot300 => Some(300_000),
        OutputProtocol::DShot600 => Some(600_000),
        _ => None,
    }
}

/// Timer compare values for one frame: `period_ticks` is the bit period in
/// timer ticks; a `1` gets 3/4 of it, a `0` 3/8 (rounded), and the last
/// [`RESET_SLOTS`] entries are 0 (line low).
#[must_use]
pub fn pulse_widths(f: u16, period_ticks: u16) -> [u16; FRAME_BITS + RESET_SLOTS] {
    let p = u32::from(period_ticks);
    let narrow = u16::try_from((p * 3 + 4) / 8).unwrap_or(u16::MAX);
    let wide = u16::try_from((p * 3 + 2) / 4).unwrap_or(u16::MAX);
    let mut out = [0u16; FRAME_BITS + RESET_SLOTS];
    for (i, slot) in out.iter_mut().take(FRAME_BITS).enumerate() {
        *slot = if f & (0x8000 >> i) != 0 { wide } else { narrow };
    }
    out
}

/// What may go to the ESCs this step: the single safety decision.
///
/// - Armed: each motor command `[0, 1]` becomes throttle `48..=2047`; a
///   non-finite command is the lowest throttle.
/// - Disarmed: `0` (motor stop) on every output, or a beep command when
///   one is requested. Only beeps (1..=5) are accepted here; any other
///   command is sent as stop. A beep is ignored while armed.
///
/// `out` gets one encoded frame per output; outputs without a motor
/// command get stop.
pub fn esc_frames(armed: bool, motors: &[f32], beep: Option<Command>, out: &mut [u16]) {
    let beep = beep.filter(|c| (1..=5).contains(&(*c as u16)));
    for (i, f) in out.iter_mut().enumerate() {
        *f = match (armed, beep) {
            (true, _) => frame(throttle(motors.get(i).copied().unwrap_or(0.0)), false),
            (false, Some(c)) => command_frame(c),
            (false, None) => frame(0, false),
        };
    }
}

/// Motor command `[0, 1]` to throttle `48..=2047`.
fn throttle(m: f32) -> u16 {
    let m = if m.is_finite() {
        m.clamp(0.0, 1.0)
    } else {
        0.0
    };
    let span = f32::from(MAX_VALUE - MIN_THROTTLE);
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "clamped to [0, span]"
    )]
    let v = (m * span) as u16;
    MIN_THROTTLE + v
}

#[cfg(test)]
mod tests {
    use super::*;

    fn value(f: u16) -> u16 {
        f >> 5
    }

    #[test]
    fn disarmed_never_sends_throttle_whatever_the_commands() {
        let mut out = [0u16; 4];
        esc_frames(false, &[1.0, 0.5, f32::NAN, 2.0], None, &mut out);
        assert!(out.iter().all(|&f| value(f) == 0 && checksum_ok(f)));
    }

    #[test]
    fn a_beep_is_sent_only_while_disarmed() {
        let mut out = [0u16; 4];
        esc_frames(false, &[0.0; 4], Some(Command::Beep3), &mut out);
        assert!(out.iter().all(|&f| value(f) == 3));
        esc_frames(true, &[0.0; 4], Some(Command::Beep3), &mut out);
        assert!(out.iter().all(|&f| value(f) == MIN_THROTTLE));
    }

    #[test]
    fn only_beeps_pass_the_disarmed_command_path() {
        let mut out = [0u16; 2];
        esc_frames(
            false,
            &[0.0; 2],
            Some(Command::SpinDirectionReversed),
            &mut out,
        );
        assert!(out.iter().all(|&f| value(f) == 0));
    }

    #[test]
    fn armed_commands_map_to_the_throttle_range_and_nan_is_lowest() {
        let mut out = [0u16; 5];
        esc_frames(true, &[0.0, 1.0, 0.5, f32::NAN, -1.0], None, &mut out);
        assert_eq!(value(out[0]), MIN_THROTTLE);
        assert_eq!(value(out[1]), MAX_VALUE);
        assert!((1040..=1050).contains(&value(out[2])));
        assert_eq!(value(out[3]), MIN_THROTTLE);
        assert_eq!(value(out[4]), MIN_THROTTLE);
    }

    #[test]
    fn an_output_without_a_motor_command_idles_when_armed() {
        let mut out = [0u16; 3];
        esc_frames(true, &[0.4], None, &mut out);
        assert_eq!(value(out[2]), MIN_THROTTLE);
    }

    #[test]
    fn frame_matches_a_hand_computed_value() {
        // 1046 = 0b100_0001_0110, telemetry 0 -> 12 bits 0x82C,
        // crc = 0x8 ^ 0x2 ^ 0xC = 0x6.
        assert_eq!(frame(1046, false), 0x82C6);
        assert!(checksum_ok(frame(1046, false)));
        assert!(!checksum_ok(frame(1046, false) ^ 0x0100));
    }

    #[test]
    fn bidirectional_frame_inverts_only_the_checksum() {
        let f = frame(1046, true);
        let b = frame_bidirectional(1046, true);
        assert_eq!(f & 0xFFF0, b & 0xFFF0);
        assert_eq!((f ^ b) & 0x0F, 0x0F);
    }

    #[test]
    fn value_is_masked_to_eleven_bits() {
        assert_eq!(frame(MAX_VALUE + 1, false), frame(0, false));
    }

    #[test]
    fn commands_set_the_telemetry_bit() {
        let f = command_frame(Command::SpinDirectionReversed);
        assert_eq!(f >> 5, 21);
        assert_ne!(f & 0x10, 0);
        assert!(checksum_ok(f));
        assert_eq!(command_frame(Command::MotorStop) >> 5, 0);
    }

    #[test]
    fn pulse_widths_follow_the_bits() {
        // DShot600 on a 168 MHz timer: 280 ticks per bit.
        let w = pulse_widths(0x8001, 280);
        assert_eq!((w[0], w[1], w[15]), (210, 105, 210));
        assert_eq!(&w[16..], &[0, 0]);
    }

    #[test]
    fn analog_protocols_have_no_bit_rate() {
        assert_eq!(bit_rate(OutputProtocol::DShot600), Some(600_000));
        assert_eq!(bit_rate(OutputProtocol::OneShot125), None);
    }
}
