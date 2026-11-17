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
//! On the wire every bit has the same period; a `1` is high for 14/20 of
//! it, a `0` for 7/20 (Betaflight's and INAV's ratio). Not the textbook
//! 3/4 and 3/8: BLHeli_S / Bluejay ESCs decide a bit by a fixed high-time
//! threshold (653 ns at DShot600), and a 3/8 zero (625 ns) sits one ESC
//! timer tick under it; on the GEPRC F405 such frames were rejected or
//! misread (`platform_embassy::dshot`). [`pulse_widths`] turns a frame into timer compare values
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
/// timer ticks; a `1` gets 14/20 of it, a `0` 7/20 (rounded), and the last
/// [`RESET_SLOTS`] entries are 0 (line low).
#[must_use]
pub fn pulse_widths(f: u16, period_ticks: u16) -> [u16; FRAME_BITS + RESET_SLOTS] {
    let p = u32::from(period_ticks);
    let narrow = u16::try_from((p * 7 + 10) / 20).unwrap_or(u16::MAX);
    let wide = u16::try_from((p * 14 + 10) / 20).unwrap_or(u16::MAX);
    let mut out = [0u16; FRAME_BITS + RESET_SLOTS];
    for (i, slot) in out.iter_mut().take(FRAME_BITS).enumerate() {
        *slot = if f & (0x8000 >> i) != 0 { wide } else { narrow };
    }
    out
}

/// What a disarmed output may get instead of "stop" (ADR-0015).
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Disarmed {
    /// Motor stop on every output.
    Stop,
    /// A beep (tone 1..=5) on every output; any other command is stop.
    Beep(Command),
    /// Spin direction: bit `k` set sends "reversed" to output `k`, clear
    /// sends "normal". Never turns a motor.
    Direction(u8),
    /// Motor test: `throttle` (`[0, 1]`) on one output, stop on the others.
    /// The platform enforces the test's limits (disarmed, time, link).
    Test {
        /// The output that spins.
        output: usize,
        /// Its throttle.
        throttle: f32,
    },
}

/// What may go to the ESCs this step: the single safety decision.
///
/// - Armed: each output with a motor gets its command `[0, 1]` as throttle
///   `48..=2047` (a non-finite command is the lowest throttle); an output
///   without a motor (`None`) gets stop. `disarmed` is ignored.
/// - Disarmed: stop on every output, except what `disarmed` allows: a beep,
///   the spin-direction commands, or one output's motor test.
///
/// `out` gets one encoded frame per output.
pub fn esc_frames(armed: bool, motors: &[Option<f32>], disarmed: Disarmed, out: &mut [u16]) {
    for (i, f) in out.iter_mut().enumerate() {
        *f = if armed {
            match motors.get(i).copied().flatten() {
                Some(m) => frame(throttle(m), false),
                None => frame(0, false),
            }
        } else {
            match disarmed {
                Disarmed::Beep(c) if (1..=5).contains(&(c as u16)) => command_frame(c),
                Disarmed::Direction(mask) => command_frame(if i < 8 && mask & (1 << i) != 0 {
                    Command::SpinDirectionReversed
                } else {
                    Command::SpinDirectionNormal
                }),
                Disarmed::Test {
                    output,
                    throttle: t,
                } if output == i => frame(throttle(t), false),
                _ => frame(0, false),
            }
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
        esc_frames(
            false,
            &[Some(1.0), Some(0.5), Some(f32::NAN), Some(2.0)],
            Disarmed::Stop,
            &mut out,
        );
        assert!(out.iter().all(|&f| value(f) == 0 && checksum_ok(f)));
    }

    #[test]
    fn a_beep_is_sent_only_while_disarmed() {
        let mut out = [0u16; 4];
        esc_frames(
            false,
            &[Some(0.0); 4],
            Disarmed::Beep(Command::Beep3),
            &mut out,
        );
        assert!(out.iter().all(|&f| value(f) == 3));
        esc_frames(
            true,
            &[Some(0.0); 4],
            Disarmed::Beep(Command::Beep3),
            &mut out,
        );
        assert!(out.iter().all(|&f| value(f) == MIN_THROTTLE));
    }

    #[test]
    fn the_disarmed_path_passes_beeps_but_no_other_command_as_a_beep() {
        let mut out = [0u16; 2];
        esc_frames(
            false,
            &[Some(0.0); 2],
            Disarmed::Beep(Command::SpinDirectionReversed),
            &mut out,
        );
        assert!(out.iter().all(|&f| value(f) == 0));
    }

    #[test]
    fn direction_commands_follow_the_mask_and_only_while_disarmed() {
        let mut out = [0u16; 4];
        esc_frames(
            false,
            &[Some(0.0); 4],
            Disarmed::Direction(0b0101),
            &mut out,
        );
        let v: [u16; 4] = core::array::from_fn(|i| value(out[i]));
        assert_eq!(v, [21, 20, 21, 20]);
        assert!(
            out.iter().all(|&f| f & 0x10 != 0),
            "commands ask for telemetry"
        );
        esc_frames(true, &[Some(0.0); 4], Disarmed::Direction(0b0101), &mut out);
        assert!(out.iter().all(|&f| value(f) == MIN_THROTTLE));
    }

    #[test]
    fn a_motor_test_spins_one_output_and_stops_the_others() {
        let mut out = [0u16; 4];
        let test = Disarmed::Test {
            output: 2,
            throttle: 0.5,
        };
        esc_frames(false, &[Some(0.0); 4], test, &mut out);
        assert_eq!(value(out[0]), 0);
        assert_eq!(value(out[1]), 0);
        assert!((1040..=1050).contains(&value(out[2])));
        assert_eq!(value(out[3]), 0);
        // A non-finite test throttle is the lowest throttle, never more.
        let nan = Disarmed::Test {
            output: 0,
            throttle: f32::NAN,
        };
        esc_frames(false, &[Some(0.0); 4], nan, &mut out);
        assert_eq!(value(out[0]), MIN_THROTTLE);
    }

    #[test]
    fn armed_commands_map_to_the_throttle_range_and_nan_is_lowest() {
        let mut out = [0u16; 5];
        let m = [Some(0.0), Some(1.0), Some(0.5), Some(f32::NAN), Some(-1.0)];
        esc_frames(true, &m, Disarmed::Stop, &mut out);
        assert_eq!(value(out[0]), MIN_THROTTLE);
        assert_eq!(value(out[1]), MAX_VALUE);
        assert!((1040..=1050).contains(&value(out[2])));
        assert_eq!(value(out[3]), MIN_THROTTLE);
        assert_eq!(value(out[4]), MIN_THROTTLE);
    }

    #[test]
    fn an_output_without_a_motor_is_stopped_even_when_armed() {
        let mut out = [0u16; 3];
        esc_frames(true, &[Some(0.4), None], Disarmed::Stop, &mut out);
        assert!(value(out[0]) > MIN_THROTTLE);
        assert_eq!(value(out[1]), 0);
        assert_eq!(value(out[2]), 0);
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
        assert_eq!((w[0], w[1], w[15]), (196, 98, 196));
        assert_eq!(&w[16..], &[0, 0]);
    }

    #[test]
    fn a_zero_stays_under_the_esc_threshold() {
        // BLHeli_S / Bluejay: a high under 653 ns is a 0 at DShot600. At
        // 168 MHz that is 109.7 ticks; a 0 must keep a clear margin.
        let w = pulse_widths(0x0000, 280);
        assert!(w[0] <= 100, "zero high {} ticks", w[0]);
        // And a 1 must stay well over it.
        let w = pulse_widths(0xFFFF, 280);
        assert!(w[0] >= 180, "one high {} ticks", w[0]);
    }

    #[test]
    fn analog_protocols_have_no_bit_rate() {
        assert_eq!(bit_rate(OutputProtocol::DShot600), Some(600_000));
        assert_eq!(bit_rate(OutputProtocol::OneShot125), None);
    }
}
