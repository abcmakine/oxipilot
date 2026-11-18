// SPDX-License-Identifier: GPL-3.0-or-later
//! Bidirectional DShot (B11, ADR-0025): the ESC's reply on the motor wire.
//!
//! Written from the publicly documented protocol; no third-party code was
//! used (clean room).
//!
//! In bidirectional mode the frames go out inverted (the line idles high,
//! each bit starts with a falling edge) with an inverted checksum
//! ([`to_bidirectional`]). About 30 us after each frame the ESC drives the
//! same wire for 21 bits at 5/4 of the DShot bit rate (750 kbit/s at
//! DShot600): a start bit, then 20 bits in which a level change is a 1 and
//! no change a 0. The 20 bits are four 5-bit GCR codes, one per nibble of
//! a 16-bit word: a 12-bit value and a 4-bit checksum (the inverted XOR of
//! the three value nibbles, so all four XOR to `0xF`).
//!
//! The value is the eRPM period: a 3-bit exponent and a 9-bit mantissa,
//! `period_us = mantissa << exponent`, the time of one electrical
//! revolution in microseconds; `0xFFF` is a stopped motor. Extended DShot
//! telemetry (temperature, voltage, current, ...) reuses the 12 bits with
//! an even 4-bit type in place of a normalised exponent; such a frame is
//! recognised and returned as [`Reply::Telemetry`] but not interpreted.
//!
//! The platform samples the pin's port input register at
//! [`SAMPLES_PER_BIT`] samples per reply bit ([`sample_period_ticks`]),
//! [`CAPTURE_SAMPLES`] samples a frame, and hands the buffer to
//! [`decode_reply`] outside the control interrupt.

/// Samples per reply bit: run lengths round to whole bits, so a run one
/// sample long or short still decodes, and a one-sample spike is too short
/// to be a bit.
pub const SAMPLES_PER_BIT: u32 = 4;
/// Bits of a reply, start bit included.
pub const REPLY_BITS: u32 = 21;
/// Samples taken after a frame: 64 reply bits, 85 us at DShot600 (the
/// reply starts about 30 us after the frame and lasts 28 us).
pub const CAPTURE_SAMPLES: usize = 256;

/// The 12-bit value of a stopped motor.
pub const STOPPED: u16 = 0xFFF;

/// Turns frames from [`super::dshot::esc_frames`] into bidirectional ones:
/// the checksum nibble inverted, the 12 bits before it unchanged (commands
/// included: the ESC checks the inverted sum on every frame).
pub fn to_bidirectional(frames: &mut [u16]) {
    for f in frames {
        *f ^= 0x0F;
    }
}

/// Sample timer period in timer ticks for a DShot `bit_rate` (bit/s): the
/// reply runs at 5/4 of it and is sampled [`SAMPLES_PER_BIT`] times a bit,
/// so the sample rate is 5 times the bit rate (3 MHz at DShot600). `None`
/// when the timer cannot make it (fewer than 8 ticks, or more than 16 bits)
/// or the rate does not divide the timer clock exactly: a fractional
/// period would drift a whole sample over a reply.
#[must_use]
pub const fn sample_period_ticks(timer_hz: u32, bit_rate: u32) -> Option<u32> {
    let rate = bit_rate.saturating_mul(5);
    if rate == 0 || !timer_hz.is_multiple_of(rate) {
        return None;
    }
    let t = timer_hz / rate;
    if t < 8 || t > 65_536 { None } else { Some(t) }
}

/// A decoded reply.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Reply {
    /// Motor speed: µs per electrical revolution (`period_us >=`
    /// [`core_types::ESC_PERIOD_STOPPED_US`]: stopped).
    Erpm {
        /// `mantissa << exponent`.
        period_us: u16,
    },
    /// An extended telemetry frame: its type (even, `0x2..=0xE`) and its
    /// 8-bit value, not interpreted here.
    Telemetry {
        /// The frame type nibble.
        kind: u8,
        /// The value byte.
        value: u8,
    },
}

/// Why a capture gave no reply.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ReplyError {
    /// The line never went low: no reply (an ESC without bidirectional
    /// DShot, or not powered).
    NoReply,
    /// A level shorter than half a bit: a glitch.
    Glitch,
    /// More than 21 bits, or a line still low after the 21st.
    Framing,
    /// The capture ended inside the reply.
    Truncated,
    /// A 5-bit group that is not a GCR code.
    BadCode,
    /// The nibbles do not sum to `0xF`.
    Checksum,
}

/// GCR code of each nibble (4b/5b: no code has more than two zeros in a
/// row, so the transition coding keeps edges coming).
const GCR: [u8; 16] = [
    0x19, 0x1B, 0x12, 0x13, 0x1D, 0x15, 0x16, 0x17, 0x1A, 0x09, 0x0A, 0x0B, 0x1E, 0x0D, 0x0E, 0x0F,
];

/// The nibble of a 5-bit GCR code, `None` for a code outside the table.
#[must_use]
pub fn gcr_nibble(code: u8) -> Option<u8> {
    #[allow(clippy::cast_possible_truncation, reason = "index of a 16-entry table")]
    GCR.iter().position(|&c| c == code).map(|n| n as u8)
}

/// The 16-bit word (value and checksum) of a 20-bit GCR group, most
/// significant nibble first.
///
/// # Errors
/// [`ReplyError::BadCode`] for a group outside the table.
pub fn gcr_decode(gcr: u32) -> Result<u16, ReplyError> {
    let mut v = 0u16;
    for k in (0..4).rev() {
        #[allow(clippy::cast_possible_truncation, reason = "masked to 5 bits")]
        let code = ((gcr >> (5 * k)) & 0x1F) as u8;
        v = (v << 4) | u16::from(gcr_nibble(code).ok_or(ReplyError::BadCode)?);
    }
    Ok(v)
}

/// Whether a reply word's four nibbles XOR to `0xF` (the inverted sum).
#[must_use]
pub const fn reply_checksum_ok(word: u16) -> bool {
    (word ^ (word >> 4) ^ (word >> 8) ^ (word >> 12)) & 0xF == 0xF
}

/// The reply of a 12-bit value: eRPM or extended telemetry.
#[must_use]
pub const fn classify(value: u16) -> Reply {
    let value = value & 0xFFF;
    let top = value >> 8;
    if top & 1 == 0 && top != 0 {
        // An even, non-zero top nibble cannot be a normalised eRPM value
        // (a non-zero exponent always comes with the mantissa's top bit).
        #[allow(clippy::cast_possible_truncation, reason = "masked")]
        return Reply::Telemetry {
            kind: top as u8,
            value: (value & 0xFF) as u8,
        };
    }
    Reply::Erpm {
        period_us: (value & 0x1FF) << (value >> 9),
    }
}

/// Decodes the reply on bit `bit` (0..=15) of a port's input samples,
/// [`SAMPLES_PER_BIT`] a reply bit, from the end of the frame on.
///
/// The line is high when idle; the reply starts at the first low sample.
/// Each run of equal samples is rounded to whole bits (a run one sample
/// long or short still counts right); a run under half a bit is a glitch.
/// The run that ends the reply merges with the idle line when the last
/// bit is high.
///
/// # Errors
/// See [`ReplyError`].
pub fn decode_reply(samples: &[u16], bit: u8) -> Result<Reply, ReplyError> {
    let mask = 1u16 << (bit & 15);
    let spb = SAMPLES_PER_BIT as usize;
    let start = samples
        .iter()
        .position(|&s| s & mask == 0)
        .ok_or(ReplyError::NoReply)?;
    let mut level = false;
    let mut run = 0usize;
    let mut bits = 0u32;
    // One bit per reply bit: 1 where a run starts (a level change).
    let mut value = 0u32;
    for &s in samples.get(start..).unwrap_or(&[]) {
        let high = s & mask != 0;
        if high == level {
            run += 1;
            // A high run longer than what is left of the reply is its end
            // merged with the idle line: stop before any later noise.
            let left = (REPLY_BITS - bits) as usize;
            if level && run > left * spb + spb / 2 {
                break;
            }
            continue;
        }
        let b = (run + spb / 2) / spb;
        if b == 0 {
            return Err(ReplyError::Glitch);
        }
        #[allow(
            clippy::cast_possible_truncation,
            reason = "bounded by the sample count"
        )]
        let b = b as u32;
        bits += b;
        if bits > REPLY_BITS {
            return Err(ReplyError::Framing);
        }
        value = (value << b) | (1 << (b - 1));
        level = high;
        run = 1;
        if bits == REPLY_BITS {
            // The line must now be back at idle.
            if !level {
                return Err(ReplyError::Framing);
            }
            break;
        }
    }
    if bits < REPLY_BITS {
        let left = REPLY_BITS - bits;
        // The last run must be high (it merges with the idle line) and at
        // least as long as the bits it stands for.
        if !level || run + spb / 2 < left as usize * spb {
            return Err(ReplyError::Truncated);
        }
        value = (value << left) | (1 << (left - 1));
    }
    let word = gcr_decode(value & 0xF_FFFF)?;
    if !reply_checksum_ok(word) {
        return Err(ReplyError::Checksum);
    }
    Ok(classify(word >> 4))
}

#[cfg(test)]
mod tests {
    extern crate std;
    use std::vec::Vec;

    use super::*;
    use crate::esc::dshot::{Disarmed, esc_frames, frame, frame_bidirectional};

    /// The 12-bit value of a period, as an ESC encodes it (normalised).
    fn value_of_period(p: u32) -> u16 {
        let mut e = 0u32;
        let mut m = p;
        while m > 0x1FF {
            m >>= 1;
            e += 1;
        }
        u16::try_from((e << 9) | m).unwrap()
    }

    /// The 21 line levels (true = high) of a reply carrying `value`, with
    /// the checksum the ESC sends (`bad_crc` flips it).
    fn levels(value: u16, bad_crc: bool) -> Vec<bool> {
        let v = value & 0xFFF;
        let mut crc = !(v ^ (v >> 4) ^ (v >> 8)) & 0xF;
        if bad_crc {
            crc ^= 1;
        }
        let word = (v << 4) | crc;
        let mut gcr = 0u32;
        for k in (0..4).rev() {
            gcr = (gcr << 5) | u32::from(GCR[usize::from((word >> (4 * k)) & 0xF)]);
        }
        let mut l = Vec::new();
        let mut level = false; // start bit: low
        l.push(level);
        for k in (0..20).rev() {
            if gcr & (1 << k) != 0 {
                level = !level;
            }
            l.push(level);
        }
        l
    }

    /// Port samples: `delay` idle samples, the reply at
    /// [`SAMPLES_PER_BIT`] samples a bit with each bit's length changed by
    /// `jitter(k)` samples, then idle up to [`CAPTURE_SAMPLES`]. The pin is
    /// bit 3; the other bits of the port toggle as noise.
    fn waveform(levels: &[bool], delay: usize, jitter: impl Fn(usize) -> i32) -> Vec<u16> {
        let mut s = Vec::new();
        let pin = 1u16 << 3;
        let other = |i: usize| if i.is_multiple_of(3) { 0x0101 } else { 0x8000 };
        for i in 0..delay {
            s.push(pin | other(i));
        }
        for (k, &l) in levels.iter().enumerate() {
            let n = usize::try_from(i32::try_from(SAMPLES_PER_BIT).unwrap() + jitter(k)).unwrap();
            for _ in 0..n {
                let i = s.len();
                s.push(if l { pin } else { 0 } | other(i));
            }
        }
        while s.len() < CAPTURE_SAMPLES {
            let i = s.len();
            s.push(pin | other(i));
        }
        s.truncate(CAPTURE_SAMPLES);
        s
    }

    fn decode(s: &[u16]) -> Result<Reply, ReplyError> {
        decode_reply(s, 3)
    }

    #[test]
    fn a_clean_reply_decodes_to_its_period() {
        for p in [1000u32, 214, 65408, 3, 20_000] {
            let v = value_of_period(p);
            let s = waveform(&levels(v, false), 90, |_| 0);
            let Ok(Reply::Erpm { period_us }) = decode(&s) else {
                panic!("period {p}: {:?}", decode(&s));
            };
            // The mantissa keeps 9 bits: the period comes back to within
            // its last kept bit.
            let got = u32::from(period_us);
            assert!(got <= p && p - got < (p >> 8).max(1), "{p}: {got}");
        }
    }

    #[test]
    fn a_stopped_motor_reads_as_the_largest_period() {
        let s = waveform(&levels(STOPPED, false), 40, |_| 0);
        assert_eq!(
            decode(&s),
            Ok(Reply::Erpm {
                period_us: core_types::ESC_PERIOD_STOPPED_US
            })
        );
        assert_eq!(
            core_types::erpm_of_period(core_types::ESC_PERIOD_STOPPED_US),
            Some(0)
        );
    }

    #[test]
    fn one_sample_of_jitter_on_any_bit_still_decodes() {
        let v = value_of_period(1234);
        let want = decode(&waveform(&levels(v, false), 60, |_| 0));
        assert!(want.is_ok());
        for k in 0..21 {
            for j in [-1, 1] {
                let s = waveform(&levels(v, false), 60, |i| if i == k { j } else { 0 });
                assert_eq!(decode(&s), want, "bit {k} jitter {j}");
            }
        }
        // Alternating early and late edges over the whole reply.
        let s = waveform(&levels(v, false), 60, |i| if i % 2 == 0 { 1 } else { -1 });
        assert_eq!(decode(&s), want);
    }

    #[test]
    fn a_one_sample_spike_is_rejected_not_read_as_a_bit() {
        let v = value_of_period(1234);
        let mut s = waveform(&levels(v, false), 60, |_| 0);
        // Inside a run of the reply (bit 0 is the start bit, low for at
        // least one bit): flip one sample in the middle of a long run.
        let l = levels(v, false);
        let k = (1..21).find(|&k| l[k] == l[k - 1]).unwrap();
        let i = 60 + k * 4;
        s[i] ^= 1 << 3;
        assert_eq!(decode(&s), Err(ReplyError::Glitch));
    }

    #[test]
    fn noise_on_the_other_pins_of_the_port_does_not_matter() {
        // `waveform` toggles other bits of the port all along.
        let v = value_of_period(500);
        let s = waveform(&levels(v, false), 100, |_| 0);
        assert_eq!(decode(&s), Ok(Reply::Erpm { period_us: 500 }));
    }

    #[test]
    fn a_line_that_stays_high_is_no_reply() {
        let s = std::vec![0xFFFFu16; CAPTURE_SAMPLES];
        assert_eq!(decode(&s), Err(ReplyError::NoReply));
        assert_eq!(decode(&[]), Err(ReplyError::NoReply));
    }

    #[test]
    fn a_reply_cut_off_by_the_end_of_the_capture_is_truncated() {
        let v = value_of_period(1234);
        let s = waveform(&levels(v, false), 0, |_| 0);
        // Cut inside the reply, at a low level and at a high one.
        for cut in [30, 41, 50, 70] {
            let r = decode(&s[..cut]);
            assert!(matches!(r, Err(ReplyError::Truncated)), "cut {cut}: {r:?}");
        }
    }

    #[test]
    fn a_wrong_checksum_is_rejected() {
        let v = value_of_period(1234);
        let s = waveform(&levels(v, true), 50, |_| 0);
        assert_eq!(decode(&s), Err(ReplyError::Checksum));
    }

    #[test]
    fn a_line_held_low_is_a_framing_error_or_truncated() {
        let mut s = std::vec![1u16 << 3; 20];
        s.extend(std::iter::repeat_n(0u16, 200));
        let r = decode(&s);
        assert!(
            matches!(r, Err(ReplyError::Framing | ReplyError::Truncated)),
            "{r:?}"
        );
    }

    #[test]
    fn a_group_outside_the_gcr_table_is_rejected() {
        // 0x00 is no GCR code.
        assert_eq!(gcr_decode(0), Err(ReplyError::BadCode));
        for n in 0..16u8 {
            assert_eq!(gcr_nibble(GCR[usize::from(n)]), Some(n));
        }
    }

    #[test]
    fn extended_telemetry_is_told_apart_from_erpm() {
        // Type 0x2 (temperature), value 45.
        assert_eq!(
            classify(0x22D),
            Reply::Telemetry {
                kind: 2,
                value: 0x2D
            }
        );
        // Exponent 0: any mantissa is eRPM.
        assert_eq!(classify(0x0FF), Reply::Erpm { period_us: 0xFF });
        // A normalised eRPM value (odd top nibble).
        assert_eq!(
            classify(0x3FF),
            Reply::Erpm {
                period_us: 0x1FF << 1
            }
        );
        let s = waveform(&levels(0x4C8, false), 70, |_| 0);
        assert_eq!(
            decode(&s),
            Ok(Reply::Telemetry {
                kind: 4,
                value: 0xC8
            })
        );
    }

    #[test]
    fn bidirectional_frames_carry_the_inverted_checksum() {
        let mut out = [0u16; 4];
        esc_frames(true, &[Some(0.5); 4], Disarmed::Stop, &mut out);
        let plain = out;
        to_bidirectional(&mut out);
        for (b, p) in out.iter().zip(plain) {
            assert_eq!(*b, frame_bidirectional(p >> 5, p & 0x10 != 0));
            assert_eq!(b & 0xFFF0, p & 0xFFF0);
        }
        // Commands too (a beep, while disarmed).
        let mut c = [0u16; 1];
        esc_frames(
            false,
            &[None],
            Disarmed::Beep(crate::esc::dshot::Command::Beep1),
            &mut c,
        );
        to_bidirectional(&mut c);
        assert_eq!(c[0], frame(1, true) ^ 0x0F);
    }

    #[test]
    fn the_sample_timer_divides_exactly_or_not_at_all() {
        // 168 MHz timer: 56 ticks at DShot600, 112 at 300, 224 at 150.
        assert_eq!(sample_period_ticks(168_000_000, 600_000), Some(56));
        assert_eq!(sample_period_ticks(168_000_000, 300_000), Some(112));
        assert_eq!(sample_period_ticks(168_000_000, 150_000), Some(224));
        // 3 MHz does not divide 100 MHz.
        assert_eq!(sample_period_ticks(100_000_000, 600_000), None);
        assert_eq!(sample_period_ticks(168_000_000, 0), None);
        // Too few ticks to be a timer period worth having.
        assert_eq!(sample_period_ticks(15_000_000, 600_000), None);
    }
}
