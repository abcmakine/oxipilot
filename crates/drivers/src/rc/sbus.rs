// SPDX-License-Identifier: GPL-3.0-or-later
//! SBUS receiver protocol.
//!
//! Written from the publicly documented frame layout; no third-party code
//! was used (clean room). The UART (100 kbaud, 8E2, inverted) is the
//! platform's job.
//!
//! Frame, 25 bytes: `0x0F`, 22 bytes of 16 x 11-bit channels (LSB first),
//! a flag byte (bit 0 = ch17, bit 1 = ch18, bit 2 = frame lost, bit 3 =
//! failsafe) and an end byte (`0x00`, or `0x04/0x14/0x24/0x34` on SBUS2).
//! A frame with a wrong end byte is rejected and the parser resynchronises
//! on the next `0x0F` inside it.

use core_types::{LinkQuality, RcInput, SensorId, Timestamp};

use crate::rc::{Rc, ticks_to_us, unpack_11bit};

/// Frame start byte.
pub const HEADER: u8 = 0x0F;
/// Frame length.
pub const FRAME_LEN: usize = 25;
/// Channel count delivered (16 proportional + 2 digital).
pub const CHANNELS: u8 = 18;

const FLAG_CH17: u8 = 0x01;
const FLAG_CH18: u8 = 0x02;
const FLAG_FRAME_LOST: u8 = 0x04;
const FLAG_FAILSAFE: u8 = 0x08;
/// Digital channel values, µs.
const DIGITAL_LOW_US: u16 = 988;
const DIGITAL_HIGH_US: u16 = 2012;

fn valid_end(b: u8) -> bool {
    matches!(b, 0x00 | 0x04 | 0x14 | 0x24 | 0x34)
}

/// SBUS stream driver.
pub struct Driver {
    buf: [u8; FRAME_LEN],
    len: usize,
    lost_frames: u16,
}

impl Driver {
    /// Creates the parser. SBUS carries no sensor id; `_sensor` keeps the
    /// constructor uniform across stream drivers.
    #[must_use]
    pub fn new(_sensor: SensorId) -> Self {
        Self {
            buf: [0; FRAME_LEN],
            len: 0,
            lost_frames: 0,
        }
    }

    fn decode(&mut self, t: Timestamp) -> RcInput {
        let mut data = [0u8; 22];
        data.copy_from_slice(&self.buf[1..23]);
        let flags = self.buf[23];
        if flags & FLAG_FRAME_LOST != 0 {
            self.lost_frames = self.lost_frames.saturating_add(1);
        }
        let mut rc = RcInput {
            t,
            channel_count: CHANNELS,
            link: LinkQuality {
                rssi_dbm: None,
                lq_percent: None,
                failsafe: flags & FLAG_FAILSAFE != 0,
                lost_frames: self.lost_frames,
            },
            ..RcInput::default()
        };
        for (out, raw) in rc.channels.iter_mut().zip(unpack_11bit(&data)) {
            *out = ticks_to_us(raw);
        }
        let digital = |bit: u8| {
            if flags & bit != 0 {
                DIGITAL_HIGH_US
            } else {
                DIGITAL_LOW_US
            }
        };
        rc.channels[16] = digital(FLAG_CH17);
        rc.channels[17] = digital(FLAG_CH18);
        rc
    }

    /// Drops bytes up to the next header after position 0.
    fn resync(&mut self) {
        let next = self.buf[1..self.len].iter().position(|&b| b == HEADER);
        match next {
            Some(i) => {
                self.buf.copy_within(i + 1..self.len, 0);
                self.len -= i + 1;
            }
            None => self.len = 0,
        }
    }
}

impl Rc for Driver {
    fn push(&mut self, byte: u8, t: Timestamp) -> Option<RcInput> {
        if self.len == 0 && byte != HEADER {
            return None;
        }
        self.buf[self.len] = byte;
        self.len += 1;
        if self.len < FRAME_LEN {
            return None;
        }
        if valid_end(self.buf[FRAME_LEN - 1]) {
            self.len = 0;
            return Some(self.decode(t));
        }
        self.resync();
        None
    }

    fn idle(&mut self) {
        self.len = 0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rc::pack_11bit as pack;

    fn frame(ch: &[u16; 16], flags: u8, end: u8) -> [u8; FRAME_LEN] {
        let mut f = [0u8; FRAME_LEN];
        f[0] = HEADER;
        f[1..23].copy_from_slice(&pack(ch));
        f[23] = flags;
        f[24] = end;
        f
    }

    fn feed(d: &mut Driver, bytes: &[u8]) -> Vec<RcInput> {
        bytes
            .iter()
            .filter_map(|&b| d.push(b, Timestamp::from_micros(3)))
            .collect()
    }

    const STICKS: [u16; 16] = [
        172, 992, 1811, 992, 172, 1811, 992, 992, 992, 992, 992, 992, 992, 992, 992, 2047,
    ];

    #[test]
    fn channels_are_delivered_in_microseconds() {
        let mut d = Driver::new(SensorId(0));
        let rc = feed(&mut d, &frame(&STICKS, FLAG_CH17, 0x00));
        assert_eq!(rc.len(), 1);
        let rc = rc[0];
        assert_eq!(rc.channel_count, 18);
        assert_eq!(&rc.channels[..4], &[988, 1500, 2012, 1500]);
        assert_eq!(rc.channels[15], 2159);
        assert_eq!((rc.channels[16], rc.channels[17]), (2012, 988));
        assert!(!rc.link.failsafe);
        assert_eq!(rc.link.rssi_dbm, None);
        assert_eq!(rc.t, Timestamp::from_micros(3));
    }

    #[test]
    fn failsafe_and_lost_frames_are_reported() {
        let mut d = Driver::new(SensorId(0));
        let _ = feed(&mut d, &frame(&STICKS, FLAG_FRAME_LOST, 0x00));
        let rc = feed(
            &mut d,
            &frame(&STICKS, FLAG_FRAME_LOST | FLAG_FAILSAFE, 0x24),
        )[0];
        assert!(rc.link.failsafe);
        assert_eq!(rc.link.lost_frames, 2);
    }

    #[test]
    fn wrong_end_byte_resyncs_on_the_next_header() {
        let mut d = Driver::new(SensorId(0));
        // Garbage, then a frame whose end byte is wrong, then a good frame.
        let mut stream = vec![0x55, 0x0F, 0x01];
        stream.extend_from_slice(&frame(&STICKS, 0, 0x99));
        stream.extend_from_slice(&frame(&STICKS, 0, 0x00));
        let rc = feed(&mut d, &stream);
        assert_eq!(rc.last().map(|r| r.channels[2]), Some(2012));
    }

    #[test]
    fn idle_line_drops_a_partial_frame() {
        let mut d = Driver::new(SensorId(0));
        let f = frame(&STICKS, 0, 0x00);
        let _ = feed(&mut d, &f[..10]);
        d.idle();
        assert_eq!(feed(&mut d, &f).len(), 1);
    }
}
