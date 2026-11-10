// SPDX-License-Identifier: GPL-3.0-or-later
//! CRSF receiver protocol (Crossfire / ExpressLRS), receive side.
//!
//! Written from the publicly documented CRSF frame format; no third-party
//! code was used (clean room). UART: 420 kbaud 8N1 (platform).
//!
//! Frame: `addr len type payload crc`, where `len` counts `type + payload +
//! crc` and `crc` is CRC-8 (polynomial 0xD5) over `type + payload`.
//! Handled types: `RC_CHANNELS_PACKED` (0x16, 16 x 11-bit channels) and
//! `LINK_STATISTICS` (0x14), which is kept and attached to the following
//! channel frames. Telemetry towards the transmitter is not implemented.

use core_types::{LinkQuality, RcInput, SensorId, Timestamp};

use crate::rc::{Rc, ticks_to_us, unpack_11bit};

/// Address of a flight controller (receivers send to it).
pub const ADDR_FLIGHT_CONTROLLER: u8 = 0xC8;
/// Address of a transmitter module (seen on some receivers' output).
pub const ADDR_TRANSMITTER: u8 = 0xEE;
/// `LINK_STATISTICS`.
pub const TYPE_LINK_STATISTICS: u8 = 0x14;
/// `RC_CHANNELS_PACKED`.
pub const TYPE_RC_CHANNELS: u8 = 0x16;
/// Largest frame (`addr + len + 62`).
pub const MAX_FRAME: usize = 64;
/// Channel count delivered.
pub const CHANNELS: u8 = 16;

/// CRC-8, polynomial 0xD5 (DVB-S2), initial value 0.
#[must_use]
pub fn crc8(bytes: &[u8]) -> u8 {
    let mut crc = 0u8;
    for &b in bytes {
        crc ^= b;
        for _ in 0..8 {
            crc = if crc & 0x80 != 0 {
                (crc << 1) ^ 0xD5
            } else {
                crc << 1
            };
        }
    }
    crc
}

/// CRSF stream driver.
pub struct Driver {
    buf: [u8; MAX_FRAME],
    len: usize,
    link: LinkQuality,
}

impl Driver {
    /// Creates the parser. `_sensor` keeps the constructor uniform across
    /// stream drivers.
    #[must_use]
    pub fn new(_sensor: SensorId) -> Self {
        Self {
            buf: [0; MAX_FRAME],
            len: 0,
            link: LinkQuality::default(),
        }
    }

    /// Latest link statistics.
    #[must_use]
    pub fn link(&self) -> LinkQuality {
        self.link
    }

    fn frame(&mut self, t: Timestamp) -> Option<RcInput> {
        let n = self.len;
        self.len = 0;
        let body = &self.buf[2..n - 1];
        if crc8(body) != self.buf[n - 1] {
            self.link.lost_frames = self.link.lost_frames.saturating_add(1);
            return None;
        }
        let (kind, payload) = (body[0], &body[1..]);
        match (kind, payload.len()) {
            (TYPE_RC_CHANNELS, 22) => {
                let mut data = [0u8; 22];
                data.copy_from_slice(payload);
                let mut rc = RcInput {
                    t,
                    channel_count: CHANNELS,
                    link: self.link,
                    ..RcInput::default()
                };
                for (out, raw) in rc.channels.iter_mut().zip(unpack_11bit(&data)) {
                    *out = ticks_to_us(raw);
                }
                Some(rc)
            }
            (TYPE_LINK_STATISTICS, 10) => {
                // uplink RSSI ant. 1, ant. 2 (dBm, sign dropped), uplink LQ %,
                // SNR, active antenna, ...
                let rssi = if payload[4] == 0 {
                    payload[0]
                } else {
                    payload[1]
                };
                let lq = payload[2];
                self.link.rssi_dbm = Some(-i16::from(rssi));
                self.link.lq_percent = Some(lq.min(100));
                self.link.failsafe = lq == 0;
                None
            }
            _ => None,
        }
    }
}

impl Rc for Driver {
    fn push(&mut self, byte: u8, t: Timestamp) -> Option<RcInput> {
        match self.len {
            0 => {
                if byte == ADDR_FLIGHT_CONTROLLER || byte == ADDR_TRANSMITTER {
                    self.buf[0] = byte;
                    self.len = 1;
                }
                None
            }
            1 => {
                // type + crc at least; whole frame must fit.
                if (2..=62).contains(&byte) {
                    self.buf[1] = byte;
                    self.len = 2;
                } else {
                    self.len = 0;
                }
                None
            }
            n => {
                self.buf[n] = byte;
                self.len = n + 1;
                if self.len == usize::from(self.buf[1]) + 2 {
                    self.frame(t)
                } else {
                    None
                }
            }
        }
    }

    fn idle(&mut self) {
        self.len = 0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rc::pack_11bit as pack;

    fn frame(kind: u8, payload: &[u8]) -> Vec<u8> {
        let mut body = vec![kind];
        body.extend_from_slice(payload);
        let mut f = vec![
            ADDR_FLIGHT_CONTROLLER,
            u8::try_from(body.len() + 1).unwrap(),
        ];
        f.extend_from_slice(&body);
        f.push(crc8(&body));
        f
    }

    fn channels(v: u16) -> Vec<u8> {
        let mut ch = [992u16; 16];
        ch[0] = v;
        frame(TYPE_RC_CHANNELS, &pack(&ch))
    }

    fn feed(d: &mut Driver, bytes: &[u8]) -> Vec<RcInput> {
        bytes
            .iter()
            .filter_map(|&b| d.push(b, Timestamp::from_micros(8)))
            .collect()
    }

    #[test]
    fn crc8_matches_a_hand_computed_value() {
        assert_eq!(crc8(&[]), 0x00);
        assert_eq!(crc8(&[0x01]), 0xD5);
        // Catalogue check value of CRC-8/DVB-S2.
        assert_eq!(crc8(b"123456789"), 0xBC);
    }

    #[test]
    fn channel_frame_is_decoded_in_microseconds() {
        let mut d = Driver::new(SensorId(0));
        let rc = feed(&mut d, &channels(172));
        assert_eq!(rc.len(), 1);
        assert_eq!(rc[0].channel_count, 16);
        assert_eq!(&rc[0].channels[..2], &[988, 1500]);
        assert_eq!(rc[0].link.lq_percent, None);
    }

    #[test]
    fn link_statistics_ride_on_the_next_channel_frames() {
        let mut d = Driver::new(SensorId(0));
        // rssi1 = 70, rssi2 = 90, LQ 95 %, SNR, antenna 1 active.
        let stats = frame(TYPE_LINK_STATISTICS, &[70, 90, 95, 10, 1, 4, 3, 80, 100, 9]);
        let mut stream = stats.clone();
        stream.extend_from_slice(&channels(1811));
        let rc = feed(&mut d, &stream)[0];
        assert_eq!(rc.link.rssi_dbm, Some(-90));
        assert_eq!(rc.link.lq_percent, Some(95));
        assert!(!rc.link.failsafe);
        assert_eq!(rc.channels[0], 2012);

        let lost = frame(TYPE_LINK_STATISTICS, &[70, 90, 0, 0, 0, 4, 3, 80, 0, 0]);
        let _ = feed(&mut d, &lost);
        assert!(d.link().failsafe);
    }

    #[test]
    fn bad_crc_is_counted_and_the_stream_recovers() {
        let mut d = Driver::new(SensorId(0));
        let mut bad = channels(172);
        let last = bad.len() - 1;
        bad[last] ^= 0xFF;
        let mut stream = vec![0x00, 0x13];
        stream.extend_from_slice(&bad);
        stream.extend_from_slice(&channels(1811));
        let rc = feed(&mut d, &stream);
        assert_eq!(rc.len(), 1);
        assert_eq!(rc[0].channels[0], 2012);
        assert_eq!(d.link().lost_frames, 1);
    }

    #[test]
    fn impossible_length_is_rejected() {
        let mut d = Driver::new(SensorId(0));
        assert_eq!(feed(&mut d, &[ADDR_FLIGHT_CONTROLLER, 0xFF]).len(), 0);
        assert_eq!(feed(&mut d, &channels(172)).len(), 1);
    }
}
