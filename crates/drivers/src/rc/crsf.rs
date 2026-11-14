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
//!
//! Extended frames (`type >= 0x28`: `type dest origin payload`) are used
//! for `DEVICE_PING` (0x28) / `DEVICE_INFO` (0x29): the flight controller
//! pings the receiver and the receiver answers with its name and version.
//! That works without a bound transmitter, so it proves the wiring and the
//! UART settings in both directions on the bench.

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
/// Extended frame: "who is there".
pub const TYPE_DEVICE_PING: u8 = 0x28;
/// Extended frame: device name, serial, versions.
pub const TYPE_DEVICE_INFO: u8 = 0x29;
/// Address of a CRSF receiver.
pub const ADDR_RECEIVER: u8 = 0xEC;
/// Length of [`ping_frame`].
pub const PING_LEN: usize = 6;

/// `DEVICE_PING` from the flight controller to the receiver.
#[must_use]
pub fn ping_frame() -> [u8; PING_LEN] {
    let body = [TYPE_DEVICE_PING, ADDR_RECEIVER, ADDR_FLIGHT_CONTROLLER];
    [
        ADDR_FLIGHT_CONTROLLER,
        4,
        body[0],
        body[1],
        body[2],
        crc8(&body),
    ]
}

/// A device's answer to a ping.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct DeviceInfo {
    /// Who answered (`ADDR_RECEIVER` for the receiver).
    pub origin: u8,
    /// Device name, NUL-padded (truncated to 16 bytes).
    pub name: [u8; 16],
    /// Software version as reported (`0x00MMmmpp` on ExpressLRS).
    pub sw_version: u32,
}

impl DeviceInfo {
    /// The name up to the first NUL, if it is UTF-8.
    #[must_use]
    pub fn name_str(&self) -> &str {
        let n = self
            .name
            .iter()
            .position(|&b| b == 0)
            .unwrap_or(self.name.len());
        core::str::from_utf8(&self.name[..n]).unwrap_or("?")
    }
}

/// Frames seen by a [`Driver`], for bench diagnostics.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Counters {
    /// Frames with a good CRC.
    pub good: u32,
    /// Frames with a bad CRC.
    pub bad_crc: u32,
    /// `DEVICE_INFO` answers.
    pub device_info: u32,
}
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
    counters: Counters,
    device: Option<DeviceInfo>,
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
            counters: Counters::default(),
            device: None,
        }
    }

    /// Frame counters since start.
    #[must_use]
    pub const fn counters(&self) -> Counters {
        self.counters
    }

    /// The last `DEVICE_INFO` answer.
    #[must_use]
    pub const fn device(&self) -> Option<DeviceInfo> {
        self.device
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
            self.counters.bad_crc = self.counters.bad_crc.saturating_add(1);
            return None;
        }
        self.counters.good = self.counters.good.saturating_add(1);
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
            // Extended: dest, origin, then name\0, serial, hw, sw, ...
            (TYPE_DEVICE_INFO, len) if len >= 3 => {
                let origin = payload[1];
                let rest = &payload[2..];
                let end = rest.iter().position(|&b| b == 0)?;
                let mut info = DeviceInfo {
                    origin,
                    ..DeviceInfo::default()
                };
                for (d, &s) in info.name.iter_mut().zip(&rest[..end]) {
                    *d = s;
                }
                let sw = rest.get(end + 9..end + 13)?;
                info.sw_version = u32::from_be_bytes([sw[0], sw[1], sw[2], sw[3]]);
                self.device = Some(info);
                self.counters.device_info = self.counters.device_info.saturating_add(1);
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
    fn the_ping_is_an_extended_frame_from_the_fc_to_the_receiver() {
        let p = ping_frame();
        assert_eq!(
            p[..5],
            [
                ADDR_FLIGHT_CONTROLLER,
                4,
                TYPE_DEVICE_PING,
                ADDR_RECEIVER,
                ADDR_FLIGHT_CONTROLLER
            ]
        );
        assert_eq!(p[5], crc8(&p[2..5]));
    }

    #[test]
    fn a_device_info_answer_gives_name_and_version() {
        let mut payload = vec![ADDR_FLIGHT_CONTROLLER, ADDR_RECEIVER];
        payload.extend_from_slice(b"ELRS RX\0");
        payload.extend_from_slice(&[0, 0, 0, 1]); // serial
        payload.extend_from_slice(&[0, 0, 0, 2]); // hardware
        payload.extend_from_slice(&[0, 3, 4, 1]); // software 3.4.1
        payload.extend_from_slice(&[12, 0]); // parameter count, protocol
        let mut d = Driver::new(SensorId(0));
        assert!(feed(&mut d, &frame(TYPE_DEVICE_INFO, &payload)).is_empty());
        let info = d.device().unwrap();
        assert_eq!(info.name_str(), "ELRS RX");
        assert_eq!(info.origin, ADDR_RECEIVER);
        assert_eq!(info.sw_version, 0x0003_0401);
        assert_eq!(d.counters().device_info, 1);
    }

    #[test]
    fn a_corrupted_frame_is_counted_not_decoded() {
        let mut f = channels(992);
        let last = f.len() - 1;
        f[last] ^= 0xFF;
        let mut d = Driver::new(SensorId(0));
        assert!(feed(&mut d, &f).is_empty());
        assert_eq!(
            d.counters(),
            Counters {
                good: 0,
                bad_crc: 1,
                device_info: 0
            }
        );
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
