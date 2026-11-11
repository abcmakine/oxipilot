// SPDX-License-Identifier: GPL-3.0-or-later
//! u-blox UBX protocol: `NAV-PVT` decoding and boot configuration.
//!
//! Written from the public u-blox interface descriptions (M8 and M9/M10);
//! no vendor or third-party code was used (clean room).
//!
//! Frame: `0xB5 0x62 class id len_lo len_hi payload ck_a ck_b`, with an
//! 8-bit Fletcher checksum over class..payload. Only `NAV-PVT` (0x01 0x07,
//! 92 bytes) produces a fix; every other message is checksummed and
//! skipped, so a receiver left with extra messages enabled does no harm.
//!
//! Boot configuration ([`Gnss::configure`]) enables `NAV-PVT` at 10 Hz and
//! turns NMEA output off, twice: once with `CFG-VALSET` (generation 9+) and
//! once with the legacy `CFG-MSG`/`CFG-RATE` (M8). Each receiver ignores or
//! NAKs the form it does not know. The UART baud rate is the platform's
//! job.

use core_types::{GnssFix, GnssFixType, SensorId, Timestamp, Vec3};

use crate::gnss::Gnss;

/// First sync byte.
pub const SYNC1: u8 = 0xB5;
/// Second sync byte.
pub const SYNC2: u8 = 0x62;
/// `NAV` class.
pub const CLASS_NAV: u8 = 0x01;
/// `CFG` class.
pub const CLASS_CFG: u8 = 0x06;
/// `NAV-PVT` id.
pub const ID_NAV_PVT: u8 = 0x07;
/// `NAV-PVT` payload length.
pub const NAV_PVT_LEN: usize = 92;
/// Largest payload kept in the buffer; longer messages are skipped.
const MAX_PAYLOAD: usize = NAV_PVT_LEN;

/// `CFG-RATE-MEAS` (U2, ms).
pub const KEY_RATE_MEAS: u32 = 0x3021_0001;
/// `CFG-MSGOUT-UBX_NAV_PVT_UART1` (U1, rate per epoch).
pub const KEY_MSGOUT_NAV_PVT_UART1: u32 = 0x2091_0007;
/// `CFG-UART1OUTPROT-NMEA` (L).
pub const KEY_UART1_OUT_NMEA: u32 = 0x1074_0002;
/// Navigation rate written at boot.
pub const MEAS_RATE_MS: u16 = 100;

/// 8-bit Fletcher checksum over `bytes`.
#[must_use]
pub fn checksum(bytes: &[u8]) -> (u8, u8) {
    let (mut a, mut b) = (0u8, 0u8);
    for &x in bytes {
        a = a.wrapping_add(x);
        b = b.wrapping_add(a);
    }
    (a, b)
}

/// Writes a UBX frame into `out`; returns its length, or `0` if `out` is
/// too small.
#[must_use]
pub fn encode(class: u8, id: u8, payload: &[u8], out: &mut [u8]) -> usize {
    let n = payload.len() + 8;
    let Ok(len) = u16::try_from(payload.len()) else {
        return 0;
    };
    let Some(frame) = out.get_mut(..n) else {
        return 0;
    };
    frame[0] = SYNC1;
    frame[1] = SYNC2;
    frame[2] = class;
    frame[3] = id;
    frame[4..6].copy_from_slice(&len.to_le_bytes());
    frame[6..n - 2].copy_from_slice(payload);
    let (a, b) = checksum(&frame[2..n - 2]);
    frame[n - 2] = a;
    frame[n - 1] = b;
    n
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum State {
    Sync1,
    Sync2,
    Class,
    Id,
    Len1,
    Len2,
    Payload,
    CkA,
    CkB,
}

/// UBX stream driver.
pub struct Driver {
    sensor: SensorId,
    state: State,
    class: u8,
    id: u8,
    len: usize,
    pos: usize,
    payload: [u8; MAX_PAYLOAD],
    ck: (u8, u8),
    ck_a: u8,
    bad_checksums: u32,
}

impl Driver {
    /// Creates the parser for GNSS `sensor`.
    #[must_use]
    pub fn new(sensor: SensorId) -> Self {
        Self {
            sensor,
            state: State::Sync1,
            class: 0,
            id: 0,
            len: 0,
            pos: 0,
            payload: [0; MAX_PAYLOAD],
            ck: (0, 0),
            ck_a: 0,
            bad_checksums: 0,
        }
    }

    /// Frames rejected for a wrong checksum since creation.
    #[must_use]
    pub fn bad_checksums(&self) -> u32 {
        self.bad_checksums
    }

    fn sum(&mut self, byte: u8) {
        self.ck.0 = self.ck.0.wrapping_add(byte);
        self.ck.1 = self.ck.1.wrapping_add(self.ck.0);
    }

    fn after_length(&mut self) -> State {
        self.pos = 0;
        if self.len == 0 {
            State::CkA
        } else {
            State::Payload
        }
    }

    fn finish(&mut self, t: Timestamp) -> Option<GnssFix> {
        if self.class != CLASS_NAV || self.id != ID_NAV_PVT || self.len != NAV_PVT_LEN {
            return None;
        }
        let mut p = [0u8; NAV_PVT_LEN];
        p.copy_from_slice(&self.payload[..NAV_PVT_LEN]);
        Some(decode_nav_pvt(&p, self.sensor, t))
    }
}

impl Gnss for Driver {
    fn configure(&self, out: &mut [u8]) -> usize {
        let rate = MEAS_RATE_MS.to_le_bytes();
        // CFG-VALSET: version 0, layer RAM, 2 reserved, then key/value pairs.
        let mut valset = [0u8; 4 + 6 + 5 + 5];
        valset[1] = 0x01;
        valset[4..8].copy_from_slice(&KEY_RATE_MEAS.to_le_bytes());
        valset[8..10].copy_from_slice(&rate);
        valset[10..14].copy_from_slice(&KEY_MSGOUT_NAV_PVT_UART1.to_le_bytes());
        valset[14] = 1;
        valset[15..19].copy_from_slice(&KEY_UART1_OUT_NMEA.to_le_bytes());
        valset[19] = 0;
        // Legacy: CFG-MSG (class, id, rate on the current port) and CFG-RATE
        // (measurement rate, 1 cycle per solution, UTC time reference).
        let msg = [CLASS_NAV, ID_NAV_PVT, 1];
        let legacy_rate = [rate[0], rate[1], 1, 0, 0, 0];

        let mut n = 0;
        for (id, payload) in [
            (0x8A, &valset[..]),
            (0x01, &msg[..]),
            (0x08, &legacy_rate[..]),
        ] {
            let Some(rest) = out.get_mut(n..) else {
                return 0;
            };
            let w = encode(CLASS_CFG, id, payload, rest);
            if w == 0 {
                return 0;
            }
            n += w;
        }
        n
    }

    fn push(&mut self, byte: u8, t: Timestamp) -> Option<GnssFix> {
        self.state = match self.state {
            State::Sync1 => {
                if byte == SYNC1 {
                    State::Sync2
                } else {
                    State::Sync1
                }
            }
            State::Sync2 => match byte {
                SYNC2 => {
                    self.ck = (0, 0);
                    State::Class
                }
                SYNC1 => State::Sync2,
                _ => State::Sync1,
            },
            State::Class => {
                self.sum(byte);
                self.class = byte;
                State::Id
            }
            State::Id => {
                self.sum(byte);
                self.id = byte;
                State::Len1
            }
            State::Len1 => {
                self.sum(byte);
                self.len = usize::from(byte);
                State::Len2
            }
            State::Len2 => {
                self.sum(byte);
                self.len |= usize::from(byte) << 8;
                self.after_length()
            }
            State::Payload => {
                self.sum(byte);
                if let Some(slot) = self.payload.get_mut(self.pos) {
                    *slot = byte;
                }
                self.pos += 1;
                if self.pos == self.len {
                    State::CkA
                } else {
                    State::Payload
                }
            }
            State::CkA => {
                self.ck_a = byte;
                State::CkB
            }
            State::CkB => {
                self.state = State::Sync1;
                if (self.ck_a, byte) != self.ck {
                    self.bad_checksums = self.bad_checksums.saturating_add(1);
                    return None;
                }
                return self.finish(t);
            }
        };
        None
    }
}

/// Decodes a `NAV-PVT` payload.
#[must_use]
pub fn decode_nav_pvt(p: &[u8; NAV_PVT_LEN], sensor: SensorId, t: Timestamp) -> GnssFix {
    let u1 = |i: usize| p[i];
    let u2 = |i: usize| u16::from_le_bytes([p[i], p[i + 1]]);
    let u4 = |i: usize| u32::from_le_bytes([p[i], p[i + 1], p[i + 2], p[i + 3]]);
    let i4 = |i: usize| i32::from_le_bytes([p[i], p[i + 1], p[i + 2], p[i + 3]]);
    #[allow(
        clippy::cast_precision_loss,
        reason = "mm and mm/s fit f32 well enough"
    )]
    let milli = |v: i64| v as f32 * 1e-3;

    let flags = u1(21);
    let gnss_fix_ok = flags & 0x01 != 0;
    let diff = flags & 0x02 != 0;
    let carrier = flags >> 6;
    let fix_type = match (gnss_fix_ok, u1(20)) {
        (false, _) => GnssFixType::NoFix,
        (true, 2) => GnssFixType::Fix2d,
        (true, 3 | 4) => match carrier {
            2 => GnssFixType::RtkFixed,
            1 => GnssFixType::RtkFloat,
            _ if diff => GnssFixType::Dgps,
            _ => GnssFixType::Fix3d,
        },
        // 0 no fix, 1 dead reckoning only, 5 time only.
        (true, _) => GnssFixType::NoFix,
    };

    // validDate | validTime | fullyResolved
    let utc_us = if u1(11) & 0x07 == 0x07 {
        utc_micros(u2(4), u1(6), u1(7), u1(8), u1(9), u1(10), i4(16))
    } else {
        0
    };

    GnssFix {
        t,
        id: sensor,
        fix_type,
        lon_1e7: i4(24),
        lat_1e7: i4(28),
        alt_mm: i4(32),
        vel_ned_mps: Vec3::new(
            milli(i64::from(i4(48))),
            milli(i64::from(i4(52))),
            milli(i64::from(i4(56))),
        ),
        h_acc_m: milli(i64::from(u4(40))),
        v_acc_m: milli(i64::from(u4(44))),
        s_acc_mps: milli(i64::from(u4(68))),
        satellites: u1(23),
        utc_us,
    }
}

/// Microseconds since the Unix epoch; `0` for dates before 1970 or out of
/// range fields.
fn utc_micros(year: u16, month: u8, day: u8, hour: u8, min: u8, sec: u8, nano: i32) -> u64 {
    if !(1..=12).contains(&month) || !(1..=31).contains(&day) || hour > 23 || min > 59 || sec > 60 {
        return 0;
    }
    // Days from civil date (proleptic Gregorian), March-based year.
    let (y, m) = (i64::from(year), i64::from(month));
    let y = if m <= 2 { y - 1 } else { y };
    let era = y.div_euclid(400);
    let yoe = y - era * 400;
    let mp = (m + 9) % 12;
    let doy = (153 * mp + 2) / 5 + i64::from(day) - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    let days = era * 146_097 + doe - 719_468;
    let secs = days * 86_400 + i64::from(hour) * 3600 + i64::from(min) * 60 + i64::from(sec);
    let us = secs * 1_000_000 + i64::from(nano) / 1000;
    u64::try_from(us).unwrap_or(0)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A 3D fix at 41.0082 N 28.9784 E (Istanbul), 120.5 m, moving north at
    /// 1.5 m/s, 14 satellites, 2026-11-10 12:30:15.25 UTC.
    fn nav_pvt() -> [u8; NAV_PVT_LEN] {
        let mut p = [0u8; NAV_PVT_LEN];
        p[4..6].copy_from_slice(&2026u16.to_le_bytes());
        p[6] = 11;
        p[7] = 10;
        p[8] = 12;
        p[9] = 30;
        p[10] = 15;
        p[11] = 0x07;
        p[16..20].copy_from_slice(&250_000_000i32.to_le_bytes());
        p[20] = 3;
        p[21] = 0x01;
        p[23] = 14;
        p[24..28].copy_from_slice(&289_784_000i32.to_le_bytes());
        p[28..32].copy_from_slice(&410_082_000i32.to_le_bytes());
        p[32..36].copy_from_slice(&120_500i32.to_le_bytes());
        p[40..44].copy_from_slice(&1_200u32.to_le_bytes());
        p[44..48].copy_from_slice(&2_500u32.to_le_bytes());
        p[48..52].copy_from_slice(&1_500i32.to_le_bytes());
        p[56..60].copy_from_slice(&(-200i32).to_le_bytes());
        p[68..72].copy_from_slice(&300u32.to_le_bytes());
        p
    }

    fn frame_of(payload: &[u8]) -> Vec<u8> {
        let mut out = vec![0u8; payload.len() + 8];
        let n = encode(CLASS_NAV, ID_NAV_PVT, payload, &mut out);
        assert_eq!(n, out.len());
        out
    }

    fn feed(d: &mut Driver, bytes: &[u8]) -> Vec<GnssFix> {
        bytes
            .iter()
            .filter_map(|&b| d.push(b, Timestamp::from_micros(42)))
            .collect()
    }

    #[test]
    fn nav_pvt_becomes_a_fix_in_si_units() {
        let mut d = Driver::new(SensorId(1));
        let fixes = feed(&mut d, &frame_of(&nav_pvt()));
        assert_eq!(fixes.len(), 1);
        let f = fixes[0];
        assert_eq!(f.fix_type, GnssFixType::Fix3d);
        assert_eq!(
            (f.lat_1e7, f.lon_1e7, f.alt_mm),
            (410_082_000, 289_784_000, 120_500)
        );
        assert!((f.vel_ned_mps - Vec3::new(1.5, 0.0, -0.2)).max_abs() < 1e-6);
        assert!((f.h_acc_m - 1.2).abs() < 1e-6 && (f.v_acc_m - 2.5).abs() < 1e-6);
        assert!((f.s_acc_mps - 0.3).abs() < 1e-6);
        assert_eq!(
            (f.satellites, f.id, f.t),
            (14, SensorId(1), Timestamp::from_micros(42))
        );
        // 2026-11-10T12:30:15.25Z
        assert_eq!(f.utc_us, 1_794_313_815_250_000);
    }

    #[test]
    fn fix_needs_the_gnss_fix_ok_flag() {
        let mut p = nav_pvt();
        p[21] = 0;
        let f = feed(&mut Driver::new(SensorId(0)), &frame_of(&p))[0];
        assert_eq!(f.fix_type, GnssFixType::NoFix);
    }

    #[test]
    fn carrier_solution_maps_to_rtk() {
        let mut p = nav_pvt();
        p[21] = 0x01 | 0x80;
        let f = feed(&mut Driver::new(SensorId(0)), &frame_of(&p))[0];
        assert_eq!(f.fix_type, GnssFixType::RtkFixed);
        p[21] = 0x01 | 0x40;
        let f = feed(&mut Driver::new(SensorId(0)), &frame_of(&p))[0];
        assert_eq!(f.fix_type, GnssFixType::RtkFloat);
    }

    #[test]
    fn unresolved_time_gives_no_utc() {
        let mut p = nav_pvt();
        p[11] = 0x03;
        assert_eq!(
            feed(&mut Driver::new(SensorId(0)), &frame_of(&p))[0].utc_us,
            0
        );
    }

    #[test]
    fn corrupted_frame_is_dropped_and_the_next_one_decoded() {
        let mut d = Driver::new(SensorId(0));
        let mut bad = frame_of(&nav_pvt());
        bad[30] ^= 0x01;
        let mut stream = vec![0x00, 0xB5, 0x13];
        stream.extend_from_slice(&bad);
        stream.extend_from_slice(&frame_of(&nav_pvt()));
        assert_eq!(feed(&mut d, &stream).len(), 1);
        assert_eq!(d.bad_checksums(), 1);
    }

    #[test]
    fn other_messages_are_skipped_even_when_long() {
        let mut d = Driver::new(SensorId(0));
        let mut big = vec![0u8; 300 + 8];
        let n = encode(0x0A, 0x04, &[0x55; 300], &mut big);
        let mut stream = big[..n].to_vec();
        stream.extend_from_slice(&frame_of(&nav_pvt()));
        assert_eq!(feed(&mut d, &stream).len(), 1);
        assert_eq!(d.bad_checksums(), 0);
    }

    #[test]
    fn configuration_is_three_valid_cfg_frames() {
        let d = Driver::new(SensorId(0));
        let mut out = [0u8; 128];
        let n = d.configure(&mut out);
        // VALSET (20 bytes payload), CFG-MSG (3), CFG-RATE (6), 8 bytes framing each.
        assert_eq!(n, 28 + 11 + 14);
        let mut i = 0;
        for (id, len) in [(0x8A, 20), (0x01, 3), (0x08, 6)] {
            let f = &out[i..i + len + 8];
            assert_eq!(&f[..4], &[SYNC1, SYNC2, CLASS_CFG, id]);
            assert_eq!(checksum(&f[2..len + 6]), (f[len + 6], f[len + 7]));
            i += len + 8;
        }
        // NAV-PVT on UART1 enabled at rate 1.
        assert_eq!(&out[16..21], &[0x07, 0x00, 0x91, 0x20, 1]);
        assert_eq!(d.configure(&mut [0u8; 40]), 0);
    }

    #[test]
    fn checksum_matches_a_hand_computed_value() {
        // class 0x06 id 0x01, len 3: 01 07 01
        assert_eq!(
            checksum(&[0x06, 0x01, 0x03, 0x00, 0x01, 0x07, 0x01]),
            (0x13, 0x51)
        );
    }
}
