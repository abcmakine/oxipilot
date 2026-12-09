// SPDX-License-Identifier: BSD-3-Clause
//! u-blox UBX protocol: `NAV-PVT` decoding, receiver detection and boot
//! configuration.
//!
//! Written from the public u-blox interface descriptions (M8 protocol
//! 15-23.01, M9 and M10 SPG 5.x); no vendor or third-party code was used
//! (clean room). How other autopilots find the baud rate was read as
//! behaviour only (reading log in `docs/clean-room-policy.md`).
//!
//! Frame: `0xB5 0x62 class id len_lo len_hi payload ck_a ck_b`, with an
//! 8-bit Fletcher checksum over class..payload. `NAV-PVT` (0x01 0x07, 92
//! bytes) produces a fix; `ACK-ACK`/`ACK-NAK` and `MON-VER` drive the
//! [`Setup`]; every other message is checksummed and skipped, so a receiver
//! left with extra messages enabled does no harm. NMEA sentences in the
//! same stream are recognised by their checksum (they prove the baud rate)
//! and otherwise ignored. A frame announcing more than [`MAX_LEN`] bytes is
//! taken as garbage and the parser looks for the next sync at once.
//!
//! # Generations
//!
//! | | M8 (and 6/7) | 9 (M9, F9) | M10 |
//! |---|---|---|---|
//! | `MON-VER` hwVersion | `00080000` | `00190000` | `000A0000` |
//! | factory UART1 baud | 9600 | 38400 | 38400 |
//! | configuration | `CFG-PRT`, `CFG-MSG`, `CFG-RATE` | both | `CFG-VALSET` only |
//!
//! [`Setup`] asks `MON-VER` first and picks the interface from the answer;
//! without an answer it tries `CFG-VALSET` and falls back to the legacy
//! messages when that is refused or not acknowledged. Nothing is written
//! to the receiver's battery-backed or flash layers: every boot configures
//! the RAM layer again, so a module keeps its own saved settings.

use core_types::{GnssFix, GnssFixType, SensorId, Timestamp, Vec3};

use crate::gnss::Gnss;

/// First sync byte.
pub const SYNC1: u8 = 0xB5;
/// Second sync byte.
pub const SYNC2: u8 = 0x62;
/// `NAV` class.
pub const CLASS_NAV: u8 = 0x01;
/// `ACK` class.
pub const CLASS_ACK: u8 = 0x05;
/// `CFG` class.
pub const CLASS_CFG: u8 = 0x06;
/// `MON` class.
pub const CLASS_MON: u8 = 0x0A;
/// `NAV-PVT` id.
pub const ID_NAV_PVT: u8 = 0x07;
/// `ACK-ACK` id.
pub const ID_ACK_ACK: u8 = 0x01;
/// `ACK-NAK` id.
pub const ID_ACK_NAK: u8 = 0x00;
/// `MON-VER` id.
pub const ID_MON_VER: u8 = 0x04;
/// `CFG-PRT` id (legacy).
pub const ID_CFG_PRT: u8 = 0x00;
/// `CFG-MSG` id (legacy).
pub const ID_CFG_MSG: u8 = 0x01;
/// `CFG-RATE` id (legacy).
pub const ID_CFG_RATE: u8 = 0x08;
/// `CFG-VALSET` id (generation 9 and later).
pub const ID_CFG_VALSET: u8 = 0x8A;
/// `NAV-PVT` payload length.
pub const NAV_PVT_LEN: usize = 92;
/// Largest payload accepted. The largest message a receiver sends here
/// unasked is under 900 bytes (`NAV-SAT` with 72 satellites); a length
/// above this is noise, and waiting for it would swallow good frames.
pub const MAX_LEN: usize = 1024;
/// Payload bytes kept for decoding; longer messages are checksummed only.
const KEEP: usize = NAV_PVT_LEN;
/// Longest NMEA sentence between `$` and `*` (the standard's 82 minus
/// framing), with a margin for proprietary sentences.
const NMEA_MAX: u8 = 100;

/// `CFG-RATE-MEAS` (U2, ms).
pub const KEY_RATE_MEAS: u32 = 0x3021_0001;
/// `CFG-MSGOUT-UBX_NAV_PVT_UART1` (U1, rate per epoch).
pub const KEY_MSGOUT_NAV_PVT_UART1: u32 = 0x2091_0007;
/// `CFG-UART1INPROT-UBX` (L).
pub const KEY_UART1_IN_UBX: u32 = 0x1073_0001;
/// `CFG-UART1OUTPROT-UBX` (L).
pub const KEY_UART1_OUT_UBX: u32 = 0x1074_0001;
/// `CFG-UART1OUTPROT-NMEA` (L).
pub const KEY_UART1_OUT_NMEA: u32 = 0x1074_0002;
/// `CFG-UART1-BAUDRATE` (U4).
pub const KEY_UART1_BAUDRATE: u32 = 0x4052_0001;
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

/// Receiver generation, from `MON-VER`'s hardware version.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
#[cfg_attr(feature = "plain", derive(oxi_plain::Plain))]
pub enum Generation {
    /// Not known (no answer yet, or a version this driver does not list).
    #[default]
    Unknown,
    /// u-blox 6, 7 or M8: legacy configuration messages only.
    M8,
    /// u-blox M9 or F9: both interfaces.
    Gen9,
    /// u-blox M10: configuration keys only.
    M10,
}

impl Generation {
    /// From the 10-byte `hwVersion` field (NUL-padded ASCII).
    #[must_use]
    pub fn from_hw_version(hw: &[u8]) -> Self {
        match hw.get(..8) {
            Some(b"00040007" | b"00070000" | b"00080000") => Self::M8,
            Some(b"00190000") => Self::Gen9,
            Some(b"000A0000") => Self::M10,
            _ => Self::Unknown,
        }
    }

    /// Whether `CFG-VALSET` is the interface to use.
    #[must_use]
    pub const fn has_keys(self) -> bool {
        matches!(self, Self::Gen9 | Self::M10)
    }

    /// Short name for status lines.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Unknown => "?",
            Self::M8 => "m8",
            Self::Gen9 => "m9",
            Self::M10 => "m10",
        }
    }
}

/// What one received byte completed.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Message {
    /// A `NAV-PVT` solution.
    Fix(GnssFix),
    /// `ACK-ACK` for the configuration message `class`/`id`.
    Ack {
        /// Class of the acknowledged message.
        class: u8,
        /// Id of the acknowledged message.
        id: u8,
    },
    /// `ACK-NAK` for the configuration message `class`/`id`.
    Nak {
        /// Class of the refused message.
        class: u8,
        /// Id of the refused message.
        id: u8,
    },
    /// `MON-VER`: the receiver's generation.
    Version(Generation),
    /// Any other valid UBX frame.
    Other,
    /// A complete NMEA sentence with a valid checksum.
    Nmea,
}

/// The `NAV-PVT` fields that are not part of [`GnssFix`] but go to the
/// ground station (`GPS_RAW_INT`).
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct PvtExtras {
    /// Height above mean sea level, mm.
    pub alt_msl_mm: i32,
    /// Position dilution of precision, 0.01.
    pub pdop_x100: u16,
    /// Satellites used (also in the fix).
    pub satellites: u8,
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

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Nmea {
    Idle,
    Body,
    Hex1,
    Hex2,
}

/// Counters for the status line.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Counters {
    /// Valid UBX frames.
    pub frames: u32,
    /// `NAV-PVT` solutions decoded.
    pub fixes: u32,
    /// Frames rejected for a wrong checksum.
    pub bad_checksums: u32,
    /// Frames announcing more than [`MAX_LEN`] bytes.
    pub oversize: u32,
    /// Valid NMEA sentences.
    pub nmea: u32,
}

/// UBX stream driver.
pub struct Driver {
    sensor: SensorId,
    state: State,
    class: u8,
    id: u8,
    len: usize,
    pos: usize,
    payload: [u8; KEEP],
    ck: (u8, u8),
    ck_a: u8,
    nmea: Nmea,
    nmea_len: u8,
    nmea_xor: u8,
    nmea_hex: u8,
    counters: Counters,
    extras: PvtExtras,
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
            payload: [0; KEEP],
            ck: (0, 0),
            ck_a: 0,
            nmea: Nmea::Idle,
            nmea_len: 0,
            nmea_xor: 0,
            nmea_hex: 0,
            counters: Counters::default(),
            extras: PvtExtras::default(),
        }
    }

    /// Frames rejected for a wrong checksum since creation.
    #[must_use]
    pub fn bad_checksums(&self) -> u32 {
        self.counters.bad_checksums
    }

    /// Every counter.
    #[must_use]
    pub const fn counters(&self) -> Counters {
        self.counters
    }

    /// Fields of the last `NAV-PVT` outside [`GnssFix`].
    #[must_use]
    pub const fn extras(&self) -> PvtExtras {
        self.extras
    }

    fn sum(&mut self, byte: u8) {
        self.ck.0 = self.ck.0.wrapping_add(byte);
        self.ck.1 = self.ck.1.wrapping_add(self.ck.0);
    }

    fn after_length(&mut self) -> State {
        self.pos = 0;
        if self.len > MAX_LEN {
            self.counters.oversize = self.counters.oversize.saturating_add(1);
            State::Sync1
        } else if self.len == 0 {
            State::CkA
        } else {
            State::Payload
        }
    }

    fn finish(&mut self, t: Timestamp) -> Message {
        self.counters.frames = self.counters.frames.saturating_add(1);
        let p = self.payload;
        match (self.class, self.id, self.len) {
            (CLASS_NAV, ID_NAV_PVT, NAV_PVT_LEN) => {
                let fix = decode_nav_pvt(&p, self.sensor, t);
                self.extras = PvtExtras {
                    alt_msl_mm: i32::from_le_bytes([p[36], p[37], p[38], p[39]]),
                    pdop_x100: u16::from_le_bytes([p[76], p[77]]),
                    satellites: p[23],
                };
                self.counters.fixes = self.counters.fixes.saturating_add(1);
                Message::Fix(fix)
            }
            (CLASS_ACK, ID_ACK_ACK, 2) => Message::Ack {
                class: p[0],
                id: p[1],
            },
            (CLASS_ACK, ID_ACK_NAK, 2) => Message::Nak {
                class: p[0],
                id: p[1],
            },
            (CLASS_MON, ID_MON_VER, n) if n >= 40 => {
                Message::Version(Generation::from_hw_version(&p[30..40]))
            }
            _ => Message::Other,
        }
    }

    /// The NMEA scanner, run on every byte beside the UBX parser.
    fn nmea(&mut self, byte: u8) -> bool {
        let hex = |b: u8| match b {
            b'0'..=b'9' => Some(b - b'0'),
            b'A'..=b'F' => Some(b - b'A' + 10),
            _ => None,
        };
        if byte == b'$' {
            self.nmea = Nmea::Body;
            self.nmea_len = 0;
            self.nmea_xor = 0;
            return false;
        }
        self.nmea = match self.nmea {
            Nmea::Idle => Nmea::Idle,
            Nmea::Body if byte == b'*' && self.nmea_len > 0 => Nmea::Hex1,
            Nmea::Body if (0x20..0x7F).contains(&byte) && self.nmea_len < NMEA_MAX => {
                self.nmea_xor ^= byte;
                self.nmea_len += 1;
                Nmea::Body
            }
            Nmea::Hex1 => match hex(byte) {
                Some(h) => {
                    self.nmea_hex = h << 4;
                    Nmea::Hex2
                }
                None => Nmea::Idle,
            },
            Nmea::Hex2 => {
                self.nmea = Nmea::Idle;
                if hex(byte).is_some_and(|l| self.nmea_hex | l == self.nmea_xor) {
                    self.counters.nmea = self.counters.nmea.saturating_add(1);
                    return true;
                }
                Nmea::Idle
            }
            Nmea::Body => Nmea::Idle,
        };
        false
    }

    /// Feeds one received byte; returns what it completed. `t` is the
    /// reception time of the byte (the platform's best estimate of when the
    /// frame ended). Never panics, whatever the bytes.
    pub fn push_message(&mut self, byte: u8, t: Timestamp) -> Option<Message> {
        let nmea = self.nmea(byte);
        let ubx = self.push_ubx(byte, t);
        ubx.or(if nmea { Some(Message::Nmea) } else { None })
    }

    fn push_ubx(&mut self, byte: u8, t: Timestamp) -> Option<Message> {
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
                if self.pos >= self.len {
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
                    self.counters.bad_checksums = self.counters.bad_checksums.saturating_add(1);
                    return None;
                }
                return Some(self.finish(t));
            }
        };
        None
    }
}

impl Gnss for Driver {
    fn configure(&self, out: &mut [u8]) -> usize {
        // The static form, for a receiver known to be at the right baud:
        // CFG-VALSET (generation 9+) and the legacy CFG-MSG/CFG-RATE (M8).
        // The firmware uses [`Setup`], which also finds the baud rate.
        let a = write_valset(MEAS_RATE_MS, out);
        let b = out.get_mut(a..).map_or(0, write_cfg_msg);
        let c = out
            .get_mut(a + b..)
            .map_or(0, |o| write_cfg_rate(MEAS_RATE_MS, o));
        if a == 0 || b == 0 || c == 0 {
            return 0;
        }
        a + b + c
    }

    fn push(&mut self, byte: u8, t: Timestamp) -> Option<GnssFix> {
        match self.push_message(byte, t) {
            Some(Message::Fix(f)) => Some(f),
            _ => None,
        }
    }
}

/// `CFG-VALSET` into the RAM layer: UBX in and out on UART1, NMEA out off,
/// `NAV-PVT` every epoch, one epoch every `rate_ms`.
#[must_use]
pub fn write_valset(rate_ms: u16, out: &mut [u8]) -> usize {
    let mut p = [0u8; 4 + 3 * 5 + 5 + 6];
    p[1] = 0x01; // layer RAM
    let mut i = 4;
    for (key, v) in [
        (KEY_UART1_IN_UBX, 1u8),
        (KEY_UART1_OUT_UBX, 1),
        (KEY_UART1_OUT_NMEA, 0),
        (KEY_MSGOUT_NAV_PVT_UART1, 1),
    ] {
        p[i..i + 4].copy_from_slice(&key.to_le_bytes());
        p[i + 4] = v;
        i += 5;
    }
    p[i..i + 4].copy_from_slice(&KEY_RATE_MEAS.to_le_bytes());
    p[i + 4..i + 6].copy_from_slice(&rate_ms.to_le_bytes());
    encode(CLASS_CFG, ID_CFG_VALSET, &p, out)
}

/// `CFG-VALSET` (RAM) of the UART1 baud rate.
#[must_use]
pub fn write_valset_baud(baud: u32, out: &mut [u8]) -> usize {
    let mut p = [0u8; 4 + 8];
    p[1] = 0x01;
    p[4..8].copy_from_slice(&KEY_UART1_BAUDRATE.to_le_bytes());
    p[8..12].copy_from_slice(&baud.to_le_bytes());
    encode(CLASS_CFG, ID_CFG_VALSET, &p, out)
}

/// Legacy `CFG-PRT` for UART1: 8N1 at `baud`, UBX and NMEA in, UBX out.
#[must_use]
pub fn write_cfg_prt(baud: u32, out: &mut [u8]) -> usize {
    let mut p = [0u8; 20];
    p[0] = 1; // portID UART1
    p[4..8].copy_from_slice(&0x0000_08D0u32.to_le_bytes()); // 8 bits, no parity, 1 stop
    p[8..12].copy_from_slice(&baud.to_le_bytes());
    p[12..14].copy_from_slice(&0x0003u16.to_le_bytes()); // in: UBX | NMEA
    p[14..16].copy_from_slice(&0x0001u16.to_le_bytes()); // out: UBX
    encode(CLASS_CFG, ID_CFG_PRT, &p, out)
}

/// Legacy `CFG-MSG`: `NAV-PVT` every epoch on the port it arrives on.
#[must_use]
pub fn write_cfg_msg(out: &mut [u8]) -> usize {
    encode(CLASS_CFG, ID_CFG_MSG, &[CLASS_NAV, ID_NAV_PVT, 1], out)
}

/// Legacy `CFG-RATE`: one measurement every `rate_ms`, one per solution,
/// UTC time reference.
#[must_use]
pub fn write_cfg_rate(rate_ms: u16, out: &mut [u8]) -> usize {
    let r = rate_ms.to_le_bytes();
    encode(CLASS_CFG, ID_CFG_RATE, &[r[0], r[1], 1, 0, 0, 0], out)
}

/// `MON-VER` poll (an empty frame).
#[must_use]
pub fn write_mon_ver_poll(out: &mut [u8]) -> usize {
    encode(CLASS_MON, ID_MON_VER, &[], out)
}

/// The NMEA `PUBX,41` sentence for UART1: UBX and NMEA in, UBX out, at
/// `baud`. Understood by receivers that still take NMEA input (all
/// generations by default).
#[must_use]
pub fn write_pubx41(baud: u32, out: &mut [u8]) -> usize {
    let mut b = [0u8; 48];
    let head = b"$PUBX,41,1,0003,0001,";
    b[..head.len()].copy_from_slice(head);
    let mut n = head.len();
    let mut digits = [0u8; 10];
    let mut k = 0;
    let mut v = baud;
    loop {
        digits[k] = b'0' + (v % 10) as u8;
        k += 1;
        v /= 10;
        if v == 0 || k == digits.len() {
            break;
        }
    }
    while k > 0 {
        k -= 1;
        b[n] = digits[k];
        n += 1;
    }
    for &c in b",0*" {
        b[n] = c;
        n += 1;
    }
    let xor = b[1..n - 1].iter().fold(0u8, |x, &c| x ^ c);
    const HEX: &[u8; 16] = b"0123456789ABCDEF";
    b[n] = HEX[usize::from(xor >> 4)];
    b[n + 1] = HEX[usize::from(xor & 0x0F)];
    b[n + 2] = b'\r';
    b[n + 3] = b'\n';
    n += 4;
    match out.get_mut(..n) {
        Some(o) => {
            o.copy_from_slice(&b[..n]);
            n
        }
        None => 0,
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

#[path = "ubx_setup.rs"]
mod setup;
pub use setup::{BAUDS, Phase, Setup, SetupStatus, Step, TARGET_BAUD};

#[cfg(test)]
#[path = "ubx_tests.rs"]
mod tests;
