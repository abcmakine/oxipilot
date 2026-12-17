// SPDX-License-Identifier: BSD-3-Clause
//! The incoming side: a validated frame and the stream parser.

use crate::*;

/// A validated frame.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Frame {
    /// Sequence number.
    pub seq: u8,
    /// Sender.
    pub from: Endpoint,
    /// Message id.
    pub msgid: u32,
    /// Payload (the first `len` bytes are valid).
    pub payload: [u8; 255],
    /// Payload length.
    pub len: u8,
}

impl Frame {
    /// Decodes the payload as `M`; `None` if the id does not match.
    #[must_use]
    pub fn parse<M: Message>(&self) -> Option<M> {
        (self.msgid == M::ID).then(|| M::read(&self.payload[..usize::from(self.len)]))
    }
}

/// The `CRC_EXTRA` of the known messages; an unknown id cannot be validated and is skipped.
#[must_use]
pub const fn known_crc_extra(msgid: u32) -> Option<u8> {
    match msgid {
        Heartbeat::ID => Some(Heartbeat::CRC_EXTRA),
        SetMode::ID => Some(SetMode::CRC_EXTRA),
        Attitude::ID => Some(Attitude::CRC_EXTRA),
        GlobalPositionInt::ID => Some(GlobalPositionInt::CRC_EXTRA),
        LocalPositionNed::ID => Some(LocalPositionNed::CRC_EXTRA),
        ManualControl::ID => Some(ManualControl::CRC_EXTRA),
        CommandLong::ID => Some(CommandLong::CRC_EXTRA),
        CommandInt::ID => Some(CommandInt::CRC_EXTRA),
        CommandAck::ID => Some(CommandAck::CRC_EXTRA),
        ParamRequestRead::ID => Some(ParamRequestRead::CRC_EXTRA),
        ParamRequestList::ID => Some(ParamRequestList::CRC_EXTRA),
        ParamValue::ID => Some(ParamValue::CRC_EXTRA),
        ParamSet::ID => Some(ParamSet::CRC_EXTRA),
        MissionCurrent::ID => Some(MissionCurrent::CRC_EXTRA),
        MissionRequestList::ID => Some(MissionRequestList::CRC_EXTRA),
        MissionCount::ID => Some(MissionCount::CRC_EXTRA),
        MissionClearAll::ID => Some(MissionClearAll::CRC_EXTRA),
        MissionAck::ID => Some(MissionAck::CRC_EXTRA),
        MissionRequestInt::ID => Some(MissionRequestInt::CRC_EXTRA),
        MissionItemInt::ID => Some(MissionItemInt::CRC_EXTRA),
        StatusText::ID => Some(StatusText::CRC_EXTRA),
        RcChannels::ID => Some(RcChannels::CRC_EXTRA),
        GpsRawInt::ID => Some(GpsRawInt::CRC_EXTRA),
        ServoOutputRaw::ID => Some(ServoOutputRaw::CRC_EXTRA),
        EscStatus::ID => Some(EscStatus::CRC_EXTRA),
        SysStatus::ID => Some(SysStatus::CRC_EXTRA),
        LogRequestList::ID => Some(LogRequestList::CRC_EXTRA),
        LogEntry::ID => Some(LogEntry::CRC_EXTRA),
        LogRequestData::ID => Some(LogRequestData::CRC_EXTRA),
        LogData::ID => Some(LogData::CRC_EXTRA),
        LogRequestEnd::ID => Some(LogRequestEnd::CRC_EXTRA),
        LoggingData::ID => Some(LoggingData::CRC_EXTRA),
        ComponentMetadata::ID => Some(ComponentMetadata::CRC_EXTRA),
        AutopilotVersion::ID => Some(AutopilotVersion::CRC_EXTRA),
        #[cfg(feature = "hil")]
        HilActuatorControls::ID => Some(HilActuatorControls::CRC_EXTRA),
        #[cfg(feature = "hil")]
        HilSensor::ID => Some(HilSensor::CRC_EXTRA),
        #[cfg(feature = "hil")]
        HilGps::ID => Some(HilGps::CRC_EXTRA),
        #[cfg(feature = "nn")]
        OxiNnSnapshot::ID => Some(OxiNnSnapshot::CRC_EXTRA),
        #[cfg(feature = "nn")]
        OxiNnResult::ID => Some(OxiNnResult::CRC_EXTRA),
        _ => None,
    }
}

/// Stream parser: bytes arrive piece by piece (UART or UDP).
///
/// A corrupt or unknown frame is skipped and the next `0xFD` is searched for;
/// the number of skipped bytes is reported ([`Parser::dropped`]). There is no
/// allocation.
///
/// `TRAFFIC` (see [`TrafficParser`]) also reads MAVLink 1 frames and
/// `ADSB_VEHICLE`, for a traffic receiver's port; the ground station links
/// use `Parser` (MAVLink 2, the messages of [`known_crc_extra`]), whose
/// code the traffic paths do not reach.
pub struct Parser<const TRAFFIC: bool = false> {
    buf: [u8; MAX_FRAME_LEN + 13],
    n: usize,
    dropped: u32,
    /// `TRAFFIC` only (never written otherwise): frames of an unknown
    /// message skipped whole, frames whose CRC failed, and the last of
    /// either (start byte << 24 | message id, bit 23 set for a CRC failure).
    unknown: u32,
    crc_failed: u32,
    last_rejected: u32,
}

/// The parser of a traffic receiver's port: MAVLink 1 and 2, the known
/// messages and `ADSB_VEHICLE`.
pub type TrafficParser = Parser<true>;

impl Default for Parser {
    fn default() -> Self {
        Self::new()
    }
}

impl Parser {
    /// An empty parser.
    #[must_use]
    pub const fn new() -> Self {
        Self::empty()
    }
}

impl TrafficParser {
    /// An empty parser for a traffic receiver's port.
    #[must_use]
    pub const fn traffic() -> Self {
        Self::empty()
    }
}

impl<const TRAFFIC: bool> Parser<TRAFFIC> {
    const fn empty() -> Self {
        Self {
            buf: [0; MAX_FRAME_LEN + 13],
            n: 0,
            dropped: 0,
            unknown: 0,
            crc_failed: 0,
            last_rejected: 0,
        }
    }

    const fn is_stx(b: u8) -> bool {
        b == STX_V2 || (TRAFFIC && b == STX_V1)
    }

    const fn extra(msgid: u32) -> Option<u8> {
        match known_crc_extra(msgid) {
            Some(e) => Some(e),
            None if TRAFFIC && msgid == AdsbVehicle::ID => Some(AdsbVehicle::CRC_EXTRA),
            None => None,
        }
    }

    /// Number of skipped bytes (not part of a frame or not validated).
    #[must_use]
    pub const fn dropped(&self) -> u32 {
        self.dropped
    }

    /// Traffic port only: frames of a message this parser does not know,
    /// skipped whole (a receiver's own status messages land here).
    #[must_use]
    pub const fn unknown(&self) -> u32 {
        self.unknown
    }

    /// Traffic port only: frames whose CRC failed (a known message id with
    /// another definition, or a corrupt frame).
    #[must_use]
    pub const fn crc_failed(&self) -> u32 {
        self.crc_failed
    }

    /// Traffic port only: the last frame skipped or refused, as (start
    /// byte, message id, CRC failed); `None` before the first.
    #[must_use]
    pub const fn last_rejected(&self) -> Option<(u8, u32, bool)> {
        let v = self.last_rejected;
        if v == 0 {
            return None;
        }
        Some(((v >> 24) as u8, v & 0x7F_FFFF, v & 0x80_0000 != 0))
    }

    fn reject(&mut self, msgid: u32, crc_failed: bool) {
        if TRAFFIC {
            if crc_failed {
                self.crc_failed = self.crc_failed.wrapping_add(1);
            } else {
                self.unknown = self.unknown.wrapping_add(1);
            }
            self.last_rejected = (u32::from(self.buf[0]) << 24)
                | (msgid & 0x7F_FFFF)
                | if crc_failed { 0x80_0000 } else { 0 };
        }
    }

    /// Bytes held for a frame not complete yet (0: between frames).
    #[must_use]
    pub const fn pending(&self) -> usize {
        self.n
    }

    /// Adds a byte; returns the completed valid frame.
    pub fn push(&mut self, b: u8) -> Option<Frame> {
        if self.n == 0 && !Self::is_stx(b) {
            self.dropped = self.dropped.saturating_add(1);
            return None;
        }
        if self.n < self.buf.len() {
            self.buf[self.n] = b;
            self.n += 1;
        }
        self.poll()
    }

    /// Returns a completed frame in the buffer, if there is one (without
    /// waiting for a new byte). After a datagram/read it must be called until
    /// it returns `None`: one read can bring several frames.
    pub fn poll(&mut self) -> Option<Frame> {
        loop {
            match self.try_frame() {
                Step::Frame(f) => return Some(f),
                Step::NeedMore => return None,
                Step::Skipped => {}
                // Wrong sync: shift by one byte and rescan the buffer at
                // once (complete frames may already be inside).
                Step::Bad => self.resync(1),
            }
        }
    }

    /// The datagram (UDP) is over: a half-received candidate frame can no
    /// longer be completed and is dropped; the frames left in the buffer come
    /// back in order. Called until it returns `None`.
    ///
    /// In MAVLink over UDP a frame is not split across two datagrams. If a
    /// wrong `0xFD` in garbage claims a large length, the stream parser waits
    /// for that many bytes; this wait is cut at the datagram boundary.
    pub fn end_of_datagram(&mut self) -> Option<Frame> {
        loop {
            match self.try_frame() {
                Step::Frame(f) => return Some(f),
                Step::NeedMore if self.n == 0 => return None,
                Step::Skipped => {}
                Step::NeedMore | Step::Bad => self.resync(1),
            }
        }
    }

    fn try_frame(&mut self) -> Step {
        if self.n == 0 {
            return Step::NeedMore;
        }
        if TRAFFIC && self.buf[0] == STX_V1 {
            return self.try_frame_v1();
        }
        if self.buf[0] != STX_V2 {
            return Step::Bad;
        }
        if self.n < HEADER_LEN {
            return Step::NeedMore;
        }
        let len = usize::from(self.buf[1]);
        let sig = if self.buf[2] & INCOMPAT_SIGNED != 0 {
            13
        } else {
            0
        };
        if self.buf[2] & !INCOMPAT_SIGNED != 0 {
            // MAVLink 2: a frame with an incompatibility flag the receiver
            // does not know is not to be read.
            return Step::Bad;
        }
        let total = HEADER_LEN + len + 2 + sig;
        if self.n < total {
            return Step::NeedMore;
        }
        let msgid = u32::from_le_bytes([self.buf[7], self.buf[8], self.buf[9], 0]);
        let Some(extra) = Self::extra(msgid) else {
            // A message this build does not know cannot be checked. Stepping
            // one byte into it takes an STX inside its payload for a header
            // and waits for the length that claims, holding back the frames
            // behind it. A frame-shaped run followed by the next STX is
            // dropped whole; the byte after it decides.
            return self.skip_unknown(total, msgid);
        };
        let c = crc_accumulate(extra, crc(&self.buf[1..HEADER_LEN + len]));
        if c.to_le_bytes() != [self.buf[HEADER_LEN + len], self.buf[HEADER_LEN + len + 1]] {
            self.reject(msgid, true);
            return Step::Bad;
        }
        let mut payload = [0u8; 255];
        payload[..len].copy_from_slice(&self.buf[HEADER_LEN..HEADER_LEN + len]);
        let f = Frame {
            seq: self.buf[4],
            from: Endpoint {
                sysid: self.buf[5],
                compid: self.buf[6],
            },
            msgid,
            payload,
            len: self.buf[1],
        };
        let rest = self.n - total;
        self.buf.copy_within(total..self.n, 0);
        self.n = rest;
        Step::Frame(f)
    }

    /// An unknown message of `total` bytes: dropped whole when the next
    /// byte starts a frame, else a wrong sync.
    fn skip_unknown(&mut self, total: usize, msgid: u32) -> Step {
        match self.buf[..self.n].get(total) {
            // (A frame that fills the buffer has no byte after it.)
            None if total < self.buf.len() => Step::NeedMore,
            Some(&b) if Self::is_stx(b) => {
                self.reject(msgid, false);
                self.dropped = self.dropped.saturating_add(1);
                self.buf.copy_within(total..self.n, 0);
                self.n -= total;
                Step::Skipped
            }
            _ => Step::Bad,
        }
    }

    /// A MAVLink 1 frame at the start of the buffer: the payload is never
    /// truncated, the message id is one byte, there are no flags.
    fn try_frame_v1(&mut self) -> Step {
        if self.n < HEADER_LEN_V1 {
            return Step::NeedMore;
        }
        let len = usize::from(self.buf[1]);
        let total = HEADER_LEN_V1 + len + 2;
        if self.n < total {
            return Step::NeedMore;
        }
        let msgid = u32::from(self.buf[5]);
        let Some(extra) = Self::extra(msgid) else {
            return self.skip_unknown(total, msgid);
        };
        let end = HEADER_LEN_V1 + len;
        let c = crc_accumulate(extra, crc(&self.buf[1..end]));
        if c.to_le_bytes() != [self.buf[end], self.buf[end + 1]] {
            self.reject(msgid, true);
            return Step::Bad;
        }
        let mut payload = [0u8; 255];
        payload[..len].copy_from_slice(&self.buf[HEADER_LEN_V1..end]);
        let f = Frame {
            seq: self.buf[2],
            from: Endpoint {
                sysid: self.buf[3],
                compid: self.buf[4],
            },
            msgid,
            payload,
            len: self.buf[1],
        };
        let rest = self.n - total;
        self.buf.copy_within(total..self.n, 0);
        self.n = rest;
        Step::Frame(f)
    }

    fn resync(&mut self, skip: usize) {
        let skip = skip.min(self.n);
        self.dropped = self.dropped.saturating_add(1);
        self.buf.copy_within(skip..self.n, 0);
        self.n -= skip;
        // Discard up to the next STX in the remaining bytes.
        let next = self.buf[..self.n].iter().position(|&b| Self::is_stx(b));
        match next {
            Some(i) => {
                self.dropped = self
                    .dropped
                    .saturating_add(u32::try_from(i).unwrap_or(u32::MAX));
                self.buf.copy_within(i..self.n, 0);
                self.n -= i;
            }
            None => {
                self.dropped = self
                    .dropped
                    .saturating_add(u32::try_from(self.n).unwrap_or(u32::MAX));
                self.n = 0;
            }
        }
    }
}

// Frame (~270 B) is short-lived on the stack; boxing it would need allocation.
#[allow(
    clippy::large_enum_variant,
    reason = "no allocation; the value is consumed at once"
)]
enum Step {
    Frame(Frame),
    NeedMore,
    /// An unknown message was dropped whole: look again.
    Skipped,
    Bad,
}
