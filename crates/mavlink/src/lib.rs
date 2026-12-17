// SPDX-License-Identifier: BSD-3-Clause
//! MAVLink 2 (plan §5.7: the primary protocol; compatibility with the
//! QGroundControl, Mission Planner and MAVSDK ecosystem).
//!
//! Written from the specification (mavlink.io "Packet Serialization" and the
//! `common.xml` message definitions, MIT); no generated code and no other
//! autopilot's MAVLink layer was used. Only the messages Oxipilot needs are
//! present.
//!
//! # Frame (v2, unsigned)
//!
//! ```text
//! 0xFD | len | incompat | compat | seq | sysid | compid | msgid (3, LE) | payload | CRC (2, LE)
//! ```
//!
//! CRC: CRC-16/MCRF4XX (X.25), from `len` to the end of the payload, followed
//! by the message's `CRC_EXTRA` byte. The trailing zero bytes of the payload
//! are truncated (at least 1 byte is left); the receiver fills the missing
//! bytes with zeros.
//!
//! The `CRC_EXTRA` values were not written from memory: they are computed from
//! the field definitions with the algorithm in the specification, and their
//! equality with the constants is tested ([`crc_extra`]).
#![no_std]
#![forbid(unsafe_code)]
#![deny(missing_docs)]

/// The MAVLink 2 start byte.
pub const STX_V2: u8 = 0xFD;
/// The MAVLink 1 start byte (read only by [`TrafficParser`]).
pub const STX_V1: u8 = 0xFE;
/// MAVLink 1 header length (STX included): STX, len, seq, sysid, compid, msgid.
const HEADER_LEN_V1: usize = 6;
/// Header length (STX included).
pub const HEADER_LEN: usize = 10;
/// The largest frame (unsigned): header + 255 payload + CRC.
pub const MAX_FRAME_LEN: usize = HEADER_LEN + 255 + 2;
/// The signature flag (`incompat_flags`); signed frames carry 13 more bytes.
pub const INCOMPAT_SIGNED: u8 = 0x01;

/// Adds a byte to the CRC-16/MCRF4XX.
#[must_use]
#[allow(
    clippy::cast_possible_truncation,
    reason = "the algorithm uses the low byte"
)]
pub const fn crc_accumulate(b: u8, crc: u16) -> u16 {
    let mut tmp = b ^ (crc as u8);
    tmp ^= tmp << 4;
    (crc >> 8) ^ ((tmp as u16) << 8) ^ ((tmp as u16) << 3) ^ ((tmp as u16) >> 4)
}

/// The CRC of a byte sequence (initial value `0xFFFF`).
#[must_use]
pub fn crc(data: &[u8]) -> u16 {
    data.iter().fold(0xFFFF, |c, &b| crc_accumulate(b, c))
}

/// `CRC_EXTRA` from a message definition (the algorithm in the specification).
///
/// `fields`: the fields in wire order (decreasing by size; extensions
/// excluded), `(C type, name, array length; 0 = not an array)`.
#[must_use]
pub fn crc_extra(name: &str, fields: &[(&str, &str, u8)]) -> u8 {
    let mut c = 0xFFFF;
    for b in name.bytes().chain(core::iter::once(b' ')) {
        c = crc_accumulate(b, c);
    }
    for (ty, field, arr) in fields {
        for b in ty.bytes().chain(core::iter::once(b' ')) {
            c = crc_accumulate(b, c);
        }
        for b in field.bytes().chain(core::iter::once(b' ')) {
            c = crc_accumulate(b, c);
        }
        if *arr > 0 {
            c = crc_accumulate(*arr, c);
        }
    }
    let [lo, hi] = c.to_le_bytes();
    lo ^ hi
}

/// A MAVLink message.
pub trait Message: Sized {
    /// Message id.
    const ID: u32;
    /// The CRC_EXTRA byte.
    const CRC_EXTRA: u8;
    /// Full payload length without extensions.
    const LEN: usize;
    /// Writes the payload (`out` is at least `LEN` bytes).
    fn write(&self, out: &mut [u8]);
    /// Reads the payload. `p` can be short (trailing zeros truncated); missing
    /// bytes count as zero.
    fn read(p: &[u8]) -> Self;
}

/// Sender identity.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Endpoint {
    /// System id (the vehicle).
    pub sysid: u8,
    /// Component id (1: autopilot).
    pub compid: u8,
}

/// Frames the message; returns the number of bytes written into `out`.
pub fn encode<M: Message>(m: &M, seq: u8, from: Endpoint, out: &mut [u8; MAX_FRAME_LEN]) -> usize {
    let mut payload = [0u8; 255];
    m.write(&mut payload);
    // Trailing zeros are truncated; at least one byte is left.
    let mut len = M::LEN.min(255);
    while len > 1 && payload[len - 1] == 0 {
        len -= 1;
    }
    let id = M::ID.to_le_bytes();
    out[0] = STX_V2;
    out[1] = u8::try_from(len).unwrap_or(u8::MAX);
    out[2] = 0;
    out[3] = 0;
    out[4] = seq;
    out[5] = from.sysid;
    out[6] = from.compid;
    out[7..10].copy_from_slice(&id[..3]);
    out[HEADER_LEN..HEADER_LEN + len].copy_from_slice(&payload[..len]);
    let c = crc_accumulate(M::CRC_EXTRA, crc(&out[1..HEADER_LEN + len]));
    out[HEADER_LEN + len..HEADER_LEN + len + 2].copy_from_slice(&c.to_le_bytes());
    HEADER_LEN + len + 2
}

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

// ------------------------------------------------------------ messages

struct W<'a>(&'a mut [u8], usize);
impl W<'_> {
    fn b(&mut self, x: &[u8]) {
        self.0[self.1..self.1 + x.len()].copy_from_slice(x);
        self.1 += x.len();
    }
}

/// Reads a short payload after filling it out with zeros.
struct R<'a>(&'a [u8], usize);
impl R<'_> {
    fn take<const K: usize>(&mut self) -> [u8; K] {
        let mut a = [0u8; K];
        for (i, x) in a.iter_mut().enumerate() {
            *x = self.0.get(self.1 + i).copied().unwrap_or(0);
        }
        self.1 += K;
        a
    }
}

macro_rules! msg {
    // `@plain`: the message is also `oxi_plain::Plain` with the feature
    // `plain` (a topic that may cross images, ADR-0031 P6).
    (@plain $($rest:tt)*) => {
        msg!(#[cfg_attr(feature = "plain", derive(oxi_plain::Plain))] $($rest)*);
    };
    (
        $(#[$doc:meta])* $name:ident, id = $id:literal, crc = $crc:literal, len = $len:literal,
        { $( $(#[$fdoc:meta])* $f:ident : $t:ty ),* $(,)? }
    ) => {
        $(#[$doc])*
        #[derive(Clone, Copy, PartialEq, Debug, Default)]
        pub struct $name {
            $( $(#[$fdoc])* pub $f: $t, )*
        }
        impl Message for $name {
            const ID: u32 = $id;
            const CRC_EXTRA: u8 = $crc;
            const LEN: usize = $len;
            fn write(&self, out: &mut [u8]) {
                let mut w = W(out, 0);
                $( w.b(&self.$f.to_le_bytes()); )*
            }
            fn read(p: &[u8]) -> Self {
                let mut r = R(p, 0);
                Self { $( $f: <$t>::from_le_bytes(r.take()), )* }
            }
        }
    };
}

msg!(
    /// SYS_STATUS (#1): sensor bits, load and the battery; the extension
    /// fields are not sent. Unknown values as the specification says:
    /// `voltage_battery` `u16::MAX`, `current_battery` -1,
    /// `battery_remaining` -1.
    SysStatus, id = 1, crc = 124, len = 31, {
        /// Sensors present (`MAV_SYS_STATUS_SENSOR` bits).
        onboard_control_sensors_present: u32,
        /// Sensors enabled.
        onboard_control_sensors_enabled: u32,
        /// Sensors healthy.
        onboard_control_sensors_health: u32,
        /// Main loop load, 0..1000 (per mille).
        load: u16,
        /// Battery voltage, mV (`u16::MAX`: unknown).
        voltage_battery: u16,
        /// Battery current, 10 mA (-1: not measured).
        current_battery: i16,
        /// Communication drop rate, 0.01 %.
        drop_rate_comm: u16,
        /// Communication errors.
        errors_comm: u16,
        /// Autopilot-specific error count 1.
        errors_count1: u16,
        /// Autopilot-specific error count 2.
        errors_count2: u16,
        /// Autopilot-specific error count 3.
        errors_count3: u16,
        /// Autopilot-specific error count 4.
        errors_count4: u16,
        /// Remaining battery, % (-1: not estimated).
        battery_remaining: i8,
    }
);

impl SysStatus {
    /// `MAV_SYS_STATUS_SENSOR_3D_GYRO`.
    pub const SENSOR_GYRO: u32 = 1 << 0;
    /// `MAV_SYS_STATUS_SENSOR_3D_ACCEL`.
    pub const SENSOR_ACCEL: u32 = 1 << 1;
    /// `MAV_SYS_STATUS_SENSOR_3D_MAG`.
    pub const SENSOR_MAG: u32 = 1 << 2;
    /// `MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE` (the barometer).
    pub const SENSOR_BARO: u32 = 1 << 3;
    /// `MAV_SYS_STATUS_SENSOR_GPS`.
    pub const SENSOR_GPS: u32 = 1 << 5;
    /// `MAV_SYS_STATUS_SENSOR_RC_RECEIVER`.
    pub const SENSOR_RC_RECEIVER: u32 = 1 << 16;
    /// `MAV_SYS_STATUS_AHRS`: the attitude estimate.
    pub const SENSOR_AHRS: u32 = 1 << 21;
    /// `MAV_SYS_STATUS_LOGGING`: the on-board log.
    pub const SENSOR_LOGGING: u32 = 1 << 24;
    /// `MAV_SYS_STATUS_SENSOR_BATTERY`.
    pub const SENSOR_BATTERY: u32 = 1 << 25;
    /// `MAV_SYS_STATUS_PREARM_CHECK`: healthy when an arm request would be
    /// accepted now (always healthy while armed, as the definition says).
    pub const SENSOR_PREARM_CHECK: u32 = 1 << 28;

    /// The same report with sensor `bit` set as `state` says: `None`
    /// clears it (not on this vehicle), `Some(healthy)` makes it present
    /// and enabled, and healthy or not.
    #[must_use]
    pub const fn with_sensor(mut self, bit: u32, state: Option<bool>) -> Self {
        self.onboard_control_sensors_present &= !bit;
        self.onboard_control_sensors_enabled &= !bit;
        self.onboard_control_sensors_health &= !bit;
        if let Some(healthy) = state {
            self.onboard_control_sensors_present |= bit;
            self.onboard_control_sensors_enabled |= bit;
            if healthy {
                self.onboard_control_sensors_health |= bit;
            }
        }
        self
    }

    /// The same report with the main loop load from a percentage (`None`:
    /// not measured yet, sent as 0); clamped to 0..=1000 per mille.
    #[must_use]
    pub fn with_load_percent(mut self, percent: Option<u32>) -> Self {
        self.load = percent.map_or(0, |p| {
            u16::try_from(p.saturating_mul(10).min(1000)).unwrap_or(1000)
        });
        self
    }

    /// Battery fields from a pack voltage and current (`None`: unknown or
    /// not measured), everything else zero; the remaining charge is not
    /// estimated (-1).
    #[must_use]
    pub fn battery(voltage_v: Option<f32>, current_a: Option<f32>) -> Self {
        #[allow(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            reason = "clamped to the field range"
        )]
        let mv = voltage_v
            .filter(|v| v.is_finite() && *v >= 0.0)
            .map_or(u16::MAX, |v| (v * 1000.0 + 0.5).min(65_534.0) as u16);
        #[allow(
            clippy::cast_possible_truncation,
            reason = "clamped to the field range"
        )]
        let ca = current_a
            .filter(|a| a.is_finite())
            .map_or(-1, |a| (a * 100.0 + 0.5).clamp(0.0, 32_767.0) as i16);
        let present = if mv != u16::MAX {
            Self::SENSOR_BATTERY
        } else {
            0
        };
        Self {
            onboard_control_sensors_present: present,
            onboard_control_sensors_enabled: present,
            onboard_control_sensors_health: present,
            voltage_battery: mv,
            current_battery: ca,
            battery_remaining: -1,
            ..Self::default()
        }
    }
}

msg!(
    /// SERVO_OUTPUT_RAW (#36): what goes to the sixteen outputs, us
    /// (1000 = stop/idle .. 2000 = full); outputs 9..16 are the extension
    /// fields (not in `CRC_EXTRA`).
    ServoOutputRaw, id = 36, crc = 222, len = 37, {
        /// Since boot, us (wraps).
        time_usec: u32,
        /// Output 1, us.
        servo1_raw: u16,
        /// Output 2, us.
        servo2_raw: u16,
        /// Output 3, us.
        servo3_raw: u16,
        /// Output 4, us.
        servo4_raw: u16,
        /// Output 5, us.
        servo5_raw: u16,
        /// Output 6, us.
        servo6_raw: u16,
        /// Output 7, us.
        servo7_raw: u16,
        /// Output 8, us.
        servo8_raw: u16,
        /// Output bank (0: outputs 1..16).
        port: u8,
        /// Output 9, us (extension).
        servo9_raw: u16,
        /// Output 10, us (extension).
        servo10_raw: u16,
        /// Output 11, us (extension).
        servo11_raw: u16,
        /// Output 12, us (extension).
        servo12_raw: u16,
        /// Output 13, us (extension).
        servo13_raw: u16,
        /// Output 14, us (extension).
        servo14_raw: u16,
        /// Output 15, us (extension).
        servo15_raw: u16,
        /// Output 16, us (extension).
        servo16_raw: u16,
    }
);

msg!(
    /// ESC_STATUS (#291): rpm, voltage and current of four ESCs from
    /// `index` on (the arrays of the definition, written element by
    /// element: the same bytes). Oxipilot fills the rpm from bidirectional
    /// DShot (ADR-0025) and sends voltage and current as 0 (not measured).
    EscStatus, id = 291, crc = 10, len = 57, {
        /// Since boot, us.
        time_usec: u64,
        /// Motor rpm, ESC `index` (mechanical, `MOT_POLES`).
        rpm0: i32,
        /// Motor rpm, ESC `index + 1`.
        rpm1: i32,
        /// Motor rpm, ESC `index + 2`.
        rpm2: i32,
        /// Motor rpm, ESC `index + 3`.
        rpm3: i32,
        /// Voltage, ESC `index`, V.
        voltage0: f32,
        /// Voltage, ESC `index + 1`, V.
        voltage1: f32,
        /// Voltage, ESC `index + 2`, V.
        voltage2: f32,
        /// Voltage, ESC `index + 3`, V.
        voltage3: f32,
        /// Current, ESC `index`, A.
        current0: f32,
        /// Current, ESC `index + 1`, A.
        current1: f32,
        /// Current, ESC `index + 2`, A.
        current2: f32,
        /// Current, ESC `index + 3`, A.
        current3: f32,
        /// The first ESC in this message.
        index: u8,
    }
);

msg!(
    @plain
    /// GPS_RAW_INT (#24): the GNSS receiver's own solution (not the
    /// estimate), with the accuracy extensions.
    GpsRawInt, id = 24, crc = 24, len = 52, {
        /// UTC (Unix epoch) when known, else since boot, us.
        time_usec: u64,
        /// Latitude, 1e-7 degree.
        lat: i32,
        /// Longitude, 1e-7 degree.
        lon: i32,
        /// Altitude above mean sea level, mm.
        alt: i32,
        /// Horizontal dilution of precision, 0.01 (`u16::MAX`: unknown).
        eph: u16,
        /// Vertical dilution of precision, 0.01 (`u16::MAX`: unknown).
        epv: u16,
        /// Ground speed, cm/s (`u16::MAX`: unknown).
        vel: u16,
        /// Course over ground, centidegrees 0..35999 (`u16::MAX`: unknown).
        cog: u16,
        /// `GPS_FIX_TYPE`: 0 no GPS, 1 no fix, 2 2D, 3 3D, 4 DGPS, 5 RTK
        /// float, 6 RTK fixed.
        fix_type: u8,
        /// Satellites used (`u8::MAX`: unknown).
        satellites_visible: u8,
        /// Extension: altitude above the WGS84 ellipsoid, mm.
        alt_ellipsoid: i32,
        /// Extension: horizontal position accuracy, mm.
        h_acc: u32,
        /// Extension: vertical position accuracy, mm.
        v_acc: u32,
        /// Extension: speed accuracy, mm/s.
        vel_acc: u32,
        /// Extension: heading accuracy, degE5 (0: none).
        hdg_acc: u32,
        /// Extension: yaw from a dual antenna, cdeg (0: none).
        yaw: u16,
    }
);

msg!(
    /// RC_CHANNELS (#65): the receiver's channels as the vehicle sees them.
    RcChannels, id = 65, crc = 118, len = 42, {
        /// Since boot, ms.
        time_boot_ms: u32,
        /// Channel 1, us (`u16::MAX`: unused).
        chan1_raw: u16,
        /// Channel 2, us (`u16::MAX`: unused).
        chan2_raw: u16,
        /// Channel 3, us (`u16::MAX`: unused).
        chan3_raw: u16,
        /// Channel 4, us (`u16::MAX`: unused).
        chan4_raw: u16,
        /// Channel 5, us (`u16::MAX`: unused).
        chan5_raw: u16,
        /// Channel 6, us (`u16::MAX`: unused).
        chan6_raw: u16,
        /// Channel 7, us (`u16::MAX`: unused).
        chan7_raw: u16,
        /// Channel 8, us (`u16::MAX`: unused).
        chan8_raw: u16,
        /// Channel 9, us (`u16::MAX`: unused).
        chan9_raw: u16,
        /// Channel 10, us (`u16::MAX`: unused).
        chan10_raw: u16,
        /// Channel 11, us (`u16::MAX`: unused).
        chan11_raw: u16,
        /// Channel 12, us (`u16::MAX`: unused).
        chan12_raw: u16,
        /// Channel 13, us (`u16::MAX`: unused).
        chan13_raw: u16,
        /// Channel 14, us (`u16::MAX`: unused).
        chan14_raw: u16,
        /// Channel 15, us (`u16::MAX`: unused).
        chan15_raw: u16,
        /// Channel 16, us (`u16::MAX`: unused).
        chan16_raw: u16,
        /// Channel 17, us (`u16::MAX`: unused).
        chan17_raw: u16,
        /// Channel 18, us (`u16::MAX`: unused).
        chan18_raw: u16,
        /// Channels the receiver delivers (0: no RC).
        chancount: u8,
        /// Link quality 0..=254 (255: unknown).
        rssi: u8,
    }
);

msg!(
    /// HEARTBEAT (#0): vehicle type, mode, arm state; 1 Hz.
    Heartbeat, id = 0, crc = 50, len = 9, {
        /// Autopilot-specific mode (Oxipilot: the [`custom_mode`] mapping).
        custom_mode: u32,
        /// `MAV_TYPE` (2: quadrotor, 6: GCS).
        mav_type: u8,
        /// `MAV_AUTOPILOT` (0: generic).
        autopilot: u8,
        /// `MAV_MODE_FLAG` bits.
        base_mode: u8,
        /// `MAV_STATE`.
        system_status: u8,
        /// MAVLink version (3).
        mavlink_version: u8,
    }
);

msg!(
    /// SET_MODE (#11).
    SetMode, id = 11, crc = 89, len = 6, {
        /// Autopilot-specific mode.
        custom_mode: u32,
        /// Target system.
        target_system: u8,
        /// `MAV_MODE_FLAG` bits.
        base_mode: u8,
    }
);

msg!(
    /// ATTITUDE (#30): attitude (rad) and angular rate (rad/s), NED/FRD.
    Attitude, id = 30, crc = 39, len = 28, {
        /// Since boot, ms.
        time_boot_ms: u32,
        /// Roll, rad.
        roll: f32,
        /// Pitch, rad.
        pitch: f32,
        /// Yaw, rad.
        yaw: f32,
        /// Roll rate, rad/s.
        rollspeed: f32,
        /// Pitch rate, rad/s.
        pitchspeed: f32,
        /// Yaw rate, rad/s.
        yawspeed: f32,
    }
);

msg!(
    /// GLOBAL_POSITION_INT (#33): the estimated global position.
    GlobalPositionInt, id = 33, crc = 104, len = 28, {
        /// Since boot, ms.
        time_boot_ms: u32,
        /// Latitude, 1e-7 degree.
        lat: i32,
        /// Longitude, 1e-7 degree.
        lon: i32,
        /// Altitude above mean sea level (the ellipsoid here), mm.
        alt: i32,
        /// Altitude relative to the takeoff point, mm.
        relative_alt: i32,
        /// North velocity, cm/s.
        vx: i16,
        /// East velocity, cm/s.
        vy: i16,
        /// Down velocity, cm/s.
        vz: i16,
        /// Heading, centidegrees (0..35999; 65535 if unknown).
        hdg: u16,
    }
);

msg!(
    /// LOCAL_POSITION_NED (#32): the estimated position and velocity in
    /// the local NED frame, relative to the estimator's origin. A value
    /// the estimate does not have is NaN (the board without GNSS knows
    /// its height, not where it is horizontally).
    LocalPositionNed, id = 32, crc = 185, len = 28, {
        /// Since boot, ms.
        time_boot_ms: u32,
        /// North, m.
        x: f32,
        /// East, m.
        y: f32,
        /// Down, m (minus the height above the origin).
        z: f32,
        /// North velocity, m/s.
        vx: f32,
        /// East velocity, m/s.
        vy: f32,
        /// Down velocity, m/s.
        vz: f32,
    }
);

impl CommandLong {
    /// `SET_MODE` as the `COMMAND_LONG` `DO_SET_MODE` it means (param1
    /// `base_mode`, param2 `custom_mode`), so a vehicle has one mode
    /// handler for both (PX4 does the same). `custom_mode` values above
    /// 2^24 lose precision in the `f32`; no mode number is that large.
    #[must_use]
    pub fn from_set_mode(m: &SetMode) -> Self {
        #[allow(
            clippy::cast_precision_loss,
            reason = "mode numbers are small; a huge one stays out of range"
        )]
        let custom = m.custom_mode as f32;
        Self {
            param1: f32::from(m.base_mode),
            param2: custom,
            command: cmd::DO_SET_MODE,
            target_system: m.target_system,
            ..Self::default()
        }
    }
}

msg!(
    /// MANUAL_CONTROL (#69): the ground station joystick (extensions omitted).
    ManualControl, id = 69, crc = 243, len = 11, {
        /// Pitch (forward +), -1000..1000.
        x: i16,
        /// Roll (right +), -1000..1000.
        y: i16,
        /// Throttle, 0..1000.
        z: i16,
        /// Yaw (clockwise +), -1000..1000.
        r: i16,
        /// Buttons.
        buttons: u16,
        /// Target system.
        target: u8,
    }
);

impl ManualControl {
    /// The joystick as four RC channels (AETR, µs, 1000..2000): roll from
    /// `y`, pitch from `x` (forward = stick up), throttle from `z`
    /// (0..1000), yaw from `r` (clockwise). Out-of-range axes are clamped.
    /// An axis at `i16::MAX` is MAVLink's "this axis is invalid": it reads
    /// as the stick let go (centred; the throttle at the bottom), never as
    /// full deflection.
    #[must_use]
    pub fn sticks(&self) -> [u16; 4] {
        let ch = |v: i32| u16::try_from(v.clamp(1000, 2000)).unwrap_or(1500);
        let axis = |v: i16| if v == i16::MAX { 0 } else { i32::from(v) };
        [
            ch(1500 + axis(self.y) / 2),
            ch(1500 + axis(self.x) / 2),
            ch(1000 + axis(self.z)),
            ch(1500 + axis(self.r) / 2),
        ]
    }
}

msg!(
    /// COMMAND_LONG (#76).
    CommandLong, id = 76, crc = 152, len = 33, {
        /// Parameter 1.
        param1: f32,
        /// Parameter 2.
        param2: f32,
        /// Parameter 3.
        param3: f32,
        /// Parameter 4.
        param4: f32,
        /// Parameter 5.
        param5: f32,
        /// Parameter 6.
        param6: f32,
        /// Parameter 7.
        param7: f32,
        /// `MAV_CMD`.
        command: u16,
        /// Target system.
        target_system: u8,
        /// Target component.
        target_component: u8,
        /// Confirmation counter.
        confirmation: u8,
    }
);

msg!(
    /// COMMAND_INT (#75): a command whose position is integer latitude
    /// and longitude (`DO_REPOSITION` from a map).
    CommandInt, id = 75, crc = 158, len = 35, {
        /// Parameter 1.
        param1: f32,
        /// Parameter 2.
        param2: f32,
        /// Parameter 3.
        param3: f32,
        /// Parameter 4.
        param4: f32,
        /// Latitude, 1e-7 degree (`INT32_MAX`: not used).
        x: i32,
        /// Longitude, 1e-7 degree (`INT32_MAX`: not used).
        y: i32,
        /// Altitude, m, in `frame` (NaN: not used).
        z: f32,
        /// `MAV_CMD`.
        command: u16,
        /// Target system.
        target_system: u8,
        /// Target component.
        target_component: u8,
        /// `MAV_FRAME` of `x`, `y`, `z`.
        frame: u8,
        /// Not used (0).
        current: u8,
        /// Not used (0).
        autocontinue: u8,
    }
);

impl CommandInt {
    /// The same command as a `COMMAND_LONG` (param5/6 the latitude and
    /// longitude in degrees, param7 the altitude), for the commands that
    /// take no position: one handler for both forms, as PX4 has.
    #[must_use]
    pub fn to_long(&self) -> CommandLong {
        #[allow(
            clippy::cast_precision_loss,
            reason = "a position command is decoded from the integers, not from these"
        )]
        let deg = |v: i32| v as f32 * 1e-7;
        CommandLong {
            param1: self.param1,
            param2: self.param2,
            param3: self.param3,
            param4: self.param4,
            param5: deg(self.x),
            param6: deg(self.y),
            param7: self.z,
            command: self.command,
            target_system: self.target_system,
            target_component: self.target_component,
            confirmation: 0,
        }
    }
}

msg!(
    /// COMMAND_ACK (#77) (extensions omitted).
    CommandAck, id = 77, crc = 143, len = 3, {
        /// The `MAV_CMD` being answered.
        command: u16,
        /// `MAV_RESULT`.
        result: u8,
    }
);

/// A fixed 16-byte, NUL-padded name (`char[16]`, e.g. `param_id`).
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Name16(pub [u8; 16]);

impl Name16 {
    /// From an ASCII name; longer names are cut at 16 bytes.
    #[must_use]
    pub fn from_name(name: &str) -> Self {
        let mut b = [0u8; 16];
        for (d, s) in b.iter_mut().zip(name.bytes()) {
            *d = s;
        }
        Self(b)
    }

    /// The name without padding; `None` if not UTF-8.
    #[must_use]
    pub fn as_str(&self) -> Option<&str> {
        let end = self.0.iter().position(|&c| c == 0).unwrap_or(16);
        core::str::from_utf8(&self.0[..end]).ok()
    }

    // Wire helpers used by `msg!` (same names as the integer methods).
    const fn to_le_bytes(self) -> [u8; 16] {
        self.0
    }
    const fn from_le_bytes(b: [u8; 16]) -> Self {
        Self(b)
    }
}

msg!(
    /// PARAM_REQUEST_READ (#20): one parameter by name or index.
    ParamRequestRead, id = 20, crc = 214, len = 20, {
        /// Index, or -1 to use `param_id`.
        param_index: i16,
        /// Target system.
        target_system: u8,
        /// Target component.
        target_component: u8,
        /// Name.
        param_id: Name16,
    }
);

msg!(
    /// PARAM_REQUEST_LIST (#21): all parameters.
    ParamRequestList, id = 21, crc = 159, len = 2, {
        /// Target system.
        target_system: u8,
        /// Target component.
        target_component: u8,
    }
);

msg!(
    /// PARAM_VALUE (#22): one parameter, sent on request or after a change.
    ParamValue, id = 22, crc = 220, len = 25, {
        /// Value (see [`param_type`] for integer encoding).
        param_value: f32,
        /// Number of parameters.
        param_count: u16,
        /// Index of this parameter.
        param_index: u16,
        /// Name.
        param_id: Name16,
        /// `MAV_PARAM_TYPE`.
        param_type: u8,
    }
);

msg!(
    /// PARAM_SET (#23): request to change a parameter; answered with
    /// PARAM_VALUE carrying the value now in effect.
    ParamSet, id = 23, crc = 168, len = 23, {
        /// Requested value.
        param_value: f32,
        /// Target system.
        target_system: u8,
        /// Target component.
        target_component: u8,
        /// Name.
        param_id: Name16,
        /// `MAV_PARAM_TYPE`.
        param_type: u8,
    }
);

msg!(
    /// MISSION_CURRENT (#42): item being flown (extensions omitted).
    MissionCurrent, id = 42, crc = 28, len = 2, {
        /// Sequence number.
        seq: u16,
    }
);

msg!(
    /// MISSION_REQUEST_LIST (#43): ground station asks for the mission.
    MissionRequestList, id = 43, crc = 132, len = 3, {
        /// Target system.
        target_system: u8,
        /// Target component.
        target_component: u8,
        /// `MAV_MISSION_TYPE` (extension; 0 = mission).
        mission_type: u8,
    }
);

msg!(
    /// MISSION_COUNT (#44): number of items (start of upload or download).
    MissionCount, id = 44, crc = 221, len = 5, {
        /// Number of items.
        count: u16,
        /// Target system.
        target_system: u8,
        /// Target component.
        target_component: u8,
        /// `MAV_MISSION_TYPE` (extension).
        mission_type: u8,
    }
);

msg!(
    /// MISSION_CLEAR_ALL (#45).
    MissionClearAll, id = 45, crc = 232, len = 3, {
        /// Target system.
        target_system: u8,
        /// Target component.
        target_component: u8,
        /// `MAV_MISSION_TYPE` (extension).
        mission_type: u8,
    }
);

msg!(
    /// MISSION_ACK (#47): end of a transfer, with `MAV_MISSION_RESULT`.
    MissionAck, id = 47, crc = 153, len = 4, {
        /// Target system.
        target_system: u8,
        /// Target component.
        target_component: u8,
        /// `MAV_MISSION_RESULT` ([`mission_result`]).
        result: u8,
        /// `MAV_MISSION_TYPE` (extension).
        mission_type: u8,
    }
);

msg!(
    /// MISSION_REQUEST_INT (#51): request item `seq`.
    MissionRequestInt, id = 51, crc = 196, len = 5, {
        /// Sequence number.
        seq: u16,
        /// Target system.
        target_system: u8,
        /// Target component.
        target_component: u8,
        /// `MAV_MISSION_TYPE` (extension).
        mission_type: u8,
    }
);

msg!(
    /// MISSION_ITEM_INT (#73): one item, positions as 1e-7 degree integers.
    MissionItemInt, id = 73, crc = 38, len = 38, {
        /// Command parameter 1 (waypoint: hold time, s).
        param1: f32,
        /// Command parameter 2 (waypoint: acceptance radius, m).
        param2: f32,
        /// Command parameter 3.
        param3: f32,
        /// Command parameter 4 (yaw).
        param4: f32,
        /// Latitude, 1e-7 degree.
        x: i32,
        /// Longitude, 1e-7 degree.
        y: i32,
        /// Altitude, m (frame dependent).
        z: f32,
        /// Sequence number.
        seq: u16,
        /// `MAV_CMD`.
        command: u16,
        /// Target system.
        target_system: u8,
        /// Target component.
        target_component: u8,
        /// `MAV_FRAME`.
        frame: u8,
        /// Current item flag.
        current: u8,
        /// Continue automatically.
        autocontinue: u8,
        /// `MAV_MISSION_TYPE` (extension).
        mission_type: u8,
    }
);

/// A fixed 50-byte, NUL-padded text (`char[50]`, STATUSTEXT).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Text50(pub [u8; 50]);

impl Default for Text50 {
    fn default() -> Self {
        Self([0; 50])
    }
}

impl Text50 {
    /// From ASCII text; longer text is cut at 50 bytes.
    #[must_use]
    pub fn from_text(text: &str) -> Self {
        let mut b = [0u8; 50];
        for (d, s) in b.iter_mut().zip(text.bytes()) {
            *d = s;
        }
        Self(b)
    }

    /// The text without padding; `None` if not UTF-8.
    #[must_use]
    pub fn as_str(&self) -> Option<&str> {
        let end = self.0.iter().position(|&c| c == 0).unwrap_or(50);
        core::str::from_utf8(&self.0[..end]).ok()
    }

    const fn to_le_bytes(self) -> [u8; 50] {
        self.0
    }
    const fn from_le_bytes(b: [u8; 50]) -> Self {
        Self(b)
    }
}

msg!(
    /// STATUSTEXT (#253): human-readable message to the ground station
    /// (extensions omitted).
    StatusText, id = 253, crc = 83, len = 51, {
        /// `MAV_SEVERITY` ([`severity`]).
        severity: u8,
        /// Text.
        text: Text50,
    }
);

/// A fixed 100-byte, NUL-padded text (`char[100]`, a URI).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Text100(pub [u8; 100]);

impl Default for Text100 {
    fn default() -> Self {
        Self([0; 100])
    }
}

impl Text100 {
    /// From ASCII text; longer text is cut at 100 bytes.
    #[must_use]
    pub fn from_text(text: &str) -> Self {
        let mut b = [0u8; 100];
        for (d, s) in b.iter_mut().zip(text.bytes()) {
            *d = s;
        }
        Self(b)
    }

    /// The text without padding; `None` if not UTF-8.
    #[must_use]
    pub fn as_str(&self) -> Option<&str> {
        let end = self.0.iter().position(|&c| c == 0).unwrap_or(100);
        core::str::from_utf8(&self.0[..end]).ok()
    }

    const fn to_le_bytes(self) -> [u8; 100] {
        self.0
    }
    const fn from_le_bytes(b: [u8; 100]) -> Self {
        Self(b)
    }
}

msg!(
    /// COMPONENT_METADATA (#397): where the component's general metadata
    /// file is and its CRC-32 (ADR-0043 6.2, ADR-0048 AO1); sent when
    /// `MAV_CMD_REQUEST_MESSAGE` asks for it.
    ComponentMetadata, id = 397, crc = 182, len = 108, {
        /// Time since boot, ms.
        time_boot_ms: u32,
        /// CRC-32 of the general metadata file.
        file_crc: u32,
        /// The general metadata file's URI.
        uri: Text100,
    }
);

/// A fixed 8-byte field (`uint8_t[8]`, the custom version hashes).
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Bytes8(pub [u8; 8]);

impl Bytes8 {
    const fn to_le_bytes(self) -> [u8; 8] {
        self.0
    }
    const fn from_le_bytes(b: [u8; 8]) -> Self {
        Self(b)
    }
}

/// A fixed 18-byte field (`uint8_t[18]`, `AUTOPILOT_VERSION.uid2`).
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Bytes18(pub [u8; 18]);

impl Bytes18 {
    const fn to_le_bytes(self) -> [u8; 18] {
        self.0
    }
    const fn from_le_bytes(b: [u8; 18]) -> Self {
        Self(b)
    }
}

msg!(
    /// AUTOPILOT_VERSION (#148): the firmware's version, build hash,
    /// capabilities and the board's unique id; sent on
    /// `MAV_CMD_REQUEST_MESSAGE` (param1 148) and
    /// `MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES`.
    AutopilotVersion, id = 148, crc = 178, len = 78, {
        /// `MAV_PROTOCOL_CAPABILITY` bits ([`capability`]).
        capabilities: u64,
        /// The board's unique id (0: unknown).
        uid: u64,
        /// Firmware version ([`sw_version`]).
        flight_sw_version: u32,
        /// Middleware version (0: none).
        middleware_sw_version: u32,
        /// Operating system version (0: none).
        os_sw_version: u32,
        /// Hardware version (0: not given).
        board_version: u32,
        /// USB vendor id (0: not given).
        vendor_id: u16,
        /// USB product id (0: not given).
        product_id: u16,
        /// The firmware's build hash: the first 8 characters of the git
        /// commit, as ASCII.
        flight_custom_version: Bytes8,
        /// Middleware build hash.
        middleware_custom_version: Bytes8,
        /// Operating system build hash.
        os_custom_version: Bytes8,
        /// The full unique id, zero-padded (extension).
        uid2: Bytes18,
    }
);

/// `FIRMWARE_VERSION_TYPE` values.
pub mod version_type {
    /// Development build.
    pub const DEV: u8 = 0;
    /// Official release.
    pub const OFFICIAL: u8 = 255;
}

/// The standard `flight_sw_version` encoding:
/// `major << 24 | minor << 16 | patch << 8 | FIRMWARE_VERSION_TYPE`.
#[must_use]
pub const fn sw_version(major: u8, minor: u8, patch: u8, kind: u8) -> u32 {
    (major as u32) << 24 | (minor as u32) << 16 | (patch as u32) << 8 | kind as u32
}

/// `MAV_PROTOCOL_CAPABILITY` bits.
pub mod capability {
    /// Parameters as float (`PARAM_VALUE`'s `REAL32`).
    pub const PARAM_FLOAT: u64 = 2;
    /// The mission protocol with `MISSION_ITEM_INT` (ADR-0057 NP1).
    pub const MISSION_INT: u64 = 4;
    /// Fence plans over the mission protocol (`MAV_MISSION_TYPE_FENCE`).
    pub const MISSION_FENCE: u64 = 16384;
    /// Rally plans over the mission protocol (`MAV_MISSION_TYPE_RALLY`).
    pub const MISSION_RALLY: u64 = 32768;
    /// Integer parameters C-cast into the float field.
    pub const PARAM_ENCODE_C_CAST: u64 = 4096;
    /// MAVLink 2.
    pub const MAVLINK2: u64 = 8192;
}

msg!(
    /// LOG_REQUEST_LIST (#117): the ground asks for the log entries
    /// `start..=end` (`0..=0xFFFF`: all); answered with LOG_ENTRY.
    LogRequestList, id = 117, crc = 128, len = 6, {
        /// First log id.
        start: u16,
        /// Last log id (`0xFFFF`: the last one).
        end: u16,
        /// Target system.
        target_system: u8,
        /// Target component.
        target_component: u8,
    }
);

msg!(
    /// LOG_ENTRY (#118): one log on the vehicle. Ids run `0..num_logs`
    /// (Oxipilot: oldest flight first).
    LogEntry, id = 118, crc = 56, len = 14, {
        /// UTC time of the log, s (0: not known).
        time_utc: u32,
        /// Size, bytes.
        size: u32,
        /// Log id.
        id: u16,
        /// Number of logs.
        num_logs: u16,
        /// Highest log id.
        last_log_num: u16,
    }
);

msg!(
    /// LOG_REQUEST_DATA (#119): send `count` bytes of log `id` from `ofs`
    /// as LOG_DATA (a new request replaces the one being sent).
    LogRequestData, id = 119, crc = 116, len = 12, {
        /// First byte.
        ofs: u32,
        /// Bytes (`0xFFFF_FFFF`: to the end).
        count: u32,
        /// Log id.
        id: u16,
        /// Target system.
        target_system: u8,
        /// Target component.
        target_component: u8,
    }
);

/// The 90 data bytes of a LOG_DATA (`uint8_t[90]`).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Data90(pub [u8; 90]);

impl Default for Data90 {
    fn default() -> Self {
        Self([0; 90])
    }
}

impl Data90 {
    const fn to_le_bytes(self) -> [u8; 90] {
        self.0
    }
    const fn from_le_bytes(b: [u8; 90]) -> Self {
        Self(b)
    }
}

/// Bytes a LOG_DATA carries at most.
pub const LOG_DATA_LEN: usize = 90;

msg!(
    /// LOG_DATA (#120): a piece of a log; `count` 0 says `ofs` is at or
    /// past the end.
    LogData, id = 120, crc = 134, len = 97, {
        /// Offset of `data[0]` in the log.
        ofs: u32,
        /// Log id.
        id: u16,
        /// Valid bytes in `data` (0..=90).
        count: u8,
        /// Data.
        data: Data90,
    }
);

msg!(
    /// LOG_REQUEST_END (#122): the ground is done with log download; the
    /// vehicle may log again.
    LogRequestEnd, id = 122, crc = 203, len = 2, {
        /// Target system.
        target_system: u8,
        /// Target component.
        target_component: u8,
    }
);

/// The 249 data bytes of a LOGGING_DATA (`uint8_t[249]`).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Data249(pub [u8; 249]);

impl Default for Data249 {
    fn default() -> Self {
        Self([0; 249])
    }
}

impl Data249 {
    const fn to_le_bytes(self) -> [u8; 249] {
        self.0
    }
    const fn from_le_bytes(b: [u8; 249]) -> Self {
        Self(b)
    }
}

msg!(
    /// LOGGING_DATA (#266): a piece of a log streamed live (see
    /// [`logging`]); Oxipilot streams its own `.oxl` frames in it, not
    /// ULog.
    LoggingData, id = 266, crc = 193, len = 255, {
        /// Message sequence number (wraps): a gap is a lost message.
        sequence: u16,
        /// Target system (0: broadcast).
        target_system: u8,
        /// Target component (0: broadcast).
        target_component: u8,
        /// Valid bytes in `data` (0..=249).
        length: u8,
        /// Where in `data` the first log record starts
        /// ([`logging::NO_START`]: none starts in this message).
        first_message_offset: u8,
        /// Data.
        data: Data249,
    }
);

/// The guided commands (ADR-0057 NP4): `DO_REPOSITION`, `DO_CHANGE_ALTITUDE`.
pub mod guided;
pub mod hil;
pub use hil::{
    Controls16, HIL_CONTROLS, HilActuatorControls, HilGps, HilSensor, hil_sensor_updated,
};
pub mod logging;
#[cfg(feature = "nn")]
pub mod nn;
#[cfg(feature = "nn")]
pub use nn::{OxiNnResult, OxiNnSnapshot};
mod traffic;
pub use traffic::{
    AdsbVehicle, Callsign, Heard, MAV_TYPE_ADSB, PRESENCE_TIMEOUT_MS, Presence, Receiver,
    adsb_flags,
};

/// `MAV_SEVERITY` values.
pub mod severity {
    /// System is unusable.
    pub const CRITICAL: u8 = 2;
    /// Error.
    pub const ERROR: u8 = 3;
    /// Warning.
    pub const WARNING: u8 = 4;
    /// Normal but significant.
    pub const NOTICE: u8 = 5;
    /// Informational.
    pub const INFO: u8 = 6;
}

/// `MAV_MISSION_RESULT` values.
pub mod mission_result {
    /// Accepted.
    pub const ACCEPTED: u8 = 0;
    /// Generic error.
    pub const ERROR: u8 = 1;
    /// Frame not supported.
    pub const UNSUPPORTED_FRAME: u8 = 2;
    /// Command not supported.
    pub const UNSUPPORTED: u8 = 3;
    /// Too many items.
    pub const NO_SPACE: u8 = 4;
    /// An item is invalid.
    pub const INVALID: u8 = 5;
    /// Not accepted now (e.g. mission is being flown).
    pub const DENIED: u8 = 14;
    /// An item came with a sequence number that was not asked for, or a
    /// download asked for one past the end.
    pub const INVALID_SEQUENCE: u8 = 13;
    /// The transfer was given up (the other side stopped answering).
    pub const OPERATION_CANCELLED: u8 = 15;
}

/// `MAV_MISSION_TYPE` values: which plan a mission-protocol message is about.
pub mod mission_type {
    /// The mission.
    pub const MISSION: u8 = 0;
    /// The fence.
    pub const FENCE: u8 = 1;
    /// The rally points.
    pub const RALLY: u8 = 2;
    /// Every plan (`MISSION_CLEAR_ALL` only).
    pub const ALL: u8 = 255;
}

/// `MAV_FRAME` values used for mission items.
pub mod frame {
    /// Global, altitude above mean sea level (float lat/lon variant).
    pub const GLOBAL: u8 = 0;
    /// `MAV_FRAME_MISSION`: an item that is not a point (a `DO_` command).
    pub const MISSION: u8 = 2;
    /// Global, altitude above mean sea level, integer lat/lon.
    pub const GLOBAL_INT: u8 = 5;
    /// Global, altitude relative to home (float lat/lon variant).
    pub const GLOBAL_RELATIVE_ALT: u8 = 3;
    /// Global, altitude relative to home, integer lat/lon.
    pub const GLOBAL_RELATIVE_ALT_INT: u8 = 6;
}

/// `MAV_PARAM_TYPE` values used by Oxipilot. Integers are sent C-cast into
/// the float field (the value, not its bits).
pub mod param_type {
    /// 32-bit signed integer.
    pub const INT32: u8 = 6;
    /// 32-bit float.
    pub const REAL32: u8 = 9;
}

/// `MAV_CMD` values.
pub mod cmd {
    /// NAV_RETURN_TO_LAUNCH.
    pub const NAV_RETURN_TO_LAUNCH: u16 = 20;
    /// NAV_LAND.
    pub const NAV_LAND: u16 = 21;
    /// NAV_TAKEOFF.
    pub const NAV_TAKEOFF: u16 = 22;
    /// DO_SET_MODE (param1 base_mode, param2 custom_mode).
    pub const DO_SET_MODE: u16 = 176;
    /// `MAV_CMD_DO_CHANGE_SPEED` (param1 `SPEED_TYPE`, param2 the speed,
    /// -1 no change; param3 throttle).
    pub const DO_CHANGE_SPEED: u16 = 178;
    /// `MAV_CMD_DO_CHANGE_ALTITUDE` (param1 the height, param2 its
    /// `MAV_FRAME`).
    pub const DO_CHANGE_ALTITUDE: u16 = 186;
    /// `MAV_CMD_DO_REPOSITION` (param1 ground speed, param2
    /// `MAV_DO_REPOSITION_FLAGS`, param4 yaw, x/y/z the point).
    pub const DO_REPOSITION: u16 = 192;
    /// `MAV_CMD_NAV_WAYPOINT`.
    pub const NAV_WAYPOINT: u16 = 16;
    /// `MAV_CMD_PREFLIGHT_CALIBRATION` (param1 1: gyro).
    pub const PREFLIGHT_CALIBRATION: u16 = 241;
    /// `MAV_CMD_PREFLIGHT_STORAGE` (param1 1: write parameters).
    pub const PREFLIGHT_STORAGE: u16 = 245;
    /// `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN` (param1 3: stay in bootloader).
    pub const PREFLIGHT_REBOOT_SHUTDOWN: u16 = 246;
    /// `MAV_CMD_MISSION_START` (param1: first item).
    pub const MISSION_START: u16 = 300;
    /// `MAV_CMD_REQUEST_MESSAGE`: param1 the message id to send once.
    pub const REQUEST_MESSAGE: u16 = 512;
    /// `MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES`: send AUTOPILOT_VERSION.
    pub const REQUEST_AUTOPILOT_CAPABILITIES: u16 = 520;
    /// COMPONENT_ARM_DISARM (param1: 1 arm, 0 disarm).
    pub const COMPONENT_ARM_DISARM: u16 = 400;
    /// `MAV_CMD_LOGGING_START`: start (Oxipilot: restart, header first)
    /// the LOGGING_DATA stream.
    pub const LOGGING_START: u16 = 2510;
    /// `MAV_CMD_LOGGING_STOP`: stop the LOGGING_DATA stream.
    pub const LOGGING_STOP: u16 = 2511;
    /// Oxipilot's thrust hop, in the user range (`MAV_CMD_USER_3`, next to
    /// the board's beep 31010 and ESC identification 31011): param1 the
    /// level motor command it ramps to, `(0, 1]`; param2 the ramp time, s;
    /// param3 the hold time, s. No standard command has an open-loop
    /// thrust form (`NAV_TAKEOFF` is a height).
    pub const THRUST_HOP: u16 = 31012;
    /// `MAV_CMD_NAV_FENCE_RETURN_POINT` (fence plan): where to go on a
    /// breach.
    pub const NAV_FENCE_RETURN_POINT: u16 = 5000;
    /// `MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION` (param1: vertex count).
    pub const NAV_FENCE_POLYGON_VERTEX_INCLUSION: u16 = 5001;
    /// `MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION` (param1: vertex count).
    pub const NAV_FENCE_POLYGON_VERTEX_EXCLUSION: u16 = 5002;
    /// `MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION` (param1: radius, m).
    pub const NAV_FENCE_CIRCLE_INCLUSION: u16 = 5003;
    /// `MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION` (param1: radius, m).
    pub const NAV_FENCE_CIRCLE_EXCLUSION: u16 = 5004;
    /// `MAV_CMD_NAV_RALLY_POINT` (rally plan).
    pub const NAV_RALLY_POINT: u16 = 5100;
}

/// `MAV_RESULT` values.
pub mod result {
    /// Accepted.
    pub const ACCEPTED: u8 = 0;
    /// Cannot be applied now.
    pub const TEMPORARILY_REJECTED: u8 = 1;
    /// Denied.
    pub const DENIED: u8 = 2;
    /// Accepted but could not be done.
    pub const FAILED: u8 = 4;
    /// Not supported.
    pub const UNSUPPORTED: u8 = 3;
}

/// `MAV_MODE_FLAG` bits.
pub mod mode_flag {
    /// The custom mode (custom_mode) is valid.
    pub const CUSTOM_MODE_ENABLED: u8 = 1;
    /// Hardware in the loop is on (`SYS_HITL` 1, ADR-0055).
    pub const HIL_ENABLED: u8 = 32;
    /// Motors armed.
    pub const SAFETY_ARMED: u8 = 128;
}

/// `MAV_STATE` values.
pub mod state {
    /// Can be armed, standing by.
    pub const STANDBY: u8 = 3;
    /// In flight / armed.
    pub const ACTIVE: u8 = 4;
    /// Failsafe.
    pub const CRITICAL: u8 = 5;
}

/// Oxipilot's `custom_mode` mapping: the flight mode order (the same as the
/// tags in the log schema). These constants are a contract with the ground
/// station.
pub mod custom_mode {
    /// Disarmed.
    pub const DISARMED: u32 = 0;
    /// Manual.
    pub const MANUAL: u32 = 1;
    /// Stabilize.
    pub const STABILIZE: u32 = 2;
    /// AltHold.
    pub const ALT_HOLD: u32 = 3;
    /// PositionHold.
    pub const POSITION_HOLD: u32 = 4;
    /// Mission.
    pub const MISSION: u32 = 5;
    /// ReturnToLaunch.
    pub const RETURN_TO_LAUNCH: u32 = 6;
    /// Land.
    pub const LAND: u32 = 7;
    /// SafetyOverride (failsafe).
    pub const SAFETY_OVERRIDE: u32 = 8;
    /// Hold: loiter at a point (PX4's AUTO_LOITER).
    pub const HOLD: u32 = 9;
    /// Takeoff: climb to the take-off height, then Hold (PX4's
    /// AUTO_TAKEOFF).
    pub const TAKEOFF: u32 = 10;
}

#[cfg(test)]
mod tests;
