// SPDX-License-Identifier: BSD-3-Clause
//! Syslink: the framing on the UART between the STM32 and the nRF51.
//!
//! A frame is `0xBC 0xCF type len data[len] ck_a ck_b` (1 Mbaud, 8N1).
//! The two checksum bytes are an 8-bit Fletcher sum over `type`, `len`
//! and the data: `ck_a` is the running sum of the bytes, `ck_b` the
//! running sum of the `ck_a` values, both modulo 256. Multi-byte values in
//! the payloads are little endian. The high nibble of `type` is the group
//! (radio, power management, one-wire, system, debug), see [`kind`].
//!
//! Flow control: only `RADIO_RAW` is flow controlled. The STM32 may send
//! one `RADIO_RAW` after it received one; everything else may be sent at
//! any time. Besides, the nRF raises a flow-control line (on the
//! Crazyflie 2.1, PA4) while its receive buffer is full: the STM32 stops
//! sending while it is high. Both are the platform's job; this module only
//! frames.

/// The two start bytes.
pub const START: [u8; 2] = [0xBC, 0xCF];
/// Line rate of syslink (8N1), set by the nRF51 firmware; a board file's
/// `baud` overrides it.
pub const BAUD: u32 = 1_000_000;
/// Largest data length a frame may carry (the nRF51 firmware's buffer).
pub const MTU: usize = 64;
/// Bytes a frame adds around its data: start (2), type, length, checksum (2).
pub const OVERHEAD: usize = 6;
/// Largest encoded frame.
pub const MAX_FRAME: usize = MTU + OVERHEAD;

/// Frame types used by Oxipilot (Bitcraze syslink protocol document).
pub mod kind {
    /// A raw radio packet: one CRTP packet, either direction (flow controlled).
    pub const RADIO_RAW: u8 = 0x00;
    /// Radio channel (echoed by the nRF).
    pub const RADIO_CHANNEL: u8 = 0x01;
    /// Radio data rate (echoed by the nRF).
    pub const RADIO_DATARATE: u8 = 0x02;
    /// Link RSSI, nRF -> STM32, every 10 ms after `PM_BATTERY_AUTOUPDATE`
    /// (Crazyradio link only).
    pub const RADIO_RSSI: u8 = 0x04;
    /// Radio address (echoed by the nRF).
    pub const RADIO_ADDRESS: u8 = 0x05;
    /// A raw packet received on the broadcast address, nRF -> STM32.
    pub const RADIO_RAW_BROADCAST: u8 = 0x06;
    /// STM32 -> nRF: the STM32 is ready for radio packets (echoed).
    pub const RADIO_READY: u8 = 0x0B;
    /// STM32 -> nRF: power the system off.
    pub const PM_ONOFF_SWITCHOFF: u8 = 0x11;
    /// nRF -> STM32: battery state, every 10 ms after autoupdate.
    pub const PM_BATTERY_STATE: u8 = 0x13;
    /// STM32 -> nRF: start the battery and RSSI reports.
    pub const PM_BATTERY_AUTOUPDATE: u8 = 0x14;
    /// nRF -> STM32: the button was pressed briefly, shutdown requested.
    pub const PM_SHUTDOWN_REQUEST: u8 = 0x15;
    /// STM32 -> nRF: shutdown acknowledged (the nRF powers off).
    pub const PM_SHUTDOWN_ACK: u8 = 0x16;
    /// STM32 -> nRF: version string request; the reply carries the text.
    pub const SYS_NRF_VERSION: u8 = 0x30;
}

/// One syslink frame (fixed capacity, `Copy`).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Frame {
    /// Frame type, see [`kind`].
    pub kind: u8,
    len: u8,
    data: [u8; MTU],
}

impl Frame {
    /// A frame of `kind` carrying `data`; `None` if `data` is longer than [`MTU`].
    #[must_use]
    pub fn new(kind: u8, data: &[u8]) -> Option<Self> {
        if data.len() > MTU {
            return None;
        }
        let mut buf = [0u8; MTU];
        buf[..data.len()].copy_from_slice(data);
        Some(Self {
            kind,
            len: u8::try_from(data.len()).ok()?,
            data: buf,
        })
    }

    /// A frame of `kind` with the first [`MTU`] bytes of `data` (total:
    /// for callers that already know the data fits).
    #[must_use]
    pub(crate) fn truncated(kind: u8, data: &[u8]) -> Self {
        let n = data.len().min(MTU);
        let mut buf = [0u8; MTU];
        buf[..n].copy_from_slice(&data[..n]);
        Self {
            kind,
            len: u8::try_from(n).unwrap_or(0),
            data: buf,
        }
    }

    /// The payload.
    #[must_use]
    pub fn data(&self) -> &[u8] {
        self.data.get(..usize::from(self.len)).unwrap_or(&[])
    }

    /// Writes the encoded frame into `out`; the number of bytes, or `None`
    /// if `out` is too small.
    #[must_use]
    pub fn encode(&self, out: &mut [u8]) -> Option<usize> {
        let data = self.data();
        let n = data.len() + OVERHEAD;
        let out = out.get_mut(..n)?;
        out[..2].copy_from_slice(&START);
        out[2] = self.kind;
        out[3] = self.len;
        out[4..4 + data.len()].copy_from_slice(data);
        let (a, b) = checksum(self.kind, data);
        out[n - 2] = a;
        out[n - 1] = b;
        Some(n)
    }
}

/// The Fletcher-8 checksum over `kind`, the length byte and `data`.
#[must_use]
pub fn checksum(kind: u8, data: &[u8]) -> (u8, u8) {
    let len = u8::try_from(data.len()).unwrap_or(u8::MAX);
    let mut a: u8 = 0;
    let mut b: u8 = 0;
    for &x in [kind, len].iter().chain(data) {
        a = a.wrapping_add(x);
        b = b.wrapping_add(a);
    }
    (a, b)
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum State {
    Start1,
    Start2,
    Kind,
    Len,
    Data,
    CkA,
    CkB,
}

/// Counters of what the parser threw away (telemetry, link diagnosis).
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Stats {
    /// Frames with a wrong checksum.
    pub bad_checksum: u32,
    /// Frames announcing more than [`MTU`] bytes.
    pub too_long: u32,
    /// Good frames.
    pub frames: u32,
}

/// Byte-at-a-time frame parser. Feed it every received byte; it returns a
/// frame when one is complete and correct, and resynchronises on the next
/// start sequence after any error. Never panics, never allocates.
#[derive(Clone, Debug)]
pub struct Parser {
    state: State,
    kind: u8,
    len: u8,
    got: u8,
    data: [u8; MTU],
    a: u8,
    b: u8,
    stats: Stats,
}

impl Default for Parser {
    fn default() -> Self {
        Self::new()
    }
}

impl Parser {
    /// A parser waiting for a start sequence.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            state: State::Start1,
            kind: 0,
            len: 0,
            got: 0,
            data: [0; MTU],
            a: 0,
            b: 0,
            stats: Stats {
                bad_checksum: 0,
                too_long: 0,
                frames: 0,
            },
        }
    }

    /// What was thrown away so far.
    #[must_use]
    pub const fn stats(&self) -> Stats {
        self.stats
    }

    fn sum(&mut self, x: u8) {
        self.a = self.a.wrapping_add(x);
        self.b = self.b.wrapping_add(self.a);
    }

    /// Feeds one byte.
    pub fn push(&mut self, byte: u8) -> Option<Frame> {
        match self.state {
            State::Start1 => {
                if byte == START[0] {
                    self.state = State::Start2;
                }
            }
            State::Start2 => {
                self.state = match byte {
                    b if b == START[1] => State::Kind,
                    // `BC BC CF`: the second BC may start the frame.
                    b if b == START[0] => State::Start2,
                    _ => State::Start1,
                };
            }
            State::Kind => {
                self.kind = byte;
                self.a = 0;
                self.b = 0;
                self.sum(byte);
                self.state = State::Len;
            }
            State::Len => {
                if usize::from(byte) > MTU {
                    self.stats.too_long = self.stats.too_long.wrapping_add(1);
                    // The byte may itself start the real frame (as after a
                    // bad checksum).
                    self.state = if byte == START[0] {
                        State::Start2
                    } else {
                        State::Start1
                    };
                    return None;
                }
                self.len = byte;
                self.got = 0;
                self.sum(byte);
                self.state = if byte == 0 { State::CkA } else { State::Data };
            }
            State::Data => {
                if let Some(slot) = self.data.get_mut(usize::from(self.got)) {
                    *slot = byte;
                }
                self.got = self.got.saturating_add(1);
                self.sum(byte);
                if self.got >= self.len {
                    self.state = State::CkA;
                }
            }
            State::CkA => {
                if byte == self.a {
                    self.state = State::CkB;
                } else {
                    self.reject(byte);
                }
            }
            State::CkB => {
                if byte == self.b {
                    self.state = State::Start1;
                    self.stats.frames = self.stats.frames.wrapping_add(1);
                    return Frame::new(self.kind, self.data.get(..usize::from(self.len))?);
                }
                self.reject(byte);
            }
        }
        None
    }

    /// Bad checksum: count it and look for a start sequence again; the
    /// offending byte may itself be the first start byte.
    fn reject(&mut self, byte: u8) {
        self.stats.bad_checksum = self.stats.bad_checksum.wrapping_add(1);
        self.state = if byte == START[0] {
            State::Start2
        } else {
            State::Start1
        };
    }
}
