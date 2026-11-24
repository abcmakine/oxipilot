// SPDX-License-Identifier: BSD-3-Clause
//! CRTP packets: what a syslink `RADIO_RAW` frame carries.
//!
//! One header byte, then up to [`MAX_DATA`] bytes. Header bits: 7..4 the
//! port (0..15), 3..2 reserved for the link layer, 1..0 the channel
//! (0..3). The null packet is port 15, channel 3 (header `0xF3`, the
//! reserved bits ignored): the radio link sends it only to poll the drone
//! for a downlink packet, so it carries nothing and is answered with
//! whatever is queued (or another null packet).
//!
//! Packets arrive the same way whether the ground side is a Crazyradio
//! (Enhanced ShockBurst) or Bluetooth LE: the nRF51 reassembles BLE
//! segments and forwards both as `RADIO_RAW`.

/// Largest CRTP payload (header not counted).
pub const MAX_DATA: usize = 30;
/// Header of the null packet.
pub const NULL_HEADER: u8 = 0xF3;

/// CRTP ports used by Oxipilot.
pub mod port {
    /// Console text (drone -> ground).
    pub const CONSOLE: u8 = 0;
    /// Stock commander: roll, pitch, yaw rate, thrust setpoints.
    pub const COMMANDER: u8 = 3;
    /// Generic setpoints (typed); type 0 is "stop".
    pub const COMMANDER_GENERIC: u8 = 7;
    /// Platform services.
    pub const PLATFORM: u8 = 13;
    /// Link layer (echo, null packet).
    pub const LINK: u8 = 15;
    /// MAVLink 2 byte stream tunnelled in CRTP ([`crate::tunnel`]): port 10,
    /// as OxiDeck's BLE plan assumes (its A1). ADR-0024 first proposed 11;
    /// Bitcraze uses neither, and the nRF51 forwards both untouched.
    pub const MAVLINK: u8 = 10;
}

/// One CRTP packet (fixed capacity, `Copy`).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Packet {
    header: u8,
    len: u8,
    data: [u8; MAX_DATA],
}

impl Packet {
    /// A packet on `port` (0..15) and `channel` (0..3) with `data`; `None`
    /// if a field is out of range or `data` is longer than [`MAX_DATA`].
    #[must_use]
    pub fn new(port: u8, channel: u8, data: &[u8]) -> Option<Self> {
        if port > 15 || channel > 3 {
            return None;
        }
        Self::with_header((port << 4) | 0x0C | channel, data)
    }

    /// The null packet (poll / nothing to say).
    #[must_use]
    pub const fn null() -> Self {
        Self {
            header: NULL_HEADER,
            len: 0,
            data: [0; MAX_DATA],
        }
    }

    fn with_header(header: u8, data: &[u8]) -> Option<Self> {
        if data.len() > MAX_DATA {
            return None;
        }
        let mut buf = [0u8; MAX_DATA];
        buf[..data.len()].copy_from_slice(data);
        Some(Self {
            header,
            len: u8::try_from(data.len()).ok()?,
            data: buf,
        })
    }

    /// Decodes a raw packet (the payload of a `RADIO_RAW` frame): header
    /// byte then data. `None` if empty or longer than a CRTP packet.
    #[must_use]
    pub fn parse(raw: &[u8]) -> Option<Self> {
        let (&header, data) = raw.split_first()?;
        Self::with_header(header, data)
    }

    /// The header byte as received or built.
    #[must_use]
    pub const fn header(&self) -> u8 {
        self.header
    }

    /// Port, 0..15.
    #[must_use]
    pub const fn port(&self) -> u8 {
        self.header >> 4
    }

    /// Channel, 0..3.
    #[must_use]
    pub const fn channel(&self) -> u8 {
        self.header & 0x03
    }

    /// Whether this is the null packet (port 15, channel 3).
    #[must_use]
    pub const fn is_null(&self) -> bool {
        self.header & 0xF3 == NULL_HEADER
    }

    /// The payload.
    #[must_use]
    pub fn data(&self) -> &[u8] {
        self.data.get(..usize::from(self.len)).unwrap_or(&[])
    }

    /// Writes header and data into `out` (the payload of a `RADIO_RAW`
    /// frame); the number of bytes, or `None` if `out` is too small.
    #[must_use]
    pub fn encode(&self, out: &mut [u8]) -> Option<usize> {
        let data = self.data();
        let out = out.get_mut(..=data.len())?;
        out[0] = self.header;
        out[1..].copy_from_slice(data);
        Some(data.len() + 1)
    }

    /// Wraps the packet in a syslink `RADIO_RAW` frame.
    #[must_use]
    pub fn to_frame(&self) -> crate::syslink::Frame {
        let mut buf = [0u8; MAX_DATA + 1];
        let n = self.encode(&mut buf).unwrap_or(0);
        // At most MAX_DATA + 1 bytes, well under the syslink MTU.
        crate::syslink::Frame::truncated(
            crate::syslink::kind::RADIO_RAW,
            buf.get(..n).unwrap_or(&[]),
        )
    }
}

/// Splits `text` into console packets (port 0, channel 0) of at most
/// [`MAX_DATA`] bytes each and hands every packet to `send`; returns the
/// number of packets.
pub fn console(text: &str, mut send: impl FnMut(Packet)) -> usize {
    let mut n = 0;
    for chunk in text.as_bytes().chunks(MAX_DATA) {
        if let Some(p) = Packet::new(port::CONSOLE, 0, chunk) {
            send(p);
            n += 1;
        }
    }
    n
}
