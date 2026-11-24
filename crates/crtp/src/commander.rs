// SPDX-License-Identifier: BSD-3-Clause
//! Pilot intent from the stock Crazyflie clients.
//!
//! The stock PC client and the Python library send, on the commander port
//! (3), channel 0, a 14-byte setpoint: roll (f32), pitch (f32), yaw (f32),
//! thrust (u16), little endian. With the stock firmware's defaults roll
//! and pitch are angles in degrees, yaw is a rate in degrees per second
//! and thrust is a raw 0..65535 value (the clients send about 10000 for
//! "minimum" and 60000 for "full"). Sign conventions, as behaviour facts:
//! the Python library negates pitch before sending, and the stock firmware
//! inverts the yaw rate. This module returns the values exactly as they
//! are on the wire; turning them into RC-style sticks (and the signs) is
//! the platform's job and is checked on the desk.
//!
//! The stock firmware ignores thrust until a packet with thrust exactly 0
//! has been seen ("thrust lock"); [`ThrustLock`] reproduces that rule so
//! a client that starts with the stick up cannot spin the motors.
//!
//! On the generic setpoint port (7), channel 0, a payload whose first byte
//! is 0 is the "stop" setpoint (motors off) that scripts send at the end.

use crate::crtp::{Packet, port};

/// Length of the commander setpoint payload.
pub const SETPOINT_LEN: usize = 14;
/// Generic setpoint type: stop.
pub const GENERIC_STOP: u8 = 0;

/// The stock commander setpoint, as on the wire.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Setpoint {
    /// Roll, degrees (angle with the stock defaults).
    pub roll_deg: f32,
    /// Pitch, degrees (angle with the stock defaults; the Python library
    /// sends it negated).
    pub pitch_deg: f32,
    /// Yaw rate, degrees per second.
    pub yaw_rate_dps: f32,
    /// Thrust, 0..65535.
    pub thrust: u16,
}

/// What a received CRTP packet means for the pilot input.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Message {
    /// A commander setpoint with finite values.
    Setpoint(Setpoint),
    /// The generic "stop" setpoint.
    Stop,
    /// The null packet: a poll, no intent.
    Null,
    /// Anything else (other ports, malformed setpoints).
    Other,
}

/// Decodes a CRTP packet. A commander packet of the wrong length or with a
/// non-finite angle or rate is [`Message::Other`], never a setpoint.
#[must_use]
pub fn decode(p: &Packet) -> Message {
    if p.is_null() {
        return Message::Null;
    }
    match (p.port(), p.channel()) {
        (port::COMMANDER, 0) => setpoint(p.data()).map_or(Message::Other, Message::Setpoint),
        (port::COMMANDER_GENERIC, 0) if p.data().first() == Some(&GENERIC_STOP) => Message::Stop,
        _ => Message::Other,
    }
}

fn setpoint(d: &[u8]) -> Option<Setpoint> {
    let d: &[u8; SETPOINT_LEN] = d.try_into().ok()?;
    let f = |i: usize| f32::from_le_bytes([d[i], d[i + 1], d[i + 2], d[i + 3]]);
    let s = Setpoint {
        roll_deg: f(0),
        pitch_deg: f(4),
        yaw_rate_dps: f(8),
        thrust: u16::from_le_bytes([d[12], d[13]]),
    };
    (s.roll_deg.is_finite() && s.pitch_deg.is_finite() && s.yaw_rate_dps.is_finite()).then_some(s)
}

/// Encodes a commander setpoint packet (tests, simulators, ground tools).
#[must_use]
pub fn encode(s: &Setpoint) -> Packet {
    let mut d = [0u8; SETPOINT_LEN];
    d[0..4].copy_from_slice(&s.roll_deg.to_le_bytes());
    d[4..8].copy_from_slice(&s.pitch_deg.to_le_bytes());
    d[8..12].copy_from_slice(&s.yaw_rate_dps.to_le_bytes());
    d[12..14].copy_from_slice(&s.thrust.to_le_bytes());
    Packet::new(port::COMMANDER, 0, &d).unwrap_or_else(Packet::null)
}

/// The stock "thrust lock": thrust is held at 0 until a setpoint with
/// thrust exactly 0 arrives; a stop setpoint locks again.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct ThrustLock {
    locked: bool,
}

impl Default for ThrustLock {
    fn default() -> Self {
        Self::new()
    }
}

impl ThrustLock {
    /// Locked, as after boot.
    #[must_use]
    pub const fn new() -> Self {
        Self { locked: true }
    }

    /// Whether thrust is currently forced to 0.
    #[must_use]
    pub const fn locked(&self) -> bool {
        self.locked
    }

    /// Applies the rule to a decoded message and returns the thrust to use
    /// for a setpoint (`None` for messages that carry no setpoint).
    pub fn apply(&mut self, m: &Message) -> Option<u16> {
        match m {
            Message::Setpoint(s) => {
                if s.thrust == 0 {
                    self.locked = false;
                }
                Some(if self.locked { 0 } else { s.thrust })
            }
            Message::Stop => {
                self.locked = true;
                None
            }
            Message::Null | Message::Other => None,
        }
    }
}
