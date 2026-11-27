// SPDX-License-Identifier: BSD-3-Clause
//! Air traffic reports: `ADSB_VEHICLE` (#246, common.xml), what an ADS-B
//! receiver sends for every aircraft it hears.
//!
//! The vehicle only passes these on to the ground station (decision log
//! DL-new-adsb1 to DL-new-adsb7, research `docs/research/adsb-2026-11-26.md` stage 2);
//! nothing on the vehicle decides on traffic yet.

use crate::{Message, R, W};

/// A fixed 9-byte, NUL-padded call sign (`char[9]`: 8 characters and a
/// NUL).
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Callsign(pub [u8; 9]);

impl Callsign {
    /// From an ASCII call sign; longer ones are cut at 8 characters, so
    /// the last byte stays NUL.
    #[must_use]
    pub fn from_name(name: &str) -> Self {
        let mut b = [0u8; 9];
        for (d, s) in b.iter_mut().take(8).zip(name.bytes()) {
            *d = s;
        }
        Self(b)
    }

    /// The call sign without padding; `None` if not UTF-8.
    #[must_use]
    pub fn as_str(&self) -> Option<&str> {
        let end = self.0.iter().position(|&c| c == 0).unwrap_or(9);
        core::str::from_utf8(&self.0[..end]).ok()
    }

    // Wire helpers used by `msg!` (same names as the integer methods).
    const fn to_le_bytes(self) -> [u8; 9] {
        self.0
    }
    const fn from_le_bytes(b: [u8; 9]) -> Self {
        Self(b)
    }
}

msg!(
    /// ADSB_VEHICLE (#246): one aircraft as an ADS-B receiver heard it.
    AdsbVehicle, id = 246, crc = 184, len = 38, {
        /// ICAO address (24 bits).
        icao_address: u32,
        /// Latitude, degrees x 1e7.
        lat_1e7: i32,
        /// Longitude, degrees x 1e7.
        lon_1e7: i32,
        /// Altitude, mm (pressure or geometric: `altitude_type`).
        altitude_mm: i32,
        /// Course over ground, centidegrees (0..35999).
        heading_cdeg: u16,
        /// Horizontal speed, cm/s.
        hor_velocity_cmps: u16,
        /// Vertical speed, cm/s, positive up.
        ver_velocity_cmps: i16,
        /// `ADSB_FLAGS` bits ([`adsb_flags`]).
        flags: u16,
        /// Transponder code.
        squawk: u16,
        /// `ADSB_ALTITUDE_TYPE`: 0 pressure (QNH), 1 geometric.
        altitude_type: u8,
        /// Call sign.
        callsign: Callsign,
        /// `ADSB_EMITTER_TYPE`.
        emitter_type: u8,
        /// Seconds since the receiver last heard the aircraft.
        tslc_s: u8,
    }
);

impl AdsbVehicle {
    /// The receiver made this report up (a test target): not a real
    /// aircraft.
    #[must_use]
    pub const fn simulated(&self) -> bool {
        self.flags & adsb_flags::SIMULATED != 0
    }
}

/// `ADSB_FLAGS` bits (common.xml).
pub mod adsb_flags {
    /// Latitude and longitude are valid.
    pub const VALID_COORDS: u16 = 1;
    /// The altitude is valid.
    pub const VALID_ALTITUDE: u16 = 2;
    /// The heading is valid.
    pub const VALID_HEADING: u16 = 4;
    /// The horizontal speed is valid.
    pub const VALID_VELOCITY: u16 = 8;
    /// The call sign is valid.
    pub const VALID_CALLSIGN: u16 = 16;
    /// The squawk is valid.
    pub const VALID_SQUAWK: u16 = 32;
    /// A simulated target, not an aircraft.
    pub const SIMULATED: u16 = 64;
}

/// `MAV_TYPE_ADSB`: the heartbeat type of an ADS-B receiver.
pub const MAV_TYPE_ADSB: u8 = 27;

/// Silence after which a receiver that was heard is reported lost, ms
/// (PX4's commander: 3 s).
pub const PRESENCE_TIMEOUT_MS: u32 = 3_000;

/// A change in the receiver's presence worth a line to the ground
/// station.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Presence {
    /// Heard before, silent for [`PRESENCE_TIMEOUT_MS`].
    Lost,
    /// Heard again after [`Presence::Lost`].
    Regained,
}

/// What a frame from the receiver's port means.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Heard {
    /// A report to pass on to the ground station.
    Report(AdsbVehicle),
    /// A report of a simulated target: counted, not passed on.
    Simulated,
    /// The receiver's heartbeat, or a frame with nothing to pass on.
    Other,
}

/// The receiver on a traffic port, from the frames it sends: which
/// component it is (its `MAV_TYPE_ADSB` heartbeat), when it was last
/// heard, and the lost/regained changes. Time is an argument (ms since
/// boot, wrapping).
#[derive(Clone, Copy, Debug, Default)]
pub struct Receiver {
    /// The heartbeat's sender, once heard.
    id: Option<crate::Endpoint>,
    last_ms: u32,
    /// Heard at least once.
    seen: bool,
    lost: bool,
    reports: u32,
    simulated: u32,
}

impl Receiver {
    /// A receiver not heard yet.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            id: None,
            last_ms: 0,
            seen: false,
            lost: false,
            reports: 0,
            simulated: 0,
        }
    }

    /// A frame from the port. A `MAV_TYPE_ADSB` heartbeat identifies the
    /// receiver and is a sign of life; so is a report from the identified
    /// receiver, because some receivers send their heartbeat late under
    /// heavy traffic (PX4 does the same).
    pub fn on_frame(&mut self, f: &crate::Frame, now_ms: u32) -> Heard {
        if let Some(hb) = f.parse::<crate::Heartbeat>() {
            if hb.mav_type == MAV_TYPE_ADSB {
                self.id = Some(f.from);
                self.alive(now_ms);
            }
            return Heard::Other;
        }
        let Some(r) = f.parse::<AdsbVehicle>() else {
            return Heard::Other;
        };
        if self.id == Some(f.from) {
            self.alive(now_ms);
        }
        if r.simulated() {
            self.simulated = self.simulated.wrapping_add(1);
            Heard::Simulated
        } else {
            self.reports = self.reports.wrapping_add(1);
            Heard::Report(r)
        }
    }

    fn alive(&mut self, now_ms: u32) {
        self.last_ms = now_ms;
        self.seen = true;
    }

    /// The presence change at `now_ms`, if there is one. Silent until the
    /// receiver is first heard (a board without one says nothing); then
    /// [`Presence::Lost`] after [`PRESENCE_TIMEOUT_MS`] of silence and
    /// [`Presence::Regained`] when it is heard again.
    pub fn poll(&mut self, now_ms: u32) -> Option<Presence> {
        if !self.seen {
            return None;
        }
        let silent = now_ms.wrapping_sub(self.last_ms) > PRESENCE_TIMEOUT_MS;
        match (self.lost, silent) {
            (false, true) => {
                self.lost = true;
                Some(Presence::Lost)
            }
            (true, false) => {
                self.lost = false;
                Some(Presence::Regained)
            }
            _ => None,
        }
    }

    /// Heard at least once (a heartbeat of type `MAV_TYPE_ADSB`).
    #[must_use]
    pub const fn identified(&self) -> bool {
        self.id.is_some()
    }

    /// Reports passed on so far.
    #[must_use]
    pub const fn reports(&self) -> u32 {
        self.reports
    }

    /// Simulated reports dropped so far.
    #[must_use]
    pub const fn simulated(&self) -> u32 {
        self.simulated
    }

    /// Lost now (heard before, silent since).
    #[must_use]
    pub const fn is_lost(&self) -> bool {
        self.lost
    }
}
