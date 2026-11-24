// SPDX-License-Identifier: BSD-3-Clause
//! The STM32 side of the syslink conversation with the radio and power
//! co-processor, as pure logic: what to send next, what a received frame
//! means, and whether the radio link is alive. The platform owns the UART,
//! the flow-control pin and the clock; it feeds frames and the time in and
//! writes what [`Session::poll`] returns.
//!
//! Rules (ADR-0024 §2.3, §4):
//!
//! - **Flow control.** While the co-processor's flow-control line says
//!   stop (its buffer is full), nothing is sent: [`Session::poll`] returns
//!   `None` and keeps what was due.
//! - **Reports.** `PM_BATTERY_AUTOUPDATE` is sent at start and again every
//!   [`AUTOUPDATE_RETRY_MS`] until the first battery report arrives (a
//!   co-processor that booted later still gets it); `RADIO_READY` once
//!   after it.
//! - **One down per one up.** A `RADIO_RAW` may be sent only after one was
//!   received: every received radio packet gives one credit (at most
//!   [`MAX_CREDITS`] kept), every sent one takes it. A credit is answered
//!   with the next tunnel piece, or with the CRTP null packet when nothing
//!   waits.
//! - **Shutdown.** A `PM_SHUTDOWN_REQUEST` is answered with
//!   `PM_SHUTDOWN_ACK` before anything else.
//! - **Link alive.** The radio link has no connected state; it is alive
//!   while radio packets arrive, at most [`LINK_TIMEOUT_MS`] apart. Pilot
//!   intent is not judged here: the platform hands MAVLink's
//!   MANUAL_CONTROL to the RC input, whose own timeout runs the RC-loss
//!   chain.
//! - **Battery.** Reports arrive every 10 ms; at most one per
//!   [`BATTERY_PERIOD_MS`] is passed on.
//!
//! Times are milliseconds from any origin; they may wrap.

use crate::crtp::Packet;
use crate::pm::{self, BatteryState};
use crate::syslink::{Frame, kind};

/// Interval between `PM_BATTERY_AUTOUPDATE` requests until the first
/// battery report, ms.
pub const AUTOUPDATE_RETRY_MS: u32 = 1000;
/// Radio packets further apart than this: the link is lost, ms.
pub const LINK_TIMEOUT_MS: u32 = 1000;
/// Battery reports passed on at most this often, ms.
pub const BATTERY_PERIOD_MS: u32 = 100;
/// Credits kept for answers not yet sent.
pub const MAX_CREDITS: u8 = 4;
/// RSSI reports older than this are not shown, ms.
pub const RSSI_TIMEOUT_MS: u32 = 500;

/// What a received frame means to the platform.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Received {
    /// A radio packet (Crazyradio or BLE, unicast or broadcast) for the
    /// platform to route by port: the tunnel, the commander, ...
    Radio(Packet),
    /// A battery report due to be passed on.
    Battery(BatteryState),
    /// Nothing for the platform (handled here, rate-limited or unknown).
    Nothing,
}

/// Counters for telemetry.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Counters {
    /// Radio packets received.
    pub radio_rx: u32,
    /// Radio packets sent (pieces and null packets).
    pub radio_tx: u32,
    /// Battery reports received.
    pub battery: u32,
    /// `poll` calls that held a frame back because of flow control.
    pub flow_stops: u32,
}

/// Session state.
#[derive(Clone, Copy, Debug)]
pub struct Session {
    started: bool,
    autoupdate_at: u32,
    battery_seen: bool,
    ready_sent: bool,
    shutdown_ack: bool,
    credits: u8,
    last_radio: Option<u32>,
    last_battery: Option<u32>,
    battery: Option<BatteryState>,
    rssi: Option<(i16, u32)>,
    counters: Counters,
}

impl Default for Session {
    fn default() -> Self {
        Self::new()
    }
}

const fn since(now: u32, then: u32) -> u32 {
    now.wrapping_sub(then)
}

impl Session {
    /// At start: nothing sent, nothing received.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            started: false,
            autoupdate_at: 0,
            battery_seen: false,
            ready_sent: false,
            shutdown_ack: false,
            credits: 0,
            last_radio: None,
            last_battery: None,
            battery: None,
            rssi: None,
            counters: Counters {
                radio_rx: 0,
                radio_tx: 0,
                battery: 0,
                flow_stops: 0,
            },
        }
    }

    /// Takes one received frame at `now_ms`.
    pub fn receive(&mut self, f: &Frame, now_ms: u32) -> Received {
        match f.kind {
            kind::RADIO_RAW | kind::RADIO_RAW_BROADCAST => {
                let Some(p) = Packet::parse(f.data()) else {
                    return Received::Nothing;
                };
                self.counters.radio_rx = self.counters.radio_rx.wrapping_add(1);
                self.last_radio = Some(now_ms);
                // Only a unicast packet opens a downlink slot.
                if f.kind == kind::RADIO_RAW {
                    self.credits = self.credits.saturating_add(1).min(MAX_CREDITS);
                }
                Received::Radio(p)
            }
            kind::PM_BATTERY_STATE => {
                let Some(b) = pm::battery(f) else {
                    return Received::Nothing;
                };
                self.counters.battery = self.counters.battery.wrapping_add(1);
                self.battery_seen = true;
                self.battery = Some(b);
                let due = self
                    .last_battery
                    .is_none_or(|t| since(now_ms, t) >= BATTERY_PERIOD_MS);
                if due {
                    self.last_battery = Some(now_ms);
                    Received::Battery(b)
                } else {
                    Received::Nothing
                }
            }
            kind::RADIO_RSSI => {
                if let Some(r) = pm::rssi_dbm(f) {
                    self.rssi = Some((r, now_ms));
                }
                Received::Nothing
            }
            kind::PM_SHUTDOWN_REQUEST => {
                self.shutdown_ack = true;
                Received::Nothing
            }
            _ => Received::Nothing,
        }
    }

    /// The next frame to send at `now_ms`, or `None`. `flow_stop` is the
    /// co-processor's flow-control line (true: do not send). `piece` gives
    /// the next tunnel packet when a downlink slot is free; it is called
    /// only then. Call until it returns `None`.
    pub fn poll(
        &mut self,
        now_ms: u32,
        flow_stop: bool,
        piece: impl FnOnce() -> Option<Packet>,
    ) -> Option<Frame> {
        let due = self.shutdown_ack
            || self.autoupdate_due(now_ms)
            || (!self.ready_sent && self.started)
            || self.credits > 0;
        if !due {
            return None;
        }
        if flow_stop {
            self.counters.flow_stops = self.counters.flow_stops.wrapping_add(1);
            return None;
        }
        if self.shutdown_ack {
            self.shutdown_ack = false;
            return Some(pm::shutdown_ack());
        }
        if self.autoupdate_due(now_ms) {
            self.started = true;
            self.autoupdate_at = now_ms;
            return Some(pm::battery_autoupdate());
        }
        if !self.ready_sent {
            self.ready_sent = true;
            return Some(pm::radio_ready());
        }
        self.credits = self.credits.saturating_sub(1);
        self.counters.radio_tx = self.counters.radio_tx.wrapping_add(1);
        Some(piece().unwrap_or_else(Packet::null).to_frame())
    }

    fn autoupdate_due(&self, now_ms: u32) -> bool {
        !self.started
            || (!self.battery_seen && since(now_ms, self.autoupdate_at) >= AUTOUPDATE_RETRY_MS)
    }

    /// Whether radio packets arrive (the last at most
    /// [`LINK_TIMEOUT_MS`] ago).
    #[must_use]
    pub fn link_alive(&self, now_ms: u32) -> bool {
        self.last_radio
            .is_some_and(|t| since(now_ms, t) <= LINK_TIMEOUT_MS)
    }

    /// The radio's received signal strength, dBm, if reported in the last
    /// [`RSSI_TIMEOUT_MS`] (Crazyradio only: BLE does not report it).
    #[must_use]
    pub fn rssi_dbm(&self, now_ms: u32) -> Option<i16> {
        self.rssi
            .filter(|&(_, t)| since(now_ms, t) <= RSSI_TIMEOUT_MS)
            .map(|(r, _)| r)
    }

    /// The latest battery report, whether passed on or not.
    #[must_use]
    pub const fn battery(&self) -> Option<BatteryState> {
        self.battery
    }

    /// Counters since start.
    #[must_use]
    pub const fn counters(&self) -> Counters {
        self.counters
    }
}
