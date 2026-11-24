// SPDX-License-Identifier: BSD-3-Clause
//! MAVLink through the Crazyflie's Bluetooth link, as pure logic: what
//! goes up next, and what a received value means.
//!
//! The link (ADR-0024 D4, and OxiDeck's `ble-profiles/crazyflie-2.toml`,
//! whose numbers were measured on the device):
//!
//! - A Bluetooth value is at most 20 bytes: one control byte (start bit,
//!   2-bit packet id, 5-bit length), then a CRTP packet. MAVLink rides in
//!   CRTP port 10 as a byte stream cut into pieces of 18 bytes, so one
//!   piece is exactly one value.
//! - Values go up one at a time, [`SPACING`] apart; faster ones are
//!   dropped by the radio. The vehicle answers each with one packet of
//!   its own, so when nothing waits a null packet goes up as a poll.
//!
//! That is about 22 values, 400 bytes, a second in each direction, for
//! everything. So the uplink is ordered by what a pilot needs:
//!
//! - Only the newest stick frame is kept. An older one that has not gone
//!   up is replaced, never queued: stale sticks are worse than none.
//! - Stick frames and the other frames (heartbeat, a ground station's
//!   requests) take turns frame by frame, so neither starves the other.
//! - A command (`COMMAND_LONG`: arm, the forced disarm) goes before both,
//!   after the frame in progress only.
//! - A frame in progress is finished first: the stream has no framing of
//!   its own.

use std::collections::VecDeque;
use std::time::Duration;

use oxi_crtp::crtp::Packet;
use oxi_crtp::tunnel;

/// Time between two values sent up (the profile's `uplink_spacing_us`).
pub const SPACING: Duration = Duration::from_millis(45);
/// The largest Bluetooth value, bytes.
pub const VALUE_MAX: usize = 20;
/// Bytes of other frames kept waiting at most; a frame that does not fit
/// is refused whole.
pub const QUEUE_MAX: usize = 1024;
/// The MAVLink message id of `MANUAL_CONTROL`.
const MANUAL_CONTROL: u32 = 69;
/// The MAVLink message id of `COMMAND_LONG`.
const COMMAND_LONG: u32 = 76;

const fn control(start: bool, pid: u8, len_field: u8) -> u8 {
    ((start as u8) << 7) | ((pid & 0x03) << 5) | (len_field & 0x1F)
}

/// One CRTP packet as the Bluetooth values that carry it: the first with
/// the start bit and the packet's length minus one, a second one only
/// when the packet is longer than 19 bytes.
pub fn values(packet: &Packet, pid: u8) -> Vec<Vec<u8>> {
    let mut raw = [0u8; 32];
    let Some(n) = packet.encode(&mut raw) else {
        return Vec::new();
    };
    let split = n.min(VALUE_MAX - 1);
    let len_field = u8::try_from(n.saturating_sub(1)).unwrap_or(0x1F);
    let mut first = vec![control(true, pid, len_field)];
    first.extend_from_slice(&raw[..split]);
    let mut out = vec![first];
    if n > split {
        let mut next = vec![control(false, pid, 0)];
        next.extend_from_slice(&raw[split..n]);
        out.push(next);
    }
    out
}

/// The message id of a MAVLink 2 frame.
fn message_id(frame: &[u8]) -> Option<u32> {
    (frame.len() >= 10 && frame[0] == 0xFD)
        .then(|| u32::from(frame[7]) | u32::from(frame[8]) << 8 | u32::from(frame[9]) << 16)
}

/// Counters of the uplink, for the status line.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct UpStats {
    /// Stick frames that went up whole.
    pub sticks_sent: u64,
    /// Stick frames replaced by a newer one before they went up.
    pub sticks_replaced: u64,
    /// Other frames that went up whole.
    pub others_sent: u64,
    /// Other frames refused because the queue was full.
    pub others_refused: u64,
    /// Null packets sent as polls.
    pub polls: u64,
}

/// The sending side.
#[derive(Default)]
pub struct Uplink {
    sticks: Option<Vec<u8>>,
    commands: VecDeque<Vec<u8>>,
    others: VecDeque<Vec<u8>>,
    queued: usize,
    /// The frame going up, how much of it went, and whether it is sticks.
    current: Option<(Vec<u8>, usize, bool)>,
    /// The last whole frame was a stick frame: an other frame is due.
    sticks_went: bool,
    /// The frame going up is a command.
    command_now: bool,
    pid: u8,
    backlog: VecDeque<Vec<u8>>,
    stats: UpStats,
}

impl Uplink {
    /// Takes a MAVLink frame for the vehicle; false when it was refused.
    pub fn push(&mut self, frame: &[u8]) -> bool {
        match message_id(frame) {
            Some(MANUAL_CONTROL) => {
                if self.sticks.replace(frame.to_vec()).is_some() {
                    self.stats.sticks_replaced += 1;
                }
                return true;
            }
            // Never refused and never behind a queue: a disarm among them.
            Some(COMMAND_LONG) => {
                self.commands.push_back(frame.to_vec());
                return true;
            }
            _ => {}
        }
        if self.queued + frame.len() > QUEUE_MAX {
            self.stats.others_refused += 1;
            return false;
        }
        self.queued += frame.len();
        self.others.push_back(frame.to_vec());
        true
    }

    pub const fn stats(&self) -> UpStats {
        self.stats
    }

    /// Forgets everything waiting (the connection was lost: nothing queued
    /// for it is sent later).
    pub fn clear(&mut self) {
        self.sticks = None;
        self.commands.clear();
        self.others.clear();
        self.queued = 0;
        self.current = None;
        self.backlog.clear();
    }

    fn start_frame(&mut self) {
        if let Some(frame) = self.commands.pop_front() {
            // Counted with the other frames; the turn order is not changed.
            self.current = Some((frame, 0, self.sticks_went));
            self.command_now = true;
            return;
        }
        let other_due = self.sticks_went || self.sticks.is_none();
        let next = if other_due && !self.others.is_empty() {
            self.others.pop_front().map(|f| (f, false))
        } else {
            self.sticks.take().map(|f| (f, true))
        };
        if let Some((frame, sticks)) = next {
            if !sticks {
                self.queued = self.queued.saturating_sub(frame.len());
            }
            self.current = Some((frame, 0, sticks));
        }
    }

    /// The next Bluetooth value to write, called once per [`SPACING`]: a
    /// piece of the frame in turn, or a null packet as a poll.
    pub fn next_value(&mut self) -> Vec<u8> {
        if let Some(v) = self.backlog.pop_front() {
            return v;
        }
        if self.current.is_none() {
            self.start_frame();
        }
        let packet = match self.current.take() {
            Some((frame, at, sticks)) => {
                let end = (at + tunnel::PIECE).min(frame.len());
                let packet = tunnel::packet(&frame[at..end]);
                if end < frame.len() {
                    self.current = Some((frame, end, sticks));
                } else if core::mem::take(&mut self.command_now) {
                    self.stats.others_sent += 1;
                } else {
                    self.sticks_went = sticks;
                    if sticks {
                        self.stats.sticks_sent += 1;
                    } else {
                        self.stats.others_sent += 1;
                    }
                }
                packet
            }
            None => None,
        };
        let packet = packet.unwrap_or_else(|| {
            self.stats.polls += 1;
            Packet::null()
        });
        let pid = self.pid;
        self.pid = (self.pid + 1) & 0x03;
        self.backlog.extend(values(&packet, pid));
        self.backlog.pop_front().unwrap_or_default()
    }
}

/// The receiving side: Bluetooth values in, tunnelled MAVLink bytes out.
#[derive(Default)]
pub struct Downlink {
    /// A first fragment waiting for its continuation: packet id, the
    /// packet's length, and the bytes so far.
    pending: Option<(u8, usize, Vec<u8>)>,
    lost: u64,
}

impl Downlink {
    /// Values that could not be used (a continuation without its start,
    /// or a start whose continuation never came).
    pub const fn lost(&self) -> u64 {
        self.lost
    }

    /// Takes one notified value; returns the MAVLink bytes it completes
    /// (empty for a null packet, another port, or half a packet).
    pub fn push(&mut self, value: &[u8]) -> Vec<u8> {
        let Some((&ctrl, data)) = value.split_first() else {
            return Vec::new();
        };
        let pid = (ctrl >> 5) & 0x03;
        let whole = if ctrl & 0x80 != 0 {
            if self.pending.take().is_some() {
                self.lost += 1;
            }
            let want = usize::from(ctrl & 0x1F) + 1;
            if data.len() >= VALUE_MAX - 1 && want > data.len() {
                self.pending = Some((pid, want, data.to_vec()));
                return Vec::new();
            }
            data[..want.min(data.len())].to_vec()
        } else {
            match self.pending.take() {
                Some((p, want, mut bytes)) if p == pid => {
                    bytes.extend_from_slice(data);
                    bytes.truncate(want);
                    bytes
                }
                other => {
                    self.lost += 1 + u64::from(other.is_some());
                    return Vec::new();
                }
            }
        };
        Packet::parse(&whole)
            .as_ref()
            .and_then(tunnel::payload)
            .map(<[u8]>::to_vec)
            .unwrap_or_default()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A MAVLink 2 frame of `total` bytes with message id `id`.
    fn frame(id: u8, total: usize, fill: u8) -> Vec<u8> {
        let mut f = vec![0xFD, 0, 0, 0, 0, 255, 191, id, 0, 0];
        f.resize(total, fill);
        f
    }

    /// The MAVLink bytes a value carries up, by reading it as the vehicle
    /// would; `None` for a poll.
    fn carried(value: &[u8]) -> Option<Vec<u8>> {
        let bytes = Downlink::default().push(value);
        (!bytes.is_empty()).then_some(bytes)
    }

    fn drain(up: &mut Uplink, values: usize) -> Vec<Option<Vec<u8>>> {
        (0..values).map(|_| carried(&up.next_value())).collect()
    }

    #[test]
    fn an_18_byte_frame_is_one_value_of_20_bytes() {
        let mut up = Uplink::default();
        let f = frame(69, 18, 7);
        assert!(up.push(&f));
        let v = up.next_value();
        assert_eq!(v.len(), VALUE_MAX);
        assert_eq!(v[0], 0x80 | 0x12, "start bit, packet id 0, length 19 - 1");
        assert_eq!(carried(&v), Some(f));
    }

    #[test]
    fn with_nothing_waiting_a_null_packet_polls_the_vehicle() {
        let mut up = Uplink::default();
        assert_eq!(up.next_value(), vec![0x80, 0xF3]);
        assert_eq!(
            up.next_value(),
            vec![0x80 | 0x20, 0xF3],
            "the packet id counts on"
        );
        assert_eq!(up.stats().polls, 2);
    }

    #[test]
    fn only_the_newest_stick_frame_goes_up() {
        let mut up = Uplink::default();
        assert!(up.push(&frame(69, 18, 1)));
        assert!(up.push(&frame(69, 18, 2)));
        assert!(up.push(&frame(69, 18, 3)));
        assert_eq!(drain(&mut up, 2), vec![Some(frame(69, 18, 3)), None]);
        assert_eq!(up.stats().sticks_replaced, 2);
        assert_eq!(up.stats().sticks_sent, 1);
    }

    #[test]
    fn a_frame_in_progress_is_finished_before_newer_sticks() {
        let mut up = Uplink::default();
        let long = frame(69, 20, 1);
        assert!(up.push(&long));
        let first = carried(&up.next_value()).unwrap();
        assert!(up.push(&frame(69, 18, 2)));
        let second = carried(&up.next_value()).unwrap();
        assert_eq!([first, second].concat(), long);
        assert_eq!(carried(&up.next_value()), Some(frame(69, 18, 2)));
    }

    #[test]
    fn sticks_and_other_frames_take_turns() {
        let mut up = Uplink::default();
        for n in 0..3 {
            assert!(up.push(&frame(0, 18, 10 + n)));
        }
        let mut order = Vec::new();
        for n in 0..3 {
            assert!(up.push(&frame(69, 18, n)));
            order.extend(drain(&mut up, 2).into_iter().flatten().map(|f| f[7]));
        }
        assert_eq!(order, vec![69, 0, 69, 0, 69, 0]);
    }

    #[test]
    fn other_frames_alone_go_up_one_after_another() {
        let mut up = Uplink::default();
        assert!(up.push(&frame(0, 18, 1)));
        assert!(up.push(&frame(20, 18, 2)));
        let got: Vec<u8> = drain(&mut up, 2)
            .into_iter()
            .flatten()
            .map(|f| f[7])
            .collect();
        assert_eq!(got, vec![0, 20]);
    }

    #[test]
    fn a_command_goes_before_sticks_and_other_frames_and_is_never_refused() {
        let mut up = Uplink::default();
        let big = frame(22, 200, 0);
        while up.push(&big) {}
        assert!(up.push(&frame(69, 18, 1)));
        assert!(
            up.push(&frame(76, 18, 2)),
            "a command is taken with the queue full"
        );
        let first = carried(&up.next_value()).unwrap();
        assert_eq!(first[7], 76);
        let second = carried(&up.next_value()).unwrap();
        assert_eq!(second[7], 69, "the sticks keep their turn after it");
    }

    #[test]
    fn a_full_queue_refuses_the_frame_whole_and_sticks_still_pass() {
        let mut up = Uplink::default();
        let big = frame(22, 200, 0);
        let taken = (0..10).filter(|_| up.push(&big)).count();
        assert_eq!(taken, QUEUE_MAX / 200);
        assert_eq!(up.stats().others_refused, 10 - (QUEUE_MAX / 200) as u64);
        assert!(up.push(&frame(69, 18, 1)));
    }

    #[test]
    fn a_lost_connection_forgets_what_was_waiting() {
        let mut up = Uplink::default();
        assert!(up.push(&frame(69, 30, 1)));
        let _ = up.next_value();
        up.clear();
        assert_eq!(carried(&up.next_value()), None);
    }

    #[test]
    fn a_packet_in_two_values_comes_out_whole() {
        let p = tunnel::packet(&[5u8; 30]).unwrap();
        let v = values(&p, 2);
        assert_eq!(v.len(), 2);
        let mut down = Downlink::default();
        assert!(down.push(&v[0]).is_empty());
        assert_eq!(down.push(&v[1]), vec![5u8; 30]);
        assert_eq!(down.lost(), 0);
    }

    #[test]
    fn a_continuation_without_its_start_is_counted_and_dropped() {
        let p = tunnel::packet(&[5u8; 30]).unwrap();
        let v = values(&p, 1);
        let mut down = Downlink::default();
        assert!(down.push(&v[1]).is_empty());
        assert_eq!(down.lost(), 1);
    }

    #[test]
    fn a_null_packet_or_an_empty_value_carries_nothing() {
        let mut down = Downlink::default();
        assert!(down.push(&[0x80, 0xF3]).is_empty());
        assert!(down.push(&[]).is_empty());
        assert!(down.push(&[0x80]).is_empty());
    }
}
