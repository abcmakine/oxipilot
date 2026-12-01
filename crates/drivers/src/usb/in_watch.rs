// SPDX-License-Identifier: BSD-3-Clause
//! When to drop off the bus and attach again because the IN direction (board
//! to host) has stopped while a host is there.
//!
//! The firmware aborts an IN packet the host does not take within its write
//! timeout. That brings the link back when nobody was reading (the port
//! closed, a cable pulled with a battery on). On the Cube Orange
//! (2026-12-01, a compass calibration turned by hand on a moving USB cable)
//! the stream stopped and stayed stopped although the host opened the port
//! again and wrote to it: the abort no longer helped. Whatever was wedged,
//! the board's endpoint or the host's pipe, a re-enumeration resets both
//! sides, so the firmware detaches (soft disconnect), cleans its endpoints
//! while no host is on the bus and attaches again. This watch decides when.
//!
//! A write that succeeds right after an aborted one proves nothing: the
//! abort itself freed the endpoint. Only two successful writes in a row
//! show that the host took the first packet.

/// How long a host may be there without taking a single packet before the
/// board re-attaches, ms. Far above a host's ordinary pauses (a packet is
/// taken within a few milliseconds while a port is open and read).
pub const IN_STALL_MS: u64 = 3_000;

/// The least time between two re-attaches, ms: a host needs about a second
/// to enumerate the device again and an application to reopen the port.
pub const REATTACH_HOLDOFF_MS: u64 = 10_000;

/// The IN direction's progress and the host's presence, fed by the link's
/// writes and asked after a write that timed out.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct InWatch {
    /// The previous write succeeded (no abort since).
    prev_ok: bool,
    /// When the host last took a packet (or the watch started a new
    /// window), ms.
    taken_ms: Option<u64>,
    /// When the host was last seen sending (an OUT packet), ms.
    host_ms: Option<u64>,
    /// No re-attach before this time, ms.
    holdoff_until_ms: u64,
}

impl InWatch {
    /// A watch that has seen nothing yet.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            prev_ok: false,
            taken_ms: None,
            host_ms: None,
            holdoff_until_ms: 0,
        }
    }

    /// A packet write finished: `ok` when the driver queued it, false when
    /// it timed out and was aborted.
    pub fn written(&mut self, ok: bool, now_ms: u64) {
        if ok && self.prev_ok {
            self.taken_ms = Some(now_ms);
        }
        self.prev_ok = ok;
    }

    /// The host sent a packet (it is there and talking).
    pub fn host_seen(&mut self, now_ms: u64) {
        self.host_ms = Some(now_ms);
    }

    /// Whether to re-attach now. Asked after a timed-out write; `dtr` is
    /// the host's DTR line (an application holds the port open). A host is
    /// there when DTR is set or it sent something within [`IN_STALL_MS`].
    /// `now_ms` is a monotonic clock (a step back counts as no time
    /// passed). A yes starts the hold-off and a new stall window.
    pub fn should_reattach(&mut self, dtr: bool, now_ms: u64) -> bool {
        let taken = *self.taken_ms.get_or_insert(now_ms);
        let host = dtr
            || self
                .host_ms
                .is_some_and(|t| now_ms.saturating_sub(t) < IN_STALL_MS);
        let stalled = now_ms.saturating_sub(taken) >= IN_STALL_MS;
        if !(host && stalled && now_ms >= self.holdoff_until_ms) {
            return false;
        }
        self.holdoff_until_ms = now_ms.saturating_add(REATTACH_HOLDOFF_MS);
        self.taken_ms = Some(now_ms);
        self.host_ms = None;
        self.prev_ok = false;
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Writes that alternate between a timeout and a success, as when every
    /// packet is aborted, from `from` to `to` ms every 100 ms.
    fn aborting(w: &mut InWatch, from: u64, to: u64) {
        let mut t = from;
        while t < to {
            w.written(false, t);
            w.written(true, t);
            t += 100;
        }
    }

    #[test]
    fn a_host_that_takes_packets_is_never_dropped() {
        let mut w = InWatch::new();
        for t in (0..60_000).step_by(10) {
            w.written(true, t);
        }
        // A single late packet now and then is no stall.
        w.written(false, 60_000);
        assert!(!w.should_reattach(true, 60_000));
    }

    #[test]
    fn a_success_right_after_an_abort_is_not_progress() {
        let mut w = InWatch::new();
        assert!(!w.should_reattach(true, 0));
        aborting(&mut w, 0, 3_000);
        assert!(w.should_reattach(true, 3_000));
    }

    #[test]
    fn a_closed_port_is_left_alone() {
        // Nobody reads and nobody writes: the abort is enough, a
        // re-attach would only make the host re-enumerate a closed port.
        let mut w = InWatch::new();
        assert!(!w.should_reattach(false, 0));
        aborting(&mut w, 0, 60_000);
        assert!(!w.should_reattach(false, 60_000));
    }

    #[test]
    fn a_host_that_writes_counts_as_there_without_dtr() {
        let mut w = InWatch::new();
        assert!(!w.should_reattach(false, 0));
        aborting(&mut w, 0, 3_000);
        w.host_seen(2_500);
        assert!(w.should_reattach(false, 3_000));
    }

    #[test]
    fn an_old_host_packet_does_not_count() {
        let mut w = InWatch::new();
        w.host_seen(0);
        assert!(!w.should_reattach(false, 0));
        aborting(&mut w, 0, 5_000);
        assert!(!w.should_reattach(false, 5_000));
    }

    #[test]
    fn re_attaches_are_spaced_by_the_hold_off() {
        let mut w = InWatch::new();
        assert!(!w.should_reattach(true, 0));
        aborting(&mut w, 0, 3_000);
        assert!(w.should_reattach(true, 3_000));
        aborting(&mut w, 3_000, 12_900);
        assert!(!w.should_reattach(true, 12_900));
        assert!(w.should_reattach(true, 13_000));
    }

    #[test]
    fn progress_after_a_re_attach_ends_the_stall() {
        let mut w = InWatch::new();
        assert!(!w.should_reattach(true, 0));
        aborting(&mut w, 0, 3_000);
        assert!(w.should_reattach(true, 3_000));
        for t in (3_000..20_000).step_by(10) {
            w.written(true, t);
        }
        w.written(false, 20_000);
        assert!(!w.should_reattach(true, 20_000));
    }

    #[test]
    fn a_clock_step_back_does_not_panic_or_re_attach() {
        let mut w = InWatch::new();
        assert!(!w.should_reattach(true, 5_000));
        w.written(true, 5_000);
        w.written(true, 5_100);
        assert!(!w.should_reattach(true, 10));
        // At the clock's end the hold-off saturates instead of wrapping.
        assert!(w.should_reattach(true, u64::MAX));
        assert!(!w.should_reattach(true, u64::MAX));
    }
}
