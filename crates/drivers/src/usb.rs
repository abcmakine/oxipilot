// SPDX-License-Identifier: BSD-3-Clause
//! USB device helpers that do not depend on a chip.
//!
//! [`OutWatch`] decides when a Synopsys OTG (STM32 `OTG_FS`) bulk OUT
//! endpoint that the USB driver left unable to receive must be armed again.
//!
//! embassy-usb-synopsys-otg 0.3.3 arms an OUT endpoint for one packet and,
//! after handing that packet to a reader, arms it again by clearing NAK only
//! (it never sets `EPENA` again after the first arm). On the bench
//! (2026-11-21) a single host write of 64 bytes or more, so one whose first
//! USB packet is full size, left the endpoint unable to receive for good
//! while the host's write timed out. The driver only re-arms when it
//! delivers a packet, so an endpoint that NAKs, or is disabled, while the
//! driver holds no packet never recovers by itself. The firmware asks this
//! watch, while a read is pending and the interrupt cannot run, whether to
//! arm the endpoint the way the reference stacks do (transfer size, one
//! packet, clear NAK, enable).
//!
//! [`InWatch`] (module `in_watch`) decides when the IN direction has
//! stopped for good while a host is there, so the firmware re-attaches.

mod in_watch;

pub use in_watch::{IN_STALL_MS, InWatch, REATTACH_HOLDOFF_MS};

/// The OUT endpoint as its control register and the core's interrupt status
/// show it, read while the USB interrupt cannot run.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct OutState {
    /// The endpoint is active (configured by the host).
    pub active: bool,
    /// `EPENA`: the endpoint is enabled for a transfer.
    pub enabled: bool,
    /// `NAKSTS`: the core answers this endpoint's OUT tokens with NAK.
    pub nak: bool,
    /// `RXFLVL`: the receive FIFO holds an entry the interrupt has not taken
    /// yet (a packet on its way to the driver).
    pub fifo_pending: bool,
}

/// How long a disabled endpoint (`EPENA` clear, NAK clear) is left alone
/// after a short packet before it is armed again, ms. Far below a host's
/// write timeout (1.5 s on the bench), long enough that an endpoint that
/// receives fine while it reads disabled is armed only a few times a second.
pub const DISABLED_REARM_MS: u64 = 200;

/// When to arm the OUT endpoint again. One per endpoint; fed every packet
/// the driver delivers and asked only while the driver holds no packet.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct OutWatch {
    /// The last delivered packet was full size: the transfer ended on the
    /// packet count, the case the driver's NAK-only re-arm was seen to miss.
    last_full: bool,
    /// Since when the endpoint has been seen disabled with NAK clear, ms.
    disabled_since_ms: Option<u64>,
}

impl OutWatch {
    /// A watch that has seen no packet yet.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            last_full: false,
            disabled_since_ms: None,
        }
    }

    /// Whether the last delivered packet was full size (and the endpoint
    /// has not been armed for it yet).
    #[must_use]
    pub const fn last_full(&self) -> bool {
        self.last_full
    }

    /// The driver delivered a packet of `len` bytes on an endpoint of
    /// `max_packet` bytes (and armed the endpoint its own way).
    pub fn delivered(&mut self, len: usize, max_packet: usize) {
        self.last_full = len >= max_packet && max_packet > 0;
        self.disabled_since_ms = None;
    }

    /// Whether to arm the endpoint now. Called only while a read is pending
    /// and the driver holds no packet, with `ep` read in the same critical
    /// section; `now_ms` is a monotonic clock (a step back counts as no
    /// time passed).
    pub fn check(&mut self, ep: OutState, now_ms: u64) -> bool {
        // Not configured, or a packet still on its way: the driver arms the
        // endpoint itself once it has delivered that packet.
        if !ep.active || ep.fifo_pending {
            self.disabled_since_ms = None;
            return false;
        }
        let rearm = if ep.nak {
            // NAK with no packet held: nothing in the driver would clear it.
            true
        } else if ep.enabled {
            self.disabled_since_ms = None;
            false
        } else if self.last_full {
            true
        } else {
            let since = *self.disabled_since_ms.get_or_insert(now_ms);
            now_ms.saturating_sub(since) >= DISABLED_REARM_MS
        };
        if rearm {
            self.last_full = false;
            self.disabled_since_ms = None;
        }
        rearm
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const IDLE: OutState = OutState {
        active: true,
        enabled: true,
        nak: false,
        fifo_pending: false,
    };

    #[test]
    fn an_endpoint_ready_to_receive_is_left_alone() {
        let mut w = OutWatch::new();
        w.delivered(64, 64);
        assert!(!w.check(IDLE, 0));
        assert!(!w.check(IDLE, 10_000));
    }

    #[test]
    fn a_nak_with_no_packet_held_is_cleared_at_once() {
        let mut w = OutWatch::new();
        w.delivered(10, 64);
        let ep = OutState { nak: true, ..IDLE };
        assert!(w.check(ep, 0));
        // And again whenever it comes back.
        assert!(w.check(ep, 1));
    }

    #[test]
    fn nothing_is_done_while_a_packet_is_on_its_way() {
        let mut w = OutWatch::new();
        w.delivered(64, 64);
        let ep = OutState {
            nak: true,
            enabled: false,
            fifo_pending: true,
            ..IDLE
        };
        assert!(!w.check(ep, 0));
        assert!(!w.check(ep, 60_000));
    }

    #[test]
    fn an_unconfigured_endpoint_is_left_to_the_stack() {
        let mut w = OutWatch::new();
        w.delivered(64, 64);
        let ep = OutState {
            active: false,
            enabled: false,
            nak: true,
            fifo_pending: false,
        };
        assert!(!w.check(ep, 0));
    }

    #[test]
    fn a_disabled_endpoint_after_a_full_packet_is_armed_at_once() {
        let mut w = OutWatch::new();
        w.delivered(64, 64);
        let ep = OutState {
            enabled: false,
            ..IDLE
        };
        assert!(w.check(ep, 5));
        // Armed once for that packet; after that the slow rule applies.
        assert!(!w.check(ep, 6));
    }

    #[test]
    fn a_disabled_endpoint_after_a_short_packet_waits_its_time() {
        let mut w = OutWatch::new();
        w.delivered(35, 64);
        let ep = OutState {
            enabled: false,
            ..IDLE
        };
        assert!(!w.check(ep, 1_000));
        assert!(!w.check(ep, 1_000 + DISABLED_REARM_MS - 1));
        assert!(w.check(ep, 1_000 + DISABLED_REARM_MS));
        // The wait starts over after an arm.
        assert!(!w.check(ep, 1_000 + DISABLED_REARM_MS + 1));
    }

    #[test]
    fn a_delivered_packet_restarts_the_disabled_wait() {
        let mut w = OutWatch::new();
        let ep = OutState {
            enabled: false,
            ..IDLE
        };
        assert!(!w.check(ep, 0));
        w.delivered(20, 64);
        assert!(!w.check(ep, DISABLED_REARM_MS));
        assert!(w.check(ep, 2 * DISABLED_REARM_MS));
    }

    #[test]
    fn an_enabled_endpoint_restarts_the_disabled_wait() {
        let mut w = OutWatch::new();
        let ep = OutState {
            enabled: false,
            ..IDLE
        };
        assert!(!w.check(ep, 0));
        assert!(!w.check(IDLE, 100));
        assert!(!w.check(ep, DISABLED_REARM_MS));
    }

    #[test]
    fn a_clock_step_back_does_not_panic_or_arm() {
        let mut w = OutWatch::new();
        let ep = OutState {
            enabled: false,
            ..IDLE
        };
        assert!(!w.check(ep, 1_000));
        assert!(!w.check(ep, 0));
    }

    #[test]
    fn a_zero_max_packet_is_never_full() {
        let mut w = OutWatch::new();
        w.delivered(0, 0);
        let ep = OutState {
            enabled: false,
            ..IDLE
        };
        assert!(!w.check(ep, 0));
    }
}
