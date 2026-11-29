// SPDX-License-Identifier: BSD-3-Clause
//! USB transfers: the timed packet write, aborting stuck IN transfers,
//! the reset hook, the receive task and its statistics, the OUT endpoint
//! check.

use super::*;

/// How long one USB packet may wait for the host. A host that listens takes
/// a packet within a millisecond or two.
pub(crate) const USB_WRITE_TIMEOUT: embassy_time::Duration =
    embassy_time::Duration::from_millis(100);

/// Writes one USB packet, giving up after [`USB_WRITE_TIMEOUT`].
///
/// The board does not sense VBUS, so a pulled cable is not reported while a
/// battery keeps the board alive: an unbounded write then waits for ever,
/// and after the cable comes back the link stays silent until a reboot
/// (seen on the bench, 2026-11-17). A write that times out counts as a lost
/// link: the caller drops the frame and waits for the connection again.
pub(crate) async fn write_packet(class: &mut Usb, chunk: &[u8]) -> Result<(), EndpointError> {
    match embassy_time::with_timeout(USB_WRITE_TIMEOUT, class.write_packet(chunk)).await {
        Ok(r) => r,
        Err(_) => {
            // The backstop for a host that is there but not reading, and
            // for a pull the reset hook has not seen yet.
            abort_usb_in_transfers();
            Err(EndpointError::Disabled)
        }
    }
}

/// USB packets given up on since boot (status slot 7 shows it).
pub(crate) static USB_ABORTS: AtomicU32 = AtomicU32::new(0);

/// Cancels the IN transfers the host never took.
///
/// A packet handed to the USB core stays "enabled" (`EPENA`) until the host
/// takes it. The driver waits for that before the next write, and software
/// cannot clear the bit: only a finished transfer or an endpoint disable
/// does. embassy-usb-synopsys-otg 0.3.3 disables an endpoint only when the
/// stack turns it off, which a bus reset does not do. So after a cable pull
/// with the board still powered, the packet that was waiting blocks every
/// later write, also once the host is back (fixed upstream, not released
/// yet). The way out is the core's own: NAK, wait until it holds, disable,
/// wait until the core lets go, flush the endpoint's FIFO.
///
/// Runs in the I/O executor (never in the control interrupt) and waits at
/// most [`USB_ABORT_WAIT_US`] twice per endpoint; interrupts are off only
/// around the register updates.
pub(crate) fn abort_usb_in_transfers() {
    let r = pac::USB_OTG_FS;
    let wait = |done: &dyn Fn() -> bool| {
        let t0 = embassy_time::Instant::now();
        while !done() && t0.elapsed().as_micros() < USB_ABORT_WAIT_US {}
    };
    let mut any = false;
    // Endpoint 0 belongs to the stack's control pipe.
    for i in 1..4usize {
        if !r.diepctl(i).read().epena() {
            continue;
        }
        any = true;
        critical_section::with(|_| r.diepctl(i).modify(|w| w.set_snak(true)));
        wait(&|| r.diepint(i).read().inepne());
        critical_section::with(|_| {
            r.diepctl(i).modify(|w| {
                w.set_snak(true);
                w.set_epdis(true);
            });
        });
        wait(&|| !r.diepctl(i).read().epena());
        critical_section::with(|_| {
            // Write one to clear.
            r.diepint(i).write(|w| w.set_epdisd(true));
            r.grstctl().write(|w| {
                w.set_txfflsh(true);
                w.set_txfnum(i as _);
            });
        });
        wait(&|| !r.grstctl().read().txfflsh());
    }
    if any {
        USB_ABORTS.fetch_add(1, Ordering::Relaxed);
    }
}

/// Longest wait for the USB core in one step of an abort, microseconds.
pub(crate) const USB_ABORT_WAIT_US: u64 = 2_000;

/// Cancels stale IN transfers at every bus reset, so the link is back as
/// soon as the host has configured the device again.
pub(crate) struct UsbResetHook;

impl embassy_usb::Handler for UsbResetHook {
    fn reset(&mut self) {
        abort_usb_in_transfers();
    }
}

/// The CDC data endpoints' packet size, bytes (USB full speed bulk).
pub(crate) const USB_PACKET: usize = 64;

/// How long a half-received frame may wait for its rest, ms. A host write
/// reaches the board in back-to-back packets; a pause this long means the
/// rest was lost (the host gave up on the write).
pub(crate) const STALE_FRAME_MS: u64 = 500;

/// How often `usb_rx` looks at the OUT endpoint while no packet comes, ms.
pub(crate) const USB_RX_CHECK_MS: u64 = 2;

/// Bytes from `usb_rx` to the USB link: more than one long host write.
pub(crate) static USB_RX_BYTES: Pipe<CriticalSectionRawMutex, 512> = Pipe::new();

/// The USB receive path's counters and register snapshots (bench
/// 2026-11-21), shown by [`usb_rx_text`].
pub(crate) struct UsbRxStats {
    /// Packets the driver delivered, their bytes, the empty ones.
    packets: AtomicU32,
    bytes: AtomicU32,
    zero: AtomicU32,
    /// Reads that returned `Disabled` / `BufferOverflow`.
    disabled: AtomicU32,
    overflow: AtomicU32,
    /// Re-arms by reason: NAK held, disabled after a full packet, disabled
    /// for `DISABLED_REARM_MS`.
    rearm_nak: AtomicU32,
    rearm_full: AtomicU32,
    rearm_idle: AtomicU32,
    /// Longest time between two looks at the endpoint, ms.
    gap_max_ms: AtomicU32,
    /// Waits because the link had not taken the bytes yet.
    pipe_waits: AtomicU32,
    /// The link's parser: bytes skipped, bytes held now, half frames cut
    /// after a pause (`STALE_FRAME_MS`), frames handled.
    parser_dropped: AtomicU32,
    parser_pending: AtomicU32,
    pub(crate) stale_cuts: AtomicU32,
    pub(crate) frames: AtomicU32,
    /// Registers when a re-arm was decided (before it): DOEPCTL, DOEPTSIZ,
    /// DOEPINT, GINTSTS, GRXSTSR (the FIFO's top entry, not popped).
    snap: [AtomicU32; 5],
}

impl UsbRxStats {
    const fn new() -> Self {
        Self {
            packets: AtomicU32::new(0),
            bytes: AtomicU32::new(0),
            zero: AtomicU32::new(0),
            disabled: AtomicU32::new(0),
            overflow: AtomicU32::new(0),
            rearm_nak: AtomicU32::new(0),
            rearm_full: AtomicU32::new(0),
            rearm_idle: AtomicU32::new(0),
            gap_max_ms: AtomicU32::new(0),
            pipe_waits: AtomicU32::new(0),
            parser_dropped: AtomicU32::new(0),
            parser_pending: AtomicU32::new(0),
            stale_cuts: AtomicU32::new(0),
            frames: AtomicU32::new(0),
            snap: [const { AtomicU32::new(0) }; 5],
        }
    }

    /// The count of events worth showing at once (errors, re-arms, cuts).
    pub(crate) fn events(&self) -> u32 {
        [
            &self.zero,
            &self.disabled,
            &self.overflow,
            &self.rearm_nak,
            &self.rearm_full,
            &self.rearm_idle,
            &self.stale_cuts,
        ]
        .iter()
        .fold(0u32, |s, a| s.wrapping_add(a.load(Ordering::Relaxed)))
    }

    pub(crate) fn note_parser(&self, dropped: u32, pending: usize) {
        self.parser_dropped.store(dropped, Ordering::Relaxed);
        self.parser_pending.store(
            u32::try_from(pending).unwrap_or(u32::MAX),
            Ordering::Relaxed,
        );
    }
}

pub(crate) static USB_RX: UsbRxStats = UsbRxStats::new();

/// How many USB receive lines [`usb_rx_text`] has.
pub(crate) const USB_LINES: u8 = 4;

/// USB receive line `k` (0..[`USB_LINES`]).
pub(crate) fn usb_rx_text(k: u8) -> StatusText {
    let s = &USB_RX;
    let l = |a: &AtomicU32| a.load(Ordering::Relaxed);
    let mut t = TextBuf { b: [0; 50], n: 0 };
    let _ = match k {
        0 => write!(
            t,
            "usbrx p{} b{} z{} d{} o{} w{}",
            l(&s.packets),
            l(&s.bytes),
            l(&s.zero),
            l(&s.disabled),
            l(&s.overflow),
            l(&s.pipe_waits)
        ),
        1 => write!(
            t,
            "usbrx r{}/{}/{} g{} f{} x{} n{} c{}",
            l(&s.rearm_nak),
            l(&s.rearm_full),
            l(&s.rearm_idle),
            l(&s.gap_max_ms),
            l(&s.frames),
            l(&s.parser_dropped),
            l(&s.parser_pending),
            l(&s.stale_cuts)
        ),
        2 => write!(
            t,
            "usbR c{:08x} s{:08x} i{:x} g{:08x} q{:08x}",
            l(&s.snap[0]),
            l(&s.snap[1]),
            l(&s.snap[2]),
            l(&s.snap[3]),
            l(&s.snap[4])
        ),
        _ => {
            let v = usb_out_regs();
            write!(
                t,
                "usbL c{:08x} s{:08x} i{:x} g{:08x} q{:08x}",
                v[0], v[1], v[2], v[3], v[4]
            )
        }
    };
    StatusText {
        severity: severity::INFO,
        text: Text50(t.b),
    }
}

/// The CDC data OUT endpoint's index: the only bulk OUT one (0 is the
/// control pipe).
pub(crate) fn usb_out_index() -> Option<usize> {
    use embassy_stm32::pac::otg::vals::Eptyp;
    let r = pac::USB_OTG_FS;
    (1..4usize).find(|&i| {
        let c = r.doepctl(i).read();
        c.usbaep() && c.eptyp() == Eptyp::BULK
    })
}

/// DOEPCTL, DOEPTSIZ, DOEPINT of the CDC OUT endpoint, GINTSTS and
/// GRXSTSR (read only: the FIFO's top entry is not popped). Zeros for the
/// endpoint while it is not configured.
pub(crate) fn usb_out_regs() -> [u32; 5] {
    let r = pac::USB_OTG_FS;
    let (c, s, i) = usb_out_index().map_or((0, 0, 0), |i| {
        (
            r.doepctl(i).read().0,
            r.doeptsiz(i).read().0,
            r.doepint(i).read().0,
        )
    });
    [c, s, i, r.gintsts().read().0, r.grxstsr().read().0]
}

/// The receive half of the USB class.
pub(crate) type UsbRx =
    embassy_usb::class::cdc_acm::Receiver<'static, usb::Driver<'static, peripherals::USB_OTG_FS>>;

/// The USB receive task: keeps the CDC OUT endpoint read whatever the link
/// loop is doing (its writes can take up to 100 ms a packet) and hands the
/// bytes on through [`USB_RX_BYTES`].
///
/// Bench, 2026-11-21: a single host write of two or more packets timed out
/// on the host; the driver (embassy-usb-synopsys-otg 0.3.3) re-arms an OUT
/// endpoint only when it hands a packet to a reader and then by clearing
/// NAK alone. Here every packet is taken as soon as it is there, and the
/// endpoint is looked at on every poll of the read, at least every
/// [`USB_RX_CHECK_MS`] (dropping the driver's read is harmless: it holds no
/// state while pending). The driver's `Disabled` (not configured) waits
/// for the host to configure the device again.
#[embassy_executor::task]
pub(crate) async fn usb_rx(mut rx: UsbRx) -> ! {
    let mut buf = [0u8; USB_PACKET];
    let mut last_look_ms: Option<u64> = None;
    loop {
        rx.wait_connection().await;
        let mut watch = OutWatch::new();
        loop {
            let r = embassy_time::with_timeout(
                embassy_time::Duration::from_millis(USB_RX_CHECK_MS),
                usb_read_packet(&mut rx, &mut buf, &mut watch, &mut last_look_ms),
            )
            .await;
            match r {
                Err(_) => {}
                Ok(Ok(0)) => {
                    USB_RX.zero.fetch_add(1, Ordering::Relaxed);
                }
                Ok(Ok(n)) => {
                    USB_RX.packets.fetch_add(1, Ordering::Relaxed);
                    USB_RX
                        .bytes
                        .fetch_add(u32::try_from(n).unwrap_or(0), Ordering::Relaxed);
                    let bytes = buf.get(..n).unwrap_or(&[]);
                    let k = USB_RX_BYTES.try_write(bytes).unwrap_or(0);
                    if k < bytes.len() {
                        USB_RX.pipe_waits.fetch_add(1, Ordering::Relaxed);
                        USB_RX_BYTES.write_all(bytes.get(k..).unwrap_or(&[])).await;
                    }
                }
                Ok(Err(EndpointError::BufferOverflow)) => {
                    USB_RX.overflow.fetch_add(1, Ordering::Relaxed);
                }
                Ok(Err(EndpointError::Disabled)) => {
                    USB_RX.disabled.fetch_add(1, Ordering::Relaxed);
                    last_look_ms = None;
                    break;
                }
            }
        }
    }
}

/// Reads one USB packet and looks at the CDC OUT endpoint on every poll.
///
/// Every poll of the driver's read runs in a critical section. When it is
/// pending the driver holds no packet; when it has just returned one it
/// holds none either (it released its buffer in that poll). In both cases
/// the USB interrupt cannot deliver a packet before the look, so an
/// endpoint that NAKs or is disabled is not receiving and nothing is lost
/// by arming it; [`OutWatch`] decides, and the arm is the reference
/// stacks' one.
pub(crate) async fn usb_read_packet(
    rx: &mut UsbRx,
    buf: &mut [u8],
    watch: &mut OutWatch,
    last_look_ms: &mut Option<u64>,
) -> Result<usize, EndpointError> {
    let mut read = core::pin::pin!(rx.read_packet(buf));
    core::future::poll_fn(|cx| {
        critical_section::with(|_| {
            let p = read.as_mut().poll(cx);
            match &p {
                core::task::Poll::Ready(Ok(n)) => {
                    watch.delivered(*n, USB_PACKET);
                    usb_out_check(watch, last_look_ms);
                }
                core::task::Poll::Pending => usb_out_check(watch, last_look_ms),
                core::task::Poll::Ready(Err(_)) => {}
            }
            p
        })
    })
    .await
}

/// The look of [`usb_read_packet`]; inside its critical section, with the
/// driver holding no packet.
pub(crate) fn usb_out_check(watch: &mut OutWatch, last_look_ms: &mut Option<u64>) {
    let now_ms = embassy_time::Instant::now().as_millis();
    if let Some(last) = *last_look_ms {
        let gap = u32::try_from(now_ms.saturating_sub(last)).unwrap_or(u32::MAX);
        USB_RX.gap_max_ms.fetch_max(gap, Ordering::Relaxed);
    }
    *last_look_ms = Some(now_ms);
    let r = pac::USB_OTG_FS;
    let Some(i) = usb_out_index() else { return };
    let c = r.doepctl(i).read();
    let ep = OutState {
        active: true,
        enabled: c.epena(),
        nak: c.naksts(),
        fifo_pending: r.gintsts().read().rxflvl(),
    };
    let full = watch.last_full();
    if !watch.check(ep, now_ms) {
        return;
    }
    let reason = if ep.nak {
        &USB_RX.rearm_nak
    } else if full {
        &USB_RX.rearm_full
    } else {
        &USB_RX.rearm_idle
    };
    reason.fetch_add(1, Ordering::Relaxed);
    for (a, v) in USB_RX.snap.iter().zip(usb_out_regs()) {
        a.store(v, Ordering::Relaxed);
    }
    // NAK while the size is written, then one packet, NAK clear, enabled:
    // as the driver does when it enables the endpoint.
    r.doepctl(i).modify(|w| w.set_snak(true));
    r.doeptsiz(i).modify(|w| {
        w.set_xfrsiz(USB_PACKET as u32);
        w.set_pktcnt(1);
    });
    r.doepctl(i).modify(|w| {
        w.set_cnak(true);
        w.set_epena(true);
    });
}
