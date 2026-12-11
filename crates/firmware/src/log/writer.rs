// SPDX-License-Identifier: BSD-3-Clause
//! The writer: the rounds common to every destination ([`Pump`]), the
//! SPI log flash with the download server, and no destination at all.

use super::*;

/// Units (64 KB) kept for the outputs-only end of a long flight (1 MB).
const TAIL_UNITS: u32 = 16;

const NONE: u8 = 0;
pub(super) const NO_FLASH: u8 = 1;
pub(super) const RUNNING: u8 = 2;
pub(super) const FAILED: u8 = 3;
pub(super) const SHARED_BUS: u8 = 4;
/// `LOG_MODE` 0.
pub(super) const OFF: u8 = 5;
/// The board offers no destination this firmware writes.
pub(super) const NO_DEST: u8 = 6;
pub(super) static STATE: AtomicU8 = AtomicU8::new(NONE);

pub(super) static FLIGHT: AtomicU32 = AtomicU32::new(0);
pub(super) static WRITTEN_KB: AtomicU32 = AtomicU32::new(0);
pub(super) static INPUTS_OFF: AtomicU32 = AtomicU32::new(0);

type FlashDev = FlashDevice<SpiDev, NoI2c>;

/// Whether the log flash sits on the IMU's bus. The IMU is read in the
/// control interrupt, which would preempt a flash transfer on the same bus
/// mid-frame (and re-initialise the bus), so logging is then left off;
/// boardlint rejects such a board too.
fn flash_on_imu_bus(b: &BoardImage) -> bool {
    let bus_of = |family: &str| {
        b.sensors()
            .find(|s| s.family.as_str() == family)
            .map(|s| s.bus)
    };
    matches!((bus_of("flash"), bus_of("imu")), (Some(f), Some(i)) if f == i)
}

fn open_flash(b: &BoardImage) -> Option<FlashDev> {
    let s = b.sensors().find(|s| s.family.as_str() == "flash")?;
    let spi = SpiBus::init(b.bus_of(s)?).ok()?;
    let cs = Pin::from_code(s.cs)?;
    let mut dev = FlashDev::create(
        s.driver.as_str(),
        BusHandle::Spi(spi.device(cs)),
        SensorId(0),
    )
    .ok()?;
    dev.init().ok()?;
    Some(dev)
}

/// What the writer does every round whatever the destination: the
/// normal-mode outputs at their pace, the outputs of the steps that raised
/// an event, the ring's frames, and a note when the ring dropped frames.
/// Each frame goes to `append(frame, is_input)`.
pub(super) struct Pump {
    written: u64,
    noted_drops: u32,
    next_out: embassy_time::Instant,
    last_pace: u8,
    event_rx: crate::topic::EventOutputsRx<'static>,
}

impl Pump {
    pub(super) fn new() -> Self {
        Self {
            written: 0,
            noted_drops: 0,
            next_out: embassy_time::Instant::now(),
            last_pace: Pace::Full as u8,
            event_rx: crate::shared::EVENT_OUTPUTS.subscribe(),
        }
    }

    /// After a pause (a download): no burst of outputs for the paused time.
    fn resumed(&mut self) {
        self.next_out = embassy_time::Instant::now();
    }

    pub(super) fn round(&mut self, append: &mut impl FnMut(&[u8], bool), f: &mut [u8; MAX_FRAME]) {
        // Normal mode: the outputs are encoded here, at 25 Hz, not in the
        // control interrupt.
        let pace = PACE.load(Ordering::Relaxed);
        if pace != self.last_pace || pace == Pace::Stopped as u8 {
            // A change of pace (an arm) does not wait out the thin second;
            // idle for minutes: no outputs at all.
            self.last_pace = pace;
            self.next_out = embassy_time::Instant::now();
        }
        let mut b = [0u8; oxi_log::MAX_OUTPUTS_FRAME];
        if mode() == Mode::Normal
            && pace != Pace::Stopped as u8
            && embassy_time::Instant::now() >= self.next_out
        {
            let every = if pace == Pace::Thin as u8 {
                THIN_OUTPUT_MS
            } else {
                NORMAL_OUTPUT_MS
            };
            self.next_out += embassy_time::Duration::from_millis(every);
            if let Some(o) = crate::shared::OUTPUTS.latest()
                && let Ok(n) = oxi_log::write_outputs(&o, &mut b)
            {
                append(&b[..n], false);
                self.written += n as u64;
            }
        }
        // Normal mode: the outputs of every step that raised an event, at
        // any pace, so no event is missing from the log. (Replay mode
        // rebuilds them from the inputs.)
        while let Some(o) = self.event_rx.try_recv() {
            if mode() != Mode::Normal {
                continue;
            }
            if let Ok(n) = oxi_log::write_outputs(&o, &mut b) {
                append(&b[..n], false);
                self.written += n as u64;
            }
        }
        while let Some(n) = RING.pop(f) {
            // Frame kind is byte 2; inputs are what replay needs.
            let input = !matches!(f.get(2), Some(&kind::OUTPUTS) | Some(&kind::NOTE));
            append(&f[..n], input);
            self.written += n as u64;
        }
        let drops = RING.dropped();
        if drops != self.noted_drops {
            let mut nb = [0u8; 32];
            if let Ok(n) =
                oxi_log::write_note(NoteReason::Dropped, drops - self.noted_drops, &mut nb)
            {
                append(&nb[..n], false);
            }
            self.noted_drops = drops;
        }
        WRITTEN_KB.store(
            u32::try_from(self.written / 1024).unwrap_or(u32::MAX),
            Ordering::Relaxed,
        );
    }
}

/// The writer: runs forever in the lowest-priority context, writing to
/// this boot's destination ([`choose`]).
pub async fn run(image: Option<BoardImage>) -> ! {
    if mode() == Mode::Off {
        run_none(OFF).await
    }
    match DEST.load(Ordering::Relaxed) {
        logdest::FLASH => run_flash(image).await,
        // The host's file gets the USB stream's frames (ADR-0059 Decision 9).
        logdest::USB | logdest::HOST => run_stream().await,
        _ => run_none(NO_DEST).await,
    }
}

/// Nothing to write to: keep the ring empty, answer list requests.
async fn run_none(state: u8) -> ! {
    STATE.store(state, Ordering::Relaxed);
    let mut f = [0u8; MAX_FRAME];
    loop {
        while RING.pop(&mut f).is_some() {}
        answer_no_logs();
        embassy_time::Timer::after_millis(100).await;
    }
}

/// The SPI log flash (ADR-0013), with the download server.
async fn run_flash(image: Option<BoardImage>) -> ! {
    let shared = image.as_ref().is_some_and(flash_on_imu_bus);
    if shared {
        run_none(SHARED_BUS).await
    }
    let Some(dev) = image.as_ref().and_then(open_flash) else {
        run_none(NO_FLASH).await
    };
    let Ok(Some(mut w)) = FlightWriter::open(FlashStorage::new(dev), TAIL_UNITS) else {
        STATE.store(FAILED, Ordering::Relaxed);
        loop {
            answer_no_logs();
            embassy_time::Timer::after_millis(100).await;
        }
    };
    FLIGHT.store(w.flight(), Ordering::Relaxed);
    STATE.store(RUNNING, Ordering::Relaxed);
    let mut f = [0u8; MAX_FRAME];
    let mut pump = Pump::new();
    let mut srv: Server<CATALOG_UNITS> = Server::new();
    let mut last_req = embassy_time::Instant::now();
    loop {
        // Log download: requests only while disarmed (the link refuses
        // them while armed too; arming in between is caught here). The
        // end of a session is always taken.
        let armed = crate::commands::is_armed();
        while let Some(r) = DL_REQ.pop() {
            if (r == Request::End || !armed) && srv.request(r, w.storage_mut()).is_ok() {
                last_req = embassy_time::Instant::now();
            }
        }
        if srv.active() && (armed || last_req.elapsed() > DL_IDLE) {
            srv.end();
        }
        if srv.active() {
            DL_ACTIVE.store(true, Ordering::Relaxed);
            // Nothing is appended: frames wait in the ring, then count as
            // dropped (noted after the session).
            while !DL_OUT.full() {
                match srv.next_reply(w.storage_mut()) {
                    Ok(Some(r)) => {
                        let _ = DL_OUT.push(r);
                        // Sending counts as activity: one request can
                        // stream a whole flight for minutes.
                        last_req = embassy_time::Instant::now();
                    }
                    // A read error drops the data being sent; the ground
                    // asks again.
                    Ok(None) | Err(_) => break,
                }
            }
            embassy_time::Timer::after_millis(1).await;
            continue;
        }
        if DL_ACTIVE.swap(false, Ordering::Relaxed) {
            pump.resumed();
        }
        pump.round(
            &mut |b, input| {
                if w.append(b, input).is_err() {
                    STATE.store(FAILED, Ordering::Relaxed);
                }
            },
            &mut f,
        );
        INPUTS_OFF.store(w.inputs_dropped(), Ordering::Relaxed);
        embassy_time::Timer::after_millis(5).await;
    }
}
