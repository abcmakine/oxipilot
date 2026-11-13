// SPDX-License-Identifier: GPL-3.0-or-later
//! The on-board flight log (ADR-0013).
//!
//! - **Control loop** ([`Feed`]): every step goes into a `BLOCK` (10 steps
//!   per block keeps the CRC cost per step small); every 50th step its
//!   `OUTPUTS` follows. Frames are copied into [`RING`] and the loop never
//!   waits: a full ring counts a drop.
//! - **Writer** ([`run`]): the lowest-priority context (thread mode; every
//!   other task runs on a higher-priority executor), because waiting for
//!   the flash (a 64 KB erase takes ~150 ms) must hold up nothing but the
//!   log. It appends the frames to the flight on the board image's `flash`
//!   device through `oxi_log::store`.

use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicU8, AtomicU32, AtomicUsize, Ordering};

use core_types::{Inputs, Outputs, SensorId, Timestamp};
use oxi_board::image::BoardImage;
use oxi_drivers::{BusHandle, Flash as _, FlashDevice, FlashStorage};
use oxi_log::store::FlightWriter;
use oxi_log::{BlockWriter, NoteReason, kind};
use platform_embassy::gpio::Pin;
use platform_embassy::spi::{SpiBus, SpiDev};

use crate::NoI2c;

/// Steps per block.
const BLOCK_STEPS: u32 = 10;
/// `OUTPUTS` every this many steps (20 Hz at 1 kHz).
const OUTPUT_EVERY: u32 = 50;
/// Units (64 KB) kept for the outputs-only end of a long flight (1 MB).
const TAIL_UNITS: u32 = 16;
/// Largest frame through the ring.
const MAX_FRAME: usize = 1024;

/// Frames from the control loop to the writer: `u16` length, then bytes.
/// One producer (the control interrupt), one consumer (the writer).
pub struct FrameRing<const N: usize> {
    buf: UnsafeCell<[u8; N]>,
    head: AtomicUsize,
    tail: AtomicUsize,
    dropped: AtomicU32,
    high: AtomicUsize,
}

// SAFETY: one writer (`push`, from the control interrupt) and one reader
// (`pop`, from the log writer); bytes are written before `head` is
// published (Release) and read after it is observed (Acquire); the reader
// frees them by publishing `tail`.
unsafe impl<const N: usize> Sync for FrameRing<N> {}

impl<const N: usize> FrameRing<N> {
    /// Empty.
    pub const fn new() -> Self {
        Self {
            buf: UnsafeCell::new([0; N]),
            head: AtomicUsize::new(0),
            tail: AtomicUsize::new(0),
            dropped: AtomicU32::new(0),
            high: AtomicUsize::new(0),
        }
    }

    fn used(&self, h: usize, t: usize) -> usize {
        (h + N - t) % N
    }

    /// Queues a frame; false (and counted) when it does not fit.
    pub fn push(&self, frame: &[u8]) -> bool {
        let h = self.head.load(Ordering::Relaxed);
        let t = self.tail.load(Ordering::Acquire);
        let need = frame.len() + 2;
        if frame.len() > MAX_FRAME || self.used(h, t) + need >= N {
            let _ = self.dropped.fetch_add(1, Ordering::Relaxed);
            return false;
        }
        let len = u16::try_from(frame.len()).unwrap_or(0).to_le_bytes();
        // SAFETY: the bytes `h .. h + need` (mod N) are free (checked
        // above) and not visible to the reader until `head` moves.
        let buf = unsafe { &mut *self.buf.get() };
        for (i, &b) in len.iter().chain(frame.iter()).enumerate() {
            buf[(h + i) % N] = b;
        }
        let nh = (h + need) % N;
        self.head.store(nh, Ordering::Release);
        let _ = self.high.fetch_max(self.used(nh, t), Ordering::Relaxed);
        true
    }

    /// Takes the next frame into `out`; its length.
    pub fn pop(&self, out: &mut [u8; MAX_FRAME]) -> Option<usize> {
        let t = self.tail.load(Ordering::Relaxed);
        let h = self.head.load(Ordering::Acquire);
        if t == h {
            return None;
        }
        // SAFETY: the producer published these bytes before moving `head`.
        let buf = unsafe { &*self.buf.get() };
        let n = usize::from(u16::from_le_bytes([buf[t], buf[(t + 1) % N]])).min(MAX_FRAME);
        for (i, o) in out[..n].iter_mut().enumerate() {
            *o = buf[(t + 2 + i) % N];
        }
        self.tail.store((t + 2 + n) % N, Ordering::Release);
        Some(n)
    }

    /// Frames dropped because the ring was full.
    pub fn dropped(&self) -> u32 {
        self.dropped.load(Ordering::Relaxed)
    }

    /// Highest fill, bytes.
    pub fn high(&self) -> usize {
        self.high.load(Ordering::Relaxed)
    }
}

/// 16 KB: ~360 ms of log at ~44 KB/s, enough for a typical block erase.
pub static RING: FrameRing<16384> = FrameRing::new();

/// Control-loop side: blocks of steps and thinned outputs.
pub struct Feed {
    block: BlockWriter<512>,
    k: u32,
}

impl Feed {
    /// Starts the log with its header (call before the control loop runs).
    pub fn new(header: &oxi_log::LogHeader) -> Self {
        let mut b = [0u8; MAX_FRAME];
        if let Ok(n) = oxi_log::write_header(header, &mut b) {
            let _ = RING.push(&b[..n]);
        }
        Self {
            block: BlockWriter::new(),
            k: 0,
        }
    }

    fn flush(&mut self) {
        let f = self.block.finish();
        if !f.is_empty() {
            let _ = RING.push(f);
        }
    }

    /// One control step: its inputs, and its outputs when due.
    pub fn step(&mut self, t: Timestamp, inputs: &Inputs<'_>, o: &Outputs) {
        if self.block.push(t, inputs).is_err() {
            self.flush();
            let _ = self.block.push(t, inputs);
        }
        self.k = self.k.wrapping_add(1);
        if self.k.is_multiple_of(BLOCK_STEPS) {
            self.flush();
        }
        if self.k.is_multiple_of(OUTPUT_EVERY) {
            let mut b = [0u8; 300];
            if let Ok(n) = oxi_log::write_outputs(o, &mut b) {
                let _ = RING.push(&b[..n]);
            }
        }
    }
}

const NONE: u8 = 0;
const NO_FLASH: u8 = 1;
const RUNNING: u8 = 2;
const FAILED: u8 = 3;
static STATE: AtomicU8 = AtomicU8::new(NONE);
static FLIGHT: AtomicU32 = AtomicU32::new(0);
static WRITTEN_KB: AtomicU32 = AtomicU32::new(0);
static INPUTS_OFF: AtomicU32 = AtomicU32::new(0);
/// Longest log feed in a control step, us (measured on the board).
pub static FEED_MAX_US: AtomicU32 = AtomicU32::new(0);

type FlashDev = FlashDevice<SpiDev, NoI2c>;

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

/// The writer: runs forever in the lowest-priority context.
pub async fn run(image: Option<BoardImage>) -> ! {
    let Some(dev) = image.as_ref().and_then(open_flash) else {
        STATE.store(NO_FLASH, Ordering::Relaxed);
        loop {
            // Nothing to write to: keep the ring empty.
            let mut f = [0u8; MAX_FRAME];
            while RING.pop(&mut f).is_some() {}
            embassy_time::Timer::after_millis(100).await;
        }
    };
    let Ok(Some(mut w)) = FlightWriter::open(FlashStorage::new(dev), TAIL_UNITS) else {
        STATE.store(FAILED, Ordering::Relaxed);
        loop {
            embassy_time::Timer::after_millis(1000).await;
        }
    };
    FLIGHT.store(w.flight(), Ordering::Relaxed);
    STATE.store(RUNNING, Ordering::Relaxed);
    let mut written: u64 = 0;
    let mut noted_drops = 0;
    let mut f = [0u8; MAX_FRAME];
    loop {
        while let Some(n) = RING.pop(&mut f) {
            // Frame kind is byte 2; inputs are what replay needs.
            let input = !matches!(f.get(2), Some(&kind::OUTPUTS) | Some(&kind::NOTE));
            if w.append(&f[..n], input).is_err() {
                STATE.store(FAILED, Ordering::Relaxed);
            }
            written += n as u64;
        }
        let drops = RING.dropped();
        if drops != noted_drops {
            let mut b = [0u8; 32];
            if let Ok(n) = oxi_log::write_note(NoteReason::Dropped, drops - noted_drops, &mut b) {
                let _ = w.append(&b[..n], false);
            }
            noted_drops = drops;
        }
        WRITTEN_KB.store(
            u32::try_from(written / 1024).unwrap_or(u32::MAX),
            Ordering::Relaxed,
        );
        INPUTS_OFF.store(w.inputs_dropped(), Ordering::Relaxed);
        embassy_time::Timer::after_millis(5).await;
    }
}

/// `log flight N KB K drop D high H off I`.
pub fn text(t: &mut impl core::fmt::Write) {
    let _ = match STATE.load(Ordering::Relaxed) {
        RUNNING => write!(
            t,
            "log f{} {}KB drop {} hi {} off {} feed {}us",
            FLIGHT.load(Ordering::Relaxed),
            WRITTEN_KB.load(Ordering::Relaxed),
            RING.dropped(),
            RING.high(),
            INPUTS_OFF.load(Ordering::Relaxed),
            FEED_MAX_US.load(Ordering::Relaxed)
        ),
        NO_FLASH => write!(t, "log: no flash in the board image or it did not answer"),
        FAILED => write!(t, "log: FLASH ERROR, logging stopped"),
        _ => write!(t, "log: starting"),
    };
}
