// SPDX-License-Identifier: BSD-3-Clause
//! The USB log stream (ADR-0028): its ring ([`STREAM`]), the writer's
//! side, and the USB link task's ([`StreamTx`]).

use super::*;

/// Frames for the USB stream (ADR-0028): `u16` length, then the frame.
/// One producer (the writer, thread mode) and one consumer (the USB link
/// task), which may take a frame piece by piece; a frame goes in whole or
/// not at all, so back-pressure drops whole frames.
pub struct StreamRing<const N: usize> {
    buf: UnsafeCell<[u8; N]>,
    head: AtomicUsize,
    tail: AtomicUsize,
}

// SAFETY: as `FrameRing`: the producer writes bytes before publishing
// `head` (Release), the consumer reads them after observing it (Acquire)
// and frees them by publishing `tail`. `clear` is the consumer's: it moves
// `tail` up to a published `head`, a frame boundary.
unsafe impl<const N: usize> Sync for StreamRing<N> {}

impl<const N: usize> StreamRing<N> {
    const fn new() -> Self {
        Self {
            buf: UnsafeCell::new([0; N]),
            head: AtomicUsize::new(0),
            tail: AtomicUsize::new(0),
        }
    }

    /// Bytes queued (length prefixes included).
    fn used(&self) -> usize {
        let h = self.head.load(Ordering::Acquire);
        let t = self.tail.load(Ordering::Relaxed);
        (h + N - t) % N
    }

    /// Writes byte `i` (mod `N`) of the ring through the raw pointer: no
    /// reference to the whole buffer is made, so the other side, which
    /// may preempt or be preempted here, is never aliased.
    ///
    /// # Safety
    /// The byte is the caller's: free and not yet published by `head`
    /// (producer only).
    #[inline(always)]
    unsafe fn put(&self, i: usize, b: u8) {
        // SAFETY: `i % N < N`, inside the array; the caller owns the byte.
        unsafe { self.buf.get().cast::<u8>().add(i % N).write(b) }
    }

    /// Reads byte `i` (mod `N`) of the ring through the raw pointer (see
    /// [`Self::put`]).
    ///
    /// # Safety
    /// The byte is published by `head` and not yet freed by `tail`
    /// (consumer only).
    #[inline(always)]
    unsafe fn take(&self, i: usize) -> u8 {
        // SAFETY: `i % N < N`, inside the array; the producer does not
        // write a published byte until the consumer frees it.
        unsafe { self.buf.get().cast::<u8>().add(i % N).read() }
    }

    /// Producer: queues a whole frame; false when it does not fit.
    fn push(&self, frame: &[u8]) -> bool {
        let h = self.head.load(Ordering::Relaxed);
        let t = self.tail.load(Ordering::Acquire);
        let need = frame.len() + 2;
        if frame.is_empty() || frame.len() > MAX_FRAME || (h + N - t) % N + need >= N {
            return false;
        }
        let len = u16::try_from(frame.len()).unwrap_or(0).to_le_bytes();
        // Plain index loops, not the iterator chain of `FrameRing::push`:
        // the same generic instance here once made the compiler move it
        // out of line in the control interrupt too (the hotpath gate,
        // ADR-0026, caught it).
        // SAFETY: the bytes `h .. h + need` (mod N) are free (checked
        // above) and not visible to the consumer until `head` moves.
        unsafe {
            self.put(h, len[0]);
            self.put(h + 1, len[1]);
        }
        let mut i = 0;
        while i < frame.len() {
            // SAFETY: as the length bytes: free, not yet published.
            unsafe { self.put(h + 2 + i, frame[i]) };
            i += 1;
        }
        self.head.store((h + need) % N, Ordering::Release);
        true
    }

    /// Consumer: byte `i` after the tail (`i < used()`).
    fn peek(&self, i: usize) -> u8 {
        let t = self.tail.load(Ordering::Relaxed);
        // SAFETY: published by the producer (the caller checked `used`).
        unsafe { self.take(t + i) }
    }

    /// Consumer: the length of the frame at the tail, if one is queued.
    fn front_len(&self) -> Option<usize> {
        (self.used() >= 2).then(|| usize::from(u16::from_le_bytes([self.peek(0), self.peek(1)])))
    }

    /// Consumer: drops `n` bytes.
    fn skip(&self, n: usize) {
        let t = self.tail.load(Ordering::Relaxed);
        self.tail
            .store((t + n.min(self.used())) % N, Ordering::Release);
    }

    /// Consumer: takes `out.len()` bytes (all published: a frame is
    /// queued whole).
    fn read(&self, out: &mut [u8]) {
        let mut i = 0;
        while i < out.len() {
            out[i] = self.peek(i);
            i += 1;
        }
        self.skip(out.len());
    }

    /// Consumer: drops everything queued.
    fn clear(&self) {
        self.tail
            .store(self.head.load(Ordering::Acquire), Ordering::Release);
    }
}

/// ~180 ms of a 1 kHz replay log (~44 KB/s), many seconds of normal mode.
/// CPU-only and all-zero at start, as [`RING`]: in the CPU-only region.
// SAFETY: a `.bss`-kind section: the value is all zero (`new`), which the
// start-up zeroes (`targets/stm32/handover.rs`) or cortex-m-rt does (`.bss`).
#[unsafe(link_section = ".bss.oxi_cpu.stream")]
static STREAM: StreamRing<8192> = StreamRing::new();
/// A host reads the stream (the USB link task sets it).
pub(super) static STREAM_ON: AtomicBool = AtomicBool::new(false);
/// MAV_CMD_LOGGING_STOP holds the stream until a start or a reconnect.
pub(super) static STREAM_STOPPED: AtomicBool = AtomicBool::new(false);
/// Raised by the link at every (re)start: the writer queues the header
/// again before any other frame of that start.
static STREAM_GEN: AtomicU32 = AtomicU32::new(0);
/// Frames dropped because the host did not take the stream fast enough.
pub(super) static STREAM_DROPPED: AtomicU32 = AtomicU32::new(0);
/// Log bytes sent in the last full second.
pub(super) static STREAM_BPS: AtomicU32 = AtomicU32::new(0);
/// Longest write of one LOGGING_DATA into the USB class, us.
pub static STREAM_WRITE_MAX_US: AtomicU32 = AtomicU32::new(0);
/// A partly filled LOGGING_DATA waits at most this long for more bytes.
const STREAM_FLUSH: embassy_time::Duration = embassy_time::Duration::from_millis(20);

/// The USB stream (ADR-0028): every frame the flash writer would write, in
/// order, the header first at every start, into [`STREAM`]; the USB link
/// task sends them as LOGGING_DATA ([`StreamTx`]). Frames that find the
/// ring full are dropped whole, counted, and noted in the stream.
/// A message of the stream that its transport could not send (a failed
/// USB write, the K3's log endpoint giving a send up): counted with the
/// writer's drops, and noted in the log.
pub fn stream_lost() {
    let _ = STREAM_DROPPED.fetch_add(1, Ordering::Relaxed);
}

pub(super) async fn run_stream() -> ! {
    STATE.store(RUNNING, Ordering::Relaxed);
    // The start the header was queued for (`STREAM_GEN`).
    let mut sent_gen = STREAM_GEN.load(Ordering::Relaxed).wrapping_sub(1);
    // The header's frames queued so far for the start `queued_gen`.
    let mut queued = 0usize;
    let mut queued_gen = sent_gen;
    let mut noted = 0u32;
    let mut f = [0u8; MAX_FRAME];
    let mut pump = Pump::new();
    loop {
        let g = STREAM_GEN.load(Ordering::Acquire);
        if STREAM_ON.load(Ordering::Relaxed)
            && sent_gen != g
            && let Some(h) = HEADER.try_get()
        {
            if queued_gen != g {
                queued = 0;
                queued_gen = g;
            }
            if queue_header(h, &mut queued, &mut f) {
                sent_gen = g;
                // Drops of an earlier start are not this start's.
                noted = STREAM_DROPPED.load(Ordering::Relaxed);
            }
        }
        pump.round(
            &mut |b, _| {
                // The stream's header comes from `HEADER` at every start;
                // the ring's copy is the flash writer's.
                if matches!(b.get(2), Some(&(kind::HEADER | kind::PARAMS))) {
                    return;
                }
                // Without a host, or before this start's header, nothing
                // is queued (and nothing counts as dropped).
                if STREAM_ON.load(Ordering::Relaxed)
                    && sent_gen == STREAM_GEN.load(Ordering::Acquire)
                    && !STREAM.push(b)
                {
                    let _ = STREAM_DROPPED.fetch_add(1, Ordering::Relaxed);
                }
            },
            &mut f,
        );
        let d = STREAM_DROPPED.load(Ordering::Relaxed);
        if d != noted && sent_gen == STREAM_GEN.load(Ordering::Acquire) {
            let mut nb = [0u8; 32];
            if let Ok(n) = oxi_log::write_note(NoteReason::Dropped, d - noted, &mut nb)
                && STREAM.push(&nb[..n])
            {
                noted = d;
            }
        }
        embassy_time::Timer::after_millis(5).await;
    }
}

/// Queues the header into [`STREAM`], from frame `queued` on: the header
/// frame, then its `PARAMS` frames (log schema 33). True once all are; a
/// frame that finds the ring full is tried again at the next round.
fn queue_header(h: &LogHeader, queued: &mut usize, f: &mut [u8; MAX_FRAME]) -> bool {
    while *queued <= h.param_frames() {
        let n = match *queued {
            0 => oxi_log::write_header(h, f),
            k => oxi_log::write_params(&h.params, k - 1, f),
        };
        // Every frame fits (a test of `oxi-log`); one that did not would
        // hold the stream, as a header too large for its frame did.
        let Ok(n) = n else { return false };
        if !STREAM.push(&f[..n]) {
            return false;
        }
        *queued += 1;
    }
    true
}

/// The stream's frames as the LOGGING_DATA packer reads them. After a
/// (re)start everything before the header is skipped.
struct Source<'a> {
    awaiting_header: &'a mut bool,
}

impl FrameSource for Source<'_> {
    fn next_len(&mut self) -> Option<usize> {
        loop {
            let n = STREAM.front_len()?;
            // Byte 2 of a frame is its kind.
            if n < 3 || (*self.awaiting_header && STREAM.peek(2 + 2) != kind::HEADER) {
                STREAM.skip(2 + n);
                continue;
            }
            *self.awaiting_header = false;
            STREAM.skip(2);
            return Some(n);
        }
    }

    fn take(&mut self, out: &mut [u8]) {
        STREAM.read(out);
    }
}

/// The USB link task's side of the stream (ADR-0028).
pub struct StreamTx {
    packer: Packer,
    awaiting_header: bool,
    last: embassy_time::Instant,
    window: embassy_time::Instant,
    window_bytes: u32,
}

impl StreamTx {
    /// Not started.
    pub fn new() -> Self {
        let now = embassy_time::Instant::now();
        Self {
            packer: Packer::new(),
            awaiting_header: true,
            last: now,
            window: now,
            window_bytes: 0,
        }
    }

    /// A host reads (a new link session, or MAV_CMD_LOGGING_START): the
    /// stream starts over at the header.
    pub fn restart(&mut self) {
        STREAM.clear();
        self.packer.restart();
        self.awaiting_header = true;
        STREAM_STOPPED.store(false, Ordering::Relaxed);
        STREAM_ON.store(true, Ordering::Relaxed);
        let _ = STREAM_GEN.fetch_add(1, Ordering::Release);
    }

    /// No host (`stopped` false) or MAV_CMD_LOGGING_STOP (`stopped`): the
    /// writer queues nothing meanwhile.
    pub fn pause(&mut self, stopped: bool) {
        STREAM_ON.store(false, Ordering::Relaxed);
        STREAM_STOPPED.store(stopped, Ordering::Relaxed);
        STREAM.clear();
        self.packer.restart();
    }

    /// The stream runs.
    pub fn on(&self) -> bool {
        STREAM_ON.load(Ordering::Relaxed)
    }

    /// The next LOGGING_DATA to send now: a full one, the rest of a frame,
    /// or what has waited [`STREAM_FLUSH`]; `None` when nothing is due.
    pub fn next(&mut self) -> Option<LoggingData> {
        self.rate();
        let used = STREAM.used();
        if used == 0 {
            return None;
        }
        let full = used >= logging::DATA_LEN + 2;
        if !full && !self.packer.mid_record() && self.last.elapsed() < STREAM_FLUSH {
            return None;
        }
        let mut src = Source {
            awaiting_header: &mut self.awaiting_header,
        };
        let m = self.packer.next(&mut src, (0, 0))?;
        self.last = embassy_time::Instant::now();
        Some(m)
    }

    /// One LOGGING_DATA went out: its data bytes, and how long the write
    /// into the USB class took.
    pub fn sent(&mut self, m: &LoggingData, write_us: u32) {
        let _ = STREAM_WRITE_MAX_US.fetch_max(write_us, Ordering::Relaxed);
        self.window_bytes = self.window_bytes.saturating_add(u32::from(m.length));
    }

    /// Bytes a second, over whole seconds.
    fn rate(&mut self) {
        let us = self.window.elapsed().as_micros();
        if us >= 1_000_000 {
            let bps = u64::from(self.window_bytes) * 1_000_000 / us;
            STREAM_BPS.store(u32::try_from(bps).unwrap_or(u32::MAX), Ordering::Relaxed);
            self.window = embassy_time::Instant::now();
            self.window_bytes = 0;
        }
    }
}

/// A stream start or stop asked by a ground-station command, for the USB
/// link loop (0 none, 1 start, 2 stop).
static STREAM_CMD: AtomicU8 = AtomicU8::new(0);

/// MAV_CMD_LOGGING_START (`start`) or MAV_CMD_LOGGING_STOP, for the link
/// loop to apply.
pub fn stream_command(start: bool) {
    STREAM_CMD.store(if start { 1 } else { 2 }, Ordering::Relaxed);
}

/// The command [`stream_command`] left: `Some(true)` start, `Some(false)`
/// stop.
pub fn take_stream_command() -> Option<bool> {
    match STREAM_CMD.swap(0, Ordering::Relaxed) {
        1 => Some(true),
        2 => Some(false),
        _ => None,
    }
}
