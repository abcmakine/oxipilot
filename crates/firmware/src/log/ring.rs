// SPDX-License-Identifier: BSD-3-Clause
//! The hand-written rings between two contexts: [`Queue`] of values and
//! [`FrameRing`] of frames ([`RING`], control loop to writer).

use super::*;

/// A queue of values between two contexts: one producer, one consumer, no
/// waiting; a full queue refuses the value. Raw steps (control interrupt
/// to encoder task: a refused step counts with the ring's drops) and the
/// log download's requests and replies (link task and writer).
pub struct Queue<T: Copy, const N: usize> {
    buf: UnsafeCell<[Option<T>; N]>,
    head: AtomicUsize,
    tail: AtomicUsize,
}

// SAFETY: as `FrameRing`: one writer (`push`), one reader (`pop`), each
// queue used from exactly one context on each side; a slot is written
// before `head` is published (Release) and read after it is observed
// (Acquire).
unsafe impl<T: Copy + Send, const N: usize> Sync for Queue<T, N> {}

impl<T: Copy, const N: usize> Queue<T, N> {
    pub(super) const fn new() -> Self {
        Self {
            buf: UnsafeCell::new([None; N]),
            head: AtomicUsize::new(0),
            tail: AtomicUsize::new(0),
        }
    }

    /// Nothing queued.
    pub(super) fn is_empty(&self) -> bool {
        self.tail.load(Ordering::Relaxed) == self.head.load(Ordering::Acquire)
    }

    /// No room for another value.
    pub(super) fn full(&self) -> bool {
        let h = self.head.load(Ordering::Relaxed);
        h.wrapping_sub(self.tail.load(Ordering::Acquire)) >= N
    }

    pub(super) fn push(&self, s: T) -> bool {
        let h = self.head.load(Ordering::Relaxed);
        let t = self.tail.load(Ordering::Acquire);
        if h.wrapping_sub(t) >= N {
            return false;
        }
        // SAFETY: slot `h % N` is not visible to the reader until `head`
        // moves past it.
        unsafe { (*self.buf.get())[h % N] = Some(s) };
        self.head.store(h.wrapping_add(1), Ordering::Release);
        true
    }

    pub(super) fn pop(&self) -> Option<T> {
        let t = self.tail.load(Ordering::Relaxed);
        if t == self.head.load(Ordering::Acquire) {
            return None;
        }
        // SAFETY: the writer finished slot `t % N` before publishing head.
        let s = unsafe { (*self.buf.get())[t % N] };
        self.tail.store(t.wrapping_add(1), Ordering::Release);
        s
    }
}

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
        for (i, &b) in len.iter().chain(frame.iter()).enumerate() {
            // SAFETY: the bytes `h .. h + need` (mod N) are free (checked
            // above) and not visible to the reader until `head` moves.
            unsafe { self.put(h + i, b) };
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
        // SAFETY: the producer published the frame (length and bytes)
        // before moving `head`; it stays ours until `tail` moves.
        let len = unsafe { [self.take(t), self.take(t + 1)] };
        let n = usize::from(u16::from_le_bytes(len)).min(MAX_FRAME);
        for (i, o) in out[..n].iter_mut().enumerate() {
            // SAFETY: as the length: published, not yet freed.
            *o = unsafe { self.take(t + 2 + i) };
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
/// CPU-only (frames are copied in and out, never handed to a DMA) and
/// all-zero at start: in the MCU table's spare CPU-only region when it has
/// one (the F405's CCM RAM, DL401; `build.rs`), in `.bss` otherwise.
// SAFETY: a `.bss`-kind section: the value is all zero (`new`), which the
// start-up zeroes (`targets/stm32/handover.rs`) or cortex-m-rt does (`.bss`).
#[unsafe(link_section = ".bss.oxi_cpu.ring")]
pub static RING: FrameRing<16384> = FrameRing::new();
