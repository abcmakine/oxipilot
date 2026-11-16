// SPDX-License-Identifier: GPL-3.0-or-later
//! DShot output by CPU-timed GPIO ("bitbang"), from the board image's
//! motor pins.
//!
//! All motors are sent in parallel: for each of the 16 bits every pin goes
//! high, the pins whose bit is 0 go low at 3/8 of the bit, the rest at 3/4.
//! Timing comes from the DWT cycle counter (168 MHz): each of the 48 edges
//! of a frame waits for its absolute time after the start. The frame (~27 us
//! at DShot600) runs with interrupts masked so no other handler can stretch
//! a bit. It is called from the control interrupt, so it never competes with
//! the step. A DMA-driven version can replace it later without changing the
//! caller.
//!
//! **Edges must not depend on how fast code runs.** An edge lands a fixed
//! time after its wait ends only if every edge runs the same instructions
//! from the same kind of memory. Two things broke that once, with the flash
//! cache on: the first pass of each code path missed the cache (the control
//! step evicts it between frames), so the first two rising edges came 58..96
//! cycles late while their falling edges were on time; a 1 bit then measured
//! 159 of 280 cycles high and the ESCs rejected every frame (they ran with
//! the cache off, where every edge was equally slow). So:
//! - the frame is a table of 48 edges (time, one word per port's BSRR),
//!   built at construction; [`Dshot::send`] fills only the 3/8 words.
//!   Unused port slots write 0, which changes nothing, so every edge runs
//!   the same wait plus four writes;
//! - a warm-up pass over three zero edges runs that code once before the
//!   frame, so no real edge waits on a cache miss;
//! - the first edge starts [`LEAD`] cycles after the start time is read.
//!
//! Measured on the GEPRC F405 (DShot600, bit 280 cycles): with the cache on,
//! high times 105 / 210 cycles on every bit, low gap 69; with it off,
//! 101..107 / 208..214, gap 65. [`Dshot::send`] returns the spread of edge
//! lateness in the frame, a self-check the firmware reports.
//!
//! **Safety:** pins are driven low at construction and between frames (a
//! low line is "no signal" for an ESC, never throttle). What value goes out
//! is decided by the caller; this module only puts frames on the wire.

use core::ptr::write_volatile;

use crate::gpio::Pin;

/// Most motor outputs on one board.
pub const MAX_MOTORS: usize = 8;
/// GPIO ports the motor pins may span.
const MAX_PORTS: usize = 4;
const GPIO_BASE: usize = 0x4002_0000;
const BSRR: usize = 0x18;
const SYSCLK_HZ: u32 = 168_000_000;
const DWT_CYCCNT: usize = 0xE000_1004;
/// Cycles from reading the start time to the first rising edge, so the
/// first edge waits like every other edge.
const LEAD: u32 = 64;

/// One edge: its time after the frame start, then one BSRR word per port.
type Edge = [u32; 1 + MAX_PORTS];

/// Three edges that change no pin, for the warm-up pass.
static WARM: [Edge; 3] = [[0; 1 + MAX_PORTS]; 3];

/// Motor outputs ready to send frames.
pub struct Dshot {
    n: usize,
    /// Per motor: index into `ports`, and the pin's bit.
    motor: [(usize, u32); MAX_MOTORS],
    /// Per port: BSRR address and the mask of all its motor pins.
    ports: [(usize, u32); MAX_PORTS],
    n_ports: usize,
    /// BSRR address per port slot; unused slots repeat the first port
    /// (they write 0 there, which changes nothing).
    addr: [usize; MAX_PORTS],
    /// The 48 edges of a frame. Times and the rise / 3/4 words are fixed at
    /// construction; [`Self::send`] fills only the 3/8 words.
    edge: [Edge; 48],
}

impl Dshot {
    /// Sets up the pins as push-pull outputs, driven low. `bit_rate` is the
    /// DShot rate in bit/s (600 000 for DShot600). Pins beyond
    /// [`MAX_MOTORS`] or ports beyond four are ignored.
    #[must_use]
    pub fn new(pins: &[Pin], bit_rate: u32) -> Self {
        let mut d = Self {
            n: 0,
            motor: [(0, 0); MAX_MOTORS],
            ports: [(0, 0); MAX_PORTS],
            n_ports: 0,
            addr: [0; MAX_PORTS],
            edge: [[0; 1 + MAX_PORTS]; 48],
        };
        for &p in pins.iter().take(MAX_MOTORS) {
            p.output(false);
            let addr = GPIO_BASE + 0x400 * usize::from(p.port()) + BSRR;
            let bit = 1u32 << p.num();
            let idx = if let Some(i) = d.ports[..d.n_ports].iter().position(|x| x.0 == addr) {
                i
            } else if d.n_ports < MAX_PORTS {
                d.ports[d.n_ports] = (addr, 0);
                d.n_ports += 1;
                d.n_ports - 1
            } else {
                continue;
            };
            d.ports[idx].1 |= bit;
            d.motor[d.n] = (idx, bit);
            d.n += 1;
        }
        d.addr = [d.ports[0].0; MAX_PORTS];
        for (a, &(port, _)) in d.addr.iter_mut().zip(&d.ports[..d.n_ports]) {
            *a = port;
        }
        // Per bit: rise (all pins high) at 0, 3/8 (pins whose bit is 0 low),
        // 3/4 (all pins low).
        let bit = SYSCLK_HZ / bit_rate.max(1);
        let mut t = 0u32;
        for e in d.edge.chunks_exact_mut(3) {
            e[0][0] = t;
            e[1][0] = t.wrapping_add(bit * 3 / 8);
            e[2][0] = t.wrapping_add(bit * 3 / 4);
            for (p, &(_, all)) in d.ports[..d.n_ports].iter().enumerate() {
                e[0][1 + p] = all;
                e[2][1 + p] = all << 16;
            }
            t = t.wrapping_add(bit);
        }
        d
    }

    /// Number of motor outputs.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.n
    }

    /// Whether there are no motor outputs.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.n == 0
    }

    /// Sends one 16-bit frame per motor (already encoded, MSB first);
    /// missing frames are sent as 0 bits (no valid frame). Returns the
    /// spread of edge lateness in the frame (latest minus earliest, in CPU
    /// cycles): a few cycles when the waveform is nominal.
    pub fn send(&mut self, frames: &[u16]) -> u32 {
        if self.n == 0 {
            return 0;
        }
        for e in self.edge.chunks_exact_mut(3) {
            e[1][1..].fill(0);
        }
        for (m, &(port, pin)) in self.motor[..self.n].iter().enumerate() {
            let f = frames.get(m).copied().unwrap_or(0);
            for (b, e) in self.edge.chunks_exact_mut(3).enumerate() {
                if f & (0x8000 >> b) == 0
                    && let Some(w) = e[1].get_mut(1 + port)
                {
                    *w |= pin << 16;
                }
            }
        }
        let (addr, edge) = (&self.addr, &self.edge);
        cortex_m::interrupt::free(|_| {
            // `black_box`: the warm-up must run the very code the frame
            // runs, not a copy specialised for the constant table.
            let warm = core::hint::black_box(&WARM[..]);
            // SAFETY: `addr` holds BSRR addresses of motor ports; zero
            // words change no pins.
            let _ = unsafe { frame(addr, warm) };
            // SAFETY: as above.
            unsafe { frame(addr, edge) }
        })
    }
}

/// Puts `edge` on the wire: waits for each edge's time, then writes all
/// four BSRR words. Returns the spread of lateness over the edges.
///
/// # Safety
/// `addr` must hold BSRR addresses of GPIO ports.
#[inline(never)]
unsafe fn frame(addr: &[usize; MAX_PORTS], edge: &[Edge]) -> u32 {
    let [a0, a1, a2, a3] = *addr;
    let start = cycles().wrapping_add(LEAD);
    let mut lo = u32::MAX;
    let mut hi = 0;
    for e in edge {
        let t = start.wrapping_add(e[0]);
        wait_until(t);
        // SAFETY: BSRR addresses of GPIO ports that hold motor pins
        // (caller); a write only sets or resets the pins it names.
        unsafe {
            write_volatile(a0 as *mut u32, e[1]);
            write_volatile(a1 as *mut u32, e[2]);
            write_volatile(a2 as *mut u32, e[3]);
            write_volatile(a3 as *mut u32, e[4]);
        }
        let late = cycles().wrapping_sub(t);
        lo = lo.min(late);
        hi = hi.max(late);
    }
    hi.saturating_sub(lo)
}

#[inline(always)]
fn cycles() -> u32 {
    // SAFETY: a read of DWT CYCCNT, which is always mapped.
    unsafe { core::ptr::read_volatile(DWT_CYCCNT as *const u32) }
}

#[inline(always)]
fn wait_until(t: u32) {
    #[allow(
        clippy::cast_possible_wrap,
        reason = "signed distance on a wrapping counter"
    )]
    while (cycles().wrapping_sub(t) as i32) < 0 {}
}
