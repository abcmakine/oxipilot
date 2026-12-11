// SPDX-License-Identifier: BSD-3-Clause
//! DShot output by CPU-timed GPIO ("bitbang"), from the board image's
//! motor pins.
//!
//! All motors are sent in parallel: for each of the 16 bits every pin goes
//! high, the pins whose bit is 0 go low at 7/20 of the bit, the rest at
//! 14/20. Timing comes from the DWT cycle counter (168 MHz): each of the 48
//! edges of a frame waits for its absolute time after the start. The frame
//! (~27 us at DShot600) runs with interrupts masked so no other handler can
//! stretch a bit. It is called from the control interrupt, so it never
//! competes with the step. A DMA-driven version can replace it later
//! without changing the caller.
//!
//! **Duty ratio: do not change it without a battery test.** BLHeli_S and
//! Bluejay ESCs decide each bit by a fixed threshold on the high time
//! (a gated timer, ~40.8 ns a tick), never by the measured bit period: at
//! DShot600 a high under 653 ns is a 0 (under 327 ns rejected), at
//! DShot300 1306 ns. Betaflight and INAV send 7/20 and 14/20 of the bit
//! (583 / 1167 ns at DShot600); we do the same ([`ZERO_HIGH`],
//! [`ONE_HIGH`]). The textbook 3/8 gives a 625 ns zero, one ESC tick under
//! the threshold. Owner's battery tests on the GEPRC F405 (2026-11-17,
//! props off, ESC firmware inferred from behaviour, no scope):
//!
//! | Signal | Armed | Disarmed |
//! |---|---|---|
//! | old CPU-paced loop, accelerator off | spins | quiet |
//! | this table, 3/8, DShot600 | no spin | - |
//! | this table, 3/8, DShot300 | spins | random twitches |
//! | this table, 3/8, DShot150 | no spin | quiet |
//! | this table, 7/20, DShot600, accelerator on | spins | quiet (30 s) |
//!
//! The old loop worked by accident: it never waited, its high times were
//! just code time and short enough for the threshold; with the flash
//! accelerator on, cold cache misses made its first rising edges late.
//!
//! **Edges must not depend on how fast code runs.** An edge lands a fixed
//! time after its wait ends only if every edge runs the same instructions:
//! - the frame is a table of 48 edges (time, one word per port's BSRR),
//!   built at construction; [`Dshot::send`] fills only the zero-bit fall
//!   words. Unused port slots write 0, which changes nothing, so every
//!   edge runs the same wait plus four writes;
//! - a warm-up pass over three zero edges runs that code once before the
//!   frame, so no real edge waits on a flash-cache miss;
//! - the first edge starts [`LEAD`] cycles after the start time is read.
//!
//! Measured on the GEPRC F405 (DShot600, bit 280 cycles): every edge of a
//! frame within a few cycles of its target, accelerator on or off.
//! [`Dshot::send`] returns that spread of edge lateness, a self-check the
//! firmware reports.
//!
//! **Safety:** pins are driven low at construction and between frames (a
//! low line is "no signal" for an ESC, never throttle). What value goes out
//! is decided by the caller; this module only puts frames on the wire.
//!
//! **Bidirectional DShot** (B11, ADR-0025; `MOT_BIDIR` 1, only after
//! [`Dshot::enable_bidirectional`]): the same 48-edge table with every
//! word's set and reset halves swapped, so the same edges at the same
//! times give the inverted waveform (idle high, each bit starts low, a 0
//! returns high at 7/20, a 1 at 14/20). Around the frame
//! `crate::bdshot::Capture` turns the pins into outputs before it and
//! into inputs right after it, inside the same masked section, and starts
//! the DMA capture of the reply. Without that call nothing here changes:
//! same table, same code path, pins low between frames. An image whose MCU
//! has no reply capture (`oxi_dshot_capture` unset: the table's `gpio_dma`
//! is empty) has none of this: no capture field, no `enable_bidirectional`.

use core::ptr::write_volatile;

#[cfg(oxi_dshot_capture)]
use crate::bdshot::{Capture, CaptureError, CapturePort};
use crate::gpio::Pin;

/// Most motor outputs on one board.
pub const MAX_MOTORS: usize = 8;
/// GPIO ports the motor pins may span.
const MAX_PORTS: usize = 4;
use crate::family::{GPIO_BASE, GPIO_STRIDE};
const BSRR: usize = 0x18;
const SYSCLK_HZ: u32 = crate::SYSCLK_HZ;
const DWT_CYCCNT: usize = 0xE000_1004;
/// Cycles from reading the start time to the first rising edge, so the
/// first edge waits like every other edge.
const LEAD: u32 = 64;

/// High time of a 0 bit, as a fraction of the bit: 7/20 (583 ns at
/// DShot600), Betaflight's ratio; the ESC's fixed threshold is 653 ns.
pub const ZERO_HIGH: (u32, u32) = (7, 20);
/// High time of a 1 bit: 14/20 (1167 ns at DShot600).
pub const ONE_HIGH: (u32, u32) = (14, 20);

/// One edge: its time after the frame start, then one BSRR word per port.
type Edge = [u32; 1 + MAX_PORTS];

/// Three edges that change no pin, for the warm-up pass.
static WARM: [Edge; 3] = [[0; 1 + MAX_PORTS]; 3];
/// [`WARM`] for the warm-up's volatile read ([`warm_table`]).
static WARM_REF: &[Edge] = &WARM;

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
    /// The 48 edges of a frame. Times, rise and one-bit fall words are
    /// fixed at construction; [`Self::send`] fills only the zero-bit falls.
    edge: [Edge; 48],
    /// Bidirectional DShot: the reply capture (`None`: plain DShot).
    #[cfg(oxi_dshot_capture)]
    capture: Option<Capture>,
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
            #[cfg(oxi_dshot_capture)]
            capture: None,
        };
        for &p in pins.iter().take(MAX_MOTORS) {
            p.output(false);
            let addr = GPIO_BASE + GPIO_STRIDE * usize::from(p.port()) + BSRR;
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
        // Per bit: rise (all pins high) at 0, 7/20 (pins whose bit is 0 low),
        // 14/20 (all pins low).
        let bit = SYSCLK_HZ / bit_rate.max(1);
        let mut t = 0u32;
        for e in d.edge.chunks_exact_mut(3) {
            e[0][0] = t;
            e[1][0] = t.wrapping_add(bit * ZERO_HIGH.0 / ZERO_HIGH.1);
            e[2][0] = t.wrapping_add(bit * ONE_HIGH.0 / ONE_HIGH.1);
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

    /// Switches to bidirectional DShot with the board image's capture
    /// entries (`ports`, one per GPIO port of the motor pins): inverted
    /// frames, pins driven high, the reply captured after every frame. The
    /// caller sends inverted-checksum frames from now on
    /// (`oxi_drivers::esc::bdshot::to_bidirectional`).
    ///
    /// # Errors
    /// See [`CaptureError`]; the output then stays plain DShot, unchanged.
    #[cfg(oxi_dshot_capture)]
    pub fn enable_bidirectional(&mut self, ports: &[CapturePort]) -> Result<(), CaptureError> {
        if self.n == 0 || self.capture.is_some() {
            return Err(CaptureError::NoCapture);
        }
        let mut pins = [(0u8, 0u8); MAX_MOTORS];
        let mut slots = [(0usize, 0u8); MAX_MOTORS];
        for (k, &(slot, bit)) in self.motor[..self.n].iter().enumerate() {
            let addr = self.ports[slot].0;
            #[allow(clippy::cast_possible_truncation, reason = "port index < 11, pin < 16")]
            let (port, num) = (
                ((addr - GPIO_BASE - BSRR) / GPIO_STRIDE) as u8,
                bit.trailing_zeros() as u8,
            );
            pins[k] = (port, num);
            slots[k] = (slot, num);
        }
        let c = Capture::new(ports, &pins[..self.n], &slots[..self.n])?;
        // Inverted waveform: swap the set and reset halves of the rise and
        // one-bit fall words (the times stay); zero-bit falls are filled
        // per frame by `send_bidirectional`.
        for e in self.edge.chunks_exact_mut(3) {
            if let [rise, _, fall] = e {
                for w in rise[1..].iter_mut().chain(fall[1..].iter_mut()) {
                    *w = w.rotate_left(16);
                }
            }
        }
        // Idle high from now on.
        for &(addr, all) in &self.ports[..self.n_ports] {
            // SAFETY: BSRR of a motor port; sets only motor pins.
            unsafe { write_volatile(addr as *mut u32, all) };
        }
        self.capture = Some(c);
        Ok(())
    }

    /// Whether frames go out bidirectional.
    #[cfg(oxi_dshot_capture)]
    #[must_use]
    pub const fn is_bidirectional(&self) -> bool {
        self.capture.is_some()
    }

    /// Never bidirectional: this MCU has no reply capture.
    #[cfg(not(oxi_dshot_capture))]
    #[must_use]
    pub const fn is_bidirectional(&self) -> bool {
        false
    }

    /// Sends one 16-bit frame per motor (already encoded, MSB first);
    /// missing frames are sent as 0 bits (no valid frame). Returns the
    /// spread of edge lateness in the frame (latest minus earliest, in CPU
    /// cycles): a few cycles when the waveform is nominal.
    ///
    /// Runs in every control step (ADR-0026): out of line, so the control
    /// interrupt's code does not change with this driver, and written with
    /// plain index loops and no `black_box`, so its own code does not
    /// depend on what else in the binary uses the same iterator adapters
    /// (at `opt-level = "z"` a second user made LLVM call
    /// `Enumerate::next` once per bit and motor: +25 us a step).
    #[inline(never)]
    pub fn send(&mut self, frames: &[u16]) -> u32 {
        if self.n == 0 {
            return 0;
        }
        #[cfg(oxi_dshot_capture)]
        if self.capture.is_some() {
            return self.send_bidirectional(frames);
        }
        let mut b = 0;
        while b < 16 {
            if let Some(e) = self.edge.get_mut(3 * b + 1) {
                *e = [e[0], 0, 0, 0, 0];
            }
            b += 1;
        }
        let mut m = 0;
        while m < self.n {
            let (port, pin) = self.motor[m];
            let f = frames.get(m).copied().unwrap_or(0);
            let mut b = 0;
            while b < 16 {
                if f & (0x8000 >> b) == 0
                    && let Some(w) = self
                        .edge
                        .get_mut(3 * b + 1)
                        .and_then(|e| e.get_mut(1 + port))
                {
                    *w |= pin << 16;
                }
                b += 1;
            }
            m += 1;
        }
        let (addr, edge) = (&self.addr, &self.edge);
        cortex_m::interrupt::free(|_| {
            let warm = warm_table();
            // SAFETY: `addr` holds BSRR addresses of motor ports; zero
            // words change no pins.
            let _ = unsafe { frame(addr, warm) };
            // SAFETY: as above.
            unsafe { frame(addr, edge) }
        })
    }

    /// [`Self::send`] with the inverted table: a zero bit's pins go back
    /// high (set) at 7/20; the capture brackets the frame.
    ///
    /// Written with plain index loops and no `black_box`, like `send`
    /// (ADR-0026): at `opt-level = "z"` a second user of shared iterator
    /// adapters made LLVM outline them (`Enumerate::next` called once per
    /// bit and motor) and `black_box` became a call, which made the plain
    /// path's step about 25 us slower on the board with `MOT_BIDIR` 0. Out
    /// of line, so it never grows `send` or the control interrupt either.
    #[cfg(oxi_dshot_capture)]
    #[inline(never)]
    fn send_bidirectional(&mut self, frames: &[u16]) -> u32 {
        let mut b = 0;
        while b < 16 {
            if let Some(e) = self.edge.get_mut(3 * b + 1) {
                *e = [e[0], 0, 0, 0, 0];
            }
            b += 1;
        }
        let mut m = 0;
        while m < self.n {
            let (port, pin) = self.motor[m];
            let f = frames.get(m).copied().unwrap_or(0);
            let mut b = 0;
            while b < 16 {
                if f & (0x8000 >> b) == 0
                    && let Some(w) = self
                        .edge
                        .get_mut(3 * b + 1)
                        .and_then(|e| e.get_mut(1 + port))
                {
                    *w |= pin;
                }
                b += 1;
            }
            m += 1;
        }
        let (addr, edge, capture) = (&self.addr, &self.edge, &mut self.capture);
        let Some(c) = capture.as_mut() else {
            return 0;
        };
        c.before_frame();
        cortex_m::interrupt::free(|_| {
            let warm = warm_table();
            // SAFETY: `addr` holds BSRR addresses of motor ports; zero
            // words change no pins.
            let _ = unsafe { frame(addr, warm) };
            // SAFETY: as above.
            let spread = unsafe { frame(addr, edge) };
            // The ESC answers about 30 us later: pins to inputs and the
            // capture running before anything else can take the CPU.
            c.after_frame();
            spread
        })
    }
}

/// The warm-up table, read through a volatile load of its address, so the
/// warm-up runs the very code the frame runs, not a copy specialised for
/// the constant table (what `black_box` did, without its call at
/// `opt-level = "z"`).
#[inline(always)]
fn warm_table() -> &'static [Edge] {
    // SAFETY: a read of a static reference.
    unsafe { core::ptr::read_volatile(&raw const WARM_REF) }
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
