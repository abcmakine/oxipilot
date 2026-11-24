// SPDX-License-Identifier: BSD-3-Clause
//! Bidirectional DShot capture (B11, ADR-0025): the ESCs' replies on the
//! motor wires, copied into memory by DMA while the CPU does other work.
//!
//! After an inverted frame ([`crate::dshot::Dshot::send`]) the motor pins
//! become inputs with the pull-up (the line idles high) and, per GPIO port
//! of the motor pins, a DMA stream copies that port's input register into
//! a buffer at every request of a timer: [`CAPTURE_SAMPLES`] half-words,
//! paced at 5 times the DShot bit rate (4 samples per reply bit). The
//! stream stops by itself when the buffer is full; no interrupt, no CPU
//! time while the reply arrives. Before the next frame the pins are
//! outputs again and the finished buffer is handed over ([`take`]) for
//! decoding outside the control interrupt (`oxi_drivers::esc::bdshot`).
//!
//! Which timer request, stream and channel each port uses comes from the
//! board image (boardlint solves them from the MCU table); nothing here
//! knows a board. Register layouts are the STM32F4's (RM0090: DMA stream
//! registers, timer DIER/CCR, GPIO MODER/IDR).
//!
//! **Hand-over.** Two buffers, each free, filling (owned by the DMA and the
//! control interrupt) or ready (owned by the decoder until it gives it
//! back). The interrupt fills only a free buffer and the decoder reads
//! only a ready one, so they never touch the same memory. With no free
//! buffer (decoder late) the frame's reply is not captured
//! ([`stats`]: skipped).
//!
//! **What is not verified without a battery**: the reply timing of the
//! ESCs, that the internal pull-up holds the line high enough between the
//! ESC's driven bits, and that a stream reads the port as RM0090 says.

use core::cell::UnsafeCell;
use core::ptr::{read_volatile, write_volatile};
use core::sync::atomic::{AtomicU8, AtomicU32, Ordering};

use embassy_stm32::pac;

/// Samples a frame (must match `oxi_drivers::esc::bdshot::CAPTURE_SAMPLES`;
/// the firmware checks it at compile time).
pub const CAPTURE_SAMPLES: usize = 256;
/// GPIO ports a capture covers (as the motor output's port slots).
pub const MAX_PORTS: usize = 4;
/// Most motor outputs (as `crate::dshot::MAX_MOTORS`).
const MAX_MOTORS: usize = 8;

use crate::family::{GPIO_BASE, GPIO_STRIDE};
const MODER: usize = 0x00;
const PUPDR: usize = 0x0C;
const IDR: usize = 0x10;
const BSRR: usize = 0x18;
/// DMA controllers (RM0090 memory map).
const DMA1_BASE: usize = 0x4002_6000;
const DMA2_BASE: usize = 0x4002_6400;
/// Timer registers used here.
const TIM_CR1: usize = 0x00;
const TIM_DIER: usize = 0x0C;
const TIM_CNT: usize = 0x24;
const TIM_PSC: usize = 0x28;
const TIM_ARR: usize = 0x2C;
const TIM_CCR1: usize = 0x34;

/// One port's capture resources, from the board image (`TAG_BDSHOT_CAPTURE`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CapturePort {
    /// GPIO port index (`0` = A).
    pub port: u8,
    /// Timer instance.
    pub timer: u8,
    /// `0`: update request; `1..=4`: compare channel request.
    pub request: u8,
    /// DMA controller (1 or 2).
    pub dma: u8,
    /// Stream 0..=7.
    pub stream: u8,
    /// Request channel 0..=7.
    pub channel: u8,
    /// Timer ticks between samples (`oxi_drivers::esc::bdshot::sample_period_ticks`).
    pub ticks: u32,
}

/// Why bidirectional DShot could not start.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CaptureError {
    /// A motor port has no capture entry in the board image.
    NoCapture,
    /// A timer this platform cannot use (`pwm` keeps TIM5..TIM7).
    BadTimer,
    /// A DMA slot out of range.
    BadDma,
    /// The sample period does not fit the timer.
    BadTicks,
}

const FREE: u8 = 0;
const FILLING: u8 = 1;
const READY: u8 = 2;

/// The two capture buffers, one per port slot.
struct Buffers(UnsafeCell<[[[u16; CAPTURE_SAMPLES]; MAX_PORTS]; 2]>);
// SAFETY: access follows `STATE` (module docs): a buffer is written only
// by the DMA while FILLING and read only by the decoder while READY.
unsafe impl Sync for Buffers {}
static BUFFERS: Buffers = Buffers(UnsafeCell::new([[[0; CAPTURE_SAMPLES]; MAX_PORTS]; 2]));
static STATE: [AtomicU8; 2] = [const { AtomicU8::new(FREE) }; 2];
/// Per motor output: port slot << 4 | pin number (0xFF: none).
static LAYOUT: [AtomicU8; MAX_MOTORS] = [const { AtomicU8::new(0xFF) }; MAX_MOTORS];
/// Frames whose reply was not captured (no free buffer), and captures cut
/// short (still running at the next frame).
static SKIPPED: AtomicU32 = AtomicU32::new(0);
static CUT: AtomicU32 = AtomicU32::new(0);

/// Frames not captured (no free buffer) and captures cut short, since boot.
#[must_use]
pub fn stats() -> (u32, u32) {
    (SKIPPED.load(Ordering::Relaxed), CUT.load(Ordering::Relaxed))
}

/// Where motor output `k`'s replies are in a capture: port slot and pin
/// number; `None` without bidirectional DShot.
#[must_use]
pub fn motor_slot(k: usize) -> Option<(usize, u8)> {
    let v = LAYOUT.get(k)?.load(Ordering::Relaxed);
    (v != 0xFF).then_some((usize::from(v >> 4), v & 0x0F))
}

/// A finished capture, handed to the decoder; given back when dropped.
pub struct Ready {
    i: usize,
}

impl Ready {
    /// The samples of port slot `slot` (empty past [`MAX_PORTS`]).
    #[must_use]
    pub fn port(&self, slot: usize) -> &[u16] {
        // SAFETY: buffer `i` is READY: the DMA and the interrupt leave it
        // alone until `drop` frees it.
        let b = unsafe { &*BUFFERS.0.get() };
        b.get(self.i)
            .and_then(|p| p.get(slot))
            .map_or(&[], |s| s.as_slice())
    }
}

impl Drop for Ready {
    fn drop(&mut self) {
        if let Some(s) = STATE.get(self.i) {
            s.store(FREE, Ordering::Release);
        }
    }
}

/// The oldest finished capture, if any (decoder side).
#[must_use]
pub fn take() -> Option<Ready> {
    (0..2)
        .find(|&i| STATE[i].load(Ordering::Acquire) == READY)
        .map(|i| Ready { i })
}

/// # Safety
/// `addr` must be a peripheral register of this MCU.
unsafe fn wr(addr: usize, v: u32) {
    // SAFETY: the caller's contract.
    unsafe { write_volatile(addr as *mut u32, v) }
}

/// # Safety
/// `addr` must be a peripheral register of this MCU.
unsafe fn rd(addr: usize) -> u32 {
    // SAFETY: the caller's contract.
    unsafe { read_volatile(addr as *const u32) }
}

/// One port slot's stream.
#[derive(Clone, Copy, Default)]
struct Stream {
    /// Stream register block (CR at +0).
    regs: usize,
    /// Flag clear register and this stream's flag bits.
    ifcr: usize,
    flags: u32,
    /// CR value without EN.
    cr: u32,
}

/// The capture state the control interrupt owns (inside `Dshot`).
pub struct Capture {
    n_ports: usize,
    /// Per port slot: GPIO port base, MODER bits of its motor pins (mask
    /// and output pattern), and the stream.
    port: [(usize, u32, u32); MAX_PORTS],
    stream: [Stream; MAX_PORTS],
    /// Distinct timers (base addresses), started together.
    timers: [usize; MAX_PORTS],
    n_timers: usize,
    /// The buffer being filled.
    filling: Option<usize>,
    /// The buffer filled last (the other one is tried first).
    last: usize,
}

impl Capture {
    /// Sets up the streams and timers of `ports` for the motor pins
    /// `pins` (`(port index, pin number)` in output order, `slot_of` their
    /// port slot in the output driver). Nothing runs until [`Self::start`].
    ///
    /// # Errors
    /// See [`CaptureError`]; on an error nothing was changed.
    pub(crate) fn new(
        ports: &[CapturePort],
        pins: &[(u8, u8)],
        slots: &[(usize, u8)],
    ) -> Result<Self, CaptureError> {
        let mut c = Self {
            n_ports: 0,
            port: [(0, 0, 0); MAX_PORTS],
            stream: [Stream::default(); MAX_PORTS],
            timers: [0; MAX_PORTS],
            n_timers: 0,
            filling: None,
            last: 1,
        };
        // Port slots in the output driver's order; each needs an entry.
        let mut slot_port = [0xFFu8; MAX_PORTS];
        for (&(port, _), &(slot, _)) in pins.iter().zip(slots) {
            if let Some(s) = slot_port.get_mut(slot) {
                *s = port;
            }
        }
        let used = slots
            .iter()
            .map(|s| s.0 + 1)
            .max()
            .unwrap_or(0)
            .min(MAX_PORTS);
        for (slot, &port) in slot_port.iter().enumerate().take(used) {
            let p = ports
                .iter()
                .find(|p| p.port == port)
                .ok_or(CaptureError::NoCapture)?;
            let tim = crate::pwm::base(p.timer).ok_or(CaptureError::BadTimer)?;
            if p.ticks < 2 || p.ticks > 65_536 {
                return Err(CaptureError::BadTicks);
            }
            if p.stream > 7 || p.channel > 7 || p.request > 4 {
                return Err(CaptureError::BadDma);
            }
            let dma = match p.dma {
                1 => DMA1_BASE,
                2 => DMA2_BASE,
                _ => return Err(CaptureError::BadDma),
            };
            let s = usize::from(p.stream);
            // LIFCR (0x08) for streams 0..3, HIFCR (0x0C) for 4..7; flag
            // offsets 0, 6, 16, 22 within it.
            let ifcr = dma + if s < 4 { 0x08 } else { 0x0C };
            let shift = [0u32, 6, 16, 22][s % 4];
            // CHSEL, priority very high, half-word memory and peripheral,
            // memory increment, peripheral to memory.
            let cr = u32::from(p.channel) << 25 | 0b11 << 16 | 0b01 << 13 | 0b01 << 11 | 1 << 10;
            let gpio = GPIO_BASE + GPIO_STRIDE * usize::from(port);
            let mut mask = 0u32;
            let mut out = 0u32;
            for &(pp, num) in pins {
                if pp == port {
                    mask |= 0b11 << (2 * u32::from(num));
                    out |= 0b01 << (2 * u32::from(num));
                }
            }
            c.port[slot] = (gpio, mask, out);
            c.stream[slot] = Stream {
                regs: dma + 0x10 + 0x18 * s,
                ifcr,
                flags: 0x3D << shift,
                cr,
            };
            if !c.timers[..c.n_timers].contains(&tim) {
                c.timers[c.n_timers] = tim;
                c.n_timers += 1;
            }
            c.n_ports = slot + 1;
        }
        // Everything checked: configure.
        pac::RCC.ahb1enr().modify(|w| {
            w.set_dma1en(true);
            w.set_dma2en(true);
        });
        for (slot, &port) in slot_port.iter().enumerate().take(c.n_ports) {
            let Some(p) = ports.iter().find(|p| p.port == port) else {
                continue;
            };
            let Some(tim) = crate::pwm::base(p.timer) else {
                continue;
            };
            let st = c.stream[slot];
            let (gpio, _, _) = c.port[slot];
            crate::pwm::enable_clock(p.timer);
            // SAFETY: DMA stream, timer and GPIO registers of this MCU,
            // from the checked entries above.
            unsafe {
                wr(st.regs, 0);
                while rd(st.regs) & 1 != 0 {}
                wr(st.regs + 0x08, (gpio + IDR) as u32); // PAR
                wr(st.regs + 0x14, 0); // FCR: direct mode
                wr(st.ifcr, st.flags);
                wr(st.regs, st.cr);
                // The timer: stopped, period `ticks`, the request enabled.
                wr(tim + TIM_CR1, 0);
                wr(tim + TIM_PSC, 0);
                wr(tim + TIM_ARR, p.ticks - 1);
                let de = if p.request == 0 {
                    1 << 8 // UDE
                } else {
                    wr(tim + TIM_CCR1 + 4 * usize::from(p.request - 1), 1);
                    1 << (8 + u32::from(p.request)) // CCxDE
                };
                wr(tim + TIM_DIER, rd(tim + TIM_DIER) | de);
            }
        }
        // Pull-ups on the motor pins: the line idles high while it is an
        // input between frames.
        for &(gpio, mask, out) in c.port.iter().take(c.n_ports) {
            let up = out; // 01 per pin is also "pull-up" in PUPDR
            // SAFETY: GPIO port registers of the motor pins.
            unsafe { wr(gpio + PUPDR, (rd(gpio + PUPDR) & !mask) | up) };
        }
        for (k, (&(slot, num), l)) in slots.iter().zip(&LAYOUT).enumerate() {
            if k < MAX_MOTORS {
                #[allow(clippy::cast_possible_truncation, reason = "slot < 4, pin < 16")]
                l.store((slot as u8) << 4 | (num & 0x0F), Ordering::Relaxed);
            }
        }
        Ok(c)
    }

    /// Before a frame: ends the last capture (ready if its streams are
    /// done, else cut and freed), stops the timers and makes the motor
    /// pins outputs again, driven high (the inverted idle level).
    pub(crate) fn before_frame(&mut self) {
        for &t in self.timers.iter().take(self.n_timers) {
            // SAFETY: a timer register set up in `new`.
            unsafe { wr(t + TIM_CR1, 0) };
        }
        if let Some(i) = self.filling.take() {
            let mut done = true;
            for s in self.stream.iter().take(self.n_ports) {
                // SAFETY: a stream register set up in `new`.
                if unsafe { rd(s.regs) } & 1 != 0 {
                    done = false;
                    // SAFETY: as above; EN off stops the stream.
                    unsafe { wr(s.regs, s.cr) };
                }
            }
            if done {
                STATE[i].store(READY, Ordering::Release);
                self.last = i;
            } else {
                let _ = CUT.fetch_add(1, Ordering::Relaxed);
                STATE[i].store(FREE, Ordering::Release);
            }
        }
        for &(gpio, mask, out) in self.port.iter().take(self.n_ports) {
            // High first, then output: no low glitch on the way.
            // SAFETY: GPIO port registers of the motor pins.
            unsafe {
                wr(gpio + BSRR, pins_of(mask));
                wr(gpio + MODER, (rd(gpio + MODER) & !mask) | out);
            }
        }
    }

    /// Right after a frame (interrupts masked): the motor pins become
    /// inputs and, with a free buffer, the streams and timers start.
    pub(crate) fn after_frame(&mut self) {
        for &(gpio, mask, _) in self.port.iter().take(self.n_ports) {
            // SAFETY: GPIO port registers of the motor pins.
            unsafe { wr(gpio + MODER, rd(gpio + MODER) & !mask) };
        }
        let other = 1 - self.last;
        let Some(i) = [other, self.last]
            .into_iter()
            .find(|&i| STATE[i].load(Ordering::Acquire) == FREE)
        else {
            let _ = SKIPPED.fetch_add(1, Ordering::Relaxed);
            return;
        };
        // SAFETY: buffer `i` is FREE: nobody else holds it.
        let buf = unsafe { &mut (*BUFFERS.0.get())[i] };
        for (s, b) in self.stream.iter().zip(buf.iter_mut()).take(self.n_ports) {
            // SAFETY: stream registers set up in `new`; the buffer is in
            // SRAM (the DMA cannot reach the CCM) and stays put (static).
            unsafe {
                if rd(s.regs) & 1 != 0 {
                    // Still stopping from a cut capture: skip this frame.
                    let _ = SKIPPED.fetch_add(1, Ordering::Relaxed);
                    return;
                }
                wr(s.ifcr, s.flags);
                wr(s.regs + 0x0C, b.as_mut_ptr() as u32); // M0AR
                #[allow(clippy::cast_possible_truncation, reason = "256")]
                wr(s.regs + 0x04, CAPTURE_SAMPLES as u32); // NDTR
            }
        }
        STATE[i].store(FILLING, Ordering::Release);
        self.filling = Some(i);
        for s in self.stream.iter().take(self.n_ports) {
            // SAFETY: as above.
            unsafe { wr(s.regs, s.cr | 1) };
        }
        for &t in self.timers.iter().take(self.n_timers) {
            // SAFETY: timer registers set up in `new`.
            unsafe {
                wr(t + TIM_CNT, 0);
                wr(t + TIM_CR1, 1);
            }
        }
    }
}

/// BSRR set bits of the pins whose MODER bits are in `mask`.
const fn pins_of(mask: u32) -> u32 {
    let mut b = 0;
    let mut k = 0;
    while k < 16 {
        if mask & (0b11 << (2 * k)) != 0 {
            b |= 1 << k;
        }
        k += 1;
    }
    b
}
