// SPDX-License-Identifier: BSD-3-Clause
//! One-wire half-duplex software UART on one GPIO pin: the ESC bootloader
//! link on a motor signal wire (ADR-0018). 19200 baud, 8N1, idle high, LSB
//! first.
//!
//! **Why a timer interrupt at the top priority.** A bit lasts 52 us, and
//! the control interrupt (TIM6, priority `0x10`) holds the CPU for 200 to
//! 600 us of every millisecond, so nothing bit-timed can run in a task or
//! below it. TIM7 (a basic timer: no pins, so no board file can claim it)
//! ticks at five times the baud rate, 96 kHz (84 MHz / 875, exact), at
//! priority `0x00`, and only while a session runs ([`start`] .. [`stop`]).
//!
//! Each tick is a few dozen instructions on one pin: read its IDR bit or
//! write its BSRR, and move one byte through a lock-free queue to or from
//! the session task. The worst tick is measured with the DWT cycle counter
//! ([`TICK_MAX_CYCLES`], handler body; the exception entry and exit add
//! about 24 cycles).
//!
//! - **Receive:** a low sample while listening is a start bit; the start
//!   bit is checked two ticks later and each data bit sampled five ticks
//!   apart, so every sample lies between 40 % and 60 % of its bit. A low
//!   stop bit is a framing error: the byte is dropped and the receiver
//!   waits for the line to go high again (an unpowered ESC can hold the
//!   line low).
//! - **Send:** queued bytes go out back to back; the pin is push-pull only
//!   while sending and input with pull-up otherwise, so the ESC can answer.
//!   The receiver is off while sending (no echo).
//!
//! **Pins.** The caller releases the motor pins ([`Pin::input_pull_up`])
//! and drives them low again ([`Pin::output`]) when done. `Dshot::send` must
//! not run while the link is on: its frames mask interrupts for ~27 us,
//! half a bit; the firmware stops DShot for the whole session.
//!
//! The interrupt vector (`TIM7`) is bound in the firmware, which calls
//! [`on_tick`].

use core::cell::UnsafeCell;
use core::ptr::{read_volatile, write_volatile};
use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU32, AtomicUsize, Ordering};

use embassy_stm32::pac;

use crate::gpio::Pin;

/// Bit rate.
pub const BAUD: u32 = 19_200;
/// Timer ticks per bit.
pub const TICKS_PER_BIT: u8 = 5;
/// APB1 timer clock (TIM7), Hz.
#[cfg(feature = "stm32f4")]
const TIMER_HZ: u32 = 84_000_000;
/// Auto-reload for one tick: 874 (96 kHz).
#[cfg(feature = "stm32f4")]
const ARR: u16 = {
    let v = TIMER_HZ / (BAUD * TICKS_PER_BIT as u32) - 1;
    assert!(v < 0x1_0000 && TIMER_HZ.is_multiple_of(BAUD * TICKS_PER_BIT as u32));
    #[allow(clippy::cast_possible_truncation, reason = "checked above")]
    let a = v as u16;
    a
};
/// TIM7's kernel clock (`[periph.tim7] clock`), Hz.
#[cfg(feature = "stm32h7")]
const TIM7: crate::family::Instance = match crate::family::TIM[7] {
    Some(t) => t,
    None => panic!("the MCU table has no [periph.tim7]"),
};
/// Auto-reload for one tick, rounded (200 MHz / 96 kHz is not whole: the
/// tick is 0.02 % fast, far inside a UART's tolerance).
#[cfg(feature = "stm32h7")]
const ARR: u16 = {
    let tick = BAUD * TICKS_PER_BIT as u32;
    let v = (TIM7.clock_hz + tick / 2) / tick - 1;
    assert!(v < 0x1_0000);
    #[allow(clippy::cast_possible_truncation, reason = "checked above")]
    let a = v as u16;
    a
};
/// NVIC priority of the tick: the highest, above the control loop.
pub const PRIORITY: u8 = 0x00;
const DWT_CYCCNT: usize = 0xE000_1004;
const MODER: usize = 0x00;
const IDR: usize = 0x10;
const BSRR: usize = 0x18;

/// Largest tick handler body, CPU cycles (168 MHz), since boot.
pub static TICK_MAX_CYCLES: AtomicU32 = AtomicU32::new(0);
/// Bytes with a low stop bit, since boot.
pub static FRAMING_ERRORS: AtomicU32 = AtomicU32::new(0);
/// Received bytes lost because the session task fell behind.
pub static RX_DROPPED: AtomicU32 = AtomicU32::new(0);
/// A byte is on the wire or queued.
static SENDING: AtomicBool = AtomicBool::new(false);
static ACTIVE: AtomicBool = AtomicBool::new(false);

static TX: Ring<32> = Ring::new();
static RX: Ring<128> = Ring::new();

/// Single-producer single-consumer byte queue.
struct Ring<const N: usize> {
    buf: [AtomicU8; N],
    head: AtomicUsize,
    tail: AtomicUsize,
}

impl<const N: usize> Ring<N> {
    const fn new() -> Self {
        Self {
            buf: [const { AtomicU8::new(0) }; N],
            head: AtomicUsize::new(0),
            tail: AtomicUsize::new(0),
        }
    }

    fn push(&self, b: u8) -> bool {
        let h = self.head.load(Ordering::Relaxed);
        if h.wrapping_sub(self.tail.load(Ordering::Acquire)) >= N {
            return false;
        }
        if let Some(s) = self.buf.get(h % N) {
            s.store(b, Ordering::Relaxed);
        }
        self.head.store(h.wrapping_add(1), Ordering::Release);
        true
    }

    fn pop(&self) -> Option<u8> {
        let t = self.tail.load(Ordering::Relaxed);
        if self.head.load(Ordering::Acquire) == t {
            return None;
        }
        let b = self.buf.get(t % N).map(|s| s.load(Ordering::Relaxed));
        self.tail.store(t.wrapping_add(1), Ordering::Release);
        b
    }

    fn is_empty(&self) -> bool {
        self.head.load(Ordering::Acquire) == self.tail.load(Ordering::Acquire)
    }

    /// Only while the tick is stopped (no other side running).
    fn clear(&self) {
        self.tail
            .store(self.head.load(Ordering::Relaxed), Ordering::Release);
    }
}

#[derive(Clone, Copy)]
enum Mode {
    Listen,
    /// `bit` 0: checking the start bit; 1..=8 data; 9 the stop bit.
    Rx {
        wait: u8,
        bit: u8,
        shift: u8,
    },
    /// After a framing error, until the line is high.
    Break,
    /// `bit`: the next frame bit to put out (0..=7 data, 8 stop).
    Tx {
        wait: u8,
        bit: u8,
        frame: u16,
    },
}

struct Line {
    idr: usize,
    bsrr: usize,
    moder: usize,
    mask: u32,
    moder_mask: u32,
    moder_out: u32,
    mode: Mode,
}

impl Line {
    fn level(&self) -> bool {
        // SAFETY: the IDR of the selected pin's port (set in `start`).
        unsafe { read_volatile(self.idr as *const u32) & self.mask != 0 }
    }

    fn drive(&self, high: bool) {
        let w = if high { self.mask } else { self.mask << 16 };
        // SAFETY: the BSRR of the selected pin's port; the write changes
        // only this pin.
        unsafe { write_volatile(self.bsrr as *mut u32, w) }
    }

    fn output(&self, on: bool) {
        // SAFETY: MODER of the selected pin's port. Read-modify-write: the
        // other users of these ports configure their pins at boot only.
        unsafe {
            let m = read_volatile(self.moder as *const u32) & !self.moder_mask;
            write_volatile(
                self.moder as *mut u32,
                m | if on { self.moder_out } else { 0 },
            );
        }
    }

    fn tick(&mut self) {
        const T: u8 = TICKS_PER_BIT;
        self.mode = match self.mode {
            Mode::Listen => {
                if let Some(b) = TX.pop() {
                    SENDING.store(true, Ordering::Relaxed);
                    self.drive(false);
                    self.output(true);
                    Mode::Tx {
                        wait: T,
                        bit: 0,
                        frame: u16::from(b) | 0x100,
                    }
                } else if self.level() {
                    Mode::Listen
                } else {
                    Mode::Rx {
                        wait: 2,
                        bit: 0,
                        shift: 0,
                    }
                }
            }
            Mode::Rx { wait, bit, shift } if wait > 1 => Mode::Rx {
                wait: wait - 1,
                bit,
                shift,
            },
            Mode::Rx { bit, shift, .. } => {
                let high = self.level();
                if bit == 0 {
                    if high {
                        // A glitch, not a start bit.
                        Mode::Listen
                    } else {
                        Mode::Rx {
                            wait: T,
                            bit: 1,
                            shift,
                        }
                    }
                } else if bit <= 8 {
                    Mode::Rx {
                        wait: T,
                        bit: bit + 1,
                        shift: shift | u8::from(high).wrapping_shl(u32::from(bit - 1)),
                    }
                } else if high {
                    if !RX.push(shift) {
                        let _ = RX_DROPPED.fetch_add(1, Ordering::Relaxed);
                    }
                    Mode::Listen
                } else {
                    let _ = FRAMING_ERRORS.fetch_add(1, Ordering::Relaxed);
                    Mode::Break
                }
            }
            Mode::Break => {
                if self.level() {
                    Mode::Listen
                } else {
                    Mode::Break
                }
            }
            Mode::Tx { wait, bit, frame } if wait > 1 => Mode::Tx {
                wait: wait - 1,
                bit,
                frame,
            },
            Mode::Tx { bit, frame, .. } => {
                if bit < 9 {
                    self.drive(frame.wrapping_shr(u32::from(bit)) & 1 != 0);
                    Mode::Tx {
                        wait: T,
                        bit: bit + 1,
                        frame,
                    }
                } else if let Some(b) = TX.pop() {
                    self.drive(false);
                    Mode::Tx {
                        wait: T,
                        bit: 0,
                        frame: u16::from(b) | 0x100,
                    }
                } else {
                    self.output(false);
                    SENDING.store(false, Ordering::Relaxed);
                    Mode::Listen
                }
            }
        };
    }
}

/// The line state: written by [`start`] while the tick is stopped, then
/// only by [`on_tick`] (an interrupt that cannot re-enter itself).
struct LineCell(UnsafeCell<Line>);
// SAFETY: see the type's documentation - one owner at a time.
unsafe impl Sync for LineCell {}
static LINE: LineCell = LineCell(UnsafeCell::new(Line {
    idr: 0,
    bsrr: 0,
    moder: 0,
    mask: 0,
    moder_mask: 0,
    moder_out: 0,
    mode: Mode::Listen,
}));

/// Starts the link on `pin` (input with pull-up, line idle high) and the
/// tick. A link already running is stopped first.
pub fn start(pin: Pin) {
    stop();
    // Push-pull, very high speed, output data high (so switching to output
    // keeps the line high until a start bit), then input with pull-up.
    pin.output(true);
    pin.input_pull_up();
    let n = u32::from(pin.num());
    // SAFETY: the tick is stopped (`stop` above), so nothing else uses LINE.
    unsafe {
        *LINE.0.get() = Line {
            idr: pin.port_register(IDR),
            bsrr: pin.port_register(BSRR),
            moder: pin.port_register(MODER),
            mask: 1 << n,
            moder_mask: 3 << (2 * n),
            moder_out: 1 << (2 * n),
            mode: Mode::Listen,
        };
    }
    TX.clear();
    RX.clear();
    SENDING.store(false, Ordering::Relaxed);
    #[cfg(feature = "stm32f4")]
    pac::RCC.apb1enr().modify(|w| w.set_tim7en(true));
    // SAFETY: TIM7's RCC enable register and bit (MCU table), set once
    // before the timer is programmed.
    #[cfg(feature = "stm32h7")]
    unsafe {
        crate::periph::set_bit(TIM7.enable, u32::from(TIM7.bit));
    }
    let t = pac::TIM7;
    t.cr1().modify(|w| w.set_cen(false));
    t.psc().write_value(0);
    t.arr().write(|w| w.set_arr(ARR));
    t.cnt().write(|w| w.set_cnt(0));
    t.sr().modify(|w| w.set_uif(false));
    t.dier().modify(|w| w.set_uie(true));
    ACTIVE.store(true, Ordering::Release);
    // SAFETY: the NVIC is configured here only; the handler is ready.
    unsafe {
        let mut cp = cortex_m::Peripherals::steal();
        cp.NVIC.set_priority(pac::Interrupt::TIM7, PRIORITY);
        cortex_m::peripheral::NVIC::unpend(pac::Interrupt::TIM7);
        cortex_m::peripheral::NVIC::unmask(pac::Interrupt::TIM7);
    }
    t.cr1().modify(|w| w.set_cen(true));
}

/// Stops the tick. The pin is left as input with pull-up (released); a
/// byte being sent is cut.
pub fn stop() {
    let t = pac::TIM7;
    if ACTIVE.swap(false, Ordering::AcqRel) {
        t.cr1().modify(|w| w.set_cen(false));
        t.dier().modify(|w| w.set_uie(false));
        cortex_m::peripheral::NVIC::mask(pac::Interrupt::TIM7);
        cortex_m::peripheral::NVIC::unpend(pac::Interrupt::TIM7);
        // SAFETY: the tick is stopped and masked: nothing else uses LINE.
        let l = unsafe { &mut *LINE.0.get() };
        l.output(false);
        l.mode = Mode::Listen;
    }
    SENDING.store(false, Ordering::Relaxed);
}

/// Queues bytes to send; returns how many fit (the queue holds 32).
pub fn write(bytes: &[u8]) -> usize {
    let mut n = 0;
    for &b in bytes {
        if !TX.push(b) {
            break;
        }
        n += 1;
    }
    if n > 0 {
        SENDING.store(true, Ordering::Relaxed);
    }
    n
}

/// The next received byte.
pub fn read() -> Option<u8> {
    RX.pop()
}

/// Whether bytes are still queued or on the wire.
pub fn sending() -> bool {
    !TX.is_empty() || SENDING.load(Ordering::Relaxed)
}

/// The tick; call it from the `TIM7` interrupt.
pub fn on_tick() {
    let t0 = cycles();
    pac::TIM7.sr().modify(|w| w.set_uif(false));
    if ACTIVE.load(Ordering::Relaxed) {
        // SAFETY: only this handler uses LINE while the tick runs.
        let l = unsafe { &mut *LINE.0.get() };
        l.tick();
    }
    let _ = TICK_MAX_CYCLES.fetch_max(cycles().wrapping_sub(t0), Ordering::Relaxed);
}

#[inline(always)]
fn cycles() -> u32 {
    // SAFETY: a read of DWT CYCCNT, which is always mapped.
    unsafe { read_volatile(DWT_CYCCNT as *const u32) }
}
