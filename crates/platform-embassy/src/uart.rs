// SPDX-License-Identifier: GPL-3.0-or-later
//! Register-level USART for the STM32F4, configured from the board image
//! (instance, TX/RX pins and their alternate function).
//!
//! Receive: the USART interrupt moves each byte (and each idle-line event,
//! the frame boundary of streaming protocols) into a [`Ring`]; an I/O task
//! drains it. Transmit: blocking, for short frames from an I/O task. The
//! interrupt runs below the control loop's priority, so a byte stream can
//! never delay a control step.

use core::cell::UnsafeCell;
use core::ptr::{read_volatile, write_volatile};
use core::sync::atomic::{AtomicU32, AtomicUsize, Ordering};

use oxi_board::image::{NONE, Uart as ImageUart};

use crate::gpio::Pin;

const SR: usize = 0x00;
const DR: usize = 0x04;
const BRR: usize = 0x08;
const CR1: usize = 0x0C;
const SR_ORE: u32 = 1 << 3;
const SR_IDLE: u32 = 1 << 4;
const SR_RXNE: u32 = 1 << 5;
const SR_TXE: u32 = 1 << 7;
const CR1_RE: u32 = 1 << 2;
const CR1_TE: u32 = 1 << 3;
const CR1_IDLEIE: u32 = 1 << 4;
const CR1_RXNEIE: u32 = 1 << 5;
const CR1_UE: u32 = 1 << 13;
const RCC_APB1ENR: *mut u32 = 0x4002_3840 as *mut u32;
const RCC_APB2ENR: *mut u32 = 0x4002_3844 as *mut u32;
/// Peripheral clocks with a 168 MHz system clock.
const PCLK1_HZ: u32 = 42_000_000;
const PCLK2_HZ: u32 = 84_000_000;
/// Spins for one transmitted byte before giving up (~1 ms).
const TX_SPIN: u32 = 40_000;
/// Ring entry for an idle line (not a byte value).
pub const IDLE: u16 = 0x100;

/// Why the USART could not be set up.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum UartError {
    /// Not USART1/2/3/6.
    BadInstance,
    /// A pin code is not a pin.
    MissingPin,
}

/// An initialised USART (just its register block).
#[derive(Clone, Copy)]
pub struct Uart {
    base: usize,
}

impl Uart {
    /// Clock on, pins to their alternate function (RX with pull-up), 8N1 at
    /// `baud`, receive interrupts enabled. The NVIC line is the caller's.
    ///
    /// # Errors
    /// Unknown instance or an invalid pin.
    pub fn init(u: &ImageUart, baud: u32) -> Result<Self, UartError> {
        // SAFETY: RCC enable bits of this USART only.
        let (base, clk) = unsafe {
            match u.instance {
                1 => {
                    write_volatile(RCC_APB2ENR, read_volatile(RCC_APB2ENR) | (1 << 4));
                    (0x4001_1000, PCLK2_HZ)
                }
                2 => {
                    write_volatile(RCC_APB1ENR, read_volatile(RCC_APB1ENR) | (1 << 17));
                    (0x4000_4400, PCLK1_HZ)
                }
                3 => {
                    write_volatile(RCC_APB1ENR, read_volatile(RCC_APB1ENR) | (1 << 18));
                    (0x4000_4800, PCLK1_HZ)
                }
                6 => {
                    write_volatile(RCC_APB2ENR, read_volatile(RCC_APB2ENR) | (1 << 5));
                    (0x4001_1400, PCLK2_HZ)
                }
                _ => return Err(UartError::BadInstance),
            }
        };
        for p in [u.tx, u.rx] {
            if p.pin == NONE {
                continue;
            }
            Pin::from_code(p.pin)
                .ok_or(UartError::MissingPin)?
                .alternate(p.af);
        }
        let s = Self { base };
        s.wr(CR1, 0);
        // Oversampling by 16: BRR = clock / baud (mantissa and fraction).
        s.wr(BRR, (clk + baud / 2) / baud.max(1));
        s.wr(CR1, CR1_UE | CR1_TE | CR1_RE | CR1_RXNEIE | CR1_IDLEIE);
        Ok(s)
    }

    /// The register block address (to find this USART from an interrupt).
    #[must_use]
    pub const fn base(&self) -> usize {
        self.base
    }

    /// The USART at `base` (from [`Self::base`]).
    #[must_use]
    pub const fn from_base(base: usize) -> Self {
        Self { base }
    }

    fn rd(&self, off: usize) -> u32 {
        // SAFETY: a register of the USART chosen in `init`.
        unsafe { read_volatile((self.base + off) as *const u32) }
    }

    fn wr(&self, off: usize, v: u32) {
        // SAFETY: as in `rd`.
        unsafe { write_volatile((self.base + off) as *mut u32, v) }
    }

    /// Interrupt body: moves a received byte or an idle event into `ring`.
    /// Reading SR then DR clears RXNE, ORE and IDLE.
    pub fn on_interrupt<const N: usize>(&self, ring: &Ring<N>) {
        let sr = self.rd(SR);
        if sr & (SR_RXNE | SR_ORE) != 0 {
            let b = self.rd(DR).to_le_bytes()[0];
            ring.push(u16::from(b));
        } else if sr & SR_IDLE != 0 {
            let _ = self.rd(DR);
            ring.push(IDLE);
        }
    }

    /// Sends `bytes`, waiting for room; gives up on a stuck transmitter.
    pub fn write(&self, bytes: &[u8]) {
        for &b in bytes {
            let mut spins = 0;
            while self.rd(SR) & SR_TXE == 0 {
                spins += 1;
                if spins > TX_SPIN {
                    return;
                }
            }
            self.wr(DR, u32::from(b));
        }
    }
}

/// Single-producer (interrupt), single-consumer (task) ring of received
/// bytes and idle events. Full: the newest entry is dropped and counted.
pub struct Ring<const N: usize> {
    buf: UnsafeCell<[u16; N]>,
    head: AtomicUsize,
    tail: AtomicUsize,
    dropped: AtomicU32,
    received: AtomicU32,
}

// SAFETY: one writer (`push`, from one interrupt) and one reader (`pop`,
// from one task); a slot is written before `head` is published (Release)
// and read after `head` is observed (Acquire), and the reader frees it by
// publishing `tail`.
unsafe impl<const N: usize> Sync for Ring<N> {}

impl<const N: usize> Ring<N> {
    /// An empty ring.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            buf: UnsafeCell::new([0; N]),
            head: AtomicUsize::new(0),
            tail: AtomicUsize::new(0),
            dropped: AtomicU32::new(0),
            received: AtomicU32::new(0),
        }
    }

    fn push(&self, v: u16) {
        let h = self.head.load(Ordering::Relaxed);
        let next = (h + 1) % N;
        if next == self.tail.load(Ordering::Acquire) {
            let _ = self.dropped.fetch_add(1, Ordering::Relaxed);
            return;
        }
        // SAFETY: slot `h` is not readable by the consumer until `head`
        // moves past it below.
        unsafe { (*self.buf.get())[h] = v };
        self.head.store(next, Ordering::Release);
        if v != IDLE {
            let _ = self.received.fetch_add(1, Ordering::Relaxed);
        }
    }

    /// Next byte (`0..=255`) or [`IDLE`].
    pub fn pop(&self) -> Option<u16> {
        let t = self.tail.load(Ordering::Relaxed);
        if t == self.head.load(Ordering::Acquire) {
            return None;
        }
        // SAFETY: the producer published slot `t` before moving `head`.
        let v = unsafe { (*self.buf.get())[t] };
        self.tail.store((t + 1) % N, Ordering::Release);
        Some(v)
    }

    /// Bytes received since start.
    pub fn received(&self) -> u32 {
        self.received.load(Ordering::Relaxed)
    }

    /// Entries lost because the ring was full.
    pub fn dropped(&self) -> u32 {
        self.dropped.load(Ordering::Relaxed)
    }
}

impl<const N: usize> Default for Ring<N> {
    fn default() -> Self {
        Self::new()
    }
}
