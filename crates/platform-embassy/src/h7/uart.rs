// SPDX-License-Identifier: BSD-3-Clause
//! STM32H7 USART/UART (v4 IP, ADR-0033 BC7d), register level, the same
//! public surface as the F4 module. Instances, clock enables and kernel
//! clocks come from the MCU table (`[periph.usartN]`, `[periph.uartN]`);
//! pins from the board image. Transmit is polled; receive is circular DMA
//! through the DMAMUX on the stream and request the board image gives the
//! UART (schema S1, `BoardSetup::uart_rx_dma`). The FIFO stays off, so
//! one byte at a time, as on the F4. No UART interrupt is used.

use core::ptr::read_volatile;

use oxi_board::image::{NONE, Uart as ImageUart};

use crate::family;
use crate::gpio::Pin;
use crate::periph::{self, rd, wr};

const CR1: usize = 0x00;
const CR2: usize = 0x04;
const CR3: usize = 0x08;
const BRR: usize = 0x0C;
const ISR: usize = 0x1C;
const ICR: usize = 0x20;
const RDR: usize = 0x24;
const TDR: usize = 0x28;
const CR1_UE: u32 = 1 << 0;
const CR1_RE: u32 = 1 << 2;
const CR1_TE: u32 = 1 << 3;
const CR2_STOP_2: u32 = 0b10 << 12;
const CR3_HDSEL: u32 = 1 << 3;
const CR3_DMAR: u32 = 1 << 6;
/// Overrun disable: a byte that arrives while RDR is still full replaces
/// it and sets no ORE (RM0433 USART CR3 bit 12, written while UE = 0).
/// Reception is circular DMA, which has no use for the old byte, and an
/// ORE left set from before the DMA started (bytes between `init` and
/// `start_rx_dma`) would never be cleared: nothing services the USART.
const CR3_OVRDIS: u32 = 1 << 12;
const ISR_TC: u32 = 1 << 6;
const ISR_TXE: u32 = 1 << 7;
/// Overrun, noise, framing, parity: cleared so reception never stalls.
const ICR_ERRORS: u32 = 0b1111;
/// Margin on one byte's time before a transmitter counts as stuck.
const TX_SPIN_MARGIN: u32 = 2;
/// Spins added on top (register write latency, slow first byte).
const TX_SPIN_FLOOR: u32 = 1_000;

/// Line options beyond 8N1 (as the F4 module).
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Options {
    /// One wire on the TX pin for both directions (SmartAudio).
    pub half_duplex: bool,
    /// Two stop bits.
    pub two_stop_bits: bool,
    /// Pull the line down (SmartAudio transmitters expect it).
    pub pull_down: bool,
}

/// Why the USART could not be set up.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum UartError {
    /// An instance the MCU table does not list.
    BadInstance,
    /// A pin code is not a pin.
    MissingPin,
}

/// An initialised USART (its register block address).
#[derive(Clone, Copy)]
pub struct Uart {
    base: usize,
}

/// The table entry of the USART at `base`.
fn by_base(base: usize) -> Option<(u8, family::Instance)> {
    (0u8..)
        .zip(family::USART.iter())
        .find_map(|(n, i)| i.filter(|i| i.base == base).map(|i| (n, i)))
}

impl Uart {
    /// Clock on, pins to their alternate function, 8N1 at `baud`; no
    /// interrupts (receive with [`Self::start_rx_dma`]).
    ///
    /// # Errors
    /// Unknown instance or an invalid pin.
    pub fn init(u: &ImageUart, baud: u32) -> Result<Self, UartError> {
        Self::init_with(u, baud, Options::default())
    }

    /// As [`Self::init`] with line [`Options`]. In half-duplex only the TX
    /// pin is configured.
    ///
    /// # Errors
    /// Unknown instance or an invalid pin.
    pub fn init_with(u: &ImageUart, baud: u32, opt: Options) -> Result<Self, UartError> {
        let inst = periph::instance(&family::USART, u.instance).ok_or(UartError::BadInstance)?;
        periph::enable(&inst);
        let pins: &[_] = if opt.half_duplex {
            &[u.tx]
        } else {
            &[u.tx, u.rx]
        };
        for p in pins {
            if p.pin == NONE {
                continue;
            }
            let pin = Pin::from_code(p.pin).ok_or(UartError::MissingPin)?;
            if opt.pull_down {
                pin.alternate_pull_down(p.af);
            } else {
                pin.alternate(p.af);
            }
        }
        let s = Self { base: inst.base };
        s.wr(CR1, 0);
        s.wr(CR2, if opt.two_stop_bits { CR2_STOP_2 } else { 0 });
        let hdsel = if opt.half_duplex { CR3_HDSEL } else { 0 };
        s.wr(CR3, hdsel | CR3_OVRDIS);
        s.wr(BRR, brr(inst.clock_hz, baud));
        s.wr(ICR, ICR_ERRORS);
        s.wr(CR1, CR1_UE | CR1_TE | CR1_RE);
        Ok(s)
    }

    /// Starts circular DMA reception into `buf` on the stream and request
    /// the board image gives this UART (none: `None`). At most 65535
    /// bytes; `buf` must be in a region the DMA reaches (the table's
    /// `[link] ram`).
    pub fn start_rx_dma(&self, buf: &'static mut [u8]) -> Option<DmaRx> {
        let (number, _) = by_base(self.base)?;
        let image = crate::board::load().ok()?;
        let setup = crate::board::setup();
        let dma = setup.uart_rx_dma.iter().flatten().find_map(|r| {
            image
                .uarts
                .get(usize::from(r.uart))
                .copied()
                .flatten()
                .filter(|u| u.instance == number)
                .map(|_| r.dma)
        })?;
        let len = u32::try_from(buf.len())
            .ok()
            .filter(|&n| n > 0 && n <= 0xFFFF)?;
        // SAFETY: RDR of this USART; the buffer is 'static and handed to
        // the DMA for good; the stream is this UART's in the board image
        // (the solver gives every UART its own).
        let stream = unsafe {
            crate::dma::start_circular_rx(
                dma.controller,
                dma.stream,
                dma.channel,
                self.base + RDR,
                buf.as_mut_ptr(),
                len,
            )
        }?;
        // Noise, framing or parity flags of bytes before the DMA ran.
        self.wr(ICR, ICR_ERRORS);
        self.wr(CR3, self.rd(CR3) | CR3_DMAR);
        Some(DmaRx {
            stream,
            buf: buf.as_ptr(),
            len: len as usize,
            read: 0,
            received: 0,
        })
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
        // SAFETY: a register of the USART chosen in `init` (MCU table).
        unsafe { rd(self.base + off) }
    }

    fn wr(&self, off: usize, v: u32) {
        // SAFETY: as in `rd`.
        unsafe { wr(self.base + off, v) }
    }

    fn tx_spin_limit(&self) -> u32 {
        let bits = if self.rd(CR2) & CR2_STOP_2 != 0 {
            11
        } else {
            10
        };
        let brr = self.rd(BRR) & 0xFFFF;
        (bits * brr)
            .saturating_mul(TX_SPIN_MARGIN)
            .saturating_add(TX_SPIN_FLOOR)
    }

    /// Changes the bit rate (the USART pauses for the write).
    pub fn set_baud(&self, baud: u32) {
        let Some((_, inst)) = by_base(self.base) else {
            return;
        };
        let cr1 = self.rd(CR1);
        self.wr(CR1, cr1 & !CR1_UE);
        self.wr(BRR, brr(inst.clock_hz, baud));
        self.wr(CR1, cr1 | CR1_UE);
    }

    /// The last byte has left the shift register.
    #[must_use]
    pub fn tx_idle(&self) -> bool {
        self.rd(ISR) & ISR_TC != 0
    }

    /// Queues what fits without waiting; returns the bytes taken.
    pub fn try_write(&self, bytes: &[u8]) -> usize {
        let mut n = 0;
        for &b in bytes {
            if self.rd(ISR) & ISR_TXE == 0 {
                break;
            }
            self.wr(TDR, u32::from(b));
            n += 1;
        }
        n
    }

    /// Blocking write with a per-byte give-up (a stuck transmitter).
    pub fn write(&self, bytes: &[u8]) {
        let limit = self.tx_spin_limit();
        for &b in bytes {
            let mut spins = 0;
            while self.rd(ISR) & ISR_TXE == 0 {
                spins += 1;
                if spins > limit {
                    return;
                }
            }
            self.wr(TDR, u32::from(b));
        }
    }
}

/// Oversampling by 16: BRR = kernel clock / baud, rounded.
const fn brr(clock_hz: u32, baud: u32) -> u32 {
    let b = if baud == 0 { 1 } else { baud };
    (clock_hz + b / 2) / b
}

/// Circular DMA reception: the DMA writes, [`DmaRx::pop`] reads behind it.
/// If the reader falls a whole buffer behind, old bytes are overwritten;
/// streaming protocols resynchronise on their next frame.
pub struct DmaRx {
    stream: usize,
    buf: *const u8,
    len: usize,
    read: usize,
    received: u32,
}

// SAFETY: owned by one task; the pointer is the 'static DMA buffer.
unsafe impl Send for DmaRx {}

impl DmaRx {
    fn write_pos(&self) -> usize {
        // SAFETY: NDTR of this stream (bytes left until the wrap).
        let left = unsafe { rd(self.stream + 0x04) } as usize;
        (self.len - left.min(self.len)) % self.len
    }

    /// Next received byte.
    pub fn pop(&mut self) -> Option<u8> {
        if self.read == self.write_pos() {
            return None;
        }
        // SAFETY: an index inside the DMA buffer; the DMA wrote it already.
        let b = unsafe { read_volatile(self.buf.add(self.read)) };
        self.read = (self.read + 1) % self.len;
        self.received = self.received.wrapping_add(1);
        Some(b)
    }

    /// Bytes read since start.
    #[must_use]
    pub const fn received(&self) -> u32 {
        self.received
    }
}
