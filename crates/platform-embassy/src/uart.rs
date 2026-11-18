// SPDX-License-Identifier: GPL-3.0-or-later
//! Register-level USART for the STM32F4, configured from the board image
//! (instance, TX/RX pins and their alternate function).
//!
//! Receive: by **DMA** into a circular buffer ([`DmaRx`]); an I/O task
//! reads what the DMA has written. The USART has a one-byte buffer and at
//! 420 kbaud a byte arrives every 24 us, while the control interrupt runs
//! for up to ~750 us and the DShot frame masks interrupts for ~27 us: an
//! interrupt-driven receiver lost bytes on the bench. DMA is not delayed
//! by either. Transmit: blocking, for short frames from an I/O task.

use core::ptr::{read_volatile, write_volatile};

use oxi_board::image::{NONE, Uart as ImageUart};

use crate::gpio::Pin;

const SR: usize = 0x00;
const DR: usize = 0x04;
const BRR: usize = 0x08;
const CR1: usize = 0x0C;
const SR_TXE: u32 = 1 << 7;
const SR_TC: u32 = 1 << 6;
const CR1_RE: u32 = 1 << 2;
const CR1_TE: u32 = 1 << 3;
const CR1_UE: u32 = 1 << 13;
const CR2: usize = 0x10;
const CR2_STOP_2: u32 = 0b10 << 12;
const CR3: usize = 0x14;
const CR3_HDSEL: u32 = 1 << 3;
const CR3_DMAR: u32 = 1 << 6;
const RCC_AHB1ENR: *mut u32 = 0x4002_3830 as *mut u32;
const DMA_CR_EN: u32 = 1 << 0;
const DMA_CR_CIRC: u32 = 1 << 8;
const DMA_CR_MINC: u32 = 1 << 10;
const RCC_APB1ENR: *mut u32 = 0x4002_3840 as *mut u32;
const RCC_APB2ENR: *mut u32 = 0x4002_3844 as *mut u32;
/// Peripheral clocks with a 168 MHz system clock.
const PCLK1_HZ: u32 = 42_000_000;
const PCLK2_HZ: u32 = 84_000_000;
/// Margin on one byte's time before a transmitter counts as stuck.
const TX_SPIN_MARGIN: u32 = 2;
/// Spins added on top (register write latency, slow first byte).
const TX_SPIN_FLOOR: u32 = 1_000;

/// Line options beyond 8N1.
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
    /// Not USART1/2/3/6 or UART4/5.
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
                4 => {
                    write_volatile(RCC_APB1ENR, read_volatile(RCC_APB1ENR) | (1 << 19));
                    (0x4000_4C00, PCLK1_HZ)
                }
                5 => {
                    write_volatile(RCC_APB1ENR, read_volatile(RCC_APB1ENR) | (1 << 20));
                    (0x4000_5000, PCLK1_HZ)
                }
                6 => {
                    write_volatile(RCC_APB2ENR, read_volatile(RCC_APB2ENR) | (1 << 5));
                    (0x4001_1400, PCLK2_HZ)
                }
                _ => return Err(UartError::BadInstance),
            }
        };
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
        let s = Self { base };
        s.wr(CR1, 0);
        s.wr(CR2, if opt.two_stop_bits { CR2_STOP_2 } else { 0 });
        s.wr(CR3, if opt.half_duplex { CR3_HDSEL } else { 0 });
        // Oversampling by 16: BRR = clock / baud (mantissa and fraction).
        s.wr(BRR, (clk + baud / 2) / baud.max(1));
        s.wr(CR1, CR1_UE | CR1_TE | CR1_RE);
        Ok(s)
    }

    /// Starts circular DMA reception into `buf` (STM32F405 request map:
    /// USART1 DMA2 S2 ch4, USART2 DMA1 S5 ch4, USART3 DMA1 S1 ch4, UART4
    /// DMA1 S2 ch4, UART5 DMA1 S0 ch4, USART6 DMA2 S1 ch5). `buf` must be in
    /// SRAM (not CCM), at most 65535 bytes.
    pub fn start_rx_dma(&self, buf: &'static mut [u8]) -> Option<DmaRx> {
        let (dma, stream, ch, en_bit) = match self.base {
            0x4001_1000 => (0x4002_6400, 2, 4, 22),
            0x4000_4400 => (0x4002_6000, 5, 4, 21),
            0x4000_4800 => (0x4002_6000, 1, 4, 21),
            // UART4 DMA1 S2 ch4, UART5 DMA1 S0 ch4. The driver uses no
            // UART interrupt, so the firmware's use of the UART4 vector for
            // its I/O executor does not collide with UART4 as a port.
            0x4000_4C00 => (0x4002_6000, 2, 4, 21),
            0x4000_5000 => (0x4002_6000, 0, 4, 21),
            0x4001_1400 => (0x4002_6400, 1, 5, 22),
            _ => return None,
        };
        let len = u32::try_from(buf.len())
            .ok()
            .filter(|&n| n > 0 && n <= 0xFFFF)?;
        let s = dma + 0x10 + 0x18 * stream;
        // SAFETY: the DMA controller's clock bit and this stream's
        // registers, configured while the stream is disabled; the buffer
        // is 'static and handed to the DMA for good.
        unsafe {
            write_volatile(RCC_AHB1ENR, read_volatile(RCC_AHB1ENR) | (1 << en_bit));
            write_volatile(s as *mut u32, 0);
            while read_volatile(s as *const u32) & DMA_CR_EN != 0 {}
            write_volatile((s + 0x08) as *mut u32, (self.base + DR) as u32);
            write_volatile((s + 0x0C) as *mut u32, buf.as_mut_ptr() as u32);
            write_volatile((s + 0x04) as *mut u32, len);
            write_volatile((s + 0x14) as *mut u32, 0); // direct mode
            write_volatile(s as *mut u32, (ch << 25) | DMA_CR_MINC | DMA_CR_CIRC);
            write_volatile(
                s as *mut u32,
                (ch << 25) | DMA_CR_MINC | DMA_CR_CIRC | DMA_CR_EN,
            );
        }
        self.wr(CR3, self.rd(CR3) | CR3_DMAR);
        Some(DmaRx {
            stream: s,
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
        // SAFETY: a register of the USART chosen in `init`.
        unsafe { read_volatile((self.base + off) as *const u32) }
    }

    fn wr(&self, off: usize, v: u32) {
        // SAFETY: as in `rd`.
        unsafe { write_volatile((self.base + off) as *mut u32, v) }
    }

    /// Spins on `SR` that always outlast one byte at the configured baud
    /// rate and frame. `BRR` is peripheral clocks per bit (oversampling by
    /// 16), a frame is start + 8 data + 1 or 2 stop bits, and one spin
    /// reads a peripheral register, which takes at least one peripheral
    /// clock: so `bits * BRR` spins are at least one byte time, whatever
    /// the CPU and bus speed. Twice that plus a floor is the bound (4800
    /// baud 8N2 on APB1: 2.29 ms a byte, about 190 000 spins).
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

    /// Changes the baud rate (a GNSS receiver is searched at several).
    /// Call it with nothing queued ([`Self::tx_idle`]); a byte arriving
    /// during the change may be lost, which a stream protocol survives.
    pub fn set_baud(&self, baud: u32) {
        let clk = match self.base {
            0x4001_1000 | 0x4001_1400 => PCLK2_HZ,
            _ => PCLK1_HZ,
        };
        let cr1 = self.rd(CR1);
        self.wr(CR1, cr1 & !CR1_UE);
        self.wr(BRR, (clk + baud / 2) / baud.max(1));
        self.wr(CR1, cr1 | CR1_UE);
    }

    /// Whether the last queued byte has left the pin.
    #[must_use]
    pub fn tx_idle(&self) -> bool {
        self.rd(SR) & SR_TC != 0
    }

    /// Queues bytes while the transmitter has room, without waiting;
    /// returns how many were taken (at most two at a time: the data
    /// register and the shift register). For long messages at a low baud
    /// rate from a task that must not block its executor.
    pub fn try_write(&self, bytes: &[u8]) -> usize {
        let mut n = 0;
        for &b in bytes {
            if self.rd(SR) & SR_TXE == 0 {
                break;
            }
            self.wr(DR, u32::from(b));
            n += 1;
        }
        n
    }

    /// Sends `bytes`, waiting for room; gives up on a stuck transmitter.
    pub fn write(&self, bytes: &[u8]) {
        let limit = self.tx_spin_limit();
        for &b in bytes {
            let mut spins = 0;
            while self.rd(SR) & SR_TXE == 0 {
                spins += 1;
                if spins > limit {
                    return;
                }
            }
            self.wr(DR, u32::from(b));
        }
    }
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
        let left = unsafe { read_volatile((self.stream + 0x04) as *const u32) } as usize;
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
