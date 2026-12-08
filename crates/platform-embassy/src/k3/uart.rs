// SPDX-License-Identifier: BSD-3-Clause
//! UART of the K3 family (ADR-0059): embassy-k3's interrupt-driven UART
//! with the STM32 `uart` module's surface.
//!
//! [`Uart::init`] starts the board image's UART (its pads muxed, 8N1 at the
//! rate asked for) and gives a copyable handle, as on the STM32. The
//! driver itself is held in [`UARTS`], one slot per UART of the MCU table
//! (`uart0`..`uart6`), and lent to each call. embassy-k3 receives by
//! interrupt into its own ring buffer; [`DmaRx`] reads that ring, so the
//! callers' receive loop is the STM32's.
//!
//! Gaps against the STM32 surface, from embassy-k3 rev e717a99 (reported,
//! not worked around here): the UART has no non-blocking write and no
//! "transmitter idle" query, so [`Uart::try_write`] and [`Uart::tx_idle`]
//! wait for FIFO room and for the FIFO to drain; the pad controller has no
//! pull-down and the UART no half-duplex mode, so [`Uart::init_with`]
//! refuses those options.

use embassy_k3::peripherals::{UART0, UART1, UART2, UART3, UART4, UART5, UART6};
use embassy_k3::uart::{Config, StopBits};
use oxi_board::image::{NONE, Uart as ImageUart};

use crate::gpio::{Dir, Pin};
use crate::slot::Slot;

/// The UARTs of the MCU table (`uart0`..`uart6`).
const INSTANCES: usize = 7;

/// The started UARTs, by the table's number.
static UARTS: [Slot<embassy_k3::uart::Uart<'static>>; INSTANCES] =
    [const { Slot::new() }; INSTANCES];

/// Line options beyond 8N1.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Options {
    /// One wire on the TX pin for both directions (SmartAudio): not on
    /// this family.
    pub half_duplex: bool,
    /// Two stop bits.
    pub two_stop_bits: bool,
    /// Pull the line down: not on this family's pad controller.
    pub pull_down: bool,
}

/// Why the UART could not be set up.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum UartError {
    /// Not a UART of the MCU table, or one that could not be powered or
    /// make the rate.
    BadInstance,
    /// A pin code is not a pin.
    MissingPin,
    /// A line option this family does not have (see the module notes).
    Unsupported,
}

/// A started UART (its number in the MCU table).
#[derive(Clone, Copy)]
pub struct Uart {
    instance: u8,
}

impl Uart {
    /// Powers the UART, muxes its pads, 8N1 at `baud`; received bytes are
    /// read with [`Self::start_rx_dma`].
    ///
    /// # Errors
    /// Unknown instance, an invalid pin, or a rate the UART cannot make.
    pub fn init(u: &ImageUart, baud: u32) -> Result<Self, UartError> {
        Self::init_with(u, baud, Options::default())
    }

    /// As [`Self::init`] with line [`Options`].
    ///
    /// # Errors
    /// As [`Self::init`]; [`UartError::Unsupported`] for half duplex or the
    /// pull-down.
    pub fn init_with(u: &ImageUart, baud: u32, opt: Options) -> Result<Self, UartError> {
        if opt.half_duplex || opt.pull_down {
            return Err(UartError::Unsupported);
        }
        let slot = UARTS
            .get(usize::from(u.instance))
            .ok_or(UartError::BadInstance)?;
        let pins = [(u.tx, Dir::Output), (u.rx, Dir::InputPullUp)];
        for (p, _) in &pins {
            if p.pin != NONE {
                Pin::from_code(p.pin).ok_or(UartError::MissingPin)?;
            }
        }
        let mut config = Config::default();
        config.baudrate = baud;
        if opt.two_stop_bits {
            config.stop_bits = StopBits::Two;
        }
        // SAFETY: the board image gives each UART to one function (the
        // board lint refuses two), and the firmware does not use
        // embassy-k3's peripheral singletons for UARTs: this is the UART's
        // only owner.
        let uart = unsafe {
            match u.instance {
                0 => embassy_k3::uart::Uart::new(UART0::steal(), config),
                1 => embassy_k3::uart::Uart::new(UART1::steal(), config),
                2 => embassy_k3::uart::Uart::new(UART2::steal(), config),
                3 => embassy_k3::uart::Uart::new(UART3::steal(), config),
                4 => embassy_k3::uart::Uart::new(UART4::steal(), config),
                5 => embassy_k3::uart::Uart::new(UART5::steal(), config),
                _ => embassy_k3::uart::Uart::new(UART6::steal(), config),
            }
        }
        .map_err(|_| UartError::BadInstance)?;
        if !slot.put(uart) {
            return Err(UartError::BadInstance);
        }
        for (p, dir) in pins {
            if let Some(pin) = Pin::from_code(p.pin) {
                pin.alternate(p.af, dir);
            }
        }
        Ok(Self {
            instance: u.instance,
        })
    }

    /// Runs `f` on the driver; `None` while another context holds it.
    fn with<R>(self, f: impl FnOnce(&mut embassy_k3::uart::Uart<'static>) -> R) -> Option<R> {
        UARTS.get(usize::from(self.instance))?.with(f)
    }

    /// Reads the received bytes through `buf` (any length; the bytes are
    /// already in embassy-k3's ring, `buf` only stages them).
    #[must_use]
    pub fn start_rx_dma(&self, buf: &'static mut [u8]) -> Option<DmaRx> {
        if buf.is_empty() {
            return None;
        }
        Some(DmaRx {
            uart: *self,
            buf,
            read: 0,
            filled: 0,
            received: 0,
        })
    }

    /// Changes the baud rate (a GNSS receiver is searched at several),
    /// after the queued bytes have left; a rate the UART cannot make keeps
    /// the old one.
    pub fn set_baud(&self, baud: u32) {
        let _ = self.with(|u| {
            u.blocking_flush();
            u.set_baudrate(baud)
        });
    }

    /// Whether the last queued byte has left: waits for the FIFO to drain
    /// (see the module notes), so it is true once it returns, unless
    /// another context holds the UART.
    #[must_use]
    pub fn tx_idle(&self) -> bool {
        self.with(|u| u.blocking_flush()).is_some()
    }

    /// Queues `bytes`, waiting for FIFO room (see the module notes);
    /// returns how many were taken (none while another context holds the
    /// UART).
    pub fn try_write(&self, bytes: &[u8]) -> usize {
        self.with(|u| u.blocking_write(bytes))
            .map_or(0, |()| bytes.len())
    }

    /// Writes `bytes` and waits until they have left.
    pub fn write(&self, bytes: &[u8]) {
        let _ = self.with(|u| {
            u.blocking_write(bytes);
            u.blocking_flush();
        });
    }
}

/// Reception: the bytes embassy-k3's interrupt has put in its ring, read
/// through a staging buffer. If the reader falls a whole ring behind, the
/// driver drops new bytes (its overrun count); streaming protocols
/// resynchronise on their next frame.
pub struct DmaRx {
    uart: Uart,
    buf: &'static mut [u8],
    read: usize,
    filled: usize,
    received: u32,
}

impl DmaRx {
    /// Next received byte.
    pub fn pop(&mut self) -> Option<u8> {
        if self.read == self.filled {
            let buf = &mut *self.buf;
            self.filled = self.uart.with(|u| u.try_read(buf)).unwrap_or(0);
            self.read = 0;
        }
        if self.read < self.filled {
            let b = self.buf.get(self.read).copied();
            self.read += 1;
            self.received = self.received.wrapping_add(1);
            b
        } else {
            None
        }
    }

    /// Bytes read since start.
    #[must_use]
    pub const fn received(&self) -> u32 {
        self.received
    }
}
