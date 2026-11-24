// SPDX-License-Identifier: BSD-3-Clause
//! STM32H7 USART (v4 IP, DMAMUX receive). **BC7d stub** (ADR-0033): the
//! F4 module's public surface, so the firmware type-checks for the H7;
//! no register is touched. Every USART refuses to start
//! ([`UartError::BadInstance`]), so the firmware runs with no serial port.

use oxi_board::image::Uart as ImageUart;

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
    /// No USART driver yet (BC7d), or an instance this MCU does not have.
    BadInstance,
    /// A pin code is not a pin.
    MissingPin,
}

/// An initialised USART (its register block address).
#[derive(Clone, Copy)]
pub struct Uart {
    base: usize,
}

impl Uart {
    /// BC7d stub: always [`UartError::BadInstance`].
    ///
    /// # Errors
    /// Always, until BC7d.
    pub fn init(u: &ImageUart, baud: u32) -> Result<Self, UartError> {
        Self::init_with(u, baud, Options::default())
    }

    /// BC7d stub: always [`UartError::BadInstance`].
    ///
    /// # Errors
    /// Always, until BC7d.
    pub fn init_with(_u: &ImageUart, _baud: u32, _opt: Options) -> Result<Self, UartError> {
        Err(UartError::BadInstance)
    }

    /// BC7d stub: no DMA reception.
    pub fn start_rx_dma(&self, _buf: &'static mut [u8]) -> Option<DmaRx> {
        None
    }

    /// The register block address.
    #[must_use]
    pub const fn base(&self) -> usize {
        self.base
    }

    /// The USART at `base` (from [`Self::base`]).
    #[must_use]
    pub const fn from_base(base: usize) -> Self {
        Self { base }
    }

    /// BC7d stub: does nothing.
    pub fn set_baud(&self, _baud: u32) {}

    /// BC7d stub: always idle.
    #[must_use]
    pub fn tx_idle(&self) -> bool {
        true
    }

    /// BC7d stub: writes nothing.
    #[must_use]
    pub fn try_write(&self, _bytes: &[u8]) -> usize {
        0
    }

    /// BC7d stub: drops the bytes.
    pub fn write(&self, _bytes: &[u8]) {}
}

/// Circular DMA reception (BC7d stub: never created).
pub struct DmaRx {
    received: u32,
}

impl DmaRx {
    /// BC7d stub: nothing received.
    pub fn pop(&mut self) -> Option<u8> {
        None
    }

    /// Bytes read since start.
    #[must_use]
    pub const fn received(&self) -> u32 {
        self.received
    }
}
