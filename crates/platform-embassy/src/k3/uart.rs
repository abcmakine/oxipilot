// SPDX-License-Identifier: BSD-3-Clause
//! UART of the K3 family (ADR-0059): embassy-k3's interrupt-driven UART
//! behind the `oxi-hal` serial surface.
//!
//! ADR-0059 Decision 4: the types of the embassy-k3 API are its own
//! (embedded-io 0.7); `oxi-hal` stays on embedded-io 0.6. This file is the
//! adapter between the two: [`Uart`] implements `oxi_hal::serial`'s `Read`,
//! `Write` and `SerialConfig` with the UART's inherent methods, so nothing
//! of embedded-io 0.7 crosses into the firmware.
//!
//! Stage K1 has the adapter. RC (CRSF) on a UART is stage K4.

use embassy_k3::Peri;
use embassy_k3::uart::{Config, Error, Instance};
use oxi_hal::error::ErrorKind;
use oxi_hal::serial::{ErrorType, Read, SerialConfig, Write};

/// A UART as an `oxi-hal` serial port.
pub struct Uart {
    uart: embassy_k3::uart::Uart<'static>,
    baud: u32,
}

/// What a UART operation can fail with.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct UartError(pub Error);

impl oxi_hal::error::Error for UartError {
    fn kind(&self) -> ErrorKind {
        match self.0 {
            Error::Timeout => ErrorKind::Timeout,
            Error::BadBaudrate => ErrorKind::Unsupported,
            Error::Power(_) => ErrorKind::Hardware,
        }
    }
}

impl embedded_io::Error for UartError {
    fn kind(&self) -> embedded_io::ErrorKind {
        embedded_io::ErrorKind::Other
    }
}

impl Uart {
    /// Powers UART `peri` and starts it as `config` says (rate, parity,
    /// stop bits; receive into embassy-k3's ring buffer by interrupt).
    ///
    /// # Errors
    /// The UART could not be powered, or the rate is not within 3 %.
    pub fn new<T: Instance>(peri: Peri<'static, T>, config: Config) -> Result<Self, UartError> {
        let baud = config.baudrate;
        let uart = embassy_k3::uart::Uart::new(peri, config).map_err(UartError)?;
        Ok(Self { uart, baud })
    }
}

impl ErrorType for Uart {
    type Error = UartError;
}

impl Read for Uart {
    /// The bytes received so far; does not wait (the RC and GNSS parsers
    /// poll on the I/O path).
    fn read(&mut self, buf: &mut [u8]) -> Result<usize, UartError> {
        Ok(self.uart.try_read(buf))
    }
}

impl Write for Uart {
    fn write(&mut self, buf: &[u8]) -> Result<usize, UartError> {
        self.uart.blocking_write(buf);
        Ok(buf.len())
    }

    fn flush(&mut self) -> Result<(), UartError> {
        self.uart.blocking_flush();
        Ok(())
    }
}

impl SerialConfig for Uart {
    type ConfigError = ErrorKind;

    /// embassy-k3 sets the rate when the UART is created and has no call to
    /// change it: the same rate is accepted, another is `Unsupported`
    /// (todo(K4): a rate change in embassy-k3, asked of its session).
    fn set_baud(&mut self, baud: u32) -> Result<(), ErrorKind> {
        if baud == self.baud {
            Ok(())
        } else {
            Err(ErrorKind::Unsupported)
        }
    }

    fn baud(&self) -> u32 {
        self.baud
    }
}
