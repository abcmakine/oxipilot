// SPDX-License-Identifier: BSD-3-Clause
//! Blocking SPI master at register level, configured from the board image.
//!
//! Implements `embedded-hal`'s `SpiDevice` (one chip select per device), so
//! the generic drivers in `oxi-drivers` run on it unchanged. Mode 3
//! (CPOL 1, CPHA 1) at APB/8: 10.5 MHz on SPI1 (APB2 84 MHz) and 5.25 MHz
//! on SPI2/3 (APB1 42 MHz), inside every Tier 0 IMU's limit.
//! [`SpiBus::init_max_hz`] sets up a bus for a chip with a lower limit
//! (the OSD's 10 MHz, from the board image): the fastest divider at or
//! under it. A bus is set up once, for its devices together.
//!
//! Every flag wait is bounded (`oxi_board::bringup::spin_until`, as in the
//! H7 module): a flag that never comes (a stopped clock, a dead bus) ends
//! the transfer in [`SpiTimeout`], which the sensor drivers report as a
//! failed read, instead of stalling the loop interrupt that reads the IMU.
//! A transaction stops at its first timed-out byte and still releases the
//! chip select.

use embassy_stm32::pac;
use embassy_stm32::pac::spi::vals::{Br, Cpha, Cpol, Mstr};
use oxi_board::bringup::spin_until;
use oxi_board::image::{Bus, BusKind};
use oxi_hal::spi::{Error, ErrorKind, ErrorType, Operation, SpiDevice};

use crate::gpio::Pin;

/// SPI1's clock source (APB2 at the firmware's 168 MHz setup).
const APB2_HZ: u32 = 84_000_000;
/// SPI2/3's clock source (APB1).
const APB1_HZ: u32 = 42_000_000;
/// Polls of a flag before a byte counts as lost. One byte at the slowest
/// divider (256) is 2048 APB cycles, at most 8192 CPU cycles on SPI2/3;
/// one poll takes several CPU cycles (a peripheral read), so this is
/// several byte times even at the slowest divider and well under a
/// millisecond.
const SPIN_LIMIT: u32 = 20_000;

/// A flag of the bus never came within [`SPIN_LIMIT`] polls.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct SpiTimeout;

impl Error for SpiTimeout {
    fn kind(&self) -> ErrorKind {
        ErrorKind::Other
    }
}

/// Why a bus could not be set up.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum BusError {
    /// Not an SPI bus, or an instance this MCU does not have.
    BadInstance,
    /// A pin of the bus is missing in the image.
    MissingPin,
}

/// An SPI peripheral with its pins configured.
#[derive(Clone, Copy)]
pub struct SpiBus {
    regs: pac::spi::Spi,
}

impl SpiBus {
    /// Enables and configures the bus described by the image.
    ///
    /// # Errors
    /// See [`BusError`].
    pub fn init(bus: &Bus) -> Result<Self, BusError> {
        Self::init_div(bus, Br::DIV8)
    }

    /// Like [`init`](Self::init), with the fastest clock at or under
    /// `max_hz` (at most APB/2, at least APB/256); returns the clock too.
    ///
    /// # Errors
    /// See [`BusError`].
    pub fn init_max_hz(bus: &Bus, max_hz: u32) -> Result<(Self, u32), BusError> {
        let pclk = match bus.instance {
            1 => APB2_HZ,
            _ => APB1_HZ,
        };
        // Divider 2^(k+1); a plain division keeps shifts out of here.
        let (mut k, mut hz) = (0u8, pclk / 2);
        while k < 7 && hz > max_hz {
            k += 1;
            hz /= 2;
        }
        Ok((Self::init_div(bus, Br::from_bits(k))?, hz))
    }

    fn init_div(bus: &Bus, br: Br) -> Result<Self, BusError> {
        if bus.kind != BusKind::Spi {
            return Err(BusError::BadInstance);
        }
        let regs = match bus.instance {
            1 => {
                pac::RCC.apb2enr().modify(|w| w.set_spi1en(true));
                pac::SPI1
            }
            2 => {
                pac::RCC.apb1enr().modify(|w| w.set_spi2en(true));
                pac::SPI2
            }
            3 => {
                pac::RCC.apb1enr().modify(|w| w.set_spi3en(true));
                pac::SPI3
            }
            _ => return Err(BusError::BadInstance),
        };
        for p in &bus.pins {
            let pin = Pin::from_code(p.pin).ok_or(BusError::MissingPin)?;
            pin.alternate(p.af);
        }
        regs.cr1().write(|w| {
            w.set_mstr(Mstr::MASTER);
            w.set_br(br);
            w.set_cpol(Cpol::IDLE_HIGH);
            w.set_cpha(Cpha::SECOND_EDGE);
            w.set_ssm(true);
            w.set_ssi(true);
        });
        regs.cr1().modify(|w| w.set_spe(true));
        Ok(Self { regs })
    }

    fn transfer_byte(&self, b: u8) -> Result<u8, SpiTimeout> {
        if !spin_until(SPIN_LIMIT, || self.regs.sr().read().txe()) {
            return Err(SpiTimeout);
        }
        self.regs.dr().write(|w| w.set_dr(u16::from(b)));
        if !spin_until(SPIN_LIMIT, || self.regs.sr().read().rxne()) {
            return Err(SpiTimeout);
        }
        #[allow(clippy::cast_possible_truncation, reason = "8-bit frames")]
        let v = self.regs.dr().read().dr() as u8;
        Ok(v)
    }

    fn wait_idle(&self) -> Result<(), SpiTimeout> {
        if spin_until(SPIN_LIMIT, || !self.regs.sr().read().bsy()) {
            Ok(())
        } else {
            Err(SpiTimeout)
        }
    }

    /// A device on this bus with chip select `cs` (GPIO, active low).
    #[must_use]
    pub fn device(self, cs: Pin) -> SpiDev {
        cs.output(true);
        SpiDev { bus: self, cs }
    }
}

/// One chip on an [`SpiBus`].
pub struct SpiDev {
    bus: SpiBus,
    cs: Pin,
}

impl ErrorType for SpiDev {
    type Error = SpiTimeout;
}

impl SpiDev {
    fn run(&mut self, ops: &mut [Operation<'_, u8>]) -> Result<(), SpiTimeout> {
        for op in ops {
            match op {
                Operation::Write(w) => {
                    for &b in w.iter() {
                        self.bus.transfer_byte(b)?;
                    }
                }
                Operation::Read(r) => {
                    for b in r.iter_mut() {
                        *b = self.bus.transfer_byte(0)?;
                    }
                }
                Operation::Transfer(r, w) => {
                    for i in 0..r.len().max(w.len()) {
                        let v = self.bus.transfer_byte(w.get(i).copied().unwrap_or(0))?;
                        if let Some(x) = r.get_mut(i) {
                            *x = v;
                        }
                    }
                }
                Operation::TransferInPlace(buf) => {
                    for b in buf.iter_mut() {
                        *b = self.bus.transfer_byte(*b)?;
                    }
                }
                Operation::DelayNs(ns) => {
                    self.bus.wait_idle()?;
                    crate::delay_ns(*ns);
                }
            }
        }
        self.bus.wait_idle()
    }
}

impl SpiDevice for SpiDev {
    fn transaction(&mut self, ops: &mut [Operation<'_, u8>]) -> Result<(), SpiTimeout> {
        self.cs.set(false);
        let r = self.run(ops);
        self.cs.set(true);
        r
    }
}
