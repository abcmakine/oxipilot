// SPDX-License-Identifier: BSD-3-Clause
//! STM32H7 SPI master (v4 IP, ADR-0033 BC7d), blocking and polled, the
//! same public surface as the F4 module: mode 3, 8-bit frames, software
//! chip select per device. Instances, clock enables and kernel clocks come
//! from the MCU table (`[periph.spiN]`); pins from the board image. The
//! transfer runs endless (`TSIZE` 0), started once; each byte is one
//! 8-bit write to `TXDR` and one 8-bit read of `RXDR` (a 32-bit access
//! would move four frames). No DMA, no interrupt.
//!
//! Every flag wait is bounded (ADR-0033 BC7f, `oxi_board::bringup::
//! spin_until`): a bus whose kernel clock never runs, or a probe before the
//! watchdog starts, ends in [`SpiTimeout`] instead of a hang. A transaction
//! stops at its first timed-out byte and still releases the chip select.
//! The kernel clocks of the sensor buses run at 100 MHz (MCU table), so the
//! default divider is 16: 6.25 MHz, under the ICM-20948's and ICM-20649's
//! 7 MHz and the ICM-20602's 10 MHz.

use core::ptr::{read_volatile, write_volatile};

use oxi_board::bringup::spin_until;

use oxi_board::image::{Bus, BusKind};
use oxi_hal::spi::{Error, ErrorKind, ErrorType, Operation, SpiDevice};

use crate::family;
use crate::gpio::Pin;
use crate::periph::{self, rd, wr};

const CR1: usize = 0x00;
const CFG1: usize = 0x08;
const CFG2: usize = 0x0C;
const SR: usize = 0x14;
const IFCR: usize = 0x18;
const TXDR: usize = 0x20;
const RXDR: usize = 0x30;
const CR1_SPE: u32 = 1 << 0;
const CR1_CSTART: u32 = 1 << 9;
const CR1_SSI: u32 = 1 << 12;
/// 8-bit frames (`DSIZE` = bits - 1).
const CFG1_DSIZE_8: u32 = 7;
const CFG1_MBR_SHIFT: u32 = 28;
const CFG2_MASTER: u32 = 1 << 22;
const CFG2_CPHA: u32 = 1 << 24;
const CFG2_CPOL: u32 = 1 << 25;
const CFG2_SSM: u32 = 1 << 26;
/// Keep the pins driven while the peripheral is idle.
const CFG2_AFCNTR: u32 = 1 << 31;
/// Every clearable flag of IFCR (bits 3..=11).
const IFCR_ALL: u32 = 0xFF8;
const SR_RXP: u32 = 1 << 0;
const SR_TXP: u32 = 1 << 1;
const SR_TXC: u32 = 1 << 12;
/// The default divider exponent: kernel clock / 16 (the F4's `init`
/// divides a slower clock by 8).
const DEFAULT_MBR: u8 = 3;
/// Polls of a flag before a byte counts as lost. One byte at the slowest
/// divider (256) is 2048 kernel cycles; one poll takes at least one CPU
/// cycle, so this is many byte times even at full speed, and well under a
/// millisecond at any.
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
    /// Not an SPI bus, or an instance the MCU table does not list.
    BadInstance,
    /// A pin of the bus is missing in the image.
    MissingPin,
}

/// An SPI peripheral with its pins configured.
#[derive(Clone, Copy)]
pub struct SpiBus {
    base: usize,
}

impl SpiBus {
    /// Enables and configures the bus described by the image (kernel
    /// clock / 16).
    ///
    /// # Errors
    /// See [`BusError`].
    pub fn init(bus: &Bus) -> Result<Self, BusError> {
        Self::init_mbr(bus, DEFAULT_MBR)
    }

    /// Like [`init`](Self::init), with the fastest clock at or under
    /// `max_hz` (at most kernel / 2, at least kernel / 256); returns the
    /// clock too.
    ///
    /// # Errors
    /// See [`BusError`].
    pub fn init_max_hz(bus: &Bus, max_hz: u32) -> Result<(Self, u32), BusError> {
        let inst = periph::instance(&family::SPI, bus.instance).ok_or(BusError::BadInstance)?;
        let (mut k, mut hz) = (0u8, inst.clock_hz / 2);
        while k < 7 && hz > max_hz {
            k += 1;
            hz /= 2;
        }
        Ok((Self::init_mbr(bus, k)?, hz))
    }

    fn init_mbr(bus: &Bus, mbr: u8) -> Result<Self, BusError> {
        if bus.kind != BusKind::Spi {
            return Err(BusError::BadInstance);
        }
        let inst = periph::instance(&family::SPI, bus.instance).ok_or(BusError::BadInstance)?;
        periph::enable(&inst);
        for p in &bus.pins {
            let pin = Pin::from_code(p.pin).ok_or(BusError::MissingPin)?;
            pin.alternate(p.af);
        }
        let s = Self { base: inst.base };
        // The internal select must read "not selected" before MASTER is
        // set: with SSM and SSI = 0 the peripheral sees itself selected,
        // raises a mode fault and drops MASTER, and every transfer after
        // that times out. So SSI first, and any earlier fault cleared.
        s.wr(CR1, 0);
        s.wr(CR1, CR1_SSI);
        s.wr(CFG1, (u32::from(mbr & 7) << CFG1_MBR_SHIFT) | CFG1_DSIZE_8);
        s.wr(
            CFG2,
            CFG2_AFCNTR | CFG2_SSM | CFG2_CPOL | CFG2_CPHA | CFG2_MASTER,
        );
        s.wr(IFCR, IFCR_ALL);
        s.wr(CR1, CR1_SSI | CR1_SPE);
        s.wr(CR1, CR1_SSI | CR1_SPE | CR1_CSTART);
        Ok(s)
    }

    fn rd(&self, off: usize) -> u32 {
        // SAFETY: a register of the SPI chosen in `init` (MCU table).
        unsafe { rd(self.base + off) }
    }

    fn wr(&self, off: usize, v: u32) {
        // SAFETY: as in `rd`.
        unsafe { wr(self.base + off, v) }
    }

    fn transfer_byte(&self, b: u8) -> Result<u8, SpiTimeout> {
        if !spin_until(SPIN_LIMIT, || self.rd(SR) & SR_TXP != 0) {
            return Err(SpiTimeout);
        }
        // SAFETY: an 8-bit write to TXDR of this SPI pushes one frame.
        unsafe { write_volatile((self.base + TXDR) as *mut u8, b) };
        if !spin_until(SPIN_LIMIT, || self.rd(SR) & SR_RXP != 0) {
            return Err(SpiTimeout);
        }
        // SAFETY: an 8-bit read of RXDR pops one frame.
        Ok(unsafe { read_volatile((self.base + RXDR) as *const u8) })
    }

    fn wait_idle(&self) -> Result<(), SpiTimeout> {
        if spin_until(SPIN_LIMIT, || self.rd(SR) & SR_TXC != 0) {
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
