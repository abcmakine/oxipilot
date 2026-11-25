// SPDX-License-Identifier: BSD-3-Clause
//! STM32H7 I2C master (v2 IP, ADR-0033 BC7d), register level and polled,
//! the same public surface as the F4 module: 400 kHz fast mode, every wait
//! bounded (a stuck bus gives `Timeout` and the peripheral is reset by
//! clearing `PE`). Instances, clock enables and kernel clocks come from the
//! MCU table (`[periph.i2cN]`); pins from the board image; `TIMINGR` is
//! worked out from the kernel clock. One operation is at most 255 bytes
//! (no `RELOAD`); the drivers read registers a few bytes at a time.
//!
//! A bus the control interrupt also uses is guarded as on the F4
//! ([`share_with_interrupt`]): each transaction holds that interrupt off
//! in the NVIC while it runs.

use core::ptr::{read_volatile, write_volatile};
use core::sync::atomic::{AtomicU8, AtomicU16, Ordering};

use oxi_board::image::{Bus, BusKind};
use oxi_hal::i2c::{ErrorKind, ErrorType, I2c, NoAcknowledgeSource, Operation};

use crate::family;
use crate::gpio::Pin;
use crate::periph::{self, rd, wr};

const CR1: usize = 0x00;
const CR2: usize = 0x04;
const TIMINGR: usize = 0x10;
const ISR: usize = 0x18;
const ICR: usize = 0x1C;
const RXDR: usize = 0x24;
const TXDR: usize = 0x28;
const CR1_PE: u32 = 1 << 0;
const CR2_RD_WRN: u32 = 1 << 10;
const CR2_START: u32 = 1 << 13;
const CR2_STOP: u32 = 1 << 14;
const CR2_NBYTES_SHIFT: u32 = 16;
const CR2_AUTOEND: u32 = 1 << 25;
const ISR_TXIS: u32 = 1 << 1;
const ISR_RXNE: u32 = 1 << 2;
const ISR_NACKF: u32 = 1 << 4;
const ISR_STOPF: u32 = 1 << 5;
const ISR_TC: u32 = 1 << 6;
const ISR_BERR: u32 = 1 << 8;
const ISR_ARLO: u32 = 1 << 9;
const ISR_BUSY: u32 = 1 << 15;
/// Every clear bit of `ICR` (address, NACK, STOP, bus error, arbitration,
/// overrun, PEC, timeout, alert).
const ICR_ALL: u32 = 0x3F38;
/// Poll iterations before a wait gives up (~1 ms at 400 MHz).
const SPIN_LIMIT: u32 = 100_000;

/// NVIC interrupt set-enable and clear-enable registers (ARMv7-M).
const NVIC_ISER: usize = 0xE000_E100;
const NVIC_ICER: usize = 0xE000_E180;

/// I2C instances (bit `n - 1` for I2Cn) also used from [`LOOP_IRQ`].
static LOOP_BUSES: AtomicU8 = AtomicU8::new(0);
/// The interrupt that shares those buses (its NVIC number).
static LOOP_IRQ: AtomicU16 = AtomicU16::new(0);

/// Marks I2C `instance` as shared with interrupt `irq` (as the F4
/// module): from then on every transaction on it holds `irq` off.
pub fn share_with_interrupt(instance: u8, irq: u16) {
    if let Some(bit) = instance.checked_sub(1).filter(|&b| b < 8) {
        LOOP_IRQ.store(irq, Ordering::Relaxed);
        LOOP_BUSES.fetch_or(1 << bit, Ordering::Relaxed);
    }
}

/// Holds the shared interrupt off when `instance` is shared; the
/// interrupt to enable again afterwards, if it was enabled.
fn hold(instance: u8) -> Option<u16> {
    let bit = instance.checked_sub(1).filter(|&b| b < 8)?;
    if LOOP_BUSES.load(Ordering::Relaxed) & (1 << bit) == 0 {
        return None;
    }
    let irq = LOOP_IRQ.load(Ordering::Relaxed);
    let mask = 1u32 << (irq % 32);
    // SAFETY: NVIC enable registers of one interrupt.
    let enabled =
        unsafe { read_volatile((NVIC_ISER + 4 * usize::from(irq / 32)) as *const u32) } & mask != 0;
    if !enabled {
        return None;
    }
    // SAFETY: as above; ICER disables only this interrupt.
    unsafe { write_volatile((NVIC_ICER + 4 * usize::from(irq / 32)) as *mut u32, mask) };
    cortex_m::asm::dsb();
    cortex_m::asm::isb();
    Some(irq)
}

fn release(irq: u16) {
    // SAFETY: as in `hold`; ISER enables only this interrupt.
    unsafe {
        write_volatile(
            (NVIC_ISER + 4 * usize::from(irq / 32)) as *mut u32,
            1u32 << (irq % 32),
        );
    }
}

/// `TIMINGR` for 400 kHz from the kernel clock: the prescaler brings the
/// tick near 20 ns, SCL low 1.4 us, high 0.9 us, data setup 100 ns, data
/// hold 40 ns (fast mode wants at least 1.3 us, 0.6 us, 100 ns).
const fn timing(clock_hz: u32) -> u32 {
    let presc = clock_hz.div_ceil(50_000_000).saturating_sub(1);
    let presc = if presc > 15 { 15 } else { presc };
    let tick_ns = ((presc + 1) as u64 * 1_000_000_000 / clock_hz as u64) as u32;
    let tick_ns = if tick_ns == 0 { 1 } else { tick_ns };
    (presc << 28)
        | (ticks(100, tick_ns, 15) << 20)
        | (ticks(40, tick_ns, 15) << 16)
        | (ticks(900, tick_ns, 255) << 8)
        | ticks(1400, tick_ns, 255)
}

/// A `TIMINGR` field: ticks of `tick_ns` for at least `ns`, minus one,
/// at most `max`.
const fn ticks(ns: u32, tick_ns: u32, max: u32) -> u32 {
    let t = ns.div_ceil(tick_ns).saturating_sub(1);
    if t > max { max } else { t }
}

/// I2C failure.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum I2cError {
    /// The device did not acknowledge its address.
    NoAckAddress,
    /// The device did not acknowledge a data byte.
    NoAckData,
    /// Bus error or lost arbitration (another master, noise), or an
    /// operation over 255 bytes.
    Bus,
    /// A flag never came: the bus is stuck (SDA held low, no pull-ups).
    Timeout,
}

impl oxi_hal::i2c::Error for I2cError {
    fn kind(&self) -> ErrorKind {
        match self {
            Self::NoAckAddress => ErrorKind::NoAcknowledge(NoAcknowledgeSource::Address),
            Self::NoAckData => ErrorKind::NoAcknowledge(NoAcknowledgeSource::Data),
            Self::Bus => ErrorKind::Bus,
            Self::Timeout => ErrorKind::Other,
        }
    }
}

/// Why the bus could not be set up.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum I2cSetupError {
    /// Not an I2C bus, or an instance the MCU table does not list.
    BadInstance,
    /// A pin code is not a pin.
    MissingPin,
}

/// An initialised I2C master.
pub struct I2cBus {
    base: usize,
    instance: u8,
}

impl I2cBus {
    /// Enables and configures the instance named by the image (pins
    /// open-drain with pull-ups as alternate function).
    ///
    /// # Errors
    /// Wrong bus kind or instance, or an invalid pin code.
    pub fn init(bus: &Bus) -> Result<Self, I2cSetupError> {
        if bus.kind != BusKind::I2c {
            return Err(I2cSetupError::BadInstance);
        }
        let inst =
            periph::instance(&family::I2C, bus.instance).ok_or(I2cSetupError::BadInstance)?;
        periph::enable(&inst);
        for p in &bus.pins[..2] {
            let pin = Pin::from_code(p.pin).ok_or(I2cSetupError::MissingPin)?;
            pin.alternate_open_drain(p.af);
        }
        let s = Self {
            base: inst.base,
            instance: bus.instance,
        };
        s.wr(CR1, 0);
        s.wr(TIMINGR, timing(inst.clock_hz));
        s.wr(CR1, CR1_PE);
        Ok(s)
    }

    fn rd(&self, off: usize) -> u32 {
        // SAFETY: a register of the I2C chosen in `init` (MCU table).
        unsafe { rd(self.base + off) }
    }

    fn wr(&self, off: usize, v: u32) {
        // SAFETY: as in `rd`.
        unsafe { wr(self.base + off, v) }
    }

    /// Clears `PE` (the peripheral's software reset), then enables it.
    /// The wait for `PE` to read back clear is bounded like every flag
    /// wait (ADR-0033 BC7f): a peripheral without its clock reads back
    /// whatever it reads, and the start must not hang on it.
    fn reset(&self) {
        self.wr(CR1, 0);
        let _ = oxi_board::bringup::spin_until(SPIN_LIMIT, || self.rd(CR1) & CR1_PE == 0);
        self.wr(CR1, CR1_PE);
    }

    /// Waits for `flag`; a NACK, bus error or lost arbitration ends the
    /// wait with its error.
    fn wait(&self, flag: u32, nack: I2cError) -> Result<(), I2cError> {
        for _ in 0..SPIN_LIMIT {
            let isr = self.rd(ISR);
            if isr & ISR_NACKF != 0 {
                return Err(nack);
            }
            if isr & (ISR_BERR | ISR_ARLO) != 0 {
                return Err(I2cError::Bus);
            }
            if isr & flag != 0 {
                return Ok(());
            }
        }
        Err(I2cError::Timeout)
    }

    fn transfer(&mut self, addr: u8, ops: &mut [Operation<'_>]) -> Result<(), I2cError> {
        if ops.is_empty() {
            return Ok(());
        }
        let mut idle = false;
        for _ in 0..SPIN_LIMIT {
            if self.rd(ISR) & ISR_BUSY == 0 {
                idle = true;
                break;
            }
        }
        if !idle {
            self.reset();
            return Err(I2cError::Timeout);
        }
        self.wr(ICR, ICR_ALL);
        let r = self.run(addr, ops);
        if r.is_err() {
            if self.rd(ISR) & ISR_NACKF != 0 {
                self.wr(CR2, self.rd(CR2) | CR2_STOP);
            }
            let _ = self.wait(ISR_STOPF, I2cError::Bus);
            if matches!(r, Err(I2cError::Timeout | I2cError::Bus)) {
                self.reset();
            }
        }
        self.wr(ICR, ICR_ALL);
        r
    }

    fn run(&mut self, addr: u8, ops: &mut [Operation<'_>]) -> Result<(), I2cError> {
        let n = ops.len();
        let mut moved = false;
        for (i, op) in ops.iter_mut().enumerate() {
            let last = i + 1 == n;
            let (read, len) = match op {
                Operation::Read(b) => (true, b.len()),
                Operation::Write(b) => (false, b.len()),
            };
            let Ok(nbytes) = u8::try_from(len) else {
                return Err(I2cError::Bus);
            };
            let mut cr2 =
                (u32::from(addr & 0x7F) << 1) | (u32::from(nbytes) << CR2_NBYTES_SHIFT) | CR2_START;
            if read {
                cr2 |= CR2_RD_WRN;
            }
            if last {
                cr2 |= CR2_AUTOEND;
            }
            self.wr(CR2, cr2);

            match op {
                Operation::Write(b) => {
                    for &byte in b.iter() {
                        self.wait(ISR_TXIS, nack(moved))?;
                        self.wr(TXDR, u32::from(byte));
                        moved = true;
                    }
                }
                Operation::Read(b) => {
                    for byte in b.iter_mut() {
                        self.wait(ISR_RXNE, nack(moved))?;
                        #[allow(clippy::cast_possible_truncation, reason = "8-bit data register")]
                        let v = self.rd(RXDR) as u8;
                        *byte = v;
                        moved = true;
                    }
                }
            }
            if last {
                self.wait(ISR_STOPF, nack(moved))?;
            } else {
                self.wait(ISR_TC, nack(moved))?;
            }
        }
        Ok(())
    }
}

/// The error of a NACK: on the address until a byte has moved.
const fn nack(moved: bool) -> I2cError {
    if moved {
        I2cError::NoAckData
    } else {
        I2cError::NoAckAddress
    }
}

impl ErrorType for I2cBus {
    type Error = I2cError;
}

impl I2c for I2cBus {
    /// Each operation starts with a (repeated) START; the transaction ends
    /// with STOP (`AUTOEND` on the last operation).
    fn transaction(&mut self, addr: u8, ops: &mut [Operation<'_>]) -> Result<(), I2cError> {
        let held = hold(self.instance);
        let r = self.transfer(addr, ops);
        if let Some(irq) = held {
            release(irq);
        }
        r
    }
}
