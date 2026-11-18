// SPDX-License-Identifier: GPL-3.0-or-later
//! Register-level I2C master for the STM32F4 (the "v1" I2C peripheral),
//! configured from the board image (instance, pins, AF), 400 kHz.
//!
//! Blocking and polled; meant for the I/O task. A board whose IMU is on
//! I2C reads it from the control loop (ADR-0024 D8): such a bus is marked
//! with [`share_with_interrupt`] and its other users' transactions then
//! hold the loop interrupt off while they run.
//! Every wait is bounded: a stuck bus returns an error (and the peripheral
//! is reset) instead of hanging the task. Reads end with the reference
//! manual's sequences (BTF with clock stretching, POS for two bytes), so a
//! control-loop interrupt in the middle cannot make the master ACK one byte
//! too many; the only critical sections are two register writes long.

use core::ptr::{read_volatile, write_volatile};
use core::sync::atomic::{AtomicU8, AtomicU16, Ordering};

use oxi_board::image::{Bus, BusKind};
use oxi_hal::i2c::{ErrorKind, ErrorType, I2c, NoAcknowledgeSource, Operation};

use crate::gpio::Pin;

const RCC_APB1ENR: *mut u32 = 0x4002_3840 as *mut u32;
const RCC_APB1RSTR: *mut u32 = 0x4002_3820 as *mut u32;

const CR1: usize = 0x00;
const CR2: usize = 0x04;
const DR: usize = 0x10;
const SR1: usize = 0x14;
const SR2: usize = 0x18;
const CCR: usize = 0x1C;
const TRISE: usize = 0x20;

const CR1_PE: u32 = 1 << 0;
const CR1_START: u32 = 1 << 8;
const CR1_STOP: u32 = 1 << 9;
const CR1_ACK: u32 = 1 << 10;
const CR1_POS: u32 = 1 << 11;
const SR1_SB: u32 = 1 << 0;
const SR1_ADDR: u32 = 1 << 1;
const SR1_BTF: u32 = 1 << 2;
const SR1_RXNE: u32 = 1 << 6;
const SR1_TXE: u32 = 1 << 7;
const SR1_BERR: u32 = 1 << 8;
const SR1_ARLO: u32 = 1 << 9;
const SR1_AF: u32 = 1 << 10;
const SR2_BUSY: u32 = 1 << 1;

/// APB1 clock, MHz (168 MHz system clock / 4).
const PCLK1_MHZ: u32 = 42;
/// Poll iterations before a wait gives up (~1 ms at 168 MHz).
const SPIN_LIMIT: u32 = 40_000;

/// NVIC interrupt set-enable and clear-enable registers (ARMv7-M).
const NVIC_ISER: usize = 0xE000_E100;
const NVIC_ICER: usize = 0xE000_E180;

/// I2C instances (bit `n - 1` for I2Cn) also used from [`LOOP_IRQ`].
static LOOP_BUSES: AtomicU8 = AtomicU8::new(0);
/// The interrupt that shares those buses (its NVIC number).
static LOOP_IRQ: AtomicU16 = AtomicU16::new(0);

/// Marks I2C `instance` as shared with interrupt `irq` (the control loop
/// reading an IMU on it, ADR-0024 D8). From then on every transaction on
/// that instance holds `irq` off for its duration (NVIC disable, restored
/// after), so the interrupt never starts in the middle of another user's
/// transaction; it runs late instead, by at most one transaction. Inside
/// `irq` itself the hold changes nothing. Buses not marked are untouched.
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
    let word = NVIC_ISER + 4 * usize::from(irq / 32);
    let mask = 1u32 << (irq % 32);
    // SAFETY: NVIC enable registers of one interrupt; writing a one to
    // ICER disables only that interrupt.
    let enabled = unsafe { read_volatile(word as *const u32) } & mask != 0;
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

/// I2C failure.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum I2cError {
    /// The device did not acknowledge its address.
    NoAckAddress,
    /// The device did not acknowledge a data byte.
    NoAckData,
    /// Bus error or lost arbitration (another master, noise).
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
    /// Not an I2C bus, or an instance this MCU does not have.
    BadInstance,
    /// A pin code is not a pin.
    MissingPin,
}

/// An initialised I2C master.
pub struct I2cBus {
    base: usize,
    bit: u32,
}

impl I2cBus {
    /// Enables, resets and configures the instance named by the image
    /// (pins open-drain with pull-ups as alternate function).
    ///
    /// # Errors
    /// Wrong bus kind or instance, or an invalid pin code.
    pub fn init(bus: &Bus) -> Result<Self, I2cSetupError> {
        if bus.kind != BusKind::I2c {
            return Err(I2cSetupError::BadInstance);
        }
        let (base, bit) = match bus.instance {
            1 => (0x4000_5400, 21),
            2 => (0x4000_5800, 22),
            3 => (0x4000_5C00, 23),
            _ => return Err(I2cSetupError::BadInstance),
        };
        // Pin slots are fixed-size; I2C uses two of them, the rest are NONE.
        for p in bus.pins.iter().filter(|p| p.pin != oxi_board::image::NONE) {
            let pin = Pin::from_code(p.pin).ok_or(I2cSetupError::MissingPin)?;
            pin.alternate_open_drain(p.af);
        }
        let s = Self { base, bit };
        s.configure();
        Ok(s)
    }

    fn reg(&self, off: usize) -> *mut u32 {
        (self.base + off) as *mut u32
    }

    fn rd(&self, off: usize) -> u32 {
        // SAFETY: an I2C register of the instance chosen in `init`.
        unsafe { read_volatile(self.reg(off)) }
    }

    fn wr(&self, off: usize, v: u32) {
        // SAFETY: as in `rd`.
        unsafe { write_volatile(self.reg(off), v) }
    }

    fn set(&self, off: usize, bits: u32) {
        self.wr(off, self.rd(off) | bits);
    }

    fn clear(&self, off: usize, bits: u32) {
        self.wr(off, self.rd(off) & !bits);
    }

    /// Clock on, peripheral reset, 400 kHz fast mode.
    fn configure(&self) {
        // SAFETY: RCC enable/reset bits of this I2C instance only.
        unsafe {
            write_volatile(RCC_APB1ENR, read_volatile(RCC_APB1ENR) | (1 << self.bit));
            write_volatile(RCC_APB1RSTR, read_volatile(RCC_APB1RSTR) | (1 << self.bit));
            write_volatile(RCC_APB1RSTR, read_volatile(RCC_APB1RSTR) & !(1 << self.bit));
        }
        self.wr(CR1, 0);
        self.wr(CR2, PCLK1_MHZ);
        // Fast mode, duty 2:1: t_high + t_low = 3 * CCR / PCLK1.
        self.wr(CCR, (1 << 15) | (PCLK1_MHZ * 1000 / (3 * 400)));
        // Max rise time 300 ns in fast mode.
        self.wr(TRISE, PCLK1_MHZ * 300 / 1000 + 1);
        self.wr(CR1, CR1_PE);
    }

    fn wait_sr1(&self, flag: u32) -> Result<u32, I2cError> {
        for _ in 0..SPIN_LIMIT {
            let sr = self.rd(SR1);
            if sr & SR1_AF != 0 {
                return Err(I2cError::NoAckData);
            }
            if sr & (SR1_BERR | SR1_ARLO) != 0 {
                return Err(I2cError::Bus);
            }
            if sr & flag != 0 {
                return Ok(sr);
            }
        }
        Err(I2cError::Timeout)
    }

    fn start(&self, addr: u8, read: bool) -> Result<(), I2cError> {
        self.set(CR1, CR1_START);
        self.wait_sr1(SR1_SB)?;
        self.wr(DR, (u32::from(addr) << 1) | u32::from(read));
        self.wait_sr1(SR1_ADDR).map_err(|e| match e {
            I2cError::NoAckData => I2cError::NoAckAddress,
            e => e,
        })?;
        Ok(())
    }

    /// Reading SR1 then SR2 clears ADDR.
    fn clear_addr(&self) {
        let _ = self.rd(SR1);
        let _ = self.rd(SR2);
    }

    fn write_bytes(&self, addr: u8, bytes: &[u8]) -> Result<(), I2cError> {
        self.start(addr, false)?;
        self.clear_addr();
        for &b in bytes {
            self.wait_sr1(SR1_TXE)?;
            self.wr(DR, u32::from(b));
        }
        self.wait_sr1(SR1_BTF)?;
        Ok(())
    }

    fn read_bytes(&self, addr: u8, buf: &mut [u8], stop: bool) -> Result<(), I2cError> {
        let n = buf.len();
        if n == 0 {
            return Ok(());
        }
        self.set(CR1, CR1_ACK);
        self.start(addr, true)?;
        if n == 1 {
            cortex_m::interrupt::free(|_| {
                self.clear(CR1, CR1_ACK);
                self.clear_addr();
                if stop {
                    self.set(CR1, CR1_STOP);
                }
            });
            self.wait_sr1(SR1_RXNE)?;
            buf[0] = self.rd(DR).to_le_bytes()[0];
            return Ok(());
        }
        if n == 2 {
            // POS: the NACK applies to the next byte (the second).
            self.set(CR1, CR1_POS);
            cortex_m::interrupt::free(|_| {
                self.clear_addr();
                self.clear(CR1, CR1_ACK);
            });
            self.wait_sr1(SR1_BTF)?;
            if stop {
                self.set(CR1, CR1_STOP);
            }
            buf[0] = self.rd(DR).to_le_bytes()[0];
            buf[1] = self.rd(DR).to_le_bytes()[0];
            self.clear(CR1, CR1_POS);
            return Ok(());
        }
        // n > 2 (RM0090 method): with 3 bytes left the bus is stretched on
        // BTF, so NACK and STOP are set without a timing race.
        self.clear_addr();
        let (head, tail) = buf.split_at_mut(n - 3);
        for b in head {
            self.wait_sr1(SR1_RXNE)?;
            *b = self.rd(DR).to_le_bytes()[0];
        }
        self.wait_sr1(SR1_BTF)?;
        self.clear(CR1, CR1_ACK);
        tail[0] = self.rd(DR).to_le_bytes()[0];
        self.wait_sr1(SR1_BTF)?;
        if stop {
            self.set(CR1, CR1_STOP);
        }
        tail[1] = self.rd(DR).to_le_bytes()[0];
        self.wait_sr1(SR1_RXNE)?;
        tail[2] = self.rd(DR).to_le_bytes()[0];
        Ok(())
    }

    fn stop(&self) {
        self.set(CR1, CR1_STOP);
        for _ in 0..SPIN_LIMIT {
            if self.rd(SR2) & SR2_BUSY == 0 {
                return;
            }
        }
    }

    fn recover(&self) {
        self.stop();
        self.configure();
    }
}

impl ErrorType for I2cBus {
    type Error = I2cError;
}

impl I2c for I2cBus {
    /// Each operation starts with a (repeated) START; the transaction ends
    /// with STOP. Enough for register reads (write then read) and writes.
    fn transaction(&mut self, addr: u8, ops: &mut [Operation<'_>]) -> Result<(), I2cError> {
        // I2C1..3 are clock bits 21..23.
        let held = hold(u8::try_from(self.bit.saturating_sub(20)).unwrap_or(0));
        let r = self.transfer(addr, ops);
        if let Some(irq) = held {
            release(irq);
        }
        r
    }
}

impl I2cBus {
    fn transfer(&mut self, addr: u8, ops: &mut [Operation<'_>]) -> Result<(), I2cError> {
        let last = ops.len().saturating_sub(1);
        let mut r = Ok(());
        for (i, op) in ops.iter_mut().enumerate() {
            r = match op {
                Operation::Write(w) => self.write_bytes(addr, w),
                Operation::Read(buf) => self.read_bytes(addr, buf, i == last),
            };
            if r.is_err() {
                break;
            }
        }
        match r {
            Ok(()) => {
                if !matches!(ops.last(), Some(Operation::Read(b)) if !b.is_empty()) {
                    self.stop();
                } else {
                    // STOP was requested before the last byte; wait for it.
                    for _ in 0..SPIN_LIMIT {
                        if self.rd(SR2) & SR2_BUSY == 0 {
                            break;
                        }
                    }
                }
                Ok(())
            }
            Err(e) => {
                self.recover();
                Err(e)
            }
        }
    }
}
