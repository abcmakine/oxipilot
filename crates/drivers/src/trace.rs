// SPDX-License-Identifier: BSD-3-Clause
//! Hardware-free driver tests from a bus transaction trace (plan §6.6).
//!
//! A trace is a text file; each line is one bus transaction:
//!
//! ```text
//! # comment
//! > W 0x10 0x01          # write [0x10, 0x01]
//! > R 0x0F -> 0x4F       # write [0x0F | read flag], read 1 byte -> 0x4F
//! > D 1000000            # SPI only: a transaction that only delays 1 ms
//! > @0x69 R 0x00 -> 0x0F # I2C only: this line is for address 0x69
//! > @0x68 N              # I2C only: any transfer to 0x68 is not acknowledged
//! > R 0xEF 0xC8 -> 0x08   # I2C only: write [0xEF, 0xC8], read 1 byte
//! > R -> 0x01 0x02       # I2C only: a plain read of 2 bytes, nothing written
//! ```
//!
//! The `@addr` prefix lets one I2C trace cover a chip that answers on two
//! addresses (BMI088: accelerometer and gyroscope); without it a line is
//! for the address given to [`TraceI2c::new`]. An `N` line makes the bus
//! return an error to the driver as a missing device would, without
//! counting as a deviation.
//!
//! [`TraceSpi`] and [`TraceI2c`] replay the trace in order. When the driver
//! does anything else (wrong register, wrong value, extra or missing
//! transaction, wrong I2C address) the first deviation is recorded, the bus
//! returns an error and `finish()` returns `Err`. Traces are recorded once
//! from real hardware (logic analyzer or an instrumented bus) and then stay
//! as permanent regression tests.
//!
//! Allocation-free: the trace text is parsed line by line, on demand.

use core::str::Lines;

use oxi_hal::i2c;
use oxi_hal::spi::{self, Operation, SpiDevice};

/// Maximum data bytes on one line.
pub const MAX_BYTES: usize = 32;
/// Maximum bytes written before an I2C read on one line.
const MAX_WRITTEN: usize = 4;

/// First deviation from the trace. `line` is the 1-based trace line.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Deviation {
    /// The driver did something other than the transaction on `line`.
    Unexpected {
        /// Line of the expected transaction.
        line: usize,
        /// First byte the driver wrote, if any.
        got: Option<u8>,
    },
    /// The trace ended but the driver kept going.
    Extra {
        /// First byte the driver wrote, if any.
        got: Option<u8>,
    },
    /// The driver stopped before the transaction on `line`.
    Missing {
        /// First transaction not performed.
        line: usize,
    },
    /// A trace line could not be parsed (broken trace file).
    BadTrace {
        /// Offending line.
        line: usize,
    },
}

/// Bus error of the trace player. The driver only sees "bus failed"; the
/// details are in `finish()`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct TraceError;

impl spi::Error for TraceError {
    fn kind(&self) -> spi::ErrorKind {
        spi::ErrorKind::Other
    }
}

impl i2c::Error for TraceError {
    fn kind(&self) -> i2c::ErrorKind {
        i2c::ErrorKind::Other
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Dir {
    Write,
    Read,
    Delay,
    Nack,
}

struct Step {
    line: usize,
    dir: Dir,
    /// I2C address of this line (`@addr`); `None`: the player's address.
    addr: Option<u8>,
    reg: u8,
    /// I2C reads: the bytes written before the read (`reg` is the first).
    written: [u8; MAX_WRITTEN],
    written_len: usize,
    delay_ns: u32,
    data: [u8; MAX_BYTES],
    len: usize,
}

impl Step {
    fn data(&self) -> &[u8] {
        &self.data[..self.len]
    }

    fn written(&self) -> &[u8] {
        &self.written[..self.written_len]
    }
}

/// Shared replay state of both bus players.
struct Player<'a> {
    lines: Lines<'a>,
    line: usize,
    deviation: Option<Deviation>,
}

impl<'a> Player<'a> {
    fn new(trace: &'a str) -> Self {
        Self {
            lines: trace.lines(),
            line: 0,
            deviation: None,
        }
    }

    fn finish(mut self) -> Result<(), Deviation> {
        if let Some(d) = self.deviation {
            return Err(d);
        }
        match self.next_step() {
            None => Ok(()),
            Some(Ok(s)) => Err(Deviation::Missing { line: s.line }),
            Some(Err(d)) => Err(d),
        }
    }

    fn next_step(&mut self) -> Option<Result<Step, Deviation>> {
        loop {
            let raw = self.lines.next()?;
            self.line += 1;
            let text = raw.split('#').next().unwrap_or("").trim();
            if text.is_empty() {
                continue;
            }
            return Some(parse(text, self.line).ok_or(Deviation::BadTrace { line: self.line }));
        }
    }

    /// Runs `check` against the next step and latches the first deviation.
    fn play(
        &mut self,
        got: Option<u8>,
        check: impl FnOnce(&Step) -> bool,
    ) -> Result<(), TraceError> {
        if self.deviation.is_some() {
            return Err(TraceError);
        }
        let result = match self.next_step() {
            None => Err(Deviation::Extra { got }),
            Some(Err(d)) => Err(d),
            Some(Ok(step)) if check(&step) => Ok(()),
            Some(Ok(step)) => Err(Deviation::Unexpected {
                line: step.line,
                got,
            }),
        };
        result.map_err(|d| {
            self.deviation = Some(d);
            TraceError
        })
    }
}

/// `W reg b...`, `R reg -> b...` or `D ns`; the leading `>` is required.
fn parse(text: &str, line: usize) -> Option<Step> {
    let mut tok = text.strip_prefix('>')?.split_whitespace().peekable();
    let addr = match tok.peek().and_then(|t| t.strip_prefix('@')) {
        Some(a) => {
            let a = byte(a)?;
            tok.next();
            Some(a)
        }
        None => None,
    };
    let dir = match tok.next()? {
        "W" => Dir::Write,
        "R" => Dir::Read,
        "D" => Dir::Delay,
        "N" => Dir::Nack,
        _ => return None,
    };
    let mut step = Step {
        line,
        dir,
        addr,
        reg: 0,
        written: [0; MAX_WRITTEN],
        written_len: 0,
        delay_ns: 0,
        data: [0; MAX_BYTES],
        len: 0,
    };
    match dir {
        Dir::Delay => {
            step.delay_ns = tok.next()?.parse().ok()?;
            return tok.next().is_none().then_some(step);
        }
        Dir::Nack => return tok.next().is_none().then_some(step),
        Dir::Write | Dir::Read => {}
    }
    if dir == Dir::Read {
        // Bytes up to `->` are written first (one for a register read).
        loop {
            let t = tok.next()?;
            if t == "->" {
                break;
            }
            *step.written.get_mut(step.written_len)? = byte(t)?;
            step.written_len += 1;
        }
        step.reg = step.written[0];
    } else {
        step.reg = byte(tok.next()?)?;
    }
    for t in tok {
        *step.data.get_mut(step.len)? = byte(t)?;
        step.len += 1;
    }
    if dir == Dir::Read && step.len == 0 {
        return None;
    }
    Some(step)
}

fn byte(t: &str) -> Option<u8> {
    match t.strip_prefix("0x") {
        Some(h) => u8::from_str_radix(h, 16).ok(),
        None => t.parse().ok(),
    }
}

/// Fake SPI device replaying a trace.
pub struct TraceSpi<'a> {
    player: Player<'a>,
    read_flag: u8,
}

impl<'a> TraceSpi<'a> {
    /// `read_flag`: OR-ed into the register address on reads (`0x80` on
    /// most SPI sensors). The trace file writes the register without it.
    pub fn new(trace: &'a str, read_flag: u8) -> Self {
        Self {
            player: Player::new(trace),
            read_flag,
        }
    }

    /// Ends the replay: `Ok` if the whole trace was consumed without
    /// deviation.
    ///
    /// # Errors
    /// The first deviation or the first unconsumed transaction.
    pub fn finish(self) -> Result<(), Deviation> {
        self.player.finish()
    }
}

impl spi::ErrorType for TraceSpi<'_> {
    type Error = TraceError;
}

impl SpiDevice for TraceSpi<'_> {
    fn transaction(&mut self, ops: &mut [Operation<'_, u8>]) -> Result<(), TraceError> {
        let got = match ops.first() {
            Some(Operation::Write(w)) => w.first().copied(),
            _ => None,
        };
        let flag = self.read_flag;
        let mut source = [0u8; MAX_BYTES];
        let mut source_len = 0;
        self.player.play(got, |step| match (step.dir, &*ops) {
            (Dir::Write, [Operation::Write(w)]) => {
                w.first() == Some(&step.reg) && &w[1..] == step.data()
            }
            (Dir::Read, [Operation::Write(w), Operation::Read(r)]) => {
                let ok = *w == [step.reg | flag] && r.len() == step.len;
                if ok {
                    source[..step.len].copy_from_slice(step.data());
                    source_len = step.len;
                }
                ok
            }
            (Dir::Delay, [Operation::DelayNs(ns)]) => *ns == step.delay_ns,
            _ => false,
        })?;
        if let [Operation::Write(_), Operation::Read(r)] = ops {
            r.copy_from_slice(&source[..source_len]);
        }
        Ok(())
    }
}

/// Fake I2C bus replaying a trace for one device address.
///
/// `W reg b...` is a plain write of `[reg, b...]`; `R reg -> b...` is a
/// write-read (`[reg]` written, `b...` read back). There is no read flag on
/// I2C and no delay step.
pub struct TraceI2c<'a> {
    player: Player<'a>,
    address: u8,
}

impl<'a> TraceI2c<'a> {
    /// Replays `trace` for the device at 7-bit `address`.
    pub fn new(trace: &'a str, address: u8) -> Self {
        Self {
            player: Player::new(trace),
            address,
        }
    }

    /// Ends the replay; see [`TraceSpi::finish`].
    ///
    /// # Errors
    /// The first deviation or the first unconsumed transaction.
    pub fn finish(self) -> Result<(), Deviation> {
        self.player.finish()
    }
}

impl i2c::ErrorType for TraceI2c<'_> {
    type Error = TraceError;
}

impl i2c::I2c for TraceI2c<'_> {
    fn transaction(
        &mut self,
        address: u8,
        ops: &mut [i2c::Operation<'_>],
    ) -> Result<(), TraceError> {
        let got = match ops.first() {
            Some(i2c::Operation::Write(w)) => w.first().copied(),
            _ => None,
        };
        let default_address = self.address;
        let mut source = [0u8; MAX_BYTES];
        let mut source_len = 0;
        let mut nack = false;
        self.player.play(got, |step| {
            let right_device = address == step.addr.unwrap_or(default_address);
            right_device
                && match (step.dir, &*ops) {
                    (Dir::Nack, _) => {
                        nack = true;
                        true
                    }
                    (Dir::Write, [i2c::Operation::Write(w)]) => {
                        w.first() == Some(&step.reg) && &w[1..] == step.data()
                    }
                    (Dir::Read, [i2c::Operation::Read(r)]) => {
                        let ok = step.written_len == 0 && r.len() == step.len;
                        if ok {
                            source[..step.len].copy_from_slice(step.data());
                            source_len = step.len;
                        }
                        ok
                    }
                    (Dir::Read, [i2c::Operation::Write(w), i2c::Operation::Read(r)]) => {
                        let ok = *w == step.written() && r.len() == step.len;
                        if ok {
                            source[..step.len].copy_from_slice(step.data());
                            source_len = step.len;
                        }
                        ok
                    }
                    _ => false,
                }
        })?;
        if nack {
            // A missing device: the driver sees a bus error, the trace
            // goes on (not a deviation).
            return Err(TraceError);
        }
        if let [i2c::Operation::Write(_), i2c::Operation::Read(r)] | [i2c::Operation::Read(r)] = ops
        {
            r.copy_from_slice(&source[..source_len]);
        }
        Ok(())
    }
}

/// Uninhabited I2C type: fills the `I` parameter of `ImuDevice<S, I>` while
/// only SPI drivers are tested.
pub enum NoI2c {}

impl i2c::ErrorType for NoI2c {
    type Error = core::convert::Infallible;
}

impl i2c::I2c for NoI2c {
    fn transaction(
        &mut self,
        _address: u8,
        _operations: &mut [i2c::Operation<'_>],
    ) -> Result<(), Self::Error> {
        match *self {}
    }
}

/// Uninhabited SPI type: fills the `S` parameter while only I2C drivers are
/// tested.
pub enum NoSpi {}

impl spi::ErrorType for NoSpi {
    type Error = core::convert::Infallible;
}

impl SpiDevice for NoSpi {
    fn transaction(&mut self, _ops: &mut [Operation<'_, u8>]) -> Result<(), Self::Error> {
        match *self {}
    }
}
