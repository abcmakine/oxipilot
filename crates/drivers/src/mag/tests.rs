// SPDX-License-Identifier: GPL-3.0-or-later
//! The external-bus probe against a fake I2C bus with chips on it.

use oxi_hal::i2c::{ErrorKind, ErrorType, I2c, NoAcknowledgeSource, Operation};

use super::*;
use crate::MagDevice;
use crate::trace::NoSpi;

/// A register-file chip at an address.
struct Chip {
    addr: u8,
    regs: [u8; 256],
}

/// Fake bus: chips answer at their address, every other address NACKs.
#[derive(Default)]
struct Bus {
    chips: Vec<Chip>,
    /// Addresses tried, in order.
    seen: Vec<u8>,
}

impl Bus {
    fn with(mut self, addr: u8, init: &[(u8, u8)]) -> Self {
        let mut regs = [0u8; 256];
        for &(r, v) in init {
            regs[usize::from(r)] = v;
        }
        self.chips.push(Chip { addr, regs });
        self
    }

    fn qmc() -> Self {
        Self::default().with(qmc5883l::ADDRESS, &[(0x0D, 0xFF)])
    }

    fn ist(addr: u8) -> Self {
        Self::default().with(addr, &[(0x00, 0x10)])
    }
}

impl ErrorType for Bus {
    type Error = ErrorKind;
}

impl I2c for Bus {
    fn transaction(&mut self, addr: u8, ops: &mut [Operation<'_>]) -> Result<(), ErrorKind> {
        if self.seen.last() != Some(&addr) {
            self.seen.push(addr);
        }
        let Some(chip) = self.chips.iter_mut().find(|c| c.addr == addr) else {
            return Err(ErrorKind::NoAcknowledge(NoAcknowledgeSource::Address));
        };
        let mut ptr = 0usize;
        for op in ops {
            match op {
                Operation::Write(bytes) => {
                    if let Some((&r, rest)) = bytes.split_first() {
                        ptr = usize::from(r);
                        for &b in rest {
                            chip.regs[ptr % 256] = b;
                            ptr += 1;
                        }
                    }
                }
                Operation::Read(buf) => {
                    for b in buf.iter_mut() {
                        *b = chip.regs[ptr % 256];
                        ptr += 1;
                    }
                }
            }
        }
        Ok(())
    }
}

type Dev = MagDevice<NoSpi, Bus>;

fn name(d: &Dev) -> &'static str {
    match d {
        MagDevice::Qmc5883l(_) => "qmc5883l",
        MagDevice::Ist8310(_) => "ist8310",
        MagDevice::__Never(n, _) => match *n {},
    }
}

#[test]
fn the_chip_the_board_names_is_found_first() {
    let (d, a): (Dev, u8) = probe(Bus::qmc(), "qmc5883l", 0x0D, SensorId(0))
        .ok()
        .unwrap();
    assert_eq!((name(&d), a), ("qmc5883l", 0x0D));
}

#[test]
fn another_chip_than_the_board_names_is_found_by_the_probe() {
    // The board expects a QMC5883L, the module carries an IST8310 at 0x0C.
    let (d, a): (Dev, u8) = probe(Bus::ist(0x0C), "qmc5883l", 0x0D, SensorId(0))
        .ok()
        .unwrap();
    assert_eq!((name(&d), a), ("ist8310", 0x0C));
}

#[test]
fn an_empty_bus_gives_the_bus_back_after_trying_every_address() {
    let r: Result<(Dev, u8), Bus> = probe(Bus::default(), "ist8310", 0x0E, SensorId(0));
    let bus = r.err().unwrap();
    assert_eq!(bus.seen, [0x0E, 0x0D, 0x0C]);
}

#[test]
fn a_chip_with_the_wrong_identity_is_not_taken() {
    // Something at 0x0D that is not a QMC5883L (id 0x00).
    let r: Result<(Dev, u8), Bus> = probe(
        Bus::default().with(0x0D, &[(0x0D, 0x00)]),
        "qmc5883l",
        0x0D,
        SensorId(0),
    );
    assert!(r.is_err());
}

#[test]
fn a_found_qmc5883l_reads_in_gauss() {
    // Ready, x = 750 counts = 0.25 G at 3000 counts per Gauss.
    let [lo, hi] = 750i16.to_le_bytes();
    let bus = Bus::default().with(0x0D, &[(0x0D, 0xFF), (0x06, 0x01), (0x00, lo), (0x01, hi)]);
    let (mut d, _): (Dev, u8) = probe(bus, "", 0, SensorId(2)).ok().unwrap();
    let s = d.read(Timestamp::ZERO).unwrap();
    assert!((s.field_gauss.x - 0.25).abs() < 1e-6);
    assert_eq!(s.id, SensorId(2));
    assert!(d.caps().sample_rate_hz > 0.0);
}
