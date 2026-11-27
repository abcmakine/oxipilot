// SPDX-License-Identifier: BSD-3-Clause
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
        MagDevice::Lis3mdl(_) => "lis3mdl",
        MagDevice::Hmc5883l(_) => "hmc5883l",
        MagDevice::Ak09916(_) => "ak09916",
        MagDevice::Ak09916Spi(_) => "ak09916 over spi",
        MagDevice::Rm3100(_) => "rm3100",
        MagDevice::Ak09940a(_) => "ak09940a",
        MagDevice::Ak8963(_) => "ak8963",
        MagDevice::Ist8308(_) => "ist8308",
        MagDevice::Qmc5883p(_) => "qmc5883p",
        MagDevice::Iis2mdc(_) => "iis2mdc",
        MagDevice::Lsm303agr(_) => "lsm303agr",
        MagDevice::Mmc5983ma(_) => "mmc5983ma",
        MagDevice::Bmm150(_) => "bmm150",
        MagDevice::__Never(n, _) => match *n {},
    }
}

#[test]
fn an_hmc5883l_and_an_lis3mdl_share_0x1e_and_are_told_apart() {
    let hmc = Bus::default().with(0x1E, &[(0x0A, 0x48), (0x0B, 0x34), (0x0C, 0x33)]);
    let (d, a): (Dev, u8) = probe(hmc, "lis3mdl", 0x1E, SensorId(0)).ok().unwrap();
    assert_eq!((name(&d), a), ("hmc5883l", 0x1E));
    let lis = Bus::default().with(0x1E, &[(0x0F, 0x3D)]);
    let (d, a): (Dev, u8) = probe(lis, "hmc5883l", 0x1E, SensorId(0)).ok().unwrap();
    assert_eq!((name(&d), a), ("lis3mdl", 0x1E));
}

#[test]
fn an_ak09916_at_the_ist8310_address_is_not_taken_for_one() {
    let ak = Bus::default().with(0x0C, &[(0x00, 0x48), (0x01, 0x09)]);
    let (d, a): (Dev, u8) = probe(ak, "qmc5883l", 0x0D, SensorId(0)).ok().unwrap();
    assert_eq!((name(&d), a), ("ak09916", 0x0C));
}

#[test]
fn akm_chips_at_0x0c_are_told_apart_by_their_device_id() {
    let a940 = Bus::default().with(0x0C, &[(0x00, 0x48), (0x01, 0xA3)]);
    let (d, a): (Dev, u8) = probe(a940, "", 0, SensorId(0)).ok().unwrap();
    assert_eq!((name(&d), a), ("ak09940a", 0x0C));
    // Only the company code: an AK8963 (its 0x01 is a free info byte).
    let a8963 = Bus::default().with(0x0C, &[(0x00, 0x48), (0x01, 0x9A)]);
    let (d, a): (Dev, u8) = probe(a8963, "", 0, SensorId(0)).ok().unwrap();
    assert_eq!((name(&d), a), ("ak8963", 0x0C));
}

#[test]
fn an_iis2mdc_at_0x1e_is_told_from_the_other_two_chips_there() {
    let st = Bus::default().with(0x1E, &[(0x4F, 0x40)]);
    let (d, a): (Dev, u8) = probe(st, "hmc5883l", 0x1E, SensorId(0)).ok().unwrap();
    assert_eq!((name(&d), a), ("iis2mdc", 0x1E));
}

#[test]
fn an_rm3100_is_found_at_any_of_its_four_addresses() {
    let rm = Bus::default().with(0x23, &[(0x36, 0x22), (0x04, 0x00), (0x05, 0xC8)]);
    // The fake chip keeps what is written, so the cycle counts read back.
    let (d, a): (Dev, u8) = probe(rm, "", 0, SensorId(0)).ok().unwrap();
    assert_eq!((name(&d), a), ("rm3100", 0x23));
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
    // ist8310 (the board's) at 0x0E, qmc5883l, ist8310's other address,
    // then lis3mdl, hmc5883l, ak09916, rm3100, ak09940a and ak8963 at
    // theirs (one entry for consecutive tries at the same address).
    assert_eq!(
        bus.seen,
        [
            0x0E, 0x0D, 0x0C, 0x1E, 0x1C, 0x1E, 0x0C, 0x20, 0x21, 0x22, 0x23, 0x0C, 0x2C, 0x1E,
            0x30, 0x10, 0x11, 0x12, 0x13
        ]
    );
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
