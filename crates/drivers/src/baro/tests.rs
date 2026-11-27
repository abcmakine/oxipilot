// SPDX-License-Identifier: BSD-3-Clause
//! The barometer candidate probe against a fake I2C bus with chips on it:
//! the board's chip by batch (ADR-0047 DM2, the owner's request of
//! 2026-11-27).

use oxi_hal::i2c::{ErrorKind, ErrorType, I2c, NoAcknowledgeSource, Operation};

use super::*;
use crate::BaroDevice;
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
    /// Addresses tried, in order (one entry for consecutive transactions
    /// at the same address).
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

    /// A DPS310 that has finished booting.
    fn dps310(self, addr: u8) -> Self {
        self.with(
            addr,
            &[
                (dps310::PRODUCT_ID, dps310::PRODUCT_ID_VALUE),
                (dps310::MEAS_CFG, 0xC0),
            ],
        )
    }

    fn bmp280(self, addr: u8) -> Self {
        self.with(addr, &[(bmp280::CHIP_ID, bmp280::CHIP_ID_VALUE)])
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

type Dev = BaroDevice<NoSpi, Bus>;
type Handle = BusHandle<NoSpi, Bus>;

/// The GEPRC GEP-F405-HD's candidates: its board file's `type`, then its
/// `alternatives`.
const GEPRC: [&str; 2] = ["dps310", "bmp280"];

fn run(bus: Bus, candidates: &[&str], addr: u8) -> Result<Dev, Handle> {
    probe(BusHandle::I2c(bus, addr), candidates, SensorId(0))
}

fn bus_of(h: Handle) -> (Bus, u8) {
    match h {
        BusHandle::I2c(b, a) => (b, a),
        BusHandle::Spi(n) => match n {},
    }
}

#[test]
fn the_boards_type_is_taken_when_it_answers() {
    let d = run(Bus::default().dps310(0x76), &GEPRC, 0x76).ok().unwrap();
    assert_eq!(d.id(), "dps310");
}

#[test]
fn a_batch_with_the_alternative_chip_is_found_by_its_id() {
    let d = run(Bus::default().bmp280(0x76), &GEPRC, 0x76).ok().unwrap();
    assert_eq!(d.id(), "bmp280");
}

#[test]
fn the_first_candidate_that_answers_wins() {
    // A chip that passes both identity checks: the order of the board
    // file decides, not the manifest's.
    let both = || {
        Bus::default().with(
            0x76,
            &[
                (dps310::PRODUCT_ID, dps310::PRODUCT_ID_VALUE),
                (dps310::MEAS_CFG, 0xC0),
                (bmp280::CHIP_ID, bmp280::CHIP_ID_VALUE),
            ],
        )
    };
    assert_eq!(run(both(), &GEPRC, 0x76).ok().unwrap().id(), "dps310");
    assert_eq!(
        run(both(), &["bmp280", "dps310"], 0x76).ok().unwrap().id(),
        "bmp280"
    );
}

#[test]
fn every_candidate_is_tried_at_the_boards_address_before_the_other_one() {
    // The BMP280 strapped to 0x77 although the board file says 0x76.
    let d = run(Bus::default().bmp280(0x77), &GEPRC, 0x76).ok().unwrap();
    assert_eq!(d.id(), "bmp280");
    // A DPS310 at the other address still loses to a BMP280 at the board's.
    let d = run(Bus::default().dps310(0x77).bmp280(0x76), &GEPRC, 0x76)
        .ok()
        .unwrap();
    assert_eq!(d.id(), "bmp280");
}

#[test]
fn no_answer_hands_the_bus_back_at_the_boards_address() {
    let (bus, addr) = bus_of(run(Bus::default(), &GEPRC, 0x76).err().unwrap());
    assert_eq!(addr, 0x76);
    // dps310 then bmp280 at 0x76, then both at 0x77.
    assert_eq!(bus.seen, [0x76, 0x77]);
    // Something at the address that is neither chip is not taken.
    let other = Bus::default().with(0x76, &[(0x0D, 0x55), (0xD0, 0x60)]);
    assert!(run(other, &GEPRC, 0x76).is_err());
}

#[test]
fn a_chip_still_booting_is_not_taken_and_is_found_on_a_later_round() {
    // The DPS310's coefficients not ready yet (MEAS_CFG 0): this round fails.
    let booting = Bus::default().with(0x76, &[(dps310::PRODUCT_ID, dps310::PRODUCT_ID_VALUE)]);
    let (mut bus, _) = bus_of(run(booting, &GEPRC, 0x76).err().unwrap());
    bus.chips[0].regs[usize::from(dps310::MEAS_CFG)] = 0xC0;
    assert_eq!(run(bus, &GEPRC, 0x76).ok().unwrap().id(), "dps310");
}

#[test]
fn unknown_and_empty_candidates_are_skipped() {
    let d = run(
        Bus::default().bmp280(0x76),
        &["", "no-such-baro", "bmp280"],
        0x76,
    )
    .ok()
    .unwrap();
    assert_eq!(d.id(), "bmp280");
    assert!(run(Bus::default().bmp280(0x76), &[], 0x76).is_err());
}
