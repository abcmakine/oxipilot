// SPDX-License-Identifier: BSD-3-Clause
//! FRAM identification, addressing, and the two-slot store on a simulated
//! chip that can lose power after any byte.

#![allow(
    clippy::cast_possible_truncation,
    reason = "small test sizes and addresses"
)]

extern crate std;

use std::vec;
use std::vec::Vec;

use oxi_hal::spi::{ErrorKind, ErrorType, Operation, SpiDevice};
use oxi_params::store::{self, Flash, Format, Layout, Region, SaveError};
use oxi_params::{Convert, ParamDef, ParamId, ParamSet, ParamValue};

use super::*;

const FM25V02A: [u8; ID_LEN] = [0x7F, 0x7F, 0x7F, 0x7F, 0x7F, 0x7F, 0xC2, 0x22, 0x08];
const FM25V10: [u8; ID_LEN] = [0x7F, 0x7F, 0x7F, 0x7F, 0x7F, 0x7F, 0xC2, 0x24, 0x00];
const MB85RS256B: [u8; ID_LEN] = [0x04, 0x7F, 0x05, 0x09, 0, 0, 0, 0, 0];

/// An FRAM chip as its datasheet describes it: id, write-enable latch
/// cleared after every write, two or three address bytes by size. After
/// `budget` bytes written the power is gone: the next byte is not stored
/// and every transaction from then on fails.
struct SimChip {
    mem: Vec<u8>,
    id: [u8; ID_LEN],
    wel: bool,
    budget: usize,
    /// The budget ran out during a write: the power is gone.
    dead: bool,
    /// Address of every write command, for the addressing tests.
    writes: Vec<u32>,
    /// Write commands sent without a write enable before them.
    unlatched: usize,
}

impl SimChip {
    fn new(id: [u8; ID_LEN]) -> Self {
        let size = identify(&id).map_or(0, |c| c.size as usize);
        Self {
            // A chip that held another autopilot's data: not erased.
            mem: (0..size).map(|i| (i * 7 + 3) as u8).collect(),
            id,
            wel: false,
            budget: usize::MAX,
            dead: false,
            writes: Vec::new(),
            unlatched: 0,
        }
    }

    fn addr_bytes(&self) -> usize {
        if self.mem.len() > 0x1_0000 { 3 } else { 2 }
    }

    /// The same cells after a power cycle.
    fn reboot(&self) -> Self {
        Self {
            mem: self.mem.clone(),
            id: self.id,
            wel: false,
            budget: usize::MAX,
            dead: false,
            writes: Vec::new(),
            unlatched: 0,
        }
    }
}

impl ErrorType for SimChip {
    type Error = ErrorKind;
}

impl SpiDevice for SimChip {
    fn transaction(&mut self, ops: &mut [Operation<'_, u8>]) -> Result<(), ErrorKind> {
        if self.dead {
            return Err(ErrorKind::Other);
        }
        let Some(Operation::Write(cmd)) = ops.first() else {
            return Err(ErrorKind::Other);
        };
        let cmd: Vec<u8> = cmd.to_vec();
        let n = self.addr_bytes();
        let addr = || {
            cmd[1..=n]
                .iter()
                .fold(0usize, |a, &b| (a << 8) | usize::from(b))
        };
        match (cmd[0], &mut ops[1..]) {
            (0x9F, [Operation::Read(r)]) => {
                for (i, b) in r.iter_mut().enumerate() {
                    *b = self.id.get(i).copied().unwrap_or(0);
                }
            }
            (0x06, []) => self.wel = true,
            (0x03, [Operation::Read(r)]) if cmd.len() == n + 1 => {
                let a = addr();
                for (i, b) in r.iter_mut().enumerate() {
                    *b = self.mem[(a + i) % self.mem.len()];
                }
            }
            (0x02, [Operation::Write(w)]) if cmd.len() == n + 1 => {
                let a = addr();
                self.writes.push(a as u32);
                if !self.wel {
                    self.unlatched += 1;
                    return Ok(());
                }
                self.wel = false;
                for (i, &b) in w.iter().enumerate() {
                    if self.budget == 0 {
                        self.dead = true;
                        return Err(ErrorKind::Other);
                    }
                    self.budget -= 1;
                    let at = (a + i) % self.mem.len();
                    self.mem[at] = b;
                }
            }
            _ => return Err(ErrorKind::Other),
        }
        Ok(())
    }
}

#[test]
fn the_cube_fm25v02a_is_a_32_kb_cypress_chip_with_two_address_bytes() {
    let c = identify(&FM25V02A).unwrap();
    assert_eq!(
        c,
        Chip {
            maker: CYPRESS,
            size: 32 * 1024
        }
    );
    assert_eq!(c.addr_bytes(), 2);
}

#[test]
fn the_size_comes_from_the_density_field() {
    assert_eq!(identify(&FM25V10).map(|c| c.size), Some(128 * 1024));
    assert_eq!(identify(&FM25V10).map(Chip::addr_bytes), Some(3));
    assert_eq!(
        identify(&MB85RS256B),
        Some(Chip {
            maker: FUJITSU,
            size: 32 * 1024
        })
    );
    let mb85rs1mt = [0x04, 0x7F, 0x27, 0x03, 0, 0, 0, 0, 0];
    assert_eq!(identify(&mb85rs1mt).map(|c| c.size), Some(128 * 1024));
}

#[test]
fn no_chip_or_another_chip_is_not_an_fram() {
    assert_eq!(identify(&[0xFF; ID_LEN]), None);
    assert_eq!(identify(&[0x00; ID_LEN]), None);
    // A Winbond NOR flash answers the same command.
    assert_eq!(identify(&[0xEF, 0x40, 0x18, 0, 0, 0, 0, 0, 0]), None);
    // Cypress, but not the FM25V family.
    let mut other = FM25V02A;
    other[7] = 0x42;
    assert_eq!(identify(&other), None);
    // A density no chip has.
    let mut big = FM25V02A;
    big[7] = 0x3F;
    assert_eq!(identify(&big), None);
}

#[test]
fn an_unknown_answer_is_reported_with_the_byte_read() {
    let mut f = Fram::new(SimChip::new([
        0x7F, 0x7F, 0x7F, 0x7F, 0x7F, 0x7F, 0x51, 0, 0,
    ]));
    assert_eq!(
        f.init(),
        Err(DriverError::WhoAmI {
            expected: CYPRESS,
            got: 0x51
        })
    );
    assert_eq!(f.chip(), None);
    let mut b = [0u8; 4];
    assert_eq!(f.read(0, &mut b), Err(DriverError::NotInitialized));
}

#[test]
fn a_write_reads_back_and_sends_its_own_write_enable() {
    let mut f = Fram::new(SimChip::new(FM25V02A));
    f.init().unwrap();
    f.write(0x1234, &[1, 2, 3]).unwrap();
    f.write(0x7FFD, &[9, 8, 7]).unwrap();
    let mut b = [0u8; 3];
    f.read(0x1234, &mut b).unwrap();
    assert_eq!(b, [1, 2, 3]);
    f.read(0x7FFD, &mut b).unwrap();
    assert_eq!(b, [9, 8, 7]);
    let chip = f.release();
    assert_eq!(chip.unlatched, 0);
    assert_eq!(chip.writes, vec![0x1234, 0x7FFD]);
}

#[test]
fn a_large_chip_is_addressed_with_three_bytes() {
    let mut f = Fram::new(SimChip::new(FM25V10));
    f.init().unwrap();
    f.write(0x1_2345, &[0xAB]).unwrap();
    let mut b = [0u8; 1];
    f.read(0x1_2345, &mut b).unwrap();
    assert_eq!(b, [0xAB]);
    assert_eq!(f.release().mem[0x1_2345], 0xAB);
}

#[test]
fn nothing_past_the_chip_is_read_or_written() {
    let mut f = Fram::new(SimChip::new(FM25V02A));
    f.init().unwrap();
    assert_eq!(f.write(0x7FFE, &[1, 2, 3]), Err(DriverError::OutOfRange));
    let mut b = [0u8; 2];
    assert_eq!(f.read(u32::MAX, &mut b), Err(DriverError::OutOfRange));
    assert!(f.release().writes.is_empty());
}

#[test]
fn two_slots_must_fit_the_chip() {
    assert_eq!(slot_origins(32 * 1024, 4656), Some([0, 4656]));
    assert_eq!(slot_origins(9311, 4656), None);
    assert_eq!(slot_origins(9312, 4656), Some([0, 4656]));
    assert_eq!(slot_origins(32 * 1024, 0), None);
}

// --- The store on the chip ---

static DEFS: [ParamDef; 1] = [ParamDef {
    name: "RTL_RETURN_ALT",
    default: ParamValue::F32(10.0),
    min: 2.0,
    max: 120.0,
    disarmed_only: false,
    unit: "m",
    doc: "test",
    convert: Convert::Same,
}];

/// Slot length and records as small as the logic allows, so every cut
/// point can be tried.
const SLOT: usize = 160;
const LAYOUT: Layout = [Region::new(0, 56), Region::new(56, 56)];

fn payload(alt: f32) -> Vec<u8> {
    let mut t = ParamSet::new(&DEFS);
    t.set(
        &ParamId::from_name("RTL_RETURN_ALT"),
        ParamValue::F32(alt),
        false,
    )
    .unwrap();
    let mut b = vec![0xFFu8; 112];
    assert!(t.encode(&mut b[..56]) > 0);
    b
}

/// What a boot loads: the selection and the stored altitude, if any.
fn boot(chip: SimChip) -> (Format, Option<f32>, SimChip) {
    let mut f = Fram::new(chip);
    f.init().unwrap();
    let (mut a, mut b) = ([0u8; SLOT], [0u8; SLOT]);
    let s = SlotStore::open(f, 32 * 1024, [&mut a, &mut b]).unwrap();
    let sel = store::select(&s, store::F15G_LAYOUT);
    let mut t = ParamSet::new(&DEFS);
    let alt = match t.load(sel.records[0].bytes(s.read(sel.slot).unwrap_or(&[]))) {
        Ok(_) => match t.get(0) {
            Some(ParamValue::F32(v)) => Some(v),
            _ => None,
        },
        Err(_) => None,
    };
    (sel.format, alt, s.release().release())
}

fn save_on(chip: SimChip, alt: f32) -> (Result<store::Selection, SaveError>, SimChip) {
    let mut f = Fram::new(chip);
    f.init().unwrap();
    let (mut a, mut b) = ([0u8; SLOT], [0u8; SLOT]);
    let mut s = SlotStore::open(f, 32 * 1024, [&mut a, &mut b]).unwrap();
    let r = store::save(&mut s, store::F15G_LAYOUT, &payload(alt), LAYOUT, true);
    (r, s.release().release())
}

#[test]
fn another_autopilots_data_loads_as_nothing_stored() {
    let (format, alt, _) = boot(SimChip::new(FM25V02A));
    assert_eq!(format, Format::Nothing);
    assert_eq!(alt, None);
}

#[test]
fn a_save_survives_a_reset() {
    let (r, chip) = save_on(SimChip::new(FM25V02A), 42.0);
    assert!(r.is_ok());
    let (format, alt, chip) = boot(chip.reboot());
    assert_eq!((format, alt), (Format::Slot, Some(42.0)));
    // Only the two slots at the start of the chip were written.
    assert!(
        chip.mem[2 * SLOT..]
            .iter()
            .enumerate()
            .all(|(i, &b)| { b == ((i + 2 * SLOT) * 7 + 3) as u8 })
    );
}

#[test]
fn saves_alternate_and_the_newest_loads() {
    let (_, chip) = save_on(SimChip::new(FM25V02A), 20.0);
    let (_, chip) = save_on(chip.reboot(), 30.0);
    let (_, chip) = save_on(chip.reboot(), 40.0);
    assert_eq!(boot(chip.reboot()).1, Some(40.0));
}

#[test]
fn a_power_cut_at_any_byte_keeps_the_table_saved_before() {
    let (_, saved) = save_on(SimChip::new(FM25V02A), 20.0);
    // A save writes the slot's erase (SLOT bytes), then fewer than SLOT
    // bytes of words: every cut point lies below 2 * SLOT.
    let mut cut_points = 0;
    for budget in 0..2 * SLOT {
        let mut chip = saved.reboot();
        chip.budget = budget;
        let (r, cut) = save_on(chip, 30.0);
        let (_, alt, _) = boot(cut.reboot());
        if r.is_ok() {
            assert_eq!(alt, Some(30.0), "budget {budget}");
        } else {
            cut_points += 1;
            assert_eq!(alt, Some(20.0), "budget {budget}");
        }
    }
    assert!(cut_points > SLOT, "the sweep must cut inside the save");
}

#[test]
fn a_chip_that_keeps_no_write_fails_the_save_and_keeps_the_old_table() {
    let (_, saved) = save_on(SimChip::new(FM25V02A), 20.0);
    // Write-protected: the commands arrive, the cells do not change.
    struct Protected(SimChip);
    impl ErrorType for Protected {
        type Error = ErrorKind;
    }
    impl SpiDevice for Protected {
        fn transaction(&mut self, ops: &mut [Operation<'_, u8>]) -> Result<(), ErrorKind> {
            if let Some(Operation::Write(c)) = ops.first()
                && c.first() == Some(&0x06)
            {
                return Ok(());
            }
            self.0.transaction(ops)
        }
    }
    let mut f = Fram::new(Protected(saved.reboot()));
    f.init().unwrap();
    let (mut a, mut b) = ([0u8; SLOT], [0u8; SLOT]);
    let mut s = SlotStore::open(f, 32 * 1024, [&mut a, &mut b]).unwrap();
    let r = store::save(&mut s, store::F15G_LAYOUT, &payload(30.0), LAYOUT, true);
    assert_eq!(r, Err(SaveError::Erase));
    let chip = s.release().release().0;
    assert_eq!(boot(chip.reboot()).1, Some(20.0));
}

#[test]
fn slots_that_do_not_fit_the_chip_are_refused() {
    let mut f = Fram::new(SimChip::new(FM25V02A));
    f.init().unwrap();
    let (mut a, mut b) = ([0u8; SLOT], [0u8; SLOT]);
    // The board says the store has less room than two slots.
    assert!(matches!(
        SlotStore::open(f, (2 * SLOT - 1) as u32, [&mut a, &mut b]),
        Err(DriverError::OutOfRange)
    ));
}

#[test]
fn the_status_line_tells_an_empty_a_saved_a_cut_and_a_foreign_slot_apart() {
    assert_eq!(slot_state(&[0xFF; SLOT], false), SlotState::Empty);
    let (r, chip) = save_on(SimChip::new(FM25V02A), 42.0);
    let sel = r.unwrap();
    let at = sel.slot * SLOT;
    let slot = &chip.mem[at..at + SLOT];
    assert_eq!(slot_state(slot, true), SlotState::Loaded(sel.seq));
    assert_eq!(slot_state(slot, false), SlotState::NotLoaded(sel.seq));
    // The other slot still holds the earlier autopilot's bytes.
    let other = (1 - sel.slot) * SLOT;
    assert_eq!(
        slot_state(&chip.mem[other..other + SLOT], false),
        SlotState::Other
    );
    // A save cut after its open mark, before the commit.
    let mut cut = SimChip::new(FM25V02A);
    cut.budget = SLOT + 4;
    let (r, cut) = save_on(cut, 42.0);
    assert!(r.is_err());
    assert_eq!(slot_state(&cut.mem[..SLOT], false), SlotState::Cut);
}
