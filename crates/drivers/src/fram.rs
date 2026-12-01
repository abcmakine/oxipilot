// SPDX-License-Identifier: BSD-3-Clause
//! SPI FRAM (ferroelectric RAM) for the parameter store (ADR-0034 on a
//! board whose MCU keeps no parameter sectors, DL306).
//!
//! Two families, from their public datasheets: Cypress/Infineon (formerly
//! Ramtron) FM25V and Fujitsu MB85RS. The chip is identified by its
//! device id (`0x9F`) and its size comes from the id's density field, so
//! a board file names only the bus and the chip select.
//!
//! Commands: `0x9F` read id, `0x06` write enable, `0x03` read, `0x02`
//! write; an address of two bytes up to 64 KB, three above. A write is
//! complete when its chip select rises (no busy flag, no erase), and the
//! chip clears its write enable after every write, so each write sends
//! its own write enable.
//!
//! [`SlotStore`] keeps the two slots of `oxi_params::store` in the chip
//! with a copy in RAM: the store logic reads the copy (it wants the
//! slot's bytes as a slice, as memory-mapped flash gives them), and every
//! erase or word written is read back from the chip into the copy and
//! compared, so the copy is always what the chip holds and a write the
//! chip did not keep fails as a flash error would.

use oxi_hal::spi::{Operation, SpiDevice};
use oxi_params::store::{self, Flash};

use crate::DriverError;

const READ_ID: u8 = 0x9F;
const WRITE_ENABLE: u8 = 0x06;
const READ: u8 = 0x03;
const WRITE: u8 = 0x02;
/// JEDEC continuation code (the maker's id is in a later bank).
const CONTINUATION: u8 = 0x7F;
/// Cypress/Infineon (Ramtron), after six continuation codes.
pub const CYPRESS: u8 = 0xC2;
/// Fujitsu, followed by one continuation code.
pub const FUJITSU: u8 = 0x04;
/// Bytes of the id read (Cypress sends nine, Fujitsu four).
pub const ID_LEN: usize = 9;
/// Bytes an erase writes and reads back per transaction.
const CHUNK: usize = 64;

/// An identified chip.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Chip {
    /// JEDEC maker id ([`CYPRESS`], [`FUJITSU`]).
    pub maker: u8,
    /// Bytes.
    pub size: u32,
}

impl Chip {
    /// Address bytes of a command: two up to 64 KB, three above.
    #[must_use]
    pub const fn addr_bytes(self) -> usize {
        if self.size > 0x1_0000 { 3 } else { 2 }
    }

    /// The maker's name, for a status line.
    #[must_use]
    pub const fn maker_name(self) -> &'static str {
        match self.maker {
            CYPRESS => "Cypress",
            FUJITSU => "Fujitsu",
            _ => "?",
        }
    }
}

/// The chip an id read names, or `None` for anything else (no chip, a
/// broken bus, an unknown part).
///
/// - Cypress FM25V: six `0x7F`, `0xC2`, then the family in bits 7..5
///   (`001`) and the density in bits 4..0 (1 = 128 Kbit ... 5 = 2 Mbit):
///   8 KB << density. The FM25V02A of a Cube reads `C2 22 08`: 32 KB.
/// - Fujitsu MB85RS: `0x04`, `0x7F`, then the density in bits 4..0 of the
///   next byte (3 = 64 Kbit, 5 = 256 Kbit, 7 = 1 Mbit): 1 KB << density.
#[must_use]
pub fn identify(id: &[u8; ID_LEN]) -> Option<Chip> {
    if id[0] == FUJITSU && id[1] == CONTINUATION {
        let d = id[2] & 0x1F;
        return (3..=10).contains(&d).then_some(Chip {
            maker: FUJITSU,
            size: 1024 << d,
        });
    }
    let banked = id[..6].iter().all(|&b| b == CONTINUATION);
    if banked && id[6] == CYPRESS && id[7] >> 5 == 1 {
        let d = id[7] & 0x1F;
        return (1..=6).contains(&d).then_some(Chip {
            maker: CYPRESS,
            size: 8192 << d,
        });
    }
    None
}

/// An FRAM chip behind an SPI device (its chip select is the device's).
pub struct Fram<B> {
    bus: B,
    chip: Option<Chip>,
}

impl<B: SpiDevice> Fram<B> {
    /// The chip behind `bus`; does not touch the bus.
    pub const fn new(bus: B) -> Self {
        Self { bus, chip: None }
    }

    /// The bus back.
    pub fn release(self) -> B {
        self.bus
    }

    /// Reads the device id (`0x9F`).
    ///
    /// # Errors
    /// Bus error.
    pub fn read_id(&mut self) -> Result<[u8; ID_LEN], DriverError> {
        let mut id = [0u8; ID_LEN];
        self.bus
            .transaction(&mut [Operation::Write(&[READ_ID]), Operation::Read(&mut id)])
            .map_err(DriverError::spi)?;
        Ok(id)
    }

    /// Identifies the chip and learns its size.
    ///
    /// # Errors
    /// Bus error, or [`DriverError::WhoAmI`] with the first byte that is
    /// not a continuation code when the id names no known chip.
    pub fn init(&mut self) -> Result<Chip, DriverError> {
        let id = self.read_id()?;
        let chip = identify(&id).ok_or(DriverError::WhoAmI {
            expected: CYPRESS,
            got: id
                .iter()
                .copied()
                .find(|&b| b != CONTINUATION)
                .unwrap_or(CONTINUATION),
        })?;
        self.chip = Some(chip);
        Ok(chip)
    }

    /// The chip found by [`init`](Self::init).
    #[must_use]
    pub const fn chip(&self) -> Option<Chip> {
        self.chip
    }

    /// The command bytes and their length: command, then the address,
    /// most significant byte first; `None` outside the chip.
    fn header(&self, cmd: u8, addr: u32, len: usize) -> Result<([u8; 4], usize), DriverError> {
        let chip = self.chip.ok_or(DriverError::NotInitialized)?;
        let end = u64::from(addr) + len as u64;
        if end > u64::from(chip.size) {
            return Err(DriverError::OutOfRange);
        }
        let a = addr.to_be_bytes();
        Ok(if chip.addr_bytes() == 3 {
            ([cmd, a[1], a[2], a[3]], 4)
        } else {
            ([cmd, a[2], a[3], 0], 3)
        })
    }

    /// Reads `buf.len()` bytes at `addr`.
    ///
    /// # Errors
    /// Bus error; [`DriverError::NotInitialized`] before
    /// [`init`](Self::init); [`DriverError::OutOfRange`] past the chip.
    pub fn read(&mut self, addr: u32, buf: &mut [u8]) -> Result<(), DriverError> {
        let (h, n) = self.header(READ, addr, buf.len())?;
        self.bus
            .transaction(&mut [Operation::Write(&h[..n]), Operation::Read(buf)])
            .map_err(DriverError::spi)
    }

    /// Writes `data` at `addr` (complete when this returns).
    ///
    /// # Errors
    /// As [`read`](Self::read).
    pub fn write(&mut self, addr: u32, data: &[u8]) -> Result<(), DriverError> {
        let (h, n) = self.header(WRITE, addr, data.len())?;
        self.bus.write(&[WRITE_ENABLE]).map_err(DriverError::spi)?;
        self.bus
            .transaction(&mut [Operation::Write(&h[..n]), Operation::Write(data)])
            .map_err(DriverError::spi)
    }
}

/// Where the two slots lie in a chip of `size` bytes: slot 0 at the
/// start, slot 1 right after it (the chip is the parameter partition, as
/// PX4 uses the whole FRAM for its parameters). `None` when two slots of
/// `slot_len` bytes do not fit.
#[must_use]
pub fn slot_origins(size: u32, slot_len: usize) -> Option<[u32; 2]> {
    let len = u32::try_from(slot_len).ok()?;
    (len > 0 && len.checked_mul(2)? <= size).then_some([0, len])
}

/// The two slots of the parameter store in an FRAM, with their RAM copy
/// (see the module text). Every slot has the copy's length.
pub struct SlotStore<'m, B> {
    fram: Fram<B>,
    at: [u32; 2],
    copy: [&'m mut [u8]; 2],
}

impl<'m, B: SpiDevice> SlotStore<'m, B> {
    /// Places the slots in the initialised `fram` (sized `copy[0].len()`,
    /// both copies the same length) and reads both into `copy`.
    ///
    /// # Errors
    /// [`DriverError::NotInitialized`] before `Fram::init`;
    /// [`DriverError::OutOfRange`] when two slots do not fit in `size`
    /// bytes of the chip (the chip's own size, or less when the board
    /// says so); a bus error.
    pub fn open(
        mut fram: Fram<B>,
        size: u32,
        copy: [&'m mut [u8]; 2],
    ) -> Result<Self, DriverError> {
        let chip = fram.chip().ok_or(DriverError::NotInitialized)?;
        let len = copy[0].len();
        if copy[1].len() != len {
            return Err(DriverError::OutOfRange);
        }
        let at = slot_origins(size.min(chip.size), len).ok_or(DriverError::OutOfRange)?;
        let [c0, c1] = copy;
        fram.read(at[0], c0)?;
        fram.read(at[1], c1)?;
        Ok(Self {
            fram,
            at,
            copy: [c0, c1],
        })
    }

    /// The chip back.
    pub fn release(self) -> Fram<B> {
        self.fram
    }

    /// Writes `data` at `offset` of `slot`, reads it back into the copy
    /// and compares.
    fn put(&mut self, slot: usize, offset: usize, data: &[u8]) -> Result<(), ()> {
        let at = *self.at.get(slot).ok_or(())?;
        let copy = self.copy.get_mut(slot).ok_or(())?;
        let back = copy.get_mut(offset..offset + data.len()).ok_or(())?;
        let addr = at + u32::try_from(offset).map_err(|_| ())?;
        let wrote = self.fram.write(addr, data);
        // Read back whatever happened, so the copy stays the chip's.
        let read = self.fram.read(addr, back);
        match (wrote, read) {
            (Ok(()), Ok(())) if back == data => Ok(()),
            (_, Ok(())) => Err(()),
            // The copy is unknown now: make it read as no valid slot.
            (_, Err(_)) => {
                back.fill(0);
                Err(())
            }
        }
    }
}

impl<B: SpiDevice> Flash for SlotStore<'_, B> {
    /// An FRAM writes single bytes; the store's word is its unit.
    fn unit(&self) -> usize {
        4
    }

    fn slot_len(&self, slot: usize) -> usize {
        self.copy.get(slot).map_or(0, |c| c.len())
    }

    fn read(&self, slot: usize) -> Option<&[u8]> {
        Some(self.copy.get(slot).map_or(&[], |c| &c[..]))
    }

    fn erase(&mut self, slot: usize) -> Result<(), store::FlashError> {
        let len = self.copy.get(slot).ok_or(store::FlashError::Erase)?.len();
        let ff = [0xFFu8; CHUNK];
        let mut off = 0;
        while off < len {
            let n = CHUNK.min(len - off);
            self.put(slot, off, &ff[..n])
                .map_err(|()| store::FlashError::Erase)?;
            off += n;
        }
        Ok(())
    }

    fn program(
        &mut self,
        slot: usize,
        offset: usize,
        data: &[u8],
    ) -> Result<(), store::FlashError> {
        if !offset.is_multiple_of(4) || data.len() != 4 {
            return Err(store::FlashError::Program);
        }
        self.put(slot, offset, data)
            .map_err(|()| store::FlashError::Program)
    }
}

/// What a slot of the FRAM held at boot, for the status line.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum SlotState {
    /// Every byte erased (`0xFF`): never written by us.
    Empty,
    /// The slot loaded, with its sequence number.
    Loaded(u32),
    /// Our commit mark, not loaded (an older save, or a record that does
    /// not check), with its sequence number.
    NotLoaded(u32),
    /// Our open mark without the commit: a save that was cut.
    Cut,
    /// Anything else (another autopilot's data).
    Other,
}

/// What `slot` holds, from its trailer's last words (the sequence and
/// the magic keep their places in every format; a cut save is the
/// store's own answer, `store::cut_save`) (`loaded`: the slot
/// boot chose to read).
#[must_use]
pub fn slot_state(slot: &[u8], loaded: bool) -> SlotState {
    let word = |from_end: usize| {
        slot.len()
            .checked_sub(from_end)
            .and_then(|i| slot.get(i..i + 4))
            .map_or(0, |b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
    };
    if slot.iter().all(|&b| b == 0xFF) {
        SlotState::Empty
    } else if word(4) == store::SLOT_MAGIC {
        let seq = word(12);
        if loaded {
            SlotState::Loaded(seq)
        } else {
            SlotState::NotLoaded(seq)
        }
    } else if store::cut_save(slot) {
        SlotState::Cut
    } else {
        SlotState::Other
    }
}

#[cfg(test)]
mod tests;
