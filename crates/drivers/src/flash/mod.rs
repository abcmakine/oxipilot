// SPDX-License-Identifier: GPL-3.0-or-later
//! NOR flash chips for the flight log (ADR-0013), and the adapter that
//! presents one as the HAL's `Storage` (`Region::Log`).
//!
//! A [`Flash`] driver only issues commands: program and erase return as soon
//! as the chip has the command, and [`Flash::busy`] says when it is done.
//! [`FlashStorage`] waits for `busy` before each command. That wait can be
//! long (a 64 KB erase takes ~150 ms, up to 2 s), so it belongs to the
//! lowest-priority context there is (the firmware runs the log writer in
//! thread mode, below every other task), never to the control loop.

pub mod w25q;

use oxi_hal::ErrorKind;
use oxi_hal::storage::{Region, Storage, check_range};

use crate::DriverError;

/// Program page size of SPI NOR chips, bytes.
pub const PAGE: u32 = 256;
/// Erase unit used for the log (64 KB block erase).
pub const BLOCK: u32 = 64 * 1024;

/// A NOR flash chip.
pub trait Flash {
    /// Identifies the chip (JEDEC id) and learns its size.
    ///
    /// # Errors
    /// Bus error or an unknown chip.
    fn init(&mut self) -> Result<(), DriverError>;

    /// Size in bytes (0 before `init`).
    fn capacity(&self) -> u32;

    /// A program or erase is still running.
    ///
    /// # Errors
    /// Bus error.
    fn busy(&mut self) -> Result<bool, DriverError>;

    /// Reads `buf.len()` bytes at `addr`. Call only when not busy.
    ///
    /// # Errors
    /// Bus error.
    fn read(&mut self, addr: u32, buf: &mut [u8]) -> Result<(), DriverError>;

    /// Starts programming `data` at `addr`, within one page. Call only
    /// when not busy.
    ///
    /// # Errors
    /// Bus error.
    fn program(&mut self, addr: u32, data: &[u8]) -> Result<(), DriverError>;

    /// Starts erasing the 64 KB block at `addr`. Call only when not busy.
    ///
    /// # Errors
    /// Bus error.
    fn erase_block(&mut self, addr: u32) -> Result<(), DriverError>;
}

/// Gives up waiting for a chip that never finishes (~3 s at 1 us polls
/// is far above the 2 s worst block erase).
const BUSY_SPINS: u32 = 3_000_000;

/// A [`Flash`] as the HAL's `Storage`: the whole chip is `Region::Log`
/// (parameters live in the MCU's flash), erase unit 64 KB.
pub struct FlashStorage<F> {
    chip: F,
}

impl<F: Flash> FlashStorage<F> {
    /// Wraps an initialised chip.
    pub const fn new(chip: F) -> Self {
        Self { chip }
    }

    /// The chip back.
    pub fn into_inner(self) -> F {
        self.chip
    }

    fn wait(&mut self) -> Result<(), ErrorKind> {
        for _ in 0..BUSY_SPINS {
            if !self.chip.busy().map_err(|_| ErrorKind::Hardware)? {
                return Ok(());
            }
        }
        Err(ErrorKind::Timeout)
    }

    fn log_only(region: Region) -> Result<(), ErrorKind> {
        if region == Region::Log {
            Ok(())
        } else {
            Err(ErrorKind::Unsupported)
        }
    }
}

impl<F: Flash> Storage for FlashStorage<F> {
    type Error = ErrorKind;

    fn capacity(&self, region: Region) -> u32 {
        if region == Region::Log {
            self.chip.capacity()
        } else {
            0
        }
    }

    fn erase_size(&self, _region: Region) -> u32 {
        BLOCK
    }

    fn read(&mut self, region: Region, offset: u32, buf: &mut [u8]) -> Result<(), ErrorKind> {
        Self::log_only(region)?;
        check_range(self.chip.capacity(), offset, buf.len())?;
        self.wait()?;
        self.chip.read(offset, buf).map_err(|_| ErrorKind::Hardware)
    }

    fn write(&mut self, region: Region, offset: u32, data: &[u8]) -> Result<(), ErrorKind> {
        Self::log_only(region)?;
        check_range(self.chip.capacity(), offset, data.len())?;
        let mut addr = offset;
        let mut rest = data;
        while !rest.is_empty() {
            // Up to the end of the current page.
            let room = (PAGE - addr % PAGE) as usize;
            let (now, later) = rest.split_at(room.min(rest.len()));
            self.wait()?;
            self.chip
                .program(addr, now)
                .map_err(|_| ErrorKind::Hardware)?;
            addr += u32::try_from(now.len()).unwrap_or(PAGE);
            rest = later;
        }
        Ok(())
    }

    fn erase(&mut self, region: Region, offset: u32, len: u32) -> Result<(), ErrorKind> {
        Self::log_only(region)?;
        if !offset.is_multiple_of(BLOCK) || !len.is_multiple_of(BLOCK) {
            return Err(ErrorKind::Misaligned);
        }
        check_range(self.chip.capacity(), offset, len as usize)?;
        let mut a = offset;
        while a < offset + len {
            self.wait()?;
            self.chip.erase_block(a).map_err(|_| ErrorKind::Hardware)?;
            a += BLOCK;
        }
        // Done when it returns, as the Storage contract expects.
        self.wait()
    }
}

#[cfg(test)]
pub(crate) mod model {
    //! A NOR chip in memory: erased = 0xFF, programming only clears bits,
    //! commands while busy are refused, busy for a few polls.
    use super::{BLOCK, Flash, PAGE};
    use crate::DriverError;

    pub struct NorModel {
        pub mem: Vec<u8>,
        pub busy_polls: u32,
        pub misuse: u32,
    }

    impl NorModel {
        pub fn new(size: usize) -> Self {
            Self {
                mem: vec![0xFF; size],
                busy_polls: 0,
                misuse: 0,
            }
        }

        fn check_idle(&mut self) {
            if self.busy_polls > 0 {
                self.misuse += 1;
            }
        }
    }

    impl Flash for NorModel {
        fn init(&mut self) -> Result<(), DriverError> {
            Ok(())
        }
        fn capacity(&self) -> u32 {
            u32::try_from(self.mem.len()).unwrap()
        }
        fn busy(&mut self) -> Result<bool, DriverError> {
            let b = self.busy_polls > 0;
            self.busy_polls = self.busy_polls.saturating_sub(1);
            Ok(b)
        }
        fn read(&mut self, addr: u32, buf: &mut [u8]) -> Result<(), DriverError> {
            self.check_idle();
            let a = addr as usize;
            buf.copy_from_slice(&self.mem[a..a + buf.len()]);
            Ok(())
        }
        fn program(&mut self, addr: u32, data: &[u8]) -> Result<(), DriverError> {
            self.check_idle();
            assert!(
                addr % PAGE + u32::try_from(data.len()).unwrap() <= PAGE,
                "page crossed"
            );
            let a = addr as usize;
            for (m, &d) in self.mem[a..a + data.len()].iter_mut().zip(data) {
                *m &= d;
            }
            self.busy_polls = 2;
            Ok(())
        }
        fn erase_block(&mut self, addr: u32) -> Result<(), DriverError> {
            self.check_idle();
            assert_eq!(addr % BLOCK, 0);
            let a = addr as usize;
            self.mem[a..a + BLOCK as usize].fill(0xFF);
            self.busy_polls = 5;
            Ok(())
        }
    }
}

#[cfg(test)]
mod tests {
    use super::model::NorModel;
    use super::*;

    fn storage() -> FlashStorage<NorModel> {
        FlashStorage::new(NorModel::new(4 * BLOCK as usize))
    }

    #[test]
    fn a_write_across_pages_reads_back_and_never_crosses_a_page() {
        let mut s = storage();
        let data: Vec<u8> = (0..700u32).map(|i| (i * 13).to_le_bytes()[0]).collect();
        s.write(Region::Log, 200, &data).unwrap();
        let mut back = vec![0u8; 700];
        s.read(Region::Log, 200, &mut back).unwrap();
        assert_eq!(back, data);
        assert_eq!(s.into_inner().misuse, 0, "no command while busy");
    }

    #[test]
    fn erase_is_block_aligned_and_waits_until_done() {
        let mut s = storage();
        s.write(Region::Log, 0, &[0u8; 16]).unwrap();
        assert_eq!(s.erase(Region::Log, 100, BLOCK), Err(ErrorKind::Misaligned));
        s.erase(Region::Log, 0, BLOCK).unwrap();
        let mut b = [0u8; 16];
        s.read(Region::Log, 0, &mut b).unwrap();
        assert_eq!(b, [0xFF; 16]);
        assert_eq!(s.into_inner().misuse, 0);
    }

    #[test]
    fn only_the_log_region_exists_on_the_chip() {
        let mut s = storage();
        assert_eq!(s.capacity(Region::Params), 0);
        assert_eq!(
            s.write(Region::Params, 0, &[1]),
            Err(ErrorKind::Unsupported)
        );
    }

    #[test]
    fn the_flight_log_policy_runs_on_a_flash_chip() {
        use oxi_log::store::{Appended, FlightWriter};
        let mut w = FlightWriter::open(storage(), 1).unwrap().unwrap();
        let mut frame = [0u8; 64];
        let n = oxi_log::write_note(oxi_log::NoteReason::Dropped, 7, &mut frame).unwrap();
        for _ in 0..100 {
            assert_eq!(w.append(&frame[..n], false).unwrap(), Appended::Written);
        }
        assert_eq!(w.into_inner().into_inner().misuse, 0);
    }
}
