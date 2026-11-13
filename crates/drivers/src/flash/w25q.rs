// SPDX-License-Identifier: GPL-3.0-or-later
//! Winbond W25Q SPI NOR flash (W25Q16..W25Q256 family; 3-byte addressing,
//! so up to 16 MB), from the public datasheet.
//!
//! Commands: `0x9F` JEDEC id, `0x05` status 1 (bit 0 = busy), `0x06`
//! write enable, `0x03` read, `0x02` page program, `0xD8` 64 KB block
//! erase. Program and erase return once the command is sent; the chip is
//! busy until done.

use oxi_hal::spi::{Operation, SpiDevice};

use crate::DriverError;
use crate::flash::Flash;
use core_types::SensorId;

const JEDEC_ID: u8 = 0x9F;
const READ_STATUS1: u8 = 0x05;
const WRITE_ENABLE: u8 = 0x06;
const READ: u8 = 0x03;
const PAGE_PROGRAM: u8 = 0x02;
const BLOCK_ERASE_64K: u8 = 0xD8;
/// JEDEC manufacturer id of Winbond.
pub const WINBOND: u8 = 0xEF;

/// W25Q driver.
pub struct Driver<B> {
    bus: B,
    capacity: u32,
}

impl<B: SpiDevice> Driver<B> {
    /// The chip behind `bus` (chip select is the device's); does not touch
    /// the bus. `_sensor` keeps the constructor uniform across drivers.
    pub const fn new(bus: B, _sensor: SensorId) -> Self {
        Self { bus, capacity: 0 }
    }

    /// The bus back.
    pub fn release(self) -> B {
        self.bus
    }

    fn cmd(&mut self, c: u8) -> Result<(), DriverError> {
        self.bus.write(&[c]).map_err(DriverError::spi)
    }

    fn addr(c: u8, a: u32) -> [u8; 4] {
        let b = a.to_be_bytes();
        [c, b[1], b[2], b[3]]
    }
}

impl<B: SpiDevice> Flash for Driver<B> {
    fn init(&mut self) -> Result<(), DriverError> {
        let mut id = [0u8; 3];
        self.bus
            .transaction(&mut [Operation::Write(&[JEDEC_ID]), Operation::Read(&mut id)])
            .map_err(DriverError::spi)?;
        // Capacity code 0x14 (1 MB) .. 0x18 (16 MB): 3-byte addressing.
        if id[0] != WINBOND || !(0x14..=0x18).contains(&id[2]) {
            return Err(DriverError::WhoAmI {
                expected: WINBOND,
                got: id[0],
            });
        }
        self.capacity = 1 << id[2];
        Ok(())
    }

    fn capacity(&self) -> u32 {
        self.capacity
    }

    fn busy(&mut self) -> Result<bool, DriverError> {
        let mut s = [0u8; 1];
        self.bus
            .transaction(&mut [Operation::Write(&[READ_STATUS1]), Operation::Read(&mut s)])
            .map_err(DriverError::spi)?;
        Ok(s[0] & 1 != 0)
    }

    fn read(&mut self, addr: u32, buf: &mut [u8]) -> Result<(), DriverError> {
        self.bus
            .transaction(&mut [
                Operation::Write(&Self::addr(READ, addr)),
                Operation::Read(buf),
            ])
            .map_err(DriverError::spi)
    }

    fn program(&mut self, addr: u32, data: &[u8]) -> Result<(), DriverError> {
        self.cmd(WRITE_ENABLE)?;
        self.bus
            .transaction(&mut [
                Operation::Write(&Self::addr(PAGE_PROGRAM, addr)),
                Operation::Write(data),
            ])
            .map_err(DriverError::spi)
    }

    fn erase_block(&mut self, addr: u32) -> Result<(), DriverError> {
        self.cmd(WRITE_ENABLE)?;
        self.bus
            .write(&Self::addr(BLOCK_ERASE_64K, addr))
            .map_err(DriverError::spi)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::trace::TraceSpi;

    #[test]
    fn a_w25q128_is_recognised_as_16_mb() {
        let trace = "> R 0x9F -> 0xEF 0x40 0x18\n";
        let mut d = Driver::new(TraceSpi::new(trace, 0x00), SensorId(0));
        assert_eq!(d.init(), Ok(()));
        assert_eq!(d.capacity(), 16 * 1024 * 1024);
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn another_chip_is_refused() {
        let trace = "> R 0x9F -> 0xC2 0x20 0x18\n";
        let mut d = Driver::new(TraceSpi::new(trace, 0x00), SensorId(0));
        assert_eq!(
            d.init(),
            Err(DriverError::WhoAmI {
                expected: WINBOND,
                got: 0xC2
            })
        );
    }
}
