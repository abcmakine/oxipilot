// SPDX-License-Identifier: BSD-3-Clause
//! TE MS5611-01BA barometer over SPI (its PS pin low; ADR-0033 BC7f).
//!
//! Not verified on hardware as of 2026-11-26; written from the datasheet
//! MS5611-01BA03 (06/2017), clean room. The chip's commands are the same
//! on both interfaces (reset, PROM read, convert, ADC read); over SPI a
//! command is one byte with the chip selected, and a reply is clocked out
//! in the same selection right after it (PROM: 2 bytes, ADC: 3). SPI mode
//! 0 or 3, at most 20 MHz.
//!
//! The whole chip logic is [`super::ms5611`]'s (identity by PROM CRC,
//! reset only when the PROM does not check out, one temperature per seven
//! pressures, the compensation); this module only carries its commands on
//! an SPI device: [`SpiPort`] turns the I2C driver's write and write-read
//! into one SPI transaction each and ignores the address. A bus fault comes
//! back as an I2C error of kind `Other` ([`DriverError::I2c`]).
//!
//! [`DriverError::I2c`]: crate::DriverError::I2c

use core_types::{BaroSample, SensorId, Timestamp};
use oxi_hal::i2c::{self, ErrorKind};
use oxi_hal::spi::{Operation, SpiDevice};

use crate::DriverError;
use crate::baro::{Baro, BaroCaps, ms5611};

/// An SPI device seen by the I2C driver (address ignored).
pub struct SpiPort<B>(B);

/// An SPI transaction failed.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct SpiFault;

impl i2c::Error for SpiFault {
    fn kind(&self) -> ErrorKind {
        ErrorKind::Other
    }
}

impl<B> i2c::ErrorType for SpiPort<B> {
    type Error = SpiFault;
}

impl<B: SpiDevice> i2c::I2c for SpiPort<B> {
    fn transaction(
        &mut self,
        _address: u8,
        operations: &mut [i2c::Operation<'_>],
    ) -> Result<(), SpiFault> {
        // At most a command and its reply (the I2C driver's write-read).
        let mut ops: [Operation<'_, u8>; 2] = [Operation::DelayNs(0), Operation::DelayNs(0)];
        if operations.len() > ops.len() {
            return Err(SpiFault);
        }
        let mut n = 0;
        for (slot, op) in ops.iter_mut().zip(operations.iter_mut()) {
            *slot = match op {
                i2c::Operation::Write(w) => Operation::Write(w),
                i2c::Operation::Read(r) => Operation::Read(r),
            };
            n += 1;
        }
        self.0.transaction(&mut ops[..n]).map_err(|_| SpiFault)
    }
}

/// MS5611 driver on SPI.
pub struct Driver<B>(ms5611::Driver<SpiPort<B>>);

impl<B: SpiDevice> Driver<B> {
    /// Creates the driver; does not touch the bus.
    pub fn new(bus: B, sensor: SensorId) -> Self {
        Self(ms5611::Driver::new(SpiPort(bus), 0, sensor))
    }

    /// Returns the bus.
    pub fn release(self) -> B {
        self.0.release().0
    }
}

impl<B: SpiDevice> Baro for Driver<B> {
    fn init(&mut self) -> Result<(), DriverError> {
        self.0.init()
    }

    fn read(&mut self, t: Timestamp) -> Result<BaroSample, DriverError> {
        self.0.read(t)
    }

    fn caps(&self) -> BaroCaps {
        self.0.caps()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::trace::TraceSpi;

    /// The datasheet's example calibration, word 7 with its CRC nibble (as
    /// in the I2C driver's tests).
    const PROM: [u16; 8] = [0, 40127, 36924, 23317, 23282, 33464, 28312, 0x1233];

    fn prom_trace() -> String {
        let mut s = String::new();
        for (i, w) in PROM.iter().enumerate() {
            let [hi, lo] = w.to_be_bytes();
            s.push_str(&format!(
                "> R {:#04x} -> {hi:#04x} {lo:#04x}\n",
                0xA0 + 2 * i
            ));
        }
        s
    }

    #[test]
    fn boot_reads_the_prom_in_one_selection_per_word_and_starts_a_temperature() {
        let t = format!("{}> W 0x58\n", prom_trace());
        let mut d = Driver::new(TraceSpi::new(&t, 0), SensorId(0));
        d.init().unwrap();
        d.release().finish().unwrap();
    }

    #[test]
    fn temperature_then_pressure_gives_the_datasheet_sample() {
        // The datasheet's example: D2 8569150, D1 9085466 -> 2007 (20.07 C),
        // 100009 (1000.09 mbar = 100009 Pa).
        let t = format!(
            "{}> W 0x58\n> R 0x00 -> 0x82 0xc1 0x3e\n> W 0x48\n> R 0x00 -> 0x8a 0xa2 0x1a\n> W 0x48\n",
            prom_trace()
        );
        let mut d = Driver::new(TraceSpi::new(&t, 0), SensorId(0));
        d.init().unwrap();
        assert_eq!(
            d.read(Timestamp::from_micros(1)),
            Err(DriverError::DataNotReady)
        );
        let s = d.read(Timestamp::from_micros(2)).unwrap();
        assert!((s.pressure_pa - 100_009.0).abs() < 1.0, "{}", s.pressure_pa);
        assert!((s.temp_c - 20.07).abs() < 0.01, "{}", s.temp_c);
        d.release().finish().unwrap();
    }

    #[test]
    fn a_dead_bus_is_an_error_not_a_chip() {
        // A bus that reads all zeros (no chip, rail off): a blank PROM.
        let mut s = String::new();
        for i in 0..8 {
            s.push_str(&format!("> R {:#04x} -> 0x00 0x00\n", 0xA0 + 2 * i));
        }
        s.push_str("> W 0x1e\n");
        let mut d = Driver::new(TraceSpi::new(&s, 0), SensorId(0));
        assert!(matches!(d.init(), Err(DriverError::WhoAmI { .. })));
        d.release().finish().unwrap();
    }
}
