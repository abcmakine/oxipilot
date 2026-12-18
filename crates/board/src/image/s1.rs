// SPDX-License-Identifier: BSD-3-Clause
//! The schema-S1 block (ADR-0033 BC7b): its records, types and decoder.

use super::base::{Dma, Name};
use super::wire::{ImageError, Rd, crc32};
use super::{MAGIC, MAX_BUSES, MAX_SENSORS, MAX_UARTS, NONE};

/// Magic of the schema-S1 block (ADR-0033 BC7b) that may follow the base
/// image (after its CRC): `OXS1`, `u16` version, `u16` length, records
/// `tag u8, length u8, data`, CRC-32 of the block before it.
///
/// A separate block, not more records in the base payload: a board without
/// S1 data keeps its image byte for byte, and [`BoardImage::decode`] (and
/// with it the F405 firmware) stays as it is, since it reads only the
/// length its header gives. [`BoardSetup::decode`] reads the block.
pub const S1_MAGIC: [u8; 4] = *b"OXS1";
/// Version of the S1 block.
pub const S1_VERSION: u16 = 1;
/// S1 record: the supply configuration (`u8`, index of
/// [`crate::board::SUPPLIES`] on the host).
pub const S1_SUPPLY: u8 = 1;
/// S1 record (one per power switch, in switching order): pin (`u8`),
/// flags (`u8`, bit 0: on when low), settle time (`u16`, ms).
pub const S1_POWER: u8 = 2;
/// S1 record (one per SPI bus that has them): bus index (`u8`), then one
/// pin byte per idle chip select.
pub const S1_IDLE_CS: u8 = 3;
/// S1 record (one per sensor that has them): sensor index (`u8`), then the
/// alternative driver ids as names (length byte plus ASCII).
pub const S1_ALTERNATIVES: u8 = 4;
/// S1 record (one per storage chip): kind (`u8`), bus index (`u8`), chip
/// select (`u8`), size (`u32`, 0: read from the chip).
pub const S1_STORAGE: u8 = 5;
/// S1 record: the IMU heater: pin (`u8`, `NONE` when the co-processor
/// drives it), flags (`u8`, bit 0 on when low, bit 1 co-processor), target
/// temperature (`u8`, C, 0: not given).
pub const S1_HEATER: u8 = 6;
/// S1 record (one per UART on an MCU with a DMA request multiplexer): UART
/// index (`u8`), then the receive stream: controller, stream, request
/// number.
pub const S1_UART_RX_DMA: u8 = 7;
/// Most power switches a board lists.
pub const MAX_POWER: usize = 4;
/// Most idle chip selects per bus.
pub const MAX_IDLE_CS: usize = 8;
/// Most alternative chips per sensor.
pub const MAX_ALTERNATIVES: usize = 2;
/// Most storage chips.
pub const MAX_STORAGE: usize = 2;

/// One power switch ([`S1_POWER`]).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct PowerSwitch {
    /// Pin code.
    pub pin: u8,
    /// The rail is on when the pin is low.
    pub active_low: bool,
    /// Wait after switching on, ms.
    pub settle_ms: u16,
}

/// The idle chip selects of one bus ([`S1_IDLE_CS`]).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct IdleSelects {
    /// Index into [`BoardImage::buses`].
    pub bus: u8,
    /// Pin codes, `NONE` after the last.
    pub pins: [u8; MAX_IDLE_CS],
}

/// The alternative chips of one sensor ([`S1_ALTERNATIVES`]).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Alternatives {
    /// Index into [`BoardImage::sensors`].
    pub sensor: u8,
    /// Driver ids in the order to try; empty names after the last.
    pub drivers: [Name; MAX_ALTERNATIVES],
}

/// One storage chip ([`S1_STORAGE`]).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Storage {
    /// Kind (index of [`crate::board::STORAGE_KINDS`] on the host; 0 = FRAM).
    pub kind: u8,
    /// Index into [`BoardImage::buses`].
    pub bus: u8,
    /// Chip-select pin code.
    pub cs: u8,
    /// Bytes; 0: read from the chip.
    pub size: u32,
}

/// The IMU heater ([`S1_HEATER`]).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Heater {
    /// Pin code (`NONE`: driven by the co-processor).
    pub pin: u8,
    /// On when the pin is low.
    pub active_low: bool,
    /// Driven by the board's IO co-processor.
    pub coprocessor: bool,
    /// The maker's default temperature, C (0: not given).
    pub target_c: u8,
}

/// The receive DMA of one UART ([`S1_UART_RX_DMA`]).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct UartRxDma {
    /// Index into [`BoardImage::uarts`].
    pub uart: u8,
    /// Controller, stream and request number.
    pub dma: Dma,
}

/// The schema-S1 part of a board image (ADR-0033): what a board needs
/// before its sensors answer, decoded from the block after the base image
/// (fixed capacity, `Copy`). All empty for a board without the block.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct BoardSetup {
    /// Supply configuration code (`NONE`: the board does not say).
    pub supply: u8,
    /// Power switches in switching order.
    pub power: [Option<PowerSwitch>; MAX_POWER],
    /// Idle chip selects per bus.
    pub idle_cs: [Option<IdleSelects>; MAX_BUSES],
    /// Alternative chips per sensor.
    pub alternatives: [Option<Alternatives>; MAX_SENSORS],
    /// Storage chips.
    pub storage: [Option<Storage>; MAX_STORAGE],
    /// The IMU heater.
    pub heater: Option<Heater>,
    /// UART receive streams (multiplexer MCUs).
    pub uart_rx_dma: [Option<UartRxDma>; MAX_UARTS],
}

impl BoardSetup {
    /// Nothing.
    pub const EMPTY: Self = Self {
        supply: NONE,
        power: [None; MAX_POWER],
        idle_cs: [None; MAX_BUSES],
        alternatives: [None; MAX_SENSORS],
        storage: [None; MAX_STORAGE],
        heater: None,
        uart_rx_dma: [None; MAX_UARTS],
    };

    /// Decodes the S1 block after the base image `img` starts with. No
    /// block (the bytes after the base image are not [`S1_MAGIC`], e.g.
    /// erased flash): [`BoardSetup::EMPTY`].
    ///
    /// # Errors
    /// Not a board image, a bad S1 header or checksum, a malformed or
    /// unknown record, more entries than the capacity.
    pub fn decode(img: &[u8]) -> Result<Self, ImageError> {
        if img.len() < 8 || img[..4] != MAGIC {
            return Err(ImageError::BadHeader);
        }
        let start = 8 + usize::from(u16::from_le_bytes([img[6], img[7]])) + 4;
        let Some(head) = img.get(start..start + 8) else {
            return Ok(Self::EMPTY);
        };
        if head[..4] != S1_MAGIC {
            return Ok(Self::EMPTY);
        }
        if u16::from_le_bytes([head[4], head[5]]) != S1_VERSION {
            return Err(ImageError::BadHeader);
        }
        let end = start + 8 + usize::from(u16::from_le_bytes([head[6], head[7]]));
        let crc = img.get(end..end + 4).ok_or(ImageError::BadData)?;
        if crc32(&img[start..end]) != u32::from_le_bytes([crc[0], crc[1], crc[2], crc[3]]) {
            return Err(ImageError::BadChecksum);
        }
        let mut r = Rd {
            b: &img[start + 8..end],
            i: 0,
        };
        let mut out = Self::EMPTY;
        while r.i < r.b.len() {
            out.record(&mut r)?;
        }
        Ok(out)
    }

    fn record(&mut self, r: &mut Rd<'_>) -> Result<(), ImageError> {
        fn free<T>(slots: &mut [Option<T>]) -> Result<&mut Option<T>, ImageError> {
            slots
                .iter_mut()
                .find(|s| s.is_none())
                .ok_or(ImageError::TooMany)
        }
        let tag = r.u8()?;
        let len = usize::from(r.u8()?);
        let end = r.i + len;
        match tag {
            S1_SUPPLY if len == 1 && self.supply == NONE => self.supply = r.u8()?,
            S1_POWER if len == 4 => {
                let (pin, flags, settle_ms) = (r.u8()?, r.u8()?, r.u16()?);
                *free(&mut self.power)? = Some(PowerSwitch {
                    pin,
                    active_low: flags & 1 != 0,
                    settle_ms,
                });
            }
            S1_IDLE_CS if (2..=1 + MAX_IDLE_CS).contains(&len) => {
                let bus = r.u8()?;
                if usize::from(bus) >= MAX_BUSES
                    || self.idle_cs.iter().flatten().any(|x| x.bus == bus)
                {
                    return Err(ImageError::BadData);
                }
                let mut pins = [NONE; MAX_IDLE_CS];
                for p in pins.iter_mut().take(len - 1) {
                    *p = r.u8()?;
                }
                *free(&mut self.idle_cs)? = Some(IdleSelects { bus, pins });
            }
            S1_ALTERNATIVES if len >= 2 => {
                let sensor = r.u8()?;
                if usize::from(sensor) >= MAX_SENSORS
                    || self
                        .alternatives
                        .iter()
                        .flatten()
                        .any(|x| x.sensor == sensor)
                {
                    return Err(ImageError::BadData);
                }
                let mut drivers = [Name::default(); MAX_ALTERNATIVES];
                let mut n = 0;
                while r.i < end {
                    *drivers.get_mut(n).ok_or(ImageError::TooMany)? = r.name()?;
                    n += 1;
                }
                *free(&mut self.alternatives)? = Some(Alternatives { sensor, drivers });
            }
            S1_STORAGE if len == 7 => {
                let s = Storage {
                    kind: r.u8()?,
                    bus: r.u8()?,
                    cs: r.u8()?,
                    size: r.u32()?,
                };
                if usize::from(s.bus) >= MAX_BUSES || s.cs == NONE {
                    return Err(ImageError::BadData);
                }
                *free(&mut self.storage)? = Some(s);
            }
            S1_HEATER if len == 3 && self.heater.is_none() => {
                let (pin, flags, target_c) = (r.u8()?, r.u8()?, r.u8()?);
                let coprocessor = flags & 2 != 0;
                if coprocessor == (pin != NONE) {
                    return Err(ImageError::BadData);
                }
                self.heater = Some(Heater {
                    pin,
                    active_low: flags & 1 != 0,
                    coprocessor,
                    target_c,
                });
            }
            S1_UART_RX_DMA if len == 4 => {
                let uart = r.u8()?;
                if usize::from(uart) >= MAX_UARTS
                    || self.uart_rx_dma.iter().flatten().any(|x| x.uart == uart)
                {
                    return Err(ImageError::BadData);
                }
                let dma = r.dma()?;
                *free(&mut self.uart_rx_dma)? = Some(UartRxDma { uart, dma });
            }
            _ => return Err(ImageError::BadData),
        }
        if r.i == end {
            Ok(())
        } else {
            Err(ImageError::BadData)
        }
    }

    /// The alternatives of sensor `index` (image order), if any.
    #[must_use]
    pub fn alternatives_of(&self, index: u8) -> Option<&Alternatives> {
        self.alternatives
            .iter()
            .flatten()
            .find(|a| a.sensor == index)
    }
}
