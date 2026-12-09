// SPDX-License-Identifier: BSD-3-Clause
//! SPI of the K3 family (ADR-0059): an McSPI controller, blocking, with
//! the controller's own chip-select lines.
//!
//! The same surface as the STM32's `spi` module: [`SpiBus::init`] from the
//! board image's bus, [`SpiBus::device`] for one chip select, and
//! [`SpiDev`] as the embedded-hal 1.0 `SpiDevice` the drivers take
//! (ADR-0059 Decision 4). The control loop reads the sensors with blocking
//! transfers (ADR-0059 Decision 6), so the bus is blocking.
//!
//! A chip select is a pad signal of the controller (`spi3_cs1` in the MCU
//! table), not a GPIO: the image's `cs` pin code names it through
//! `family::SPI_CS`. The controllers are held in [`BUSES`], one slot per
//! controller of the table (`spi0`..`spi4`); a device's transfer holds its
//! controller's slot for the transfer's length.

use embassy_k3::mode::Blocking;
use embassy_k3::peripherals::{MCSPI0, MCSPI1, MCSPI2, MCU_MCSPI0, MCU_MCSPI1};
use embassy_k3::spi::{Config, DeviceConfig, Spi};
use embedded_hal::spi::{Error, ErrorKind, ErrorType, MODE_3, Operation, SpiDevice};
use oxi_board::image::{Bus, BusKind};

use crate::gpio::{Dir, Pin};
use crate::slot::Slot;

/// The controllers of the MCU table (`spi0`..`spi4`).
const CONTROLLERS: usize = 5;

/// The clock of a bus set up with [`SpiBus::init`] (the STM32's default
/// is APB/8, 5 to 10 MHz; the sensors' set-up reads run under 7 MHz).
const INIT_HZ: u32 = 5_000_000;

/// The started controllers, by the table's number.
static BUSES: [Slot<Spi<'static, Blocking>>; CONTROLLERS] = [const { Slot::new() }; CONTROLLERS];

/// A transfer did not complete (the controller did not answer, or it is
/// not started).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct SpiTimeout;

impl Error for SpiTimeout {
    fn kind(&self) -> ErrorKind {
        ErrorKind::Other
    }
}

/// Why a bus could not be set up.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum BusError {
    /// Not an SPI bus, or a controller this MCU does not have or could not
    /// power.
    BadInstance,
    /// A pin of the bus is missing in the image.
    MissingPin,
}

/// An McSPI controller with its pads muxed.
#[derive(Clone, Copy)]
pub struct SpiBus {
    instance: u8,
    hz: u32,
}

impl SpiBus {
    /// Powers and configures the bus described by the image.
    ///
    /// # Errors
    /// See [`BusError`].
    pub fn init(bus: &Bus) -> Result<Self, BusError> {
        Self::init_max_hz(bus, INIT_HZ).map(|(b, _)| b)
    }

    /// Like [`init`](Self::init), with its devices clocked at or under
    /// `max_hz` (the controller picks the nearest lower clock it can make);
    /// returns `max_hz` as the clock asked for.
    ///
    /// # Errors
    /// See [`BusError`].
    pub fn init_max_hz(bus: &Bus, max_hz: u32) -> Result<(Self, u32), BusError> {
        if bus.kind != BusKind::Spi {
            return Err(BusError::BadInstance);
        }
        let slot = BUSES
            .get(usize::from(bus.instance))
            .ok_or(BusError::BadInstance)?;
        for p in &bus.pins {
            let pin = Pin::from_code(p.pin).ok_or(BusError::MissingPin)?;
            // The clock is muxed with its input buffer on: the McSPI
            // samples its own SCLK.
            pin.alternate(p.af, Dir::OutputReadBack);
        }
        // The table's MOSI pads are the controllers' D0 (the board file
        // notes the line of each).
        let config = Config::default();
        // SAFETY: the board image gives each controller to one bus (the
        // board lint refuses two), and the firmware does not use
        // embassy-k3's peripheral singletons for SPI: this is the
        // controller's only owner.
        let spi = unsafe {
            match bus.instance {
                0 => Spi::new_blocking(MCSPI0::steal(), config),
                1 => Spi::new_blocking(MCSPI1::steal(), config),
                2 => Spi::new_blocking(MCSPI2::steal(), config),
                3 => Spi::new_blocking(MCU_MCSPI0::steal(), config),
                4 => Spi::new_blocking(MCU_MCSPI1::steal(), config),
                _ => return Err(BusError::BadInstance),
            }
        }
        .map_err(|_| BusError::BadInstance)?;
        if !slot.put(spi) {
            return Err(BusError::BadInstance);
        }
        Ok((
            Self {
                instance: bus.instance,
                hz: max_hz,
            },
            max_hz,
        ))
    }

    /// The device on chip select `cs`: the pad's controller line, muxed
    /// here. A pad that carries no chip select of this controller gives a
    /// device whose transfers fail.
    #[must_use]
    pub fn device(self, cs: Pin) -> SpiDev {
        let line = crate::family::SPI_CS
            .get(usize::from(cs.code()))
            .copied()
            .flatten()
            .filter(|&(bus, _, _)| bus == self.instance)
            .map(|(_, line, mode)| {
                cs.alternate(mode, Dir::Output);
                line
            });
        SpiDev {
            instance: self.instance,
            cs: line,
            config: DeviceConfig {
                frequency: self.hz,
                // CPOL 1, CPHA 1: the STM32 bus's mode.
                mode: MODE_3,
            },
        }
    }
}

/// One chip on an [`SpiBus`].
pub struct SpiDev {
    instance: u8,
    cs: Option<u8>,
    config: DeviceConfig,
}

impl ErrorType for SpiDev {
    type Error = SpiTimeout;
}

impl SpiDevice for SpiDev {
    fn transaction(&mut self, operations: &mut [Operation<'_, u8>]) -> Result<(), SpiTimeout> {
        let (Some(cs), Some(slot)) = (self.cs, BUSES.get(usize::from(self.instance))) else {
            return Err(SpiTimeout);
        };
        // A bus held by another user (an interrupt preempting a transfer)
        // is a timeout, not a wait.
        slot.with(|spi| spi.blocking_transaction(cs, &self.config, operations))
            .ok_or(SpiTimeout)?
            .map_err(|_| SpiTimeout)
    }
}
