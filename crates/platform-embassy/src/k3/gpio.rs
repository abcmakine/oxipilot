// SPDX-License-Identifier: BSD-3-Clause
//! Pads of the K3 family (ADR-0059): the pin multiplexer.
//!
//! On the STM32 a board pin is a GPIO port pin and its alternate function;
//! on the K3 it is a pad (a PADCONFIG register in the MAIN or the MCU
//! domain) and the mux mode of a signal on it. The MCU table names the pads
//! (`MCU_PAD_034`: domain and offset) and gives the modes (`af`).
//!
//! Stage K1 has the pad type and the mux write. Turning a board image's pin
//! code (the pad's index in the MCU table) into a [`Pad`] needs the table's
//! pads as constants, as the STM32 families get theirs from `family.rs`:
//! todo(K3), with the sensors.

use embassy_k3::pinmux;

/// The domain whose pad controller holds the pad.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Domain {
    /// The MAIN domain (`MAIN_PAD_*`).
    Main,
    /// The MCU domain (`MCU_PAD_*`).
    Mcu,
}

/// One pad: its domain and its PADCONFIG offset.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pad {
    /// The pad controller.
    pub domain: Domain,
    /// The PADCONFIG register's offset in that controller.
    pub offset: u32,
}

/// How a pad is driven once muxed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Dir {
    /// An output (the input buffer off).
    Output,
    /// An output whose level can be read back through its GPIO line.
    OutputReadBack,
    /// An input.
    Input,
}

impl Pad {
    /// A MAIN domain pad.
    #[must_use]
    pub const fn main(offset: u32) -> Self {
        Self {
            domain: Domain::Main,
            offset,
        }
    }

    /// An MCU domain pad.
    #[must_use]
    pub const fn mcu(offset: u32) -> Self {
        Self {
            domain: Domain::Mcu,
            offset,
        }
    }

    /// Selects mux mode `mode` (the MCU table's `af` number) on the pad.
    pub fn mux(self, mode: u8, dir: Dir) {
        let config = match dir {
            Dir::Output => pinmux::PIN_OUTPUT,
            Dir::OutputReadBack => pinmux::PIN_OUTPUT | pinmux::INPUT_EN,
            Dir::Input => pinmux::PIN_INPUT,
        };
        match self.domain {
            Domain::Main => pinmux::set_main(self.offset, mode, config),
            Domain::Mcu => pinmux::set_mcu(self.offset, mode, config),
        }
    }
}
