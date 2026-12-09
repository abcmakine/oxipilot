// SPDX-License-Identifier: BSD-3-Clause
//! Pads of the K3 family (ADR-0059): the pin multiplexer.
//!
//! On the STM32 a board pin is a GPIO port pin and its alternate function;
//! on the K3 it is a pad (a PADCONFIG register in the MAIN or the MCU
//! domain) and the mux mode of a signal on it. The MCU table names the pads
//! (`MCU_PAD_034`: domain and offset) and gives the modes (`af`).
//!
//! A board image's pin code is the pad's index in the MCU table's pad list
//! (`McuDef::pin_code`); `build.rs` writes that list as `family::PADS`, so
//! [`Pin::from_code`] is a table lookup.
//!
//! The image's pins are muxed to a peripheral signal (`af`). The MCU table
//! gives no pad a GPIO line, so a pin cannot be driven or read as a GPIO on
//! this family: [`Pin::output`], [`Pin::set`] and [`Pin::input`] leave the
//! pad as it is and [`Pin::is_high`] reads low. The shared modules that use
//! them (the one-wire ESC link, a syslink flow line) find no such pin in a
//! board file of this family.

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
    /// An input pulled up (a UART receive line reads idle when unplugged).
    InputPullUp,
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
            Dir::InputPullUp => pinmux::PIN_INPUT_PULLUP,
        };
        match self.domain {
            Domain::Main => pinmux::set_main(self.offset, mode, config),
            Domain::Mcu => pinmux::set_mcu(self.offset, mode, config),
        }
    }
}

/// One pin of a board image: a pad of the MCU table.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pin {
    code: u8,
}

impl Pin {
    /// From a board-image pin code; `None` for "no pin" or a code past the
    /// table's pads.
    #[must_use]
    pub const fn from_code(code: u8) -> Option<Self> {
        if (code as usize) < crate::family::PADS.len() {
            Some(Self { code })
        } else {
            None
        }
    }

    /// The pin's code (its index in the MCU table's pads).
    #[must_use]
    pub const fn code(self) -> u8 {
        self.code
    }

    /// The pad.
    #[must_use]
    pub const fn pad(self) -> Pad {
        crate::family::PADS[self.code as usize]
    }

    /// Selects mux mode `af` (the image's alternate function byte) on the
    /// pad.
    pub fn alternate(self, af: u8, dir: Dir) {
        self.pad().mux(af, dir);
    }

    /// No GPIO line (see the module notes): the pad is left as it is.
    pub fn output(self, _high: bool) {}

    /// No GPIO line: the pad is left as it is.
    pub fn set(self, _high: bool) {}

    /// No GPIO line: the pad is left as it is.
    pub fn input(self, _pull_up: bool) {}

    /// No GPIO line: the pad is left as it is.
    pub fn input_pull_up(self) {}

    /// No GPIO line: reads low.
    #[must_use]
    pub fn is_high(self) -> bool {
        false
    }
}
