// SPDX-License-Identifier: BSD-3-Clause
//! The `[clock]` and `[link]` sections.

use std::format;
use std::string::String;
use std::vec::Vec;

use serde::Deserialize;

use super::table::McuDef;

/// The `[clock]` section: the core clock the PLL makes and the bus
/// dividers below it. The PLL's input (crystal or internal oscillator)
/// is the board's (`hse_mhz` in the board image), so the multiplier is
/// worked out at boot; these are the targets.
#[derive(Debug, Deserialize, Clone, Copy, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct ClockDef {
    /// Core clock, Hz (the PLL's P output).
    pub sys_hz: u32,
    /// Core clock / AHB (bus matrix, memories) clock.
    pub ahb_div: u8,
    /// AHB / every APB clock.
    pub apb_div: u8,
    /// The PLL's Q output, Hz (a kernel clock of some peripherals).
    pub pll_q_hz: u32,
    /// Voltage scaling range (`VOS`) the core clock needs.
    pub voltage_scale: u8,
    /// Compared with the manufacturer's document.
    #[serde(default)]
    pub verified: bool,
}

/// Kernel clock names a `[periph.<name>] clock` may give.
pub const KERNEL_CLOCKS: &[&str] = &[
    "pclk1", "pclk2", "pclk3", "pclk4", "pll1_q", "timer1", "timer2",
];

impl ClockDef {
    /// AHB clock, Hz.
    #[must_use]
    pub const fn ahb_hz(&self) -> u32 {
        self.sys_hz / self.ahb_div as u32
    }

    /// APB clock, Hz (every APB bus).
    #[must_use]
    pub const fn apb_hz(&self) -> u32 {
        self.ahb_hz() / self.apb_div as u32
    }

    /// Timer kernel clock, Hz: twice the APB clock when the APB divider is
    /// above 1 (the timer clock doubler), else the APB clock.
    #[must_use]
    pub const fn timer_hz(&self) -> u32 {
        if self.apb_div > 1 {
            self.apb_hz() * 2
        } else {
            self.apb_hz()
        }
    }

    /// The frequency of a [`KERNEL_CLOCKS`] name; `None` for another.
    #[must_use]
    pub fn kernel_hz(&self, name: &str) -> Option<u32> {
        match name {
            "pclk1" | "pclk2" | "pclk3" | "pclk4" => Some(self.apb_hz()),
            "pll1_q" => Some(self.pll_q_hz),
            "timer1" | "timer2" => Some(self.timer_hz()),
            _ => None,
        }
    }
}

/// The `[link]` section: the regions of `[[memory]]` the generated
/// `memory.x` uses.
#[derive(Debug, Deserialize, Clone, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct LinkDef {
    /// The flash region the firmware is linked into (after the board's
    /// `app_offset`).
    pub flash: String,
    /// The RAM region of `.data`, `.bss` and `.uninit`.
    pub ram: String,
    /// The RAM region whose top is the initial stack pointer.
    pub stack: String,
}

pub(super) fn check_clock_and_link(mcu: &McuDef, e: &mut Vec<String>) {
    if let Some(c) = &mcu.clock {
        if c.sys_hz == 0 || c.ahb_div == 0 || c.apb_div == 0 || c.pll_q_hz == 0 {
            e.push("[clock]: sys_hz, pll_q_hz and both dividers must be above 0".into());
        } else if !c.sys_hz.is_multiple_of(1_000_000)
            || !c
                .sys_hz
                .is_multiple_of(u32::from(c.ahb_div) * u32::from(c.apb_div))
        {
            e.push(format!(
                "[clock] sys_hz = {}: a whole number of MHz the dividers divide",
                c.sys_hz
            ));
        } else if !(2 * c.sys_hz).is_multiple_of(c.pll_q_hz) {
            e.push(format!(
                "[clock] pll_q_hz = {}: the PLL's VCO (twice sys_hz) divided by a whole number",
                c.pll_q_hz
            ));
        }
    }
    for (name, p) in &mcu.periph {
        if let Some(k) = &p.clock {
            if !KERNEL_CLOCKS.contains(&k.as_str()) {
                e.push(format!(
                    "[periph.{name}] clock = \"{k}\": unknown (known: {})",
                    KERNEL_CLOCKS.join(", ")
                ));
            } else if mcu.clock.is_none() {
                e.push(format!(
                    "[periph.{name}] clock = \"{k}\": the table has no [clock]"
                ));
            }
        }
    }
    if let Some(l) = &mcu.link {
        let region = |n: &str| mcu.memory.iter().find(|m| m.name == n);
        for (key, name, kind) in [
            ("flash", &l.flash, "flash"),
            ("ram", &l.ram, "ram"),
            ("stack", &l.stack, "ram"),
        ] {
            match region(name) {
                None => e.push(format!(
                    "[link] {key} = \"{name}\": no such [[memory]] region"
                )),
                Some(m) if m.kind != kind => e.push(format!(
                    "[link] {key} = \"{name}\": a {} region, not {kind}",
                    m.kind
                )),
                Some(_) => {}
            }
        }
        if let Some(m) = region(&l.ram)
            && m.dma.as_ref().is_some_and(Vec::is_empty)
        {
            e.push(format!(
                "[link] ram = \"{}\": no DMA controller reaches it, and the DMA buffers are there",
                l.ram
            ));
        }
    }
}
