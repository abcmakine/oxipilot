// SPDX-License-Identifier: BSD-3-Clause
//! Peripherals: `[periph.*]`, `[reset]` and the DMA request multiplexer.

use std::format;
use std::string::String;
use std::vec::Vec;

use serde::Deserialize;

use super::table::McuDef;

/// One `[periph.<name>]` entry.
#[derive(Debug, Deserialize, Clone, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct Periph {
    /// Address of (the first) instance.
    pub base: u32,
    /// Distance between instances (`gpio`: the ports), with `count`.
    #[serde(default)]
    pub stride: Option<u32>,
    /// Number of instances at `stride` (`gpio`: ports A, B, ...).
    #[serde(default)]
    pub count: Option<u8>,
    /// The clock enable bit; with `count`, instance `n` is at `bit + n`.
    #[serde(default)]
    pub enable: Option<EnableBit>,
    /// The IP block and version (`gpio_v2`, `timer_v3`, `dma_v1`): two
    /// families share a module's code only where these agree.
    #[serde(default)]
    pub ip: Option<String>,
    /// The kernel clock that drives it (a [`KERNEL_CLOCKS`] name), read
    /// against `[clock]`.
    #[serde(default)]
    pub clock: Option<String>,
    /// USB OTG only: the chip's own VBUS sense pin (`PA9`), OxiBoot's
    /// default when the board image names none (ADR-0042 part 4).
    #[serde(default)]
    pub vbus: Option<String>,
    /// Compared with the manufacturer's document.
    #[serde(default)]
    pub verified: bool,
}

/// An RCC clock enable bit.
#[derive(Debug, Deserialize, Clone, Copy, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct EnableBit {
    /// Absolute address of the enable register.
    pub register: u32,
    /// Bit number.
    pub bit: u8,
}

/// The `[reset]` section: where the reset cause is read and how it is
/// cleared. Every flag is optional (a family without it leaves it out).
#[derive(Debug, Deserialize, Clone, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct ResetFlags {
    /// Absolute address of the reset status register.
    pub register: u32,
    /// The bit that clears the flags when written 1.
    pub clear: u8,
    /// Reset pin (NRST).
    pub pin: Option<u8>,
    /// Power-on / power-down reset.
    pub power_on: Option<u8>,
    /// Brown-out reset.
    pub brownout: Option<u8>,
    /// Software reset (`SYSRESETREQ`).
    pub software: Option<u8>,
    /// Independent watchdog.
    pub watchdog: Option<u8>,
    /// Window watchdog.
    pub window_watchdog: Option<u8>,
    /// Low-power management reset.
    pub low_power: Option<u8>,
    /// Compared with the manufacturer's document.
    #[serde(default)]
    pub verified: bool,
}

impl ResetFlags {
    /// `(name, bit)` of every flag the table gives, clear bit first.
    pub fn bits(&self) -> impl Iterator<Item = (&'static str, u8)> {
        [
            ("clear", Some(self.clear)),
            ("pin", self.pin),
            ("power_on", self.power_on),
            ("brownout", self.brownout),
            ("software", self.software),
            ("watchdog", self.watchdog),
            ("window_watchdog", self.window_watchdog),
            ("low_power", self.low_power),
        ]
        .into_iter()
        .filter_map(|(n, b)| b.map(|b| (n, b)))
    }
}

/// The `[dma_mux]` section: the stream pool a request multiplexer serves.
#[derive(Debug, Deserialize, Clone, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct DmaMux {
    /// The controllers whose streams the multiplexer feeds, in the order
    /// boardlint hands their streams out.
    pub pool: Vec<MuxController>,
    /// Compared with the manufacturer's document.
    #[serde(default)]
    pub verified: bool,
}

/// One controller of the DMAMUX pool.
#[derive(Debug, Deserialize, Clone, Copy, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct MuxController {
    /// DMA controller number.
    pub dma: u8,
    /// Its streams (0..streams).
    pub streams: u8,
    /// The multiplexer channel of its stream 0 (stream `s` is channel
    /// `channel + s`).
    pub channel: u8,
}

pub(super) fn check_periph(mcu: &McuDef, e: &mut Vec<String>) {
    for (name, p) in &mcu.periph {
        let at = format!("[periph.{name}]");
        if name.is_empty()
            || !name
                .bytes()
                .all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'_')
        {
            e.push(format!("{at}: a lowercase peripheral name"));
        }
        if p.base % 4 != 0 {
            e.push(format!("{at} base = {:#x}: not word aligned", p.base));
        }
        match (p.stride, p.count) {
            (Some(s), Some(n)) => {
                if s == 0 || s % 4 != 0 || n == 0 {
                    e.push(format!(
                        "{at}: stride {s:#x} and count {n} must be above 0, the stride word aligned"
                    ));
                } else if u64::from(p.base) + u64::from(s) * u64::from(n) > 1 << 32 {
                    e.push(format!(
                        "{at}: {n} instances at {s:#x} leave the address space"
                    ));
                }
            }
            (None, None) => {}
            _ => e.push(format!("{at}: stride and count go together")),
        }
        if let Some(en) = p.enable {
            let last = u32::from(en.bit) + u32::from(p.count.unwrap_or(1).max(1)) - 1;
            if en.register % 4 != 0 {
                e.push(format!(
                    "{at} enable.register = {:#x}: not word aligned",
                    en.register
                ));
            }
            if last > 31 {
                e.push(format!(
                    "{at} enable.bit = {}: the last instance's bit {last} is past bit 31",
                    en.bit
                ));
            }
        }
    }
}
