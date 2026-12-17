// SPDX-License-Identifier: BSD-3-Clause
//! The `[[memory]]` regions.

use std::format;
use std::string::String;
use std::vec::Vec;

use serde::Deserialize;

use super::memory::{self, Offer};
use super::table::McuDef;

/// One `[[memory]]` region.
#[derive(Debug, Deserialize, Clone, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct MemoryRegion {
    /// Linker region name (upper case, digits, `_`): `DTCM`, `AXISRAM`.
    pub name: String,
    /// `flash` or `ram`.
    pub kind: String,
    /// First byte.
    pub origin: u32,
    /// Bytes.
    pub length: u32,
    /// The DMA controllers whose memory port reaches the region; `None`:
    /// the table does not say (an empty list: none does, e.g. a TCM).
    #[serde(default)]
    pub dma: Option<Vec<u8>>,
    /// What the region offers beyond plain RAM (ADR-0058 RC1): the build
    /// places a static that needs it there ([`memory::place`]).
    #[serde(default)]
    pub offers: Vec<Offer>,
    /// Compared with the manufacturer's document.
    #[serde(default)]
    pub verified: bool,
}

pub(super) fn linker_name(s: &str) -> bool {
    !s.is_empty()
        && s.bytes()
            .all(|b| b.is_ascii_uppercase() || b.is_ascii_digit() || b == b'_')
}

pub(super) fn check_memory(mcu: &McuDef, e: &mut Vec<String>) {
    let mut names: Vec<&str> = Vec::new();
    for (i, m) in mcu.memory.iter().enumerate() {
        let at = format!("[[memory]] {}", m.name);
        if !linker_name(&m.name) {
            e.push(format!(
                "{at}: a linker region name (upper case, digits, '_')"
            ));
        }
        if names.contains(&m.name.as_str()) {
            e.push(format!("{at}: listed twice"));
        }
        names.push(&m.name);
        if m.kind != "flash" && m.kind != "ram" {
            e.push(format!("{at}: kind = \"{}\": `flash` or `ram`", m.kind));
        }
        if m.length == 0 || m.origin.checked_add(m.length - 1).is_none() {
            e.push(format!(
                "{at}: {:#x} + {:#x} is not a region of the 32-bit address space",
                m.origin, m.length
            ));
            continue;
        }
        for o in &mcu.memory[..i] {
            let end = |r: &MemoryRegion| u64::from(r.origin) + u64::from(r.length);
            if u64::from(m.origin) < end(o) && u64::from(o.origin) < end(m) {
                e.push(format!("{at} overlaps [[memory]] {}", o.name));
            }
        }
    }
    let inside = |kind: &str, origin: u32, length: u32| {
        mcu.memory.iter().any(|m| {
            m.kind == kind
                && origin >= m.origin
                && u64::from(origin) + u64::from(length)
                    <= u64::from(m.origin) + u64::from(m.length)
        })
    };
    memory::check(mcu, e);
    if mcu.memory.is_empty() {
        return;
    }
    if let Some(s) = &mcu.shared
        && !inside("ram", s.origin, s.length)
    {
        e.push(format!(
            "[shared] {} ({:#x}, {:#x} bytes) is in no ram region of [[memory]]",
            s.region, s.origin, s.length
        ));
    }
    if let Some(f) = &mcu.flash {
        for (n, s) in f.sectors.iter().enumerate() {
            if !inside("flash", s.origin, s.length) {
                e.push(format!(
                    "[flash] sector {n} ({:#x}) is in no flash region of [[memory]]",
                    s.origin
                ));
            }
        }
    }
}
