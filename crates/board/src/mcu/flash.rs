// SPDX-License-Identifier: BSD-3-Clause
//! The on-chip flash and the parameter store slots.

use std::format;
use std::string::String;
use std::vec::Vec;

use serde::Deserialize;

use super::table::McuDef;

/// The `[flash]` section: the on-chip flash as erase sectors.
#[derive(Debug, Deserialize, Clone, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct FlashDef {
    /// Every sector in order; its index in this list is its number for
    /// the erase command.
    pub sectors: Vec<FlashSector>,
    /// The smallest unit one program operation writes, bytes (F405: 4 at
    /// x32 parallelism; H7: the 32-byte flash word). Absent: not given.
    #[serde(default)]
    pub program_bytes: Option<u32>,
    /// Longest erase of the largest sector, ms (datasheet maximum).
    /// Absent: not read yet.
    #[serde(default)]
    pub erase_ms_max: Option<u32>,
    /// The flash corrects single-bit errors (H7).
    #[serde(default)]
    pub ecc: bool,
    /// Banks that can be read while another is written (1: none).
    #[serde(default)]
    pub rww_banks: Option<u8>,
    /// Compared with the manufacturer's document.
    #[serde(default)]
    pub verified: bool,
}

/// One erase sector.
#[derive(Debug, Deserialize, Clone, Copy, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct FlashSector {
    /// First byte's address.
    pub origin: u32,
    /// Bytes.
    pub length: u32,
    /// Bank (1-based) on a chip with several; absent: the only one.
    #[serde(default)]
    pub bank: Option<u8>,
}

/// The `[param_store]` section: the two slots of the power-safe store.
#[derive(Debug, Deserialize, Clone, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct ParamStoreDef {
    /// Sector numbers, slot 0 first. Slot 0 is where an older single-slot
    /// store is looked for.
    pub sectors: Vec<u8>,
}

/// A parameter store slot: its sector number, origin and length.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StoreSlot {
    /// Sector number (erase command).
    pub sector: u8,
    /// First byte's address.
    pub origin: u32,
    /// Bytes.
    pub length: u32,
}

impl McuDef {
    /// The two slots of `[param_store]`, checked against `[flash]`: two
    /// different sectors that exist.
    ///
    /// # Errors
    /// A missing section, not exactly two sectors, a repeated or unknown
    /// sector.
    pub fn param_slots(&self) -> Result<[StoreSlot; 2], String> {
        let flash = self.flash.as_ref().ok_or("no [flash] section")?;
        let store = self
            .param_store
            .as_ref()
            .ok_or("no [param_store] section")?;
        let [a, b] = store.sectors[..] else {
            return Err(format!(
                "[param_store] sectors: {} given, two are needed",
                store.sectors.len()
            ));
        };
        if a == b {
            return Err(format!("[param_store] sectors: sector {a} twice"));
        }
        let slot = |n: u8| -> Result<StoreSlot, String> {
            let s = flash
                .sectors
                .get(usize::from(n))
                .ok_or_else(|| format!("[param_store] sectors: no sector {n} in [flash]"))?;
            Ok(StoreSlot {
                sector: n,
                origin: s.origin,
                length: s.length,
            })
        };
        Ok([slot(a)?, slot(b)?])
    }
}
