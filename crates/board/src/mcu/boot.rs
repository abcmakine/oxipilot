// SPDX-License-Identifier: BSD-3-Clause
//! The ROM loader and the boot layout (ADR-0042 OB1).

use std::format;
use std::string::String;
use std::vec::Vec;

use serde::Deserialize;

use super::table::McuDef;

/// Ways a chip's ROM loader can be entered ([`RomLoaderDef::entry`]).
pub const ROM_ENTRIES: &[&str] = &["boot0", "jump", "boot_add"];
/// ROM loader protocols the host tool knows ([`RomLoaderDef::protocol`]).
/// `esp-serial`: Espressif's UART download protocol (the ESP32's mask ROM,
/// entered by GPIO0 low at reset, which the table lists as `boot0`).
pub const ROM_PROTOCOLS: &[&str] = &["dfuse", "esp-serial"];

/// The `[rom_loader]` section: the loader in the chip's system memory.
#[derive(Debug, Deserialize, Clone, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct RomLoaderDef {
    /// Start of the system memory that holds it.
    pub address: u32,
    /// Its protocol over USB or UART ([`ROM_PROTOCOLS`]).
    pub protocol: String,
    /// The ways in on this chip ([`ROM_ENTRIES`]): the BOOT0 pin, a
    /// software jump, the boot-address option bytes.
    pub entry: Vec<String>,
    /// Compared with the manufacturer's document (AN2606).
    #[serde(default)]
    pub verified: bool,
}

/// The `[boot_layout]` section: every region as a list of `[flash]` sector
/// numbers (ADR-0042 part 5). [`crate::layout::resolve`] turns it into
/// addresses and checks it.
#[derive(Debug, Deserialize, Clone, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct BootLayoutDef {
    /// A short name of the layout (`"L1"`); it enters the layout id.
    pub name: String,
    /// OxiBoot's own region, from the first sector.
    pub oxiboot: Vec<u8>,
    /// Firmware slot A: the firmware runs here.
    pub slot_a: Vec<u8>,
    /// Firmware slot B (two-slot chips): at least slot A plus one sector,
    /// for a swap with rollback.
    #[serde(default)]
    pub slot_b: Vec<u8>,
    /// The board image's sector(s).
    pub board_image: Vec<u8>,
    /// The boot record (OxiBoot's state: request word, swap progress).
    pub boot_record: Vec<u8>,
    /// The parameter slots, slot 0 first, where the chip has no
    /// `[param_store]` yet (the H743: its firmware keeps the parameters in
    /// RAM until OB3; a `[param_store]` would move the Cube's store to
    /// flash). With `[param_store]` this is left out, or equal to it.
    #[serde(default)]
    pub params: Vec<u8>,
    /// Sectors deliberately left free (the F405's sector 11 in L1, the
    /// staging area of OxiBoot's own update).
    #[serde(default)]
    pub spare: Vec<u8>,
}

/// ADR-0042 OB1: the device id, the ROM loader, the flash geometry and the
/// boot layout ([`crate::layout::resolve`]).
pub(super) fn check_boot(mcu: &McuDef, e: &mut Vec<String>) {
    let info = &mcu.mcu;
    if let Some(d) = info.dev_id
        && d > 0xFFF
    {
        e.push(format!("[mcu] dev_id = {d:#x}: DEV_ID has 12 bits"));
    }
    match (info.dev_id, info.dev_id_register) {
        (None, Some(_)) => {
            e.push("[mcu] dev_id_register without a dev_id".into());
        }
        (Some(_), Some(r)) if r % 4 != 0 => {
            e.push(format!("[mcu] dev_id_register = {r:#x}: not word aligned"));
        }
        _ => {}
    }
    if let Some(r) = &mcu.rom_loader {
        if !ROM_PROTOCOLS.contains(&r.protocol.as_str()) {
            e.push(format!(
                "[rom_loader] protocol = \"{}\": unknown (known: {})",
                r.protocol,
                ROM_PROTOCOLS.join(", ")
            ));
        }
        if r.entry.is_empty() {
            e.push("[rom_loader] entry: empty (how is the loader reached?)".into());
        }
        for x in &r.entry {
            if !ROM_ENTRIES.contains(&x.as_str()) {
                e.push(format!(
                    "[rom_loader] entry: \"{x}\" is not a way in (known: {})",
                    ROM_ENTRIES.join(", ")
                ));
            }
        }
        let in_flash = mcu.memory.iter().any(|m| {
            m.kind == "flash"
                && r.address >= m.origin
                && u64::from(r.address) < u64::from(m.origin) + u64::from(m.length)
        });
        if in_flash {
            e.push(format!(
                "[rom_loader] address = {:#x}: inside the main flash (the ROM loader is in system memory)",
                r.address
            ));
        }
    }
    if let Some(f) = &mcu.flash {
        if let Some(p) = f.program_bytes
            && !p.is_power_of_two()
        {
            e.push(format!("[flash] program_bytes = {p}: a power of two"));
        }
        let banks = f.rww_banks.unwrap_or(1);
        if banks == 0 {
            e.push("[flash] rww_banks = 0: at least 1".into());
        }
        let given = f.sectors.iter().filter(|s| s.bank.is_some()).count();
        if given != 0 && given != f.sectors.len() {
            e.push("[flash] sectors: give `bank` on every sector or on none".into());
        }
        for (n, s) in f.sectors.iter().enumerate() {
            if let Some(b) = s.bank
                && (b == 0 || b > banks)
            {
                e.push(format!(
                    "[flash] sector {n}: bank = {b}, the chip has {banks} (rww_banks)"
                ));
            }
            if let Some(p) = f.program_bytes
                && (s.origin % p != 0 || s.length % p != 0)
            {
                e.push(format!(
                    "[flash] sector {n}: not on the program unit ({p} bytes)"
                ));
            }
        }
    }
    if let Err(l) = crate::layout::resolve(mcu) {
        e.extend(l);
    }
}
