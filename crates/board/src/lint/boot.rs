// SPDX-License-Identifier: BSD-3-Clause
//! The board's `[boot]` table (ADR-0042 OB1).

use std::format;

use crate::board::BoardDef;
use crate::mcu::McuDef;

use super::Report;

/// `[boot]` (ADR-0042 OB1). Its pins are OxiBoot's, used before the
/// firmware runs, so they are checked against the MCU table but not for
/// conflicts with the firmware's own use (the LED is the same pin).
pub(super) fn check_boot(board: &BoardDef, mcu: &McuDef, r: &mut Report) {
    use crate::board::{INTERIM_LOADERS, INTERIM_PARAMS, ROM_ENTRY_WAYS, STAY_REGISTERS};
    let Some(b) = &board.boot else {
        return;
    };
    let one_of = |r: &mut Report, what: &str, v: &str, list: &[&str]| {
        if !list.contains(&v) {
            r.schema(format!(
                "boot.{what} = \"{v}\": unknown (known: {})",
                list.join(", ")
            ));
        }
    };
    one_of(r, "rom_entry", &b.rom_entry, ROM_ENTRY_WAYS);
    if matches!(b.rom_entry.as_str(), "button" | "pads")
        && let Some(l) = &mcu.rom_loader
        && !l.entry.iter().any(|e| e == "boot0")
    {
        r.schema(format!(
            "boot.rom_entry = \"{}\": the {} ROM loader has no BOOT0 entry ([rom_loader] entry)",
            b.rom_entry, mcu.mcu.name
        ));
    }
    for (what, p) in [("led", &b.led), ("button", &b.button), ("vbus", &b.vbus)] {
        if let Some(p) = p
            && mcu.pin_code(p).is_none()
        {
            r.schema(format!(
                "boot.{what} = \"{p}\": not a pin of the {} table",
                mcu.mcu.name
            ));
        }
    }
    if b.led_active_low.is_some() && b.led.is_none() && board.board.led.is_none() {
        r.schema("boot.led_active_low: the board has no LED (boot.led or board.led)".into());
    }
    match (&b.button, b.button_level.as_deref()) {
        (Some(_), None) => r.schema("boot.button_level is required with boot.button".into()),
        (None, Some(_)) => r.schema("boot.button_level belongs to boot.button".into()),
        (_, Some(l)) => one_of(r, "button_level", l, &["low", "high"]),
        (None, None) => {}
    }
    if let Some(w) = b.wait_ms
        && (w > 60_000)
    {
        r.schema(format!("boot.wait_ms = {w}: at most 60000 ms"));
    }
    if let Some(i) = &b.interim {
        one_of(r, "interim.loader", &i.loader, INTERIM_LOADERS);
        one_of(r, "interim.stay_register", &i.stay_register, STAY_REGISTERS);
        one_of(r, "interim.params", &i.params, INTERIM_PARAMS);
        // ADR-0042 OB3: the firmware's start is the layout's slot A, where
        // the shipped bootloader jumps too; `board.app_offset` left the
        // board files that have a layout.
        if let Some(off) = board.board.app_offset.filter(|o| *o != 0) {
            r.schema(format!(
                "boot.interim: board.app_offset {off:#x}: the firmware links at the layout's slot A; remove the offset"
            ));
        }
        if !matches!(crate::layout::resolve(mcu), Ok(Some(_))) {
            r.schema(
                "boot.interim: the MCU table has no [boot_layout] to say where slot A is".into(),
            );
        }
    }
}
