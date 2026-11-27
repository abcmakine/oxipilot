// SPDX-License-Identifier: BSD-3-Clause
//! The parameter store's chip on the H7 family (ADR-0034, DL-new-fram1): the
//! FRAM the board image lists (`[storage.params] kind = "fram"`), handed
//! to `platform_embassy::param_flash` before the parameters are loaded.
//! Boot only, before the watchdog and the control loop; the status line
//! on the store is `param_flash::describe` (the second parameter line).

use oxi_board::image::BoardImage;
use platform_embassy::gpio::Pin;
use platform_embassy::param_flash;

/// `Storage::kind` of an FRAM (index 0 of `oxi_board::board::STORAGE_KINDS`).
const KIND_FRAM: u8 = 0;

/// Finds the image's first FRAM and attaches it as the parameter store.
/// Call after the clocks and the board's rails (`sensors_h7::power_up`,
/// which also drives its chip select high), before `params::boot`.
pub fn attach(b: &BoardImage) {
    let setup = platform_embassy::board::setup();
    let Some(s) = setup.storage.iter().flatten().find(|s| s.kind == KIND_FRAM) else {
        return;
    };
    let bus = b.buses.get(usize::from(s.bus)).copied().flatten();
    match (bus, Pin::from_code(s.cs)) {
        (Some(bus), Some(cs)) => {
            let _ = param_flash::attach(&bus, cs, s.size);
        }
        _ => {
            // The image names a bus or pin it does not have: no store
            // (`describe` says the bus was not set up).
            let _ = param_flash::attach_failed();
        }
    }
}
