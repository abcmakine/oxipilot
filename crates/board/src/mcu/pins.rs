// SPDX-License-Identifier: BSD-3-Clause
//! Pin capabilities and pin names.

use std::collections::BTreeMap;
use std::format;
use std::string::String;
use std::vec::Vec;

use serde::Deserialize;

use super::regions::linker_name;
use super::table::McuDef;

/// Capabilities of a pin.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PinCaps {
    /// Alternate function: signal name (`spi1_sck`, `tim3_ch1`) -> AF number.
    /// An empty table: the pin can only be used as GPIO.
    #[serde(default)]
    pub af: BTreeMap<String, u8>,
    /// ADC input channel of the pin (`ADC123_IN11` -> 11), when it has one.
    #[serde(default)]
    pub adc: Option<u8>,
    /// Whether the entry was compared line by line with the source document.
    #[serde(default)]
    pub verified: bool,
}

/// A table's pins are all of the port form (`PA5`) or all named pads
/// (upper case, digits, `_`; [`McuDef::named_pins`]), at most 255 of them.
pub(super) fn check_pin_names(mcu: &McuDef, e: &mut Vec<String>) {
    let port = mcu
        .pin
        .keys()
        .filter(|k| crate::Pin::parse(k).is_some())
        .count();
    if port != 0 && port != mcu.pin.len() {
        e.push("[pin]: mixes port pins (PA5) and named pads; a table uses one form".into());
        return;
    }
    if mcu.named_pins() {
        for k in mcu.pin.keys().filter(|k| !linker_name(k)) {
            e.push(format!("[pin.{k}]: a pad name (upper case, digits, '_')"));
        }
        if mcu.pin.len() >= usize::from(crate::image::NONE) {
            e.push(format!(
                "[pin]: {} pads; an image codes at most {}",
                mcu.pin.len(),
                crate::image::NONE
            ));
        }
    }
}
