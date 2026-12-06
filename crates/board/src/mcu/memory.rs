// SPDX-License-Identifier: BSD-3-Clause
//! Placement by memory attribute (ADR-0058 RC1).
//!
//! A static says what it needs ([`Need`]); the MCU table says what each
//! RAM region offers (`offers` and `dma` of `[[memory]]`); [`place`]
//! answers where the build puts it. No chip or board name is read: an MCU
//! whose table offers no fitting region gets the default data region (the
//! `[link] ram` region, or `RAM` of the firmware's own `link/memory.x`),
//! where every static went before.

use std::format;
use std::string::String;
use std::vec::Vec;

use serde::Deserialize;

use super::{McuDef, MemoryRegion};

/// What a `[[memory]]` region offers beyond plain RAM (`offers = [...]`).
/// Whether a DMA controller reaches it is the region's `dma` list.
#[derive(Debug, Deserialize, Clone, Copy, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum Offer {
    /// On the CPU's data bus and out of every DMA controller's reach
    /// (the region's `dma` must be `[]`): a place for data only the CPU
    /// touches, which then leaves the DMA-reachable RAM its room. The
    /// F405's CCM data RAM; the H7's DTCM.
    CpuOnly,
}

/// What a static needs from the memory it is linked into.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Need {
    /// Only the CPU reads and writes it, and it is zero at start (the
    /// firmware's input sections `.bss.oxi_cpu.*`): a [`Offer::CpuOnly`]
    /// region if the table has a spare one, else the default data region.
    CpuOnly,
    /// A DMA controller reads or writes it: always the default data
    /// region, which `check_table` requires a DMA controller to reach.
    DmaReachable,
}

/// Where [`place`] puts a static.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Placed<'a> {
    /// The default data region (`.data`/`.bss`): no region of its own.
    Data,
    /// This region, added to the generated `memory.x` by the firmware's
    /// build.
    Region(&'a MemoryRegion),
}

impl MemoryRegion {
    /// The region offers `o`.
    pub fn offers(&self, o: Offer) -> bool {
        self.offers.contains(&o)
    }
}

/// The region a static that needs `need` is linked into on `mcu`.
///
/// A CPU-only static goes to the first RAM region, in table order, that
/// offers [`Offer::CpuOnly`] and that the link does not already use: not
/// the `[link]` data region and not the `[link]` stack region (the stack
/// has its region to itself, and the `size` gate counts all of it as the
/// stack's room), not the `[shared]` region of a multi-core MCU. Without
/// one it falls back to the default data region. A DMA buffer is never
/// placed in a region of its own.
pub fn place(mcu: &McuDef, need: Need) -> Placed<'_> {
    match need {
        Need::DmaReachable => Placed::Data,
        Need::CpuOnly => mcu
            .memory
            .iter()
            .find(|m| m.kind == "ram" && m.offers(Offer::CpuOnly) && !used_by_link(mcu, m))
            .map_or(Placed::Data, Placed::Region),
    }
}

/// The region is one the link already uses as a whole.
fn used_by_link(mcu: &McuDef, m: &MemoryRegion) -> bool {
    mcu.link
        .as_ref()
        .is_some_and(|l| l.ram == m.name || l.stack == m.name)
        || mcu.shared.as_ref().is_some_and(|s| s.region == m.name)
}

/// The table's own checks of `offers`: a CPU-only region is RAM and no
/// DMA controller reaches it.
pub(super) fn check(mcu: &McuDef, e: &mut Vec<String>) {
    for m in &mcu.memory {
        if !m.offers(Offer::CpuOnly) {
            continue;
        }
        if m.kind != "ram" {
            e.push(format!(
                "[[memory]] {}: cpu_only on a {} region",
                m.name, m.kind
            ));
        }
        if !m.dma.as_ref().is_some_and(Vec::is_empty) {
            e.push(format!(
                "[[memory]] {}: cpu_only needs dma = [] (a DMA controller must not reach it)",
                m.name
            ));
        }
    }
}

#[cfg(test)]
mod tests {
    use std::string::ToString;

    use super::super::{check_table, load, parse};
    use super::*;

    const MIN: &str = "[mcu]\nname = \"x\"\nsource = \"test\"\n";

    fn region(name: &str, kind: &str, origin: u32, extra: &str) -> String {
        format!(
            "[[memory]]\nname = \"{name}\"\nkind = \"{kind}\"\norigin = {origin}\nlength = 16\n{extra}"
        )
    }

    fn mcu(regions: &str) -> McuDef {
        parse(&format!("{MIN}{regions}")).unwrap()
    }

    fn placed_name(m: &McuDef, need: Need) -> Option<String> {
        match place(m, need) {
            Placed::Data => None,
            Placed::Region(r) => Some(r.name.to_string()),
        }
    }

    fn real(name: &str) -> McuDef {
        load(
            &std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                .join(format!("../../mcu/{name}.toml")),
        )
        .unwrap()
    }

    #[test]
    fn a_cpu_only_static_goes_to_a_spare_cpu_only_region() {
        let m = mcu(&(region("SRAM", "ram", 0, "dma = [1]\n")
            + &region("CCM", "ram", 64, "dma = []\noffers = [\"cpu_only\"]\n")));
        assert_eq!(placed_name(&m, Need::CpuOnly).as_deref(), Some("CCM"));
    }

    #[test]
    fn a_cpu_only_static_falls_back_to_sram_when_the_mcu_has_no_such_region() {
        let m =
            mcu(&(region("SRAM", "ram", 0, "dma = [1]\n")
                + &region("OTHER", "ram", 64, "dma = []\n")));
        assert_eq!(place(&m, Need::CpuOnly), Placed::Data);
    }

    #[test]
    fn the_stack_region_keeps_its_room_even_when_it_is_cpu_only() {
        let m = mcu(
            &(region("TCM", "ram", 0, "dma = []\noffers = [\"cpu_only\"]\n")
                + &region("AXI", "ram", 64, "dma = [1]\n")
                + &region("F", "flash", 128, "")
                + "[link]\nflash = \"F\"\nram = \"AXI\"\nstack = \"TCM\"\n"),
        );
        assert_eq!(place(&m, Need::CpuOnly), Placed::Data);
    }

    #[test]
    fn a_dma_buffer_is_never_placed_in_a_cpu_only_region() {
        let m = mcu(&(region("SRAM", "ram", 0, "dma = [1]\n")
            + &region("CCM", "ram", 64, "dma = []\noffers = [\"cpu_only\"]\n")));
        assert_eq!(place(&m, Need::DmaReachable), Placed::Data);
        assert_eq!(place(&real("stm32f405"), Need::DmaReachable), Placed::Data);
    }

    #[test]
    fn a_region_a_dma_controller_reaches_cannot_be_cpu_only() {
        let f = check_table(&mcu(&region(
            "A",
            "ram",
            0,
            "dma = [1]\noffers = [\"cpu_only\"]\n",
        )));
        assert!(
            f.iter().any(|s| s.contains("cpu_only needs dma = []")),
            "{f:?}"
        );
        let f = check_table(&mcu(&region("A", "ram", 0, "offers = [\"cpu_only\"]\n")));
        assert!(
            f.iter().any(|s| s.contains("cpu_only needs dma = []")),
            "{f:?}"
        );
        let f = check_table(&mcu(&region(
            "A",
            "flash",
            0,
            "dma = []\noffers = [\"cpu_only\"]\n",
        )));
        assert!(
            f.iter().any(|s| s.contains("cpu_only on a flash region")),
            "{f:?}"
        );
    }

    #[test]
    fn an_unknown_attribute_is_refused() {
        assert!(
            parse(&format!(
                "{MIN}{}",
                region("A", "ram", 0, "offers = [\"fast\"]\n")
            ))
            .is_err()
        );
    }

    #[test]
    fn the_real_tables_place_cpu_only_statics_by_their_attributes() {
        // The F405's CCM RAM is spare: the log rings go there (DL401).
        assert_eq!(
            placed_name(&real("stm32f405"), Need::CpuOnly).as_deref(),
            Some("CCMRAM")
        );
        // The H7's DTCM is CPU-only but holds the stack: the statics stay
        // in the data region (AXI SRAM), as before.
        for name in ["stm32h743", "stm32h757"] {
            assert_eq!(place(&real(name), Need::CpuOnly), Placed::Data, "{name}");
        }
    }
}
