// SPDX-License-Identifier: BSD-3-Clause
//! The chip facts OxiBoot needs, in a form a `const` can hold: the MCU
//! table's flash sectors and `[boot_layout]` as `oxi_board::layout`
//! resolved them at build time ([`crate::chip::CHIP`]).

/// One erase unit.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Sector {
    /// First byte's address.
    pub origin: u32,
    /// Bytes.
    pub length: u32,
}

/// A run of whole sectors.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Region {
    /// First byte's address.
    pub origin: u32,
    /// Bytes.
    pub length: u32,
    /// First sector's number.
    pub first: u8,
    /// Number of sectors.
    pub count: u8,
}

impl Region {
    /// One past the last byte.
    #[must_use]
    pub const fn end(&self) -> u32 {
        self.origin.saturating_add(self.length)
    }

    /// The sector numbers of the region.
    pub fn sectors(&self) -> impl Iterator<Item = usize> {
        let a = usize::from(self.first);
        a..a + usize::from(self.count)
    }
}

/// The chip and its layout.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Chip {
    /// `[mcu] name`: a board image must name the same MCU.
    pub mcu: &'static str,
    /// `[mcu] dev_id`.
    pub dev_id: u32,
    /// The register holding the device id (DBGMCU IDCODE).
    pub dev_id_register: u32,
    /// `[boot_layout] name`.
    pub layout_name: &'static str,
    /// The layout id a firmware must carry.
    pub layout_id: u32,
    /// Every flash sector, by number.
    pub sectors: &'static [Sector],
    /// OxiBoot's own region.
    pub oxiboot: Region,
    /// The firmware's slot.
    pub slot_a: Region,
    /// The board image's region.
    pub board_image: Region,
    /// Where OxiBoot's own update is staged (L1: the spare sector).
    pub staging: Option<Region>,
    /// The flash program unit, bytes.
    pub program_bytes: u32,
    /// The vector table's alignment, bytes.
    pub vector_align: u32,
    /// RAM regions `(origin, length)`: an initial stack pointer must be in
    /// one (its top included).
    pub ram: &'static [(u32, u32)],
    /// The chip's own VBUS sense pin (pin code, `0xFF`: none).
    pub vbus: u8,
}

impl Chip {
    /// The sector holding `addr`.
    #[must_use]
    pub fn sector_of(&self, addr: u32) -> Option<usize> {
        self.sectors
            .iter()
            .position(|s| addr >= s.origin && addr - s.origin < s.length)
    }

    /// `sp` is a plausible initial stack pointer: inside a RAM region or
    /// its top, word aligned.
    #[must_use]
    pub fn stack_ok(&self, sp: u32) -> bool {
        sp.is_multiple_of(4)
            && self
                .ram
                .iter()
                .any(|&(o, l)| sp > o && sp <= o.saturating_add(l))
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// The F405's layout L1, written out by hand (the tests do not depend
    /// on the build's chip, but `l1_matches_the_build` checks they agree).
    pub(crate) const L1: Chip = Chip {
        mcu: "stm32f405",
        dev_id: 0x413,
        dev_id_register: 0xE004_2000,
        layout_name: "L1",
        layout_id: crate::chip::CHIP.layout_id,
        sectors: &[
            Sector {
                origin: 0x0800_0000,
                length: 0x4000,
            },
            Sector {
                origin: 0x0800_4000,
                length: 0x4000,
            },
            Sector {
                origin: 0x0800_8000,
                length: 0x4000,
            },
            Sector {
                origin: 0x0800_C000,
                length: 0x4000,
            },
            Sector {
                origin: 0x0801_0000,
                length: 0x1_0000,
            },
            Sector {
                origin: 0x0802_0000,
                length: 0x2_0000,
            },
            Sector {
                origin: 0x0804_0000,
                length: 0x2_0000,
            },
            Sector {
                origin: 0x0806_0000,
                length: 0x2_0000,
            },
            Sector {
                origin: 0x0808_0000,
                length: 0x2_0000,
            },
            Sector {
                origin: 0x080A_0000,
                length: 0x2_0000,
            },
            Sector {
                origin: 0x080C_0000,
                length: 0x2_0000,
            },
            Sector {
                origin: 0x080E_0000,
                length: 0x2_0000,
            },
        ],
        oxiboot: Region {
            origin: 0x0800_0000,
            length: 0x8000,
            first: 0,
            count: 2,
        },
        slot_a: Region {
            origin: 0x0801_0000,
            length: 0x9_0000,
            first: 4,
            count: 5,
        },
        board_image: Region {
            origin: 0x0800_8000,
            length: 0x4000,
            first: 2,
            count: 1,
        },
        staging: Some(Region {
            origin: 0x080E_0000,
            length: 0x2_0000,
            first: 11,
            count: 1,
        }),
        program_bytes: 4,
        vector_align: 512,
        ram: &[
            (0x1000_0000, 0x1_0000),
            (0x2000_0000, 0x1_C000),
            (0x2001_C000, 0x4000),
        ],
        vbus: 0x09,
    };

    #[test]
    fn l1_matches_the_build() {
        assert_eq!(crate::chip::CHIP, L1);
        assert_eq!(crate::chip::CHIP.layout_name, "L1");
    }

    #[test]
    fn sectors_and_stacks_are_found_by_address() {
        assert_eq!(L1.sector_of(0x0800_0000), Some(0));
        assert_eq!(L1.sector_of(0x0801_FFFF), Some(4));
        assert_eq!(L1.sector_of(0x080F_FFFF), Some(11));
        assert_eq!(L1.sector_of(0x0810_0000), None);
        assert_eq!(L1.slot_a.sectors().collect::<Vec<_>>(), [4, 5, 6, 7, 8]);
        assert!(L1.stack_ok(0x2002_0000));
        assert!(L1.stack_ok(0x1001_0000));
        assert!(!L1.stack_ok(0x2000_0000));
        assert!(!L1.stack_ok(0x2002_0004));
        assert!(!L1.stack_ok(0x2001_0002));
        assert!(!L1.stack_ok(0xFFFF_FFFF));
    }
}
