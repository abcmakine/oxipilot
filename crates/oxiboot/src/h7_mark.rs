// SPDX-License-Identifier: BSD-3-Clause
//! The H7's ECC-fault mark (ADR-0042, "H7 family"). A read of a
//! half-written flash word (a power cut during a program) raises a double
//! ECC error, which is a bus fault on the H7. The fault handler records
//! which region faulted ([`fault_mark`]) in RTC backup register 1 and
//! resets; the next start skips that region ([`skip`]: the board image
//! gives the chip's defaults, slot A gives no firmware, so USB DFU) until
//! a download rewrites it ([`after_download`]). Bits add up, so two
//! damaged regions never make the chip alternate between them.
//!
//! **Source:** the fail-address register's unit (flash words within the
//! bank, bits 14:0) is as RM0433 describes it from the author's reading,
//! not yet compared with the document.

use crate::h7_flash::{BANK_BYTES, FLASH_BASE, SR_DBECCERR, WORD};
use crate::layout::Chip;
use crate::writer::Target;

/// FAR: the failing flash word's index within its bank.
pub const FAR_WORD: u32 = 0x7FFF;
/// The RTC backup register holding the mark (register 0 is the request
/// word; the firmware uses no other).
pub const MARK_REGISTER: usize = 1;
/// The mark's upper half; the lower bits name the regions.
pub const MARK_MAGIC: u32 = 0xECC0_0000;
/// Mask of the magic.
pub const MARK_MAGIC_MASK: u32 = 0xFFFF_0000;
/// Mark bit: the board image faulted.
pub const MARK_BOARD: u32 = 1 << 0;
/// Mark bit: slot A faulted.
pub const MARK_SLOT: u32 = 1 << 1;

/// The regions a start does not read.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Skip {
    /// Use the chip's defaults instead of reading the board image.
    pub board_image: bool,
    /// Treat slot A as empty (USB DFU, no timeout).
    pub slot_a: bool,
}

/// The address a bank's fail-address register names, if its double-ECC
/// flag is set.
#[must_use]
pub const fn ecc_address(bank: u8, sr: u32, far: u32) -> Option<u32> {
    if sr & SR_DBECCERR == 0 || bank > 1 {
        return None;
    }
    Some(FLASH_BASE + bank as u32 * BANK_BYTES + (far & FAR_WORD) * WORD)
}

/// The mark after a fault: `old` (the register as found; kept only if it
/// is a mark) with the region of each bank's double-ECC address added.
/// `sr` and `far` are banks 1 and 2. A fault that names no region of the
/// layout (OxiBoot's own code, the parameters) adds nothing: OxiBoot then
/// only resets.
#[must_use]
pub fn fault_mark(old: u32, sr: [u32; 2], far: [u32; 2], chip: &Chip) -> u32 {
    let mut bits = if old & MARK_MAGIC_MASK == MARK_MAGIC {
        old & (MARK_BOARD | MARK_SLOT)
    } else {
        0
    };
    for bank in 0..2u8 {
        let i = usize::from(bank);
        if let Some(a) = ecc_address(bank, sr[i], far[i]) {
            if a >= chip.board_image.origin && a < chip.board_image.end() {
                bits |= MARK_BOARD;
            }
            if a >= chip.slot_a.origin && a < chip.slot_a.end() {
                bits |= MARK_SLOT;
            }
        }
    }
    if bits == 0 { old } else { MARK_MAGIC | bits }
}

/// What a start skips for the mark it found.
#[must_use]
pub const fn skip(mark: u32) -> Skip {
    if mark & MARK_MAGIC_MASK != MARK_MAGIC {
        return Skip {
            board_image: false,
            slot_a: false,
        };
    }
    Skip {
        board_image: mark & MARK_BOARD != 0,
        slot_a: mark & MARK_SLOT != 0,
    }
}

/// The mark after a download to `t` ended well: that region is whole
/// again. The last bit cleared clears the register.
#[must_use]
pub const fn after_download(mark: u32, t: Target) -> u32 {
    if mark & MARK_MAGIC_MASK != MARK_MAGIC {
        return 0;
    }
    let bits = mark
        & (MARK_BOARD | MARK_SLOT)
        & !match t {
            Target::Board => MARK_BOARD,
            Target::Firmware => MARK_SLOT,
            Target::OxiBoot => 0,
        };
    if bits == 0 { 0 } else { MARK_MAGIC | bits }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::h7_flash::SR_SNECCERR;
    use crate::h7_flash::tests::h743;

    fn far_of(addr: u32) -> u32 {
        (addr - FLASH_BASE) % BANK_BYTES / WORD
    }

    #[test]
    fn a_fault_in_slot_a_makes_the_next_start_skip_it() {
        let c = h743();
        let a = c.slot_a.origin + 0x4_0020;
        let m = fault_mark(0, [SR_DBECCERR, 0], [far_of(a), 0], &c);
        assert_eq!(
            skip(m),
            Skip {
                board_image: false,
                slot_a: true
            }
        );
    }

    #[test]
    fn a_fault_in_the_board_image_makes_the_next_start_use_the_defaults() {
        let c = h743();
        let a = c.board_image.origin + 0x40;
        let m = fault_mark(0, [SR_DBECCERR, 0], [far_of(a), 0], &c);
        assert_eq!(
            skip(m),
            Skip {
                board_image: true,
                slot_a: false
            }
        );
    }

    #[test]
    fn faults_add_up_so_two_bad_regions_never_loop() {
        // A start that skipped the board image then faulted in slot A keeps
        // both bits: the next start reads neither.
        let c = h743();
        let m1 = fault_mark(0, [SR_DBECCERR, 0], [far_of(c.board_image.origin), 0], &c);
        let m2 = fault_mark(m1, [SR_DBECCERR, 0], [far_of(c.slot_a.origin), 0], &c);
        assert_eq!(
            skip(m2),
            Skip {
                board_image: true,
                slot_a: true
            }
        );
    }

    #[test]
    fn a_fault_outside_the_read_regions_or_without_the_flag_marks_nothing() {
        let c = h743();
        // OxiBoot's own sector, a bank-2 parameter sector, no flag at all.
        assert_eq!(fault_mark(0, [SR_DBECCERR, 0], [0x10, 0], &c), 0);
        assert_eq!(
            fault_mark(0, [0, SR_DBECCERR], [0, far_of(0x081C_0000)], &c),
            0
        );
        assert_eq!(fault_mark(0, [0, 0], [far_of(c.slot_a.origin), 0], &c), 0);
        // A register holding something else is left as it was.
        assert_eq!(fault_mark(0x1234, [0, 0], [0, 0], &c), 0x1234);
        assert_eq!(skip(0x1234), Skip::default());
        assert_eq!(skip(0), Skip::default());
    }

    #[test]
    fn a_bank_2_address_is_found_from_its_own_fail_register() {
        assert_eq!(ecc_address(1, SR_DBECCERR, 3), Some(0x0810_0060));
        assert_eq!(ecc_address(0, SR_DBECCERR, FAR_WORD), Some(0x080F_FFE0));
        assert_eq!(ecc_address(0, SR_SNECCERR, 3), None);
        assert_eq!(ecc_address(2, SR_DBECCERR, 3), None);
    }

    #[test]
    fn a_download_clears_only_its_own_region_from_the_mark() {
        let both = MARK_MAGIC | MARK_BOARD | MARK_SLOT;
        assert_eq!(
            after_download(both, Target::Firmware),
            MARK_MAGIC | MARK_BOARD
        );
        assert_eq!(after_download(both, Target::Board), MARK_MAGIC | MARK_SLOT);
        assert_eq!(after_download(both, Target::OxiBoot), both);
        assert_eq!(after_download(MARK_MAGIC | MARK_SLOT, Target::Firmware), 0);
        assert_eq!(after_download(0x1234, Target::Firmware), 0);
    }
}
