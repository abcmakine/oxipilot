// SPDX-License-Identifier: BSD-3-Clause
//! The STM32H7 flash controller for the write path: register access only.
//! Which bank and sector, which writes are whole words and what a status
//! means are [`oxiboot::h7_flash`]'s rules (host-tested): sectors by
//! `place`, words by `words_ok`, the status by `outcome` (a double ECC
//! error refuses).

use core::ptr::write_volatile;

use embassy_stm32::pac;
use oxiboot::chip::CHIP;
use oxiboot::h7_flash as rules;
use oxiboot::writer::{Fault, Flash};

/// The flash as the write path drives it.
pub struct H7Flash;

impl H7Flash {
    fn bank(b: u8) -> pac::flash::Bank {
        pac::FLASH.bank(usize::from(b))
    }

    fn unlock(b: u8) {
        let r = Self::bank(b);
        if r.cr().read().0 & rules::CR_LOCK != 0 {
            r.keyr().write_value(rules::KEYS[0]);
            r.keyr().write_value(rules::KEYS[1]);
        }
    }

    /// Waits until the bank is idle (feeding the watchdog), leaves its CR
    /// with neither PG nor SER, and reads the status.
    fn finish(b: u8) -> Result<(), Fault> {
        let r = Self::bank(b);
        let mut sr = r.sr().read().0;
        while !rules::idle(sr) {
            crate::stm32h7::feed();
            sr = r.sr().read().0;
        }
        r.cr()
            .write_value(pac::flash::regs::Cr(rules::CR_PSIZE_X32));
        rules::outcome(sr).map_err(|_| Fault)
    }
}

impl Flash for H7Flash {
    fn erase(&mut self, n: usize) -> Result<(), Fault> {
        let p = rules::place(&CHIP, n).ok_or(Fault)?;
        let r = Self::bank(p.bank);
        Self::unlock(p.bank);
        crate::stm32h7::feed();
        r.ccr().write_value(pac::flash::regs::Ccr(rules::CCR_ALL));
        let cr = rules::erase_cr(p.snb);
        r.cr().write_value(pac::flash::regs::Cr(cr));
        r.cr()
            .write_value(pac::flash::regs::Cr(cr | rules::CR_START));
        cortex_m::asm::dsb();
        let res = Self::finish(p.bank);
        crate::stm32h7::feed();
        res
    }

    fn program(&mut self, addr: u32, data: &[u8]) -> Result<(), Fault> {
        if !rules::words_ok(addr, data.len(), CHIP.program_bytes) {
            return Err(Fault);
        }
        let bank = rules::bank_of(addr).ok_or(Fault)?;
        let r = Self::bank(bank);
        Self::unlock(bank);
        let unit = CHIP.program_bytes as usize;
        for (i, word) in data.chunks_exact(unit).enumerate() {
            crate::stm32h7::feed();
            r.ccr().write_value(pac::flash::regs::Ccr(rules::CCR_ALL));
            r.cr().write_value(pac::flash::regs::Cr(rules::PROGRAM_CR));
            cortex_m::asm::dsb();
            let at = addr + (i * unit) as u32;
            for (k, w) in word.chunks_exact(4).enumerate() {
                let v = u32::from_le_bytes([w[0], w[1], w[2], w[3]]);
                // SAFETY: `at` is a flash-word boundary inside the bank
                // (`words_ok`), erased by the write path before; with PG
                // set, these aligned 32-bit writes fill the controller's
                // word buffer in order, as RM0433 requires, and nothing
                // else writes the flash meanwhile.
                unsafe { write_volatile((at + 4 * k as u32) as *mut u32, v) };
            }
            cortex_m::asm::dsb();
            Self::finish(bank)?;
        }
        Ok(())
    }

    fn view(&self, addr: u32, len: u32) -> &[u8] {
        crate::stm32h7::mapped(addr, len)
    }
}
