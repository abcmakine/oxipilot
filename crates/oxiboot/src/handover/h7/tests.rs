// SPDX-License-Identifier: BSD-3-Clause
//! The H7 hand-over plan against a register model with the RM0433 rules
//! it depends on.

use super::*;
use crate::h7_flash::{CR_PSIZE_X32, CR_RESET, SR, SR_EOP, SR_SNECCERR};
use crate::handover::{self, sequence};
use std::collections::{BTreeMap, BTreeSet};

fn written(plan: &[Op]) -> Vec<u32> {
    plan.iter()
        .filter_map(|op| match *op {
            Op::Write { addr, .. } | Op::Modify { addr, .. } => Some(addr),
            Op::Fill { addr, .. } => Some(addr),
            Op::Wait { .. } => None,
        })
        .collect()
}

/// A register file with the H7 rules the plan depends on: ready flags
/// follow their enables, the switch follows a ready source, the source in
/// use cannot be stopped, a locked bank ignores CR writes except LOCK,
/// flag registers clear through CCR.
struct H7Model {
    regs: BTreeMap<u32, u32>,
}

impl H7Model {
    /// OxiBoot as embassy-stm32 leaves it on the H7: the core on the HSI,
    /// HSI48 on for USB, USB, GPIO, CRS and SYSCFG clocked, backup access
    /// on, both flash banks unlocked at x32, one wait state.
    fn running() -> Self {
        let mut regs = BTreeMap::new();
        regs.insert(SCB_CCR, 0x0004_0200);
        regs.insert(RCC_CR, CR_HSION | CR_HSIRDY | CR_HSI48ON | CR_HSI48RDY);
        regs.insert(RCC_CFGR, 0);
        regs.insert(RCC_D2CCIP2R, 0b11 << 20);
        regs.insert(RCC_AHB1ENR, 1 << 27);
        regs.insert(RCC_AHB4ENR, 0x7FF);
        regs.insert(RCC_APB1HENR, 1 << 1);
        regs.insert(RCC_APB4ENR, (1 << 1) | (1 << 16));
        regs.insert(RCC_RSR, 1 << 24);
        regs.insert(PWR_CR1, 0xF000_C000 | PWR_DBP);
        regs.insert(FLASH_ACR, 0x11);
        for b in 0..2 {
            regs.insert(bank_reg(b, CR), CR_PSIZE_X32);
            regs.insert(bank_reg(b, SR), SR_EOP | SR_SNECCERR);
        }
        Self { regs }
    }

    fn get(&self, a: u32) -> u32 {
        self.regs.get(&a).copied().unwrap_or(0)
    }

    fn write(&mut self, a: u32, v: u32) {
        let old = self.get(a);
        let v = match a {
            RCC_CR => {
                let sws = (self.get(RCC_CFGR) & CFGR_SWS) >> 3;
                let mut v = v;
                if sws == 0 {
                    v |= CR_HSION;
                }
                let rdy = CR_HSIRDY | CR_CSIRDY | CR_HSI48RDY | CR_HSERDY | CR_PLLRDY;
                (v & !rdy) | (old & rdy)
            }
            RCC_CFGR => {
                let sw = v & 0b111;
                assert_eq!(sw, 0, "the plan only switches to the HSI");
                assert_ne!(self.get(RCC_CR) & CR_HSIRDY, 0, "HSI not ready");
                v & !CFGR_SWS
            }
            x if x == bank_reg(0, CCR) || x == bank_reg(1, CCR) => {
                let sr = x - CCR + SR;
                let s = self.get(sr);
                self.regs.insert(sr, s & !v);
                0
            }
            x if x == bank_reg(0, CR) || x == bank_reg(1, CR) => {
                if old & CR_LOCK != 0 {
                    old
                } else {
                    v
                }
            }
            _ => v,
        };
        self.regs.insert(a, v);
    }

    fn settle(&mut self, a: u32) -> u32 {
        if a == RCC_CR {
            let mut cr = self.get(a);
            for (on, rdy) in [
                (CR_HSION, CR_HSIRDY),
                (CR_CSION, CR_CSIRDY),
                (CR_HSI48ON, CR_HSI48RDY),
                (CR_HSEON, CR_HSERDY),
                (CR_PLLON, CR_PLLRDY),
            ] {
                cr = if cr & on != 0 { cr | rdy } else { cr & !rdy };
            }
            self.regs.insert(a, cr);
        }
        self.get(a)
    }

    fn run(&mut self, plan: &[Op]) {
        for op in plan {
            match *op {
                Op::Write { addr, value } => self.write(addr, value),
                Op::Fill { addr, words, value } => {
                    for i in 0..u32::from(words) {
                        self.write(addr + 4 * i, value);
                    }
                }
                Op::Modify { addr, clear, set } => {
                    let v = self.settle(addr);
                    self.write(addr, (v & !clear) | set);
                }
                Op::Wait { addr, mask, want } => {
                    let v = self.settle(addr);
                    assert_eq!(v & mask, want, "wait at {addr:#010x} never ends");
                }
            }
        }
    }
}

#[test]
fn the_h7_plan_leaves_reset_values_and_the_caches_off() {
    let mut m = H7Model::running();
    m.run(PLAN);
    assert_eq!(m.get(SCB_CCR) & (CCR_IC | CCR_DC), 0);
    assert_eq!(m.get(RCC_CR), CR_HSION | CR_HSIRDY);
    assert_eq!(m.get(RCC_CFGR), 0);
    assert_eq!(m.get(RCC_D2CCIP2R) & D2CCIP2R_USBSEL, 0);
    for (rst, en, bits) in USED {
        assert_eq!(m.get(rst), 0, "{rst:#010x}");
        assert_eq!(m.get(en) & bits, 0, "{en:#010x}");
    }
    assert_eq!(m.get(PWR_CR1) & PWR_DBP, 0);
    assert_eq!(m.get(FLASH_ACR), ACR_RESET);
    for b in 0..2 {
        assert_eq!(m.get(bank_reg(b, CR)), CR_RESET);
        assert_eq!(m.get(bank_reg(b, SR)), 0);
    }
}

#[test]
fn the_h7_plan_keeps_what_it_does_not_own() {
    let mut m = H7Model::running();
    m.run(PLAN);
    // The reset flags for the firmware, the RTC's bus clock, PWR_CR1's
    // other bits.
    assert_eq!(m.get(RCC_RSR), 1 << 24);
    assert_eq!(m.get(RCC_APB4ENR), 1 << 16);
    assert_eq!(m.get(PWR_CR1), 0xF000_C000);
    assert!(!written(PLAN).contains(&RCC_RSR));
}

#[test]
fn the_h7_plan_only_clears_clock_enables_never_sets_one() {
    for op in PLAN {
        if let Op::Modify { addr, set, .. } = *op
            && USED.iter().any(|&(_, en, _)| en == addr)
        {
            assert_eq!(set, 0, "{addr:#010x}");
        }
    }
}

#[test]
fn the_h7_plan_on_locked_banks_changes_nothing_in_them() {
    // A start straight from the decision: the banks were never unlocked.
    let mut m = H7Model::running();
    for b in 0..2 {
        m.regs.insert(bank_reg(b, CR), CR_RESET);
    }
    m.run(PLAN);
    for b in 0..2 {
        assert_eq!(m.get(bank_reg(b, CR)), CR_RESET);
    }
}

#[test]
fn the_caches_go_off_before_any_peripheral_is_touched() {
    assert_eq!(written(&PLAN[..1]), [SCB_CCR]);
    assert_eq!(
        PLAN[1],
        Op::Write {
            addr: SCB_ICIALLU,
            value: 0
        }
    );
}

#[test]
fn every_h7_address_is_aligned_and_in_core_or_peripheral_space() {
    for part in sequence(PLAN) {
        for op in part {
            let addr = match *op {
                Op::Write { addr, .. }
                | Op::Fill { addr, .. }
                | Op::Modify { addr, .. }
                | Op::Wait { addr, .. } => addr,
            };
            assert_eq!(addr % 4, 0, "{addr:#010x}");
            let core = (0xE000_E000..0xE000_F000).contains(&addr);
            let periph = (0x4000_0000..0x6000_0000).contains(&addr);
            assert!(core || periph, "{addr:#010x}");
        }
    }
    assert!(!written(PLAN).contains(&handover::SCB_VTOR));
    let addrs: BTreeSet<u32> = written(PLAN).into_iter().collect();
    assert!(addrs.contains(&SCB_CCR));
}
