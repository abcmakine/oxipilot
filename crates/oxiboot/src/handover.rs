// SPDX-License-Identifier: BSD-3-Clause
//! The hand-over to the firmware (ADR-0042, "OB4b notes"; book
//! `subsystems/oxiboot.md`, "Hand-over contract"): the chip is put back in
//! the state a reset leaves before OxiBoot branches into the firmware.
//!
//! The sequence is data here, so its order, the registers it writes and
//! the values it leaves are host-tested; the family binary only runs it
//! (one volatile access per step) and then does the last core steps that
//! are not memory writes (BASEPRI, CONTROL, MSP, VTOR, PRIMASK, branch).
//!
//! [`sequence`] is: interrupts already masked; [`QUIET`] (SysTick off,
//! every interrupt line disabled), the family plan ([`f4::PLAN`]: the
//! peripherals OxiBoot used through their reset lines, their clocks gated,
//! the clock tree back on the internal oscillator, flash wait states and
//! caches back to reset), [`CLEAR`] (every pending interrupt and exception
//! cleared, priorities and the FPU back to reset). What a reset would
//! clear but OxiBoot keeps on purpose is listed in the book's contract.

/// One step: a 32-bit register access at an absolute address.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Op {
    /// Write `value` at `addr`.
    Write {
        /// Register address.
        addr: u32,
        /// The value written.
        value: u32,
    },
    /// Write `value` to `words` consecutive registers from `addr`.
    Fill {
        /// First register's address.
        addr: u32,
        /// How many 32-bit registers.
        words: u8,
        /// The value written to each.
        value: u32,
    },
    /// Read, clear the bits of `clear`, set those of `set`, write back.
    Modify {
        /// Register address.
        addr: u32,
        /// Bits cleared.
        clear: u32,
        /// Bits set.
        set: u32,
    },
    /// Read until `(value & mask) == want` (a clock-ready flag, a switch).
    Wait {
        /// Register address.
        addr: u32,
        /// Bits compared.
        mask: u32,
        /// Their value when done.
        want: u32,
    },
}

/// The order the family binary runs: [`QUIET`], the family's plan,
/// [`CLEAR`]. Pendings raised while the peripherals are torn down are
/// cleared after them.
#[must_use]
pub const fn sequence(family: &'static [Op]) -> [&'static [Op]; 3] {
    [QUIET, family, CLEAR]
}

// The H7 family's plan (ADR-0042 "H7 family"), only where it runs.
#[cfg(any(test, oxi_family = "stm32h7"))]
pub mod h7;

// --- the core (ARMv7-M, every Cortex-M4 and Cortex-M7 family) ---------------

/// SysTick control and status (`SYST_CSR`).
pub const SYST_CSR: u32 = 0xE000_E010;
/// SysTick current value (`SYST_CVR`; any write clears it and COUNTFLAG).
pub const SYST_CVR: u32 = 0xE000_E018;
/// NVIC interrupt clear-enable, first word (`NVIC_ICER0`).
pub const NVIC_ICER: u32 = 0xE000_E180;
/// NVIC interrupt clear-pending, first word (`NVIC_ICPR0`).
pub const NVIC_ICPR: u32 = 0xE000_E280;
/// NVIC interrupt priority, first word (`NVIC_IPR0`).
pub const NVIC_IPR: u32 = 0xE000_E400;
/// Interrupt control and state (`ICSR`).
pub const SCB_ICSR: u32 = 0xE000_ED04;
/// Vector table offset (`VTOR`), written by the binary's last step.
pub const SCB_VTOR: u32 = 0xE000_ED08;
/// System handler priorities, first of three (`SHPR1`).
pub const SCB_SHPR: u32 = 0xE000_ED18;
/// System handler control and state (`SHCSR`: fault enables).
pub const SCB_SHCSR: u32 = 0xE000_ED24;
/// Coprocessor access control (`CPACR`: the FPU's enable).
pub const SCB_CPACR: u32 = 0xE000_ED88;
/// FP context control (`FPCCR`: lazy stacking).
pub const FPU_FPCCR: u32 = 0xE000_EF34;

/// Interrupt lines a Cortex-M4 or M7 can have (240): every NVIC enable
/// and pending word. Words past the chip's last line read as zero and
/// ignore writes, so no family table is needed.
pub const NVIC_LINES: u16 = 240;
/// Enable and pending words for [`NVIC_LINES`].
pub const NVIC_WORDS: u8 = NVIC_LINES.div_ceil(32) as u8;
/// Priority words for [`NVIC_LINES`] (one byte per line).
pub const IPR_WORDS: u8 = NVIC_LINES.div_ceil(4) as u8;

/// `ICSR.PENDSTCLR`: clears a pending SysTick.
pub const ICSR_PENDSTCLR: u32 = 1 << 25;
/// `ICSR.PENDSVCLR`: clears a pending PendSV.
pub const ICSR_PENDSVCLR: u32 = 1 << 27;
/// `FPCCR` at reset: automatic and lazy state preservation on, no lazy
/// state pending (`LSPACT` 0).
pub const FPCCR_RESET: u32 = 0xC000_0000;

/// First, with interrupts masked: nothing new can become pending from
/// SysTick, and no line can be taken once PRIMASK is cleared.
pub const QUIET: &[Op] = &[
    Op::Write {
        addr: SYST_CSR,
        value: 0,
    },
    Op::Fill {
        addr: NVIC_ICER,
        words: NVIC_WORDS,
        value: !0,
    },
];

/// Last, after the family's peripherals are reset: every pending line and
/// exception cleared, priorities, fault enables and the FPU as at reset.
/// The FPU's access is withdrawn last; nothing after it uses the FPU, and
/// the binary's final step clears `CONTROL.FPCA`.
pub const CLEAR: &[Op] = &[
    Op::Write {
        addr: SYST_CVR,
        value: 0,
    },
    Op::Fill {
        addr: NVIC_ICPR,
        words: NVIC_WORDS,
        value: !0,
    },
    Op::Fill {
        addr: NVIC_IPR,
        words: IPR_WORDS,
        value: 0,
    },
    Op::Fill {
        addr: SCB_SHPR,
        words: 3,
        value: 0,
    },
    Op::Write {
        addr: SCB_SHCSR,
        value: 0,
    },
    Op::Write {
        addr: SCB_ICSR,
        value: ICSR_PENDSTCLR | ICSR_PENDSVCLR,
    },
    Op::Write {
        addr: FPU_FPCCR,
        value: FPCCR_RESET,
    },
    Op::Write {
        addr: SCB_CPACR,
        value: 0,
    },
];

// --- the STM32F4 family (RM0090) ---------------------------------------------

/// The STM32F4 family's plan and its register facts (RM0090; offsets and
/// bit positions as `stm32-metapac` 21.0.0 has them for the F405).
pub mod f4 {
    use super::Op;

    const RCC: u32 = 0x4002_3800;
    const FLASH: u32 = 0x4002_3C00;
    const EXTI: u32 = 0x4001_3C00;

    /// `RCC_CR`.
    pub const RCC_CR: u32 = RCC;
    /// `RCC_PLLCFGR`.
    pub const RCC_PLLCFGR: u32 = RCC + 0x04;
    /// `RCC_CFGR`.
    pub const RCC_CFGR: u32 = RCC + 0x08;
    /// `RCC_CIR`.
    pub const RCC_CIR: u32 = RCC + 0x0C;
    /// `RCC_AHB1RSTR`.
    pub const RCC_AHB1RSTR: u32 = RCC + 0x10;
    /// `RCC_AHB2RSTR`.
    pub const RCC_AHB2RSTR: u32 = RCC + 0x14;
    /// `RCC_APB1RSTR`.
    pub const RCC_APB1RSTR: u32 = RCC + 0x20;
    /// `RCC_APB2RSTR`.
    pub const RCC_APB2RSTR: u32 = RCC + 0x24;
    /// `RCC_AHB1ENR`.
    pub const RCC_AHB1ENR: u32 = RCC + 0x30;
    /// `RCC_AHB2ENR`.
    pub const RCC_AHB2ENR: u32 = RCC + 0x34;
    /// `RCC_APB1ENR`.
    pub const RCC_APB1ENR: u32 = RCC + 0x40;
    /// `RCC_APB2ENR`.
    pub const RCC_APB2ENR: u32 = RCC + 0x44;
    /// `RCC_CSR` (reset flags: kept, the firmware reads them).
    pub const RCC_CSR: u32 = RCC + 0x74;
    /// `RCC_PLLI2SCFGR`.
    pub const RCC_PLLI2SCFGR: u32 = RCC + 0x84;
    /// `FLASH_ACR`.
    pub const FLASH_ACR: u32 = FLASH;
    /// `FLASH_SR`.
    pub const FLASH_SR: u32 = FLASH + 0x0C;
    /// `FLASH_CR`.
    pub const FLASH_CR: u32 = FLASH + 0x10;
    /// `FLASH_OPTCR` (the option bytes as loaded).
    pub const FLASH_OPTCR: u32 = FLASH + 0x14;
    /// `EXTI_IMR`; `EMR`, `RTSR`, `FTSR` follow, `PR` at +0x14.
    pub const EXTI_IMR: u32 = EXTI;
    /// `EXTI_PR`.
    pub const EXTI_PR: u32 = EXTI + 0x14;

    /// `RCC_CR` bits.
    pub const CR_HSION: u32 = 1 << 0;
    /// HSI ready.
    pub const CR_HSIRDY: u32 = 1 << 1;
    /// HSE on.
    pub const CR_HSEON: u32 = 1 << 16;
    /// HSE ready.
    pub const CR_HSERDY: u32 = 1 << 17;
    /// HSE bypass (writable only with the HSE off).
    pub const CR_HSEBYP: u32 = 1 << 18;
    /// Clock security system.
    pub const CR_CSSON: u32 = 1 << 19;
    /// Main PLL on.
    pub const CR_PLLON: u32 = 1 << 24;
    /// Main PLL ready.
    pub const CR_PLLRDY: u32 = 1 << 25;
    /// I2S PLL on.
    pub const CR_PLLI2SON: u32 = 1 << 26;
    /// I2S PLL ready.
    pub const CR_PLLI2SRDY: u32 = 1 << 27;
    /// `RCC_CR` written by the plan: HSI on, its trim at the reset 16,
    /// every other oscillator and the clock security system off.
    pub const CR_WRITE: u32 = CR_HSION | (16 << 3);
    /// `RCC_CR` at reset (HSIRDY follows HSION; HSICAL is the factory's).
    pub const CR_RESET: u32 = CR_WRITE | CR_HSIRDY;
    /// `RCC_CFGR.SWS`: the clock in use (0: HSI).
    pub const CFGR_SWS: u32 = 0b11 << 2;
    /// `RCC_PLLCFGR` at reset.
    pub const PLLCFGR_RESET: u32 = 0x2400_3010;
    /// `RCC_PLLI2SCFGR` at reset.
    pub const PLLI2SCFGR_RESET: u32 = 0x2000_3000;
    /// `RCC_AHB1ENR` at reset: only the CCM data RAM's clock.
    pub const AHB1ENR_RESET: u32 = 1 << 20;
    /// `RCC_CIR`: every ready and CSS flag cleared, every interrupt off.
    pub const CIR_CLEAR: u32 = 0x00FF_0000;
    /// `FLASH_ACR.LATENCY`.
    pub const ACR_LATENCY: u32 = 0xF;
    /// `FLASH_ACR` instruction and data cache reset (only with the caches
    /// off).
    pub const ACR_CACHE_RESET: u32 = (1 << 11) | (1 << 12);
    /// `FLASH_ACR` instruction and data cache enables.
    pub const ACR_CACHE_ON: u32 = (1 << 9) | (1 << 10);
    /// `FLASH_SR` error and end flags (write 1 to clear).
    pub const SR_CLEAR: u32 = 0xF3;
    /// `FLASH_CR` at reset: locked.
    pub const FLASH_CR_RESET: u32 = 1 << 31;
    /// `FLASH_OPTCR.WDG_SW`: 1 software watchdog, 0 started by hardware.
    pub const OPTCR_WDG_SW: u32 = 1 << 5;
    /// EXTI lines on the F405/F407 (0 to 22).
    pub const EXTI_LINES: u32 = 0x007F_FFFF;

    /// Whether the option bytes start the independent watchdog at every
    /// reset. Only then does OxiBoot stretch and feed it (ADR-0042 part 3):
    /// started once, it cannot be stopped short of a reset, and the
    /// firmware (and the ROM loader the firmware can enter) would inherit
    /// it.
    #[must_use]
    pub const fn hardware_watchdog(optcr: u32) -> bool {
        optcr & OPTCR_WDG_SW == 0
    }

    const fn write(addr: u32, value: u32) -> Op {
        Op::Write { addr, value }
    }

    const fn wait(addr: u32, mask: u32, want: u32) -> Op {
        Op::Wait { addr, mask, want }
    }

    /// The F4 plan, in order.
    ///
    /// 1. Every peripheral on AHB1, AHB2, APB1 and APB2 (GPIO, USB OTG FS,
    ///    TIM11, PWR, SYSCFG, ...) pulsed through its reset line, then its
    ///    clock gated to the reset value. The backup domain (the request
    ///    word) and the IWDG are on none of these lines.
    /// 2. EXTI, which has no reset line, to its reset values.
    /// 3. The core back on the HSI: HSI on and ready, then selected; then
    ///    the PLLs, the crystal and the clock security system off, their
    ///    configuration registers back to reset once they have stopped;
    ///    HSE bypass cleared once the crystal is off; RCC flags cleared.
    /// 4. Flash: zero wait states only once the core runs at 16 MHz, the
    ///    caches off, then reset, then the access register at its reset
    ///    value; the controller's flags cleared and the controller locked.
    pub const PLAN: &[Op] = &[
        write(RCC_AHB1RSTR, !0),
        write(RCC_AHB1RSTR, 0),
        write(RCC_AHB2RSTR, !0),
        write(RCC_AHB2RSTR, 0),
        write(RCC_APB1RSTR, !0),
        write(RCC_APB1RSTR, 0),
        write(RCC_APB2RSTR, !0),
        write(RCC_APB2RSTR, 0),
        write(RCC_AHB1ENR, AHB1ENR_RESET),
        write(RCC_AHB2ENR, 0),
        write(RCC_APB1ENR, 0),
        write(RCC_APB2ENR, 0),
        Op::Fill {
            addr: EXTI_IMR,
            words: 4,
            value: 0,
        },
        write(EXTI_PR, EXTI_LINES),
        Op::Modify {
            addr: RCC_CR,
            clear: 0,
            set: CR_HSION,
        },
        wait(RCC_CR, CR_HSIRDY, CR_HSIRDY),
        write(RCC_CFGR, 0),
        wait(RCC_CFGR, CFGR_SWS, 0),
        write(RCC_CR, CR_WRITE),
        wait(RCC_CR, CR_HSERDY | CR_PLLRDY | CR_PLLI2SRDY, 0),
        write(RCC_CR, CR_WRITE),
        write(RCC_PLLCFGR, PLLCFGR_RESET),
        write(RCC_PLLI2SCFGR, PLLI2SCFGR_RESET),
        write(RCC_CIR, CIR_CLEAR),
        write(FLASH_ACR, 0),
        wait(FLASH_ACR, ACR_LATENCY, 0),
        write(FLASH_ACR, ACR_CACHE_RESET),
        write(FLASH_ACR, 0),
        write(FLASH_SR, SR_CLEAR),
        write(FLASH_CR, FLASH_CR_RESET),
    ];
}

#[cfg(test)]
mod tests {
    use super::f4::*;
    use super::*;
    use std::collections::BTreeMap;

    /// Every address a plan writes, expanded over `Fill`.
    fn written(plan: &[Op]) -> Vec<u32> {
        let mut out = Vec::new();
        for op in plan {
            match *op {
                Op::Write { addr, .. } | Op::Modify { addr, .. } => out.push(addr),
                Op::Fill { addr, words, .. } => {
                    out.extend((0..u32::from(words)).map(|i| addr + 4 * i));
                }
                Op::Wait { .. } => {}
            }
        }
        out
    }

    /// A register file with the F4 rules the plan depends on (RM0090):
    /// ready flags follow their enables, the clock switch follows a ready
    /// source, a PLL in use cannot be stopped, a PLL's configuration and
    /// HSE bypass are only written while stopped, the flash latency only
    /// drops once the core runs on the HSI, a cache reset only with the
    /// caches off. A rule broken is a test failure.
    struct F4Model {
        regs: BTreeMap<u32, u32>,
    }

    impl F4Model {
        /// OxiBoot as `embassy_stm32::init` leaves it: 168 MHz from the PLL
        /// on the crystal, 5 wait states with prefetch and caches, the
        /// peripherals it used clocked, USB and EXTI touched.
        fn running(hsi_on: bool) -> Self {
            let mut regs = BTreeMap::new();
            let hsi = if hsi_on { CR_HSION | CR_HSIRDY } else { 0 };
            regs.insert(
                RCC_CR,
                hsi | (16 << 3) | CR_HSEON | CR_HSERDY | CR_PLLON | CR_PLLRDY,
            );
            regs.insert(RCC_CFGR, 0b10 | (0b10 << 2) | (0b101 << 10) | (0b100 << 13));
            regs.insert(RCC_PLLCFGR, 0x0740_5408);
            regs.insert(RCC_PLLI2SCFGR, PLLI2SCFGR_RESET);
            regs.insert(RCC_AHB1ENR, AHB1ENR_RESET | 0x0F);
            regs.insert(RCC_AHB2ENR, 1 << 7);
            regs.insert(RCC_APB1ENR, 1 << 28);
            regs.insert(RCC_APB2ENR, (1 << 14) | (1 << 18));
            regs.insert(RCC_CSR, 1 << 28); // a software reset brought us here
            regs.insert(FLASH_ACR, 0x0705);
            regs.insert(FLASH_SR, 0x01);
            regs.insert(FLASH_CR, 0);
            regs.insert(EXTI_IMR, 0x1);
            regs.insert(EXTI_PR, 0x1);
            Self { regs }
        }

        fn get(&self, addr: u32) -> u32 {
            self.regs.get(&addr).copied().unwrap_or(0)
        }

        fn write(&mut self, addr: u32, v: u32) {
            let old = self.get(addr);
            let v = match addr {
                RCC_CR => {
                    let sws = (self.get(RCC_CFGR) & CFGR_SWS) >> 2;
                    let pll_src_hse = self.get(RCC_PLLCFGR) & (1 << 22) != 0;
                    let mut v = v;
                    if sws == 0 {
                        v |= CR_HSION;
                    }
                    if sws == 2 {
                        v |= CR_PLLON;
                    }
                    if sws == 1 || (sws == 2 && pll_src_hse) {
                        v |= CR_HSEON;
                    }
                    if old & CR_HSERDY != 0 {
                        // HSEBYP is not writable while the crystal runs.
                        v = (v & !CR_HSEBYP) | (old & CR_HSEBYP);
                    }
                    // Ready flags are read-only; an oscillator turned off
                    // takes time to stop, so its flag clears on a later read
                    // (see `settle`).
                    let rdy = CR_HSIRDY | CR_HSERDY | CR_PLLRDY | CR_PLLI2SRDY;
                    (v & !rdy) | (old & rdy)
                }
                RCC_CFGR => {
                    let sw = v & 0b11;
                    let cr = self.get(RCC_CR);
                    let ready = match sw {
                        0 => cr & CR_HSIRDY != 0,
                        1 => cr & CR_HSERDY != 0,
                        2 => cr & CR_PLLRDY != 0,
                        _ => false,
                    };
                    assert!(ready, "switch to a clock that is not ready");
                    (v & !CFGR_SWS) | (sw << 2)
                }
                RCC_PLLCFGR => {
                    assert_eq!(self.get(RCC_CR) & CR_PLLRDY, 0, "PLLCFGR with the PLL on");
                    v
                }
                RCC_PLLI2SCFGR => {
                    assert_eq!(self.get(RCC_CR) & CR_PLLI2SRDY, 0, "PLLI2SCFGR on");
                    v
                }
                RCC_CIR => 0,
                FLASH_ACR => {
                    if v & ACR_LATENCY < old & ACR_LATENCY {
                        assert_eq!(
                            self.get(RCC_CFGR) & CFGR_SWS,
                            0,
                            "latency down above 16 MHz"
                        );
                    }
                    if v & ACR_CACHE_RESET != 0 {
                        assert_eq!(old & ACR_CACHE_ON, 0, "cache reset with a cache on");
                    }
                    v & !ACR_CACHE_RESET
                }
                FLASH_SR | EXTI_PR => old & !v,
                _ => v,
            };
            self.regs.insert(addr, v);
        }

        /// What a read sees: oscillators turned on become ready, those
        /// turned off stop.
        fn settle(&mut self, addr: u32) -> u32 {
            if addr == RCC_CR {
                let mut cr = self.get(RCC_CR);
                for (on, rdy) in [
                    (CR_HSION, CR_HSIRDY),
                    (CR_HSEON, CR_HSERDY),
                    (CR_PLLON, CR_PLLRDY),
                    (CR_PLLI2SON, CR_PLLI2SRDY),
                ] {
                    cr = if cr & on != 0 { cr | rdy } else { cr & !rdy };
                }
                self.regs.insert(RCC_CR, cr);
            }
            self.get(addr)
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
                        // One settle is all the model has: a wait it does
                        // not satisfy would spin forever on the chip.
                        let v = self.settle(addr);
                        assert_eq!(v & mask, want, "wait at {addr:#010x} never ends");
                    }
                }
            }
        }
    }

    #[test]
    fn the_order_is_quiet_family_clear() {
        let s = sequence(PLAN);
        assert_eq!(s[0], QUIET);
        assert_eq!(s[1], PLAN);
        assert_eq!(s[2], CLEAR);
    }

    #[test]
    fn systick_stops_before_any_line_is_disabled() {
        assert_eq!(
            QUIET[0],
            Op::Write {
                addr: SYST_CSR,
                value: 0
            }
        );
    }

    #[test]
    fn every_nvic_line_is_disabled_and_cleared() {
        let disabled = written(QUIET);
        let cleared = written(CLEAR);
        for w in 0..8 {
            assert!(disabled.contains(&(NVIC_ICER + 4 * w)), "ICER{w}");
            assert!(cleared.contains(&(NVIC_ICPR + 4 * w)), "ICPR{w}");
        }
        // 240 lines: ICER0..7 end at 0xE000_E19C, IPR0..59 at 0xE000_E4EC.
        assert_eq!(disabled.iter().max(), Some(&0xE000_E19C));
        assert!(cleared.contains(&0xE000_E4EC));
        assert!(!cleared.contains(&0xE000_E4F0));
    }

    #[test]
    fn icsr_only_clears_never_sets_a_pending_exception() {
        let pendsvset = 1 << 28;
        let pendstset = 1 << 26;
        let nmipendset = 1 << 31;
        for op in CLEAR {
            if let Op::Write {
                addr: SCB_ICSR,
                value,
            } = *op
            {
                assert_eq!(value & (pendsvset | pendstset | nmipendset), 0);
                assert_eq!(value, ICSR_PENDSTCLR | ICSR_PENDSVCLR);
            }
        }
    }

    #[test]
    fn the_fpu_access_goes_last_and_lazy_state_is_cleared() {
        assert_eq!(
            CLEAR.last(),
            Some(&Op::Write {
                addr: SCB_CPACR,
                value: 0
            })
        );
        assert!(CLEAR.contains(&Op::Write {
            addr: FPU_FPCCR,
            value: FPCCR_RESET
        }));
        assert_eq!(FPCCR_RESET & 1, 0, "LSPACT clear");
    }

    #[test]
    fn pendings_are_cleared_after_the_peripherals_are_reset() {
        // A peripheral or RCC flag raised during the teardown would leave a
        // line pending; the clear runs after the family plan.
        let s = sequence(PLAN);
        let icpr_at = s.iter().position(|p| written(p).contains(&NVIC_ICPR));
        let rcc_at = s.iter().position(|p| written(p).contains(&RCC_AHB1RSTR));
        assert!(icpr_at > rcc_at);
    }

    #[test]
    fn every_address_is_aligned_and_in_core_or_peripheral_space() {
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
        // The plans never write VTOR: the binary's last step does, with the
        // firmware's table.
        assert!(
            sequence(PLAN)
                .iter()
                .all(|p| !written(p).contains(&SCB_VTOR))
        );
    }

    #[test]
    fn f4_every_reset_line_is_pulsed_and_released() {
        for r in [RCC_AHB1RSTR, RCC_AHB2RSTR, RCC_APB1RSTR, RCC_APB2RSTR] {
            let writes: Vec<u32> = PLAN
                .iter()
                .filter_map(|op| match *op {
                    Op::Write { addr, value } if addr == r => Some(value),
                    _ => None,
                })
                .collect();
            assert_eq!(writes, [!0, 0], "{r:#010x}");
        }
    }

    #[test]
    fn f4_clocks_are_gated_only_after_their_peripherals_were_reset() {
        let at = |a: u32| PLAN.iter().position(|op| written(&[*op]).contains(&a));
        for (rst, en) in [
            (RCC_AHB1RSTR, RCC_AHB1ENR),
            (RCC_AHB2RSTR, RCC_AHB2ENR),
            (RCC_APB1RSTR, RCC_APB1ENR),
            (RCC_APB2RSTR, RCC_APB2ENR),
        ] {
            assert!(at(rst) < at(en));
        }
    }

    /// The registers the F4 plan owns and their RM0090 reset values.
    const F4_RESET: &[(u32, u32)] = &[
        (RCC_CR, CR_RESET),
        (RCC_CFGR, 0),
        (RCC_PLLCFGR, PLLCFGR_RESET),
        (RCC_PLLI2SCFGR, PLLI2SCFGR_RESET),
        (RCC_CIR, 0),
        (RCC_AHB1RSTR, 0),
        (RCC_AHB2RSTR, 0),
        (RCC_APB1RSTR, 0),
        (RCC_APB2RSTR, 0),
        (RCC_AHB1ENR, AHB1ENR_RESET),
        (RCC_AHB2ENR, 0),
        (RCC_APB1ENR, 0),
        (RCC_APB2ENR, 0),
        (FLASH_ACR, 0),
        (FLASH_SR, 0),
        (FLASH_CR, FLASH_CR_RESET),
        (EXTI_IMR, 0),
        (EXTI_IMR + 4, 0),
        (EXTI_IMR + 8, 0),
        (EXTI_IMR + 12, 0),
        (EXTI_PR, 0),
    ];

    #[test]
    fn f4_plan_leaves_reset_values_from_168_mhz_on_the_crystal() {
        for hsi_on in [true, false] {
            let mut m = F4Model::running(hsi_on);
            m.run(PLAN);
            for &(addr, want) in F4_RESET {
                assert_eq!(m.get(addr), want, "{addr:#010x}, HSI on before: {hsi_on}");
            }
        }
    }

    #[test]
    fn f4_plan_keeps_the_reset_flags_for_the_firmware() {
        let mut m = F4Model::running(true);
        m.run(PLAN);
        assert_eq!(m.get(RCC_CSR), 1 << 28);
        assert!(!written(PLAN).contains(&RCC_CSR));
    }

    #[test]
    fn f4_plan_ends_with_hse_bypass_off_even_if_it_was_set() {
        let mut m = F4Model::running(true);
        let cr = m.get(RCC_CR);
        m.regs.insert(RCC_CR, cr | CR_HSEBYP);
        m.run(PLAN);
        assert_eq!(m.get(RCC_CR), CR_RESET);
    }

    #[test]
    fn f4_watchdog_is_stretched_only_when_the_option_bytes_start_it() {
        // RM0090: the option word as shipped (WDG_SW set, software).
        let shipped = 0x0FFF_AAED;
        assert!(!hardware_watchdog(shipped));
        assert!(hardware_watchdog(shipped & !OPTCR_WDG_SW));
    }
}
