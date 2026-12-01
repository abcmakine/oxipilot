// SPDX-License-Identifier: BSD-3-Clause
//! The H7 family's rules against the H743's own MCU table (read here, so
//! a table change that breaks OxiBoot's H7 side fails on the host).

use super::*;
use crate::check;
use crate::handover::{self, sequence};
use crate::layout::{Region, Sector};
use crate::writer::{CHUNK, Error, Fault, Flash, Writer};
use oxi_board::fwstamp::mcuboot::{self, BOARD_CLASS_ANY, Identity, Pack, Version};
use std::collections::{BTreeMap, BTreeSet};

const V: u32 = 0x0001_0000;

fn leak<T>(v: Vec<T>) -> &'static [T] {
    Box::leak(v.into_boxed_slice())
}

/// `mcu/stm32h743.toml` as OxiBoot's build would see it (the same steps
/// as build.rs, which the default host build runs for the F405).
fn h743() -> Chip {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../mcu/stm32h743.toml");
    let mcu = oxi_board::mcu::load(std::path::Path::new(path)).unwrap();
    let l = oxi_board::layout::resolve(&mcu).unwrap().unwrap();
    let flash = mcu.flash.as_ref().unwrap();
    let region = |r: &oxi_board::layout::Region| Region {
        origin: r.origin,
        length: r.length,
        first: r.sectors[0],
        count: u8::try_from(r.sectors.len()).unwrap(),
    };
    Chip {
        mcu: Box::leak(mcu.mcu.name.clone().into_boxed_str()),
        dev_id: u32::from(mcu.mcu.dev_id.unwrap()),
        dev_id_register: mcu.mcu.dev_id_register.unwrap(),
        layout_name: Box::leak(l.name.clone().into_boxed_str()),
        layout_id: l.id,
        sectors: leak(
            flash
                .sectors
                .iter()
                .map(|s| Sector {
                    origin: s.origin,
                    length: s.length,
                })
                .collect(),
        ),
        oxiboot: region(&l.oxiboot),
        slot_a: region(&l.slot_a),
        board_image: region(&l.board_image),
        staging: l.spare.first().map(region),
        program_bytes: flash.program_bytes.unwrap(),
        vector_align: mcu.mcu.vector_table_align.unwrap(),
        ram: leak(
            mcu.memory
                .iter()
                .filter(|m| m.kind == "ram")
                .map(|m| (m.origin, m.length))
                .collect(),
        ),
        vbus: oxi_board::image::NONE,
    }
}

// --- geometry -------------------------------------------------------------------

#[test]
fn every_h743_sector_is_named_by_its_bank_and_number() {
    let c = h743();
    assert_eq!(c.sectors.len(), 16);
    for n in 0..16 {
        let p = place(&c, n).unwrap();
        assert_eq!(usize::from(p.bank), n / 8, "sector {n}");
        assert_eq!(usize::from(p.snb), n % 8, "sector {n}");
    }
    assert_eq!(place(&c, 16), None);
}

#[test]
fn a_sector_list_with_a_gap_is_not_erased_past_the_gap() {
    let mut c = h743();
    let mut s = c.sectors.to_vec();
    s[4].origin += 0x1000;
    c.sectors = leak(s);
    assert!(place(&c, 3).is_some());
    assert_eq!(place(&c, 4), None);
    assert_eq!(place(&c, 5), None, "counted past a gap");
    // Bank 2 is counted on its own.
    assert_eq!(place(&c, 8), Some(Place { bank: 1, snb: 0 }));
}

#[test]
fn another_h7_chip_is_its_table_not_code() {
    // A single-bank part with 128 KB sectors (an RM0468 chip, 1 MB) and a
    // small one with one sector: the sector numbers follow the table.
    let mut c = h743();
    c.sectors = leak(c.sectors[..8].to_vec());
    assert_eq!(place(&c, 7), Some(Place { bank: 0, snb: 7 }));
    assert_eq!(place(&c, 8), None);
    c.sectors = leak(c.sectors[..1].to_vec());
    assert_eq!(place(&c, 0), Some(Place { bank: 0, snb: 0 }));
    // A sector reaching into the next bank, or a ninth in one bank, is a
    // table error.
    let mut s = c.sectors.to_vec();
    s[0].length = 0x10_0001;
    c.sectors = leak(s);
    assert_eq!(place(&c, 0), None);
    let nine: Vec<Sector> = (0..9)
        .map(|i| Sector {
            origin: FLASH_BASE + i * 0x1_0000,
            length: 0x1_0000,
        })
        .collect();
    c.sectors = leak(nine);
    assert_eq!(place(&c, 7), Some(Place { bank: 0, snb: 7 }));
    assert_eq!(place(&c, 8), None);
}

#[test]
fn the_h743_layout_is_oxiboot_in_sector_0_and_slot_a_where_the_firmware_runs() {
    let c = h743();
    assert_eq!(
        (c.oxiboot.origin, c.oxiboot.length),
        (0x0800_0000, 0x2_0000)
    );
    assert_eq!((c.slot_a.origin, c.slot_a.length), (0x0802_0000, 0xA_0000));
    assert_eq!(c.board_image.origin, 0x080C_0000);
    assert_eq!(c.program_bytes, WORD);
    assert_eq!(c.vector_align, 1024);
    // No spare sector in H7-AB: OxiBoot's own update has no staging
    // region yet (a download to it is refused as "no region").
    assert_eq!(c.staging, None);
}

#[test]
fn a_program_is_whole_words_inside_one_bank() {
    assert!(words_ok(0x0802_0000, 32, WORD));
    assert!(words_ok(0x0802_0020, CHUNK, WORD));
    assert!(!words_ok(0x0802_0004, 32, WORD), "not on a word");
    assert!(!words_ok(0x0802_0000, 36, WORD), "not whole words");
    assert!(!words_ok(0x0802_0000, 0, WORD));
    assert!(!words_ok(0x080F_FFE0, 64, WORD), "across the banks");
    assert!(words_ok(0x081F_FFE0, 32, WORD));
    assert!(!words_ok(0x081F_FFE0, 64, WORD), "past the flash");
    assert!(!words_ok(0x07FF_FFE0, 32, WORD));
}

#[test]
fn bank_registers_are_four_bytes_in_and_a_page_apart() {
    assert_eq!(bank_reg(0, KEYR), 0x5200_2004);
    assert_eq!(bank_reg(0, CR), 0x5200_200C);
    assert_eq!(bank_reg(0, SR), 0x5200_2010);
    assert_eq!(bank_reg(0, CCR), 0x5200_2014);
    assert_eq!(bank_reg(1, CR), 0x5200_210C);
    assert_eq!(bank_reg(1, FAR), 0x5200_2160);
}

// --- status ---------------------------------------------------------------------

#[test]
fn a_double_ecc_error_is_a_refusal_and_a_corrected_one_is_not() {
    assert_eq!(outcome(0), Ok(()));
    assert_eq!(outcome(SR_EOP), Ok(()));
    assert_eq!(outcome(SR_EOP | SR_SNECCERR), Ok(()));
    assert_eq!(outcome(SR_DBECCERR), Err(FlashError::Ecc));
    assert_eq!(outcome(SR_EOP | SR_DBECCERR), Err(FlashError::Ecc));
}

#[test]
fn an_unfinished_or_protected_operation_is_not_success() {
    for b in [SR_BSY, SR_QW, SR_WBNE] {
        assert_eq!(outcome(b), Err(FlashError::Busy));
        assert!(!idle(b));
    }
    assert!(idle(SR_EOP | SR_DBECCERR));
    assert_eq!(outcome(SR_WRPERR), Err(FlashError::Protected));
    assert_eq!(outcome(SR_RDPERR), Err(FlashError::Protected));
    assert_eq!(outcome(SR_PGSERR), Err(FlashError::Sequence));
    assert_eq!(outcome(SR_STRBERR), Err(FlashError::Sequence));
    assert_eq!(outcome(SR_INCERR), Err(FlashError::Sequence));
    assert_eq!(outcome(SR_OPERR), Err(FlashError::Operation));
}

#[test]
fn every_flag_has_its_clear_bit_and_nothing_else_is_written() {
    assert_eq!(CCR_ALL, 0x1FEF_0000);
    assert_eq!(CCR_ALL & (SR_BSY | SR_WBNE | SR_QW), 0);
}

#[test]
fn an_erase_names_its_sector_at_x32() {
    assert_eq!(erase_cr(0), CR_SER | CR_PSIZE_X32);
    assert_eq!(erase_cr(7), CR_SER | CR_PSIZE_X32 | (7 << 8));
    assert_eq!(erase_cr(7) & CR_START, 0, "START is a second write");
    assert_eq!(PROGRAM_CR & CR_LOCK, 0);
}

#[test]
fn the_watchdog_is_stretched_only_when_the_option_bytes_start_it() {
    let shipped = 0x1FFF_AAF0 | OPTSR_IWDG1_SW;
    assert!(!hardware_watchdog(shipped));
    assert!(hardware_watchdog(shipped & !OPTSR_IWDG1_SW));
}

// --- the ECC-fault mark ---------------------------------------------------------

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

// --- the write path on H7 flash -------------------------------------------------

/// 2 MB of H7 flash: erases by bank and sector number, programs whole
/// words only into erased words, and refuses anything else as the
/// controller would (a sequence error).
struct H7Sim {
    mem: Vec<u8>,
    chip: Chip,
    erased: Vec<Place>,
    budget: Option<usize>,
}

impl H7Sim {
    fn new(chip: Chip) -> Self {
        Self {
            mem: (0..0x20_0000u32).map(|i| (i % 253) as u8).collect(),
            chip,
            erased: Vec::new(),
            budget: None,
        }
    }
    fn spend(&mut self) -> bool {
        match &mut self.budget {
            Some(0) => false,
            Some(n) => {
                *n -= 1;
                true
            }
            None => true,
        }
    }
}

impl Flash for H7Sim {
    fn erase(&mut self, n: usize) -> Result<(), Fault> {
        let p = place(&self.chip, n).ok_or(Fault)?;
        self.erased.push(p);
        let s = self.chip.sectors[n];
        let a = (s.origin - FLASH_BASE) as usize;
        let whole = self.spend();
        let len = if whole { s.length } else { s.length / 2 };
        self.mem[a..a + len as usize].fill(0xFF);
        if whole { Ok(()) } else { Err(Fault) }
    }
    fn program(&mut self, addr: u32, data: &[u8]) -> Result<(), Fault> {
        assert!(
            words_ok(addr, data.len(), self.chip.program_bytes),
            "{addr:#x} + {}",
            data.len()
        );
        let a = (addr - FLASH_BASE) as usize;
        if self.mem[a..a + data.len()].iter().any(|&b| b != 0xFF) {
            return Err(Fault);
        }
        let whole = self.spend();
        let len = if whole {
            data.len()
        } else {
            data.len() / 64 * 32
        };
        self.mem[a..a + len].copy_from_slice(&data[..len]);
        if whole { Ok(()) } else { Err(Fault) }
    }
    fn view(&self, addr: u32, len: u32) -> &[u8] {
        let a = (addr - FLASH_BASE) as usize;
        &self.mem[a..a + len as usize]
    }
}

/// A firmware packed as `fwstamp pack --mcu mcu/stm32h743.toml` would
/// pack it: header of one vector-table alignment, vectors after it.
fn firmware(c: &Chip, len: usize) -> Vec<u8> {
    let hdr = c.vector_align;
    let vt = c.slot_a.origin + hdr;
    let mut body: Vec<u8> = (0..len).map(|i| (i * 5 + 1) as u8).collect();
    body[..4].copy_from_slice(&0x2002_0000u32.to_le_bytes());
    body[4..8].copy_from_slice(&(vt + 0x201).to_le_bytes());
    mcuboot::pack(
        &body,
        &Pack {
            load_addr: c.slot_a.origin,
            hdr_size: u16::try_from(hdr).unwrap(),
            version: Version::parse("0.1.0").unwrap(),
            identity: Identity {
                dev_id: Some(c.dev_id),
                layout_id: Some(c.layout_id),
                board_class: Some(BOARD_CLASS_ANY),
                vehicles: Some(1),
                min_oxiboot: Some(V),
            },
            signature: None,
        },
    )
    .unwrap()
}

fn download(w: &mut Writer<H7Sim, BUFFER>, img: &[u8]) -> Result<Target, Error> {
    w.start(Target::Firmware)?;
    for b in img.chunks(CHUNK) {
        w.write(b)?;
    }
    w.finish()
}

#[test]
fn a_firmware_goes_into_slot_a_in_whole_words_and_starts_after_its_header() {
    let c = h743();
    let img = firmware(&c, 300_000);
    let mut w: Writer<H7Sim, BUFFER> = Writer::new(H7Sim::new(c), c, V);
    assert_eq!(download(&mut w, &img), Ok(Target::Firmware));
    let sim = w.flash();
    // Only slot A's sectors were erased, bank 1 sectors 1..5 in order.
    let want: Vec<Place> = (1..=3).map(|snb| Place { bank: 0, snb }).collect();
    assert_eq!(sim.erased, want);
    let e = check::firmware(sim.view(c.slot_a.origin, c.slot_a.length), &c, V).unwrap();
    assert_eq!(e.vtor, 0x0802_0400);
    assert_eq!(e.sp, 0x2002_0000);
    // The firmware's link (ADR-0042 OB3) puts its vectors at the same place.
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../mcu/stm32h743.toml");
    let table = oxi_board::mcu::load(std::path::Path::new(path)).unwrap();
    let link = oxi_board::layout::firmware_link(&table, None)
        .unwrap()
        .unwrap();
    assert_eq!(link.origin, e.vtor);
}

#[test]
fn a_firmware_for_the_f405_is_refused_before_anything_is_erased() {
    let c = h743();
    // The same image, packed with the F405's device id.
    let mut f4 = c;
    f4.dev_id = 0x413;
    let img = firmware(&f4, 4000);
    let mut w: Writer<H7Sim, BUFFER> = Writer::new(H7Sim::new(c), c, V);
    assert!(download(&mut w, &img).is_err());
    assert!(w.flash().erased.is_empty());
}

#[test]
fn a_cut_download_never_leaves_a_firmware_that_starts() {
    let c = h743();
    let img = firmware(&c, 40_000);
    for budget in 0..60 {
        let mut sim = H7Sim::new(c);
        sim.budget = Some(budget);
        let mut w: Writer<H7Sim, BUFFER> = Writer::new(sim, c, V);
        let done = download(&mut w, &img).is_ok();
        let ok = check::firmware(w.flash().view(c.slot_a.origin, c.slot_a.length), &c, V);
        assert_eq!(ok.is_ok(), done, "cut after {budget} operations");
    }
}

#[test]
fn the_held_unit_is_one_whole_flash_word() {
    // The magic is written last as one 32-byte word: a second write into a
    // programmed word would be a strobe error on the chip.
    let c = h743();
    let img = firmware(&c, 4000);
    let mut w: Writer<H7Sim, BUFFER> = Writer::new(H7Sim::new(c), c, V);
    w.start(Target::Firmware).unwrap();
    w.write(&img).unwrap();
    let head = w.flash().view(c.slot_a.origin, 64).to_vec();
    assert!(head[..32].iter().all(|&b| b == 0xFF));
    assert_eq!(&head[32..64], &img[32..64]);
    w.finish().unwrap();
    assert_eq!(w.flash().view(c.slot_a.origin, 32), &img[..32]);
}

// --- the hand-over plan ---------------------------------------------------------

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
