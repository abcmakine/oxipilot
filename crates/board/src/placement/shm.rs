// SPDX-License-Identifier: BSD-3-Clause
//! The shared region (ADR-0031 P6): its layout, its hash, its checks and
//! its linker fragment.

use super::plan::TopicPlan;
use crate::lint::Report;
use crate::mcu::McuDef;
use std::format;
use std::string::String;
use std::vec::Vec;

/// The `oxi_bus::shm` protocol version the layout is computed for; the
/// generated code asserts it equals the bus's.
pub const SHM_PROTOCOL: u32 = 1;
/// Words of the region's header (`oxi_bus::shm::HEADER_WORDS`).
pub const SHM_HEADER_WORDS: usize = 8;
/// Words of a topic's message count (`oxi_bus::shm::COUNT_WORDS`).
pub const SHM_COUNT_WORDS: usize = 3;

/// Words a cross-image topic takes in the region
/// (`oxi_bus::shm::topic_words`).
pub fn shm_topic_words(msg_words: u32, depth: u16) -> usize {
    SHM_COUNT_WORDS + usize::from(depth) * (1 + msg_words as usize)
}

/// The shared region's bus layout (ADR-0031 P6): after the HAL's record
/// (`hal_bytes` of `[shared]`), the header, then every topic that crosses
/// images, in name order, back to back. Offsets count words from the bus's
/// first byte, `origin + hal_bytes`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ShmPlan {
    /// The MCU's `[shared]` region.
    pub region: crate::mcu::SharedRegion,
    /// The cross-image topics, in offset order.
    pub topics: Vec<ShmTopic>,
    /// Words used, header included.
    pub words: usize,
    /// The hash of the layout as the manifest gives it ([`shm_hash`]);
    /// the generated code folds the message types' shape fingerprints
    /// into it.
    pub hash: u64,
}

/// One topic in the shared region.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ShmTopic {
    /// The manifest name.
    pub name: String,
    /// The message type.
    pub kind: String,
    /// Its first word in the bus's part of the region.
    pub offset: usize,
    /// Words of one message image (manifest `words`).
    pub msg_words: u32,
    /// Ring depth.
    pub depth: u16,
}

impl ShmTopic {
    /// Words it takes in the region.
    pub fn words(&self) -> usize {
        shm_topic_words(self.msg_words, self.depth)
    }
}

impl ShmPlan {
    /// The layout of `topics` (cross-image topics, in name order) in
    /// `region`; the fit is not checked here.
    pub fn new(region: crate::mcu::SharedRegion, topics: &[&TopicPlan]) -> ShmPlan {
        let mut at = SHM_HEADER_WORDS;
        let mut out = Vec::new();
        for t in topics {
            let st = ShmTopic {
                name: t.name.clone(),
                kind: t.kind.clone(),
                offset: at,
                msg_words: t.words.unwrap_or(0),
                depth: t.depth,
            };
            at += st.words();
            out.push(st);
        }
        let hash = shm_hash(&out, at);
        ShmPlan {
            region,
            topics: out,
            words: at,
            hash,
        }
    }

    /// The bus's part of the region in words (the region less the HAL's
    /// record, `hal_bytes`).
    pub fn region_words(&self) -> usize {
        self.region.bus_length() as usize / 4
    }
}

/// The manifest part of the layout hash: FNV-1a (64 bit) over the
/// protocol version, the header size, and per topic in offset order its
/// name, offset, message words and depth, then the words used. A function
/// of the manifest and the placement only, so every image of one placement
/// computes the same value.
pub fn shm_hash(topics: &[ShmTopic], words: usize) -> u64 {
    let mut h = Fnv::new();
    h.text("oxi-shm");
    h.num(u64::from(SHM_PROTOCOL));
    h.num(SHM_HEADER_WORDS as u64);
    for t in topics {
        h.text(&t.name);
        h.num(t.offset as u64);
        h.num(u64::from(t.msg_words));
        h.num(u64::from(t.depth));
    }
    h.num(words as u64);
    h.0
}

/// FNV-1a, 64 bit.
struct Fnv(u64);

impl Fnv {
    fn new() -> Fnv {
        Fnv(0xcbf2_9ce4_8422_2325)
    }
    fn byte(&mut self, b: u8) {
        self.0 = (self.0 ^ u64::from(b)).wrapping_mul(0x0000_0100_0000_01b3);
    }
    fn text(&mut self, s: &str) {
        s.bytes().for_each(|b| self.byte(b));
        self.byte(0xff);
    }
    fn num(&mut self, v: u64) {
        v.to_le_bytes().into_iter().for_each(|b| self.byte(b));
    }
}

/// `[shared]` of the MCU file, on its own: a linker region name, a word
/// aligned origin, a whole number of words that holds at least the header
/// after the HAL's record (`hal_bytes`: whole words, below the length),
/// inside the 32-bit address space, not cacheable.
pub(super) fn check_shared_region(mcu: &McuDef, r: &mut Report) {
    let Some(s) = &mcu.shared else { return };
    let at = format!("mcu/{}.toml [shared]", mcu.mcu.name);
    let name_ok = s.region.starts_with(|c: char| c.is_ascii_uppercase())
        && s.region
            .bytes()
            .all(|b| b.is_ascii_uppercase() || b.is_ascii_digit() || b == b'_');
    if !name_ok {
        r.placement(format!(
            "{at}: region = \"{}\" is not a linker region name (upper case, digits, _)",
            s.region
        ));
    }
    if s.origin % 4 != 0 {
        r.placement(format!("{at}: origin {:#x} is not word aligned", s.origin));
    }
    if s.length % 4 != 0 || (s.length as usize / 4) < SHM_HEADER_WORDS {
        r.placement(format!(
            "{at}: length {:#x} is not a whole number of words of at least the {SHM_HEADER_WORDS}-word header",
            s.length
        ));
    }
    if s.hal_bytes % 4 != 0 {
        r.placement(format!(
            "{at}: hal_bytes {:#x} is not a whole number of words",
            s.hal_bytes
        ));
    }
    if s.hal_bytes >= s.length {
        r.placement(format!(
            "{at}: hal_bytes {:#x} leaves the bus nothing of length {:#x}; it must be below length",
            s.hal_bytes, s.length
        ));
    } else if (s.bus_length() as usize / 4) < SHM_HEADER_WORDS {
        r.placement(format!(
            "{at}: length {:#x} less hal_bytes {:#x} does not hold the {SHM_HEADER_WORDS}-word header",
            s.length, s.hal_bytes
        ));
    }
    if u64::from(s.origin) + u64::from(s.length) > 1 << 32 {
        r.placement(format!(
            "{at}: origin {:#x} + length {:#x} is past the 32-bit address space",
            s.origin, s.length
        ));
    }
    if s.cacheable {
        r.placement(format!(
            "{at}: cacheable = true: the Shm lane needs every image to see the others' stores; mark the region non-cacheable at boot (cacheable = false)"
        ));
    }
}

/// The linker script fragment that reserves the MCU's shared region in an
/// image (ADR-0031 P6): a `MEMORY` entry and a `NOLOAD` section spanning
/// it, with `__oxi_shared_start` / `__oxi_shared_end`. `None` without a
/// `[shared]`. Not linked by any build yet (the first two-image target,
/// P8, includes it).
pub fn shared_memory_x(mcu: &McuDef) -> Option<String> {
    let s = mcu.shared.as_ref()?;
    Some(format!(
        "/* The shared region (mcu/{name}.toml [shared], ADR-0031 P6): every image\n   maps it at the same address; the bus's Shm topics are laid out in it. */\n\
         MEMORY\n{{\n  {region} : ORIGIN = {origin:#010x}, LENGTH = {length:#x}\n}}\n\
         SECTIONS\n{{\n  .oxi_shared (NOLOAD) : ALIGN(4)\n  {{\n    __oxi_shared_start = .;\n    . += {length:#x};\n    __oxi_shared_end = .;\n  }} > {region}\n}}\n",
        name = mcu.mcu.name,
        region = s.region,
        origin = s.origin,
        length = s.length
    ))
}
