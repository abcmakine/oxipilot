// SPDX-License-Identifier: BSD-3-Clause
//! The write path (ADR-0042 part 7: "every transport only delivers bytes
//! for a named region into one write path that owns the checks").
//!
//! A download goes to one [`Target`]; OxiBoot, not the host, knows its
//! address, so the host can never write over OxiBoot, the parameters or
//! another region. The sequence:
//!
//! 1. Bytes are gathered into a buffer ([`CHUNK`] bytes by default; the
//!    H7's is [`crate::h7_flash`]'s `BUFFER`, two chunks, because its 1024-byte
//!    image header puts the vectors past the first chunk). Nothing is erased
//!    or written until the first chunk (or a shorter whole image) is in.
//! 2. The first chunk is checked ([`check::admit`] for an image,
//!    [`bootdata::admit`] for a board image). A foreign image (another
//!    chip, layout or region, a raw binary, too large) is refused here:
//!    the region is untouched.
//! 3. Each chunk is programmed in order; a sector is erased just before
//!    the first chunk that reaches it. For an image, the first program
//!    unit (the header's magic) is held back.
//! 4. At the end the whole image is checked in flash with the magic still
//!    missing ([`check::image`] unsealed: hash, identity, preview,
//!    vectors); only then is the magic written, and the image checked
//!    again as it will be at boot.
//!
//! So at every moment a power cut leaves either the old state of the
//! region's other sectors, a region without a valid image (OxiBoot then
//! stays on USB, the decision table's row 4), or the complete new image.
//! A board image has no held word: its CRC-32s make a cut one read as
//! damaged, and OxiBoot then uses the chip's defaults.

use crate::bootdata;
use crate::check::{self, Kind, Refusal};
use crate::layout::{Chip, Region};

/// Bytes gathered before anything is checked or written; a DFU transfer
/// size divides it.
pub const CHUNK: usize = 1024;
/// The largest program unit held back (the H7's 32-byte flash word).
pub const MAX_UNIT: usize = 32;

/// A flash operation failed (or the power went).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Fault;

/// The flash as the write path sees it.
pub trait Flash {
    /// Erases sector `n`.
    ///
    /// # Errors
    /// The erase failed.
    fn erase(&mut self, n: usize) -> Result<(), Fault>;
    /// Programs `data` at `addr` (aligned to and a multiple of the program
    /// unit, erased before).
    ///
    /// # Errors
    /// The program failed.
    fn program(&mut self, addr: u32, data: &[u8]) -> Result<(), Fault>;
    /// The flash content at `addr` (memory-mapped on the chip).
    fn view(&self, addr: u32, len: u32) -> &[u8];
}

/// A region a download can go to; the DFU alternate setting is the index
/// in [`Target::ALL`].
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Target {
    /// Slot A.
    Firmware,
    /// The board image.
    Board,
    /// OxiBoot's own update, staged (installing it is ADR-0042 OB5).
    OxiBoot,
}

impl Target {
    /// In alternate-setting order.
    pub const ALL: [Self; 3] = [Self::Firmware, Self::Board, Self::OxiBoot];

    /// The name the host sees (the alternate setting's string).
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Self::Firmware => "firmware",
            Self::Board => "board",
            Self::OxiBoot => "oxiboot",
        }
    }

    /// The target of an alternate setting.
    #[must_use]
    pub fn from_alt(alt: u8) -> Option<Self> {
        Self::ALL.get(usize::from(alt)).copied()
    }

    /// The region it writes on `chip`.
    #[must_use]
    pub fn region(self, chip: &Chip) -> Option<Region> {
        match self {
            Self::Firmware => Some(chip.slot_a),
            Self::Board => Some(chip.board_image),
            Self::OxiBoot => chip.staging,
        }
    }
}

/// Why a download failed.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Error {
    /// Refused by the first block's checks: nothing was erased.
    Refused(Refusal),
    /// The image in flash failed its checks after the download.
    Verify(Refusal),
    /// More bytes than the region holds.
    Overflow,
    /// An erase failed.
    Erase,
    /// A program failed.
    Program,
    /// No download in progress (or one already failed).
    Idle,
    /// The layout has no region for this target.
    NoRegion,
}

impl Error {
    /// The DFU 1.1 status code the host sees.
    #[must_use]
    pub fn dfu_status(self) -> u8 {
        match self {
            Self::Refused(_) => 0x01,            // errTARGET: not for this device
            Self::Verify(_) => 0x07,             // errVERIFY
            Self::Overflow => 0x08,              // errADDRESS
            Self::Erase => 0x04,                 // errERASE
            Self::Program => 0x06,               // errPROG
            Self::Idle | Self::NoRegion => 0x0E, // errUNKNOWN
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum State {
    Idle,
    Receiving,
    Failed,
}

/// The write path over a [`Flash`], gathering `N` bytes before each
/// program (a multiple of the program unit, at least the image header and
/// its vectors).
pub struct Writer<F, const N: usize = CHUNK> {
    flash: F,
    chip: Chip,
    version: u32,
    target: Target,
    region: Region,
    state: State,
    buf: [u8; N],
    fill: usize,
    written: u32,
    erased: usize,
    held: [u8; MAX_UNIT],
    held_len: usize,
    admitted: bool,
}

impl<F: Flash, const N: usize> Writer<F, N> {
    /// A write path for `chip`, OxiBoot `version` (for the images'
    /// minimum OxiBoot).
    pub fn new(flash: F, chip: Chip, version: u32) -> Self {
        Self {
            flash,
            chip,
            version,
            target: Target::Firmware,
            region: chip.slot_a,
            state: State::Idle,
            buf: [0xFF; N],
            fill: 0,
            written: 0,
            erased: 0,
            held: [0xFF; MAX_UNIT],
            held_len: 0,
            admitted: false,
        }
    }

    /// The flash.
    pub fn flash(&self) -> &F {
        &self.flash
    }

    /// The flash, to change it outside a download (tests: a reboot).
    pub fn flash_mut(&mut self) -> &mut F {
        &mut self.flash
    }

    /// Begins a download to `target`. Touches nothing.
    ///
    /// # Errors
    /// [`Error::NoRegion`].
    pub fn start(&mut self, target: Target) -> Result<(), Error> {
        self.state = State::Idle;
        let region = target.region(&self.chip).ok_or(Error::NoRegion)?;
        self.target = target;
        self.region = region;
        self.fill = 0;
        self.written = 0;
        self.erased = 0;
        self.held = [0xFF; MAX_UNIT];
        self.held_len = match target {
            Target::Board => 0,
            _ => (self.chip.program_bytes as usize).clamp(4, MAX_UNIT),
        };
        self.admitted = false;
        self.state = State::Receiving;
        Ok(())
    }

    /// Stops a download (DFU abort); what was written stays unsealed.
    pub fn abort(&mut self) {
        self.state = State::Idle;
    }

    /// The next bytes of the download.
    ///
    /// # Errors
    /// See [`Error`]; after an error the download is over.
    pub fn write(&mut self, mut data: &[u8]) -> Result<(), Error> {
        if self.state != State::Receiving {
            return Err(Error::Idle);
        }
        while !data.is_empty() {
            let n = (N - self.fill).min(data.len());
            self.buf[self.fill..self.fill + n].copy_from_slice(&data[..n]);
            self.fill += n;
            data = &data[n..];
            if self.fill == N {
                self.guard(|w| w.flush())?;
            }
        }
        Ok(())
    }

    /// The end of the download: the last bytes, the checks in flash, the
    /// held word.
    ///
    /// # Errors
    /// See [`Error`].
    pub fn finish(&mut self) -> Result<Target, Error> {
        if self.state != State::Receiving {
            return Err(Error::Idle);
        }
        self.guard(|w| {
            if w.fill > 0 || !w.admitted {
                w.flush()?;
            }
            w.seal()
        })?;
        self.state = State::Idle;
        Ok(self.target)
    }

    fn guard<T>(&mut self, f: impl FnOnce(&mut Self) -> Result<T, Error>) -> Result<T, Error> {
        let r = f(self);
        if r.is_err() {
            self.state = State::Failed;
        }
        r
    }

    fn admit(&self, head: &[u8]) -> Result<(), Error> {
        let r = match self.target {
            Target::Board => bootdata::admit(head, &self.region, &self.chip),
            Target::Firmware => {
                check::admit(head, Kind::Firmware, &self.region, &self.chip, self.version)
                    .map(|_| ())
            }
            Target::OxiBoot => {
                check::admit(head, Kind::OxiBoot, &self.region, &self.chip, self.version)
                    .map(|_| ())
            }
        };
        r.map_err(Error::Refused)
    }

    /// Programs the buffer (padded to the program unit) after the region's
    /// next sectors are erased.
    fn flush(&mut self) -> Result<(), Error> {
        if !self.admitted {
            self.admit(&self.buf[..self.fill])?;
            self.admitted = true;
        }
        let unit = (self.chip.program_bytes as usize).max(1);
        let len = self.fill.div_ceil(unit) * unit;
        self.buf[self.fill..len].fill(0xFF);
        let len32 = u32::try_from(len).map_err(|_| Error::Overflow)?;
        if self
            .written
            .checked_add(len32)
            .is_none_or(|e| e > self.region.length)
        {
            return Err(Error::Overflow);
        }
        let addr = self.region.origin + self.written;
        self.erase_to(addr + len32)?;
        let skip = if self.written == 0 {
            self.held_len.min(len)
        } else {
            0
        };
        self.held[..skip].copy_from_slice(&self.buf[..skip]);
        if len > skip {
            self.flash
                .program(addr + skip as u32, &self.buf[skip..len])
                .map_err(|_| Error::Program)?;
        }
        self.written += len32;
        self.fill = 0;
        Ok(())
    }

    /// Erases the region's sectors that start below `end`, in order.
    fn erase_to(&mut self, end: u32) -> Result<(), Error> {
        let first = usize::from(self.region.first);
        while self.erased < usize::from(self.region.count) {
            let n = first + self.erased;
            let s = self.chip.sectors.get(n).ok_or(Error::Erase)?;
            if s.origin >= end {
                break;
            }
            self.flash.erase(n).map_err(|_| Error::Erase)?;
            self.erased += 1;
        }
        Ok(())
    }

    fn seal(&mut self) -> Result<(), Error> {
        let kind = match self.target {
            Target::Board => {
                let b = self.flash.view(self.region.origin, self.region.length);
                return bootdata::validate(b, &self.chip)
                    .map_err(|_| Error::Verify(Refusal::BoardImage));
            }
            Target::Firmware => Kind::Firmware,
            Target::OxiBoot => Kind::OxiBoot,
        };
        let (o, n) = (self.region.origin, self.written);
        let check = |w: &Self, sealed| {
            check::image(
                w.flash.view(o, n),
                kind,
                &w.region,
                &w.chip,
                w.version,
                sealed,
            )
        };
        // A held unit longer than the magic (the H7's flash word) is read
        // through `held`; the F4 build has only the first arm.
        #[cfg(any(test, oxi_family = "stm32h7"))]
        let unsealed = if self.held_len > 4 {
            check::image_held(
                self.flash.view(o, n),
                &self.held[..self.held_len],
                kind,
                &self.region,
                &self.chip,
                self.version,
            )
        } else {
            check(self, false)
        };
        #[cfg(any(test, oxi_family = "stm32h7"))]
        unsealed.map_err(Error::Verify)?;
        #[cfg(not(any(test, oxi_family = "stm32h7")))]
        check(self, false).map_err(Error::Verify)?;
        let held = self.held;
        self.flash
            .program(o, &held[..self.held_len])
            .map_err(|_| Error::Program)?;
        check(self, true).map_err(Error::Verify)?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bootdata::tests::board_image;
    use crate::check::tests::{V, firmware_l1, identity_l1, packed};
    use crate::decide::{Action, Inputs, decide};
    use crate::layout::tests::L1;
    use oxi_board::boot_request::Request;

    const BASE: u32 = 0x0800_0000;

    /// 1 MB of F4 flash: an erase sets a sector to 0xFF, a program only
    /// writes erased words (the chip refuses the rest). `budget`: the
    /// number of operations before the power goes; the operation it cuts
    /// is half done.
    struct Sim {
        mem: Vec<u8>,
        budget: Option<usize>,
        ops: Vec<(char, u32)>,
        touched: Vec<usize>,
    }

    impl Sim {
        fn new() -> Self {
            // Every sector holds something: OxiBoot, the old board image,
            // an old firmware, the parameters, the spare.
            let mut mem: Vec<u8> = (0..0x10_0000u32).map(|i| (i % 251) as u8).collect();
            let old = firmware_l1(9000);
            mem[0x1_0000..0x1_0000 + old.len()].copy_from_slice(&old);
            let board = board_image("stm32f405", 8, None);
            mem[0x8000..0xC000].copy_from_slice(&board);
            Self {
                mem,
                budget: None,
                ops: Vec::new(),
                touched: Vec::new(),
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

    impl Flash for Sim {
        fn erase(&mut self, n: usize) -> Result<(), Fault> {
            let s = L1.sectors[n];
            let a = (s.origin - BASE) as usize;
            self.touched.push(n);
            let whole = self.spend();
            let len = if whole {
                s.length as usize
            } else {
                s.length as usize / 2
            };
            self.mem[a..a + len].fill(0xFF);
            self.ops.push(('e', s.origin));
            if whole { Ok(()) } else { Err(Fault) }
        }
        fn program(&mut self, addr: u32, data: &[u8]) -> Result<(), Fault> {
            assert_eq!(addr % 4, 0);
            assert_eq!(data.len() % 4, 0);
            let a = (addr - BASE) as usize;
            if let Some(n) = L1.sector_of(addr) {
                self.touched.push(n);
            }
            if self.mem[a..a + data.len()].iter().any(|&b| b != 0xFF) {
                return Err(Fault); // programming a word that is not erased
            }
            let whole = self.spend();
            let len = if whole {
                data.len()
            } else {
                data.len() / 8 * 4
            };
            self.mem[a..a + len].copy_from_slice(&data[..len]);
            self.ops.push(('p', addr));
            if whole { Ok(()) } else { Err(Fault) }
        }
        fn view(&self, addr: u32, len: u32) -> &[u8] {
            let a = (addr - BASE) as usize;
            &self.mem[a..a + len as usize]
        }
    }

    fn writer(sim: Sim) -> Writer<Sim> {
        Writer::new(sim, L1, V)
    }

    /// Sends `img` in DFU blocks of `block` bytes.
    fn download(w: &mut Writer<Sim>, t: Target, img: &[u8], block: usize) -> Result<Target, Error> {
        w.start(t)?;
        for b in img.chunks(block) {
            w.write(b)?;
        }
        w.finish()
    }

    fn slot(w: &Writer<Sim>) -> &[u8] {
        w.flash().view(L1.slot_a.origin, L1.slot_a.length)
    }

    #[test]
    fn a_firmware_download_lands_in_slot_a_and_boots() {
        let img = firmware_l1(50_000);
        for block in [64, 700, 1024, 2048] {
            let mut w = writer(Sim::new());
            assert_eq!(
                download(&mut w, Target::Firmware, &img, block),
                Ok(Target::Firmware)
            );
            assert_eq!(&slot(&w)[..img.len()], &img[..]);
            let e = check::firmware(slot(&w), &L1, V).unwrap();
            assert_eq!(e.vtor, 0x0801_0200);
            // Only slot A's first sectors were erased (50 KB: sector 4).
            let erased: Vec<_> = w.flash().ops.iter().filter(|o| o.0 == 'e').collect();
            assert_eq!(erased, [&('e', 0x0801_0000)]);
            // The magic was the last thing written.
            assert_eq!(w.flash().ops.last(), Some(&('p', 0x0801_0000)));
        }
    }

    #[test]
    fn a_large_firmware_erases_the_sectors_it_reaches_in_order() {
        let img = firmware_l1(300_000);
        let mut w = writer(Sim::new());
        download(&mut w, Target::Firmware, &img, 1024).unwrap();
        let erased: Vec<u32> = w
            .flash()
            .ops
            .iter()
            .filter(|o| o.0 == 'e')
            .map(|o| o.1)
            .collect();
        // 0x08010000 + 300 KB ends in sector 6 (0x08040000..0x08060000).
        assert_eq!(erased, [0x0801_0000, 0x0802_0000, 0x0804_0000]);
        assert!(check::firmware(slot(&w), &L1, V).is_ok());
    }

    #[test]
    fn foreign_images_are_refused_before_anything_is_erased() {
        let fw = check::tests::body(0x0801_0200, 20_000);
        use oxi_board::fwstamp::mcuboot::Identity;
        let other_chip = packed(
            0x0801_0000,
            &fw,
            Identity {
                dev_id: Some(0x450),
                ..identity_l1()
            },
        );
        let other_layout = packed(
            0x0801_0000,
            &fw,
            Identity {
                layout_id: Some(7),
                ..identity_l1()
            },
        );
        let h7_slot = packed(0x0802_0000, &fw, identity_l1());
        let no_identity = packed(0x0801_0000, &fw, Identity::default());
        let oxiboot = packed(
            0x0800_0000,
            &check::tests::body(0x0800_0000, 9000),
            identity_l1(),
        );
        let mut too_big = firmware_l1(20_000);
        too_big[12..16].copy_from_slice(&(590_000u32).to_le_bytes());
        let cases: [(Target, &[u8]); 10] = [
            (Target::Firmware, &other_chip),
            (Target::Firmware, &other_layout),
            (Target::Firmware, &h7_slot),
            (Target::Firmware, &no_identity),
            (Target::Firmware, &fw), // a raw binary
            (Target::Firmware, &oxiboot),
            (Target::Firmware, &too_big),
            (Target::OxiBoot, &other_chip),
            (Target::Board, &board_image("stm32h743", 8, None)),
            (Target::Board, &other_layout), // an image is not a board image
        ];
        for (i, (t, img)) in cases.iter().enumerate() {
            let before = Sim::new().mem;
            let mut w = writer(Sim::new());
            let r = download(&mut w, *t, img, 1024);
            assert!(matches!(r, Err(Error::Refused(_))), "case {i}: {r:?}");
            assert!(w.flash().ops.is_empty(), "case {i}: flash touched");
            assert!(w.flash().mem == before, "case {i}");
            // The old firmware still boots.
            assert!(check::firmware(slot(&w), &L1, V).is_ok(), "case {i}");
        }
        // A short image (less than one chunk) is checked before its one
        // write as well.
        let mut w = writer(Sim::new());
        let r = download(&mut w, Target::Firmware, &other_chip[..600], 64);
        assert!(matches!(r, Err(Error::Refused(_))));
        assert!(w.flash().ops.is_empty());
    }

    #[test]
    fn a_power_cut_at_every_write_step_never_leaves_a_bootable_half_image() {
        let img = firmware_l1(140_000); // three sectors: 4, 5, 6
        let mut whole = writer(Sim::new());
        download(&mut whole, Target::Firmware, &img, 1024).unwrap();
        let steps = whole.flash().ops.len();
        assert!(steps > 100);
        let outside = |m: &[u8], before: &[u8]| {
            // Everything outside slot A is untouched.
            m[..0x1_0000] == before[..0x1_0000] && m[0xA_0000..] == before[0xA_0000..]
        };
        let before = Sim::new().mem;
        for cut in 0..=steps {
            let mut sim = Sim::new();
            sim.budget = Some(cut);
            let mut w = writer(sim);
            let r = download(&mut w, Target::Firmware, &img, 1024);
            // The board comes back (power restored): what does OxiBoot see?
            w.flash_mut().budget = None;
            let fw = check::firmware(slot(&w), &L1, V);
            assert!(outside(&w.flash().mem, &before), "cut {cut}");
            assert!(
                w.flash().touched.iter().all(|n| (4..=8).contains(n)),
                "cut {cut}"
            );
            if cut == steps {
                assert!(r.is_ok());
                assert_eq!(fw.unwrap().vtor, 0x0801_0200);
                assert_eq!(&slot(&w)[..img.len()], &img[..]);
            } else if cut == 0 {
                // Nothing happened: the old firmware is intact.
                assert!(r.is_err());
                assert!(fw.is_err() || w.flash().ops.is_empty());
            } else {
                assert!(r.is_err(), "cut {cut}");
                assert!(fw.is_err(), "cut {cut}: a cut download boots");
                // So OxiBoot stays on USB with no timeout.
                let a = decide(&Inputs {
                    request: Request::None,
                    button: false,
                    vbus: false,
                    firmware: fw.is_ok(),
                    wait_ms: 5000,
                });
                assert!(matches!(
                    a,
                    Action::Dfu {
                        timeout_ms: None,
                        ..
                    }
                ));
            }
            // And the download repeated after the cut succeeds.
            let r = download(&mut w, Target::Firmware, &img, 1024);
            assert!(r.is_ok(), "retry after cut {cut}: {r:?}");
            assert!(check::firmware(slot(&w), &L1, V).is_ok());
        }
    }

    #[test]
    fn a_power_cut_while_writing_the_board_image_reads_as_no_board() {
        let rec = [0, 0x2E, 1, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF];
        let img = board_image("stm32f405", 8, Some(rec));
        let used = img.iter().rposition(|&b| b != 0xFF).unwrap() + 1;
        let img = &img[..used];
        for cut in 0..=2 {
            let mut sim = Sim::new();
            sim.budget = Some(cut);
            let mut w = writer(sim);
            let r = download(&mut w, Target::Board, img, 64);
            w.flash_mut().budget = None;
            let b = w.flash().view(L1.board_image.origin, L1.board_image.length);
            let c = bootdata::read(b, &L1);
            if r.is_ok() {
                assert_eq!(c.source, bootdata::Source::Image);
                assert_eq!(c.led.unwrap().pin, 0x2E);
            } else {
                assert_ne!(c.source, bootdata::Source::Image, "cut {cut}");
            }
            assert!(w.flash().touched.iter().all(|&n| n == 2));
            // The firmware in slot A is untouched by a board download.
            assert!(check::firmware(slot(&w), &L1, V).is_ok());
        }
    }

    #[test]
    fn an_oxiboot_image_is_staged_in_the_spare_sector_only() {
        let ob = packed(
            0x0800_0000,
            &check::tests::body(0x0800_0000, 20_000),
            identity_l1(),
        );
        let mut w = writer(Sim::new());
        assert_eq!(
            download(&mut w, Target::OxiBoot, &ob, 1024),
            Ok(Target::OxiBoot)
        );
        assert!(w.flash().touched.iter().all(|&n| n == 11));
        let staged = w.flash().view(0x080E_0000, 0x2_0000);
        assert!(check::image(staged, Kind::OxiBoot, &L1.staging.unwrap(), &L1, V, true).is_ok());
        // OxiBoot's own sectors are never written by a download.
        assert_eq!(w.flash().view(BASE, 0x8000), &Sim::new().mem[..0x8000]);
    }

    #[test]
    fn more_bytes_than_the_region_holds_are_refused() {
        let img = board_image("stm32f405", 8, None);
        let mut long = img.clone();
        long.resize(0x4000 + 1024, 0);
        let mut w = writer(Sim::new());
        assert_eq!(
            download(&mut w, Target::Board, &long, 1024),
            Err(Error::Overflow)
        );
        // A write after a failure is refused until a new start.
        assert_eq!(w.write(&[0]), Err(Error::Idle));
    }

    #[test]
    fn a_broken_hash_is_found_before_the_magic_is_written() {
        let mut img = firmware_l1(20_000);
        img[5000] ^= 1;
        let mut w = writer(Sim::new());
        let r = download(&mut w, Target::Firmware, &img, 1024);
        assert_eq!(
            r,
            Err(Error::Verify(Refusal::Format(
                oxi_board::fwstamp::mcuboot::Error::HashMismatch
            )))
        );
        assert_eq!(&slot(&w)[..4], &[0xFF; 4]);
        assert!(check::firmware(slot(&w), &L1, V).is_err());
    }

    #[test]
    fn the_dfu_status_names_the_failure() {
        assert_eq!(Error::Refused(Refusal::OtherChip).dfu_status(), 0x01);
        assert_eq!(Error::Verify(Refusal::Vectors).dfu_status(), 0x07);
        assert_eq!(Error::Overflow.dfu_status(), 0x08);
        assert_eq!(Target::from_alt(1), Some(Target::Board));
        assert_eq!(Target::from_alt(3), None);
        assert_eq!(Target::OxiBoot.name(), "oxiboot");
    }
}
