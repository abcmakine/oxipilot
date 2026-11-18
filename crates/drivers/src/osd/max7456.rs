// SPDX-License-Identifier: GPL-3.0-or-later
//! MAX7456 and AT7456E analog OSD, from the public MAX7456 datasheet.
//!
//! The SPI frame is a register byte followed by a data byte; a read sends
//! the register with bit 7 set and clocks one byte back. Several writes may
//! share one chip-select low period. Registers used:
//!
//! | Register | Write | Read | Use |
//! |---|---|---|---|
//! | VM0 | `0x00` | `0x80` | video standard (bit 6: PAL), OSD enable (bit 3), software reset (bit 1) |
//! | DMM | `0x04` | `0x84` | auto-increment (bit 0) |
//! | DMAH | `0x05` | | display memory address bit 8 (bit 1 = 0: the character byte) |
//! | DMAL | `0x06` | | display memory address bits 7..0 |
//! | DMDI | `0x07` | | display memory data in |
//! | OSDM | `0x0C` | `0x8C` | insertion mux; never written, reads its reset value `0x1B` |
//! | OSDBL | `0x6C` | `0xEC` | bit 4 = 0: automatic black level (bits 3..0 are factory trim, kept) |
//! | STAT | | `0xA0` | bit 0 PAL seen, bit 1 NTSC seen, bit 2 loss of sync |
//!
//! **Auto-increment:** after DMAH/DMAL and DMM bit 0, each `DMDI c` pair
//! writes `c` and moves to the next cell; `DMDI 0xFF` ends the mode, so the
//! character `0xFF` cannot be written that way (it is drawn as a blank).
//!
//! **Detect:** the chip answers when OSDM reads `0x1B` (an open bus reads
//! `0x00` or `0xFF`). **Brown-out:** the chip's registers return to their
//! reset values while the MCU keeps running; VM0 then no longer reads what
//! [`Max7456::configure`] wrote ([`Max7456::check`]), and the firmware
//! configures it again. The AT7456E clone sometimes reports neither PAL nor
//! NTSC with a camera present; sync without PAL is taken as NTSC.
//!
//! The font memory (CMM/CMAH/CMAL/CMDI) is never touched: the chip keeps
//! the font it was loaded with.

use oxi_hal::spi::{Operation, SpiDevice};

use super::{CELLS, Standard};
use crate::DriverError;

const VM0: u8 = 0x00;
const DMM: u8 = 0x04;
const DMAH: u8 = 0x05;
const DMAL: u8 = 0x06;
const DMDI: u8 = 0x07;
const OSDM: u8 = 0x0C;
const OSDBL: u8 = 0x6C;
const STAT: u8 = 0x20;
/// Read flag OR-ed into a register address.
pub const READ: u8 = 0x80;
/// Ends auto-increment mode.
const END: u8 = 0xFF;

const VM0_PAL: u8 = 0x40;
const VM0_ENABLE: u8 = 0x08;
const VM0_RESET: u8 = 0x02;
const DMM_AUTO_INC: u8 = 0x01;
const OSDBL_MANUAL: u8 = 0x10;
/// OSDM after reset; the identity check.
pub const OSDM_RESET: u8 = 0x1B;
const STAT_PAL: u8 = 0x01;
const STAT_NTSC: u8 = 0x02;
const STAT_LOS: u8 = 0x04;

/// Most bytes one chip-select period carries (blocking SPI: this bounds
/// how long one call holds the I/O executor).
pub const TX_MAX: usize = 128;
/// The blank glyph; `0xFF` is drawn as this.
pub const BLANK: u8 = 0x20;

/// The video status register (STAT).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct VideoStatus(pub u8);

impl VideoStatus {
    /// A camera's sync is seen.
    #[must_use]
    pub const fn sync(self) -> bool {
        self.0 & STAT_LOS == 0
    }

    /// The camera's standard; `None` without sync. Sync without PAL is
    /// NTSC (an AT7456E may report neither).
    #[must_use]
    pub const fn detected(self) -> Option<Standard> {
        if !self.sync() {
            None
        } else if self.0 & STAT_PAL != 0 && self.0 & STAT_NTSC == 0 {
            Some(Standard::Pal)
        } else if self.0 & STAT_PAL != 0 {
            // Both bits: not a stable answer yet.
            None
        } else {
            Some(Standard::Ntsc)
        }
    }
}

/// The MAX7456 behind `bus` (chip select is the device's).
pub struct Max7456<B> {
    bus: B,
    /// VM0 as [`configure`](Self::configure) wrote it; 0 = not configured.
    vm0: u8,
    /// Where the next [`flush`](Self::flush) starts looking.
    cursor: usize,
}

impl<B: SpiDevice> Max7456<B> {
    /// Does not touch the bus.
    pub const fn new(bus: B) -> Self {
        Self {
            bus,
            vm0: 0,
            cursor: 0,
        }
    }

    /// The bus back.
    pub fn release(self) -> B {
        self.bus
    }

    fn write(&mut self, bytes: &[u8]) -> Result<(), DriverError> {
        self.bus.write(bytes).map_err(DriverError::spi)
    }

    fn read(&mut self, reg: u8) -> Result<u8, DriverError> {
        let mut b = [0u8; 1];
        self.bus
            .transaction(&mut [Operation::Write(&[reg | READ]), Operation::Read(&mut b)])
            .map_err(DriverError::spi)?;
        Ok(b[0])
    }

    /// Whether a chip answers: ends any auto-increment left from before,
    /// then OSDM must read its reset value.
    ///
    /// # Errors
    /// [`DriverError::WhoAmI`] when another value comes back (no chip).
    pub fn detect(&mut self) -> Result<(), DriverError> {
        self.write(&[END])?;
        let got = self.read(OSDM)?;
        if got == OSDM_RESET {
            Ok(())
        } else {
            Err(DriverError::WhoAmI {
                expected: OSDM_RESET,
                got,
            })
        }
    }

    /// Starts a software reset (all registers to their reset values). Wait
    /// at least 200 us, then [`reset_done`](Self::reset_done).
    ///
    /// # Errors
    /// Bus error.
    pub fn start_reset(&mut self) -> Result<(), DriverError> {
        self.vm0 = 0;
        self.write(&[VM0, VM0_RESET])
    }

    /// Whether the software reset has finished.
    ///
    /// # Errors
    /// Bus error.
    pub fn reset_done(&mut self) -> Result<bool, DriverError> {
        Ok(self.read(VM0)? & VM0_RESET == 0)
    }

    /// Sets the standard and turns the overlay on: automatic black level,
    /// no auto-increment, internal or external sync chosen by the chip.
    /// The display memory is not cleared: the caller repaints everything
    /// (a `shown` buffer that matches nothing, see [`flush`](Self::flush)).
    ///
    /// # Errors
    /// [`DriverError::WhoAmI`] when VM0 does not read back (chip gone).
    pub fn configure(&mut self, standard: Standard) -> Result<(), DriverError> {
        let bl = self.read(OSDBL)?;
        let vm0 = VM0_ENABLE
            | match standard {
                Standard::Pal => VM0_PAL,
                Standard::Ntsc => 0,
            };
        self.write(&[OSDBL, bl & !OSDBL_MANUAL, DMM, 0, VM0, vm0])?;
        let got = self.read(VM0)?;
        if got != vm0 {
            self.vm0 = 0;
            return Err(DriverError::WhoAmI { expected: vm0, got });
        }
        self.vm0 = vm0;
        self.cursor = 0;
        Ok(())
    }

    /// The standard [`configure`](Self::configure) set; `None` before.
    #[must_use]
    pub const fn standard(&self) -> Option<Standard> {
        if self.vm0 == 0 {
            None
        } else if self.vm0 & VM0_PAL != 0 {
            Some(Standard::Pal)
        } else {
            Some(Standard::Ntsc)
        }
    }

    /// The periodic check: `(settings lost, video status)`. Settings are
    /// lost when VM0 no longer reads what was configured: a brown-out or
    /// a reset of the chip alone. Three short transactions.
    ///
    /// # Errors
    /// Bus error.
    pub fn check(&mut self) -> Result<(bool, VideoStatus), DriverError> {
        self.write(&[END])?;
        let vm0 = self.read(VM0)?;
        let stat = VideoStatus(self.read(STAT)?);
        Ok((self.vm0 == 0 || vm0 != self.vm0, stat))
    }

    /// Writes the cells where `want` differs from `shown` (both one entry
    /// per cell, row by row) and updates `shown`; at most `budget` bytes
    /// on the bus in transactions of at most [`TX_MAX`] bytes. Returns the
    /// cells written. A call that runs out of budget resumes where it
    /// stopped on the next call, so every cell gets its turn. Runs of
    /// changed cells use auto-increment; up to three unchanged cells inside
    /// a run are rewritten rather than starting a new run (a new run costs
    /// eight bytes, a cell two).
    ///
    /// # Errors
    /// Bus error; `shown` then claims cells the chip may not have: the
    /// caller configures the chip again and repaints.
    pub fn flush(
        &mut self,
        shown: &mut [u8],
        want: &[u8],
        budget: usize,
    ) -> Result<usize, DriverError> {
        let n = shown.len().min(want.len()).min(CELLS);
        if n == 0 {
            return Ok(0);
        }
        let glyph = |c: u8| if c == END { BLANK } else { c };
        let differs = |shown: &[u8], i: usize| glyph(want[i]) != shown[i];
        let mut buf = [0u8; TX_MAX];
        let mut len = 0usize;
        let mut spent = 0usize;
        let mut cells = 0usize;
        let mut pos = self.cursor % n;
        let mut scanned = 0usize;
        // Header (DMAH, DMAL, DMM: 6) + one cell (2) + end of run (2) +
        // end of transaction (DMM: 2).
        const RUN_MIN: usize = 12;
        'scan: while scanned < n {
            if !differs(shown, pos) {
                pos += 1;
                scanned += 1;
                if pos == n {
                    pos = 0;
                }
                continue;
            }
            if spent + len + RUN_MIN > budget {
                break;
            }
            if len + RUN_MIN > TX_MAX {
                spent += self.send(&mut buf, &mut len)?;
                continue;
            }
            #[allow(clippy::cast_possible_truncation, reason = "pos < 512")]
            let head = [
                DMAH,
                (pos >> 8) as u8 & 1,
                DMAL,
                pos as u8,
                DMM,
                DMM_AUTO_INC,
            ];
            buf[len..len + 6].copy_from_slice(&head);
            len += 6;
            // The run: never across the end of the screen (the address
            // does not wrap).
            loop {
                buf[len] = DMDI;
                buf[len + 1] = glyph(want[pos]);
                len += 2;
                if differs(shown, pos) {
                    cells += 1;
                }
                shown[pos] = glyph(want[pos]);
                pos += 1;
                scanned += 1;
                let room = len + 2 + 4 <= TX_MAX && spent + len + 2 + 4 <= budget;
                let more = pos < n && (pos..n.min(pos + 4)).any(|i| differs(shown, i));
                if !room || !more || scanned >= n {
                    break;
                }
            }
            buf[len] = DMDI;
            buf[len + 1] = END;
            len += 2;
            if pos == n {
                pos = 0;
            }
            if spent + len + 2 > budget {
                break 'scan;
            }
        }
        if len > 0 {
            self.send(&mut buf, &mut len)?;
        }
        self.cursor = pos;
        Ok(cells)
    }

    /// Ends the transaction with auto-increment off and sends it; returns
    /// the bytes sent.
    fn send(&mut self, buf: &mut [u8; TX_MAX], len: &mut usize) -> Result<usize, DriverError> {
        buf[*len] = DMM;
        buf[*len + 1] = 0;
        let n = *len + 2;
        *len = 0;
        self.write(&buf[..n])?;
        Ok(n)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::trace::TraceSpi;
    use core::convert::Infallible;
    use oxi_hal::spi::ErrorType;

    #[test]
    fn a_chip_is_recognised_by_its_osdm_reset_value() {
        let trace = "> W 0xFF\n> R 0x0C -> 0x1B\n";
        let mut d = Max7456::new(TraceSpi::new(trace, READ));
        assert_eq!(d.detect(), Ok(()));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn an_open_bus_is_no_chip() {
        let trace = "> W 0xFF\n> R 0x0C -> 0xFF\n";
        let mut d = Max7456::new(TraceSpi::new(trace, READ));
        assert_eq!(
            d.detect(),
            Err(DriverError::WhoAmI {
                expected: OSDM_RESET,
                got: 0xFF
            })
        );
    }

    #[test]
    fn configure_keeps_the_black_level_trim_and_checks_vm0() {
        // OSDBL 0x11: trim 1, manual bit set -> written back 0x01.
        let trace = "> R 0x6C -> 0x11\n\
                     > W 0x6C 0x01 0x04 0x00 0x00 0x48\n\
                     > R 0x00 -> 0x48\n";
        let mut d = Max7456::new(TraceSpi::new(trace, READ));
        assert_eq!(d.configure(Standard::Pal), Ok(()));
        assert_eq!(d.standard(), Some(Standard::Pal));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_vm0_that_does_not_read_back_is_an_error() {
        let trace = "> R 0x6C -> 0x01\n\
                     > W 0x6C 0x01 0x04 0x00 0x00 0x08\n\
                     > R 0x00 -> 0x00\n";
        let mut d = Max7456::new(TraceSpi::new(trace, READ));
        assert!(d.configure(Standard::Ntsc).is_err());
        assert_eq!(d.standard(), None);
    }

    #[test]
    fn video_status_reads_sync_and_standard() {
        assert_eq!(VideoStatus(0x05).detected(), None); // loss of sync
        assert!(!VideoStatus(0x04).sync());
        assert_eq!(VideoStatus(0x01).detected(), Some(Standard::Pal));
        assert_eq!(VideoStatus(0x02).detected(), Some(Standard::Ntsc));
        // AT7456E: sync but neither bit.
        assert_eq!(VideoStatus(0x00).detected(), Some(Standard::Ntsc));
    }

    /// A MAX7456 model fed by the byte stream: registers, the display
    /// memory and auto-increment.
    struct Chip {
        regs: [u8; 128],
        mem: [u8; 512],
        addr: usize,
        auto: bool,
        stat: u8,
        transactions: usize,
        bytes: usize,
        longest: usize,
    }

    impl Chip {
        fn new() -> Self {
            let mut c = Self {
                regs: [0; 128],
                mem: [0; 512],
                addr: 0,
                auto: false,
                stat: 0x01,
                transactions: 0,
                bytes: 0,
                longest: 0,
            };
            c.reset();
            c
        }
        fn reset(&mut self) {
            self.regs = [0; 128];
            self.regs[usize::from(OSDM)] = OSDM_RESET;
            self.regs[usize::from(OSDBL)] = 0x11;
            self.auto = false;
        }
        fn byte_pair(&mut self, a: u8, v: u8) {
            match a {
                VM0 if v & VM0_RESET != 0 => self.reset(),
                DMAH => self.addr = (self.addr & 0xFF) | (usize::from(v & 1) << 8),
                DMAL => self.addr = (self.addr & 0x100) | usize::from(v),
                DMM => {
                    self.auto = v & DMM_AUTO_INC != 0;
                    self.regs[usize::from(DMM)] = v;
                }
                DMDI if self.auto && v == END => self.auto = false,
                DMDI => {
                    self.mem[self.addr] = v;
                    if self.auto {
                        self.addr += 1;
                    }
                }
                _ => self.regs[usize::from(a & 0x7F)] = v,
            }
        }
    }

    impl ErrorType for Chip {
        type Error = Infallible;
    }

    impl SpiDevice for Chip {
        fn transaction(&mut self, ops: &mut [Operation<'_, u8>]) -> Result<(), Infallible> {
            self.transactions += 1;
            match ops {
                [Operation::Write(w), Operation::Read(r)] => {
                    let reg = w[0] & 0x7F;
                    r[0] = if reg == STAT {
                        self.stat
                    } else {
                        self.regs[usize::from(reg)]
                    };
                }
                [Operation::Write(w)] => {
                    self.bytes += w.len();
                    self.longest = self.longest.max(w.len());
                    if w.len() == 1 && w[0] == END {
                        self.auto = false;
                    }
                    for p in w.chunks_exact(2) {
                        self.byte_pair(p[0], p[1]);
                    }
                }
                _ => panic!("unexpected transaction shape"),
            }
            Ok(())
        }
    }

    fn configured() -> Max7456<Chip> {
        let mut d = Max7456::new(Chip::new());
        d.configure(Standard::Pal).unwrap();
        d
    }

    #[test]
    fn a_flush_puts_the_wanted_screen_into_display_memory() {
        let mut d = configured();
        let mut shown = [0u8; CELLS];
        let mut want = [BLANK; CELLS];
        want[1..9].copy_from_slice(b"OXIPILOT");
        want[CELLS - 1] = b'X';
        while d.flush(&mut shown, &want, 512).unwrap() > 0 {}
        let chip = d.release();
        assert_eq!(&chip.mem[..CELLS], &want[..]);
        assert!(!chip.auto, "auto-increment left on");
        assert_eq!(chip.regs[usize::from(DMM)], 0);
    }

    #[test]
    fn nothing_changed_is_nothing_sent() {
        let mut d = configured();
        let mut shown = [0u8; CELLS];
        let want = [BLANK; CELLS];
        while d.flush(&mut shown, &want, 512).unwrap() > 0 {}
        let before = d.bus.transactions;
        assert_eq!(d.flush(&mut shown, &want, 512), Ok(0));
        assert_eq!(d.bus.transactions, before);
    }

    #[test]
    fn a_small_change_costs_a_few_bytes() {
        let mut d = configured();
        let mut shown = [0u8; CELLS];
        let mut want = [BLANK; CELLS];
        while d.flush(&mut shown, &want, 512).unwrap() > 0 {}
        let before = d.bus.bytes;
        want[100..104].copy_from_slice(b"12.3");
        assert_eq!(d.flush(&mut shown, &want, 512), Ok(4));
        // Header 6 + 4 cells 8 + end 2 + DMM 2.
        assert_eq!(d.bus.bytes - before, 18);
        assert_eq!(&d.bus.mem[100..104], b"12.3");
    }

    #[test]
    fn the_budget_and_the_transaction_size_hold_and_every_cell_gets_its_turn() {
        let mut d = configured();
        let mut shown = [0u8; CELLS];
        let mut want = [0u8; CELLS];
        for (i, c) in want.iter_mut().enumerate() {
            *c = b'A' + u8::try_from(i % 26).unwrap();
        }
        let mut calls = 0;
        loop {
            let before = d.bus.bytes;
            let n = d.flush(&mut shown, &want, 200).unwrap();
            assert!(d.bus.bytes - before <= 200);
            calls += 1;
            if n == 0 {
                break;
            }
        }
        assert!(calls > 4, "{calls}");
        assert!(d.bus.longest <= TX_MAX);
        assert_eq!(&d.bus.mem[..CELLS], &want[..]);
    }

    #[test]
    fn character_0xff_is_drawn_blank() {
        let mut d = configured();
        let mut shown = [0u8; CELLS];
        let mut want = [BLANK; CELLS];
        want[5] = 0xFF;
        while d.flush(&mut shown, &want, 512).unwrap() > 0 {}
        assert_eq!(d.bus.mem[5], BLANK);
        assert_eq!(shown[5], BLANK);
    }

    #[test]
    fn scattered_changes_close_together_share_one_run() {
        let mut d = configured();
        let mut shown = [0u8; CELLS];
        let mut want = [BLANK; CELLS];
        while d.flush(&mut shown, &want, 512).unwrap() > 0 {}
        let before = d.bus.bytes;
        want[10] = b'A';
        want[13] = b'B';
        assert_eq!(d.flush(&mut shown, &want, 512), Ok(2));
        // One run of four cells (two rewritten): 6 + 8 + 2 + 2.
        assert_eq!(d.bus.bytes - before, 18);
        assert_eq!(&d.bus.mem[10..14], b"A  B");
    }

    #[test]
    fn a_brown_out_shows_as_lost_settings() {
        let mut d = configured();
        assert_eq!(d.check().map(|(lost, _)| lost), Ok(false));
        d.bus.reset();
        let (lost, stat) = d.check().unwrap();
        assert!(lost);
        assert_eq!(stat.detected(), Some(Standard::Pal));
    }

    #[test]
    fn ntsc_uses_its_thirteen_rows_only() {
        let mut d = Max7456::new(Chip::new());
        d.configure(Standard::Ntsc).unwrap();
        let n = Standard::Ntsc.cells();
        let mut shown = [0u8; CELLS];
        let want = [b'N'; CELLS];
        while d.flush(&mut shown[..n], &want[..n], 512).unwrap() > 0 {}
        assert!(d.bus.mem[..n].iter().all(|&c| c == b'N'));
        assert!(d.bus.mem[n..CELLS].iter().all(|&c| c == 0));
    }
}
