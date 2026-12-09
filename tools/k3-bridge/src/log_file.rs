// SPDX-License-Identifier: BSD-3-Clause
//! The flight log from the R5F's log endpoint into `.oxl` files
//! (`k3-bridge --log <dir>`, ADR-0059 Decision 9).
//!
//! Each RPMsg message is one MAVLink LOGGING_DATA frame, packed on the
//! board by the USB stream's packer (`oxi_mavlink::logging`). The writer
//! unpacks them back into the log's records and appends whole records to
//! the current file, so a file holds exactly the frames `logdec` reads.
//!
//! - A **header** record starts a new file (the board sends its header
//!   first after every start and every new bridge connection): one file
//!   per boot of the flight controller, and per start of the bridge.
//! - A **lost message** (a sequence gap: the board gave a send up) cuts a
//!   record: the half held so far is dropped, never written, and counted
//!   in [`LogFiles::cut_records`]; writing goes on at the next record.
//!   The board notes its own drops in the log (a `NOTE` record).
//! - Records before the first header have no file and are counted in
//!   [`LogFiles::orphan_records`].
//!
//! Files are named `<unix seconds>-<n>.oxl` (`n` counts the files of
//! this bridge run), in the directory given.

use std::fs::File;
use std::io::{self, Write};
use std::path::{Path, PathBuf};

use oxi_log::{FRAME_OVERHEAD, SYNC, kind};
use oxi_mavlink::logging::Unpacker;
use oxi_mavlink::{LoggingData, Parser};

use crate::forward::{FcRx, FcTx};

/// Bytes before a record's payload: sync, kind, length.
const HEAD: usize = 5;

/// The log files of one bridge run.
pub struct LogFiles {
    dir: PathBuf,
    parser: Parser,
    unpacker: Unpacker,
    /// The record being received (from its sync bytes).
    rec: Vec<u8>,
    file: Option<(File, PathBuf)>,
    files: u32,
    /// Records written.
    pub records: u64,
    /// Records cut by a lost message and dropped.
    pub cut_records: u64,
    /// Records received before any header (no file to write them to).
    pub orphan_records: u64,
}

impl LogFiles {
    /// Files go into `dir`, which must exist.
    #[must_use]
    pub fn new(dir: &Path) -> Self {
        Self {
            dir: dir.to_path_buf(),
            parser: Parser::new(),
            unpacker: Unpacker::new(),
            rec: Vec::new(),
            file: None,
            files: 0,
            records: 0,
            cut_records: 0,
            orphan_records: 0,
        }
    }

    /// The file being written, once a header has arrived.
    #[must_use]
    pub fn current(&self) -> Option<&Path> {
        self.file.as_ref().map(|(_, p)| p.as_path())
    }

    /// LOGGING_DATA messages lost between the board and here.
    #[must_use]
    pub fn lost_messages(&self) -> u32 {
        self.unpacker.lost
    }

    /// Takes one message of the endpoint (its bytes: a MAVLink frame).
    ///
    /// # Errors
    /// A file could not be created or written.
    pub fn message(&mut self, bytes: &[u8]) -> io::Result<()> {
        for &b in bytes {
            let Some(f) = self.parser.push(b) else {
                continue;
            };
            let Some(m) = f.parse::<LoggingData>() else {
                continue;
            };
            let piece = self.unpacker.feed(&m);
            if piece.resync && !self.rec.is_empty() {
                self.cut_records += 1;
                self.rec.clear();
            }
            self.rec.extend_from_slice(piece.bytes);
            self.drain()?;
        }
        Ok(())
    }

    /// Writes every whole record held.
    fn drain(&mut self) -> io::Result<()> {
        loop {
            if self.rec.len() >= 2 && self.rec[..2] != SYNC {
                // Not at a record: cannot happen after a resync, which
                // starts at one; skip to the next sync rather than write.
                let skip = self.rec[1..]
                    .windows(2)
                    .position(|w| w == SYNC)
                    .map_or(self.rec.len(), |i| i + 1);
                self.rec.drain(..skip);
                continue;
            }
            if self.rec.len() < HEAD {
                return Ok(());
            }
            let len = usize::from(u16::from_le_bytes([self.rec[3], self.rec[4]]));
            let total = len + FRAME_OVERHEAD;
            if self.rec.len() < total {
                return Ok(());
            }
            if self.rec[2] == kind::HEADER {
                self.open()?;
            }
            match &mut self.file {
                Some((f, _)) => {
                    f.write_all(&self.rec[..total])?;
                    self.records += 1;
                }
                None => self.orphan_records += 1,
            }
            self.rec.drain(..total);
        }
    }

    fn open(&mut self) -> io::Result<()> {
        if let Some((mut f, _)) = self.file.take() {
            f.flush()?;
        }
        let secs = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_or(0, |d| d.as_secs());
        self.files += 1;
        let path = self.dir.join(format!("{secs}-{}.oxl", self.files));
        self.file = Some((File::create(&path)?, path));
        Ok(())
    }

    /// Serves the log endpoint: one message to tell the board this
    /// bridge's address (it restarts its stream from the header), then
    /// every message into the files, each record flushed as it is written.
    ///
    /// # Errors
    /// The endpoint or a file failed.
    pub fn serve(&mut self, fc: &mut (impl FcRx + FcTx)) -> io::Result<()> {
        fc.send(b"log")?;
        let mut buf = [0u8; crate::forward::MAX_MESSAGE];
        loop {
            let n = fc.recv(&mut buf)?;
            self.message(&buf[..n])?;
            self.flush()?;
        }
    }

    /// Flushes the current file.
    ///
    /// # Errors
    /// The write failed.
    pub fn flush(&mut self) -> io::Result<()> {
        match &mut self.file {
            Some((f, _)) => f.flush(),
            None => Ok(()),
        }
    }
}
