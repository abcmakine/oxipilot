// SPDX-License-Identifier: BSD-3-Clause
//! Where the simulation's input-complete log goes.

use std::io::{self, Write};

use core_types::{Inputs, Outputs, Timestamp};

/// Log sink. After the first write error it stops writing and keeps the error
/// for [`Sim::finish_log`]: the simulation does not stop because of the log, but the error
/// is not lost silently.
pub(crate) struct LogSink {
    pub(crate) w: Box<dyn Write>,
    pub(crate) err: Option<io::Error>,
    /// Steps go into blocks (ADR-0013); a block ends before each `OUTPUTS`.
    pub(crate) block: Box<oxi_log::BlockWriter<{ oxi_log::RECOMMENDED_BUF }>>,
    /// `OUTPUTS` every this many steps (1: every step).
    pub(crate) out_every: u64,
    pub(crate) k: u64,
}

impl LogSink {
    pub(crate) fn raw(&mut self, bytes: &[u8]) {
        if self.err.is_none()
            && let Err(e) = self.w.write_all(bytes)
        {
            self.err = Some(e);
        }
    }

    pub(crate) fn flush_block(&mut self) {
        let frame = self.block.finish().to_vec();
        self.raw(&frame);
    }

    /// One step; outputs when due.
    pub(crate) fn step(&mut self, t: Timestamp, inputs: &Inputs<'_>, o: &Outputs) {
        if self.block.push(t, inputs).is_err() {
            self.flush_block();
            if inputs.fence.is_some() {
                // A block has no room for a fence plan: its own `STEP`.
                self.write(|b| oxi_log::write_step(t, inputs, b));
            } else if self.block.push(t, inputs).is_err() {
                self.err = Some(io::Error::other("log: one step does not fit a block"));
            }
        }
        self.k += 1;
        if self.k.is_multiple_of(self.out_every.max(1)) {
            self.flush_block();
            self.write(|b| oxi_log::write_outputs(o, b));
        }
    }

    pub(crate) fn write(
        &mut self,
        enc: impl FnOnce(&mut [u8]) -> Result<usize, oxi_log::EncodeError>,
    ) {
        if self.err.is_some() {
            return;
        }
        let mut buf = [0u8; oxi_log::RECOMMENDED_BUF];
        let r = enc(&mut buf)
            .map_err(|e| io::Error::other(format!("log encoding: {e:?}")))
            .and_then(|n| self.w.write_all(&buf[..n]));
        if let Err(e) = r {
            self.err = Some(e);
        }
    }
}
