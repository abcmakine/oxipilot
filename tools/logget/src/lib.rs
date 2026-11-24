// SPDX-License-Identifier: BSD-3-Clause
//! Log download over MAVLink, the ground side: the standard LOG_* messages
//! (LOG_REQUEST_LIST / LOG_ENTRY, LOG_REQUEST_DATA / LOG_DATA,
//! LOG_REQUEST_END), so the vehicle side works with stock ground stations
//! as well.
//!
//! The download asks for the whole log, keeps every LOG_DATA by its offset
//! (90-byte chunks) and then asks again for each run of chunks that did not
//! arrive, until the log is complete or a run stops making progress
//! `retries` times in a row.
//!
//! Time-outs are measured here, not in the link: a link's `recv` returns
//! what has arrived (0 bytes is fine) and must not block for long. On the
//! board's USB link the steady telemetry stream (25 Hz) keeps every read
//! short.

use std::io;
use std::time::{Duration, Instant};

use oxi_mavlink::{
    Endpoint, Frame, LOG_DATA_LEN, LogData, LogEntry, LogRequestData, LogRequestEnd,
    LogRequestList, MAX_FRAME_LEN, Message, Parser, encode,
};

/// A byte link to the vehicle.
pub trait Link {
    /// Sends bytes.
    ///
    /// # Errors
    /// The link is gone.
    fn send(&mut self, bytes: &[u8]) -> io::Result<()>;
    /// Bytes that arrived (0: none yet); waits briefly at most.
    ///
    /// # Errors
    /// The link is gone.
    fn recv(&mut self, buf: &mut [u8]) -> io::Result<usize>;
}

/// The ground side's MAVLink identity (a ground station).
pub const GROUND: Endpoint = Endpoint {
    sysid: 255,
    compid: 190,
};

/// Download settings.
#[derive(Clone, Copy, Debug)]
pub struct Settings {
    /// Wait for the next message of a reply before asking again.
    pub timeout: Duration,
    /// Requests in a row without progress before giving up.
    pub retries: u32,
    /// The vehicle (target system, target component).
    pub target: (u8, u8),
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            timeout: Duration::from_millis(500),
            retries: 20,
            target: (1, 1),
        }
    }
}

/// One log on the vehicle.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Entry {
    /// Log id (`0..count`; Oxipilot: oldest flight first, the last one is
    /// the running boot).
    pub id: u16,
    /// Size, bytes.
    pub size: u32,
    /// UTC time, s (0: not known).
    pub time_utc: u32,
}

/// Download statistics.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Stats {
    /// LOG_REQUEST_DATA sent.
    pub requests: u32,
    /// LOG_DATA chunks kept.
    pub chunks: u32,
    /// LOG_DATA that repeated a chunk already kept or did not fit.
    pub ignored: u32,
}

/// The ground side of a log download.
pub struct Client<L: Link> {
    link: L,
    parser: Parser,
    seq: u8,
    set: Settings,
    rx: [u8; 512],
    pending: Vec<Frame>,
}

fn timed_out(what: &str) -> io::Error {
    io::Error::new(io::ErrorKind::TimedOut, what.to_owned())
}

impl<L: Link> Client<L> {
    /// A client over `link`.
    pub fn new(link: L, set: Settings) -> Self {
        Self {
            link,
            parser: Parser::new(),
            seq: 0,
            set,
            rx: [0; 512],
            pending: Vec::new(),
        }
    }

    /// The link back.
    pub fn into_link(self) -> L {
        self.link
    }

    fn send<M: Message>(&mut self, m: &M) -> io::Result<()> {
        let mut b = [0u8; MAX_FRAME_LEN];
        let n = encode(m, self.seq, GROUND, &mut b);
        self.seq = self.seq.wrapping_add(1);
        self.link.send(&b[..n])
    }

    /// The next frame, or `None` once `until` has passed.
    fn next_frame(&mut self, until: Instant) -> io::Result<Option<Frame>> {
        loop {
            if !self.pending.is_empty() {
                return Ok(Some(self.pending.remove(0)));
            }
            if Instant::now() >= until {
                return Ok(None);
            }
            let n = self.link.recv(&mut self.rx)?;
            if n == 0 {
                std::thread::sleep(Duration::from_millis(1));
                continue;
            }
            for i in 0..n {
                if let Some(f) = self.parser.push(self.rx[i]) {
                    self.pending.push(f);
                }
            }
        }
    }

    /// Lists the logs on the vehicle, by id.
    ///
    /// # Errors
    /// Link errors; [`io::ErrorKind::TimedOut`] when entries stay missing.
    pub fn list(&mut self) -> io::Result<Vec<Entry>> {
        let (ts, tc) = self.set.target;
        let mut found: Vec<Option<Entry>> = Vec::new();
        let mut count: Option<u16> = None;
        let mut stalls = 0;
        let mut ask = (0u16, 0xFFFFu16);
        loop {
            self.send(&LogRequestList {
                start: ask.0,
                end: ask.1,
                target_system: ts,
                target_component: tc,
            })?;
            let mut progress = false;
            let mut until = Instant::now() + self.set.timeout;
            while let Some(f) = self.next_frame(until)? {
                let Some(e) = f.parse::<LogEntry>() else {
                    continue;
                };
                if e.num_logs == 0 {
                    return Ok(Vec::new());
                }
                let n = *count.get_or_insert(e.num_logs);
                found.resize(usize::from(n), None);
                if let Some(slot) = found.get_mut(usize::from(e.id))
                    && slot.is_none()
                {
                    *slot = Some(Entry {
                        id: e.id,
                        size: e.size,
                        time_utc: e.time_utc,
                    });
                    progress = true;
                    until = Instant::now() + self.set.timeout;
                }
                if found.iter().all(Option::is_some) {
                    return Ok(found.into_iter().flatten().collect());
                }
            }
            stalls = if progress { 0 } else { stalls + 1 };
            if stalls > self.set.retries {
                return Err(timed_out("no complete LOG_ENTRY list"));
            }
            // Ask again for the first missing run of ids.
            if let Some(first) = found.iter().position(Option::is_none) {
                let last = found[first..]
                    .iter()
                    .position(Option::is_some)
                    .map_or(found.len(), |k| first + k);
                ask = (
                    u16::try_from(first).unwrap_or(u16::MAX),
                    u16::try_from(last - 1).unwrap_or(u16::MAX),
                );
            }
        }
    }

    /// Downloads log `id` of `size` bytes; `progress(received, size)` is
    /// called as chunks arrive.
    ///
    /// # Errors
    /// Link errors; [`io::ErrorKind::TimedOut`] when a part of the log
    /// stays missing.
    pub fn download(
        &mut self,
        id: u16,
        size: u32,
        mut progress: impl FnMut(u64, u64),
        stats: &mut Stats,
    ) -> io::Result<Vec<u8>> {
        let (ts, tc) = self.set.target;
        let size_b = size as usize;
        let chunks = size_b.div_ceil(LOG_DATA_LEN);
        let mut buf = vec![0u8; size_b];
        let mut have = vec![false; chunks];
        let mut received = 0u64;
        let mut stalls = 0;
        while let Some(first) = have.iter().position(|h| !h) {
            let end = have[first..]
                .iter()
                .position(|h| *h)
                .map_or(chunks, |k| first + k);
            let ofs = first * LOG_DATA_LEN;
            let count = (end * LOG_DATA_LEN).min(size_b) - ofs;
            self.send(&LogRequestData {
                ofs: u32::try_from(ofs).unwrap_or(u32::MAX),
                count: u32::try_from(count).unwrap_or(u32::MAX),
                id,
                target_system: ts,
                target_component: tc,
            })?;
            stats.requests += 1;
            let mut progressed = false;
            let mut until = Instant::now() + self.set.timeout;
            while let Some(f) = self.next_frame(until)? {
                let Some(d) = f.parse::<LogData>() else {
                    continue;
                };
                let o = d.ofs as usize;
                let k = o / LOG_DATA_LEN;
                let want = (size_b - o.min(size_b)).min(LOG_DATA_LEN);
                if d.id != id
                    || !o.is_multiple_of(LOG_DATA_LEN)
                    || k >= chunks
                    || usize::from(d.count) != want
                    || have[k]
                {
                    stats.ignored += 1;
                    continue;
                }
                buf[o..o + want].copy_from_slice(&d.data.0[..want]);
                have[k] = true;
                stats.chunks += 1;
                received += want as u64;
                progress(received, u64::from(size));
                progressed = true;
                until = Instant::now() + self.set.timeout;
                // The run's last chunk: the vehicle is done with this
                // request; ask for what it missed at once.
                if k + 1 == end {
                    break;
                }
            }
            stalls = if progressed { 0 } else { stalls + 1 };
            if stalls > self.set.retries {
                return Err(timed_out("log chunks stay missing"));
            }
        }
        Ok(buf)
    }

    /// Tells the vehicle the download is over (it logs again).
    ///
    /// # Errors
    /// Link errors.
    pub fn end(&mut self) -> io::Result<()> {
        let (ts, tc) = self.set.target;
        self.send(&LogRequestEnd {
            target_system: ts,
            target_component: tc,
        })
    }
}

pub mod stream;

#[cfg(test)]
mod tests;
