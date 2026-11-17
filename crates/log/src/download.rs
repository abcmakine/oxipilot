// SPDX-License-Identifier: GPL-3.0-or-later
//! Log download from a block storage: the vehicle side of the MAVLink log
//! protocol (LOG_REQUEST_LIST / LOG_ENTRY, LOG_REQUEST_DATA / LOG_DATA,
//! LOG_REQUEST_END), without MAVLink types so the platform adds only the
//! framing.
//!
//! - A [`Catalog`] lists the flights on the storage ([`crate::store`]),
//!   oldest first; log id = position in that list (`0..num_logs`, as
//!   ground stations expect from a non-ArduPilot autopilot).
//! - A flight's log is the bodies of its units in write order (the 16-byte
//!   heads left out): log frames, with erased bytes (`0xFF`) at the end of
//!   each unit that a frame reader skips. The last unit stops after its
//!   last frame, so the size is what was written.
//! - The [`Server`] builds the catalog once when a download session starts
//!   and keeps it until [`Server::end`]: ids and sizes stay the same for
//!   the whole session. The platform must not write the log while the
//!   session is active ([`Server::active`]), so the current flight is
//!   frozen too.
//!
//! No allocation; every read is a few bytes from the storage, from the
//! same (low-priority) task that writes the log.

use oxi_hal::storage::{Region, Storage};

use crate::store::{UNIT_HEAD, read_head};
use crate::{FRAME_OVERHEAD, SYNC};

/// Data bytes in one reply (MAVLink LOG_DATA).
pub const CHUNK: usize = 90;

/// A request from the ground.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Request {
    /// List the logs `start..=end` (LOG_REQUEST_LIST).
    List {
        /// First id.
        start: u16,
        /// Last id (`0xFFFF`: to the last).
        end: u16,
    },
    /// Send `count` bytes of log `id` from `ofs` (LOG_REQUEST_DATA).
    Data {
        /// Log id.
        id: u16,
        /// First byte.
        ofs: u32,
        /// Bytes (`u32::MAX`: to the end).
        count: u32,
    },
    /// The ground is done (LOG_REQUEST_END).
    End,
}

/// A reply to the ground.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Reply {
    /// One log (LOG_ENTRY); with `num_logs` 0 there is none.
    Entry {
        /// Log id.
        id: u16,
        /// Number of logs.
        num_logs: u16,
        /// Highest id.
        last_log_num: u16,
        /// Size, bytes.
        size: u32,
    },
    /// A piece of a log (LOG_DATA); `count` 0: `ofs` is at or past the end.
    Data {
        /// Log id.
        id: u16,
        /// Offset of `data[0]`.
        ofs: u32,
        /// Valid bytes.
        count: u8,
        /// Data (zeros after `count`).
        data: [u8; CHUNK],
    },
}

#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
struct Slot {
    flight: u32,
    seq: u32,
    unit: u32,
    /// Body bytes this unit contributes to the download.
    len: u32,
}

/// One log in the catalog.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Entry {
    /// Flight number (`store`; every boot is one).
    pub flight: u32,
    /// Download size, bytes.
    pub size: u32,
    /// Storage units.
    pub units: u32,
}

/// The flights on a storage, oldest first, with up to `U` units (more
/// units than that: the newest `U` are kept).
pub struct Catalog<const U: usize> {
    slots: [Slot; U],
    n: usize,
    unit_size: u32,
}

impl<const U: usize> Default for Catalog<U> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const U: usize> Catalog<U> {
    /// Empty.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            slots: [Slot {
                flight: 0,
                seq: 0,
                unit: 0,
                len: 0,
            }; U],
            n: 0,
            unit_size: 0,
        }
    }

    /// Reads every unit head and the end of each flight's last unit.
    ///
    /// # Errors
    /// The storage's read errors (the catalog is then empty).
    pub fn scan<S: Storage>(&mut self, s: &mut S) -> Result<(), S::Error> {
        self.n = 0;
        let unit_size = s.erase_size(Region::Log);
        self.unit_size = unit_size;
        if unit_size <= UNIT_HEAD || U == 0 {
            return Ok(());
        }
        let units = s.capacity(Region::Log) / unit_size;
        let body = unit_size - UNIT_HEAD;
        for u in 0..units {
            let Some(h) = read_head(s, unit_size, u)? else {
                continue;
            };
            let slot = Slot {
                flight: h.flight,
                seq: h.seq,
                unit: u,
                len: body,
            };
            if self.n < U {
                self.slots[self.n] = slot;
                self.n += 1;
            } else if let Some(oldest) = self.slots.iter_mut().min_by_key(|x| (x.flight, x.seq))
                && (oldest.flight, oldest.seq) < (slot.flight, slot.seq)
            {
                *oldest = slot;
            }
        }
        self.slots[..self.n].sort_unstable_by_key(|x| (x.flight, x.seq));
        for i in 0..self.n {
            let last = i + 1 == self.n || self.slots[i + 1].flight != self.slots[i].flight;
            if last {
                let r = used(s, unit_size, self.slots[i].unit);
                match r {
                    Ok(len) => self.slots[i].len = len,
                    Err(e) => {
                        self.n = 0;
                        return Err(e);
                    }
                }
            }
        }
        Ok(())
    }

    /// Number of logs.
    #[must_use]
    pub fn len(&self) -> usize {
        let mut k = 0;
        for i in 0..self.n {
            if i == 0 || self.slots[i].flight != self.slots[i - 1].flight {
                k += 1;
            }
        }
        k
    }

    /// No log.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.n == 0
    }

    /// The slot range of log `id`.
    fn range(&self, id: usize) -> Option<(usize, usize)> {
        let mut k = 0;
        let mut start = 0;
        for i in 0..self.n {
            let new = i == 0 || self.slots[i].flight != self.slots[i - 1].flight;
            if new && i > 0 {
                if k == id {
                    return Some((start, i));
                }
                k += 1;
                start = i;
            }
        }
        (self.n > 0 && k == id).then_some((start, self.n))
    }

    /// Log `id` (`None`: no such log).
    #[must_use]
    pub fn entry(&self, id: usize) -> Option<Entry> {
        let (a, b) = self.range(id)?;
        let units = &self.slots[a..b];
        Some(Entry {
            flight: units[0].flight,
            size: units.iter().map(|x| x.len).fold(0u32, u32::saturating_add),
            units: u32::try_from(units.len()).unwrap_or(u32::MAX),
        })
    }

    /// Reads log `id` from `ofs` into `out`; the bytes read (0: past the
    /// end or no such log).
    ///
    /// # Errors
    /// The storage's read errors.
    pub fn read<S: Storage>(
        &self,
        s: &mut S,
        id: usize,
        ofs: u32,
        out: &mut [u8],
    ) -> Result<usize, S::Error> {
        let Some((a, b)) = self.range(id) else {
            return Ok(0);
        };
        let mut done = 0usize;
        let mut start = 0u32;
        for slot in &self.slots[a..b] {
            let end = start.saturating_add(slot.len);
            while done < out.len() {
                let at = ofs.saturating_add(u32::try_from(done).unwrap_or(u32::MAX));
                if at < start || at >= end {
                    break;
                }
                let o = at - start;
                let k = (out.len() - done).min((slot.len - o) as usize);
                s.read(
                    Region::Log,
                    slot.unit * self.unit_size + UNIT_HEAD + o,
                    &mut out[done..done + k],
                )?;
                done += k;
            }
            start = end;
        }
        Ok(done)
    }
}

/// Body bytes written in unit `u`: the frames from the head on, up to the
/// first erased frame start. A damaged frame (power cut mid-write) keeps
/// everything up to the last written byte, so nothing written is lost.
fn used<S: Storage>(s: &mut S, unit_size: u32, u: u32) -> Result<u32, S::Error> {
    let body = unit_size - UNIT_HEAD;
    let base = u * unit_size + UNIT_HEAD;
    let overhead = u32::try_from(FRAME_OVERHEAD).unwrap_or(u32::MAX);
    let mut pos = 0u32;
    loop {
        if body - pos < overhead {
            return Ok(pos);
        }
        let mut h = [0u8; 5];
        s.read(Region::Log, base + pos, &mut h)?;
        if h[0] == 0xFF && h[1] == 0xFF {
            return Ok(pos);
        }
        let len = u32::from(u16::from_le_bytes([h[3], h[4]])) + overhead;
        if h[..2] == SYNC && len <= body - pos {
            pos += len;
            continue;
        }
        return last_written(s, base, body);
    }
}

/// One past the last byte that is not erased, scanning back in pages.
fn last_written<S: Storage>(s: &mut S, base: u32, body: u32) -> Result<u32, S::Error> {
    let mut page = [0u8; 256];
    let mut end = body;
    while end > 0 {
        let start = end.saturating_sub(256);
        let buf = &mut page[..(end - start) as usize];
        s.read(Region::Log, base + start, buf)?;
        if let Some(i) = buf.iter().rposition(|&b| b != 0xFF) {
            return Ok(start + u32::try_from(i).unwrap_or(0) + 1);
        }
        end = start;
    }
    Ok(0)
}

/// The vehicle side of a download session.
pub struct Server<const U: usize> {
    cat: Catalog<U>,
    active: bool,
    /// Entries still to send: `(next, last)`.
    list: Option<(u16, u16)>,
    /// Send one "no logs" entry.
    none: bool,
    /// Data still to send: `(id, ofs, end)`.
    stream: Option<(u16, u32, u32)>,
    /// A `count` 0 reply still to send: `(id, ofs)`.
    eof: Option<(u16, u32)>,
}

impl<const U: usize> Default for Server<U> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const U: usize> Server<U> {
    /// No session.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            cat: Catalog::new(),
            active: false,
            list: None,
            none: false,
            stream: None,
            eof: None,
        }
    }

    /// A session is running: the log must not be written.
    #[must_use]
    pub const fn active(&self) -> bool {
        self.active
    }

    /// The session's catalog.
    #[must_use]
    pub const fn catalog(&self) -> &Catalog<U> {
        &self.cat
    }

    /// Ends the session (LOG_REQUEST_END, arming, link lost, idle).
    pub fn end(&mut self) {
        self.active = false;
        self.list = None;
        self.none = false;
        self.stream = None;
        self.eof = None;
    }

    fn begin<S: Storage>(&mut self, s: &mut S) -> Result<(), S::Error> {
        if !self.active {
            self.cat.scan(s)?;
            self.active = true;
        }
        Ok(())
    }

    fn count(&self) -> u16 {
        u16::try_from(self.cat.len()).unwrap_or(u16::MAX)
    }

    /// Takes a request; a list or data request starts a session (the
    /// catalog is read then). A data request replaces the data being sent.
    ///
    /// # Errors
    /// The storage's read errors (no session is started).
    pub fn request<S: Storage>(&mut self, r: Request, s: &mut S) -> Result<(), S::Error> {
        match r {
            Request::End => self.end(),
            Request::List { start, end } => {
                self.begin(s)?;
                let n = self.count();
                if n == 0 {
                    self.none = true;
                } else if start < n {
                    self.list = Some((start, end.min(n - 1)));
                }
            }
            Request::Data { id, ofs, count } => {
                self.begin(s)?;
                if let Some(e) = self.cat.entry(usize::from(id)) {
                    if ofs >= e.size {
                        self.stream = None;
                        self.eof = Some((id, ofs));
                    } else if count > 0 {
                        self.stream = Some((id, ofs, ofs.saturating_add(count).min(e.size)));
                    }
                }
            }
        }
        Ok(())
    }

    /// The next reply to send, if any: entries before data.
    ///
    /// # Errors
    /// The storage's read errors (the data being sent is dropped; the
    /// ground asks again).
    pub fn next_reply<S: Storage>(&mut self, s: &mut S) -> Result<Option<Reply>, S::Error> {
        if !self.active {
            return Ok(None);
        }
        if self.none {
            self.none = false;
            return Ok(Some(Reply::Entry {
                id: 0,
                num_logs: 0,
                last_log_num: 0,
                size: 0,
            }));
        }
        let n = self.count();
        if let Some((next, last)) = self.list {
            self.list = (next < last).then(|| (next + 1, last));
            let size = self.cat.entry(usize::from(next)).map_or(0, |e| e.size);
            return Ok(Some(Reply::Entry {
                id: next,
                num_logs: n,
                last_log_num: n.saturating_sub(1),
                size,
            }));
        }
        if let Some((id, ofs)) = self.eof.take() {
            return Ok(Some(Reply::Data {
                id,
                ofs,
                count: 0,
                data: [0; CHUNK],
            }));
        }
        if let Some((id, ofs, end)) = self.stream {
            let k = ((end - ofs) as usize).min(CHUNK);
            let mut data = [0u8; CHUNK];
            let got = match self.cat.read(s, usize::from(id), ofs, &mut data[..k]) {
                Ok(g) => g,
                Err(e) => {
                    self.stream = None;
                    return Err(e);
                }
            };
            let next = ofs + u32::try_from(got).unwrap_or(0);
            self.stream = (got > 0 && next < end).then_some((id, next, end));
            return Ok((got > 0).then_some(Reply::Data {
                id,
                ofs,
                count: u8::try_from(got).unwrap_or(0),
                data,
            }));
        }
        Ok(None)
    }
}
