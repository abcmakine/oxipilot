// SPDX-License-Identifier: BSD-3-Clause
//! The filter's ring buffers of fixed size (ADR-0041 part 2, "Fusion time
//! horizon"; part 6, the queues between the halves).
//!
//! One type serves the IMU queue, the observation queues and the output
//! predictor's history. Its storage is [`BUFFER_LEN`] entries; the length
//! in use is set at construction from EKF2's rule (`EKF2_DELAY_MAX` over
//! `EKF2_PREDICT_US`, at least two: 20 at the defaults) and never above
//! the storage. A push into a full ring overwrites the oldest entry, as
//! EKF2's ring does.

/// Storage of every ring, entries (ADR-0041 part 4: 32; EKF2's defaults
/// need 20).
pub const BUFFER_LEN: usize = 32;

/// An entry that carries its time.
pub trait Stamped {
    /// Time of the entry, us.
    fn t_us(&self) -> u64;
}

/// A ring of at most `CAP` entries, `len_max` of them in use.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ring<T: Copy, const CAP: usize> {
    buf: [T; CAP],
    /// Index the next push writes.
    head: usize,
    /// Number of valid entries.
    len: usize,
    /// Length in use, `1..=CAP`.
    len_max: usize,
}

impl<T: Copy, const CAP: usize> Ring<T, CAP> {
    /// An empty ring of `len_max` entries (clamped to `1..=CAP`), its
    /// storage filled with `fill`.
    #[must_use]
    pub const fn new(fill: T, len_max: usize) -> Self {
        let len_max = if len_max == 0 {
            1
        } else if len_max > CAP {
            CAP
        } else {
            len_max
        };
        Self {
            buf: [fill; CAP],
            head: 0,
            len: 0,
            len_max,
        }
    }

    /// Length in use.
    #[must_use]
    pub const fn len_max(&self) -> usize {
        self.len_max
    }

    /// Number of valid entries.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.len
    }

    /// No valid entry.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Every entry full.
    #[must_use]
    pub const fn is_full(&self) -> bool {
        self.len == self.len_max
    }

    /// Drops every entry.
    pub fn clear(&mut self) {
        self.len = 0;
        self.head = 0;
    }

    /// Storage index of the `k`-th oldest entry (`k < len`).
    fn slot(&self, k: usize) -> usize {
        (self.head + self.len_max - self.len + k) % self.len_max
    }

    /// Appends `v`; returns `true` when the oldest entry was overwritten.
    pub fn push(&mut self, v: T) -> bool {
        if let Some(s) = self.buf.get_mut(self.head) {
            *s = v;
        }
        self.head = (self.head + 1) % self.len_max;
        if self.len < self.len_max {
            self.len += 1;
            false
        } else {
            true
        }
    }

    /// The `k`-th oldest entry.
    #[must_use]
    pub fn get(&self, k: usize) -> Option<&T> {
        if k < self.len {
            self.buf.get(self.slot(k))
        } else {
            None
        }
    }

    /// The `k`-th oldest entry, mutable.
    pub fn get_mut(&mut self, k: usize) -> Option<&mut T> {
        if k < self.len {
            let s = self.slot(k);
            self.buf.get_mut(s)
        } else {
            None
        }
    }

    /// The oldest entry.
    #[must_use]
    pub fn oldest(&self) -> Option<&T> {
        self.get(0)
    }

    /// The newest entry.
    #[must_use]
    pub fn newest(&self) -> Option<&T> {
        self.len.checked_sub(1).and_then(|k| self.get(k))
    }

    /// The newest entry, mutable.
    pub fn newest_mut(&mut self) -> Option<&mut T> {
        match self.len.checked_sub(1) {
            Some(k) => self.get_mut(k),
            None => None,
        }
    }

    /// Removes and returns the oldest entry.
    pub fn pop_oldest(&mut self) -> Option<T> {
        let v = self.oldest().copied();
        if v.is_some() {
            self.len -= 1;
        }
        v
    }

    /// Calls `f` on every valid entry, oldest first.
    pub fn for_each_mut(&mut self, mut f: impl FnMut(&mut T)) {
        for k in 0..self.len {
            let s = self.slot(k);
            if let Some(v) = self.buf.get_mut(s) {
                f(v);
            }
        }
    }
}

/// How long after its time an observation can still be fused, us
/// (EKF2's ring: a sample more than 100 ms older than the horizon is not
/// taken).
pub const OBS_MAX_AGE_US: u64 = 100_000;

impl<T: Copy + Stamped, const CAP: usize> Ring<T, CAP> {
    /// EKF2's "first older than": the newest entry whose time is at or
    /// before `horizon_us` and less than [`OBS_MAX_AGE_US`] before it. That
    /// entry and every older one are removed; newer ones stay. `None`, and
    /// nothing removed, when no entry qualifies.
    pub fn pop_first_older_than(&mut self, horizon_us: u64) -> Option<T> {
        let mut k = self.len;
        while k > 0 {
            k -= 1;
            let &v = self.get(k)?;
            let t = v.t_us();
            if t <= horizon_us && horizon_us < t.saturating_add(OBS_MAX_AGE_US) {
                // Keep the `len - k - 1` newer entries.
                self.len -= k + 1;
                return Some(v);
            }
        }
        None
    }
}
