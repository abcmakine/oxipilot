// SPDX-License-Identifier: BSD-3-Clause
//! The carried save request: written to RAM that survives a reset, checked
//! by its CRC, committed to the medium once.

use super::*;

impl<const N: usize> Default for Carry<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> Carry<N> {
    /// An empty buffer (nothing pending).
    #[must_use]
    pub const fn new() -> Self {
        Self {
            magic: 0,
            flags: 0,
            records: [Region::new(0, 0); 2],
            len: 0,
            crc: 0,
            data: [0; N],
        }
    }

    fn checksum(&self) -> u32 {
        let mut c = crc32_update(0xFFFF_FFFF, &self.flags.to_le_bytes());
        for r in &self.records {
            c = crc32_update(c, &r.offset.to_le_bytes());
            c = crc32_update(c, &r.room.to_le_bytes());
        }
        c = crc32_update(c, &self.len.to_le_bytes());
        let n = usize::try_from(self.len).unwrap_or(usize::MAX).min(N);
        !crc32_update(c, self.data.get(..n).unwrap_or(&[]))
    }

    /// Fills the buffer with `blobs` (record 0, record 1) at `records`
    /// and marks it pending; the payload ends at the last record's room,
    /// rounded up to a word.
    ///
    /// # Errors
    /// [`SaveError::TooLong`]: a record longer than its room or a layout
    /// beyond `N` bytes; the buffer is then not pending.
    pub fn put(
        &mut self,
        blobs: [&[u8]; 2],
        records: Layout,
        deliberate: bool,
    ) -> Result<(), SaveError> {
        self.magic = 0;
        let end = records
            .iter()
            .map(|r| r.end())
            .try_fold(0, |m, e| e.map(|e| m.max(e)));
        let len = end
            .and_then(|e| e.checked_next_multiple_of(4))
            .filter(|&n| n <= N)
            .ok_or(SaveError::TooLong)?;
        if blobs
            .iter()
            .zip(&records)
            .any(|(b, r)| r.bytes(&self.data[..len]).len() < b.len())
        {
            return Err(SaveError::TooLong);
        }
        self.data[..len].fill(0xFF);
        for (b, r) in blobs.iter().zip(&records) {
            let at = usize::try_from(r.offset).unwrap_or(usize::MAX);
            if let Some(d) = self.data.get_mut(at..at.saturating_add(b.len())) {
                d.copy_from_slice(b);
            }
        }
        self.flags = if deliberate { CARRY_DELIBERATE } else { 0 };
        self.records = records;
        self.len = u32::try_from(len).map_err(|_| SaveError::TooLong)?;
        self.crc = self.checksum();
        compiler_fence(Ordering::SeqCst);
        self.magic = CARRY_MAGIC;
        Ok(())
    }

    /// As [`Self::put`], but record 0 is written in place: `encode` gets
    /// that record's room in the buffer (erased, `0xFF`) and returns the
    /// bytes it wrote, so the caller needs no copy of the image of its
    /// own. `None`, or more than the room, is [`SaveError::TooLong`]; the
    /// buffer is then not pending. Bytes of the room after the ones written
    /// are left erased, as [`Self::put`] leaves them.
    ///
    /// # Errors
    /// [`SaveError::TooLong`], as [`Self::put`], or from `encode`.
    pub fn put_encoded(
        &mut self,
        encode: impl FnOnce(&mut [u8]) -> Option<usize>,
        osd: &[u8],
        records: Layout,
        deliberate: bool,
    ) -> Result<(), SaveError> {
        self.magic = 0;
        let end = records
            .iter()
            .map(|r| r.end())
            .try_fold(0, |m, e| e.map(|e| m.max(e)));
        let len = end
            .and_then(|e| e.checked_next_multiple_of(4))
            .filter(|&n| n <= N)
            .ok_or(SaveError::TooLong)?;
        if records[1].bytes(&self.data[..len]).len() < osd.len() {
            return Err(SaveError::TooLong);
        }
        self.data[..len].fill(0xFF);
        let at = usize::try_from(records[0].offset).map_err(|_| SaveError::TooLong)?;
        let room = usize::try_from(records[0].room).map_err(|_| SaveError::TooLong)?;
        let rec = self
            .data
            .get_mut(at..at.saturating_add(room).min(len))
            .ok_or(SaveError::TooLong)?;
        let n = encode(rec)
            .filter(|&n| n <= rec.len())
            .ok_or(SaveError::TooLong)?;
        rec[n..].fill(0xFF);
        let at = usize::try_from(records[1].offset).unwrap_or(usize::MAX);
        if let Some(d) = self.data.get_mut(at..at.saturating_add(osd.len())) {
            d.copy_from_slice(osd);
        }
        self.flags = if deliberate { CARRY_DELIBERATE } else { 0 };
        self.records = records;
        self.len = u32::try_from(len).map_err(|_| SaveError::TooLong)?;
        self.crc = self.checksum();
        compiler_fence(Ordering::SeqCst);
        self.magic = CARRY_MAGIC;
        Ok(())
    }

    /// A save request is pending (it may still fail its check).
    #[must_use]
    pub fn pending(&self) -> bool {
        self.magic == CARRY_MAGIC
    }

    /// Writes a pending request into the store, after clearing the mark so
    /// that a request that fails cannot repeat on every boot. `None` when
    /// nothing was pending.
    pub fn commit<F: Flash + ?Sized>(
        &mut self,
        flash: &mut F,
        legacy: Layout,
    ) -> Option<Result<Selection, SaveError>> {
        if !self.pending() {
            return None;
        }
        self.magic = 0;
        compiler_fence(Ordering::SeqCst);
        let n = usize::try_from(self.len).ok().filter(|&n| n <= N);
        let (Some(n), true) = (n, self.crc == self.checksum()) else {
            return Some(Err(SaveError::BadCarry));
        };
        let deliberate = self.flags & CARRY_DELIBERATE != 0;
        Some(save(
            flash,
            legacy,
            &self.data[..n],
            self.records,
            deliberate,
        ))
    }
}
