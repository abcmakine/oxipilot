// SPDX-License-Identifier: BSD-3-Clause
//! Parameter store on the H7. **BC7d stub** (ADR-0033): the F4 module's
//! public surface, so the firmware type-checks for the H7. There is no
//! store: the H7 tables have no `[param_store]` (on the Cube the
//! parameters go to the FRAM, a later package; until then the table lives
//! in RAM with its defaults at every boot, ADR-0033 Decision 7). Nothing
//! is read, erased or programmed.

use oxi_params::store::{self, F15G_LAYOUT, Flash, Layout, Region};
pub use oxi_params::store::{Format, SaveError, Selection};

/// One flash sector of the store (as the F4 module; unused here).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Sector {
    /// Sector number for the erase command.
    pub number: u8,
    /// First byte's address.
    pub origin: usize,
    /// Bytes.
    pub length: usize,
}

/// Bytes kept for the core's table (the table needs a few hundred).
pub const MAX_LEN: usize = 4096;
/// Bytes kept for the OSD settings record, right after the core's.
pub const OSD_MAX_LEN: usize = 512;
/// A slot's payload: both records.
pub const CAPACITY: usize = MAX_LEN + OSD_MAX_LEN;
/// Bytes a sector must have to be a slot (payload and trailer).
pub const SLOT_LEN: usize = CAPACITY + store::TRAILER_LEN;
/// Where the records would be (as the F4 module).
#[allow(clippy::cast_possible_truncation, reason = "a few KB")]
pub const LAYOUT: Layout = [
    Region::new(0, MAX_LEN as u32),
    Region::new(MAX_LEN as u32, OSD_MAX_LEN as u32),
];

/// Why a save could not be requested.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum FlashError {
    /// A record longer than its room ([`MAX_LEN`], [`OSD_MAX_LEN`]).
    TooLong,
    /// This build has no parameter store (BC7d stub).
    NoStore,
}

/// A store with no sectors: every slot reads empty, nothing is written.
struct NoStore;

impl Flash for NoStore {
    fn read(&self, _slot: usize) -> &[u8] {
        &[]
    }

    fn erase(&mut self, _slot: usize) -> Result<(), store::FlashError> {
        Err(store::FlashError::Erase)
    }

    fn program(
        &mut self,
        _slot: usize,
        _offset: usize,
        _word: u32,
    ) -> Result<(), store::FlashError> {
        Err(store::FlashError::Program)
    }
}

/// BC7d stub: no store, so no save; the parameters stay in RAM.
///
/// # Errors
/// Always [`FlashError::NoStore`].
pub fn request_save(
    _encode: impl FnOnce(&mut [u8]) -> Option<usize>,
    _osd: &[u8],
    _deliberate: bool,
) -> Result<core::convert::Infallible, FlashError> {
    Err(FlashError::NoStore)
}

/// BC7d stub: nothing can be pending.
#[must_use]
pub fn commit_pending(_slots: &[Sector; 2]) -> Option<Result<Selection, SaveError>> {
    None
}

/// The selection of an empty store ([`Format::Nothing`]).
#[must_use]
pub fn open(_slots: &[Sector; 2]) -> Selection {
    store::select(&NoStore, F15G_LAYOUT)
}

/// No stored core record.
#[must_use]
pub fn stored() -> &'static [u8] {
    &[]
}

/// No stored OSD record.
#[must_use]
pub fn stored_osd() -> &'static [u8] {
    &[]
}
