// SPDX-License-Identifier: BSD-3-Clause
//! Parameter store of the K3 family (ADR-0059 Decision 8): none yet.
//!
//! The R5F has no flash of its own; the store of Decision 8 (records kept
//! by Linux, handed over at start) is stage K4. Until then the parameters
//! are the board file's defaults at every start, a save is refused with
//! [`FlashError::NoStore`] (no reset), and there is no room for the plans.
//! This is the STM32 surface over `oxi_params::store` with a store that
//! has no slots, as the H7 module uses when its FRAM is missing.

use oxi_params::store::{self, F15G_LAYOUT, Flash};
pub use oxi_params::store::{Format, SaveError, Selection};

/// One flash sector of the store (the STM32's type; the MCU table of this
/// family lists none).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Sector {
    /// Sector number for the erase command.
    pub number: u8,
    /// First byte's address.
    pub origin: usize,
    /// Bytes.
    pub length: usize,
}

/// Bytes kept for the core's table (as the STM32 modules).
pub const MAX_LEN: usize = 4096;
/// Bytes kept for the OSD settings record (as the STM32 modules).
pub const OSD_MAX_LEN: usize = 512;
/// Bytes of a slot (payload and trailer), as the STM32 modules.
pub const SLOT_LEN: usize = MAX_LEN + OSD_MAX_LEN + store::TRAILER_LEN;

/// Why a save could not be requested.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum FlashError {
    /// No store on this family yet (stage K4).
    NoStore,
    /// The write failed (the STM32's variant; never on this family).
    SaveFailed(SaveError),
}

/// A store with no slots: every slot reads empty, nothing is written.
struct NoStore;

impl Flash for NoStore {
    fn unit(&self) -> usize {
        4
    }

    fn slot_len(&self, _slot: usize) -> usize {
        0
    }

    fn read(&self, _slot: usize) -> Option<&[u8]> {
        Some(&[])
    }

    fn erase(&mut self, _slot: usize) -> Result<(), store::FlashError> {
        Err(store::FlashError::Erase)
    }

    fn program(
        &mut self,
        _slot: usize,
        _offset: usize,
        _data: &[u8],
    ) -> Result<(), store::FlashError> {
        Err(store::FlashError::Program)
    }
}

/// Whether a Save can be written: not on this family yet.
#[must_use]
pub fn available(_slots: &[Sector; 2]) -> bool {
    false
}

/// The status line on the store (at most 50 bytes).
pub fn describe(out: &mut impl core::fmt::Write) -> bool {
    let _ = out.write_str("params: board defaults, no store (K4)");
    true
}

/// Refused: there is no store to write.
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

/// Nothing is carried across a start. Always `None`.
#[must_use]
pub fn commit_pending(_slots: &[Sector; 2]) -> Option<Result<Selection, SaveError>> {
    None
}

/// The store's choice over no slots: nothing stored.
pub fn open(_slots: &[Sector; 2]) -> Selection {
    store::select(&NoStore, F15G_LAYOUT)
}

/// The core's stored table: none.
#[must_use]
pub fn stored() -> &'static [u8] {
    &[]
}

/// The stored OSD settings record: none.
#[must_use]
pub fn stored_osd() -> &'static [u8] {
    &[]
}

/// The boot line when the table loaded (never, with no store).
pub const LOADED_TEXT: &str = "params: loaded";

/// Room for the plans (ADR-0057 NP1): none.
#[must_use]
pub fn plans_len() -> usize {
    0
}

/// No plans' area to read.
pub fn plans_read(_at: usize, _buf: &mut [u8]) -> bool {
    false
}

/// No plans' area to write.
pub fn plans_write(_at: usize, _data: &[u8]) -> bool {
    false
}

/// No slot, so no cut save.
#[must_use]
pub fn other_cut(_found: &Selection) -> bool {
    false
}
