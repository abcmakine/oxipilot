// SPDX-License-Identifier: BSD-3-Clause
//! A topic that crosses images, kept in a `static` (ADR-0031 P8b).
//!
//! An `Shm` topic is a view of the shared region made at boot from the
//! checked region (`oxi_bus::shm::Region`, `Topic::attach`), not a
//! `static` with its storage inside. The firmware's tasks reach their
//! topics through `static`s (`gnss::FIX`), so the generated alias of a
//! crossing topic (`build.rs`, `oxi_board::placement::topics_rs_with`) is
//! this holder: the attached view once [`Remote::attach`] ran, a detached
//! one until then (publishes counted as refused, nothing read). It
//! dereferences to the bus's topic, so the code that publishes and reads
//! is the same on every board. Both images compile this file (the M4's
//! `targets/m4/mod.rs` includes it).

use core::ops::Deref;

use embassy_sync::once_lock::OnceLock;
use oxi_bus::shm::{Region, ShmError};
use oxi_bus::{Shm, Topic};
use oxi_plain::Plain;

/// A crossing topic: set once at boot, read lock-free afterwards.
pub struct Remote<T: Plain + Copy + 'static, const N: usize> {
    live: OnceLock<Topic<T, N, Shm>>,
    detached: Topic<T, N, Shm>,
}

impl<T: Plain + Copy + 'static, const N: usize> Remote<T, N> {
    /// Detached until [`Self::attach`].
    #[allow(
        clippy::new_without_default,
        reason = "a const initialiser for statics"
    )]
    #[must_use]
    pub const fn new() -> Self {
        Self {
            live: OnceLock::new(),
            detached: Topic::new(),
        }
    }

    /// Attaches the topic at word `at` of the checked region (the
    /// generated `topic::shm::<NAME>`). A second call keeps the first
    /// view.
    ///
    /// # Errors
    /// The topic's words do not lie inside the region's layout.
    pub fn attach(&self, region: &Region<'static>, at: usize) -> Result<(), ShmError> {
        let t = Topic::attach(region, at)?;
        let _ = self.live.init(t);
        Ok(())
    }
}

impl<T: Plain + Copy + 'static, const N: usize> Deref for Remote<T, N> {
    type Target = Topic<T, N, Shm>;

    #[inline]
    fn deref(&self) -> &Self::Target {
        self.live.try_get().unwrap_or(&self.detached)
    }
}
