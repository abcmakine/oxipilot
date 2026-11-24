// SPDX-License-Identifier: BSD-3-Clause
//! Randomness source and device identity.

use crate::error::Error;

/// A hardware random number generator.
///
/// **The core does not use this source directly.** By the determinism rule
/// (ADR-0006), all randomness in the core is derived from a single seed; this
/// trait is only for producing that seed at boot (the seed is written to the
/// log header) and for cryptographic needs (Remote ID signature, UAS traffic
/// management session).
pub trait Rng {
    /// Error type (e.g. the entropy source is not ready, the health test
    /// failed).
    type Error: Error;

    /// Fills the buffer with random bytes.
    fn fill_bytes(&mut self, buf: &mut [u8]) -> Result<(), Self::Error>;
}

/// A device-specific, immutable identity.
///
/// On an STM32 it is the 96-bit factory identity. It is used for deriving the
/// Remote ID serial number, matching log files and license verification.
pub trait UniqueId {
    /// Raw identity bytes. The length varies by MCU but is constant on one
    /// device.
    fn unique_id(&self) -> &[u8];
}
